/*
 * ros_if.c — ROS 接口预留层实现
 * -------------------------------------------------------
 * 这一层不依赖任何 ROS 库，只做三件事：
 *   1) 用 ROS 的 Twist 语义定义统一入口 ros_if_push_twist()；
 *   2) 把 linear.x / angular.z 按差速模型换算成左右轮 r/min；
 *   3) 提供一个可开关的 UDP 占位传输，方便现在就联调。
 * 将来接入 micro-ROS / rosbridge 时只需替换第 3 步，前两步不变。
 * ROS 端发送信息的完整格式（geometry_msgs/Twist、/cmd_vel、UDP 报文各形态、
 * ROS1/ROS2 发布命令）统一写在 ros_if.h 头部，本文件不再重复定义协议。
 *
 * 注意：ESP-IDF 默认用 newlib-nano，printf/scanf 的浮点格式支持不一定开启，
 * 所以本文件解析报文一律用 strtof()，打印一律用整数单位（mm/s、mrad/s），
 * 不出现 %f，避免串口打不出数字。
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lwip/sockets.h"
#include "config.h"
#include "sys_state.h"
#include "vehicle_ctrl.h"
#include "ros_if.h"
#include "drive_map.h"      /* 与网页共用同一套差速 / 转动角度映射 */

static const char *TAG = "ros_if";

static portMUX_TYPE  s_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t s_pkt_count  = 0;
static volatile int64_t  s_last_pkt_us = 0;
static int           s_last_lin_mms  = 0;    /* 上次打印过的线速度 (mm/s) */
static int           s_last_ang_mrad = 0;    /* 上次打印过的角速度 (mrad/s) */
static ros_twist_sink_t  s_sink      = NULL;
static void             *s_sink_ctx  = NULL;
static char              s_transport[24] = "none";

/* ---------------- 小工具 ---------------- */

static float clampf(float v, float lim)
{
    return v > lim ? lim : (v < -lim ? -lim : v);
}

/* 从 JSON 报文里找 "key" 后面的第一个数字（不依赖 %f 的 scanf 支持） */
static bool json_number(const char *s, const char *key, float *out)
{
    char needle[32];
    snprintf(needle, sizeof(needle), "\"%s\"", key);
    const char *p = strstr(s, needle);
    if (!p) return false;
    p += strlen(needle);
    while (*p == ' ' || *p == '\t' || *p == ':' || *p == '=') p++;
    char *end = NULL;
    float v = strtof(p, &end);
    if (end == p) return false;
    *out = v;
    return true;
}

/* 从标准 geometry_msgs/Twist 的嵌套 JSON 里取字段：
 *   {"linear":{"x":0.20,"y":0.0,"z":0.0},"angular":{"x":0.0,"y":0.0,"z":0.50}}
 * rosbridge、ros2 topic echo 直接转发出来的就是这种形态。
 * 只在 "linear" / "angular" 自己的花括号范围内找 "x" / "z"，
 * 避免把报文别处的同名 key 误当成速度。 */
static bool json_nested_number(const char *s, const char *obj,
                               const char *field, float *out)
{
    char needle[32];
    snprintf(needle, sizeof(needle), "\"%s\"", obj);
    const char *p = strstr(s, needle);
    if (!p) return false;
    p += strlen(needle);
    while (*p == ' ' || *p == '\t' || *p == ':') p++;
    if (*p != '{') return false;

    char sub[192];
    size_t n = 0;
    const char *q = p + 1;
    int depth = 1;
    while (*q && depth > 0 && n < sizeof(sub) - 1) {
        if (*q == '{') {
            depth++;
        } else if (*q == '}') {
            depth--;
            if (depth == 0) break;
        }
        sub[n++] = *q++;
    }
    sub[n] = 0;
    return json_number(sub, field, out);
}

/* 文本报文： "v 0.20 0.00" / "0.20,0.00" / "0.20 0.00" */
static bool text_numbers(const char *s, float *lin, float *ang)
{
    const char *p = s;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == 'v' || *p == 'V') {
        p++;
        while (*p == ' ' || *p == '\t') p++;
    }
    char *end = NULL;
    float a = strtof(p, &end);
    if (end == p) return false;
    p = end;
    while (*p == ' ' || *p == '\t' || *p == ',' || *p == ';') p++;
    float b = strtof(p, &end);
    if (end == p) b = 0.0f;       /* 只给一个数时，角速度按 0 处理 */
    *lin = a;
    *ang = b;
    return true;
}

/* ------------------------------------------------------------------ *
 * 解析一条 ROS 报文 —— 完整发送格式见 ros_if.h 头部【ROS 端发送信息的格式】
 *
 *   ROS 发布端： geometry_msgs/Twist  ->  话题 /cmd_vel
 *     linear.x  : 线速度  m/s，前进为正
 *     angular.z : 角速度  rad/s，左转为正（REP-103）
 *   固件支持的三种报文字节形态（UDP :9090）：
 *     扁平 JSON      {"linear":0.20,"angular":0.50}
 *     标准嵌套 JSON  {"linear":{"x":0.20},"angular":{"z":0.50}}
 *     纯文本         "v 0.20 0.50"
 *   可选元字段 "seq" / "stamp" / "header" 会被忽略，不影响解析。
 *   必须 10~20Hz 持续重发；(0,0) 为主动停车，停发 350ms 即触发失联急停。
 * ------------------------------------------------------------------ */
static bool parse_twist(const char *s, ros_twist_t *t)
{
    float lin = 0.0f, ang = 0.0f;
    bool gl = json_number(s, "linear",    &lin) ||
              json_number(s, "linear_x",  &lin) ||
              json_number(s, "v",         &lin);
    bool ga = json_number(s, "angular",   &ang) ||
              json_number(s, "angular_z", &ang) ||
              json_number(s, "w",         &ang);

    /* 标准 Twist 的嵌套对象形态：linear.x / angular.z */
    if (!gl) gl = json_nested_number(s, "linear",  "x", &lin);
    if (!ga) ga = json_nested_number(s, "angular", "z", &ang);

    if (!gl) {
        float a = 0.0f, b = 0.0f;
        if (text_numbers(s, &a, &b)) {
            lin = a; ang = b; gl = true; ga = true;
        }
    }
    if (!gl) return false;
    if (!ga) ang = 0.0f;
    t->linear_x  = lin;
    t->angular_z = ang;
    return true;
}

/* 给状态日志用的可读方向名
 * ROS REP-103：angular.z > 0 = 逆时针 = 左转；这与网页 turn>0=右转 符号相反，
 * 换算时已经由 drive_map_ros_mix() 处理，这里只做标签，不要再取反。 */
static const char *twist_tag(float lin, float ang)
{
    bool f = lin >  0.02f, b = lin < -0.02f;
    bool l = ang >  0.02f, r = ang < -0.02f;   /* ROS 中 angular.z 正 = 左转 */
    if (f && l) return "forward_left";
    if (f && r) return "forward_right";
    if (b && l) return "back_left";
    if (b && r) return "back_right";
    if (f) return "forward";
    if (b) return "back";
    if (l) return "left";
    if (r) return "right";
    return "stop";
}

/* ---------------- 核心入口 ---------------- */
/* 【控制方式】全工程 ROS 侧只走这一条 Twist 链路，跨网络不发左右轮速度。
 *
 *   ROS 发送： geometry_msgs/Twist { linear.x (m/s), angular.z (rad/s) }
 *              -> /cmd_vel -> cmd_vel_bridge.py -> UDP :9090 -> 本函数
 *   本函数：   限幅 -> drive_map_ros_mix() 差速解算 -> 左右轮 rpm
 *              -> vehicle_ctrl_submit(CMD_SRC_ROS, L, R) -> CAN
 *
 *   左右轮 rpm 只在 MCU 与驱动器之间出现，不跨网络传输；
 *   网页遥控走 /drive 直接下发 L/R，是本地调试旁路，与 ROS 链路无关。
 *   报文的完整字节格式与 ROS 发布命令见 ros_if.h 头部。
 */
void ros_if_push_twist(const ros_twist_t *twist, const char *origin)
{
    if (!twist) return;

    /* 1) 限幅，防止异常指令把车打飞 */
    float lin = clampf(twist->linear_x,  ROS_MAX_LINEAR_MPS);
    float ang = clampf(twist->angular_z, ROS_MAX_ANGULAR_RPS);

    /* 2) 差速换算统一交给 drive_map.h（与网页 / 语义方向表同一套运动学）：
     *      uL = v - omega*B/2 , uR = v + omega*B/2
     *      omega>0（ROS 左转）-> 右轮更快 -> 车向左转
     *    单位换算 m/s -> r/min 与限幅也在里面完成。 */
    int16_t l, r;
    drive_map_ros_mix(lin, ang, ROS_WHEEL_BASE_M, ROS_WHEEL_RADIUS_M,
                      ROS_MAX_RPM, &l, &r);

    /* 由实际下发的左右轮速反算转向角速度，便于核对方向是否装反 */
    int turn_pct = (int)(drive_map_ros_w(ang, ROS_MAX_ANGULAR_RPS) * 100.0f);
    float a_abs  = ang >= 0.0f ? ang : -ang;
    int radius_mm = 0;    /* 0 表示直行（转弯半径无穷大） */
    if (a_abs > 0.001f) radius_mm = (int)(lin / ang * 1000.0f);

    /* 3) 状态打印：报文内容变化才打一行，10~20Hz 重复心跳不刷屏 */
    int lin_mms  = (int)(lin * 1000.0f);
    int ang_mrad = (int)(ang * 1000.0f);
    bool changed;
    taskENTER_CRITICAL(&s_lock);
    changed = (lin_mms != s_last_lin_mms) || (ang_mrad != s_last_ang_mrad);
    s_last_lin_mms  = lin_mms;
    s_last_ang_mrad = ang_mrad;
    taskEXIT_CRITICAL(&s_lock);

    if (changed) {
        sys_state_log("ROS_CMD",
                      "ROS cmd_vel 来源=%s linear=%+d mm/s angular=%+d mrad/s(左转正)"
                      " -> L=%+d R=%+d rpm | w=%+d%% 半径=%d mm",
                      origin ? origin : "unknown",
                      lin_mms, ang_mrad, (int)l, (int)r, turn_pct, radius_mm);
    }

    /* 4) 交给运动控制层（同样会刷新失联看门狗；物理极性校准在 apply_speed 里） */
    vehicle_ctrl_submit(CMD_SRC_ROS, l, r, twist_tag(lin, ang));

    /* 5) 预留的观察者回调 */
    if (s_sink) s_sink(twist, s_sink_ctx);
}

esp_err_t ros_if_register_sink(ros_twist_sink_t sink, void *ctx)
{
    taskENTER_CRITICAL(&s_lock);
    s_sink     = sink;
    s_sink_ctx = ctx;
    taskEXIT_CRITICAL(&s_lock);
    sys_state_log("ROS_IF", "已注册 twist 观察者回调（预留给里程计/录包等扩展）");
    return ESP_OK;
}

/* ---------------- 占位传输：UDP ---------------- */

#if ROS_UDP_ENABLE
static void ros_udp_task(void *arg)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        sys_state_log("ROS_IF", "UDP socket 创建失败，ROS 占位传输不可用");
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in srv;
    memset(&srv, 0, sizeof(srv));
    srv.sin_family      = AF_INET;
    srv.sin_port        = htons(ROS_UDP_PORT);
    srv.sin_addr.s_addr = htonl(INADDR_ANY);

    while (bind(sock, (struct sockaddr *)&srv, sizeof(srv)) != 0) {
        ESP_LOGW(TAG, "UDP :%d 绑定失败，1s 后重试", ROS_UDP_PORT);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    sys_state_log("ROS_IF_UP",
                  "ROS /cmd_vel 已监听 UDP :%d（Twist: 扁平/嵌套 JSON 或 v <linear> <angular>；停发 %dms 即失联急停）",
                  ROS_UDP_PORT, CMD_TIMEOUT_MS);

    char buf[256];
    while (1) {
        struct sockaddr_in cli;
        socklen_t clen = sizeof(cli);
        int n = recvfrom(sock, buf, sizeof(buf) - 1, 0,
                         (struct sockaddr *)&cli, &clen);
        if (n <= 0) continue;
        buf[n] = 0;

        ros_twist_t twist;
        if (!parse_twist(buf, &twist)) {
            sys_state_log("ROS_IF", "忽略无法解析的 ROS 报文: %.40s", buf);
            continue;
        }

        int64_t now_us = esp_timer_get_time();   /* 临界区外取时间 */
        taskENTER_CRITICAL(&s_lock);
        s_pkt_count++;
        s_last_pkt_us = now_us;
        taskEXIT_CRITICAL(&s_lock);

        ros_if_push_twist(&twist, "udp");
    }
}
#endif

void ros_if_init(void)
{
#if ROS_UDP_ENABLE
    snprintf(s_transport, sizeof(s_transport), "UDP:%d", ROS_UDP_PORT);
    sys_state_log("ROS_IF_INIT",
                  "ROS 接口层启动：Twist(linear.x/angular.z) -> 差速 rpm，占位传输=%s，失联阈值=%dms",
                  s_transport, CMD_TIMEOUT_MS);
    xTaskCreate(ros_udp_task, "ros_udp", 4096, NULL, 5, NULL);
#else
    snprintf(s_transport, sizeof(s_transport), "none(custom)");
    sys_state_log("ROS_IF_INIT",
                  "ROS 接口层启动：Twist 入口已就绪，占位传输关闭（等待 micro-ROS / rosbridge 对接）");
#endif
}

/* ---------------- 状态查询 ---------------- */

uint32_t ros_if_packet_count(void) { return s_pkt_count; }

uint32_t ros_if_last_age_ms(void)
{
    int64_t last;
    taskENTER_CRITICAL(&s_lock);
    last = s_last_pkt_us;
    taskEXIT_CRITICAL(&s_lock);
    if (last == 0) return 0xFFFFFFFFu;
    int64_t d = (esp_timer_get_time() - last) / 1000;
    return (d < 0) ? 0 : (uint32_t)d;
}

bool ros_if_is_enabled(void)
{
#if ROS_UDP_ENABLE
    return true;
#else
    return false;
#endif
}

const char *ros_if_transport_name(void) { return s_transport; }
