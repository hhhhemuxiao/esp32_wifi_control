/*
 * remote_if.c — 外部 ESP32 + 摇杆信号接收接口实现
 * -------------------------------------------------------
 * 与 ros_if.c 是同一套设计：transport（UDP / ESP-NOW / 串口）只负责把字节
 * 变成 remote_axes_t，之后统一走 remote_if_push_axes()。
 * 完整协议、坐标约定、发送端示例见 remote_if.h 头部。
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
#include "drive_map.h"
#include "remote_if.h"

static const char *TAG = "remote_if";

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t s_pkt_count   = 0;
static volatile int64_t  s_last_pkt_us = 0;
static uint32_t s_last_seq = 0;      /* 最近接受的摇杆报文序号 */
static bool     s_seq_init = false;
static int      s_last_x = 0, s_last_y = 0, s_last_l = 0, s_last_r = 0;
static remote_axes_sink_t s_sink     = NULL;
static void              *s_sink_ctx = NULL;
static char               s_transport[24] = "none";

/* ---------------- 小工具 ---------------- */

static float clampf(float v, float lim)
{
    return v > lim ? lim : (v < -lim ? -lim : v);
}

/* 从 JSON 里找 "key" 后的第一个数字（不依赖 scanf 的浮点支持） */
static bool json_number(const char *s, const char *key, float *out)
{
    char needle[24];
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

static bool json_u32(const char *s, const char *key, uint32_t *out)
{
    char needle[24];
    snprintf(needle, sizeof(needle), "\"%s\"", key);
    const char *p = strstr(s, needle);
    if (!p) return false;
    p += strlen(needle);
    while (*p == ' ' || *p == '\t' || *p == ':' || *p == '=') p++;
    char *end = NULL;
    unsigned long v = strtoul(p, &end, 10);
    if (end == p) return false;
    *out = (uint32_t)v;
    return true;
}

/* 文本报文： "j 0.35 0.80 0"  ->  x, y, btn（btn 可省略） */
static bool text_axes(const char *s, remote_axes_t *a)
{
    const char *p = s;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == 'j' || *p == 'J') {
        p++;
        while (*p == ' ' || *p == '\t') p++;
    }
    char *end = NULL;
    float x = strtof(p, &end);
    if (end == p) return false;
    p = end;
    while (*p == ' ' || *p == '\t' || *p == ',' || *p == ';') p++;
    float y = strtof(p, &end);
    if (end == p) return false;
    p = end;
    while (*p == ' ' || *p == '\t' || *p == ',' || *p == ';') p++;
    float b = 0.0f;
    char *e2 = NULL;
    float t = strtof(p, &e2);
    if (e2 != p) b = t;
    a->x = x; a->y = y; a->btn = (uint8_t)b; a->seq = 0;
    return true;
}

/* 解析一帧摇杆数据：JSON 优先，纯文本兜底。
 * 格式详见 remote_if.h 头部【当前占位传输】。 */
static bool parse_axes(const char *s, remote_axes_t *a)
{
    memset(a, 0, sizeof(*a));
    float x = 0.0f, y = 0.0f, btn = 0.0f;
    bool gx = json_number(s, "x",    &x) ||
              json_number(s, "jx",   &x) ||
              json_number(s, "turn", &x);
    bool gy = json_number(s, "y",   &y) ||
              json_number(s, "jy",  &y) ||
              json_number(s, "fwd", &y);
    (void)json_number(s, "btn", &btn);
    (void)json_u32(s, "seq", &a->seq);

    if (!gx || !gy) {
        remote_axes_t t;
        if (text_axes(s, &t)) {
            *a = t;
            return true;
        }
        return false;
    }
    a->x   = x;
    a->y   = y;
    a->btn = (uint8_t)btn;
    return true;
}

static const char *axes_tag(float y, float x)
{
    bool f = y >  0.08f, b = y < -0.08f;
    bool r = x >  0.08f, l = x < -0.08f;
    if (f && r) return "fright";
    if (f && l) return "fleft";
    if (b && r) return "bright";
    if (b && l) return "bleft";
    if (f) return "forward";
    if (b) return "back";
    if (r) return "right";
    if (l) return "left";
    return "stop";
}

/* ---------------- 核心入口（任意 transport 都调这里） ---------------- */

void remote_if_push_axes(const remote_axes_t *axes, const char *origin)
{
    if (!axes) return;

    /* 1) seq 过滤：丢重复/小回退的乱序包；序号大幅回退视为发送端重启并接受。
     *    seq=0 表示发送端没带序号，跳过过滤保持兼容。 */
    if (axes->seq != 0) {
        bool drop = false;
        taskENTER_CRITICAL(&s_lock);
        if (s_seq_init && axes->seq <= s_last_seq) {
            uint32_t back = s_last_seq - axes->seq;
            if (back < 8u) drop = true;
        }
        if (!drop) {
            s_last_seq = axes->seq;
            s_seq_init = true;
        }
        taskEXIT_CRITICAL(&s_lock);
        if (drop) {
            ESP_LOGD(TAG, "丢弃重复/乱序摇杆包 seq=%u", (unsigned)axes->seq);
            return;
        }
    }

    /* 2) 急停按钮：立即停车，绕过斜坡 */
    if (axes->btn & 0x01u) {
        vehicle_ctrl_emergency_stop("摇杆急停按钮");
        sys_state_log("JOY_ESTOP", "摇杆急停按钮按下 来源=%s，已请求立即停车",
                      origin ? origin : "unknown");
        return;
    }

    /* 3) 限幅 + 中心死区（抑制摇杆零漂） */
    float x = clampf(axes->x, 1.0f);
    float y = clampf(axes->y, 1.0f);
    if (x > -REMOTE_DEADZONE && x < REMOTE_DEADZONE) x = 0.0f;
    if (y > -REMOTE_DEADZONE && y < REMOTE_DEADZONE) y = 0.0f;

    /* 4) 与网页 compute() 同一套归一化差速：L=(y+x)*V, R=(y-x)*V */
    int16_t l, r;
    drive_map_mix(y, x, REMOTE_MAX_RPM, &l, &r);

    /* 5) 状态打印：内容变化才打一行，20Hz 心跳不刷屏 */
    int xi = (int)(x * 100.0f), yi = (int)(y * 100.0f);
    bool changed;
    taskENTER_CRITICAL(&s_lock);
    changed = (xi != s_last_x) || (yi != s_last_y) ||
              ((int)l != s_last_l) || ((int)r != s_last_r);
    s_last_x = xi; s_last_y = yi;
    s_last_l = (int)l; s_last_r = (int)r;
    taskEXIT_CRITICAL(&s_lock);
    if (changed) {
        sys_state_log("JOY_CMD",
                      "摇杆 来源=%s x=%+d%% y=%+d%% seq=%u -> L=%+d R=%+d rpm",
                      origin ? origin : "unknown", xi, yi,
                      (unsigned)axes->seq, (int)l, (int)r);
    }

    /* 6) 汇入统一指令层：自动共享 3 秒缓起步、方向校准与 350ms 失联看门狗 */
    vehicle_ctrl_submit(CMD_SRC_JOYSTICK, l, r, axes_tag(y, x));

    /* 7) 预留观察者 */
    if (s_sink) s_sink(axes, s_sink_ctx);
}

esp_err_t remote_if_register_sink(remote_axes_sink_t sink, void *ctx)
{
    taskENTER_CRITICAL(&s_lock);
    s_sink     = sink;
    s_sink_ctx = ctx;
    taskEXIT_CRITICAL(&s_lock);
    sys_state_log("REMOTE_IF", "已注册摇杆轴观察者回调（预留给录包 / 上位机回显）");
    return ESP_OK;
}

/* ---------------- 占位传输：UDP ---------------- */

#if REMOTE_UDP_ENABLE
static void remote_udp_task(void *arg)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        sys_state_log("REMOTE_IF", "摇杆 UDP socket 创建失败");
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in srv;
    memset(&srv, 0, sizeof(srv));
    srv.sin_family      = AF_INET;
    srv.sin_port        = htons(REMOTE_UDP_PORT);
    srv.sin_addr.s_addr = htonl(INADDR_ANY);

    while (bind(sock, (struct sockaddr *)&srv, sizeof(srv)) != 0) {
        ESP_LOGW(TAG, "UDP :%d 绑定失败，1s 后重试", REMOTE_UDP_PORT);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    sys_state_log("REMOTE_IF_UP",
                  "摇杆接口已监听 UDP :%d（x/y/btn/seq，停发 %dms 即失联急停）",
                  REMOTE_UDP_PORT, CMD_TIMEOUT_MS);

    char buf[192];
    while (1) {
        struct sockaddr_in cli;
        socklen_t clen = sizeof(cli);
        int n = recvfrom(sock, buf, sizeof(buf) - 1, 0,
                         (struct sockaddr *)&cli, &clen);
        if (n <= 0) continue;
        buf[n] = 0;

        remote_axes_t axes;
        if (!parse_axes(buf, &axes)) {
            sys_state_log("REMOTE_IF", "忽略无法解析的摇杆报文: %.40s", buf);
            continue;
        }

        int64_t now_us = esp_timer_get_time();
        taskENTER_CRITICAL(&s_lock);
        s_pkt_count++;
        s_last_pkt_us = now_us;
        taskEXIT_CRITICAL(&s_lock);

        remote_if_push_axes(&axes, "udp");
    }
}
#endif

void remote_if_init(void)
{
#if REMOTE_UDP_ENABLE
    snprintf(s_transport, sizeof(s_transport), "UDP:%d", REMOTE_UDP_PORT);
    sys_state_log("REMOTE_IF_INIT",
                  "摇杆接口层启动：归一化轴 x/y -> 差速 rpm，传输=%s，满量程 %d rpm",
                  s_transport, REMOTE_MAX_RPM);
    xTaskCreate(remote_udp_task, "remote_udp", 4096, NULL, 5, NULL);
#else
    snprintf(s_transport, sizeof(s_transport), "none(custom)");
    sys_state_log("REMOTE_IF_INIT",
                  "摇杆接口层启动：remote_if_push_axes() 已就绪，占位传输关闭"
                  "（等待 ESP-NOW / 串口对接）");
#endif
}

/* ---------------- 状态查询 ---------------- */

uint32_t remote_if_packet_count(void) { return s_pkt_count; }

uint32_t remote_if_last_age_ms(void)
{
    int64_t last;
    taskENTER_CRITICAL(&s_lock);
    last = s_last_pkt_us;
    taskEXIT_CRITICAL(&s_lock);
    if (last == 0) return 0xFFFFFFFFu;
    int64_t d = (esp_timer_get_time() - last) / 1000;
    return (d < 0) ? 0 : (uint32_t)d;
}

bool remote_if_is_enabled(void)
{
#if REMOTE_UDP_ENABLE
    return true;
#else
    return false;
#endif
}

const char *remote_if_transport_name(void) { return s_transport; }
