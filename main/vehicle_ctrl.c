/*
 * vehicle_ctrl.c — 小车运动控制核心实现
 * -------------------------------------------------------
 * 四件事：
 *   1) 后台自动完成 TWAI + CANopen + ZLAC8015D 驱动器的初始化（可反复重试）；
 *   2) 提供统一的指令入口 vehicle_ctrl_submit()，网页 / ROS / 摇杆都走这里；
 *   3) RAMP_UP_MS 速度斜坡：从静止到目标线性缓起步，松键 / 急停立即归零；
 *   4) 一个 20ms 周期的看门狗任务：指令超时 / 驱动器心跳丢失 → 马上停车。
 *
 * 所有 CAN 读写都在这一个任务里串行完成，避免多个任务抢 TWAI 接收队列。
 * 因此没有电机 / 没接 CAN 线时，WiFi 与网页依然能正常工作，只是打印重试日志。
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "config.h"
#include "twai_can.h"
#include "canopen.h"
#include "zlac8015d.h"
#include "sys_state.h"
#include "vehicle_ctrl.h"
#include "drive_map.h"      /* 唯一的方向 / 转动角度映射定义 */

/* ---------------- 内部状态 ---------------- */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

/* 运行时方向校准：上电取 config.h 的默认值，网页 /calib 可在线修改。
 * 它把「逻辑左右轮速度」翻成「实际写给驱动器的速度」，是 90° 方向错位的修复点。 */
static drive_calib_t s_calib = DRIVE_CALIB_DEFAULT;

static volatile bool     s_motor_ready      = false;  /* CAN + 驱动器是否就绪 */
static volatile bool     s_safety_stopped   = false;  /* 是否因失联而停车 */
static volatile bool     s_estop_active     = false;  /* quick stop 是否已触发 */
static volatile uint32_t s_can_fail         = 0;     /* 连续 SDO 写失败次数 */
static volatile uint32_t s_cmd_count        = 0;     /* 累计收到的指令包数 */
static volatile bool     s_hb_seen          = false;
static volatile bool     s_hb_lost_logged   = false;
static volatile int64_t  s_last_try_us      = 0;     /* 上次尝试初始化 CAN 的时间 */

static int16_t    s_target_l = 0, s_target_r = 0;    /* 逻辑目标速度 */
static int16_t    s_applied_l = 0, s_applied_r = 0;  /* 已下发到 CAN 的速度 */
static int64_t    s_cmd_us = 0;                      /* 最后一条指令时间(us)，0=从未收到 */
static cmd_source_t s_cmd_src = CMD_SRC_NONE;
static char       s_cmd_tag[20] = "stop";
static bool       s_pending = false;                 /* 目标变化待下发 */

/* ---------------- 速度斜坡状态 ----------------
 * 这些变量只在 vehicle_ctrl_task 单任务里读写；供 /status 查询的几个量
 * 声明为 volatile（16/32 位访问在 Xtensa 上是原子的），无需再加自旋锁。 */
static volatile bool    s_ramp_active = false;      /* 是否正在爬坡 */
static volatile int     s_ramp_pct    = 0;          /* 0..100 完成度 */
static volatile int16_t s_out_l = 0, s_out_r = 0;   /* 当前实际下发的逻辑轮速 */
static int16_t    s_ramp_from_l = 0, s_ramp_from_r = 0;
static int16_t    s_ramp_to_l   = 0, s_ramp_to_r   = 0;
static int64_t    s_ramp_start_us     = 0;
static int64_t    s_ramp_last_send_us = 0;

/* ---------------- 小工具 ---------------- */

static int16_t clamp_rpm(int v)
{
    if (v > MAX_DRIVE_RPM)  return (int16_t)MAX_DRIVE_RPM;
    if (v < -MAX_DRIVE_RPM) return (int16_t)-MAX_DRIVE_RPM;
    return (int16_t)v;
}

/* 注：原先的 phys_left()/phys_right() 两个函数已合并到 drive_map.h 的
 * drive_map_to_phys()（static inline，零开销且带类型安全的 int16_t 语义）。
 * 合并后除了单轮极性，还支持左右通道交换，WEB / ROS 共用同一份校准。 */

const char *cmd_source_name(cmd_source_t src)
{
    switch (src) {
    case CMD_SRC_WEB:      return "WEB";
    case CMD_SRC_ROS:      return "ROS";
    case CMD_SRC_SAFETY:   return "SAFETY";
    case CMD_SRC_JOYSTICK: return "JOY";
    default:               return "NONE";
    }
}

const char *drive_dir_name(drive_dir_t dir)
{
    static const char *names[] = {
        "stop", "forward", "back", "left", "right",
        "fleft", "fright", "bleft", "bright"
    };
    int i = (int)dir;
    return (i >= 0 && i < (int)(sizeof(names) / sizeof(names[0]))) ? names[i] : "stop";
}

/* ---------------- 速度斜坡（缓起步） ----------------
 * 为什么放在这里：WEB /cmd_vel / 摇杆三条链路都在 vehicle_ctrl_submit()
 * 汇合成「逻辑目标轮速」，所以在看门狗任务下发前统一做插值，三者自动共享，
 * 不需要每个接口各写一份。急停路径 do_safety_stop() 不经过这里，直接写 0。
 *
 *   out(t) = from + (target - from) * (t - t0) / RAMP_UP_MS
 *
 * 三条规则：
 *   起步 / 目标变化  -> 以「当前输出」为 from，重新规划 3 秒线性斜坡
 *   松键 / 换向      -> 立即归零，再从 0 起步（安全优先，不做 3 秒减速）
 *   斜坡中间帧      -> 每 RAMP_STEP_MS 下发一次，且不打日志避免刷屏
 */
static void ramp_reset(void)
{
    s_ramp_active = false;
    s_ramp_pct    = 0;
    s_out_l = 0; s_out_r = 0;
    s_ramp_from_l = 0; s_ramp_from_r = 0;
    s_ramp_to_l   = 0; s_ramp_to_r   = 0;
    s_ramp_start_us     = 0;
    s_ramp_last_send_us = 0;
}

/* 返回 true = 本轮需要写一次 CAN；log_it 告诉 apply_speed 是否打 MOTOR_OUTPUT */
static bool ramp_tick(int64_t now, int16_t tgt_l, int16_t tgt_r,
                      bool force_send, int16_t *out_l, int16_t *out_r,
                      bool *log_it)
{
    /* RAMP_UP_MS 设 0 即完全关闭斜坡，行为与改动前一致 */
    if (RAMP_UP_MS <= 0) {
        s_out_l = tgt_l; s_out_r = tgt_r;
        s_ramp_active = false; s_ramp_pct = 100;
        *out_l = tgt_l; *out_r = tgt_r; *log_it = true;
        return force_send;
    }

    /* 规则 1：松键 / 目标归零 -> 立即停车 */
    if (tgt_l == 0 && tgt_r == 0) {
        bool was_moving = (s_out_l != 0 || s_out_r != 0) ||
                          (s_applied_l != 0 || s_applied_r != 0);
        ramp_reset();
        *out_l = 0; *out_r = 0; *log_it = true;
        return force_send || was_moving;
    }

    /* 规则 2：目标变化或任一车轮换向 -> 重新规划一段 3 秒线性插值 */
    bool changed = (tgt_l != s_ramp_to_l) || (tgt_r != s_ramp_to_r);
    bool flip    = (tgt_l && s_out_l && ((tgt_l ^ s_out_l) < 0)) ||
                   (tgt_r && s_out_r && ((tgt_r ^ s_out_r) < 0));
    if (changed || flip) {
        s_ramp_from_l = flip ? 0 : s_out_l;
        s_ramp_from_r = flip ? 0 : s_out_r;
        s_ramp_to_l   = tgt_l;
        s_ramp_to_r   = tgt_r;
        s_ramp_start_us = now;
        s_ramp_last_send_us = now;
        s_ramp_active = true;
        s_ramp_pct = 0;
        if (flip) { s_out_l = 0; s_out_r = 0; }
        sys_state_log("RAMP_START",
                      "缓起步 %+d/%+d -> %+d/%+d rpm 用时 %dms 每 %dms 一帧",
                      (int)s_ramp_from_l, (int)s_ramp_from_r,
                      (int)tgt_l, (int)tgt_r, RAMP_UP_MS, RAMP_STEP_MS);
        *out_l = s_out_l; *out_r = s_out_r; *log_it = true;
        return true;
    }

    /* 规则 3：稳态，目标没变 -> 不重复写 CAN（沿用原有心跳不刷总线的设计） */
    if (!s_ramp_active) {
        *out_l = tgt_l; *out_r = tgt_r; *log_it = true;
        return force_send;
    }

    /* 规则 4：线性插值 */
    int64_t elapsed = now - s_ramp_start_us;
    int64_t total   = (int64_t)RAMP_UP_MS * 1000;
    if (elapsed >= total) {
        s_out_l = tgt_l; s_out_r = tgt_r;
        s_ramp_active = false; s_ramp_pct = 100;
        s_ramp_last_send_us = now;
        sys_state_log("RAMP_DONE", "缓起步完成 L=%+d R=%+d rpm",
                      (int)tgt_l, (int)tgt_r);
        *out_l = s_out_l; *out_r = s_out_r; *log_it = true;
        return true;
    }
    float p = (float)elapsed / (float)total;
    s_out_l = (int16_t)(s_ramp_from_l + (tgt_l - s_ramp_from_l) * p);
    s_out_r = (int16_t)(s_ramp_from_r + (tgt_r - s_ramp_from_r) * p);
    s_ramp_pct = (int)(p * 100.0f);
    *out_l = s_out_l; *out_r = s_out_r;
    *log_it = false;     /* 中间帧只写 CAN，不产生状态日志 */

    if (now - s_ramp_last_send_us >= (int64_t)RAMP_STEP_MS * 1000) {
        s_ramp_last_send_us = now;
        return true;
    }
    return false;
}

/* ---------------- CAN / 电机初始化 ---------------- */

static bool try_init_can(void)
{
    sys_state_log("CAN_INIT",
                  "初始化 TWAI %dKbps (TX=GPIO%d RX=GPIO%d) 与驱动器 node=%d ...",
                  CAN_BAUDRATE_KBPS, (int)TWAI_TX_GPIO, (int)TWAI_RX_GPIO,
                  MOTOR_NODE_ID);

    if (!twai_can_init()) {
        sys_state_log("CAN_INIT", "TWAI 节点创建失败，%dms 后重试", CAN_RETRY_INTERVAL_MS);
        return false;
    }
    if (!motor_init(MOTOR_NODE_ID)) {
        sys_state_log("CAN_INIT",
                      "驱动器无应答（查 24V 电源 / CANH-CANL / 120Ω 终端 / 共地），%dms 后重试",
                      CAN_RETRY_INTERVAL_MS);
        twai_can_deinit();      /* 拆掉节点，下次从干净状态重建 */
        return false;
    }

    /* 上电后强制静止，防止驱动器保存过旧的目标速度 */
    (void)motor_set_speed(0, 0);
    s_motor_ready    = true;
    s_can_fail       = 0;
    s_estop_active   = false;
    s_hb_seen        = false;
    s_applied_l      = 0;
    s_applied_r      = 0;
    ramp_reset();          /* 重新初始化后从 0 开始缓起步 */
    s_last_try_us    = esp_timer_get_time();

    sys_state_log("MOTOR_READY",
                 "驱动器已使能（速度模式，心跳 %dms），初始 L=0 R=0",
                 HEARTBEAT_INTERVAL_MS);
    return true;
}

/* ---------------- 把速度下发给电机 ---------------- */

static void apply_speed(int16_t l, int16_t r, bool log_it)
{
    if (!s_motor_ready) return;

    /* 若当前处于 quick stop 急停态且来了非零新指令，先恢复使能 */
    if (s_estop_active && (l != 0 || r != 0)) {
        bool ok = motor_release_estop(MOTOR_NODE_ID);
        sys_state_log("ESTOP_RELEASE", "收到新指令，解除急停恢复使能 (%s)",
                      ok ? "成功" : "失败");
        s_estop_active = false;
    }

    /* 逻辑轮速 -> 物理下发轮速：默认把右轮取反，抵掉镜像安装的极性差。
     * 这一步对网页 /drive 和 ROS /cmd_vel 同时生效，是本次方向修复的落点。 */
    drive_calib_t calib;
    taskENTER_CRITICAL(&s_lock);
    calib = s_calib;
    taskEXIT_CRITICAL(&s_lock);

    int16_t pl, pr;
    drive_map_to_phys(l, r, &calib, &pl, &pr);

    bool ok = motor_set_speed(pl, pr);
    s_applied_l = l;
    s_applied_r = r;

    if (ok) {
        s_can_fail = 0;
    } else {
        s_can_fail++;
    }

    /* 斜坡中间帧（每 50ms 一帧）不打日志，只在起步 / 到达 / 稳态变化时打，
     * 否则 3 秒斜坡会刷 60 行 MOTOR_OUTPUT。CAN 失败计数仍然每帧统计。 */
    if (log_it) {
        sys_state_log("MOTOR_OUTPUT",
                      "逻辑 L=%+d R=%+d -> 物理 %+d/%+d rpm | w=%+d%% | "
                      "L反%d R反%d 交换%d | %s",
                      (int)l, (int)r, (int)pl, (int)pr,
                      (int)(drive_map_turn_w(l, r, MAX_DRIVE_RPM) * 100.0f),
                      calib.invert_left ? 1 : 0, calib.invert_right ? 1 : 0,
                      calib.swap ? 1 : 0,
                      ok ? "CAN OK" : "CAN 无应答");
    }

    /* 连续多次写失败 → 判定总线掉线，回到初始化重试流程 */
    if (s_can_fail >= CAN_FAIL_THRESHOLD) {
        sys_state_log("CAN_LOST",
                      "连续 %u 次 SDO 写失败，判定 CAN 总线掉线，将自动重新初始化",
                      (unsigned)s_can_fail);
        s_motor_ready = false;
        s_can_fail = 0;
        s_hb_seen = false;
        twai_can_deinit();
        s_last_try_us = esp_timer_get_time();
    }
}

/* ---------------- 失效保护：立即停车 ---------------- */

static void do_safety_stop(const char *reason)
{
    int16_t old_l, old_r;
    uint32_t age_ms;
    const char *src;
    int64_t last_us;
    int64_t now = esp_timer_get_time();   /* 时间取自临界区外 */

    taskENTER_CRITICAL(&s_lock);
    old_l    = s_target_l;
    old_r    = s_target_r;
    src      = cmd_source_name(s_cmd_src);
    last_us  = s_cmd_us;
    s_target_l = 0;
    s_target_r = 0;
    s_pending  = false;
    s_cmd_src  = CMD_SRC_SAFETY;
    snprintf(s_cmd_tag, sizeof(s_cmd_tag), "safety_stop");
    s_safety_stopped = true;
    taskEXIT_CRITICAL(&s_lock);

    /* 急停必须绕过斜坡：把当前输出与插值状态一起清零，
     * 否则恢复时会从旧速度继续往上爬。 */
    ramp_reset();

    age_ms = (last_us > 0) ? (uint32_t)((now - last_us) / 1000) : 0;
    sys_state_log("SAFETY_STOP",
                  "原因=%s | 最后指令源=%s L=%d R=%d 已失联 %ums（阈值 %ums）",
                  reason, src, (int)old_l, (int)old_r,
                  (unsigned)age_ms, (unsigned)CMD_TIMEOUT_MS);

    if (s_motor_ready) {
        /* 先清目标速度，再触发 DS402 quick stop 立即制动 */
        bool ok1 = motor_set_speed(0, 0);
#if USE_QUICK_STOP_ON_TIMEOUT
        bool ok2 = motor_estop(MOTOR_NODE_ID);
        if (ok2) s_estop_active = true;
#else
        bool ok2 = true;
#endif
        s_applied_l = 0;
        s_applied_r = 0;
        if (!ok1 || !ok2) {
            s_can_fail++;
            sys_state_log("SAFETY_STOP", "急停帧下发失败，可能总线已掉线（已记录失败次数）");
        }
        sys_state_log("MOTOR_OUTPUT",
                      "急停完成 L=0 R=0 %s",
                      s_estop_active ? "(quick stop 已激活)" : "(目标速度归零)");
    }
}

/* ---------------- 对外指令入口 ---------------- */

void vehicle_ctrl_submit(cmd_source_t src, int16_t left_rpm, int16_t right_rpm,
                         const char *tag)
{
    int16_t l = clamp_rpm(left_rpm);
    int16_t r = clamp_rpm(right_rpm);
    int64_t now = esp_timer_get_time();
    bool changed, was_safety;
    uint32_t cnt;
    char tag_copy[20];

    taskENTER_CRITICAL(&s_lock);
    changed    = (l != s_target_l) || (r != s_target_r) || (src != s_cmd_src);
    was_safety = s_safety_stopped;
    s_target_l = l;
    s_target_r = r;
    s_cmd_src  = src;
    s_cmd_us   = now;              /* 刷新失联看门狗 */
    s_cmd_count++;
    cnt = s_cmd_count;
    snprintf(s_cmd_tag, sizeof(s_cmd_tag), "%s", tag ? tag : "stop");
    snprintf(tag_copy, sizeof(tag_copy), "%s", s_cmd_tag);
    /* 从失联急停恢复：只有来了非零指令才解除安全停机标记并强制重新下发 */
    if (was_safety && (l != 0 || r != 0)) {
        s_safety_stopped = false;
        changed = true;
    }
    if (changed) s_pending = true;
    taskEXIT_CRITICAL(&s_lock);

    /* 状态打印：默认只在指令内容/来源变化时打，重复心跳不刷屏
     * （想看每一条指令包，把 config.h 的 LOG_EVERY_CMD 改成 1） */
#if LOG_EVERY_CMD
    if (1) {
#else
    if (changed) {
#endif
        const char *ev = (l == 0 && r == 0) ? "CMD_STOP"
                       : (src == CMD_SRC_ROS)      ? "CMD_ROS"
                       : (src == CMD_SRC_JOYSTICK) ? "CMD_JOY"
                       : "CMD_WEB";
        sys_state_log(ev,
                      "收到控制指令 来源=%s 方向=%s L=%+d R=%+d rpm 第%u包（看门狗已刷新）",
                      cmd_source_name(src), tag_copy,
                      (int)l, (int)r, (unsigned)cnt);
    }
}

void vehicle_ctrl_submit_dir(cmd_source_t src, drive_dir_t dir, int16_t rpm)
{
    int max_rpm = clamp_rpm(rpm);

    /* 8 个方向不再硬编码左右轮速度，而是统一用归一化 (v, w) 描述：
     *   v = 线速度（前进正），w = 转向角速度（右转正）
     *   L = (v+w)*V, R = (v-w)*V    —— 与网页 compute()、drive_map.h 完全一致
     * 这样「转动角度关系」只有一个定义，改 DRIVE_TURN_GAIN 即可整体调整。
     * 斜向仍取 v=±0.5 / w=±0.5，结果与原来的 (0,±V)/(±V,0) 完全相同。 */
    float v = 0.0f, w = 0.0f;
    switch (dir) {
    case DIR_FORWARD: v =  1.0f; w =  0.0f;                    break;
    case DIR_BACK:    v = -1.0f; w =  0.0f;                    break;
    case DIR_LEFT:    v =  0.0f; w = -DRIVE_TURN_GAIN;         break; /* 原地左转 */
    case DIR_RIGHT:   v =  0.0f; w =  DRIVE_TURN_GAIN;         break; /* 原地右转 */
    case DIR_FLEFT:   v =  0.5f; w = -0.5f * DRIVE_TURN_GAIN;  break; /* 左前弧线 */
    case DIR_FRIGHT:  v =  0.5f; w =  0.5f * DRIVE_TURN_GAIN;  break; /* 右前弧线 */
    case DIR_BLEFT:   v = -0.5f; w =  0.5f * DRIVE_TURN_GAIN;  break; /* 左后弧线 */
    case DIR_BRIGHT:  v = -0.5f; w = -0.5f * DRIVE_TURN_GAIN;  break; /* 右后弧线 */
    default:          v =  0.0f; w =  0.0f;                    break;
    }

    int16_t l, r;
    drive_map_mix(v, w, (int)max_rpm, &l, &r);
    vehicle_ctrl_submit(src, l, r, drive_dir_name(dir));
}

/* ---------------- 运行时方向校准（网页 /calib 用） ---------------- */

void vehicle_ctrl_set_calib(bool invert_left, bool invert_right, bool swap)
{
    drive_calib_t c;
    taskENTER_CRITICAL(&s_lock);
    s_calib.invert_left  = invert_left;
    s_calib.invert_right = invert_right;
    s_calib.swap         = swap;
    c = s_calib;
    s_pending = true;      /* 立刻按新校准重新下发一次当前目标 */
    taskEXIT_CRITICAL(&s_lock);

    sys_state_log("CALIB_CHANGE",
                  "方向校准已更新：左轮反相=%d 右轮反相=%d 左右通道交换=%d"
                  "（当前目标速度将立即按新映射重发）",
                  c.invert_left ? 1 : 0, c.invert_right ? 1 : 0, c.swap ? 1 : 0);
}

void vehicle_ctrl_get_calib(bool *invert_left, bool *invert_right, bool *swap)
{
    drive_calib_t c;
    taskENTER_CRITICAL(&s_lock);
    c = s_calib;
    taskEXIT_CRITICAL(&s_lock);
    if (invert_left)  *invert_left  = c.invert_left;
    if (invert_right) *invert_right = c.invert_right;
    if (swap)         *swap         = c.swap;
}

void vehicle_ctrl_emergency_stop(const char *reason)
{
    taskENTER_CRITICAL(&s_lock);
    s_target_l = 0;
    s_target_r = 0;
    s_cmd_us   = esp_timer_get_time();
    s_cmd_src  = CMD_SRC_SAFETY;
    snprintf(s_cmd_tag, sizeof(s_cmd_tag), "manual_stop");
    s_pending  = true;
    taskEXIT_CRITICAL(&s_lock);

    sys_state_log("CMD_STOP", "手动急停请求：%s（目标速度立即归零）",
                  reason ? reason : "网页按钮");
    /* 实际 CAN 下发由看门狗任务在 ≤20ms 内完成，避免与 CAN 任务并发访问总线 */
}

/* ---------------- 状态查询 ---------------- */

bool     vehicle_ctrl_is_motor_ready(void)    { return s_motor_ready; }
bool     vehicle_ctrl_is_estop(void)          { return s_estop_active; }
bool     vehicle_ctrl_is_safety_stopped(void) { return s_safety_stopped; }
bool     vehicle_ctrl_is_heartbeat_alive(void){ return hb_is_alive(MOTOR_NODE_ID); }
uint32_t vehicle_ctrl_cmd_count(void)         { return s_cmd_count; }
uint32_t vehicle_ctrl_timeout_ms(void)        { return CMD_TIMEOUT_MS; }
uint32_t vehicle_ctrl_ramp_ms(void)           { return RAMP_UP_MS; }

void vehicle_ctrl_get_ramp(bool *active, int *pct, int16_t *out_l, int16_t *out_r)
{
    /* 这几个量都是 volatile 且为 16/32 位原子访问，直接读即可 */
    if (active) *active = s_ramp_active;
    if (pct)    *pct    = s_ramp_pct;
    if (out_l)  *out_l  = s_out_l;
    if (out_r)  *out_r  = s_out_r;
}

void vehicle_ctrl_get_cmd(int16_t *l, int16_t *r, uint32_t *age_ms,
                          cmd_source_t *src, char *tag, size_t tag_sz)
{
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_lock);
    if (l)   *l = s_target_l;
    if (r)   *r = s_target_r;
    if (src) *src = s_cmd_src;
    if (tag && tag_sz) snprintf(tag, tag_sz, "%s", s_cmd_tag);
    if (age_ms) {
        if (s_cmd_us == 0) {
            *age_ms = 0xFFFFFFFFu;      /* 从未收到过指令 */
        } else {
            int64_t d = (now - s_cmd_us) / 1000;
            *age_ms = (d < 0) ? 0 : (uint32_t)d;
        }
    }
    taskEXIT_CRITICAL(&s_lock);
}

/* ---------------- 看门狗 / 控制任务 ---------------- */

static void vehicle_ctrl_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();

    sys_state_log("CTRL_TASK",
                  "运动控制任务已启动：周期=%dms 缓起步=%dms 失联=%dms 心跳=%dms",
                  CTRL_TASK_PERIOD_MS, RAMP_UP_MS, CMD_TIMEOUT_MS,
                  HEARTBEAT_TIMEOUT_MS);

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CTRL_TASK_PERIOD_MS));
        int64_t now = esp_timer_get_time();

        /* --- 1) 电机未就绪：后台重试初始化，不碰 CAN 下发 --- */
        if (!s_motor_ready) {
            if (now - s_last_try_us >= (int64_t)CAN_RETRY_INTERVAL_MS * 1000) {
                s_last_try_us = now;
                try_init_can();
            }
            continue;
        }

        /* --- 2) 清空 TWAI 接收队列并喂驱动器心跳 --- */
        twai_can_frame_t msg;
        while (twai_can_recv(&msg, 0)) {
            if (msg.identifier == (0x700u + MOTOR_NODE_ID)) {
                hb_feed(MOTOR_NODE_ID);
            }
        }

#if ENABLE_HEARTBEAT
        /* --- 3) 驱动器心跳丢失 = CAN 侧信号丢失 → 立即停车 --- */
        bool alive = hb_is_alive(MOTOR_NODE_ID);
        if (alive) {
            if (!s_hb_seen) {
                s_hb_seen = true;
                sys_state_log("HB_RECOVER", "已收到驱动器心跳 (0x%03X)，心跳监控生效",
                              0x700u + MOTOR_NODE_ID);
            } else if (s_hb_lost_logged) {
                s_hb_lost_logged = false;
                sys_state_log("HB_RECOVER", "驱动器心跳恢复，可重新接受运动指令");
            }
        } else if (s_hb_seen) {
            if (!s_hb_lost_logged) {
                s_hb_lost_logged = true;
                sys_state_log("HB_LOST", "超过 %dms 未收到驱动器心跳，触发安全停车",
                              HEARTBEAT_TIMEOUT_MS);
            }
            bool safety;
            taskENTER_CRITICAL(&s_lock);
            safety = s_safety_stopped;
            taskEXIT_CRITICAL(&s_lock);
            if (!safety) do_safety_stop("驱动器心跳丢失");
        }
#endif

        /* --- 4) 指令失联超时 → 立即停车 --- */
        bool have_cmd, timed_out, safety;
        taskENTER_CRITICAL(&s_lock);
        have_cmd  = (s_cmd_us > 0);
        timed_out = have_cmd &&
                    ((now - s_cmd_us) > (int64_t)CMD_TIMEOUT_MS * 1000);
        safety    = s_safety_stopped;
        taskEXIT_CRITICAL(&s_lock);

        if (timed_out && !safety) {
            do_safety_stop("控制指令超时未收到新指令");
            continue;   /* 本轮不再下发任何速度 */
        }

        /* --- 5) 速度斜坡 -> 下发（重复心跳、斜坡稳态都不会重复写 CAN） --- */
        bool pending;
        int16_t tgt_l = 0, tgt_r = 0;
        taskENTER_CRITICAL(&s_lock);
        pending   = s_pending;
        tgt_l     = s_target_l;
        tgt_r     = s_target_r;
        s_pending = false;
        safety    = s_safety_stopped;
        taskEXIT_CRITICAL(&s_lock);

        if (safety) continue;   /* 失联停车态：不下发，等新指令唤醒 */

        /* quick stop 之后的第一条非零指令先恢复使能：
         * 斜坡第一帧往往是 0，若留给 apply_speed() 判断会晚 50ms 才解除。 */
        if (s_estop_active && (tgt_l != 0 || tgt_r != 0)) {
            bool ok = motor_release_estop(MOTOR_NODE_ID);
            s_estop_active = false;
            sys_state_log("ESTOP_RELEASE", "收到新指令，解除急停恢复使能 (%s)",
                          ok ? "成功" : "失败");
        }

        int16_t out_l, out_r;
        bool log_it = false;
        if (ramp_tick(now, tgt_l, tgt_r, pending, &out_l, &out_r, &log_it)) {
            apply_speed(out_l, out_r, log_it);
        }
    }
}

void vehicle_ctrl_init(void)
{
    sys_state_log("VEHICLE_INIT",
                  "运动控制层初始化：CANopen 速度模式 / WEB+ROS+JOY 共用指令通道 / "
                  "缓起步 %dms / 失联 %dms 急停",
                  RAMP_UP_MS, CMD_TIMEOUT_MS);
    xTaskCreate(vehicle_ctrl_task, "vehicle_ctrl", 6144, NULL, 8, NULL);
}
