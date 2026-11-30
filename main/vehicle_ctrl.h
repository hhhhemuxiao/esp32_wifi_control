#pragma once
/*
 * vehicle_ctrl.h — 小车运动控制核心（命令仲裁 + 失效保护 + CAN 电机驱动）
 * -------------------------------------------------------
 * 这是整个小车固件的"运动大脑"，位于 CAN 驱动层之上、各通信接口之下：
 *
 *     网页 /drive ──┐
 *     ROS  /cmd_vel ─┼──> vehicle_ctrl_submit() ──> [命令状态 + 时间戳]
 *     预留其它来源 ──┘                                    │
 *                                          vehicle_ctrl_task (20ms)
 *                                                       │
 *                          ┌──── 超时 / 心跳丢失 ──> 立即急停
 *                          └──── 目标变化 ──> drive_map_to_phys()（方向校准）
 *                                              └─> motor_set_speed() ──> CANopen ──> TWAI
 *
 * 【方向修复点】逻辑左右轮速度在 apply_speed() 里经 drive_map_to_phys()
 * 转为实际下发给 60FFh sub03 的值。两轮镜像安装时右轮极性相反（默认
 * MOTOR_RIGHT_INVERT=1），不修就会出现「按前进变右转、按右变前进」。
 *
 * 【失联保护】任何来源的指令都会刷新一个时间戳。超过 CMD_TIMEOUT_MS
 * 没有新指令，看门狗立刻把左右轮目标速度归零并（可选）触发 quick stop。
 * 网页端每 100ms 重复上报当前按键状态作为心跳，因此正常操控不会误停；
 * 一旦关闭页面、切后台、断网，最迟 ~370ms 内小车停下。
 *
 * 【ROS 预留】未来接 micro-ROS / rosbridge 时，只需在订阅回调里调用
 * ros_if_push_twist()（它会转成左右轮速度再调本模块的 submit），
 * 本模块与 CAN 层完全不用改。
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* 指令来源：状态打印与 /status 里用它区分是谁在下命令 */
typedef enum {
    CMD_SRC_NONE    = 0,
    CMD_SRC_WEB      = 1,  /* 网页键盘 / 方向按钮 */
    CMD_SRC_ROS      = 2,  /* ROS 接口（cmd_vel） */
    CMD_SRC_SAFETY   = 3,  /* 失效保护内部产生 */
    CMD_SRC_JOYSTICK = 4,  /* 外部 ESP32 + 摇杆（remote_if） */
} cmd_source_t;

/* 语义化方向（submit_dir 用；网页端也可直接传左右轮速度） */
typedef enum {
    DIR_STOP = 0,
    DIR_FORWARD, DIR_BACK, DIR_LEFT, DIR_RIGHT,
    DIR_FLEFT, DIR_FRIGHT, DIR_BLEFT, DIR_BRIGHT,
} drive_dir_t;

/* 启动运动控制任务（内部完成 TWAI 初始化、电机使能、看门狗）。
 * 非阻塞：CAN 没接好时会在后台每 CAN_RETRY_INTERVAL_MS 自动重试，
 * 不会像独立 demo 那样卡住 app_main，WiFi/Web 功能始终可用。 */
void vehicle_ctrl_init(void);

/* 提交一条速度指令（左右轮 r/min，正值=前进）。
 * src 标记来源，tag 是给日志/网页看的可读方向名（如 "forward"）。
 * 会刷新失联看门狗时间戳；内容没变化时只刷新时间戳、不重复下发 CAN 帧。 */
void vehicle_ctrl_submit(cmd_source_t src, int16_t left_rpm, int16_t right_rpm,
                         const char *tag);

/* 按语义方向提交（内部用 drive_map.h 的 v/w 差速公式），便于 CLI / 将来其它接口复用 */
void vehicle_ctrl_submit_dir(cmd_source_t src, drive_dir_t dir, int16_t rpm);

/* 运行时方向校准：不下发时不会重新编译就能修正「前进变转向 / 转向变前进」。
 * 上电默认值来自 config.h 的 MOTOR_*_INVERT / MOTOR_CHANNEL_SWAP。
 * 修改后会把当前目标速度按新映射立即重发一次。 */
void vehicle_ctrl_set_calib(bool invert_left, bool invert_right, bool swap);
void vehicle_ctrl_get_calib(bool *invert_left, bool *invert_right, bool *swap);

/* 网页"急停"按钮：立即把目标清零（不走 quick stop，保持驱动器使能） */
void vehicle_ctrl_emergency_stop(const char *reason);

/* ---------- 状态查询（供 /status 页面） ---------- */
bool        vehicle_ctrl_is_motor_ready(void);      /* CAN + 驱动器是否已就绪 */
bool        vehicle_ctrl_is_estop(void);            /* 是否处于 quick stop 急停态 */
bool        vehicle_ctrl_is_safety_stopped(void);   /* 是否因失联而停车 */
bool        vehicle_ctrl_is_heartbeat_alive(void);  /* 驱动器心跳是否在线 */
uint32_t    vehicle_ctrl_cmd_count(void);           /* 累计收到的指令包数（含心跳） */
uint32_t    vehicle_ctrl_timeout_ms(void);          /* 失联超时阈值 */

/* 取当前指令状态；age_ms 为距最后一条指令的时间，从未收到时为 0xFFFFFFFF */
void        vehicle_ctrl_get_cmd(int16_t *l, int16_t *r, uint32_t *age_ms,
                                 cmd_source_t *src, char *tag, size_t tag_sz);

/* 取速度斜坡的实时状态（供 /status 与网页结果框显示缓起步进度）：
 * active=是否正在爬坡，pct=0..100 完成度，out_l/out_r=当前实际下发的逻辑轮速。 */
void        vehicle_ctrl_get_ramp(bool *active, int *pct,
                                  int16_t *out_l, int16_t *out_r);
uint32_t    vehicle_ctrl_ramp_ms(void);   /* 斜坡总时长配置值 */

const char *cmd_source_name(cmd_source_t src);
const char *drive_dir_name(drive_dir_t dir);
