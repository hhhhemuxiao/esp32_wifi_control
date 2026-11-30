#pragma once

#include <stdint.h>
#include "driver/gpio.h"

/* ------------------------------------------------------------------ *
 *  用户可改的配置（改这里即可，不用动业务逻辑）
 * ------------------------------------------------------------------ */

/* 电机驱动器节点地址（出厂默认 1），范围 1~127 */
#define MOTOR_NODE_ID           1

/* CAN 波特率（出厂默认 500K） */
#define CAN_BAUDRATE_KBPS       500

/* 调试日志：1=每发一帧 CAN 都在串口打印 id/长度/数据；0=关闭（减少刷屏）。
 * 本工程会周期性下发速度指令，默认关闭逐帧日志；状态变化由 sys_state 统一打印。
 * 排查 CAN 通讯时改成 1 即可看到每一帧 SDO。 */
#define CAN_LOG_TX              0

/* ESP32 TWAI 引脚（按你的板子实际接线改）
 * 注意：本项目 sdkconfig 的目标芯片是 ESP32-S3，S3 只有 GPIO0~21、GPIO26~48，
 *       不存在 GPIO22~25，所以默认改用 GPIO4/GPIO5（S3 与经典 ESP32 上都可用）。 */
#define TWAI_TX_GPIO            GPIO_NUM_4
#define TWAI_RX_GPIO            GPIO_NUM_5

/* 速度模式运动参数（单位 ms，范围 0~32767） */
#define ACCEL_TIME_MS           100     /* 对象 6083h 加速时间 */
#define DECEL_TIME_MS           100     /* 对象 6084h 减速时间 */

/* 心跳：1=开启驱动器心跳监控（会写 1017h=1000 -> 500ms）；0=关闭 */
#define ENABLE_HEARTBEAT        1
#define HEARTBEAT_INTERVAL_MS   500     /* 与下面 1017h 数值保持一致 */
#define HEARTBEAT_TIMEOUT_MS    1500    /* 超过此时间未收到心跳则判掉线 */

/* SDO 等待应答超时（ms） */
#define SDO_TIMEOUT_MS          100

/* 示例默认目标速度（r/min，范围 ±1000） */
#define DEFAULT_SPEED_RPM       100

/* ------------------------------------------------------------------ *
 *  小车运动控制 / 失效保护（本次新增）
 * ------------------------------------------------------------------ */

/* 网页键盘控制的默认速度与目标速度上限（r/min）。
 * 首次调试建议保持 100 以下，确认轮子转向正确后再调大。 */
#define DEFAULT_DRIVE_RPM       100
#define MAX_DRIVE_RPM           300

/* 【失联保护】超过这个时间没收到任何来源（网页 / ROS）的控制指令，
 * 立即触发急停。网页端会每 100ms 重复上报当前按键状态作为心跳，
 * 所以正常操作时不会误触发；一旦浏览器关闭、切后台、网络断开，
 * 最迟 CMD_TIMEOUT_MS + CTRL_TASK_PERIOD_MS 内电机就会停下。 */
#define CMD_TIMEOUT_MS          350
#define CTRL_TASK_PERIOD_MS     20      /* 看门狗任务检查周期 */

/* ------------------------------------------------------------------ *
 *  【速度斜坡 / 缓起步】解决「按前进瞬间从 0 跳到 100 rpm」的冲击
 * ------------------------------------------------------------------ *
 * 实现位置：vehicle_ctrl.c 的 ramp_tick()（看门狗任务内，20ms 调一次）。
 * 规则：
 *   - 从当前实际输出线性插值到目标，用时 RAMP_UP_MS（默认 3000ms）；
 *     目标变化时以「当前输出」为新起点重新规划，所以中途改速度也平滑。
 *   - 松键 / 目标为 0 / 换向 / 失联急停：立即归零，不走斜坡（安全优先）。
 *   - 斜坡期间每 RAMP_STEP_MS 下发一帧 CAN，避免 50Hz SDO 风暴；
 *     只在「起步 / 到达目标」打状态日志，中间帧不刷屏。
 *   - WEB / ROS / 摇杆三条链路共用同一套斜坡，因为都在 vehicle_ctrl_submit()
 *     之后汇合；急停路径绕过斜坡直接写 0。
 * 想调快就减小 RAMP_UP_MS，想彻底关掉把它设成 0 即可。
 */
#define RAMP_UP_MS              3000
#define RAMP_STEP_MS            50

/* ------------------------------------------------------------------ *
 *  【外部摇杆 / 另一台 ESP32 信号接收接口】
 * ------------------------------------------------------------------ *
 * 接收端统一入口 remote_if_push_axes()，当前占位传输是 UDP :9091。
 * 报文 {"x":-1..1,"y":-1..1,"btn":0,"seq":123}，必须 10~20Hz 持续发，
 * 停发同样会触发 vehicle_ctrl 的 350ms 失联急停。
 * 换 ESP-NOW / 串口 / BLE 时只需替换 transport，运动层不用改。
 */
#define REMOTE_UDP_ENABLE       1
#define REMOTE_UDP_PORT         9091
#define REMOTE_MAX_RPM          150     /* 摇杆满量程对应的轮速上限 (r/min) */
#define REMOTE_DEADZONE         0.08f   /* 摇杆中心死区，抑制零漂 */

/* 1 = 失联/心跳丢失时用 DS402 quick stop(控制字 0x02) 立即制动；
 * 0 = 只把目标速度写成 0（按 6084h 减速斜坡停车，较柔和）。
 * quick stop 后收到新指令会自动写 0x0F 恢复使能。 */
#define USE_QUICK_STOP_ON_TIMEOUT  1

/* ------------------------------------------------------------------ *
 *  【方向校准 / 转动角度关系】本次实测修正（2026-11-05）
 * ------------------------------------------------------------------ *
 * 现象：网页按「右」小车却向前走，按「前进」小车却原地右转。
 *
 * 诊断：两轮是镜像安装的，ZLAC8015D 把 60FFh sub03 高 16 位（右轮）的
 *       「正转」在车体上解释成了后退，即 逻辑 (L,R) -> 物理 (L,-R)。
 *       代入差速运动学（B=轮距、V=速度上限）：
 *         车体线速度 v = (pL+pR)/2 -> (L-R)/2 =  turn·V   ← 按「右」才前进
 *         车体角速度 ω = (pR-pL)/B -> -(L+R)/B = -lin·V   ← 按「前进」才转向
 *       等于把「前进轴」和「转向轴」互换了 90°，与两个实测现象完全吻合，
 *       而网页的方向表 / ROS 的差速公式本身都是对的。
 *
 * 修复：下发前把右轮目标速度取反（MOTOR_RIGHT_INVERT=1），驱动器再反一次
 *       就还原成 (L,R)。这一层在 vehicle_ctrl.c 的 apply_speed() 里，
 *       网页 /drive 与 ROS /cmd_vel 两条链路自动同时生效。
 *
 * 现场若仍不对，不用重新烧录：控制台「方向校准」卡片可实时切换下面三项，
 * 校准满意后把结论写回这里作为上电默认值即可。
 *   - MOTOR_LEFT_INVERT / MOTOR_RIGHT_INVERT : 单独翻转某一轮极性
 *   - MOTOR_CHANNEL_SWAP : 左右轮接到了对方的通道，或左右转整体反了
 * 注：在差速模型里「交换左右通道」与「转向符号取反」数学等价（都是交换
 *     L/R），所以只留一个开关，不要两个都开。
 */
#define MOTOR_LEFT_INVERT       0
#define MOTOR_RIGHT_INVERT      1   /* ← 本次修正：右轮极性反相 */
#define MOTOR_CHANNEL_SWAP      0

/* 转向差速权重 0.2~1.0，即「转动角度关系」的强度：
 *   1.0 = 一轮全速 / 一轮反转（原地转，转弯半径最小）
 *   0.5 = 内外轮 1:3 的缓弧线（转弯半径更大）
 * 作为网页「转向强度」滑块默认值，也是 vehicle_ctrl_submit_dir() 的系数。
 * 网页滑块只影响网页这一路；ROS 的 angular.z 本身就是角速度，不再乘它。 */
#define DRIVE_TURN_GAIN         1.0f

/* CAN 连续写失败多少次判定总线掉线，并触发重新初始化 */
#define CAN_FAIL_THRESHOLD      3
#define CAN_RETRY_INTERVAL_MS   2000

/* 1 = 每条控制指令都打印状态（含重复心跳，调试用，会刷屏）
 * 0 = 只在指令内容/来源发生变化时打印（推荐，符合"状态改变时打印"） */
#define LOG_EVERY_CMD           0

/* ------------------------------------------------------------------ *
 *  ROS 接口预留（本次新增）
 * ------------------------------------------------------------------ */

/* 当前预留的占位传输：UDP 端口接收 geometry_msgs/Twist 风格的
 * linear.x / angular.z。将来接 micro-ROS / rosbridge 时把这里关掉，
 * 直接调用 ros_if_push_twist() 即可，运动控制层无需改动。
 * 注意：该 UDP 端口无鉴权，仅建议在可信局域网内使用。 */
#define ROS_UDP_ENABLE          1
#define ROS_UDP_PORT            9090

/* twist -> 左右轮差速换算所需的小车几何参数（按实车修改） */
#define ROS_WHEEL_BASE_M        0.40f   /* 左右轮距 (m) */
#define ROS_WHEEL_RADIUS_M      0.10f   /* 轮半径 (m) */
#define ROS_MAX_LINEAR_MPS      0.60f   /* 线速度上限 (m/s) */
#define ROS_MAX_ANGULAR_RPS     2.00f   /* 角速度上限 (rad/s) */
#define ROS_MAX_RPM             MAX_DRIVE_RPM  /* 换算后 RPM 上限 */

/* ROS 方向约定（REP-103）：angular.z > 0 = 逆时针 = 左转。
 * 网页侧 turn > 0 = 右转，两者符号相反；转换集中在 drive_map.h 里做，
 * 业务层不要再各自取反。若 ROS 端实测「左转指令车往右拐」，把它改成 -1.0f。 */
#define ROS_ANGULAR_SIGN        (+1.0f)
