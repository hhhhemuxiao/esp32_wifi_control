#pragma once
/*
 * remote_if.h — 外部 ESP32 + 摇杆信号接收接口（预留层）
 * -------------------------------------------------------
 * 目标：另一台 ESP32 接一个双轴摇杆作为遥控器，本固件留出一个**与传输方式无关**
 * 的接收入口 remote_if_push_axes()。运动控制层、CAN 层、网页、ROS 都不用改。
 *
 * 【分层，与 ROS 接口完全对称】
 *   摇杆 ESP32  --UDP/ESP-NOW/串口-->  remote_if_push_axes()
 *        -> 死区 / 限幅 / 方向映射 -> vehicle_ctrl_submit(CMD_SRC_JOYSTICK, L, R)
 *        -> 3 秒缓起步 -> 失联看门狗 -> CANopen -> ZLAC8015D
 *
 * 【坐标约定（与网页 compute() 一致）】
 *   y : 纵轴，前推为 +1，后拉为 -1
 *   x : 横轴，右推为 +1，左推为 -1
 *   归一化混合 L=(y+x)*V, R=(y-x)*V，V=REMOTE_MAX_RPM
 *   因此「右转」时 x>0 -> L>R，与网页 w>0=右转相同。
 *
 * 【当前占位传输】UDP :9091，UTF-8，一包一条，10~20Hz
 *   JSON : {"x":0.35,"y":0.80,"btn":0,"seq":123}
 *          也接受别名 jx / jy / turn / fwd；btn 的 bit0 = 急停按钮
 *   文本 : "j 0.35 0.80 0"   （x y btn，btn 可省略）
 *   示例 : echo -n '{"x":0,"y":0.8,"btn":0,"seq":1}' | nc -u -w1 192.168.4.1 9091
 *
 * 【seq 乱序 / 重复过滤】发送端每包自增 seq。固件丢弃序号相同或小回退(<8)的
 *   包；若序号大幅回退（发送端重启归零）则重置并接受，避免遥控器重启后永久拒收。
 *   seq 可以省略，省略时不做过滤（兼容最简单的发送端）。
 *
 * 【失联保护】必须持续 10~20Hz 重发，即使摇杆没动也要发。停止发送
 *   CMD_TIMEOUT_MS(350ms) 后由 vehicle_ctrl 看门狗立即停车；btn bit0 或
 *   全零轴也会立刻停车。不要指望「只在摇杆变化时发一包」。
 *
 * 【换成 ESP-NOW / 串口 / BLE 怎么做】
 *   把 remote_if.c 里的 ros_udp_task 换成对应接收任务即可，收到数据后仍然调用
 *   remote_if_push_axes(&axes, "esp-now")。也可以在编译期把
 *   config.h 的 REMOTE_UDP_ENABLE 改成 0，关掉占位传输，只保留这个入口。
 *   以后若需要多来源仲裁，也只需在 vehicle_ctrl_submit() 一处加优先级。
 *
 * 【发送端示例】remote/joystick_sender.ino（Arduino-ESP32，读 ADC 摇杆 + 按键，
 *   连 ESP32 热点后按 20Hz 发 UDP）。该 .ino 不参与本工程 IDF 编译。
 *
 * 【安全】UDP 端口无鉴权，仅建议在可信局域网 / 独立热点内使用。
 */

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* 归一化摇杆轴（与传输无关的核心数据结构） */
typedef struct {
    float    x;      /* 横轴，右为正，-1.0 ~ +1.0 */
    float    y;      /* 纵轴，前为正，-1.0 ~ +1.0 */
    uint8_t  btn;    /* 按键位图，bit0 = 急停 */
    uint32_t seq;    /* 发送端自增序号，0 = 不启用乱序过滤 */
} remote_axes_t;

/* 预留观察者：收到摇杆数据时同步拿到原始轴值（录包 / 上位机回显等） */
typedef void (*remote_axes_sink_t)(const remote_axes_t *axes, void *ctx);

/* 启动摇杆接口层（创建可选 UDP 监听任务） */
void remote_if_init(void);

/* 【核心入口】任意传输收到一帧摇杆数据后都调这个函数。
 * 内部完成：seq 过滤 -> 死区/限幅 -> 方向映射 -> 状态打印 ->
 *           vehicle_ctrl_submit(CMD_SRC_JOYSTICK, L, R)。 */
void remote_if_push_axes(const remote_axes_t *axes, const char *origin);

/* 注册观察者；只保留一个，重复注册会覆盖 */
esp_err_t remote_if_register_sink(remote_axes_sink_t sink, void *ctx);

/* ---------- 状态查询（供 /status 与结果返回框） ---------- */
bool        remote_if_is_enabled(void);
const char *remote_if_transport_name(void);
uint32_t    remote_if_packet_count(void);
uint32_t    remote_if_last_age_ms(void);
