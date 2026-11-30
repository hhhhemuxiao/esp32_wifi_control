#pragma once
/*
 * ros_if.h — ROS 通信接口预留层
 * -------------------------------------------------------
 * 目标：把"ROS 怎么把消息送进来"和"小车怎么动"彻底解耦。
 * 现在不引入 micro-ROS（体积大、需要额外组件与 Agent），而是先定义好
 * 与 ROS 一致的接口语义，并附一个轻量 UDP 占位传输，方便立即联调。
 *
 * 【接口语义】沿用 geometry_msgs/Twist（REP-103）：
 *     linear.x  —— 前进为正，单位 m/s
 *     angular.z —— 左转为正，单位 rad/s
 * 内部按差速模型换算成左右轮 r/min，再交给 vehicle_ctrl_submit()，
 * 因此同样受"失联 350ms 立即停车"的看门狗保护。
 *
 * 【方向 / 转动角度对照表】网页与 ROS 符号相反，转换集中在 drive_map.h：
 *   ┌──────────────┬───────────────┬──────────────┬─────────────────┐
 *   │ 指令         │ 网页 turn / v │ ROS linear.x │ ROS angular.z   │
 *   ├──────────────┼───────────────┼──────────────┼─────────────────┤
 *   │ 前进         │ v=+1, w=0     │ +0.2         │  0              │
 *   │ 后退         │ v=-1, w=0     │ -0.2         │  0              │
 *   │ 原地左转     │ v=0,  w=-1    │  0           │ +1.0 (左转为正) │
 *   │ 原地右转     │ v=0,  w=+1    │  0           │ -1.0            │
 *   │ 左前弧线     │ v=.5, w=-.5   │ +0.2         │ +0.5            │
 *   │ 右前弧线     │ v=.5, w=+.5   │ +0.2         │ -0.5            │
 *   └──────────────┴───────────────┴──────────────┴─────────────────┘
 *   运动学：v_body=(uL+uR)/2，omega=(uR-uL)/B，R_turn=v_body/omega
 *   下发前还会经过 drive_map_to_phys() 做物理极性校准（默认右轮取反）。
 *   若 ROS 端实测方向相反，改 config.h 的 ROS_ANGULAR_SIGN 即可。
 *
 * 【以后接 ROS 时怎么改】三选一，运动控制层与 CAN 层都不用动：
 *   1) micro-ROS：在 subscription 回调里调 ros_if_push_twist(&twist, "micro-ros")；
 *   2) rosbridge / WebSocket：解析 JSON 后调 ros_if_push_twist()；
 *   3) 自定义串口/UDP：现有 ros_udp_task 就是可替换的 transport 示例。
 * 把 config.h 里的 ROS_UDP_ENABLE 改成 0 即可关掉占位传输。
 *
 * ==========================================================================
 * 【ROS 端发送信息的格式 —— 权威定义，改协议先看这里】
 *
 * 1) ROS 侧唯一的标准消息：geometry_msgs/Twist，话题名 /cmd_vel
 *      std_msgs/Header     header        ESP32 不使用（UDP 里可选带 seq/stamp）
 *      geometry_msgs/Vector3 linear
 *          float64 x   <-- 只用这个：线速度，单位 m/s，前进为正
 *          float64 y, z                差速底盘忽略，必须为 0
 *      geometry_msgs/Vector3 angular
 *          float64 z   <-- 只用这个：角速度，单位 rad/s，左转为正（REP-103）
 *          float64 x, y                差速底盘忽略，必须为 0
 *
 *    ROS2 发布（20Hz）：
 *      ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.5}}"
 *    ROS1 发布（20Hz）：
 *      rostopic pub -r 20 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.5}}'
 *    也可以直接用 ros/cmd_vel_bridge.py 订阅 /cmd_vel 转发，不必自己写发布器。
 *
 * 2) ESP32 实际收到的 UDP 报文（UDP :9090，UTF-8，一包一条，10~20Hz）
 *    a) 扁平 JSON（推荐，最省带宽，桥接脚本默认格式）：
 *         {"linear":0.20,"angular":0.50}
 *    b) 标准 Twist 嵌套 JSON（rosbridge / ros2 topic echo 直接转发时）：
 *         {"linear":{"x":0.20,"y":0.0,"z":0.0},"angular":{"x":0.0,"y":0.0,"z":0.50}}
 *    c) 带可选元字段（抗干扰预留，当前仅兼容、不参与过滤）：
 *         {"seq":123,"stamp":1730000000.0,"linear":0.20,"angular":0.50}
 *    d) 纯文本（仅调试用）：  "v 0.20 0.50"   或   "0.20,0.50"
 *    兼容别名：linear_x / v 等价 linear，angular_z / w 等价 angular；
 *    嵌套形态识别 "linear":{...} 内的 "x" 与 "angular":{...} 内的 "z"。
 *    示例： echo -n '{"linear":0.2,"angular":0}' | nc -u -w1 192.168.4.1 9090
 *
 * 3) 等价的 HTTP 调试入口
 *      GET /cmd_vel?linear=0.20&angular=0.50
 *    注意 GET /drive?l=..&r=.. 是网页遥控的「左右轮 rpm 直发」旁路，
 *    ROS / 导航不要用它；两条链路最终都汇入 vehicle_ctrl_submit()。
 *
 * 4) 语义与时序（重要）
 *    - 这是速度量，不是「前进 / 后退」离散指令，采用零阶保持：
 *      必须 10~20Hz 持续重发，即使速度不变也要发。
 *    - (0, 0) 表示主动停车；停止发送 350ms（CMD_TIMEOUT_MS）后固件立即急停。
 *    - angular.z > 0 = 左转；网页 turn > 0 = 右转，符号转换集中在 drive_map.h。
 *    - 固件收到后由 drive_map_ros_mix() 解算成左右轮 rpm，再经
 *      drive_map_to_phys() 做物理极性校准，最后写进 60FFh sub03。
 * ==========================================================================
 */

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* geometry_msgs/Twist 中与差速小车相关的两个分量 */
typedef struct {
    float linear_x;    /* m/s，前进为正 */
    float angular_z;   /* rad/s，左转为正（ROS REP-103） */
} ros_twist_t;

/* 预留：外部可注册一个观察者，收到 twist 时同步拿到原始数据
 * （例如以后做里程计 /cmd_vel 回显、录包、状态上报） */
typedef void (*ros_twist_sink_t)(const ros_twist_t *twist, void *ctx);

/* 启动 ROS 接口层（创建可选 UDP 监听任务） */
void ros_if_init(void);

/* 注册 twist 观察者；只保留一个，重复注册会覆盖 */
esp_err_t ros_if_register_sink(ros_twist_sink_t sink, void *ctx);

/* 【核心入口】未来的任意 ROS transport 都调这个函数投递一个 twist。
 * 内部完成：限幅 -> 差速换算 -> 状态打印 -> 提交给运动控制层。 */
void ros_if_push_twist(const ros_twist_t *twist, const char *origin);

/* ---------- 状态查询（供 /status 页面） ---------- */
uint32_t    ros_if_packet_count(void);      /* 累计收到的 ROS 报文数 */
uint32_t    ros_if_last_age_ms(void);       /* 距最后一条 ROS 报文的时间 */
bool        ros_if_is_enabled(void);        /* 占位 UDP 传输是否启用 */
const char *ros_if_transport_name(void);    /* 当前传输名称 */
