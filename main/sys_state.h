#pragma once
/*
 * sys_state.h — 统一状态打印 / 状态快照
 * -------------------------------------------------------
 * 需求：ESP32 每次状态改变都要在串口打印一行，便于调试与追溯。
 * 所有模块（WiFi、Web、CAN/电机、ROS 接口）统一调用 sys_state_log()，
 * 输出格式固定：
 *
 *   I (1234) STATE: [#0007 +0005123ms] WIFI_STA_UP | ssid="MyWiFi" ip=192.168.1.7
 *
 *   #0007      —— 上电以来第几条状态事件（自增序号，丢日志时能看出来）
 *   +0005123ms —— 上电以来的毫秒数
 *   WIFI_STA_UP—— 事件名（固定宽度，便于 grep）
 *   竖线之后  —— 该事件的细节
 *
 * 事件名一览（约定，新增模块请沿用同一风格）：
 *   BOOT / READY                 开机、系统就绪
 *   AP_UP / AP_DOWN              自身热点开启 / 关闭
 *   AP_STA_JOIN / AP_STA_LEAVE   有设备连上 / 断开热点
 *   WIFI_CONNECT_REQ             网页提交了新的 WiFi 账号
 *   WIFI_STA_UP / WIFI_STA_DOWN  STA 连上 / 断开外部 AP
 *   WIFI_GOT_IP / WIFI_LOST_IP   拿到 / 丢失 IP
 *   WEBSRV_UP / DNS_UP           Web 服务 / 强制门户启动
 *   CAN_INIT / MOTOR_READY / CAN_LOST  CAN 初始化、电机使能、总线掉线
 *   CMD_WEB / CMD_ROS / CMD_JOY  收到网页 / ROS / 外部摇杆控制指令
 *   RAMP_START / RAMP_DONE       3 秒缓起步开始 / 到达目标
 *   JOY_CMD / JOY_ESTOP          摇杆轴指令 / 摇杆急停按钮
 *   REMOTE_IF_UP / REMOTE_IF_INIT 摇杆接收接口启动
 *   CMD_STOP / SAFETY_STOP       显式停止 / 失联急停
 *   HB_LOST / HB_RECOVER         驱动器心跳丢失 / 恢复
 *   ROS_IF_UP                    ROS 接口层启动
 */

#include <stddef.h>
#include <stdint.h>

/* 初始化状态模块（上电早期调用一次） */
void sys_state_init(void);

/* 打印一条状态变化。event 用 sys_state.h 顶部约定的大写事件名。
 * 线程安全：可从任意 FreeRTOS 任务 / 事件回调中调用。 */
void sys_state_log(const char *event, const char *fmt, ...)
    __attribute__((format(printf, 2, 3)));

/* 取最近一条状态文本（供 /status 接口展示），buf 会被写成以 \0 结尾的字符串 */
void sys_state_get_last(char *buf, size_t bufsz);

/* 把「序号 > since」的状态事件序列化成 JSON 数组，供网页结果返回框轮询。
 * 内存里保留最近 SYS_STATE_RING_SIZE(16) 条，输出形如：
 *   {"seq":128,"events":[{"n":120,"t":5123,"e":"CMD_WEB","m":"..."}, ...]}
 *   n=事件序号  t=上电毫秒  e=事件名  m=详情（已做 JSON 转义）
 * buf 建议 >=4096 字节；返回写入长度，latest 回传当前最大序号（前端下次作 since）。
 * 线程安全：逐条在临界区内快照、临界区外拼接，不会长时间关中断。 */
int  sys_state_events_json(uint32_t since, char *buf, size_t bufsz,
                           uint32_t *latest);

/* 上电以来的状态事件条数 */
uint32_t sys_state_seq(void);

/* 上电以来的毫秒数 */
uint32_t sys_state_uptime_ms(void);
