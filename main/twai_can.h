#pragma once

#include <stdint.h>
#include <stdbool.h>

/* TWAI（CAN 控制器）底层封装：基于 IDF v6 新 esp_twai API（节点 / 事件回调式）。
 * 不再依赖已废弃的 legacy driver/twai.h，故这里自行定义帧结构，避免上层耦合旧类型。 */

/* 收发帧结构（标准 11 位帧） */
typedef struct {
    uint32_t identifier;        /* 11 位标准帧 ID */
    uint8_t  data_length_code;  /* 数据长度 0~8 */
    uint8_t  data[8];           /* 数据载荷 */
} twai_can_frame_t;

/* 初始化 / 反初始化 TWAI 节点（@500K，标准帧，正常模式） */
bool twai_can_init(void);
void twai_can_deinit(void);

/* 发送一帧标准帧；data 长度 0~8 */
bool twai_can_send(uint32_t id, const uint8_t *data, uint8_t len);

/* 接收一帧（阻塞最多 timeout_ms 毫秒），成功返回 true 并填充 frame。
 * timeout_ms = 0 表示非阻塞（队列空立即返回 false）。 */
bool twai_can_recv(twai_can_frame_t *frame, uint32_t timeout_ms);
