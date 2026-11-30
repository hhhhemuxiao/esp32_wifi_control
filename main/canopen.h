#pragma once

#include <stdint.h>
#include <stdbool.h>

/* 轻量 CANopen 栈：仅实现本项目需要的 SDO(写/读) + NMT 启动 + 心跳监控。
   对象字典/PDO 等复杂功能未做，足够驱动 ZLAC8015D 速度模式。 */

/* NMT 启动节点（进入操作状态，激活 PDO）。node=0 表示启动全部节点 */
bool canopen_nmt_start(uint8_t node);

/* SDO 写：按数据长度自动选择命令字 2F(1B)/2B(2B)/23(4B) */
bool sdo_write_u8 (uint8_t node, uint16_t index, uint8_t sub, uint8_t  value);
bool sdo_write_u16(uint8_t node, uint16_t index, uint8_t sub, uint16_t value);
bool sdo_write_u32(uint8_t node, uint16_t index, uint8_t sub, uint32_t value);

/* SDO 读：返回 4 字节 / 2 字节 */
bool sdo_read_u32(uint8_t node, uint16_t index, uint8_t sub, uint32_t *value);
bool sdo_read_u16(uint8_t node, uint16_t index, uint8_t sub, uint16_t *value);

/* 心跳监控：收到 0x700+node 报文时喂狗；判断节点是否在线 */
void     hb_feed(uint8_t node);
bool     hb_is_alive(uint8_t node);
