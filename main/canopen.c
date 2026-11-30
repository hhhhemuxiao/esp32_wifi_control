#include "canopen.h"
#include "twai_can.h"  /* 依赖底层收发：twai_can_send / recv */
#include "config.h"    /* 依赖：SDO_TIMEOUT_MS、ENABLE_HEARTBEAT、HEARTBEAT_* */
#include "esp_log.h"
#include "esp_timer.h" /* 依赖：esp_timer_get_time 高精度计时（微秒） */

static const char *TAG = "canopen";

/* 心跳喂狗时间（微秒），0 表示从未收到。 */
static int64_t g_hb_last_us = 0;

/* =====================================================================
   SDO（Service Data Object）请求/应答机制
   - 请求帧 COB-ID = 0x600 + node，应答帧 COB-ID = 0x580 + node
   - 请求数据域 8 字节：[cmd][idx低][idx高][sub][data0..3]
   - 应答数据域 8 字节：[cmd][data0..6]（cmd 高 3 位表示数据类型/长度）
   ===================================================================== */

/* sdo_txrx：发一帧 SDO 请求，并阻塞等待对应的 SDO 应答（0x580+node）。
   resp_cmd / resp_data 返回应答命令字与数据域(7 字节)。
   等待期间若收到心跳帧(0x700+node)顺手喂狗，避免误判掉线。 */
static bool sdo_txrx(uint8_t node, const uint8_t *req,
                     uint8_t *resp_cmd, uint8_t *resp_data)
{
    /* 发请求：COB-ID = 0x600 + node，固定 8 字节。 */
    if (!twai_can_send(0x600u + node, req, 8)) {
        return false;   /* 底层发送失败（如 bus-off）直接返回 */
    }

    /* 用高精度时钟算超时截止时间。 */
    const int64_t deadline = esp_timer_get_time() + (int64_t)SDO_TIMEOUT_MS * 1000;
    twai_can_frame_t msg;

    /* 在超时时间内循环收帧，直到收到本节点的 SDO 应答。 */
    while (esp_timer_get_time() < deadline) {
        int64_t remain = deadline - esp_timer_get_time();
        uint32_t wait_ms = (remain <= 0) ? 1 : (uint32_t)(remain / 1000);

        if (twai_can_recv(&msg, wait_ms)) {
            /* 先处理心跳帧：刷新在线时间，不算 SDO 应答，继续等。 */
            if (msg.identifier == (0x700u + node) && msg.data_length_code >= 1) {
                hb_feed(node);
                continue;
            }
            /* 收到本节点的 SDO 应答帧。 */
            if (msg.identifier == (0x580u + node) && msg.data_length_code >= 1) {
                *resp_cmd = msg.data[0];                 /* 命令字（含长度/类型信息） */
                for (uint8_t i = 0; i < 7; i++) {         /* 取出 7 字节数据域 */
                    resp_data[i] = (msg.data_length_code > i + 1) ? msg.data[i + 1] : 0;
                }
                return true;
            }
            /* 其它帧（如 TPDO）直接忽略。 */
        }
    }
    ESP_LOGW(TAG, "SDO timeout (node=%d, idx=0x%02X%02X sub=%d)",
             node, req[2], req[1], req[3]);
    return false;
}

/* ---------------- SDO 写 ---------------- */

/* sdo_write_raw：构造并发送一条 SDO“写”请求，等待应答并判断是否成功。
   cmd 由上层按长度选择：0x2F(1B)/0x2B(2B)/0x23(4B)。 */
static bool sdo_write_raw(uint8_t node, uint16_t index, uint8_t sub,
                          uint8_t cmd, uint32_t value)
{
    /* 组 8 字节请求：cmd + 索引(小端) + 子索引 + 数据(小端)。 */
    uint8_t req[8] = {
        cmd,
        (uint8_t)(index & 0xFF), (uint8_t)((index >> 8) & 0xFF),
        sub,
        (uint8_t)(value & 0xFF), (uint8_t)((value >> 8) & 0xFF),
        (uint8_t)((value >> 16) & 0xFF), (uint8_t)((value >> 24) & 0xFF)
    };
    uint8_t resp_cmd = 0, resp_data[7] = {0};
    if (!sdo_txrx(node, req, &resp_cmd, resp_data)) {
        return false;   /* 超时或发送失败 */
    }
    if (resp_cmd == 0x80) {                /* 0x80 = SDO 错误/中止应答 */
        ESP_LOGE(TAG, "SDO abort (node=%d idx=0x%04X sub=%d)", node, index, sub);
        return false;
    }
#if CAN_LOG_TX
    ESP_LOGI(TAG, "SDO write OK -> node=%d idx=0x%04X sub=%d val=0x%08X",
             node, index, sub, value);
#endif
    return (resp_cmd == 0x60);             /* 0x60 = 写成功应答 */
}

/* 按长度选择命令字的三个对外接口（SDO 规定长度决定 cmd 高半字节）。 */
bool sdo_write_u8 (uint8_t node, uint16_t index, uint8_t sub, uint8_t  value)
{
    return sdo_write_raw(node, index, sub, 0x2F, (uint32_t)value);   /* 1 字节 */
}
bool sdo_write_u16(uint8_t node, uint16_t index, uint8_t sub, uint16_t value)
{
    return sdo_write_raw(node, index, sub, 0x2B, (uint32_t)value);   /* 2 字节 */
}
bool sdo_write_u32(uint8_t node, uint16_t index, uint8_t sub, uint32_t value)
{
    return sdo_write_raw(node, index, sub, 0x23, value);             /* 4 字节 */
}

/* ---------------- SDO 读 ---------------- */

/* sdo_read_raw：构造 SDO“读”请求（cmd=0x40 即 upload 请求），等待应答。 */
static bool sdo_read_raw(uint8_t node, uint16_t index, uint8_t sub,
                         uint8_t *resp_cmd, uint8_t *data7)
{
    uint8_t req[8] = { 0x40,
                        (uint8_t)(index & 0xFF), (uint8_t)((index >> 8) & 0xFF),
                        sub, 0, 0, 0, 0 };
    return sdo_txrx(node, req, resp_cmd, data7);
}

/* 读 4 字节对象（应答 cmd 应为 0x43 或 0x47）。 */
bool sdo_read_u32(uint8_t node, uint16_t index, uint8_t sub, uint32_t *value)
{
    uint8_t cmd = 0, d[7] = {0};
    if (!sdo_read_raw(node, index, sub, &cmd, d)) {
        return false;
    }
    if (cmd != 0x43 && cmd != 0x47) {      /* 仅接受 4 字节 / 3 字节应答 */
        ESP_LOGE(TAG, "SDO read unexpected cmd 0x%02X", cmd);
        return false;
    }
    /* 小端拼回 32 位。 */
    *value = (uint32_t)d[0] | ((uint32_t)d[1] << 8) |
             ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
    return true;
}

/* 读 2 字节对象（应答 cmd 应为 0x4B 或 0x4F）。 */
bool sdo_read_u16(uint8_t node, uint16_t index, uint8_t sub, uint16_t *value)
{
    uint8_t cmd = 0, d[7] = {0};
    if (!sdo_read_raw(node, index, sub, &cmd, d)) {
        return false;
    }
    if (cmd != 0x4B && cmd != 0x4F) {      /* 2 字节 / 1 字节应答 */
        ESP_LOGE(TAG, "SDO read unexpected cmd 0x%02X", cmd);
        return false;
    }
    *value = (uint16_t)d[0] | ((uint16_t)d[1] << 8);
    return true;
}

/* ---------------- NMT（网络管理） ---------------- */

/* canopen_nmt_start：发 NMT 启动节点报文（COB-ID=0x000，广播）。
   data[0]=0x01(启动) data[1]=node（node=0 表示启动所有节点）。 */
bool canopen_nmt_start(uint8_t node)
{
    uint8_t data[2] = { 0x01, node };      /* 0x01 = 启动节点 */
    bool ok = twai_can_send(0x000u, data, 2);
#if CAN_LOG_TX
    ESP_LOGI(TAG, "NMT start -> node=%d %s", node, ok ? "sent" : "FAILED");
#endif
    return ok;
}

/* ---------------- 心跳监控 ---------------- */

/* hb_feed：收到心跳帧时调用，记录当前微秒时间。 */
void hb_feed(uint8_t node)
{
    (void)node;
    g_hb_last_us = esp_timer_get_time();
}

/* hb_is_alive：距上次心跳是否仍在 HEARTBEAT_TIMEOUT_MS 内，用于判断节点在线。 */
bool hb_is_alive(uint8_t node)
{
    (void)node;
    if (g_hb_last_us == 0) {
        return false;   /* 从未收到过心跳 */
    }
    return (esp_timer_get_time() - g_hb_last_us) < (int64_t)HEARTBEAT_TIMEOUT_MS * 1000;
}
