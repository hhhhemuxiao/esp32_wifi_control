#include "twai_can.h"
#include "config.h"
#include "esp_log.h"
#include "esp_attr.h"
#include <stdio.h>
#include "esp_twai.h"            /* IDF v6 新 TWAI 节点式 API（节点控制/事件回调） */
#include "esp_twai_onchip.h"     /* 片上节点配置 twai_onchip_node_config_t / twai_new_node_onchip */
#include "freertos/FreeRTOS.h"   /* pdMS_TO_TICKS / pdPASS / pdFALSE */
#include "freertos/queue.h"

/* ------------------------------------------------------------------ *
 *  TWAI 底层：IDF v6 esp_twai（节点句柄 + RX 事件回调）
 *
 *  设计要点：
 *   - 新驱动收帧只能在 on_rx_done 回调里通过 twai_node_receive_from_isr() 取出，
 *     因此用 FreeRTOS 队列把帧从 ISR 投递到任务侧，twai_can_recv() 从队列取。
 *   - 发送用 twai_node_transmit()，阻塞等发送队列有空位即可。
 *   - 帧过滤设为“全部接收”，COB-ID 的取舍放在应用层（canopen.c）判断，简单稳妥。
 * ------------------------------------------------------------------ */

static const char *TAG = "twai_can";

#define RX_QUEUE_LEN   16

static twai_node_handle_t  g_node      = NULL;
static QueueHandle_t       g_rx_queue  = NULL;
static bool                g_installed = false;

/* RX 事件回调（ISR 上下文）：取出收到的帧并投递到队列 */
static bool IRAM_ATTR rx_done_cb(twai_node_handle_t handle,
                                 const twai_rx_done_event_data_t *edata,
                                 void *user_ctx)
{
    (void)edata;
    (void)user_ctx;

    uint8_t buf[8];
    twai_frame_t rx_frame = {
        .buffer     = buf,
        .buffer_len = sizeof(buf),
    };

    if (twai_node_receive_from_isr(handle, &rx_frame) != ESP_OK) {
        return false;
    }

    twai_can_frame_t out;
    out.identifier       = rx_frame.header.id;
    out.data_length_code = (uint8_t)rx_frame.header.dlc;   /* classic 帧 dlc==字节数(<=8) */
    uint8_t len = (rx_frame.header.dlc > 8) ? 8 : (uint8_t)rx_frame.header.dlc;
    for (uint8_t i = 0; i < len; i++) {
        out.data[i] = buf[i];
    }

    BaseType_t higher_prio = pdFALSE;
    xQueueSendFromISR(g_rx_queue, &out, &higher_prio);
    return (higher_prio == pdTRUE);
}

bool twai_can_init(void)
{
    if (g_installed) {
        twai_can_deinit();   /* 已初始化则先拆掉，保证可重复调用（总线掉线/热插拔后重建） */
    }

    g_rx_queue = xQueueCreate(RX_QUEUE_LEN, sizeof(twai_can_frame_t));
    if (g_rx_queue == NULL) {
        ESP_LOGE(TAG, "RX queue alloc failed");
        return false;
    }

    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = TWAI_TX_GPIO,
            .rx = TWAI_RX_GPIO,
            .quanta_clk_out   = -1,   /* 不使用 */
            .bus_off_indicator = -1,  /* 不使用 */
        },
        .clk_src    = 0,              /* 0 = TWAI_CLK_SRC_DEFAULT */
        .bit_timing = {
            .bitrate = (uint32_t)CAN_BAUDRATE_KBPS * 1000, /* 500000 bps */
        },
        .fail_retry_cnt  = -1,        /* -1 = 发送失败无限重传 */
        .tx_queue_depth = 8,
        .intr_priority  = 0,         /* 0 = 默认中断优先级 */
        .flags = {
            .no_receive_rtr = 1,      /* 不收远程帧（本应用用不到） */
        },
    };

    esp_err_t err = twai_new_node_onchip(&cfg, &g_node);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "new node failed: %s", esp_err_to_name(err));
        vQueueDelete(g_rx_queue);
        g_rx_queue = NULL;
        return false;
    }

    /* 接收过滤：全部接收（应用层按 COB-ID 判断） */
    twai_mask_filter_config_t f = {
        .id    = 0,
        .mask  = 0,
        .is_ext = false,
    };
    err = twai_node_config_mask_filter(g_node, 0, &f);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "mask filter config: %s (continue)", esp_err_to_name(err));
    }

    twai_event_callbacks_t cbs = {
        .on_rx_done = rx_done_cb,
    };
    err = twai_node_register_event_callbacks(g_node, &cbs, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "register callbacks failed: %s", esp_err_to_name(err));
        twai_node_delete(g_node);
        g_node = NULL;
        vQueueDelete(g_rx_queue);
        g_rx_queue = NULL;
        return false;
    }

    err = twai_node_enable(g_node);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "node enable failed: %s", esp_err_to_name(err));
        twai_node_delete(g_node);
        g_node = NULL;
        vQueueDelete(g_rx_queue);
        g_rx_queue = NULL;
        return false;
    }

    g_installed = true;
    ESP_LOGI(TAG, "TWAI initialized @ %d Kbps (TX=%d RX=%d)",
             CAN_BAUDRATE_KBPS, TWAI_TX_GPIO, TWAI_RX_GPIO);
    return true;
}

void twai_can_deinit(void)
{
    if (!g_installed) {
        return;
    }
    twai_node_disable(g_node);
    twai_node_delete(g_node);
    g_node = NULL;
    vQueueDelete(g_rx_queue);
    g_rx_queue = NULL;
    g_installed = false;
}

/* 总线掉线（bus-off）恢复：关闭节点再重新使能，TEC 清零后重新上线 */
static esp_err_t twai_can_recover(void)
{
    if (!g_installed || g_node == NULL) {
        return ESP_FAIL;
    }
    ESP_LOGW(TAG, "bus-off detected, recovering node...");
    twai_node_disable(g_node);
    esp_err_t err = twai_node_enable(g_node);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "recover enable failed: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "node recovered (bus-on)");
    return ESP_OK;
}

/* 把一帧的内容格式化成 “XX XX ...” 并打印（仅在 CAN_LOG_TX=1 时调用） */
#if CAN_LOG_TX
static void log_tx_frame(uint32_t id, const uint8_t *data, uint8_t len)
{
    char hex[40];
    int off = 0;
    hex[0] = '\0';
    for (uint8_t i = 0; i < len && off < (int)sizeof(hex) - 4; i++) {
        off += snprintf(hex + off, sizeof(hex) - off, "%02X ", data[i]);
    }
    if (len == 0) {
        snprintf(hex, sizeof(hex), "(no data)");
    }
    ESP_LOGI(TAG, "[TX] cob=0x%03lX len=%u data=[%s]",
             (unsigned long)id, (unsigned)len, hex);
}
#endif

bool twai_can_send(uint32_t id, const uint8_t *data, uint8_t len)
{
    if (!g_installed || len > 8) {
        return false;
    }

    uint8_t buf[8];
    for (uint8_t i = 0; i < len; i++) {
        buf[i] = data[i];
    }

    twai_frame_t frame = {
        .header = {
            .id  = id,
            .dlc = len,
            .ide = 0,    /* 标准帧 */
            .rtr = 0,    /* 数据帧 */
        },
        .buffer     = buf,
        .buffer_len = len,
    };

    esp_err_t err = twai_node_transmit(g_node, &frame, (int)pdMS_TO_TICKS(50));
    if (err == ESP_ERR_INVALID_STATE) {        /* 总线掉线，尝试自动恢复后重发一次 */
        if (twai_can_recover() == ESP_OK) {
            err = twai_node_transmit(g_node, &frame, (int)pdMS_TO_TICKS(50));
        }
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "transmit failed: %s", esp_err_to_name(err));
        return false;
    }
#if CAN_LOG_TX
    log_tx_frame(id, data, len);
#endif
    return true;
}

bool twai_can_recv(twai_can_frame_t *frame, uint32_t timeout_ms)
{
    if (!g_installed || frame == NULL) {
        return false;
    }
    TickType_t wait = (timeout_ms == 0) ? 0 : pdMS_TO_TICKS(timeout_ms);
    return (xQueueReceive(g_rx_queue, frame, wait) == pdPASS);
}
