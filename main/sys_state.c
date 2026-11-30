/*
 * sys_state.c — 统一状态打印实现
 * -------------------------------------------------------
 * 做三件事：
 *   1) 把任意模块的状态变化格式化成统一的一行日志打串口；
 *   2) 留一份"最近一条状态 + 事件序号"，供网页 /status 读取；
 *   3) 保留最近 16 条事件的环形缓冲，供 /events 与网页结果返回框读取。
 *      WEB / ROS / 摇杆 / 急停 / CAN 的回执都从这里出，不需要各接口单独记账。
 * 用 FreeRTOS 自旋锁保护，因此 HTTP 任务、WiFi 事件任务、UDP 任务
 * 同时调用也不会把缓冲区写乱。
 */

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sys_state.h"

static const char *TAG = "STATE";

#define LAST_LINE_SIZE 256
#define RING_SIZE      16
#define EVT_TEXT_SIZE  192

typedef struct {
    uint32_t seq;
    uint32_t ms;
    char     event[20];
    char     text[EVT_TEXT_SIZE];
} sys_event_t;

static portMUX_TYPE s_lock      = portMUX_INITIALIZER_UNLOCKED;
static char         s_last[LAST_LINE_SIZE] = "none";
static uint32_t     s_seq       = 0;
static sys_event_t  s_ring[RING_SIZE];   /* 约 3.5KB，静态分配不占任务栈 */
static uint32_t     s_ring_head = 0;     /* 下一个写入槽位 */

void sys_state_init(void)
{
    taskENTER_CRITICAL(&s_lock);
    s_seq = 0;
    s_ring_head = 0;
    memset(s_ring, 0, sizeof(s_ring));
    snprintf(s_last, sizeof(s_last), "none");
    taskEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "状态打印模块已就绪（所有状态变化将以 [STATE] 前缀输出）");
}

uint32_t sys_state_uptime_ms(void)
{
    /* esp_timer_get_time() 返回微秒，精度不受 CONFIG_FREERTOS_HZ 影响 */
    return (uint32_t)(esp_timer_get_time() / 1000);
}

void sys_state_log(const char *event, const char *fmt, ...)
{
    char detail[192];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(detail, sizeof(detail), fmt ? fmt : "", ap);
    va_end(ap);

    char line[LAST_LINE_SIZE];
    uint32_t seq;
    uint32_t now_ms = sys_state_uptime_ms();   /* 在临界区外取时间，避免临界区内调用其它组件 */

    /* 只在临界区里做"取序号 / 拷贝最后一行 / 写一条环形记录"，
     * 不做串口打印等耗时或阻塞操作。 */
    taskENTER_CRITICAL(&s_lock);
    seq = ++s_seq;
    snprintf(line, sizeof(line), "[#%04u +%07ums] %-16s | %s",
             (unsigned)seq, (unsigned)now_ms,
             event ? event : "UNKNOWN", detail);
    snprintf(s_last, sizeof(s_last), "%s", line);

    sys_event_t *slot = &s_ring[s_ring_head];
    slot->seq = seq;
    slot->ms  = now_ms;
    snprintf(slot->event, sizeof(slot->event), "%s", event ? event : "UNKNOWN");
    snprintf(slot->text,  sizeof(slot->text),  "%s", detail);
    s_ring_head = (s_ring_head + 1) % RING_SIZE;
    taskEXIT_CRITICAL(&s_lock);

    /* 统一 TAG，串口里直接 grep "STATE:" 即可看到全部状态变化 */
    ESP_LOGI(TAG, "%s", line);
}

void sys_state_get_last(char *buf, size_t bufsz)
{
    if (!buf || bufsz == 0) return;
    taskENTER_CRITICAL(&s_lock);
    snprintf(buf, bufsz, "%s", s_last);
    taskEXIT_CRITICAL(&s_lock);
}

uint32_t sys_state_seq(void)
{
    uint32_t v;
    taskENTER_CRITICAL(&s_lock);
    v = s_seq;
    taskEXIT_CRITICAL(&s_lock);
    return v;
}

/* 把一个 C 字符串安全追加到 JSON 缓冲区（转义引号 / 反斜杠 / 控制字符） */
static void append_json_str(char *buf, size_t bufsz, int *len, const char *s)
{
    for (const unsigned char *p = (const unsigned char *)s;
         *p && *len < (int)bufsz - 1; p++) {
        if (*p == '"' || *p == '\\') {
            if (*len + 2 >= (int)bufsz - 1) break;
            buf[(*len)++] = '\\';
            buf[(*len)++] = (char)*p;
        } else if (*p < 0x20) {
            continue;
        } else {
            buf[(*len)++] = (char)*p;
        }
    }
}

int sys_state_events_json(uint32_t since, char *buf, size_t bufsz, uint32_t *latest)
{
    if (!buf || bufsz < 80) return 0;

    uint32_t seq_now;
    taskENTER_CRITICAL(&s_lock);
    seq_now = s_seq;
    taskEXIT_CRITICAL(&s_lock);

    /* 只回传环形缓冲里还留着、且序号大于 since 的那些事件 */
    uint32_t oldest = (seq_now > RING_SIZE) ? (seq_now - RING_SIZE + 1u) : 1u;
    uint32_t start  = (since >= oldest) ? (since + 1u) : oldest;
    if (since == 0xFFFFFFFFu) start = seq_now + 1u;

    int len = snprintf(buf, bufsz, "{\"seq\":%u,\"events\":[", (unsigned)seq_now);
    bool first = true;

    for (uint32_t n = start; n <= seq_now; n++) {
        int back = (int)(seq_now - n);
        if (back >= RING_SIZE) continue;
        if (len + 48 >= (int)bufsz) break;

        sys_event_t item;
        taskENTER_CRITICAL(&s_lock);
        int idx = (int)s_ring_head - 1 - back;
        while (idx < 0) idx += RING_SIZE;
        item = s_ring[idx % RING_SIZE];
        taskEXIT_CRITICAL(&s_lock);

        if (item.seq != n) continue;     /* 已被覆盖或尚未写入 */

        len += snprintf(buf + len, bufsz - len,
                        "%s{\"n\":%u,\"t\":%u,\"e\":\"", first ? "" : ",",
                        (unsigned)item.seq, (unsigned)item.ms);
        append_json_str(buf, bufsz, &len, item.event);
        if (len + 8 >= (int)bufsz) break;
        len += snprintf(buf + len, bufsz - len, "\",\"m\":\"");
        append_json_str(buf, bufsz, &len, item.text);
        if (len + 4 >= (int)bufsz) break;
        len += snprintf(buf + len, bufsz - len, "\"}");
        first = false;
    }

    if (len + 4 < (int)bufsz) len += snprintf(buf + len, bufsz - len, "]}");
    buf[len] = 0;
    if (latest) *latest = seq_now;
    return len;
}
