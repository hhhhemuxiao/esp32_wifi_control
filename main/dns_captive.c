/*
 * dns_captive.c — 强制门户（Captive Portal）DNS 应答器
 * -------------------------------------------------------
 * 这是一个运行在 FreeRTOS 独立任务里的极简 DNS 服务器（UDP 53）。
 * 作用：手机一连上 ESP32 的热点，会自动访问 captive.apple.com 等
 * "我联网了吗"的检测地址；我们的 DNS 把任何域名都解析到
 * AP 的 IP（192.168.4.1），于是手机会被"劫持"到 ESP32 上的配置页。
 * 整个强制门户功能只依赖标准 lwIP socket，ESP-IDF v6.1 兼容。
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "esp_log.h"
#include "wifi_prov.h"
#include "sys_state.h"

static const char *TAG = "dns_captive";
#define DNS_PORT 53

/* dns_captive_task()
 * DNS 强制门户任务本体（死循环）：
 *   1. 创建 UDP socket 并绑定到 AP 的 53 端口
 *   2. 若 AP 还未就绪则每秒重试（vTaskDelay 让出 CPU）
 *   3. 循环 recvfrom 收到的 DNS 查询
 *   4. 对标准查询（opcode=0）构造应答：把回答段 A 记录指向
 *      192.168.4.x，并把 QR/AA/RA 标志置位后 sendto 回客户端
 * 注意：必须匹配 wifi_prov.h 里的 AP_IP_OCTET_4。 */
static void dns_captive_task(void *arg)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "创建 socket 失败");
        return;
    }

    struct sockaddr_in srv;
    memset(&srv, 0, sizeof(srv));
    srv.sin_family = AF_INET;
    srv.sin_port = htons(DNS_PORT);
    srv.sin_addr.s_addr = inet_addr(AP_IP_STR);

    /* AP 还没就绪时重试绑定 */
    while (bind(sock, (struct sockaddr *)&srv, sizeof(srv)) != 0) {
        ESP_LOGW(TAG, "DNS 绑定失败，1s 后重试");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ESP_LOGI(TAG, "DNS 强制门户已启动 (53)，解析到 %s", AP_IP_STR);
    sys_state_log("DNS_UP", "强制门户 DNS 已启动 (UDP 53)，所有域名解析到 %s", AP_IP_STR);

    uint8_t buf[512];
    struct sockaddr_in client;
    socklen_t clen;

    while (1) {
        clen = sizeof(client);
        int len = recvfrom(sock, buf, sizeof(buf), 0,
                           (struct sockaddr *)&client, &clen);
        if (len < 12) continue;                 /* 非法报文 */
        if ((buf[2] & 0x78) != 0) continue;      /* 只处理标准查询(opcode=0) */

        uint8_t resp[512];
        int off = len;
        memcpy(resp, buf, off);                  /* 复制头部+问题段 */
        resp[2] = 0x84;                         /* QR=1, AA=1 */
        resp[3] = 0x80;                         /* RA=1 */
        resp[6] = 0; resp[7] = 1;               /* ANCOUNT=1 */
        resp[8] = 0; resp[9] = 0;
        resp[10] = 0; resp[11] = 0;

        /* 回答段：名字用指针指向问题段(0x0C) */
        resp[off++] = 0xC0; resp[off++] = 0x0C;
        resp[off++] = 0; resp[off++] = 1;       /* TYPE=A */
        resp[off++] = 0; resp[off++] = 1;       /* CLASS=IN */
        resp[off++] = 0; resp[off++] = 0; resp[off++] = 0x01; resp[off++] = 0x2C; /* TTL=300 */
        resp[off++] = 0; resp[off++] = 4;       /* RDLENGTH=4 */
        resp[off++] = 192; resp[off++] = 168; resp[off++] = 4; resp[off++] = AP_IP_OCTET_4;

        sendto(sock, resp, off, 0, (struct sockaddr *)&client, clen);
    }
}

/* dns_captive_start()
 * 创建并启动 DNS 强制门户任务（FreeRTOS 任务）。
 * 在 app_main 中调用；任务名 "dns_cap"，栈 4096 字节，优先级 5。 */
void dns_captive_start(void)
{
    xTaskCreate(dns_captive_task, "dns_cap", 4096, NULL, 5, NULL);
}
