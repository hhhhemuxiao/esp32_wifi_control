/*
 * wifi_prov.c — WiFi 配网核心逻辑（配网大脑）
 * -------------------------------------------------------
 * 本文件负责：
 *   - 初始化 APSTA 双模 WiFi（自己开热点 + 同时可连外部 WiFi）
 *   - 把 AP 接口的网关固定为 192.168.4.1
 *   - 处理 WiFi / IP 事件回调（拿到 IP 即标记"已连上"）
 *   - 把账号密码存到 NVS（掉电不丢），并能在下次上电读取
 *   - 扫描周围 WiFi、发起连接并带超时等待
 * 它是整个固件里 FreeRTOS 同步原语（事件组）的主要使用处。
 */

#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "lwip/ip4_addr.h"
#include "wifi_prov.h"
#include "sys_state.h"

/* 双接口句柄：STA（连外部 WiFi）与 AP（自己开热点） */
static esp_netif_t *s_sta_netif = NULL;
static esp_netif_t *s_ap_netif  = NULL;

/* FreeRTOS 事件组：用于"连接结果"在任务间同步（跨任务信号旗） */
static EventGroupHandle_t s_wifi_event_group = NULL;
#define STA_CONNECTED_BIT  BIT0   /* 标志位0：已拿到 IP（连上外部 WiFi） */
#define STA_FAIL_BIT       BIT1   /* 标志位1：连接失败 / 已断开 */

/* 运行状态（供 Web 层查询 / 状态打印） */
static bool s_sta_connected = false;       /* 是否已连上外部 WiFi */
static char s_ip_str[16] = "0.0.0.0";     /* 当前 STA 的 IP 字符串 */
static bool s_ap_started   = false;       /* 自身热点是否已开启 */
static int  s_ap_sta_count = 0;           /* 连上热点的设备数 */
static char s_sta_ssid[33] = {0};         /* 当前关联的外部 AP 名称 */
static char s_target_ssid[33] = {0};      /* 最近一次提交要连的 WiFi 名称 */

/* event_handler()
 * WiFi / IP 事件回调函数（运行在 ESP-IDF 的事件循环任务里，非 main 任务）。
 * 【状态打印】每一次 ESP 网络状态改变都通过 sys_state_log() 打一行统一日志：
 *   AP 热点开启/关闭、设备接入/离开热点、STA 关联/断开、拿到/丢失 IP。
 * 同时维持事件组，让 wifi_prov_try_connect() 的阻塞等待能拿到结果。 */
static void event_handler(void *arg, esp_event_base_t base,
                          int32_t id, void *data)
{
    if (base == WIFI_EVENT) {
        switch (id) {
        case WIFI_EVENT_AP_START:
            s_ap_started   = true;
            s_ap_sta_count = 0;
            sys_state_log("AP_UP",
                          "自身热点已开启 ssid=\"%s\" pwd=\"%s\" ip=%s channel=1 max_sta=4",
                          AP_SSID, AP_PASSWORD, AP_IP_STR);
            break;

        case WIFI_EVENT_AP_STOP:
            s_ap_started   = false;
            s_ap_sta_count = 0;
            sys_state_log("AP_DOWN", "自身热点已关闭");
            break;

        case WIFI_EVENT_AP_STACONNECTED: {
            wifi_event_ap_staconnected_t *ev = (wifi_event_ap_staconnected_t *)data;
            s_ap_sta_count++;
            sys_state_log("AP_STA_JOIN",
                          "设备接入热点 mac=%02X:%02X:%02X:%02X:%02X:%02X aid=%d 连接数=%d",
                          ev->mac[0], ev->mac[1], ev->mac[2],
                          ev->mac[3], ev->mac[4], ev->mac[5],
                          (int)ev->aid, s_ap_sta_count);
            break;
        }

        case WIFI_EVENT_AP_STADISCONNECTED: {
            wifi_event_ap_stadisconnected_t *ev = (wifi_event_ap_stadisconnected_t *)data;
            if (s_ap_sta_count > 0) s_ap_sta_count--;
            sys_state_log("AP_STA_LEAVE",
                          "设备离开热点 mac=%02X:%02X:%02X:%02X:%02X:%02X reason=%u 连接数=%d",
                          ev->mac[0], ev->mac[1], ev->mac[2],
                          ev->mac[3], ev->mac[4], ev->mac[5],
                          (unsigned)ev->reason, s_ap_sta_count);
            break;
        }

        case WIFI_EVENT_STA_START:
            sys_state_log("WIFI_STA_START", "STA 接口就绪，可连接外部 WiFi");
            break;

        case WIFI_EVENT_STA_CONNECTED: {
            wifi_event_sta_connected_t *ev = (wifi_event_sta_connected_t *)data;
            size_t n = ev->ssid_len < sizeof(s_sta_ssid) - 1
                     ? ev->ssid_len : sizeof(s_sta_ssid) - 1;
            memcpy(s_sta_ssid, ev->ssid, n);
            s_sta_ssid[n] = 0;
            sys_state_log("WIFI_STA_UP",
                          "已关联外部 WiFi ssid=\"%s\" bssid=%02X:%02X:%02X:%02X:%02X:%02X ch=%d auth=%d",
                          s_sta_ssid,
                          ev->bssid[0], ev->bssid[1], ev->bssid[2],
                          ev->bssid[3], ev->bssid[4], ev->bssid[5],
                          (int)ev->channel, (int)ev->authmode);
            break;
        }

        case WIFI_EVENT_STA_DISCONNECTED: {
            wifi_event_sta_disconnected_t *ev = (wifi_event_sta_disconnected_t *)data;
            char ssid[33] = {0};
            size_t n = ev->ssid_len < sizeof(ssid) - 1
                     ? ev->ssid_len : sizeof(ssid) - 1;
            memcpy(ssid, ev->ssid, n);
            s_sta_connected = false;
            snprintf(s_ip_str, sizeof(s_ip_str), "0.0.0.0");
            sys_state_log("WIFI_STA_DOWN",
                          "外部 WiFi 断开 ssid=\"%s\" reason=%u rssi=%d（将保持热点配网模式）",
                          ssid, (unsigned)ev->reason, (int)ev->rssi);
            xEventGroupSetBits(s_wifi_event_group, STA_FAIL_BIT);
            break;
        }

        default:
            break;
        }

    } else if (base == IP_EVENT) {
        if (id == IP_EVENT_STA_GOT_IP) {
            ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
            esp_ip4addr_ntoa(&ev->ip_info.ip, s_ip_str, sizeof(s_ip_str));
            s_sta_connected = true;
            xEventGroupSetBits(s_wifi_event_group, STA_CONNECTED_BIT);
            sys_state_log("WIFI_GOT_IP",
                          "连接完成 ssid=\"%s\" ip=%s，可用 http://esp32.local 访问后台",
                          s_sta_ssid[0] ? s_sta_ssid : s_target_ssid, s_ip_str);
        } else if (id == IP_EVENT_STA_LOST_IP) {
            s_sta_connected = false;
            sys_state_log("WIFI_LOST_IP", "STA IP 已丢失，等待重新获取");
        }
    }
}

#if USE_STATIC_IP
/* set_ip_from_str()
 * 把 "a.b.c.d" 形式的字符串转换成 esp_ip4_addr_t（网络字节序）。
 * 仅在 USE_STATIC_IP=1（写死 STA 静态 IP）时才被编译使用。
 * 使用 esp_netif_str_to_ip4 以匹配 ESP-IDF v6.1 的类型定义。 */
static void set_ip_from_str(esp_ip4_addr_t *out, const char *s)
{
    esp_netif_str_to_ip4(s, out);
}
#endif

/* wifi_prov_init()
 * 配网模块初始化（开机必调用）：
 *   1. 创建 FreeRTOS 事件组
 *   2. 初始化 netif、创建默认 STA/AP 网络接口
 *   3. 注册 WiFi / IP 事件回调
 *   4. 设为 APSTA 双模，并配置 AP 热点（SSID/密码/加密方式）
 *   5. 把 AP 的 IP 钉死为 192.168.4.x（关闭其 DHCP 服务后重设并重启 DHCP）
 *   6. 可选：为 STA 设置静态 IP（USE_STATIC_IP=1 时）
 *   7. 启动 WiFi
 * 返回 ESP_OK 表示成功。 */
esp_err_t wifi_prov_init(void)
{
    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    s_sta_netif = esp_netif_create_default_wifi_sta();
    s_ap_netif  = esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL, NULL));
    /* 注册 IP_EVENT 的全部事件（除 GOT_IP 外还要监听 LOST_IP，便于状态打印） */
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL, NULL));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));

    /* --- AP 配置（ESP32 自己的热点）--- */
    wifi_config_t ap = {
        .ap = {
            .ssid_len = (uint8_t)strlen(AP_SSID),
            .channel = 1,
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    strncpy((char *)ap.ap.ssid, AP_SSID, sizeof(ap.ap.ssid) - 1);
    strncpy((char *)ap.ap.password, AP_PASSWORD, sizeof(ap.ap.password) - 1);
    if (strlen(AP_PASSWORD) == 0) ap.ap.authmode = WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));

    /* --- 固定 AP 网关为 192.168.4.1 --- */
    esp_netif_ip_info_t ap_ip;
    memset(&ap_ip, 0, sizeof(ap_ip));
    IP4_ADDR(&ap_ip.ip, 192, 168, 4, AP_IP_OCTET_4);
    IP4_ADDR(&ap_ip.gw, 192, 168, 4, AP_IP_OCTET_4);
    IP4_ADDR(&ap_ip.netmask, 255, 255, 255, 0);
    ESP_ERROR_CHECK(esp_netif_dhcps_stop(s_ap_netif));
    ESP_ERROR_CHECK(esp_netif_set_ip_info(s_ap_netif, &ap_ip));
    ESP_ERROR_CHECK(esp_netif_dhcps_start(s_ap_netif));

    /* --- 可选：STA 静态 IP 兜底 --- */
#if USE_STATIC_IP
    esp_netif_ip_info_t sta_ip;
    memset(&sta_ip, 0, sizeof(sta_ip));
    set_ip_from_str(&sta_ip.ip, STA_STATIC_IP);
    set_ip_from_str(&sta_ip.gw, STA_GATEWAY);
    set_ip_from_str(&sta_ip.netmask, STA_NETMASK);
    ESP_ERROR_CHECK(esp_netif_dhcpc_stop(s_sta_netif));
    ESP_ERROR_CHECK(esp_netif_set_ip_info(s_sta_netif, &sta_ip));
    sys_state_log("WIFI_INIT", "STA 使用静态 IP: %s", STA_STATIC_IP);
#endif

    ESP_ERROR_CHECK(esp_wifi_start());
    sys_state_log("WIFI_INIT",
                  "APSTA 双模已启动：热点 %s (%s) + STA 待连接",
                  AP_SSID, AP_IP_STR);
    return ESP_OK;
}

/* wifi_prov_load_creds()
 * 从 NVS 读取之前保存过的 WiFi 账号密码。
 * 成功读出 ssid 则置 has_credentials=true 并返回 true；
 * 否则返回 false（表示需要走网页配网流程）。 */
bool wifi_prov_load_creds(wifi_creds_t *c)
{
    c->has_credentials = false;
    memset(c->ssid, 0, sizeof(c->ssid));
    memset(c->password, 0, sizeof(c->password));
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return false;
    size_t len = sizeof(c->ssid);
    if (nvs_get_str(h, "ssid", c->ssid, &len) == ESP_OK && len > 0) {
        len = sizeof(c->password);
        nvs_get_str(h, "password", c->password, &len);
        c->has_credentials = true;
    }
    nvs_close(h);
    return c->has_credentials;
}

/* wifi_prov_set_sta_config()
 * 设置 STA（连外部 WiFi）的配置，并把账号密码写入 NVS 持久化。
 * 注意：本函数只"设置配置"，并不会真正发起连接（连接由
 * wifi_prov_connect() 或 wifi_prov_try_connect() 负责）。 */
esp_err_t wifi_prov_set_sta_config(const char *ssid, const char *password)
{
    snprintf(s_target_ssid, sizeof(s_target_ssid), "%s", ssid);
    /* 只打印 SSID 与密码长度，不打印密码明文 */
    sys_state_log("WIFI_TARGET_SET",
                  "目标 WiFi 已切换 ssid=\"%s\" 密码长度=%d（已写入 NVS）",
                  ssid, (int)strlen(password));

    wifi_config_t sta = {0};
    strncpy((char *)sta.sta.ssid, ssid, sizeof(sta.sta.ssid) - 1);
    strncpy((char *)sta.sta.password, password, sizeof(sta.sta.password) - 1);
    sta.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    sta.sta.pmf_cfg.capable = true;
    sta.sta.pmf_cfg.required = false;
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &sta);
    if (err != ESP_OK) return err;

    /* 写入 NVS，保证下次上电能自动连接 */
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "ssid", ssid);
        nvs_set_str(h, "password", password);
        nvs_commit(h);
        nvs_close(h);
    }
    return ESP_OK;
}

/* wifi_prov_connect()
 * 用当前已设好的 STA 配置异步发起连接（内部即 esp_wifi_connect()）。
 * 非阻塞：调用后立即返回，连接结果通过事件回调 + 事件组通知。 */
esp_err_t wifi_prov_connect(void)
{
    sys_state_log("WIFI_CONNECT_START", "发起连接 ssid=\"%s\"",
                  s_target_ssid[0] ? s_target_ssid : s_sta_ssid);
    return esp_wifi_connect();
}

/* wifi_prov_try_connect()
 * 阻塞式连接：发起连接后，调用任务（通常是 main 任务）会挂起，
 * 等待事件组出现 STA_CONNECTED_BIT 或 STA_FAIL_BIT，或超时（默认 15s）。
 * 返回 true 表示连上并拿到 IP；false 表示超时/失败。 */
bool wifi_prov_try_connect(uint32_t timeout_ms)
{
    sys_state_log("WIFI_CONNECT_START", "用已存凭证自动连接 ssid=\"%s\" 超时=%ums",
                  s_target_ssid, (unsigned)timeout_ms);
    xEventGroupClearBits(s_wifi_event_group, STA_CONNECTED_BIT | STA_FAIL_BIT);
    esp_wifi_connect();
    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_event_group,
        STA_CONNECTED_BIT | STA_FAIL_BIT,
        pdTRUE, pdFALSE,
        timeout_ms / portTICK_PERIOD_MS);
    bool ok = (bits & STA_CONNECTED_BIT) != 0;
    sys_state_log("WIFI_CONNECT_RESULT", "自动连接 %s ssid=\"%s\" ip=%s",
                  ok ? "成功" : "失败（保持配网模式）", s_target_ssid, s_ip_str);
    return ok;
}

/* wifi_prov_scan()
 * 扫描周围可用 WiFi 热点，最多取 max 个，填入 aps 数组。
 * 返回实际扫描到的数量。供 Web 层 /scan 接口向手机返回 WiFi 列表。 */
int wifi_prov_scan(wifi_ap_record_t *aps, int max)
{
    uint16_t total = 0;
    esp_wifi_scan_start(NULL, true);
    esp_wifi_scan_get_ap_num(&total);
    uint16_t n = (total > max) ? (uint16_t)max : total;
    esp_wifi_scan_get_ap_records(&n, aps);
    return (int)n;
}

/* wifi_prov_clear()
 * 清除 NVS 中保存的 WiFi 账号密码（ssid / password），
 * 用于"重新配网"：清除后下次上电将回到配网模式。 */
esp_err_t wifi_prov_clear(void)
{
    sys_state_log("WIFI_CLEAR", "清除 NVS 中保存的 WiFi 凭证，重启后回到配网模式");
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_key(h, "ssid");
        nvs_erase_key(h, "password");
        nvs_commit(h);
        nvs_close(h);
    }
    return ESP_OK;
}

/* wifi_prov_is_connected()
 * 返回当前是否已连上外部 WiFi（供 Web 层判断显示配置页还是后台）。 */
bool wifi_prov_is_connected(void)     { return s_sta_connected; }
/* wifi_prov_get_ip_str()
 * 返回当前 STA 的 IP 字符串（供 Web 层 /status 显示）。 */
const char *wifi_prov_get_ip_str(void) { return s_ip_str; }

/* ---------- 状态查询（供 /status 页面） ---------- */
bool        wifi_prov_is_ap_started(void)   { return s_ap_started; }
int         wifi_prov_ap_sta_count(void)    { return s_ap_sta_count; }
const char *wifi_prov_get_ssid(void)        { return s_sta_ssid; }
const char *wifi_prov_get_target_ssid(void) { return s_target_ssid; }
