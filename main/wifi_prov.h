#pragma once

#include <stdbool.h>
#include "esp_wifi.h"
#include "esp_netif.h"

/* ===== 可配置项 ===== */
#define AP_SSID        "ESP32-Config"   // ESP32 自己的热点名称
#define AP_PASSWORD    "12345678"        // 热点密码（WPA2 至少 8 位）
#define AP_IP_OCTET_4  1                 // AP 网关 = 192.168.4.1
#define AP_IP_STR      "192.168.4.1"

// 静态 IP 兜底：默认关闭(0)。开启(1)后 ESP32 会写死下面这个 IP。
// 注意【必须等于你路由器的网段】，否则 ESP32 拿不到正确网关、手机也对不通它。
// 想要“固定 IP”最稳的做法其实是在路由器里做 DHCP 保留(绑定 MAC)。
// 普通情况保持 0：由路由器 DHCP 分配，再用 esp32.local(mDNS) 访问即可。
#define USE_STATIC_IP  0
#define STA_STATIC_IP  "192.168.1.50"   // 仅 USE_STATIC_IP=1 时生效，需改成你的网段
#define STA_GATEWAY    "192.168.1.1"
#define STA_NETMASK    "255.255.255.0"

#define NVS_NAMESPACE  "wifi_prov"

typedef struct {
    char ssid[33];
    char password[65];
    bool has_credentials;
} wifi_creds_t;

/* ===== 接口 ===== */
esp_err_t wifi_prov_init(void);                       // 初始化 WiFi(APSTA)、AP、事件
bool      wifi_prov_load_creds(wifi_creds_t *c);      // 从 NVS 读取已存账号
esp_err_t wifi_prov_set_sta_config(const char *ssid,  // 设置 STA 配置并保存到 NVS（不连接）
                                   const char *password);
esp_err_t wifi_prov_connect(void);                    // 异步发起 STA 连接
bool      wifi_prov_try_connect(uint32_t timeout_ms); // 连接并阻塞等待结果
int       wifi_prov_scan(wifi_ap_record_t *aps, int max); // 扫描周围 WiFi
esp_err_t wifi_prov_clear(void);                      // 清除已存账号
bool      wifi_prov_is_connected(void);               // 当前是否已连上外部 WiFi
const char *wifi_prov_get_ip_str(void);               // 当前 STA IP 字符串

/* ===== 状态查询（供 /status 页面与状态打印使用） ===== */
bool        wifi_prov_is_ap_started(void);            // 自身热点是否已开启
int         wifi_prov_ap_sta_count(void);             // 当前连上热点的设备数
const char *wifi_prov_get_ssid(void);                 // 当前/最近关联的外部 WiFi 名称
const char *wifi_prov_get_target_ssid(void);          // 最近一次提交要连接的 WiFi 名称
