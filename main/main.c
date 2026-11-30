/*
 * main.c — 固件入口文件
 * -------------------------------------------------------
 * app_main() 由 ESP-IDF 在 FreeRTOS 调度器启动后放进 "main" 任务里调用。
 *
 * 启动顺序：
 *   1. 日志级别 + 统一状态打印模块
 *   2. 初始化 NVS（掉电保存区，用于存 WiFi 账号密码）
 *   3. 启动运动控制层（CAN/TWAI + CANopen + 电机 + 失联看门狗）
 *      —— 放在后台任务里自动重试，没接电机也不会卡住后面的网络功能
 *   4. 初始化 WiFi（APSTA 双模：自己开热点 + 同时去连外部 WiFi）
 *   5. 初始化 mDNS（让设备可通过 http://esp32.local 访问）
 *   6. 若 NVS 里已有存过的账号 → 自动尝试连接（最多等 15 秒）
 *   7. 启动 Web 服务器（配置页 / 小车键盘控制台）
 *   8. 启动 DNS 强制门户任务（手机一连热点就自动弹配置页）
 *   9. 启动 ROS 预留接口层（UDP :9090 / Twist 语义）
 *  10. 启动外部摇杆接收接口（UDP :9091 / 归一化 x,y 轴）
 *  11. 串口打印就绪信息
 *
 * 上述每一步的状态变化都会由 sys_state_log() 打一行 [STATE] 日志。
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_system.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "mdns.h"
#include "config.h"
#include "sys_state.h"
#include "wifi_prov.h"
#include "web_server.h"
#include "dns_captive.h"
#include "vehicle_ctrl.h"
#include "ros_if.h"
#include "remote_if.h"

static const char *TAG = "main";

/* init_mdns()
 * 初始化 mDNS：局域网内可用 http://esp32.local 访问，无需记忆 IP。
 * 前提：手机/电脑与 ESP32 处于同一局域网。
 * 注意：Windows 默认不解析 .local，需装 Bonjour 或改用 ESP32 的真实 IP。 */
static void init_mdns(void)
{
    mdns_init();
    mdns_hostname_set("esp32");
    mdns_instance_name_set("ESP32 WiFi Provisioning");
    mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    sys_state_log("MDNS_UP", "mDNS 已注册主机名 esp32.local（HTTP 服务 80 端口）");
}
    /* 终端中使用idf.py -p COMX monitor打印日志，其中X替换为实际的串口名称 */
void app_main(void)
{
    /* 统一日志级别：INFO / WARN / ERROR 都会打印 */
    
    esp_log_level_set("*", ESP_LOG_INFO);

    /* 1. 状态打印模块最先就绪，后面的每一步都能被记录 */
    sys_state_init();
    sys_state_log("BOOT", "ESP32 上电启动：WiFi 配网 + CAN 电机控制 + ROS 预留接口");

    /* 2. NVS */
    ESP_ERROR_CHECK(nvs_flash_init());
    sys_state_log("BOOT", "NVS 非易失存储已初始化");

    /* 3. 运动控制层：内部创建后台任务，负责 TWAI/CANopen 初始化、电机使能、
     *    失联急停看门狗。没接 CAN 线时每 2s 自动重试，不阻塞网络功能。 */
    vehicle_ctrl_init();

    /* 4. WiFi：APSTA 双模，AP 热点固定 192.168.4.1 */
    ESP_ERROR_CHECK(wifi_prov_init());
    /* 5. mDNS */
    init_mdns();

    /* 6. 尝试用之前存过的账号自动连网 */
    wifi_creds_t creds;
    if (wifi_prov_load_creds(&creds)) {
        sys_state_log("BOOT", "发现已存 WiFi 凭证 ssid=\"%s\"，开始自动连接", creds.ssid);
        wifi_prov_set_sta_config(creds.ssid, creds.password);
        (void)wifi_prov_try_connect(15000);   /* 结果状态由 wifi_prov 内部打印 */
    } else {
        sys_state_log("BOOT", "未找到已存 WiFi 凭证，等待网页配网");
    }

    /* 7. Web 服务（配置页 + 小车键盘控制台） */
    start_webserver();
    /* 8. DNS 强制门户 */
    dns_captive_start();
    /* 9. ROS 预留接口层（Twist / UDP:9090） */
    ros_if_init();
    /* 10. 外部 ESP32 + 摇杆接收接口（归一化轴 / UDP:9091） */
    remote_if_init();

    /* 11. 就绪信息 */
    sys_state_log("READY",
                  "=== 系统就绪 === 热点=%s(%s) 配置页=http://%s CAN=%dKbps node=%d "
                  "失联急停=%dms ROS=%s",
                  AP_SSID, AP_PASSWORD, AP_IP_STR,
                  CAN_BAUDRATE_KBPS, MOTOR_NODE_ID, CMD_TIMEOUT_MS,
                  ros_if_transport_name());

    ESP_LOGI(TAG, "=== ESP32 小车固件就绪 ===");
    ESP_LOGI(TAG, "热点: %s  密码: %s", AP_SSID, AP_PASSWORD);
    ESP_LOGI(TAG, "配置页: http://%s （手机连此热点访问）", AP_IP_STR);
    ESP_LOGI(TAG, "控制台: http://esp32.local/admin （键盘 WASD/方向键控制小车）");
#if USE_STATIC_IP
    ESP_LOGI(TAG, "STA 静态 IP: %s （需与路由器网段一致）", STA_STATIC_IP);
#else
    ESP_LOGI(TAG, "STA 由路由器 DHCP 分配 IP，连上后用 http://esp32.local 访问");
    ESP_LOGI(TAG, "若 esp32.local 打不开，看上方串口日志的 Got IP 或查路由器已连接设备");
#endif
}
