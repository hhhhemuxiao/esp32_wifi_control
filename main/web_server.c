/*
 * web_server.c — 内置 Web 服务器与后台 Demo
 * -------------------------------------------------------
 * 基于 esp_http_server，提供一组 URI 接口：
 *   GET  /              按状态显示配置页或后台 Demo
 *   GET  /config        配置页（用于"重新配网"链接）
 *   GET  /admin         后台 Demo 页
 *   GET  /scan          返回周围 WiFi 列表的 JSON
 *   POST /connect       接收 ssid/password，保存并连网
 *   GET  /status        返回全量状态 JSON（前端每秒轮询）
 *   GET  /events?since= 返回增量状态事件 JSON（前端结果返回框轮询）
 *   GET  /drive         键盘/方向按钮速度指令 l,r（前端 100ms 上报作为心跳）
 *   GET  /cmd_vel       ROS 语义调试入口 linear,angular（与 UDP 9090 等价）
 *   GET  /calib         读取/设置运行时方向校准（物理轮极性，现场免烧录调方向）
 *   GET  /gpio          切换板载 LED（后台 Demo 按钮）
 *   GET  /reset         清除凭证并重启
 *   GET  /generate_204, /hotspot-detect.html  骗过 iOS/安卓 captive 检测
 * 另外负责 LED GPIO 的初始化，以及所有 HTTP 侧的状态打印。
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "wifi_prov.h"
#include "sys_state.h"
#include "vehicle_ctrl.h"
#include "ros_if.h"
#include "remote_if.h"
#include "config.h"
#include "pages.h"

#define LED_GPIO 2
static int s_led_state = 0;

/* ---------- 小工具 ---------- */

/* json_escape()
 * 把字符串转义为安全的 JSON 字符串：转义双引号与反斜杠，
 * 跳过控制字符，防止 WiFi 名称里的特殊字符破坏 JSON 结构。 */
static void json_escape(const char *in, char *out, size_t outsz)
{
    size_t j = 0;
    for (size_t i = 0; in[i] && j + 1 < outsz; i++) {
        char c = in[i];
        if (c == '"' || c == '\\') {
            if (j + 2 >= outsz) break;
            out[j++] = '\\'; out[j++] = c;
        } else if ((unsigned char)c < 0x20) {
            continue; /* 跳过控制字符 */
        } else {
            out[j++] = c;
        }
    }
    out[j] = 0;
}

/* is_hex()
 * 判断字符是否为十六进制数字（0-9 a-f A-F），供 url_decode 使用。 */
static int is_hex(char c)
{
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
           (c >= 'A' && c <= 'F');
}

/* url_decode()
 * URL 解码：把 %XX 还原成对应字符，把 '+' 还原成空格。
 * 用于解析网页 POST 过来的 ssid/password（可能含中文/特殊字符）。 */
static void url_decode(const char *in, char *out, size_t outsz)
{
    size_t i = 0, j = 0;
    while (in[i] && j + 1 < outsz) {
        if (in[i] == '%' && is_hex(in[i + 1]) && is_hex(in[i + 2])) {
            char h[3] = {in[i + 1], in[i + 2], 0};
            out[j++] = (char)strtol(h, NULL, 16);
            i += 3;
        } else if (in[i] == '+') {
            out[j++] = ' '; i++;
        } else {
            out[j++] = in[i++];
        }
    }
    out[j] = 0;
}

/* sanitize_tag()
 * 清洗前端传来的方向标签：只保留字母/数字/下划线/连字符。
 * 因为它会进入串口状态日志与 /status JSON，必须过滤掉引号、换行等字符。 */
static void sanitize_tag(const char *in, char *out, size_t outsz)
{
    size_t j = 0;
    if (in) {
        for (size_t i = 0; in[i] && j + 1 < outsz; i++) {
            char c = in[i];
            if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                (c >= '0' && c <= '9') || c == '_' || c == '-') {
                out[j++] = c;
            }
        }
    }
    out[j] = 0;
    if (j == 0) snprintf(out, outsz, "stop");
}

/* 从查询串里安全取一个整数参数，取不到就返回 def */
static int query_int(const char *query, const char *key, int def)
{
    char val[32];
    if (httpd_query_key_value(query, key, val, sizeof(val)) != ESP_OK) return def;
    return atoi(val);
}

/* ---------- 页面 ---------- */

/* serve_config()
 * 向浏览器返回配置页 HTML（CONFIG_PAGE，定义在 pages.h）。 */
static esp_err_t serve_config(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, CONFIG_PAGE, HTTPD_RESP_USE_STRLEN);
}
/* serve_admin()
 * 向浏览器返回后台 Demo 页 HTML（ADMIN_PAGE）。 */
static esp_err_t serve_admin(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, ADMIN_PAGE, HTTPD_RESP_USE_STRLEN);
}
/* root_get()
 * 处理根路径 GET /：根据当前是否已连上外部 WiFi，
 * 自动返回后台页（已连）或配置页（未连）。 */
static esp_err_t root_get(httpd_req_t *req)
{
    return wifi_prov_is_connected() ? serve_admin(req) : serve_config(req);
}
/* captive_get()
 * 处理 captive 检测路径：一律返回配置页，
 * 让 iOS/安卓在连上热点后自动弹出配网页。 */
static esp_err_t captive_get(httpd_req_t *req)
{
    return serve_config(req); /* 让手机 captive 检测弹出配置页 */
}

/* ---------- /scan ---------- */
/* scan_get()
 * 处理 GET /scan：调用 wifi_prov_scan() 扫描周围 WiFi，
 * 拼成 JSON（含 ssid/rssi/auth/ch）返回给前端页面渲染列表。 */
static esp_err_t scan_get(httpd_req_t *req)
{
    wifi_ap_record_t aps[24];
    int n = wifi_prov_scan(aps, 24);
    char buf[3072];
    int len = snprintf(buf, sizeof(buf), "{\"networks\":[");
    for (int i = 0; i < n; i++) {
        char esc[64];
        json_escape((const char *)aps[i].ssid, esc, sizeof(esc));
        len += snprintf(buf + len, sizeof(buf) - len,
                        "%s{\"ssid\":\"%s\",\"rssi\":%d,\"auth\":%d,\"ch\":%d}",
                        i ? "," : "", esc, aps[i].rssi,
                        (aps[i].authmode != WIFI_AUTH_OPEN) ? 1 : 0,
                        aps[i].primary);
    }
    len += snprintf(buf + len, sizeof(buf) - len, "]}");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, len);
}

/* ---------- /connect ---------- */
/* connect_post()
 * 处理 POST /connect：读取请求体（表单格式 ssid=..&password=..），
 * URL 解码后取出 ssid/password，保存到 NVS 并发起连接，
 * 立即返回 {"status":"connecting"}（不阻塞，结果由前端轮询 /status）。 */
static esp_err_t connect_post(httpd_req_t *req)
{
    char body[256];
    int total = req->content_len;
    int got = 0;
    while (got < total && got < (int)sizeof(body) - 1) {
        int r = httpd_req_recv(req, body + got, total - got);
        if (r <= 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
            return ESP_FAIL;
        }
        got += r;
    }
    body[got] = 0;

    char ssid[33] = {0}, pass[65] = {0};
    char *tok = strtok(body, "&");
    while (tok) {
        char *eq = strchr(tok, '=');
        if (eq) {
            *eq = 0;
            char k[32] = {0}, v[96] = {0};
            url_decode(tok, k, sizeof(k));
            url_decode(eq + 1, v, sizeof(v));
            if (strcmp(k, "ssid") == 0)     strncpy(ssid, v, sizeof(ssid) - 1);
            if (strcmp(k, "password") == 0) strncpy(pass, v, sizeof(pass) - 1);
        }
        tok = strtok(NULL, "&");
    }

    if (strlen(ssid) == 0) {
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req,
            "{\"status\":\"error\",\"msg\":\"ssid 为空\"}", HTTPD_RESP_USE_STRLEN);
    }

    /* 状态打印：网页端发起了配网（这也是一次 ESP 状态改变） */
    sys_state_log("WIFI_CONNECT_REQ",
                  "网页提交配网请求 ssid=\"%s\"，准备切换目标 WiFi", ssid);

    wifi_prov_set_sta_config(ssid, pass);
    wifi_prov_connect();

    char resp[160];
    snprintf(resp, sizeof(resp),
             "{\"status\":\"connecting\",\"ssid\":\"%s\"}", ssid);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

/* ---------- /drive（网页键盘 / 方向按钮控制小车） ---------- */
/* drive_get()
 * 处理 GET /drive?l=<rpm>&r=<rpm>&tag=<方向>&speed=<上限>。
 * 前端每 100ms 上报一次当前按键状态（即心跳），松键/失焦时上报 0,0。
 * 服务端只做限幅与清洗，真正的失联急停由 vehicle_ctrl 的看门狗负责。 */
static esp_err_t drive_get(httpd_req_t *req)
{
    char query[192] = {0};
    (void)httpd_req_get_url_query_str(req, query, sizeof(query));

    int l     = query_int(query, "l", 0);
    int r     = query_int(query, "r", 0);
    int speed = query_int(query, "speed", DEFAULT_DRIVE_RPM);

    char tag_raw[32] = "stop", tag[20] = "stop";
    if (httpd_query_key_value(query, "tag", tag_raw, sizeof(tag_raw)) == ESP_OK) {
        sanitize_tag(tag_raw, tag, sizeof(tag));
    }

    /* 服务端二次限幅：即使 URL 被篡改，也不会超过页面设定的速度上限 */
    int lim = (speed > 0 && speed < MAX_DRIVE_RPM) ? speed : MAX_DRIVE_RPM;
    if (l >  lim) l =  lim;
    if (l < -lim) l = -lim;
    if (r >  lim) r =  lim;
    if (r < -lim) r = -lim;

    /* 提交到统一指令层；CMD_WEB 状态打印在 vehicle_ctrl_submit() 内完成 */
    vehicle_ctrl_submit(CMD_SRC_WEB, (int16_t)l, (int16_t)r, tag);

    char resp[160];
    snprintf(resp, sizeof(resp),
             "{\"ok\":true,\"l\":%d,\"r\":%d,\"tag\":\"%s\",\"timeout_ms\":%u}",
             l, r, tag, (unsigned)CMD_TIMEOUT_MS);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

/* ---------- /cmd_vel（ROS 语义的调试入口，走同一 ros_if 通道） ---------- */
/* cmd_vel_get()
 * 处理 GET /cmd_vel?linear=<m/s>&angular=<rad/s>。
 * 与 UDP :9090 完全等价，方便在没有 ROS 环境时用浏览器 / curl 验证预留接口。 */
static esp_err_t cmd_vel_get(httpd_req_t *req)
{
    char query[192] = {0};
    (void)httpd_req_get_url_query_str(req, query, sizeof(query));
    char val[32];
    float lin = 0.0f, ang = 0.0f;
    if (httpd_query_key_value(query, "linear",  val, sizeof(val)) == ESP_OK) lin = strtof(val, NULL);
    if (httpd_query_key_value(query, "angular", val, sizeof(val)) == ESP_OK) ang = strtof(val, NULL);

    ros_twist_t twist = { .linear_x = lin, .angular_z = ang };
    ros_if_push_twist(&twist, "http-cmd_vel");

    char resp[128];
    snprintf(resp, sizeof(resp),
             "{\"ok\":true,\"topic\":\"cmd_vel\",\"linear_mm_s\":%d,\"angular_mrad_s\":%d}",
             (int)(lin * 1000.0f), (int)(ang * 1000.0f));
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

/* ---------- /calib（运行时方向校准，现场免烧录修正 90° 方向错位） ---------- */
/* calib_get()
 * 处理 GET /calib：不带参数返回当前校准；带 inv_l / inv_r / swap 则先设置再返回。
 * 三个开关的语义见 config.h 与 drive_map.h：
 *   inv_l / inv_r : 单独翻转某一轮的正转方向
 *   swap          : 左右轮接到了对方通道（等价于左右转整体取反）
 * 修改后 vehicle_ctrl_set_calib() 会立即按新映射重发当前目标速度并打印状态。 */
static esp_err_t calib_get(httpd_req_t *req)
{
    char query[96] = {0};
    (void)httpd_req_get_url_query_str(req, query, sizeof(query));

    char val[8];
    int inv_l = -1, inv_r = -1, swap = -1;   /* -1 = 该参数没传，保持原值 */
    if (httpd_query_key_value(query, "inv_l", val, sizeof(val)) == ESP_OK) inv_l = atoi(val);
    if (httpd_query_key_value(query, "inv_r", val, sizeof(val)) == ESP_OK) inv_r = atoi(val);
    if (httpd_query_key_value(query, "swap",  val, sizeof(val)) == ESP_OK) swap  = atoi(val);

    if (inv_l >= 0 || inv_r >= 0 || swap >= 0) {
        bool il, ir, sw;
        vehicle_ctrl_get_calib(&il, &ir, &sw);
        if (inv_l >= 0) il = (inv_l != 0);
        if (inv_r >= 0) ir = (inv_r != 0);
        if (swap  >= 0) sw = (swap  != 0);
        vehicle_ctrl_set_calib(il, ir, sw);
    }

    bool il, ir, sw;
    vehicle_ctrl_get_calib(&il, &ir, &sw);
    char text[96];
    snprintf(text, sizeof(text), "左轮反相=%s 右轮反相=%s 通道交换=%s",
             il ? "开" : "关", ir ? "开" : "关", sw ? "开" : "关");

    char resp[192];
    snprintf(resp, sizeof(resp),
             "{\"inv_l\":%s,\"inv_r\":%s,\"swap\":%s,\"text\":\"%s\"}",
             il ? "true" : "false", ir ? "true" : "false",
             sw ? "true" : "false", text);
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

/* ---------- /events（统一结果返回框的数据源） ---------- */
/* events_get()
 * 处理 GET /events?since=<seq>：返回序号大于 since 的状态事件 JSON 数组。
 * WEB / ROS / 摇杆的指令回执、急停、CAN 下发结果都走 sys_state_log()，
 * 因此这里天然覆盖所有来源，不需要每个接口单独维护一份回执队列。
 * 前端拿到 seq 后作为下一次的 since，实现增量拉取、不重复显示。 */
static esp_err_t events_get(httpd_req_t *req)
{
    char query[64] = {0};
    (void)httpd_req_get_url_query_str(req, query, sizeof(query));
    uint32_t since = 0;
    char val[24];
    if (httpd_query_key_value(query, "since", val, sizeof(val)) == ESP_OK) {
        since = (uint32_t)strtoul(val, NULL, 10);
    }

    char buf[4096];
    uint32_t latest = 0;
    int len = sys_state_events_json(since, buf, sizeof(buf), &latest);
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, len);
}

/* ---------- /status ---------- */
/* status_get()
 * 返回全量状态 JSON：WiFi、AP 热点、CAN/电机、当前指令与失联倒计时、
 * ROS 接口、状态事件序号与最近一条状态日志。前端每秒轮询一次。 */
static esp_err_t status_get(httpd_req_t *req)
{
    bool conn = wifi_prov_is_connected();
    bool cal_inv_l = false, cal_inv_r = false, cal_swap = false;
    vehicle_ctrl_get_calib(&cal_inv_l, &cal_inv_r, &cal_swap);
    bool ramp_active = false;
    int  ramp_pct = 0;
    int16_t ramp_out_l = 0, ramp_out_r = 0;
    vehicle_ctrl_get_ramp(&ramp_active, &ramp_pct, &ramp_out_l, &ramp_out_r);

    char last[256], last_esc[320];
    char ssid_esc[80], ap_esc[80], tag_esc[48];
    int16_t cl = 0, cr = 0;
    uint32_t age_ms = 0;
    cmd_source_t src = CMD_SRC_NONE;
    char tag[20] = "stop";

    vehicle_ctrl_get_cmd(&cl, &cr, &age_ms, &src, tag, sizeof(tag));
    sys_state_get_last(last, sizeof(last));

    json_escape(last, last_esc, sizeof(last_esc));
    json_escape(wifi_prov_get_ssid(), ssid_esc, sizeof(ssid_esc));
    json_escape(AP_SSID, ap_esc, sizeof(ap_esc));
    json_escape(tag, tag_esc, sizeof(tag_esc));

    char buf[1792];   /* 含方向校准、斜坡进度、摇杆接口与 last_event */
    snprintf(buf, sizeof(buf),
        "{\"sta_connected\":%s,\"ip\":\"%s\",\"ap_ip\":\"%s\",\"mode\":\"%s\","
        "\"ap_started\":%s,\"ap_ssid\":\"%s\",\"ap_sta_count\":%d,\"sta_ssid\":\"%s\","
        "\"motor_ready\":%s,\"hb_alive\":%s,\"estop\":%s,\"safety_stopped\":%s,"
        "\"cmd_src\":\"%s\",\"cmd_tag\":\"%s\",\"cmd_l\":%d,\"cmd_r\":%d,"
        "\"cmd_age_ms\":%u,\"cmd_timeout_ms\":%u,\"cmd_count\":%u,"
        "\"ros_enabled\":%s,\"ros_transport\":\"%s\",\"ros_port\":%d,"
        "\"ros_pkts\":%u,\"ros_age_ms\":%u,"
        "\"calib_inv_l\":%s,\"calib_inv_r\":%s,\"calib_swap\":%s,"
        "\"ramp_active\":%s,\"ramp_pct\":%d,\"ramp_ms\":%u,"
        "\"out_l\":%d,\"out_r\":%d,"
        "\"joy_enabled\":%s,\"joy_pkts\":%u,\"joy_age_ms\":%u,"
        "\"event_seq\":%u,\"uptime_ms\":%u,\"last_event\":\"%s\"}",
        conn ? "true" : "false",
        wifi_prov_get_ip_str(), AP_IP_STR, conn ? "admin" : "config",
        wifi_prov_is_ap_started() ? "true" : "false",
        ap_esc, wifi_prov_ap_sta_count(), ssid_esc,
        vehicle_ctrl_is_motor_ready()    ? "true" : "false",
        vehicle_ctrl_is_heartbeat_alive()? "true" : "false",
        vehicle_ctrl_is_estop()          ? "true" : "false",
        vehicle_ctrl_is_safety_stopped() ? "true" : "false",
        cmd_source_name(src), tag_esc, (int)cl, (int)cr,
        (unsigned)age_ms,
        (unsigned)vehicle_ctrl_timeout_ms(),
        (unsigned)vehicle_ctrl_cmd_count(),
        ros_if_is_enabled() ? "true" : "false",
        ros_if_transport_name(), (int)ROS_UDP_PORT,
        (unsigned)ros_if_packet_count(),
        (unsigned)ros_if_last_age_ms(),
        cal_inv_l ? "true" : "false",
        cal_inv_r ? "true" : "false",
        cal_swap  ? "true" : "false",
        ramp_active ? "true" : "false",
        ramp_pct,
        (unsigned)vehicle_ctrl_ramp_ms(),
        (int)ramp_out_l, (int)ramp_out_r,
        remote_if_is_enabled() ? "true" : "false",
        (unsigned)remote_if_packet_count(),
        (unsigned)remote_if_last_age_ms(),
        (unsigned)sys_state_seq(),
        (unsigned)sys_state_uptime_ms(),
        last_esc);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

/* ---------- /gpio（切换 LED） ---------- */
/* gpio_get()
 * 处理 GET /gpio：翻转 LED 状态并写到 GPIO，返回 "on"/"off"。
 * 后台 Demo 页的"切换 LED"按钮即调用此接口。 */
static esp_err_t gpio_get(httpd_req_t *req)
{
    s_led_state ^= 1;
    gpio_set_level(LED_GPIO, s_led_state);
    sys_state_log("GPIO_LED", "网页切换板载 LED (GPIO%d) -> %s",
                  LED_GPIO, s_led_state ? "ON" : "OFF");
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_send(req, s_led_state ? "on" : "off", HTTPD_RESP_USE_STRLEN);
}

/* ---------- /reset（清凭证并重启） ---------- */
/* reset_get()
 * 处理 GET /reset：清除 NVS 中的 WiFi 凭证，返回提示后重启芯片，
 * 重启后回到配网模式，可重新设置网络。 */
static esp_err_t reset_get(httpd_req_t *req)
{
    sys_state_log("RESET", "网页请求清除 WiFi 凭证并重启，即将回到配网模式");
    wifi_prov_clear();
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_send(req, "已清除凭证，正在重启...", HTTPD_RESP_USE_STRLEN);
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;
}

/* ---------- 启动 ---------- */
/* start_webserver()
 * 初始化 LED GPIO，配置并启动 esp_http_server，
 * 注册上面所有 URI 处理函式，返回服务器句柄。 */
httpd_handle_t start_webserver(void)
{
    gpio_reset_pin(LED_GPIO);
    gpio_set_direction(LED_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(LED_GPIO, 0);

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 10240;   /* /events 会拼 4KB JSON，留足 HTTP 任务栈 */
    config.max_uri_handlers = 16;

    httpd_handle_t server = NULL;
    if (httpd_start(&server, &config) == ESP_OK) {
        static const httpd_uri_t uris[] = {
            {.uri = "/",                    .method = HTTP_GET,  .handler = root_get},
            {.uri = "/config",              .method = HTTP_GET,  .handler = serve_config},
            {.uri = "/admin",               .method = HTTP_GET,  .handler = serve_admin},
            {.uri = "/scan",                .method = HTTP_GET,  .handler = scan_get},
            {.uri = "/connect",             .method = HTTP_POST, .handler = connect_post},
            {.uri = "/status",              .method = HTTP_GET,  .handler = status_get},
            {.uri = "/events",              .method = HTTP_GET,  .handler = events_get},
            {.uri = "/drive",               .method = HTTP_GET,  .handler = drive_get},
            {.uri = "/cmd_vel",             .method = HTTP_GET,  .handler = cmd_vel_get},
            {.uri = "/calib",               .method = HTTP_GET,  .handler = calib_get},
            {.uri = "/gpio",                .method = HTTP_GET,  .handler = gpio_get},
            {.uri = "/reset",               .method = HTTP_GET,  .handler = reset_get},
            {.uri = "/generate_204",        .method = HTTP_GET,  .handler = captive_get},
            {.uri = "/hotspot-detect.html", .method = HTTP_GET,  .handler = captive_get},
        };
        for (int i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
            httpd_register_uri_handler(server, &uris[i]);
        }
        sys_state_log("WEBSRV_UP",
                      "Web 服务器已启动 (端口 80)：配置页 / 、控制台 /admin、"
                      "键盘 /drive、ROS /cmd_vel、校准 /calib、状态 /status、回执 /events");
    } else {
        sys_state_log("WEBSRV_UP", "Web 服务器启动失败");
    }
    return server;
}
