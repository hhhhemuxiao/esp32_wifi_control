#pragma once

/* 启动 DNS 强制门户任务：把所有域名解析到 AP 的 192.168.4.1，
   让连上 ESP32 热点的手机自动弹出配置页 */
void dns_captive_start(void);
