#pragma once

#include "esp_http_server.h"

/* 启动内置 Web 服务器，注册全部 URI 处理函式，返回句柄 */
httpd_handle_t start_webserver(void);
