idf_component_register(
    SRCS "main.c" "wifi_prov.c" "web_server.c" "dns_captive.c"
         "sys_state.c" "vehicle_ctrl.c" "ros_if.c" "remote_if.c"
         "twai_can.c" "canopen.c" "zlac8015d.c"
    INCLUDE_DIRS "."
    REQUIRES esp_wifi esp_netif nvs_flash esp_event freertos esp_http_server
             mdns esp_driver_gpio driver lwip esp_driver_twai esp_timer
)
