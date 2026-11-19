idf_component_register(SRCS
                           "src/nino_wifi.c"
                           "src/nino_ble.c"
                           "src/nino_http.c"
                           "src/nino_stream.c"
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS "src"
                       REQUIRES freertos esp_wifi esp_netif esp_event nvs_flash
                                esp_http_server mdns bt esp_timer app_update
                                esp_system heap)
