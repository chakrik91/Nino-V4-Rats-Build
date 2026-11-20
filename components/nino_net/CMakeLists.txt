idf_component_register(SRCS
                           "src/nino_wifi.c"
                           "src/nino_ble.c"
                           "src/nino_http.c"
                           "src/nino_stream.c"
                           "src/nino_server_link.c"
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS "src"
                       REQUIRES freertos esp_wifi esp_netif esp_event nvs_flash
                                esp_http_server esp_http_client esp_websocket_client
                                esp-tls mdns bt esp_timer app_update
                                esp_system heap nino_camera mbedtls esp-sr)
