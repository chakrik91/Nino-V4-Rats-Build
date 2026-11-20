idf_component_register(SRCS
                           "src/nino_wifi.c"
                           "src/nino_http.c"
                           "src/nino_media_key.c"
                           "src/nino_stream.c"
                           "src/nino_server_link.c"
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS "src"
                       REQUIRES freertos esp_wifi esp_netif esp_event nvs_flash
                                esp_http_server esp_https_server esp_http_client esp_websocket_client
                                esp-tls mdns esp_timer app_update sirena_net
                                esp_system heap nino_camera mbedtls esp-sr)

# The media server is always the TLS one, with the robot's own identity (nino_media_key.c).
target_compile_definitions(${COMPONENT_LIB} PRIVATE NINO_MEDIA_TLS=1)
