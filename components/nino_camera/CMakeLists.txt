idf_component_register(SRCS "src/cam_stream.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_http_server esp_driver_jpeg esp_timer esp_netif
                                esp_hw_support esp_video sirena_sensors esp_driver_i2c heap)
