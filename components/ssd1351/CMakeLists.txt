idf_component_register(SRCS "ssd1351.c"
                       INCLUDE_DIRS "include"
                       REQUIRES driver esp_driver_gpio esp_driver_spi freertos)
