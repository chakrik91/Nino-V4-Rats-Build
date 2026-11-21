idf_component_register(SRCS "nino_eye_idle.c" "src/nino_eye.c"
                       INCLUDE_DIRS "include"
                       REQUIRES ssd1351 freertos driver esp_driver_gpio)
