idf_component_register(SRCS "src/sirena_sensors.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_i2c esp_timer)
