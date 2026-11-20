idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES nvs_flash app_update esp_psram spi_flash nino_behaviours sirena_net)
