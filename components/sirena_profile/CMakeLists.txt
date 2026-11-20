idf_component_register(SRCS "src/profile.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES esp_hw_support esp_partition nvs_flash log)
