if(IDF_VERSION_MAJOR GREATER_EQUAL 6)
    set(json_component cjson)
else()
    set(json_component json)
endif()
idf_component_register(SRCS "src/net.c" "src/net_wifi.c" "src/net_ble.c"
                            "src/net_manager.c" "src/net_store.c" "src/net_gatt.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_event
                       PRIV_REQUIRES esp_wifi esp_netif esp_hosted bt
                                     esp_app_format sirena_profile nvs_flash esp_timer ${json_component})
