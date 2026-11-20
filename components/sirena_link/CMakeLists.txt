if(IDF_VERSION_MAJOR GREATER_EQUAL 6)
    set(json_component cjson)
else()
    set(json_component json)
endif()
idf_component_register(SRCS "src/control.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES sirena_net sirena_profile esp_http_server esp_app_format
                                     esp_hw_support ${json_component} lwip log)
