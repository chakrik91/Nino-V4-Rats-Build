# Sirena ESP32-P4 robot firmware
cmake_minimum_required(VERSION 3.16)

set(PROJECT_VER "0.8.33")

# Provisioned robots keep their serial at this address; moving it would lose it.
file(STRINGS "${CMAKE_CURRENT_LIST_DIR}/partitions.csv" sirena_id_row REGEX "^sirena_id,")
if(NOT sirena_id_row MATCHES "^sirena_id, +data, +nvs, +0x11000, +0x3000$")
    message(FATAL_ERROR "partitions.csv: sirena_id must stay at 0x11000, size 0x3000")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# esp_ipa reads this while its own CMakeLists runs, which is inside project().
# The generator splits the path on spaces, so the tuning file is copied out of this tree.
set(imx219_ipa_src "${CMAKE_CURRENT_LIST_DIR}/main/imx219_ipa.json")
file(TO_CMAKE_PATH "$ENV{LOCALAPPDATA}/imx219-ipa" imx219_ipa_dir)
set(imx219_ipa_dst "${imx219_ipa_dir}/imx219_default.json")
if(EXISTS "${imx219_ipa_src}")
    file(MAKE_DIRECTORY "${imx219_ipa_dir}")
    file(COPY_FILE "${imx219_ipa_src}" "${imx219_ipa_dst}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${imx219_ipa_src}")
endif()
idf_build_set_property(ESP_IPA_JSON_CONFIG_FILE_PATH "${imx219_ipa_dst}" APPEND)

project(sirena)
