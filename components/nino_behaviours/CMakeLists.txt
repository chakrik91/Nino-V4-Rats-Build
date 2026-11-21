set(NINO_CLIPS "${CMAKE_CURRENT_LIST_DIR}/../../V3 audio files")

set(NINO_POSES "${CMAKE_CURRENT_LIST_DIR}/../../txt")
set(NINO_GESTURES "${CMAKE_CURRENT_LIST_DIR}/../../poses")

idf_component_register(SRCS "src/nino_behaviours.c" "src/nino_speaker.c" "src/nino_actions.c" "src/nino_wake.cpp" "src/minimp3_impl.c" "src/usb_mic.c" "src/nino_battery.c"
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS "src"
                       REQUIRES sirena_sensors sirena_dxl nino_net nino_camera nino_microwakeword nino_eye
                                esp_codec_dev esp_driver_i2s esp_driver_gpio esp_driver_usb_serial_jtag
                                esp_hw_support esp_adc usb usb_host_uac
                       EMBED_FILES
                           "${NINO_CLIPS}/booting_upv3.mp3"
                           "${NINO_CLIPS}/hello_therev3.mp3"
                           "${NINO_CLIPS}/donttouch.mp3"
                           "${NINO_CLIPS}/obstacle.mp3"
                           "${NINO_CLIPS}/battery.mp3"
                           "${NINO_CLIPS}/oops_getup.mp3"
                           "${NINO_POSES}/v3 bow.txt"
                           "${NINO_POSES}/v3 clap.txt"
                           "${NINO_POSES}/clap.txt"
                           "${NINO_POSES}/v3 forward getup.txt"
                           "${NINO_POSES}/v3 genact 3.txt"
                           "${NINO_POSES}/v3 intentional fall.txt"
                           "${NINO_POSES}/v3 neutral.txt"
                           "${NINO_POSES}/v3 sit sleep.txt"
                           "${NINO_POSES}/v3 stand to sit.txt"
                           "${NINO_POSES}/front.txt"
                           "${NINO_POSES}/conduct.txt"
                           "${NINO_POSES}/hands_on_hips.txt"
                           "${NINO_POSES}/arm_ripple.txt"
                           "${NINO_POSES}/arm_snake.txt"
                           "${NINO_POSES}/think.txt"
                           "${NINO_GESTURES}/both_arms_wave.txt"
                           "${NINO_GESTURES}/look_around.txt"
                           "${NINO_GESTURES}/flex.txt"
                           "${NINO_GESTURES}/flying_kiss.txt"
                           "${NINO_GESTURES}/squat.txt"
                           "${NINO_GESTURES}/stand_to_sit.txt"
                           "${NINO_GESTURES}/forward_getup.txt"
                       WHOLE_ARCHIVE)

set(NINO_WAKE_MODEL "${CMAKE_SOURCE_DIR}/main/wake_word/ok_nino_large_v7_fp16.tflite")
if(NOT EXISTS "${NINO_WAKE_MODEL}")
    message(FATAL_ERROR "wake model missing: ${NINO_WAKE_MODEL}")
endif()
target_add_binary_data(${COMPONENT_LIB} "${NINO_WAKE_MODEL}" BINARY)
