set(NINO_CLIPS "${CMAKE_CURRENT_LIST_DIR}/../../V3 audio files")

set(NINO_POSES "${CMAKE_CURRENT_LIST_DIR}/../../txt")
set(NINO_GESTURES "${CMAKE_CURRENT_LIST_DIR}/../../poses")

idf_component_register(SRCS "src/nino_behaviours.c" "src/nino_speaker.c" "src/nino_actions.c" "src/minimp3_impl.c"
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS "src"
                       REQUIRES sirena_sensors sirena_dxl nino_net esp_codec_dev esp_driver_i2s esp_driver_usb_serial_jtag
                       EMBED_FILES
                           "${NINO_CLIPS}/booting_upv3.mp3"
                           "${NINO_CLIPS}/hello_therev3.mp3"
                           "${NINO_CLIPS}/donttouch.mp3"
                           "${NINO_CLIPS}/obstacle.mp3"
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
                           "${NINO_GESTURES}/both_arms_wave.txt"
                           "${NINO_GESTURES}/flex.txt"
                           "${NINO_GESTURES}/flying_kiss.txt"
                           "${NINO_GESTURES}/squat.txt"
                       WHOLE_ARCHIVE)
