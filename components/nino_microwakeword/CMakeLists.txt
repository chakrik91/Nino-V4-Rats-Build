set(microfrontend_dir "${CMAKE_CURRENT_LIST_DIR}/tensorflow/lite/experimental/microfrontend/lib")

# Same sources as microfrontend/lib/BUILD (exclude *_test.cc, *_io.c, memmap/host mains).
set(microfrontend_srcs
    "${microfrontend_dir}/kiss_fft_int16.cc"
    "${microfrontend_dir}/fft.cc"
    "${microfrontend_dir}/fft_util.cc"
    "${microfrontend_dir}/filterbank.c"
    "${microfrontend_dir}/filterbank_util.c"
    "${microfrontend_dir}/frontend.c"
    "${microfrontend_dir}/frontend_util.c"
    "${microfrontend_dir}/log_lut.c"
    "${microfrontend_dir}/log_scale.c"
    "${microfrontend_dir}/log_scale_util.c"
    "${microfrontend_dir}/noise_reduction.c"
    "${microfrontend_dir}/noise_reduction_util.c"
    "${microfrontend_dir}/pcan_gain_control.c"
    "${microfrontend_dir}/pcan_gain_control_util.c"
    "${microfrontend_dir}/window.c"
    "${microfrontend_dir}/window_util.c"
)

idf_component_register(
    SRCS "nino_mww_engine.cpp" "nino_streaming_wake_model.cpp" "nino_mww_fp16_ops.cpp" ${microfrontend_srcs}
    INCLUDE_DIRS "include" "${CMAKE_CURRENT_LIST_DIR}"
    REQUIRES esp-tflite-micro heap esp_timer
)

target_compile_options(${COMPONENT_LIB} PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti -fno-exceptions>)
