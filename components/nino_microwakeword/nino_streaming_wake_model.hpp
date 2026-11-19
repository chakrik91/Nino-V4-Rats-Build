#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "preprocessor_settings.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"

class NinoStreamingWakeModel {
 public:
  NinoStreamingWakeModel(const uint8_t *model_start, size_t model_bytes, uint8_t probability_cutoff,
                         size_t sliding_window_size, size_t tensor_arena_size);
  ~NinoStreamingWakeModel();

  bool ensure_loaded();
  bool perform_streaming_inference(const int8_t features[NINO_MWW_FEATURE_SIZE]);
  bool determine_detected(uint8_t *max_prob, uint8_t *avg_prob);
  void reset_probabilities();
  /** Zero the score window and the streaming input so a pegged 255 cannot stick. */
  void flush_echo_state();

  bool is_enabled() const { return enabled_; }
  void set_enabled(bool on) { enabled_ = on; }

 private:
  /* A few slices let the frontend settle. A long ignore used to eat the
   * first "Ok Nino" after every session, because those loud frames did not
   * count toward the wait. */
  static constexpr uint8_t kMinSlicesBeforeDetection = 8;
  static constexpr size_t kVarArenaSize = 2048;

  bool load_model_();
  void unload_model_();
  bool register_ops_(tflite::MicroMutableOpResolver<21> &resolver);

  const uint8_t *model_start_;
  size_t model_bytes_;
  uint8_t *model_ram_{nullptr};
  uint8_t probability_cutoff_;
  size_t sliding_window_size_;
  size_t tensor_arena_size_;
  bool loaded_{false};
  bool enabled_{true};
  bool input_is_float_{false};
  uint8_t current_stride_step_{0};
  int16_t ignore_windows_{-static_cast<int16_t>(kMinSlicesBeforeDetection)};
  size_t last_n_index_{0};
  bool unprocessed_{false};
  std::vector<uint8_t> recent_probs_;
  tflite::MicroMutableOpResolver<21> op_resolver_;
  uint8_t *tensor_arena_{nullptr};
  uint8_t *var_arena_{nullptr};
  tflite::MicroResourceVariables *mrv_{nullptr};
  tflite::MicroAllocator *ma_{nullptr};
  std::unique_ptr<tflite::MicroInterpreter> interpreter_;
};
