#include "nino_streaming_wake_model.hpp"

#include <algorithm>
#include <cstring>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nino_mww_fp16_ops.hpp"
#include "tensorflow/lite/kernels/internal/tensor_ctypes.h"
#include "tensorflow/lite/micro/micro_allocator.h"
#include "tensorflow/lite/micro/micro_resource_variable.h"
#include "tensorflow/lite/schema/schema_generated.h"

static const char *TAG = "nino_mww_model";

static uint8_t *nino_mww_alloc(size_t n) {
  uint8_t *p = static_cast<uint8_t *>(heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (p == nullptr) {
    p = static_cast<uint8_t *>(heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  }
  return p;
}

static void nino_mww_free(uint8_t *p) {
  if (p != nullptr) {
    heap_caps_free(p);
  }
}

static float dequant_feature(float q) { return (26.0f / 255.0f) * (q + 128.0f); }

static void feed_cpu_idle(void) {
  static int64_t last_yield_us;
  const int64_t now = esp_timer_get_time();
  if (last_yield_us != 0 && (now - last_yield_us) < 20000LL) {
    return;
  }
  last_yield_us = now;
  vTaskDelay(1);
}

NinoStreamingWakeModel::NinoStreamingWakeModel(const uint8_t *model_start, size_t model_bytes,
                                               uint8_t probability_cutoff, size_t sliding_window_size,
                                               size_t tensor_arena_size)
    : model_start_(model_start),
      model_bytes_(model_bytes),
      probability_cutoff_(probability_cutoff),
      sliding_window_size_(sliding_window_size),
      tensor_arena_size_(tensor_arena_size) {
  recent_probs_.assign(sliding_window_size_, 0);
  register_ops_(op_resolver_);
}

NinoStreamingWakeModel::~NinoStreamingWakeModel() { unload_model_(); }

bool NinoStreamingWakeModel::register_ops_(tflite::MicroMutableOpResolver<21> &op_resolver) {
  return op_resolver.AddCallOnce() == kTfLiteOk && op_resolver.AddVarHandle() == kTfLiteOk &&
         op_resolver.AddReshape() == kTfLiteOk && op_resolver.AddReadVariable() == kTfLiteOk &&
         op_resolver.AddStridedSlice() == kTfLiteOk && op_resolver.AddConcatenation() == kTfLiteOk &&
         op_resolver.AddAssignVariable() == kTfLiteOk &&
         op_resolver.AddConv2D(NinoMwwRegisterConv2D()) == kTfLiteOk &&
         op_resolver.AddMul() == kTfLiteOk && op_resolver.AddAdd() == kTfLiteOk &&
         op_resolver.AddMean() == kTfLiteOk && op_resolver.AddFullyConnected() == kTfLiteOk &&
         op_resolver.AddLogistic() == kTfLiteOk && op_resolver.AddQuantize() == kTfLiteOk &&
         op_resolver.AddDepthwiseConv2D() == kTfLiteOk && op_resolver.AddAveragePool2D() == kTfLiteOk &&
         op_resolver.AddMaxPool2D() == kTfLiteOk && op_resolver.AddPad() == kTfLiteOk &&
         op_resolver.AddPack() == kTfLiteOk && op_resolver.AddSplitV() == kTfLiteOk &&
         op_resolver.AddDequantize(NinoMwwRegisterDequantize()) == kTfLiteOk;
}

bool NinoStreamingWakeModel::ensure_loaded() { return loaded_ || load_model_(); }

bool NinoStreamingWakeModel::load_model_() {
  if (model_start_ == nullptr || model_bytes_ < 100) {
    ESP_LOGE(TAG, "no model data");
    return false;
  }
  if (var_arena_ == nullptr) {
    var_arena_ = nino_mww_alloc(kVarArenaSize);
    if (var_arena_ == nullptr) {
      return false;
    }
    ma_ = tflite::MicroAllocator::Create(var_arena_, kVarArenaSize);
    mrv_ = tflite::MicroResourceVariables::Create(ma_, 20);
  }
  if (model_ram_ == nullptr) {
    const size_t model_bytes = (model_bytes_ + 15u) & ~15u;
    model_ram_ = static_cast<uint8_t *>(
        heap_caps_aligned_alloc(16, model_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (model_ram_ == nullptr) {
      ESP_LOGE(TAG, "model PSRAM copy failed (%u bytes)", (unsigned)model_bytes_);
      return false;
    }
    std::memcpy(model_ram_, model_start_, model_bytes_);
    if (model_bytes > model_bytes_) {
      std::memset(model_ram_ + model_bytes_, 0, model_bytes - model_bytes_);
    }
  }
  const tflite::Model *model = tflite::GetModel(model_ram_);
  if (model->version() != TFLITE_SCHEMA_VERSION) {
    ESP_LOGE(TAG, "bad schema");
    return false;
  }
  if (tensor_arena_ == nullptr) {
    tensor_arena_ = nino_mww_alloc(tensor_arena_size_);
    if (tensor_arena_ == nullptr) {
      ESP_LOGE(TAG, "tensor arena alloc failed (%u)", (unsigned)tensor_arena_size_);
      return false;
    }
  }
  if (interpreter_ == nullptr) {
    interpreter_ = std::make_unique<tflite::MicroInterpreter>(model, op_resolver_, tensor_arena_,
                                                              tensor_arena_size_, mrv_);
    if (interpreter_->AllocateTensors() != kTfLiteOk) {
      ESP_LOGE(TAG, "AllocateTensors failed");
      interpreter_.reset();
      return false;
    }
    TfLiteTensor *input = interpreter_->input(0);
    TfLiteTensor *output = interpreter_->output(0);
    if (input->dims->size != 3 || input->dims->data[0] != 1 ||
        input->dims->data[2] != NINO_MWW_FEATURE_SIZE || output->dims->size != 2 ||
        output->dims->data[0] != 1 || output->dims->data[1] != 1) {
      ESP_LOGE(TAG, "unexpected tensor shapes");
      interpreter_.reset();
      return false;
    }
    if (input->type == kTfLiteInt8) {
      input_is_float_ = false;
    } else if (input->type == kTfLiteFloat32) {
      input_is_float_ = true;
    } else {
      ESP_LOGE(TAG, "unsupported input type %d", (int)input->type);
      interpreter_.reset();
      return false;
    }
    const char *in_name = input_is_float_ ? "float32" : "int8";
    ESP_LOGI(TAG, "Ok Nino model %u bytes in PSRAM, input 1x%dx%d %s, output type=%d, arena used %u",
             (unsigned)model_bytes_, input->dims->data[1], input->dims->data[2], in_name,
             (int)output->type, (unsigned)interpreter_->arena_used_bytes());

    const int stride = input->dims->data[1];
    const int elems = stride * NINO_MWW_FEATURE_SIZE;
    if (input_is_float_) {
      float *in = input->data.f;
      for (int i = 0; i < elems; i++) {
        in[i] = 0.0f;
      }
    } else {
      std::memset(input->data.int8, -128, (size_t)elems);
    }
    const int64_t t0 = esp_timer_get_time();
    if (interpreter_->Invoke() != kTfLiteOk) {
      ESP_LOGE(TAG, "warmup Invoke failed");
      interpreter_.reset();
      return false;
    }
    ESP_LOGI(TAG, "model invoke warmup=%d ms", (int)((esp_timer_get_time() - t0) / 1000));
    feed_cpu_idle();
  }
  loaded_ = true;
  reset_probabilities();
  current_stride_step_ = 0;
  return true;
}

void NinoStreamingWakeModel::unload_model_() {
  interpreter_.reset();
  nino_mww_free(tensor_arena_);
  tensor_arena_ = nullptr;
  nino_mww_free(var_arena_);
  var_arena_ = nullptr;
  ma_ = nullptr;
  mrv_ = nullptr;
  if (model_ram_ != nullptr) {
    heap_caps_free(model_ram_);
    model_ram_ = nullptr;
  }
  loaded_ = false;
}

bool NinoStreamingWakeModel::perform_streaming_inference(const int8_t features[NINO_MWW_FEATURE_SIZE]) {
  if (!enabled_) {
    if (loaded_) {
      unload_model_();
    }
    return true;
  }
  if (!loaded_ && !load_model_()) {
    return false;
  }
  if (!loaded_) {
    return true;
  }
  TfLiteTensor *input = interpreter_->input(0);
  const uint8_t stride = static_cast<uint8_t>(input->dims->data[1]);
  current_stride_step_ = static_cast<uint8_t>(current_stride_step_ % stride);
  const int base = NINO_MWW_FEATURE_SIZE * current_stride_step_;
  if (input_is_float_) {
    float *in = input->data.f;
    for (int i = 0; i < NINO_MWW_FEATURE_SIZE; i++) {
      in[base + i] = dequant_feature(static_cast<float>(features[i]));
    }
  } else {
    std::memcpy(reinterpret_cast<int8_t *>(tflite::GetTensorData<int8_t>(input)) + base, features,
                NINO_MWW_FEATURE_SIZE);
  }
  ++current_stride_step_;
  if (current_stride_step_ >= stride) {
    const int64_t t0 = esp_timer_get_time();
    if (interpreter_->Invoke() != kTfLiteOk) {
      return false;
    }
    const int invoke_ms = (int)((esp_timer_get_time() - t0) / 1000);
    static int s_invoke_logs;
    if (s_invoke_logs < 3) {
      ESP_LOGI(TAG, "model invoke %d ms", invoke_ms);
      s_invoke_logs++;
    }
    feed_cpu_idle();
    TfLiteTensor *output = interpreter_->output(0);
    uint8_t p = 0;
    if (output->type == kTfLiteFloat32) {
      float v = output->data.f[0];
      if (v < 0.0f) {
        v = 0.0f;
      }
      if (v > 1.0f) {
        v = 1.0f;
      }
      p = static_cast<uint8_t>(v * 255.0f + 0.5f);
    } else {
      p = output->data.uint8[0];
    }
    ++last_n_index_;
    if (last_n_index_ == sliding_window_size_) {
      last_n_index_ = 0;
    }
    recent_probs_[last_n_index_] = p;
    unprocessed_ = true;
    if (ignore_windows_ < 0) {
      ignore_windows_++;
    }
    static int64_t last_score_log_us;
    const int64_t now = esp_timer_get_time();
    if (last_score_log_us == 0 || (now - last_score_log_us) > 2000000) {
      last_score_log_us = now;
      uint32_t sum = 0;
      for (uint8_t s : recent_probs_) {
        sum += s;
      }
      uint32_t feat_abs = 0;
      for (int i = 0; i < NINO_MWW_FEATURE_SIZE; i++) {
        feat_abs += (uint32_t)(features[i] + 128);
      }
      ESP_LOGI(TAG, "score last=%.3f avg=%.3f invoke=%d ms feat=%u", p / 255.0f,
               (sum / (float)sliding_window_size_) / 255.0f, invoke_ms,
               (unsigned)(feat_abs / NINO_MWW_FEATURE_SIZE));
    }
  }
  return true;
}

void NinoStreamingWakeModel::reset_probabilities() {
  std::fill(recent_probs_.begin(), recent_probs_.end(), 0);
  ignore_windows_ = -static_cast<int16_t>(kMinSlicesBeforeDetection);
  unprocessed_ = false;
  last_n_index_ = 0;
}

void NinoStreamingWakeModel::flush_echo_state() {
  reset_probabilities();
  if (!loaded_ || interpreter_ == nullptr) {
    return;
  }
  TfLiteTensor *input = interpreter_->input(0);
  if (input == nullptr || input->dims == nullptr || input->dims->size < 2) {
    return;
  }
  const int stride = input->dims->data[1];
  const int elems = stride * NINO_MWW_FEATURE_SIZE;
  if (elems <= 0) {
    return;
  }
  if (input_is_float_ && input->data.f != nullptr) {
    for (int i = 0; i < elems; i++) {
      input->data.f[i] = 0.0f;
    }
  } else if (input->data.int8 != nullptr) {
    std::memset(input->data.int8, -128, (size_t)elems);
  }
  current_stride_step_ = 0;
  /* The streaming conv keeps the last utterance in resource variables.
   * Zeroing the input tensor does not clear those, so a goodbye can still
   * score as Ok Nino long after the room is quiet. */
  if (mrv_ != nullptr) {
    (void)mrv_->ResetAll();
  }
  /* A few silent invokes walk a saturated streaming state back down.
   * Clearing the probability ring alone left scores stuck at 255. */
  for (int n = 0; n < 4; n++) {
    if (interpreter_->Invoke() != kTfLiteOk) {
      break;
    }
  }
  reset_probabilities();
}

bool NinoStreamingWakeModel::determine_detected(uint8_t *max_prob, uint8_t *avg_prob) {
  uint8_t mx = 0;
  uint32_t sum = 0;
  if (ignore_windows_ < 0 || !enabled_ || !unprocessed_) {
    if (max_prob) {
      *max_prob = 0;
    }
    if (avg_prob) {
      *avg_prob = 0;
    }
    unprocessed_ = false;
    return false;
  }
  for (uint8_t p : recent_probs_) {
    mx = std::max(mx, p);
    sum += p;
  }
  const uint8_t avg = static_cast<uint8_t>(sum / sliding_window_size_);
  if (max_prob) {
    *max_prob = mx;
  }
  if (avg_prob) {
    *avg_prob = avg;
  }
  /* Average alone lets a wound-up noise floor pass. A real "Ok Nino" also
   * peaks. Room tone after a long quiet does not. */
  const bool detected =
      mx >= 190 &&
      sum > static_cast<uint32_t>(probability_cutoff_) * sliding_window_size_;
  unprocessed_ = false;
  if (detected) {
    reset_probabilities();
  }
  return detected;
}
