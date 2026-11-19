#include "nino_mww.h"

#include <algorithm>
#include <atomic>
#include <cstring>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "tensorflow/lite/experimental/microfrontend/lib/frontend.h"
#include "tensorflow/lite/experimental/microfrontend/lib/frontend_util.h"
#include "nino_streaming_wake_model.hpp"
#include "preprocessor_settings.h"

static const char *TAG = "nino_mww";

static std::atomic<bool> s_running{false};
static std::atomic<bool> s_paused{false};
static std::atomic<bool> s_detected{false};
static SemaphoreHandle_t s_feed_mutex;
static NinoStreamingWakeModel *s_model;
static struct FrontendConfig s_frontend_config;
static struct FrontendState s_frontend_state;
static bool s_frontend_ready;
static size_t s_feature_step_ms = 10;

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) {
  return std::max(lo, std::min(v, hi));
}

static bool generate_features(const int16_t *audio_buffer, size_t samples_available, int8_t *features_buffer,
                              size_t *processed_samples) {
  *processed_samples = 0;
  struct FrontendOutput out =
      FrontendProcessSamples(&s_frontend_state, audio_buffer, samples_available, processed_samples);
  if (out.size == 0) {
    return false;
  }
  constexpr int32_t value_scale = 256;
  constexpr int32_t value_div = 666;
  for (size_t i = 0; i < out.size; ++i) {
    int32_t value = ((out.values[i] * value_scale) + (value_div / 2)) / value_div;
    value += INT8_MIN;
    features_buffer[i] = static_cast<int8_t>(clamp_i32(value, INT8_MIN, INT8_MAX));
  }
  return true;
}

static bool setup_frontend(int sample_rate_hz) {
  std::memset(&s_frontend_config, 0, sizeof(s_frontend_config));
  s_frontend_config.window.size_ms = NINO_MWW_FEATURE_DURATION_MS;
  s_frontend_config.window.step_size_ms = static_cast<int>(s_feature_step_ms);
  s_frontend_config.filterbank.num_channels = NINO_MWW_FEATURE_SIZE;
  s_frontend_config.filterbank.lower_band_limit = NINO_MWW_FILTERBANK_LOWER_BAND_LIMIT;
  s_frontend_config.filterbank.upper_band_limit = NINO_MWW_FILTERBANK_UPPER_BAND_LIMIT;
  s_frontend_config.noise_reduction.smoothing_bits = NINO_MWW_NOISE_REDUCTION_SMOOTHING_BITS;
  s_frontend_config.noise_reduction.even_smoothing = NINO_MWW_NOISE_REDUCTION_EVEN_SMOOTHING;
  s_frontend_config.noise_reduction.odd_smoothing = NINO_MWW_NOISE_REDUCTION_ODD_SMOOTHING;
  s_frontend_config.noise_reduction.min_signal_remaining = NINO_MWW_NOISE_REDUCTION_MIN_SIGNAL_REMAINING;
  s_frontend_config.pcan_gain_control.enable_pcan = NINO_MWW_PCAN_ENABLE;
  s_frontend_config.pcan_gain_control.strength = NINO_MWW_PCAN_STRENGTH;
  s_frontend_config.pcan_gain_control.offset = NINO_MWW_PCAN_OFFSET;
  s_frontend_config.pcan_gain_control.gain_bits = NINO_MWW_PCAN_GAIN_BITS;
  s_frontend_config.log_scale.enable_log = NINO_MWW_LOG_SCALE_ENABLE;
  s_frontend_config.log_scale.scale_shift = NINO_MWW_LOG_SCALE_SHIFT;
  if (!FrontendPopulateState(&s_frontend_config, &s_frontend_state, sample_rate_hz)) {
    return false;
  }
  s_frontend_ready = true;
  return true;
}

esp_err_t nino_mww_start(const uint8_t *model_start, size_t model_bytes, float probability_cutoff,
                         size_t sliding_window_size, size_t feature_step_ms, size_t tensor_arena_bytes) {
  if (s_running.load()) {
    return ESP_OK;
  }
  if (model_start == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  if (s_feed_mutex == nullptr) {
    s_feed_mutex = xSemaphoreCreateMutex();
  }
  if (s_model != nullptr) {
    delete s_model;
    s_model = nullptr;
  }
  const uint8_t cutoff = static_cast<uint8_t>(clamp_i32(static_cast<int32_t>(probability_cutoff * 255.0f + 0.5f), 1,
                                                         255));
  s_feature_step_ms = feature_step_ms > 0 ? feature_step_ms : 10;
  s_model = new NinoStreamingWakeModel(model_start, model_bytes, cutoff,
                                       sliding_window_size > 0 ? sliding_window_size : 8,
                                       tensor_arena_bytes > 0 ? tensor_arena_bytes : 2600000);
  if (!s_model->ensure_loaded()) {
    delete s_model;
    s_model = nullptr;
    return ESP_FAIL;
  }
  if (!setup_frontend(16000)) {
    delete s_model;
    s_model = nullptr;
    return ESP_FAIL;
  }
  s_detected.store(false);
  s_paused.store(false);
  s_running.store(true);
  ESP_LOGI(TAG, "Ok Nino microWakeWord ready cutoff=%.2f window=%u step=%u ms arena=%u",
           probability_cutoff, (unsigned)sliding_window_size, (unsigned)s_feature_step_ms,
           (unsigned)tensor_arena_bytes);
  return ESP_OK;
}

void nino_mww_stop(void) {
  s_running.store(false);
  if (s_frontend_ready) {
    FrontendFreeStateContents(&s_frontend_state);
    s_frontend_ready = false;
  }
  if (s_model != nullptr) {
    delete s_model;
    s_model = nullptr;
  }
}

bool nino_mww_is_running(void) { return s_running.load(); }

void nino_mww_set_paused(bool paused) { s_paused.store(paused); }

esp_err_t nino_mww_feed_pcm(const int16_t *samples, size_t count) {
  if (!s_running.load() || s_paused.load() || samples == nullptr || count == 0 || s_model == nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  if (s_feed_mutex == nullptr || xSemaphoreTake(s_feed_mutex, pdMS_TO_TICKS(200)) != pdTRUE) {
    return ESP_ERR_TIMEOUT;
  }
  size_t offset = 0;
  int8_t features[NINO_MWW_FEATURE_SIZE];
  while (offset < count) {
    size_t processed = 0;
    const bool got = generate_features(samples + offset, count - offset, features, &processed);
    if (processed > 0) {
      offset += processed;
    } else if (!got) {
      break;
    }
    if (got) {
      if (!s_model->perform_streaming_inference(features)) {
        xSemaphoreGive(s_feed_mutex);
        return ESP_FAIL;
      }
      uint8_t mx = 0;
      uint8_t avg = 0;
      if (s_model->determine_detected(&mx, &avg)) {
        ESP_LOGI(TAG, "Detected Ok Nino avg=%u max=%u", (unsigned)avg, (unsigned)mx);
        s_detected.store(true);
      }
    }
    if (processed == 0) {
      break;
    }
  }
  xSemaphoreGive(s_feed_mutex);
  return ESP_OK;
}

bool nino_mww_take_detected(void) {
  if (!s_detected.load()) {
    return false;
  }
  s_detected.store(false);
  return true;
}

static void reset_frontend_and_model_locked(void) {
  if (s_frontend_ready) {
    FrontendReset(&s_frontend_state);
  }
  if (s_model != nullptr) {
    s_model->flush_echo_state();
  }
  s_detected.store(false);
}

void nino_mww_rearm(void) {
  s_detected.store(false);
  if (!s_running.load() || s_model == nullptr || s_feed_mutex == nullptr) {
    return;
  }
  if (xSemaphoreTake(s_feed_mutex, pdMS_TO_TICKS(500)) != pdTRUE) {
    return;
  }
  reset_frontend_and_model_locked();
  xSemaphoreGive(s_feed_mutex);
}

void nino_mww_quiesce(void) {
  if (!s_running.load() || s_feed_mutex == nullptr) {
    return;
  }
  if (xSemaphoreTake(s_feed_mutex, pdMS_TO_TICKS(200)) != pdTRUE) {
    return;
  }
  reset_frontend_and_model_locked();
  xSemaphoreGive(s_feed_mutex);
}
