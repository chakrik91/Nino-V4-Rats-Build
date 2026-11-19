#include "nino_mww_fp16_ops.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "sdkconfig.h"
#include "soc/soc_caps.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "riscv/rv_utils.h"
#include "tensorflow/lite/c/common.h"
#include "tensorflow/lite/kernels/internal/reference/conv.h"
#include "tensorflow/lite/kernels/internal/reference/integer_ops/conv.h"
#include "tensorflow/lite/kernels/kernel_util.h"
#include "tensorflow/lite/micro/kernels/conv.h"
#include "tensorflow/lite/micro/kernels/kernel_util.h"
#include "tensorflow/lite/micro/micro_log.h"

static const char *TAG = "nino_mww_ops";

/* The conv loop is long enough to starve the idle task and trip the watchdog. */
static void yield_for_idle(void) {
  static int64_t last_us;
  const int64_t now = esp_timer_get_time();
  if (last_us != 0 && (now - last_us) < 10000LL) {
    return;
  }
  last_us = now;
  vTaskDelay(1);
}

namespace {

float half_to_float(uint16_t h) {
  const uint32_t sign = (uint32_t)(h & 0x8000u) << 16;
  uint32_t exp = (h >> 10) & 0x1fu;
  uint32_t frac = h & 0x3ffu;
  uint32_t bits;
  if (exp == 0) {
    if (frac == 0) {
      bits = sign;
    } else {
      exp = 127u - 15u + 1u;
      while ((frac & 0x400u) == 0) {
        frac <<= 1;
        exp--;
      }
      frac &= 0x3ffu;
      bits = sign | (exp << 23) | (frac << 13);
    }
  } else if (exp == 31) {
    bits = sign | 0x7f800000u | (frac << 13);
  } else {
    bits = sign | ((exp + (127u - 15u)) << 23) | (frac << 13);
  }
  float out;
  std::memcpy(&out, &bits, sizeof(out));
  return out;
}

struct Fp16DequantData {
  float *cache;
  int count;
};

void *fp16_dequant_init(TfLiteContext *context, const char *buffer, size_t length) {
  (void)buffer;
  (void)length;
  auto *data = static_cast<Fp16DequantData *>(
      context->AllocatePersistentBuffer(context, sizeof(Fp16DequantData)));
  if (data != nullptr) {
    data->cache = nullptr;
    data->count = 0;
  }
  return data;
}

TfLiteStatus fp16_dequant_prepare(TfLiteContext *context, TfLiteNode *node) {
  TFLITE_DCHECK(node->user_data != nullptr);
  auto *data = static_cast<Fp16DequantData *>(node->user_data);
  TF_LITE_ENSURE_EQ(context, tflite::NumInputs(node), 1);
  TF_LITE_ENSURE_EQ(context, tflite::NumOutputs(node), 1);

  tflite::MicroContext *micro_context = tflite::GetMicroContext(context);
  TfLiteTensor *input = micro_context->AllocateTempInputTensor(node, 0);
  TfLiteTensor *output = micro_context->AllocateTempOutputTensor(node, 0);
  TF_LITE_ENSURE(context, input != nullptr && output != nullptr);
  TF_LITE_ENSURE(context, input->type == kTfLiteFloat16);
  TF_LITE_ENSURE(context, output->type == kTfLiteFloat32);
  data->count = 1;
  for (int i = 0; i < input->dims->size; i++) {
    data->count *= input->dims->data[i];
  }
  if (data->cache == nullptr) {
    data->cache = nullptr;
  }
  micro_context->DeallocateTempTfLiteTensor(input);
  micro_context->DeallocateTempTfLiteTensor(output);
  return kTfLiteOk;
}

static float *cache_dequant_output(Fp16DequantData *data, int count) {
  if (data->cache != nullptr) {
    return data->cache;
  }
  data->cache = static_cast<float *>(
      heap_caps_malloc((size_t)count * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (data->cache == nullptr) {
    data->cache = static_cast<float *>(malloc((size_t)count * sizeof(float)));
  }
  return data->cache;
}

TfLiteStatus fp16_dequant_eval(TfLiteContext *context, TfLiteNode *node) {
  auto *data = static_cast<Fp16DequantData *>(node->user_data);
  const TfLiteEvalTensor *input = tflite::micro::GetEvalInput(context, node, 0);
  TfLiteEvalTensor *output = tflite::micro::GetEvalOutput(context, node, 0);
  if (input == nullptr || output == nullptr || data == nullptr) {
    return kTfLiteError;
  }
  const int count = data->count;
  if (data->cache == nullptr) {
    float *dst = cache_dequant_output(data, count);
    if (dst == nullptr) {
      MicroPrintf("FP16 dequant cache alloc failed (%d)", count);
      return kTfLiteError;
    }
    const uint16_t *in = tflite::micro::GetTensorData<uint16_t>(input);
    for (int i = 0; i < count; i++) {
      dst[i] = half_to_float(in[i]);
      if ((i & 16383) == 16383) {
        vTaskDelay(1);
      }
    }
  }
  output->data.f = data->cache;
  return kTfLiteOk;
}

#if SOC_CPU_HAS_PIE
static void enable_pie(void) { rv_utils_enable_pie(); }

static int32_t __attribute__((noinline, noclone)) pie_dot_s8(const int8_t *a, const int8_t *b,
                                                             int len) {
  enable_pie();
  int32_t result = 0;
  int i = 0;
  for (; i + 16 <= len; i += 16) {
    int32_t part = 0;
    asm volatile(
        "mv     x30, %[in]                      \n\t"
        "mv     x31, %[flt]                     \n\t"
        "esp.zero.xacc                          \n\t"
        "esp.vld.128.ip  q0, x30, 16            \n\t"
        "esp.vld.128.ip  q1, x31, 16            \n\t"
        "esp.vmulas.s8.xacc  q0, q1             \n\t"
        "esp.movx.r.xacc.l   x30                \n\t"
        "mv     %[res], x30                     \n\t"
        : [res] "=r"(part)
        : [in] "r"(a + i), [flt] "r"(b + i)
        : "memory", "x30", "x31");
    result += part;
  }
  for (; i < len; ++i) {
    result += (int32_t)a[i] * (int32_t)b[i];
  }
  return result;
}
#else
static int32_t pie_dot_s8(const int8_t *a, const int8_t *b, int len) {
  int32_t result = 0;
  for (int i = 0; i < len; ++i) {
    result += (int32_t)a[i] * (int32_t)b[i];
  }
  return result;
}
#endif

struct PackedConv {
  int8_t *weights;
  float *scale;
  int8_t *patch;
  int out_depth;
  int inner_len;
  int padded_len;
  bool ready;
};

struct ConvNodeData {
  tflite::OpDataConv op_data;
  PackedConv packed;
};

void *conv_init(TfLiteContext *context, const char *buffer, size_t length) {
  (void)buffer;
  (void)length;
  auto *data = static_cast<ConvNodeData *>(
      context->AllocatePersistentBuffer(context, sizeof(ConvNodeData)));
  if (data != nullptr) {
    std::memset(data, 0, sizeof(*data));
  }
  return data;
}

TfLiteStatus conv_prepare(TfLiteContext *context, TfLiteNode *node) {
  TFLITE_DCHECK(node->user_data != nullptr);
  TFLITE_DCHECK(node->builtin_data != nullptr);
  auto *data = static_cast<ConvNodeData *>(node->user_data);
  const auto &params = *(static_cast<const TfLiteConvParams *>(node->builtin_data));
  tflite::MicroContext *micro_context = tflite::GetMicroContext(context);

  TfLiteTensor *output = micro_context->AllocateTempOutputTensor(node, tflite::kConvOutputTensor);
  TfLiteTensor *input = micro_context->AllocateTempInputTensor(node, tflite::kConvInputTensor);
  TfLiteTensor *filter = micro_context->AllocateTempInputTensor(node, tflite::kConvWeightsTensor);
  TF_LITE_ENSURE(context, output != nullptr && input != nullptr && filter != nullptr);
  TF_LITE_ENSURE_EQ(context, input->type, output->type);

  const int input_width = input->dims->data[2];
  const int input_height = input->dims->data[1];
  const int filter_width = filter->dims->data[2];
  const int filter_height = filter->dims->data[1];
  const int output_width = output->dims->data[2];
  const int output_height = output->dims->data[1];
  const int num_channels = filter->dims->data[tflite::kConvQuantizedDimension];
  data->op_data.per_channel_output_multiplier = static_cast<int32_t *>(
      context->AllocatePersistentBuffer(context, num_channels * sizeof(int32_t)));
  data->op_data.per_channel_output_shift = static_cast<int32_t *>(
      context->AllocatePersistentBuffer(context, num_channels * sizeof(int32_t)));

  TF_LITE_ENSURE_STATUS(tflite::CalculateOpDataConv(
      context, node, params, input_width, input_height, filter_width, filter_height, output_width,
      output_height, input->type, &data->op_data));

  data->packed.ready = false;
  data->packed.weights = nullptr;
  data->packed.scale = nullptr;
  data->packed.patch = nullptr;

  micro_context->DeallocateTempTfLiteTensor(output);
  micro_context->DeallocateTempTfLiteTensor(input);
  micro_context->DeallocateTempTfLiteTensor(filter);
  return kTfLiteOk;
}

static bool pack_float_filters(PackedConv *pack, const float *filter, int out_depth, int inner_len) {
  const int padded = (inner_len + 15) & ~15;
  pack->out_depth = out_depth;
  pack->inner_len = inner_len;
  pack->padded_len = padded;
  const size_t wbytes = (size_t)out_depth * (size_t)padded;
  pack->weights = static_cast<int8_t *>(
      heap_caps_aligned_alloc(16, (wbytes + 15u) & ~15u, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  pack->scale = static_cast<float *>(
      heap_caps_malloc((size_t)out_depth * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  pack->patch = static_cast<int8_t *>(
      heap_caps_aligned_alloc(16, (size_t)padded, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (pack->weights == nullptr || pack->scale == nullptr || pack->patch == nullptr) {
    return false;
  }
  std::memset(pack->weights, 0, wbytes);
  std::memset(pack->patch, 0, (size_t)padded);
  for (int oc = 0; oc < out_depth; oc++) {
    const float *w = filter + (size_t)oc * (size_t)inner_len;
    float amax = 1e-8f;
    for (int i = 0; i < inner_len; i++) {
      amax = std::max(amax, std::fabs(w[i]));
    }
    const float scale = amax / 127.0f;
    pack->scale[oc] = scale;
    int8_t *dst = pack->weights + (size_t)oc * (size_t)padded;
    for (int i = 0; i < inner_len; i++) {
      int v = (int)lrintf(w[i] / scale);
      if (v > 127) {
        v = 127;
      } else if (v < -127) {
        v = -127;
      }
      dst[i] = (int8_t)v;
    }
  }
  pack->ready = true;
  return true;
}

static void eval_float_packed(const tflite::ConvParams &params, PackedConv *pack, const float *input,
                              const float *bias, float *output, const tflite::RuntimeShape &input_shape,
                              const tflite::RuntimeShape &filter_shape,
                              const tflite::RuntimeShape &output_shape) {
  const int batches = input_shape.Dims(0);
  const int output_depth = filter_shape.Dims(0);
  const int input_height = input_shape.Dims(1);
  const int input_width = input_shape.Dims(2);
  const int filter_height = filter_shape.Dims(1);
  const int filter_width = filter_shape.Dims(2);
  const int filter_input_depth = filter_shape.Dims(3);
  const int output_height = output_shape.Dims(1);
  const int output_width = output_shape.Dims(2);
  const int pad_width = params.padding_values.width;
  const int pad_height = params.padding_values.height;
  const int stride_width = params.stride_width;
  const int stride_height = params.stride_height;
  const int dilation_width_factor = params.dilation_width_factor;
  const int dilation_height_factor = params.dilation_height_factor;
  const float act_min = params.float_activation_min;
  const float act_max = params.float_activation_max;
  float *scratch = static_cast<float *>(
      heap_caps_malloc((size_t)pack->inner_len * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (scratch == nullptr) {
    scratch = static_cast<float *>(malloc((size_t)pack->inner_len * sizeof(float)));
  }

  for (int batch = 0; batch < batches; ++batch) {
    for (int out_y = 0; out_y < output_height; ++out_y) {
      const int in_y_origin = (out_y * stride_height) - pad_height;
      for (int out_x = 0; out_x < output_width; ++out_x) {
        yield_for_idle();
        const int in_x_origin = (out_x * stride_width) - pad_width;
        int idx = 0;
        float amax = 1e-8f;
        for (int filter_y = 0; filter_y < filter_height; ++filter_y) {
          const int in_y = in_y_origin + dilation_height_factor * filter_y;
          for (int filter_x = 0; filter_x < filter_width; ++filter_x) {
            const int in_x = in_x_origin + dilation_width_factor * filter_x;
            const bool inside = (in_x >= 0) && (in_x < input_width) && (in_y >= 0) &&
                                (in_y < input_height);
            for (int in_channel = 0; in_channel < filter_input_depth; ++in_channel) {
              float v = 0.f;
              if (inside && scratch != nullptr) {
                v = input[tflite::Offset(input_shape, batch, in_y, in_x, in_channel)];
              }
              if (scratch != nullptr) {
                scratch[idx] = v;
              }
              amax = std::max(amax, std::fabs(v));
              idx++;
            }
          }
        }
        const float in_scale = amax / 127.0f;
        std::memset(pack->patch, 0, (size_t)pack->padded_len);
        if (scratch != nullptr) {
          for (int i = 0; i < pack->inner_len; i++) {
            int q = (int)lrintf(scratch[i] / in_scale);
            if (q > 127) {
              q = 127;
            } else if (q < -127) {
              q = -127;
            }
            pack->patch[i] = (int8_t)q;
          }
        }
        for (int oc = 0; oc < output_depth; ++oc) {
          const int32_t acc =
              pie_dot_s8(pack->patch, pack->weights + (size_t)oc * (size_t)pack->padded_len,
                         pack->padded_len);
          float total = (float)acc * in_scale * pack->scale[oc];
          if (bias != nullptr) {
            total += bias[oc];
          }
          if (total < act_min) {
            total = act_min;
          } else if (total > act_max) {
            total = act_max;
          }
          output[tflite::Offset(output_shape, batch, out_y, out_x, oc)] = total;
        }
      }
    }
  }
  if (scratch != nullptr) {
    heap_caps_free(scratch);
  }
}

TfLiteStatus conv_eval(TfLiteContext *context, TfLiteNode *node) {
  const TfLiteEvalTensor *input = tflite::micro::GetEvalInput(context, node, tflite::kConvInputTensor);
  const TfLiteEvalTensor *filter = tflite::micro::GetEvalInput(context, node, tflite::kConvWeightsTensor);
  const TfLiteEvalTensor *bias =
      (tflite::NumInputs(node) == 3) ? tflite::micro::GetEvalInput(context, node, tflite::kConvBiasTensor)
                                     : nullptr;
  TfLiteEvalTensor *output = tflite::micro::GetEvalOutput(context, node, tflite::kConvOutputTensor);
  const auto &params = *(reinterpret_cast<TfLiteConvParams *>(node->builtin_data));
  auto *data = static_cast<ConvNodeData *>(node->user_data);

  if (input->type == kTfLiteFloat32) {
    const tflite::RuntimeShape input_shape = tflite::micro::GetTensorShape(input);
    const tflite::RuntimeShape filter_shape = tflite::micro::GetTensorShape(filter);
    const tflite::RuntimeShape output_shape = tflite::micro::GetTensorShape(output);
    const tflite::RuntimeShape bias_shape = tflite::micro::GetTensorShape(bias);
    const float *filter_data = tflite::micro::GetTensorData<float>(filter);
    const int out_depth = filter_shape.Dims(0);
    const int inner = filter_shape.Dims(1) * filter_shape.Dims(2) * filter_shape.Dims(3);
    if (!data->packed.ready) {
      if (!pack_float_filters(&data->packed, filter_data, out_depth, inner)) {
        ESP_LOGW(TAG, "conv pack failed — float reference");
      } else {
        ESP_LOGI(TAG, "conv int8 pack out=%d in=%d taps=%d", out_depth, filter_shape.Dims(3),
                 filter_shape.Dims(1) * filter_shape.Dims(2));
      }
    }
    const bool can_pack = data->packed.ready && params.dilation_width_factor == 1 &&
                          params.dilation_height_factor == 1 &&
                          input_shape.Dims(3) == filter_shape.Dims(3);
    if (can_pack) {
      eval_float_packed(tflite::ConvParamsFloat(params, data->op_data), &data->packed,
                        tflite::micro::GetTensorData<float>(input),
                        tflite::micro::GetOptionalTensorData<float>(bias),
                        tflite::micro::GetTensorData<float>(output), input_shape, filter_shape,
                        output_shape);
    } else {
      tflite::reference_ops::Conv(tflite::ConvParamsFloat(params, data->op_data), input_shape,
                                  tflite::micro::GetTensorData<float>(input), filter_shape,
                                  filter_data, bias_shape,
                                  tflite::micro::GetOptionalTensorData<float>(bias), output_shape,
                                  tflite::micro::GetTensorData<float>(output),
                                  tflite::RuntimeShape(), nullptr);
    }
    return kTfLiteOk;
  }

  if (input->type == kTfLiteInt8 && filter->type == kTfLiteInt8) {
    tflite::reference_integer_ops::ConvPerChannel(
        tflite::ConvParamsQuantized(params, data->op_data), data->op_data.per_channel_output_multiplier,
        data->op_data.per_channel_output_shift, tflite::micro::GetTensorShape(input),
        tflite::micro::GetTensorData<int8_t>(input), tflite::micro::GetTensorShape(filter),
        tflite::micro::GetTensorData<int8_t>(filter), tflite::micro::GetTensorShape(bias),
        tflite::micro::GetOptionalTensorData<int32_t>(bias), tflite::micro::GetTensorShape(output),
        tflite::micro::GetTensorData<int8_t>(output));
    return kTfLiteOk;
  }

  MicroPrintf("Unsupported conv type %d", (int)input->type);
  return kTfLiteError;
}

}  // namespace

TFLMRegistration NinoMwwRegisterDequantize() {
  return tflite::micro::RegisterOp(fp16_dequant_init, fp16_dequant_prepare, fp16_dequant_eval);
}

TFLMRegistration NinoMwwRegisterConv2D() {
  return tflite::micro::RegisterOp(conv_init, conv_prepare, conv_eval);
}
