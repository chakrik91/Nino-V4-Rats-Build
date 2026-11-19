#pragma once

#include <stdint.h>

static const uint8_t NINO_MWW_FEATURE_SIZE = 40;
static const uint8_t NINO_MWW_FEATURE_DURATION_MS = 30;

static const float NINO_MWW_FILTERBANK_LOWER_BAND_LIMIT = 125.0f;
static const float NINO_MWW_FILTERBANK_UPPER_BAND_LIMIT = 7500.0f;

static const uint8_t NINO_MWW_NOISE_REDUCTION_SMOOTHING_BITS = 10;
static const float NINO_MWW_NOISE_REDUCTION_EVEN_SMOOTHING = 0.025f;
static const float NINO_MWW_NOISE_REDUCTION_ODD_SMOOTHING = 0.06f;
static const float NINO_MWW_NOISE_REDUCTION_MIN_SIGNAL_REMAINING = 0.05f;

static const bool NINO_MWW_PCAN_ENABLE = true;
static const float NINO_MWW_PCAN_STRENGTH = 0.95f;
static const float NINO_MWW_PCAN_OFFSET = 80.0f;
static const uint8_t NINO_MWW_PCAN_GAIN_BITS = 21;

static const bool NINO_MWW_LOG_SCALE_ENABLE = true;
static const uint8_t NINO_MWW_LOG_SCALE_SHIFT = 6;
