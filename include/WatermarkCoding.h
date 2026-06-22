#pragma once

#include <Arduino.h>

struct WatermarkCodeStats {
  uint32_t rows;
  uint32_t watermarkBits;
  uint32_t parityBits;
};

uint32_t watermarkRowsForBitCount(uint32_t watermarkBitCount);
uint32_t watermarkParityBitsForWatermarkBits(uint32_t watermarkBitCount);

bool watermarkEncodeBits(const String &watermarkBits, uint32_t seed,
                         String &parityBits, WatermarkCodeStats &stats,
                         String &error);

bool watermarkDecodeBits(const String &parityBits, uint32_t watermarkBitCount,
                         uint32_t seed, String &decodedBits,
                         WatermarkCodeStats &stats, String &error);
