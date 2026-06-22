#pragma once

#include <Arduino.h>

struct DctProcessStats {
  uint32_t width;
  uint32_t height;
  uint32_t blocksX;
  uint32_t blocksY;
  uint32_t inputBytes;
  uint32_t outputBytes;
};

bool dctProcessPgmFile(const String &inputPath, const String &outputPath,
                       DctProcessStats &stats, String &error);

bool idctProcessDctFile(const String &inputPath, const String &outputPath,
                        DctProcessStats &stats, String &error);

struct WatermarkImageStats {
  uint32_t width;
  uint32_t height;
  uint32_t blocksX;
  uint32_t blocksY;
  uint32_t bitCount;
};

bool watermarkEmbedParityInDctFile(const String &inputPath,
                                   const String &outputPath,
                                   const String &parityBits, float alpha,
                                   int32_t thresholdT, int32_t h,
                                   WatermarkImageStats &stats, String &error);

bool watermarkExtractParityFromDctFile(const String &inputPath,
                                       uint32_t parityBitCount,
                                       String &parityBits,
                                       WatermarkImageStats &stats,
                                       String &error);
