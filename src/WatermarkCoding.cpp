#include "WatermarkCoding.h"

#include <climits>
#include <cstdint>
#include <cstring>

namespace {
constexpr uint32_t wmN = 15;
constexpr uint32_t wmK = 7;
constexpr uint32_t wmKLow = 4;
constexpr uint32_t wmKHigh = 6;
constexpr uint32_t wmParity = wmN - wmK;
constexpr uint8_t gfPrimitivePoly = 0x13; // x^4 + x + 1
constexpr uint8_t gfExpSize = 30;         // 2 * (2^4 - 1)
constexpr uint8_t gfOrder = 15;           // 2^4 - 1

bool gfReady = false;
uint8_t gfExp[gfExpSize];
uint8_t gfLog[16];
uint8_t rsGenerator[wmParity + 1];

bool isBinaryBits(const String &bits) {
  for (size_t i = 0; i < bits.length(); ++i) {
    if (bits[i] != '0' && bits[i] != '1') {
      return false;
    }
  }
  return true;
}

void initGaloisField() {
  if (gfReady) {
    return;
  }
  memset(gfLog, 0, sizeof(gfLog));

  uint8_t x = 1;
  for (uint8_t i = 0; i < gfOrder; ++i) {
    gfExp[i] = x;
    gfLog[x] = i;
    x <<= 1;
    if (x & 0x10U) {
      x ^= gfPrimitivePoly;
    }
  }
  for (uint8_t i = gfOrder; i < gfExpSize; ++i) {
    gfExp[i] = gfExp[i - gfOrder];
  }
  gfReady = true;
}

uint8_t gfMul(uint8_t a, uint8_t b) {
  if (a == 0 || b == 0) {
    return 0;
  }
  return gfExp[(gfLog[a] + gfLog[b]) % gfOrder];
}

uint8_t popcount4(uint8_t x) {
  x = static_cast<uint8_t>(x & 0x0FU);
  uint8_t c = 0;
  while (x) {
    c += static_cast<uint8_t>(x & 0x01U);
    x >>= 1;
  }
  return c;
}

void buildRsGenerator() {
  uint8_t poly[wmParity + 1] = {1};
  uint8_t polyLen = 1;

  for (uint8_t i = 1; i <= wmParity; ++i) {
    uint8_t next[wmParity + 1] = {0};
    uint8_t factor[2] = {1, gfExp[i]};
    for (uint8_t a = 0; a < polyLen; ++a) {
      for (uint8_t b = 0; b < 2; ++b) {
        next[a + b] ^= gfMul(poly[a], factor[b]);
      }
    }
    ++polyLen;
    memcpy(poly, next, sizeof(poly));
  }
  memcpy(rsGenerator, poly, sizeof(rsGenerator));
}

void initRs() {
  initGaloisField();
  static bool generatorReady = false;
  if (!generatorReady) {
    buildRsGenerator();
    generatorReady = true;
  }
}

void rsEncode(const uint8_t msg[wmK], uint8_t codeword[wmN]) {
  uint8_t remainder[wmN];
  memset(remainder, 0, sizeof(remainder));
  for (uint32_t i = 0; i < wmK; ++i) {
    remainder[i] = static_cast<uint8_t>(msg[i] & 0x0FU);
  }

  for (uint32_t i = 0; i < wmK; ++i) {
    const uint8_t coef = remainder[i];
    if (coef == 0) {
      continue;
    }
    for (uint32_t j = 1; j <= wmParity; ++j) {
      remainder[i + j] ^= gfMul(coef, rsGenerator[j]);
    }
  }

  for (uint32_t i = 0; i < wmK; ++i) {
    codeword[i] = static_cast<uint8_t>(msg[i] & 0x0FU);
  }
  for (uint32_t i = 0; i < wmParity; ++i) {
    codeword[wmK + i] = static_cast<uint8_t>(remainder[wmK + i] & 0x0FU);
  }
}

void generateChaoticSymbols(uint32_t seed, uint32_t symbolCount, uint8_t *symbols) {
  float x = (static_cast<float>(seed % 100000U) + 1.0f) / 100001.0f;
  const float mu = 3.8f + static_cast<float>(seed % 2000U) / 10000.0f;
  for (uint32_t s = 0; s < symbolCount; ++s) {
    uint8_t value = 0;
    for (uint32_t b = 0; b < 4; ++b) {
      x = mu * x * (1.0f - x);
      value = static_cast<uint8_t>((value << 1) | (x >= 0.5f ? 1U : 0U));
    }
    symbols[s] = static_cast<uint8_t>(value & 0x0FU);
  }
}

uint8_t readNibbleFromBits(const String &bits, uint32_t offset) {
  uint8_t value = 0;
  for (uint32_t i = 0; i < 4; ++i) {
    value = static_cast<uint8_t>((value << 1) | (bits[offset + i] == '1'));
  }
  return static_cast<uint8_t>(value & 0x0FU);
}

void appendNibbleBits(String &bits, uint8_t value) {
  for (int i = 3; i >= 0; --i) {
    bits += ((value >> i) & 0x01U) ? '1' : '0';
  }
}
} // namespace

uint32_t watermarkRowsForBitCount(uint32_t watermarkBitCount) {
  return (watermarkBitCount + wmKLow - 1U) / wmKLow;
}

uint32_t watermarkParityBitsForWatermarkBits(uint32_t watermarkBitCount) {
  return watermarkRowsForBitCount(watermarkBitCount) * wmParity * 4U;
}

bool watermarkEncodeBits(const String &watermarkBits, uint32_t seed,
                         String &parityBits, WatermarkCodeStats &stats,
                         String &error) {
  memset(&stats, 0, sizeof(stats));
  parityBits = "";
  error = "";

  if (watermarkBits.isEmpty()) {
    error = "watermark bits are empty";
    return false;
  }
  if (!isBinaryBits(watermarkBits)) {
    error = "watermark bits must contain only 0 and 1";
    return false;
  }

  initRs();
  const uint32_t rows = watermarkRowsForBitCount(watermarkBits.length());
  const uint32_t chaoticSymbolCount = rows * wmKHigh;
  uint8_t *chaoticSymbols =
      static_cast<uint8_t *>(malloc(chaoticSymbolCount * sizeof(uint8_t)));
  if (chaoticSymbols == nullptr) {
    error = "failed to allocate chaotic symbol buffer";
    return false;
  }
  generateChaoticSymbols(seed, chaoticSymbolCount, chaoticSymbols);

  parityBits.reserve(rows * wmParity * 4U);
  uint8_t msg[wmK];
  uint8_t codeword[wmN];

  for (uint32_t row = 0; row < rows; ++row) {
    const uint32_t bitOffset = row * wmKLow;
    String wmNibbleBits;
    wmNibbleBits.reserve(4);
    for (uint32_t i = 0; i < wmKLow; ++i) {
      const uint32_t bitIndex = bitOffset + i;
      wmNibbleBits +=
          (bitIndex < watermarkBits.length()) ? watermarkBits[bitIndex] : '0';
    }
    msg[0] = readNibbleFromBits(wmNibbleBits, 0);
    for (uint32_t i = 0; i < wmKHigh; ++i) {
      msg[1 + i] = chaoticSymbols[row * wmKHigh + i];
    }

    rsEncode(msg, codeword);
    for (uint32_t p = 0; p < wmParity; ++p) {
      appendNibbleBits(parityBits, codeword[wmK + p]);
    }
  }

  free(chaoticSymbols);

  stats.rows = rows;
  stats.watermarkBits = watermarkBits.length();
  stats.parityBits = parityBits.length();
  return true;
}

bool watermarkDecodeBits(const String &parityBits, uint32_t watermarkBitCount,
                         uint32_t seed, String &decodedBits,
                         WatermarkCodeStats &stats, String &error) {
  memset(&stats, 0, sizeof(stats));
  decodedBits = "";
  error = "";

  if (watermarkBitCount == 0) {
    error = "watermark bit count must be greater than zero";
    return false;
  }
  if (!isBinaryBits(parityBits)) {
    error = "parity bits must contain only 0 and 1";
    return false;
  }

  initRs();
  const uint32_t rows = watermarkRowsForBitCount(watermarkBitCount);
  const uint32_t requiredParityBits = rows * wmParity * 4U;
  if (parityBits.length() < requiredParityBits) {
    error = "not enough parity bits for requested watermark size";
    return false;
  }

  const uint32_t chaoticSymbolCount = rows * wmKHigh;
  uint8_t *chaoticSymbols =
      static_cast<uint8_t *>(malloc(chaoticSymbolCount * sizeof(uint8_t)));
  if (chaoticSymbols == nullptr) {
    error = "failed to allocate chaotic symbol buffer";
    return false;
  }
  generateChaoticSymbols(seed, chaoticSymbolCount, chaoticSymbols);

  decodedBits.reserve(rows * wmKLow);
  uint8_t msg[wmK];
  uint8_t codeword[wmN];
  uint8_t observedParity[wmParity];

  for (uint32_t row = 0; row < rows; ++row) {
    const uint32_t rowOffset = row * wmParity * 4U;
    for (uint32_t p = 0; p < wmParity; ++p) {
      observedParity[p] = readNibbleFromBits(parityBits, rowOffset + p * 4U);
    }

    uint32_t bestScore = UINT_MAX;
    uint8_t bestSymbol = 0;

    for (uint32_t candidate = 0; candidate < 16U; ++candidate) {
      msg[0] = static_cast<uint8_t>(candidate);
      for (uint32_t i = 0; i < wmKHigh; ++i) {
        msg[1 + i] = chaoticSymbols[row * wmKHigh + i];
      }

      rsEncode(msg, codeword);
      uint32_t score = 0;
      for (uint32_t p = 0; p < wmParity; ++p) {
        score += popcount4(static_cast<uint8_t>(observedParity[p] ^ codeword[wmK + p]));
      }

      if (score < bestScore) {
        bestScore = score;
        bestSymbol = static_cast<uint8_t>(candidate);
      }
      if (bestScore == 0U) {
        break;
      }
    }

    appendNibbleBits(decodedBits, bestSymbol);
  }

  free(chaoticSymbols);

  if (decodedBits.length() > watermarkBitCount) {
    decodedBits = decodedBits.substring(0, watermarkBitCount);
  }

  stats.rows = rows;
  stats.watermarkBits = watermarkBitCount;
  stats.parityBits = requiredParityBits;
  return true;
}
