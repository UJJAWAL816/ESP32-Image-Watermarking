#include "DctHandler.h"

#include <FS.h>
#include <SPIFFS.h>

#include <cctype>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace {
constexpr uint32_t blockSize = 8;
constexpr uint32_t coeffPerBlock = 64;

bool basisReady = false;
float gBasis[blockSize][blockSize];

void initBasis() {
  if (basisReady) {
    return;
  }
  for (uint32_t u = 0; u < blockSize; ++u) {
    const float alpha =
        (u == 0) ? std::sqrt(1.0f / 8.0f) : std::sqrt(2.0f / 8.0f);
    for (uint32_t x = 0; x < blockSize; ++x) {
      gBasis[u][x] = alpha * std::cos(((2.0f * x + 1.0f) * u * PI) / 16.0f);
    }
  }
  basisReady = true;
}

bool readToken(File &file, String &token) {
  token = "";
  int c = 0;

  while (true) {
    c = file.read();
    if (c < 0) {
      return false;
    }
    if (isspace(static_cast<unsigned char>(c))) {
      continue;
    }
    if (c == '#') {
      while (true) {
        c = file.read();
        if (c < 0 || c == '\n') {
          break;
        }
      }
      if (c < 0) {
        return false;
      }
      continue;
    }
    break;
  }

  token += static_cast<char>(c);
  while (true) {
    c = file.read();
    if (c < 0) {
      return true;
    }
    if (isspace(static_cast<unsigned char>(c))) {
      return true;
    }
    if (c == '#') {
      while (true) {
        c = file.read();
        if (c < 0 || c == '\n') {
          break;
        }
      }
      return true;
    }
    token += static_cast<char>(c);
    if (token.length() > 64) {
      return false;
    }
  }
}

bool parseUnsigned(const String &token, uint32_t &value) {
  if (token.isEmpty()) {
    return false;
  }
  char *endPtr = nullptr;
  const unsigned long parsed = strtoul(token.c_str(), &endPtr, 10);
  if (endPtr == nullptr || *endPtr != '\0') {
    return false;
  }
  value = static_cast<uint32_t>(parsed);
  return true;
}

bool parsePgmHeader(File &input, uint32_t &width, uint32_t &height,
                    size_t &dataOffset, String &error) {
  String token;
  if (!readToken(input, token)) {
    error = "failed reading PGM magic";
    return false;
  }
  if (token != "P5") {
    error = "unsupported image format, expected binary PGM (P5)";
    return false;
  }

  if (!readToken(input, token) || !parseUnsigned(token, width) || width == 0) {
    error = "invalid PGM width";
    return false;
  }

  if (!readToken(input, token) || !parseUnsigned(token, height) ||
      height == 0) {
    error = "invalid PGM height";
    return false;
  }

  uint32_t maxValue = 0;
  if (!readToken(input, token) || !parseUnsigned(token, maxValue)) {
    error = "invalid PGM max value";
    return false;
  }
  if (maxValue != 255) {
    error = "unsupported PGM max value, only 255 is supported";
    return false;
  }

  dataOffset = input.position();
  const size_t neededBytes =
      static_cast<size_t>(width) * static_cast<size_t>(height);
  if (input.size() < dataOffset || input.size() - dataOffset < neededBytes) {
    error = "PGM pixel data is incomplete";
    return false;
  }

  return true;
}

void computeBlockDct(const uint8_t block[coeffPerBlock],
                     int16_t coeffs[coeffPerBlock]) {
  float tmp[coeffPerBlock];

  for (uint32_t y = 0; y < blockSize; ++y) {
    for (uint32_t u = 0; u < blockSize; ++u) {
      float sum = 0.0f;
      for (uint32_t x = 0; x < blockSize; ++x) {
        const float sample =
            static_cast<float>(block[y * blockSize + x]) - 128.0f;
        sum += sample * gBasis[u][x];
      }
      tmp[y * blockSize + u] = sum;
    }
  }

  for (uint32_t v = 0; v < blockSize; ++v) {
    for (uint32_t u = 0; u < blockSize; ++u) {
      float sum = 0.0f;
      for (uint32_t y = 0; y < blockSize; ++y) {
        sum += gBasis[v][y] * tmp[y * blockSize + u];
      }

      long rounded = lroundf(sum);
      if (rounded > INT16_MAX) {
        rounded = INT16_MAX;
      } else if (rounded < INT16_MIN) {
        rounded = INT16_MIN;
      }
      coeffs[v * blockSize + u] = static_cast<int16_t>(rounded);
    }
  }
}

bool writeFileFully(File &output, const uint8_t *data, size_t len);

bool writeU32(File &output, uint32_t value) {
  uint8_t bytes[4] = {
      static_cast<uint8_t>(value),
      static_cast<uint8_t>(value >> 8),
      static_cast<uint8_t>(value >> 16),
      static_cast<uint8_t>(value >> 24),
  };
  return writeFileFully(output, bytes, sizeof(bytes));
}

bool writeHeader(File &output, uint32_t width, uint32_t height,
                 uint32_t blocksX, uint32_t blocksY) {
  static const uint8_t magic[4] = {'D', 'C', 'T', '1'};
  if (!writeFileFully(output, magic, sizeof(magic))) {
    return false;
  }
  return writeU32(output, width) && writeU32(output, height) &&
         writeU32(output, blocksX) && writeU32(output, blocksY);
}

bool readFileExact(File &file, uint8_t *buffer, size_t len) {
  return file.read(buffer, len) == static_cast<int>(len);
}

bool readU32(File &file, uint32_t &value) {
  uint8_t bytes[4];
  if (!readFileExact(file, bytes, sizeof(bytes))) {
    return false;
  }
  value = static_cast<uint32_t>(bytes[0]) |
          (static_cast<uint32_t>(bytes[1]) << 8) |
          (static_cast<uint32_t>(bytes[2]) << 16) |
          (static_cast<uint32_t>(bytes[3]) << 24);
  return true;
}

bool readDctHeader(File &input, uint32_t &width, uint32_t &height,
                   uint32_t &blocksX, uint32_t &blocksY, size_t &dataOffset,
                   String &error) {
  uint8_t magic[4];
  if (!readFileExact(input, magic, sizeof(magic))) {
    error = "failed reading DCT magic";
    return false;
  }
  if (magic[0] != 'D' || magic[1] != 'C' || magic[2] != 'T' ||
      magic[3] != '1') {
    error = "unsupported DCT format";
    return false;
  }
  if (!readU32(input, width) || !readU32(input, height) ||
      !readU32(input, blocksX) || !readU32(input, blocksY)) {
    error = "invalid DCT header";
    return false;
  }
  if (width == 0 || height == 0 || blocksX == 0 || blocksY == 0) {
    error = "invalid DCT dimensions";
    return false;
  }

  const uint32_t expectedBlocksX = (width + (blockSize - 1)) / blockSize;
  const uint32_t expectedBlocksY = (height + (blockSize - 1)) / blockSize;
  if (blocksX != expectedBlocksX || blocksY != expectedBlocksY) {
    error = "inconsistent DCT block layout";
    return false;
  }

  dataOffset = input.position();
  const size_t coeffBytes =
      static_cast<size_t>(blocksX) * static_cast<size_t>(blocksY) *
      static_cast<size_t>(coeffPerBlock) * sizeof(int16_t);
  if (input.size() < dataOffset || input.size() - dataOffset < coeffBytes) {
    error = "DCT coefficient data is incomplete";
    return false;
  }
  return true;
}

String makePgmHeader(uint32_t width, uint32_t height) {
  String header;
  header.reserve(32);
  header += "P5\n";
  header += String(width);
  header += " ";
  header += String(height);
  header += "\n255\n";
  return header;
}

bool writePgmHeader(File &output, const String &header, String &error) {
  if (!writeFileFully(output,
                      reinterpret_cast<const uint8_t *>(header.c_str()),
                      header.length())) {
    error = "failed to write PGM header";
    return false;
  }
  return true;
}

void computeBlockIdct(const int16_t coeffs[coeffPerBlock],
                      uint8_t block[coeffPerBlock]) {
  float tmp[coeffPerBlock];

  for (uint32_t v = 0; v < blockSize; ++v) {
    for (uint32_t x = 0; x < blockSize; ++x) {
      float sum = 0.0f;
      for (uint32_t u = 0; u < blockSize; ++u) {
        sum += static_cast<float>(coeffs[v * blockSize + u]) * gBasis[u][x];
      }
      tmp[v * blockSize + x] = sum;
    }
  }

  for (uint32_t y = 0; y < blockSize; ++y) {
    for (uint32_t x = 0; x < blockSize; ++x) {
      float sum = 0.0f;
      for (uint32_t v = 0; v < blockSize; ++v) {
        sum += gBasis[v][y] * tmp[v * blockSize + x];
      }
      long sample = lroundf(sum + 128.0f);
      if (sample < 0) {
        sample = 0;
      } else if (sample > 255) {
        sample = 255;
      }
      block[y * blockSize + x] = static_cast<uint8_t>(sample);
    }
  }
}

constexpr uint8_t wmCurrentCoeffIdx = 26; // C(3,4) in 0-indexed [y*8 + x]
constexpr float wmTextureThreshold = 1200.0f;
constexpr uint8_t wmSetA[5] = {9, 16, 17, 10, 2};
constexpr uint8_t wmSetB[5] = {25, 33, 26, 20, 27};

bool isBinaryBits(const String &bits) {
  for (size_t i = 0; i < bits.length(); ++i) {
    if (bits[i] != '0' && bits[i] != '1') {
      return false;
    }
  }
  return true;
}

uint8_t getBlockFlag(uint32_t bx, uint32_t by, uint32_t blocksX) {
  const uint32_t scanX = (by & 0x01U) ? (blocksX - 1U - bx) : bx;
  const uint32_t scanIndex = by * blocksX + scanX;
  return static_cast<uint8_t>(scanIndex & 0x03U);
}

float computeAcVariance(const int16_t block[coeffPerBlock]) {
  float mean = 0.0f;
  for (uint32_t i = 1; i < coeffPerBlock; ++i) {
    mean += static_cast<float>(block[i]);
  }
  mean /= static_cast<float>(coeffPerBlock - 1U);

  float variance = 0.0f;
  for (uint32_t i = 1; i < coeffPerBlock; ++i) {
    const float diff = static_cast<float>(block[i]) - mean;
    variance += diff * diff;
  }
  variance /= static_cast<float>(coeffPerBlock - 1U);
  return variance;
}

const int16_t *pickNeighborBlock(const int16_t *prevRow, const int16_t *curRow,
                                 const int16_t *nextRow, uint32_t bx,
                                 uint32_t blocksX, uint8_t direction) {
  if (direction == 0U) { // left
    if (bx > 0) {
      return curRow + (bx - 1U) * coeffPerBlock;
    }
    if (bx + 1U < blocksX) {
      return curRow + (bx + 1U) * coeffPerBlock;
    }
    return curRow + bx * coeffPerBlock;
  }
  if (direction == 1U) { // bottom
    if (nextRow != nullptr) {
      return nextRow + bx * coeffPerBlock;
    }
    if (prevRow != nullptr) {
      return prevRow + bx * coeffPerBlock;
    }
    return curRow + bx * coeffPerBlock;
  }
  if (direction == 2U) { // right
    if (bx + 1U < blocksX) {
      return curRow + (bx + 1U) * coeffPerBlock;
    }
    if (bx > 0) {
      return curRow + (bx - 1U) * coeffPerBlock;
    }
    return curRow + bx * coeffPerBlock;
  }
  // top
  if (prevRow != nullptr) {
    return prevRow + bx * coeffPerBlock;
  }
  if (nextRow != nullptr) {
    return nextRow + bx * coeffPerBlock;
  }
  return curRow + bx * coeffPerBlock;
}

int16_t clampInt16(int32_t value) {
  if (value > INT16_MAX) {
    return INT16_MAX;
  }
  if (value < INT16_MIN) {
    return INT16_MIN;
  }
  return static_cast<int16_t>(value);
}

int computeEmbedStep(const int16_t block[coeffPerBlock], float alpha) {
  constexpr int minEmbedStep = 4;
  int16_t acAbs[coeffPerBlock - 1];
  for (uint32_t i = 1; i < coeffPerBlock; ++i) {
    int16_t v = block[i];
    if (v < 0) {
      v = static_cast<int16_t>(-v);
    }
    acAbs[i - 1] = v;
  }

  for (uint32_t i = 1; i < coeffPerBlock - 1; ++i) {
    int16_t key = acAbs[i];
    int j = static_cast<int>(i) - 1;
    while (j >= 0 && acAbs[j] > key) {
      acAbs[j + 1] = acAbs[j];
      --j;
    }
    acAbs[j + 1] = key;
  }

  int32_t dc = block[0];
  if (dc < 0) {
    dc = -dc;
  }
  if (dc == 0) {
    dc = 1;
  }
  const int32_t median = acAbs[(coeffPerBlock - 1U) / 2U];
  float q = alpha * static_cast<float>(dc - median) / static_cast<float>(dc);
  if (q < static_cast<float>(minEmbedStep)) {
    q = static_cast<float>(minEmbedStep);
  }
  int step = static_cast<int>(lroundf(q));
  if (step < minEmbedStep) {
    step = minEmbedStep;
  }
  return step;
}

void applyEmbedRule(int16_t block[coeffPerBlock], int16_t neighborCoeff,
                    uint8_t bit, int32_t thresholdT, int32_t h, float alpha) {
  int32_t current = block[wmCurrentCoeffIdx];
  int32_t delta = current - static_cast<int32_t>(neighborCoeff);
  const int32_t step = computeEmbedStep(block, alpha);
  int guard = 256;

  auto shift = [&](int32_t dir) {
    const int32_t updated = current + dir * step;
    const int16_t clamped = clampInt16(updated);
    if (clamped == current) {
      return false;
    }
    current = clamped;
    delta = current - static_cast<int32_t>(neighborCoeff);
    return true;
  };

  if (bit == 1U) {
    if (delta > thresholdT - h) {
      while (delta > thresholdT - h && guard-- > 0) {
        if (!shift(-1)) {
          break;
        }
      }
    } else if (delta > -thresholdT / 2 && delta < h) {
      while (delta < h && guard-- > 0) {
        if (!shift(+1)) {
          break;
        }
      }
    } else if (delta < -thresholdT / 2) {
      while (delta >= -(thresholdT + h) && guard-- > 0) {
        if (!shift(-1)) {
          break;
        }
      }
    }
  } else {
    if (delta > thresholdT / 2) {
      while (delta <= thresholdT + h && guard-- > 0) {
        if (!shift(+1)) {
          break;
        }
      }
    } else if (delta > -h && delta < thresholdT / 2) {
      while (delta >= -h && guard-- > 0) {
        if (!shift(-1)) {
          break;
        }
      }
    } else if (delta < -thresholdT + h) {
      while (delta <= -thresholdT + h && guard-- > 0) {
        if (!shift(+1)) {
          break;
        }
      }
    }
  }

  block[wmCurrentCoeffIdx] = static_cast<int16_t>(current);
}

bool readCoeffRow(File &input, uint32_t blocksX, int16_t *rowCoeffs) {
  uint8_t raw[coeffPerBlock * sizeof(int16_t)];
  for (uint32_t bx = 0; bx < blocksX; ++bx) {
    if (!readFileExact(input, raw, sizeof(raw))) {
      return false;
    }
    int16_t *dst = rowCoeffs + bx * coeffPerBlock;
    for (uint32_t i = 0; i < coeffPerBlock; ++i) {
      const uint16_t packed = static_cast<uint16_t>(raw[i * 2]) |
                              (static_cast<uint16_t>(raw[i * 2 + 1]) << 8);
      dst[i] = static_cast<int16_t>(packed);
    }
  }
  return true;
}

bool writeFileFully(File &output, const uint8_t *data, size_t len) {
  size_t written = 0;
  uint8_t zeroWriteRetries = 0;
  while (written < len) {
    const size_t n = output.write(data + written, len - written);
    if (n == 0) {
      ++zeroWriteRetries;
      if (zeroWriteRetries >= 4U) {
        return false;
      }
      delay(1);
      yield();
      continue;
    }
    written += n;
    zeroWriteRetries = 0;
  }
  return true;
}

bool writeCoeffRow(File &output, uint32_t blocksX, const int16_t *rowCoeffs) {
  uint8_t raw[coeffPerBlock * sizeof(int16_t)];
  for (uint32_t bx = 0; bx < blocksX; ++bx) {
    const int16_t *src = rowCoeffs + bx * coeffPerBlock;
    for (uint32_t i = 0; i < coeffPerBlock; ++i) {
      const uint16_t value = static_cast<uint16_t>(src[i]);
      raw[i * 2] = static_cast<uint8_t>(value & 0xFFU);
      raw[i * 2 + 1] = static_cast<uint8_t>((value >> 8) & 0xFFU);
    }
    if (!writeFileFully(output, raw, sizeof(raw))) {
      return false;
    }
  }
  return true;
}

const uint8_t *pickCandidateSet(bool lowTexture, uint8_t flag) {
  if (lowTexture) {
    return (flag == 0U || flag == 2U) ? wmSetA : wmSetB;
  }
  return (flag == 0U || flag == 2U) ? wmSetB : wmSetA;
}

int16_t selectNeighborCoeff(const int16_t *prevRow, const int16_t *curRow,
                            const int16_t *nextRow, uint32_t bx, uint32_t by,
                            uint32_t blocksX, const int16_t block[coeffPerBlock],
                            bool lowTexture) {
  const uint8_t flag = getBlockFlag(bx, by, blocksX);
  const uint8_t *set = pickCandidateSet(lowTexture, flag);
  const uint32_t linearIndex = by * blocksX + bx;
  const uint8_t candidateIdx = set[linearIndex % 5U];
  const int16_t *neighborBlock =
      pickNeighborBlock(prevRow, curRow, nextRow, bx, blocksX, flag);
  return neighborBlock[candidateIdx];
}
} // namespace

bool dctProcessPgmFile(const String &inputPath, const String &outputPath,
                       DctProcessStats &stats, String &error) {
  memset(&stats, 0, sizeof(stats));
  error = "";

  if (inputPath == outputPath) {
    error = "input and output path must be different";
    return false;
  }

  initBasis();

  if (!SPIFFS.exists(inputPath)) {
    error = "input file not found";
    return false;
  }

  File input = SPIFFS.open(inputPath, FILE_READ);
  if (!input) {
    error = "failed to open input file";
    return false;
  }
  File output;
  auto fail = [&](const char *message, bool removeOutput = false) {
    input.close();
    if (output) {
      output.close();
    }
    if (removeOutput) {
      SPIFFS.remove(outputPath);
    }
    error = message;
    return false;
  };

  uint32_t width = 0;
  uint32_t height = 0;
  size_t dataOffset = 0;
  if (!parsePgmHeader(input, width, height, dataOffset, error)) {
    return fail(error.c_str());
  }

  const uint32_t blocksX = (width + (blockSize - 1)) / blockSize;
  const uint32_t blocksY = (height + (blockSize - 1)) / blockSize;
  const uint32_t expectedOutputBytes = static_cast<uint32_t>(
      20 + blocksX * blocksY * coeffPerBlock * sizeof(int16_t));

  uint32_t reclaimableBytes = 0;
  if (SPIFFS.exists(outputPath)) {
    File existing = SPIFFS.open(outputPath, FILE_READ);
    if (existing) {
      reclaimableBytes = static_cast<uint32_t>(existing.size());
      existing.close();
    }
  }
  const uint32_t freeBytes =
      SPIFFS.totalBytes() - SPIFFS.usedBytes() + reclaimableBytes;
  if (expectedOutputBytes > freeBytes) {
    return fail("insufficient free space for DCT output");
  }

  if (SPIFFS.exists(outputPath) && !SPIFFS.remove(outputPath)) {
    return fail("failed to replace existing output file");
  }

  output = SPIFFS.open(outputPath, FILE_WRITE);
  if (!output) {
    return fail("failed to open output file");
  }

  if (!writeHeader(output, width, height, blocksX, blocksY)) {
    return fail("failed to write DCT header", true);
  }

  if (!input.seek(dataOffset, SeekSet)) {
    return fail("failed to seek PGM pixel data", true);
  }

  if (width > SIZE_MAX / blockSize) {
    return fail("image width too large", true);
  }

  const size_t rowBufferSize = static_cast<size_t>(width) * blockSize;
  uint8_t *rowBuffer = static_cast<uint8_t *>(malloc(rowBufferSize));
  if (rowBuffer == nullptr) {
    return fail("failed to allocate DCT row buffer", true);
  }

  uint8_t block[coeffPerBlock];
  int16_t coeffs[coeffPerBlock];
  for (uint32_t by = 0; by < blocksY; ++by) {
    memset(rowBuffer, 0, rowBufferSize);
    const uint32_t rowsInBlock = min(blockSize, height - by * blockSize);
    const size_t bytesToRead = static_cast<size_t>(rowsInBlock) * width;
    if (input.read(rowBuffer, bytesToRead) != static_cast<int>(bytesToRead)) {
      free(rowBuffer);
      return fail("failed to read source rows", true);
    }

    for (uint32_t bx = 0; bx < blocksX; ++bx) {
      memset(block, 0, sizeof(block));
      const uint32_t startX = bx * blockSize;
      const uint32_t validPixels = min(blockSize, width - startX);
      for (uint32_t y = 0; y < rowsInBlock; ++y) {
        memcpy(&block[y * blockSize],
               rowBuffer + static_cast<size_t>(y) * width + startX,
               validPixels);
      }

      computeBlockDct(block, coeffs);
      if (!writeFileFully(output, reinterpret_cast<const uint8_t *>(coeffs),
                          sizeof(coeffs))) {
        free(rowBuffer);
        return fail("failed writing DCT coefficients", true);
      }
    }

    if ((by & 0x03U) == 0) {
      yield();
    }
  }

  free(rowBuffer);
  input.close();
  output.close();

  stats.width = width;
  stats.height = height;
  stats.blocksX = blocksX;
  stats.blocksY = blocksY;
  stats.inputBytes = static_cast<uint32_t>(width * height);
  stats.outputBytes = expectedOutputBytes;

  return true;
}

bool idctProcessDctFile(const String &inputPath, const String &outputPath,
                        DctProcessStats &stats, String &error) {
  memset(&stats, 0, sizeof(stats));
  error = "";

  if (inputPath == outputPath) {
    error = "input and output path must be different";
    return false;
  }

  initBasis();

  if (!SPIFFS.exists(inputPath)) {
    error = "input file not found";
    return false;
  }

  File input = SPIFFS.open(inputPath, FILE_READ);
  if (!input) {
    error = "failed to open input file";
    return false;
  }
  File output;
  auto fail = [&](const char *message, bool removeOutput = false) {
    input.close();
    if (output) {
      output.close();
    }
    if (removeOutput) {
      SPIFFS.remove(outputPath);
    }
    error = message;
    return false;
  };

  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t blocksX = 0;
  uint32_t blocksY = 0;
  size_t coeffOffset = 0;
  if (!readDctHeader(input, width, height, blocksX, blocksY, coeffOffset,
                     error)) {
    return fail(error.c_str());
  }

  const uint64_t pixelBytes64 =
      static_cast<uint64_t>(width) * static_cast<uint64_t>(height);
  if (pixelBytes64 == 0 || pixelBytes64 > SIZE_MAX) {
    return fail("invalid output dimensions");
  }

  const String pgmHeader = makePgmHeader(width, height);
  const uint64_t requiredBytes =
      static_cast<uint64_t>(pgmHeader.length()) + pixelBytes64;
  uint32_t reclaimableBytes = 0;
  if (SPIFFS.exists(outputPath)) {
    File existing = SPIFFS.open(outputPath, FILE_READ);
    if (existing) {
      reclaimableBytes = static_cast<uint32_t>(existing.size());
      existing.close();
    }
  }
  const uint32_t freeBytes =
      SPIFFS.totalBytes() - SPIFFS.usedBytes() + reclaimableBytes;
  if (requiredBytes > freeBytes) {
    return fail("insufficient free space for reconstructed PGM");
  }

  if (SPIFFS.exists(outputPath) && !SPIFFS.remove(outputPath)) {
    return fail("failed to replace existing output file");
  }

  output = SPIFFS.open(outputPath, FILE_WRITE);
  if (!output) {
    return fail("failed to open output file");
  }

  if (!writePgmHeader(output, pgmHeader, error)) {
    return fail(error.c_str(), true);
  }

  if (!input.seek(coeffOffset, SeekSet)) {
    return fail("failed to seek DCT coefficients", true);
  }

  uint8_t coeffRaw[coeffPerBlock * sizeof(int16_t)];
  int16_t coeffs[coeffPerBlock];
  uint8_t block[coeffPerBlock];
  const size_t rowBufferSize = static_cast<size_t>(width) * blockSize;
  uint8_t *rowBuffer = static_cast<uint8_t *>(malloc(rowBufferSize));
  if (rowBuffer == nullptr) {
    return fail("failed to allocate IDCT row buffer", true);
  }

  for (uint32_t by = 0; by < blocksY; ++by) {
    memset(rowBuffer, 0, rowBufferSize);

    for (uint32_t bx = 0; bx < blocksX; ++bx) {
      if (!readFileExact(input, coeffRaw, sizeof(coeffRaw))) {
        free(rowBuffer);
        return fail("failed to read DCT coefficients", true);
      }

      for (uint32_t i = 0; i < coeffPerBlock; ++i) {
        const uint16_t packed =
            static_cast<uint16_t>(coeffRaw[i * 2]) |
            (static_cast<uint16_t>(coeffRaw[i * 2 + 1]) << 8);
        coeffs[i] = static_cast<int16_t>(packed);
      }

      computeBlockIdct(coeffs, block);
      const uint32_t startX = bx * blockSize;
      const uint32_t validPixels = min(blockSize, width - startX);
      for (uint32_t y = 0; y < blockSize; ++y) {
        uint8_t *dst = rowBuffer + static_cast<size_t>(y) * width + startX;
        memcpy(dst, &block[y * blockSize], validPixels);
      }
    }

    for (uint32_t y = 0; y < blockSize; ++y) {
      const uint32_t dstY = by * blockSize + y;
      if (dstY >= height) {
        break;
      }
      const uint8_t *rowPtr = rowBuffer + static_cast<size_t>(y) * width;
      if (!writeFileFully(output, rowPtr, static_cast<size_t>(width))) {
        free(rowBuffer);
        return fail("failed writing reconstructed pixels", true);
      }
    }

    if ((by & 0x03U) == 0) {
      yield();
    }
  }

  free(rowBuffer);
  input.close();
  output.close();

  stats.width = width;
  stats.height = height;
  stats.blocksX = blocksX;
  stats.blocksY = blocksY;
  stats.inputBytes =
      static_cast<uint32_t>(20 + blocksX * blocksY * sizeof(coeffs));
  File outCheck = SPIFFS.open(outputPath, FILE_READ);
  if (outCheck) {
    stats.outputBytes = static_cast<uint32_t>(outCheck.size());
    outCheck.close();
  }

  return true;
}

bool watermarkEmbedParityInDctFile(const String &inputPath,
                                   const String &outputPath,
                                   const String &parityBits, float alpha,
                                   int32_t thresholdT, int32_t h,
                                   WatermarkImageStats &stats, String &error) {
  memset(&stats, 0, sizeof(stats));
  error = "";

  if (inputPath == outputPath) {
    error = "input and output path must be different";
    return false;
  }
  if (parityBits.isEmpty()) {
    error = "parity bits are empty";
    return false;
  }
  if (!isBinaryBits(parityBits)) {
    error = "parity bits must contain only 0 and 1";
    return false;
  }
  if (!SPIFFS.exists(inputPath)) {
    error = "input file not found";
    return false;
  }

  File input = SPIFFS.open(inputPath, FILE_READ);
  if (!input) {
    error = "failed to open input file";
    return false;
  }
  File output;
  auto fail = [&](const char *message, bool removeOutput = false) {
    input.close();
    if (output) {
      output.close();
    }
    if (removeOutput) {
      SPIFFS.remove(outputPath);
    }
    error = message;
    return false;
  };

  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t blocksX = 0;
  uint32_t blocksY = 0;
  size_t coeffOffset = 0;
  if (!readDctHeader(input, width, height, blocksX, blocksY, coeffOffset,
                     error)) {
    return fail(error.c_str());
  }

  const uint32_t capacityBits = blocksX * blocksY;
  if (parityBits.length() > capacityBits) {
    return fail("not enough DCT blocks for parity bits");
  }

  uint32_t reclaimableBytes = 0;
  if (SPIFFS.exists(outputPath)) {
    File existing = SPIFFS.open(outputPath, FILE_READ);
    if (existing) {
      reclaimableBytes = static_cast<uint32_t>(existing.size());
      existing.close();
    }
  }
  const uint32_t requiredBytes = static_cast<uint32_t>(input.size());
  const uint32_t freeBytes =
      SPIFFS.totalBytes() - SPIFFS.usedBytes() + reclaimableBytes;
  if (requiredBytes > freeBytes) {
    return fail("insufficient free space for watermarked DCT");
  }

  if (SPIFFS.exists(outputPath) && !SPIFFS.remove(outputPath)) {
    return fail("failed to replace existing output file");
  }

  output = SPIFFS.open(outputPath, FILE_WRITE);
  if (!output) {
    return fail("failed to open output file");
  }
  if (!writeHeader(output, width, height, blocksX, blocksY)) {
    return fail("failed to write DCT header", true);
  }

  if (!input.seek(coeffOffset, SeekSet)) {
    return fail("failed to seek DCT coefficients", true);
  }

  const size_t rowCoeffCount = static_cast<size_t>(blocksX) * coeffPerBlock;
  int16_t *prevBuf = static_cast<int16_t *>(malloc(rowCoeffCount * sizeof(int16_t)));
  int16_t *curBuf = static_cast<int16_t *>(malloc(rowCoeffCount * sizeof(int16_t)));
  int16_t *nextBuf = static_cast<int16_t *>(malloc(rowCoeffCount * sizeof(int16_t)));
  int16_t *curOutBuf =
      static_cast<int16_t *>(malloc(rowCoeffCount * sizeof(int16_t)));
  if (!prevBuf || !curBuf || !nextBuf || !curOutBuf) {
    if (prevBuf) {
      free(prevBuf);
    }
    if (curBuf) {
      free(curBuf);
    }
    if (nextBuf) {
      free(nextBuf);
    }
    if (curOutBuf) {
      free(curOutBuf);
    }
    return fail("failed to allocate watermark row buffers", true);
  }

  bool hasPrev = false;
  bool hasNext = false;
  if (!readCoeffRow(input, blocksX, curBuf)) {
    free(prevBuf);
    free(curBuf);
    free(nextBuf);
    free(curOutBuf);
    return fail("failed to read DCT row", true);
  }
  if (blocksY > 1U) {
    hasNext = readCoeffRow(input, blocksX, nextBuf);
    if (!hasNext) {
      free(prevBuf);
      free(curBuf);
      free(nextBuf);
      free(curOutBuf);
      return fail("failed to read DCT row", true);
    }
  }

  uint32_t bitIndex = 0;
  for (uint32_t by = 0; by < blocksY; ++by) {
    const int16_t *prevRow = hasPrev ? prevBuf : nullptr;
    const int16_t *nextRow = hasNext ? nextBuf : nullptr;
    memcpy(curOutBuf, curBuf, rowCoeffCount * sizeof(int16_t));

    for (uint32_t bx = 0; bx < blocksX && bitIndex < parityBits.length(); ++bx) {
      const int16_t *blockRef = curBuf + bx * coeffPerBlock;
      int16_t *blockOut = curOutBuf + bx * coeffPerBlock;
      const bool lowTexture = computeAcVariance(blockRef) < wmTextureThreshold;
      const int16_t neighborCoeff = selectNeighborCoeff(
          prevRow, curBuf, nextRow, bx, by, blocksX, blockRef, lowTexture);
      const uint8_t bit = (parityBits[bitIndex] == '1') ? 1U : 0U;
      applyEmbedRule(blockOut, neighborCoeff, bit, thresholdT, h, alpha);
      ++bitIndex;
    }

    if (!writeCoeffRow(output, blocksX, curOutBuf)) {
      free(prevBuf);
      free(curBuf);
      free(nextBuf);
      free(curOutBuf);
      return fail("failed writing watermarked coefficients", true);
    }

    int16_t *recycle = prevBuf;
    prevBuf = curBuf;
    curBuf = nextBuf;
    nextBuf = recycle;
    hasPrev = true;

    if (by + 2U < blocksY) {
      hasNext = readCoeffRow(input, blocksX, nextBuf);
      if (!hasNext) {
        free(prevBuf);
        free(curBuf);
        free(nextBuf);
        free(curOutBuf);
        return fail("failed to read DCT row", true);
      }
    } else {
      hasNext = false;
    }

    if ((by & 0x03U) == 0) {
      yield();
    }
  }

  free(prevBuf);
  free(curBuf);
  free(nextBuf);
  free(curOutBuf);
  input.close();
  output.close();

  stats.width = width;
  stats.height = height;
  stats.blocksX = blocksX;
  stats.blocksY = blocksY;
  stats.bitCount = bitIndex;
  return true;
}

bool watermarkExtractParityFromDctFile(const String &inputPath,
                                       uint32_t parityBitCount,
                                       String &parityBits,
                                       WatermarkImageStats &stats,
                                       String &error) {
  memset(&stats, 0, sizeof(stats));
  parityBits = "";
  error = "";

  if (parityBitCount == 0) {
    error = "parity bit count must be greater than zero";
    return false;
  }
  if (!SPIFFS.exists(inputPath)) {
    error = "input file not found";
    return false;
  }

  File input = SPIFFS.open(inputPath, FILE_READ);
  if (!input) {
    error = "failed to open input file";
    return false;
  }
  auto fail = [&](const char *message) {
    input.close();
    error = message;
    return false;
  };

  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t blocksX = 0;
  uint32_t blocksY = 0;
  size_t coeffOffset = 0;
  if (!readDctHeader(input, width, height, blocksX, blocksY, coeffOffset,
                     error)) {
    return fail(error.c_str());
  }

  const uint32_t capacityBits = blocksX * blocksY;
  if (parityBitCount > capacityBits) {
    return fail("requested parity bits exceed DCT block capacity");
  }

  if (!input.seek(coeffOffset, SeekSet)) {
    return fail("failed to seek DCT coefficients");
  }

  const size_t rowCoeffCount = static_cast<size_t>(blocksX) * coeffPerBlock;
  int16_t *prevBuf = static_cast<int16_t *>(malloc(rowCoeffCount * sizeof(int16_t)));
  int16_t *curBuf = static_cast<int16_t *>(malloc(rowCoeffCount * sizeof(int16_t)));
  int16_t *nextBuf = static_cast<int16_t *>(malloc(rowCoeffCount * sizeof(int16_t)));
  if (!prevBuf || !curBuf || !nextBuf) {
    if (prevBuf) {
      free(prevBuf);
    }
    if (curBuf) {
      free(curBuf);
    }
    if (nextBuf) {
      free(nextBuf);
    }
    return fail("failed to allocate extraction row buffers");
  }

  bool hasPrev = false;
  bool hasNext = false;
  if (!readCoeffRow(input, blocksX, curBuf)) {
    free(prevBuf);
    free(curBuf);
    free(nextBuf);
    return fail("failed to read DCT row");
  }
  if (blocksY > 1U) {
    hasNext = readCoeffRow(input, blocksX, nextBuf);
    if (!hasNext) {
      free(prevBuf);
      free(curBuf);
      free(nextBuf);
      return fail("failed to read DCT row");
    }
  }

  parityBits.reserve(parityBitCount);
  uint32_t bitIndex = 0;
  for (uint32_t by = 0; by < blocksY && bitIndex < parityBitCount; ++by) {
    const int16_t *prevRow = hasPrev ? prevBuf : nullptr;
    const int16_t *nextRow = hasNext ? nextBuf : nullptr;

    for (uint32_t bx = 0; bx < blocksX && bitIndex < parityBitCount; ++bx) {
      int16_t *block = curBuf + bx * coeffPerBlock;
      const bool lowTexture = computeAcVariance(block) < wmTextureThreshold;
      const int16_t neighborCoeff = selectNeighborCoeff(
          prevRow, curBuf, nextRow, bx, by, blocksX, block, lowTexture);
      const int32_t delta =
          static_cast<int32_t>(block[wmCurrentCoeffIdx]) - neighborCoeff;
      parityBits += (delta > 0) ? '1' : '0';
      ++bitIndex;
    }

    int16_t *recycle = prevBuf;
    prevBuf = curBuf;
    curBuf = nextBuf;
    nextBuf = recycle;
    hasPrev = true;

    if (by + 2U < blocksY) {
      hasNext = readCoeffRow(input, blocksX, nextBuf);
      if (!hasNext) {
        free(prevBuf);
        free(curBuf);
        free(nextBuf);
        return fail("failed to read DCT row");
      }
    } else {
      hasNext = false;
    }

    if ((by & 0x03U) == 0) {
      yield();
    }
  }

  free(prevBuf);
  free(curBuf);
  free(nextBuf);
  input.close();

  stats.width = width;
  stats.height = height;
  stats.blocksX = blocksX;
  stats.blocksY = blocksY;
  stats.bitCount = bitIndex;
  return true;
}
