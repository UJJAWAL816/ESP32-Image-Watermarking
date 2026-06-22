#include "FileServer.h"
#include "DctHandler.h"
#include "WatermarkCoding.h"

#include <Arduino.h>
#include <FS.h>
#include <SPIFFS.h>
#include <WiFi.h>

#include <cctype>
#include <cstdlib>
#include <cstring>

#if __has_include("esp32-hal-rgb-led.h")
#include "esp32-hal-rgb-led.h"
#define ROUTE_LED_HAS_NEOPIXEL_WRITE 1
#else
#define ROUTE_LED_HAS_NEOPIXEL_WRITE 0
#endif

namespace {
constexpr uint16_t httpPort = 80;
constexpr uint32_t socketTimeoutMs = 30000;
constexpr size_t chunkSize = 1024;
constexpr char filesPrefix[] = "/files/";
constexpr size_t maxFilenameLen = 64;

struct RouteLedColor {
  uint8_t r;
  uint8_t g;
  uint8_t b;
};

enum class RouteLedKind : uint8_t {
  Unknown = 0,
  FilesList,
  FileGet,
  FilePut,
  Dct,
  Idct,
  WmEncode,
  WmEmbed,
  WmExtract,
  WmDecode,
  Health,
  Format,
  Remove,
  Options
};

constexpr bool routeLedEnabled = true;
constexpr uint32_t routeLedBlinkPeriodMs = 160;
constexpr uint32_t routeLedTaskDelayMs = 20;

constexpr bool routeLedUseOnboardNeoPixel = true;
constexpr int routeLedOnboardNeoPixelPin = 8;

constexpr bool routeLedUseDiscreteRgbPins = false;
constexpr int routeLedDiscreteRedPin = -1;
constexpr int routeLedDiscreteGreenPin = -1;
constexpr int routeLedDiscreteBluePin = -1;
constexpr bool routeLedDiscreteActiveHigh = true;

constexpr RouteLedColor routeLedColorUnknown{20, 20, 20};
constexpr RouteLedColor routeLedColorFilesList{0, 60, 120};
constexpr RouteLedColor routeLedColorFileGet{40, 200, 40};
constexpr RouteLedColor routeLedColorFilePut{255, 120, 0};
constexpr RouteLedColor routeLedColorDct{120, 0, 180};
constexpr RouteLedColor routeLedColorIdct{0, 180, 220};
constexpr RouteLedColor routeLedColorWmEncode{230, 180, 0};
constexpr RouteLedColor routeLedColorWmEmbed{255, 0, 80};
constexpr RouteLedColor routeLedColorWmExtract{0, 180, 80};
constexpr RouteLedColor routeLedColorWmDecode{220, 80, 0};
constexpr RouteLedColor routeLedColorHealth{0, 100, 40};
constexpr RouteLedColor routeLedColorFormat{255, 0, 0};
constexpr RouteLedColor routeLedColorRemove{180, 40, 0};
constexpr RouteLedColor routeLedColorOptions{40, 40, 40};

TaskHandle_t routeLedTaskHandle = nullptr;
portMUX_TYPE routeLedMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t routeLedBusyDepth = 0;
volatile uint8_t routeLedActiveKind = static_cast<uint8_t>(RouteLedKind::Unknown);

WiFiServer server(httpPort);
bool ready = false;

void logError(const char *module, const String &message) {
  Serial.print("[ERROR] ");
  Serial.print(module);
  Serial.print(": ");
  Serial.println(message);
}

RouteLedColor routeLedColorForKind(RouteLedKind kind) {
  switch (kind) {
  case RouteLedKind::FilesList:
    return routeLedColorFilesList;
  case RouteLedKind::FileGet:
    return routeLedColorFileGet;
  case RouteLedKind::FilePut:
    return routeLedColorFilePut;
  case RouteLedKind::Dct:
    return routeLedColorDct;
  case RouteLedKind::Idct:
    return routeLedColorIdct;
  case RouteLedKind::WmEncode:
    return routeLedColorWmEncode;
  case RouteLedKind::WmEmbed:
    return routeLedColorWmEmbed;
  case RouteLedKind::WmExtract:
    return routeLedColorWmExtract;
  case RouteLedKind::WmDecode:
    return routeLedColorWmDecode;
  case RouteLedKind::Health:
    return routeLedColorHealth;
  case RouteLedKind::Format:
    return routeLedColorFormat;
  case RouteLedKind::Remove:
    return routeLedColorRemove;
  case RouteLedKind::Options:
    return routeLedColorOptions;
  default:
    return routeLedColorUnknown;
  }
}

void applyRouteLedColor(const RouteLedColor &color) {
  if (!routeLedEnabled) {
    return;
  }

#if ROUTE_LED_HAS_NEOPIXEL_WRITE
  if (routeLedUseOnboardNeoPixel) {
    rgbLedWrite(routeLedOnboardNeoPixelPin, color.r, color.g, color.b);
    return;
  }
#endif

  if (routeLedUseDiscreteRgbPins && routeLedDiscreteRedPin >= 0 &&
      routeLedDiscreteGreenPin >= 0 && routeLedDiscreteBluePin >= 0) {
    const bool rOn = color.r > 0;
    const bool gOn = color.g > 0;
    const bool bOn = color.b > 0;
    digitalWrite(routeLedDiscreteRedPin,
                 (rOn == routeLedDiscreteActiveHigh) ? HIGH : LOW);
    digitalWrite(routeLedDiscreteGreenPin,
                 (gOn == routeLedDiscreteActiveHigh) ? HIGH : LOW);
    digitalWrite(routeLedDiscreteBluePin,
                 (bOn == routeLedDiscreteActiveHigh) ? HIGH : LOW);
  }
}

void beginRouteLedActivity(RouteLedKind kind) {
  if (!routeLedEnabled) {
    return;
  }
  portENTER_CRITICAL(&routeLedMux);
  routeLedActiveKind = static_cast<uint8_t>(kind);
  routeLedBusyDepth = routeLedBusyDepth + 1U;
  portEXIT_CRITICAL(&routeLedMux);
}

void endRouteLedActivity() {
  if (!routeLedEnabled) {
    return;
  }
  portENTER_CRITICAL(&routeLedMux);
  if (routeLedBusyDepth > 0) {
    routeLedBusyDepth = routeLedBusyDepth - 1U;
  }
  if (routeLedBusyDepth == 0) {
    routeLedActiveKind = static_cast<uint8_t>(RouteLedKind::Unknown);
  }
  portEXIT_CRITICAL(&routeLedMux);
}

RouteLedKind classifyRouteKind(const String &method, const String &canonicalPath,
                               bool hasFilenamePath) {
  if (method == "OPTIONS") {
    return RouteLedKind::Options;
  }
  if (method == "GET" && canonicalPath == "/files") {
    return RouteLedKind::FilesList;
  }
  if (method == "GET" && canonicalPath == "/dct") {
    return RouteLedKind::Dct;
  }
  if (method == "GET" && canonicalPath == "/idct") {
    return RouteLedKind::Idct;
  }
  if (canonicalPath == "/wm_encode") {
    return RouteLedKind::WmEncode;
  }
  if (canonicalPath == "/wm_embed") {
    return RouteLedKind::WmEmbed;
  }
  if (canonicalPath == "/wm_extract") {
    return RouteLedKind::WmExtract;
  }
  if (canonicalPath == "/wm_decode") {
    return RouteLedKind::WmDecode;
  }
  if (method == "GET" && canonicalPath == "/health") {
    return RouteLedKind::Health;
  }
  if (method == "GET" && canonicalPath == "/format") {
    return RouteLedKind::Format;
  }
  if (method == "GET" && canonicalPath == "/remove") {
    return RouteLedKind::Remove;
  }
  if (method == "GET" && hasFilenamePath) {
    return RouteLedKind::FileGet;
  }
  if (method == "PUT" && hasFilenamePath) {
    return RouteLedKind::FilePut;
  }
  return RouteLedKind::Unknown;
}

class RouteLedScope {
public:
  explicit RouteLedScope(RouteLedKind kind) : active(routeLedEnabled) {
    if (active) {
      beginRouteLedActivity(kind);
    }
  }

  ~RouteLedScope() {
    if (active) {
      endRouteLedActivity();
    }
  }

private:
  bool active;
};

void routeLedTask(void * /*param*/) {
  bool ledOn = false;
  uint32_t lastToggleMs = millis();
  while (true) {
    uint32_t busyDepth = 0;
    uint8_t kindValue = 0;

    portENTER_CRITICAL(&routeLedMux);
    busyDepth = routeLedBusyDepth;
    kindValue = routeLedActiveKind;
    portEXIT_CRITICAL(&routeLedMux);

    if (busyDepth == 0) {
      applyRouteLedColor({0, 0, 0});
      ledOn = false;
    } else {
      const uint32_t nowMs = millis();
      if (nowMs - lastToggleMs >= routeLedBlinkPeriodMs) {
        ledOn = !ledOn;
        lastToggleMs = nowMs;
      }
      if (ledOn) {
        applyRouteLedColor(
            routeLedColorForKind(static_cast<RouteLedKind>(kindValue)));
      } else {
        applyRouteLedColor({0, 0, 0});
      }
    }

    vTaskDelay(pdMS_TO_TICKS(routeLedTaskDelayMs));
  }
}

void initRouteLed() {
  if (!routeLedEnabled) {
    return;
  }

  if (routeLedUseDiscreteRgbPins && routeLedDiscreteRedPin >= 0 &&
      routeLedDiscreteGreenPin >= 0 && routeLedDiscreteBluePin >= 0) {
    pinMode(routeLedDiscreteRedPin, OUTPUT);
    pinMode(routeLedDiscreteGreenPin, OUTPUT);
    pinMode(routeLedDiscreteBluePin, OUTPUT);
  }

  applyRouteLedColor({0, 0, 0});

  if (routeLedTaskHandle == nullptr) {
    xTaskCreate(routeLedTask, "route_led", 2048, nullptr, 1, &routeLedTaskHandle);
  }
}

bool readExact(WiFiClient &client, uint8_t *buffer, size_t len) {
  size_t readTotal = 0;
  uint32_t lastProgress = millis();
  while (readTotal < len) {
    const int availableBytes = client.available();
    if (availableBytes > 0) {
      const int readNow = client.read(buffer + readTotal, len - readTotal);
      if (readNow <= 0) {
        return false;
      }
      readTotal += static_cast<size_t>(readNow);
      lastProgress = millis();
      continue;
    }
    if (!client.connected()) {
      return false;
    }
    if (millis() - lastProgress > socketTimeoutMs) {
      return false;
    }
    delay(1);
  }
  return true;
}

bool writeAll(WiFiClient &client, const uint8_t *data, size_t len) {
  size_t writtenTotal = 0;
  while (writtenTotal < len) {
    const size_t writtenNow =
        client.write(data + writtenTotal, len - writtenTotal);
    if (writtenNow == 0) {
      return false;
    }
    writtenTotal += writtenNow;
  }
  return true;
}

bool writeFileFully(File &file, const uint8_t *data, size_t len) {
  size_t writtenTotal = 0;
  uint8_t zeroWriteRetries = 0;
  while (writtenTotal < len) {
    const size_t writtenNow = file.write(data + writtenTotal, len - writtenTotal);
    if (writtenNow == 0) {
      ++zeroWriteRetries;
      if (zeroWriteRetries >= 4U) {
        return false;
      }
      delay(1);
      yield();
      continue;
    }
    writtenTotal += writtenNow;
    zeroWriteRetries = 0;
  }
  return true;
}

bool readHttpLine(WiFiClient &client, String &line) {
  line = "";
  uint32_t lastProgress = millis();
  while (true) {
    const int availableBytes = client.available();
    if (availableBytes > 0) {
      const int value = client.read();
      if (value < 0) {
        return false;
      }
      lastProgress = millis();
      const char c = static_cast<char>(value);
      if (c == '\r') {
        continue;
      }
      if (c == '\n') {
        return true;
      }
      if (line.length() > 1536) {
        return false;
      }
      line += c;
      continue;
    }
    if (!client.connected()) {
      return false;
    }
    if (millis() - lastProgress > socketTimeoutMs) {
      return false;
    }
    delay(1);
  }
}

void sendHttpText(WiFiClient &client, int statusCode, const char *statusText,
                  const String &body) {
  client.print("HTTP/1.1 ");
  client.print(statusCode);
  client.print(" ");
  client.print(statusText);
  client.print("\r\nContent-Type: text/plain\r\nAccess-Control-Allow-Origin: "
               "*\r\nConnection: close\r\nContent-Length: ");
  client.print(body.length());
  client.print("\r\n\r\n");
  writeAll(client, reinterpret_cast<const uint8_t *>(body.c_str()),
           body.length());
}

void sendStatus(WiFiClient &client, int statusCode) {
  switch (statusCode) {
  case 400:
    sendHttpText(client, 400, "Bad Request", "Bad request\n");
    break;
  case 404:
    sendHttpText(client, 404, "Not Found", "Not found\n");
    break;
  case 507:
    sendHttpText(client, 507, "Insufficient Storage", "Not enough storage\n");
    break;
  default:
    sendHttpText(client, 500, "Internal Server Error", "Operation failed\n");
    break;
  }
}

void sendHttpBinaryHeader(WiFiClient &client, uint32_t contentLength) {
  client.print("HTTP/1.1 200 OK\r\nContent-Type: "
               "application/octet-stream\r\nAccess-Control-Allow-Origin: "
               "*\r\nConnection: close\r\nContent-Length: ");
  client.print(contentLength);
  client.print("\r\n\r\n");
}

bool parseRequestLine(const String &line, String &method, String &path) {
  const int firstSpace = line.indexOf(' ');
  if (firstSpace < 1) {
    return false;
  }
  const int secondSpace = line.indexOf(' ', firstSpace + 1);
  if (secondSpace < 0) {
    return false;
  }
  method = line.substring(0, firstSpace);
  path = line.substring(firstSpace + 1, secondSpace);
  return !method.isEmpty() && !path.isEmpty();
}

bool parseContentLength(const String &headerLine, uint32_t &contentLength) {
  String lower = headerLine;
  lower.toLowerCase();
  if (!lower.startsWith("content-length:")) {
    return false;
  }
  const int colonIndex = headerLine.indexOf(':');
  if (colonIndex < 0) {
    return false;
  }
  String value = headerLine.substring(colonIndex + 1);
  value.trim();
  if (value.isEmpty()) {
    return false;
  }
  char *endPtr = nullptr;
  const unsigned long parsed = strtoul(value.c_str(), &endPtr, 10);
  if (endPtr == nullptr || *endPtr != '\0') {
    return false;
  }
  contentLength = static_cast<uint32_t>(parsed);
  return true;
}

bool headerContainsValue(const String &headerLine, const char *headerName,
                         const char *wantedValue) {
  String lower = headerLine;
  lower.toLowerCase();
  String name = headerName;
  name.toLowerCase();
  String value = wantedValue;
  value.toLowerCase();
  if (!lower.startsWith(name)) {
    return false;
  }
  return lower.indexOf(value) >= 0;
}

bool isValidFilename(const String &filename) {
  if (filename.isEmpty() || filename.length() > maxFilenameLen) {
    return false;
  }
  for (size_t i = 0; i < filename.length(); ++i) {
    const char c = filename[i];
    if (!(isalnum(static_cast<unsigned char>(c)) || c == '.' || c == '_' ||
          c == '-')) {
      return false;
    }
  }
  return true;
}

bool pathToFilesystemPath(const String &requestPath, String &filesystemPath) {
  if (!requestPath.startsWith(filesPrefix)) {
    return false;
  }

  String filename = requestPath.substring(strlen(filesPrefix));
  const int queryIndex = filename.indexOf('?');
  if (queryIndex >= 0) {
    filename = filename.substring(0, queryIndex);
  }

  if (!isValidFilename(filename)) {
    return false;
  }

  filesystemPath = "/";
  filesystemPath += filename;
  return true;
}

String stripQueryString(const String &path) {
  const int queryIndex = path.indexOf('?');
  if (queryIndex < 0) {
    return path;
  }
  return path.substring(0, queryIndex);
}

bool isHexDigit(char c) {
  return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
         (c >= 'A' && c <= 'F');
}

uint8_t hexToNibble(char c) {
  if (c >= '0' && c <= '9') {
    return static_cast<uint8_t>(c - '0');
  }
  if (c >= 'a' && c <= 'f') {
    return static_cast<uint8_t>(10 + c - 'a');
  }
  return static_cast<uint8_t>(10 + c - 'A');
}

String urlDecode(const String &input) {
  String out;
  out.reserve(input.length());
  for (size_t i = 0; i < input.length(); ++i) {
    const char c = input[i];
    if (c == '+') {
      out += ' ';
      continue;
    }
    if (c == '%' && i + 2 < input.length() && isHexDigit(input[i + 1]) &&
        isHexDigit(input[i + 2])) {
      const uint8_t value =
          static_cast<uint8_t>((hexToNibble(input[i + 1]) << 4) |
                               hexToNibble(input[i + 2]));
      out += static_cast<char>(value);
      i += 2;
      continue;
    }
    out += c;
  }
  return out;
}

bool getEncodedParam(const String &encoded, const char *key, String &value) {
  value = "";
  int pos = 0;
  while (pos <= encoded.length()) {
    int ampIndex = encoded.indexOf('&', pos);
    if (ampIndex < 0) {
      ampIndex = encoded.length();
    }

    const String pair = encoded.substring(pos, ampIndex);
    const int equalIndex = pair.indexOf('=');
    if (equalIndex > 0) {
      const String pairKey = urlDecode(pair.substring(0, equalIndex));
      if (pairKey == key) {
        value = urlDecode(pair.substring(equalIndex + 1));
        return true;
      }
    }

    if (ampIndex >= encoded.length()) {
      break;
    }
    pos = ampIndex + 1;
  }
  return false;
}

bool getQueryParam(const String &path, const char *key, String &value) {
  value = "";
  const int queryIndex = path.indexOf('?');
  if (queryIndex < 0) {
    return false;
  }
  return getEncodedParam(path.substring(queryIndex + 1), key, value);
}

bool parseUint32(const String &text, uint32_t &value) {
  if (text.isEmpty()) {
    return false;
  }
  char *endPtr = nullptr;
  const unsigned long parsed = strtoul(text.c_str(), &endPtr, 10);
  if (endPtr == nullptr || *endPtr != '\0') {
    return false;
  }
  value = static_cast<uint32_t>(parsed);
  return true;
}

bool parseInt32(const String &text, int32_t &value) {
  if (text.isEmpty()) {
    return false;
  }
  char *endPtr = nullptr;
  const long parsed = strtol(text.c_str(), &endPtr, 10);
  if (endPtr == nullptr || *endPtr != '\0') {
    return false;
  }
  value = static_cast<int32_t>(parsed);
  return true;
}

bool parseFloat(const String &text, float &value) {
  if (text.isEmpty()) {
    return false;
  }
  char *endPtr = nullptr;
  const float parsed = strtof(text.c_str(), &endPtr);
  if (endPtr == nullptr || *endPtr != '\0') {
    return false;
  }
  value = parsed;
  return true;
}

bool readRequestBody(WiFiClient &client, uint32_t contentLength, String &body) {
  body = "";
  if (contentLength == 0) {
    return true;
  }
  if (contentLength > 65535U) {
    return false;
  }
  body.reserve(contentLength);
  uint8_t buffer[chunkSize];
  uint32_t received = 0;
  while (received < contentLength) {
    const uint32_t chunkNow =
        min(static_cast<uint32_t>(chunkSize), contentLength - received);
    if (!readExact(client, buffer, chunkNow)) {
      return false;
    }
    for (uint32_t i = 0; i < chunkNow; ++i) {
      body += static_cast<char>(buffer[i]);
    }
    received += chunkNow;
  }
  return true;
}

void handleWatermarkEncodeRoute(WiFiClient &client, const String &path,
                                const String *encodedBody) {
  String bits;
  String seedText;
  uint32_t seed = 0;
  const bool hasBits = encodedBody ? getEncodedParam(*encodedBody, "bits", bits)
                                   : getQueryParam(path, "bits", bits);
  const bool hasSeed =
      encodedBody ? getEncodedParam(*encodedBody, "seed", seedText)
                  : getQueryParam(path, "seed", seedText);
  if (!hasBits || !hasSeed || !parseUint32(seedText, seed)) {
    sendStatus(client, 400);
    return;
  }

  String parityBits;
  WatermarkCodeStats stats{};
  String error;
  if (!watermarkEncodeBits(bits, seed, parityBits, stats, error)) {
    logError("WM_ENCODE", error);
    sendStatus(client, 400);
    return;
  }

  String body;
  body.reserve(parityBits.length() + 32);
  body += "OK\npbit_count=";
  body += String(parityBits.length());
  body += "\npbits=";
  body += parityBits;
  body += "\n";
  Serial.print("WM encode rows=");
  Serial.print(stats.rows);
  Serial.print(" watermark_bits=");
  Serial.print(stats.watermarkBits);
  Serial.print(" parity_bits=");
  Serial.println(stats.parityBits);
  sendHttpText(client, 200, "OK", body);
}

void handleWatermarkEmbedRoute(WiFiClient &client, const String &path,
                               const String *encodedBody) {
  String inputName;
  String outputName;
  String parityBits;
  const bool hasInput =
      encodedBody ? getEncodedParam(*encodedBody, "file", inputName)
                  : getQueryParam(path, "file", inputName);
  const bool hasParity =
      encodedBody ? getEncodedParam(*encodedBody, "parity", parityBits)
                  : getQueryParam(path, "parity", parityBits);
  if (!hasInput || !isValidFilename(inputName) || !hasParity) {
    sendStatus(client, 400);
    return;
  }

  const bool hasOut = encodedBody ? getEncodedParam(*encodedBody, "out", outputName)
                                  : getQueryParam(path, "out", outputName);
  if (!hasOut) {
    outputName = inputName + ".wm.dct";
  }
  if (!isValidFilename(outputName)) {
    sendStatus(client, 400);
    return;
  }

  float alpha = 2.0f;
  int32_t thresholdT = 80;
  int32_t h = 12;
  String value;
  if ((encodedBody ? getEncodedParam(*encodedBody, "alpha", value)
                   : getQueryParam(path, "alpha", value)) &&
      !parseFloat(value, alpha)) {
    sendStatus(client, 400);
    return;
  }
  if ((encodedBody ? getEncodedParam(*encodedBody, "T", value)
                   : getQueryParam(path, "T", value)) &&
      !parseInt32(value, thresholdT)) {
    sendStatus(client, 400);
    return;
  }
  if ((encodedBody ? getEncodedParam(*encodedBody, "h", value)
                   : getQueryParam(path, "h", value)) &&
      !parseInt32(value, h)) {
    sendStatus(client, 400);
    return;
  }

  WatermarkImageStats stats{};
  String error;
  if (!watermarkEmbedParityInDctFile("/" + inputName, "/" + outputName,
                                     parityBits, alpha, thresholdT, h, stats,
                                     error)) {
    logError("WM_EMBED", error);
    if (error == "input file not found") {
      sendStatus(client, 404);
      return;
    }
    if (error.indexOf("insufficient free space") >= 0) {
      sendStatus(client, 507);
      return;
    }
    sendStatus(client, 400);
    return;
  }

  String body;
  body.reserve(parityBits.length() + 32);
  body += "OK\npbit_count=";
  body += String(parityBits.length());
  body += "\npbits=";
  body += parityBits;
  body += "\n";
  Serial.print("WM embed input=");
  Serial.print(inputName);
  Serial.print(" output=");
  Serial.print(outputName);
  Serial.print(" size=");
  Serial.print(stats.width);
  Serial.print("x");
  Serial.print(stats.height);
  Serial.print(" blocks=");
  Serial.print(stats.blocksX);
  Serial.print("x");
  Serial.print(stats.blocksY);
  Serial.print(" embedded_bits=");
  Serial.println(stats.bitCount);
  sendHttpText(client, 200, "OK", body);
}

void handleWatermarkExtractRoute(WiFiClient &client, const String &path) {
  String inputName;
  String watermarkBitCountText;
  uint32_t watermarkBitCount = 0;
  if (!getQueryParam(path, "file", inputName) || !isValidFilename(inputName) ||
      !getQueryParam(path, "bits", watermarkBitCountText) ||
      !parseUint32(watermarkBitCountText, watermarkBitCount) ||
      watermarkBitCount == 0) {
    sendStatus(client, 400);
    return;
  }

  const uint32_t rows = watermarkRowsForBitCount(watermarkBitCount);
  const uint32_t parityBitCount =
      watermarkParityBitsForWatermarkBits(watermarkBitCount);
  String parityBits;
  WatermarkImageStats stats{};
  String error;
  if (!watermarkExtractParityFromDctFile("/" + inputName, parityBitCount,
                                         parityBits, stats, error)) {
    logError("WM_EXTRACT", error);
    if (error == "input file not found") {
      sendStatus(client, 404);
      return;
    }
    sendStatus(client, 400);
    return;
  }

  String body;
  body.reserve(parityBits.length() + 32);
  body += "OK\npbit_count=";
  body += String(parityBits.length());
  body += "\npbits=";
  body += parityBits;
  body += "\n";
  Serial.print("WM extract input=");
  Serial.print(inputName);
  Serial.print(" rows=");
  Serial.print(rows);
  Serial.print(" parity_bits=");
  Serial.print(parityBits.length());
  Serial.print(" size=");
  Serial.print(stats.width);
  Serial.print("x");
  Serial.print(stats.height);
  Serial.print(" blocks=");
  Serial.print(stats.blocksX);
  Serial.print("x");
  Serial.println(stats.blocksY);
  sendHttpText(client, 200, "OK", body);
}

void handleWatermarkDecodeRoute(WiFiClient &client, const String &path,
                                const String *encodedBody) {
  String parityBits;
  String watermarkBitCountText;
  String seedText;
  uint32_t watermarkBitCount = 0;
  uint32_t seed = 0;
  const bool hasParity = encodedBody
                             ? getEncodedParam(*encodedBody, "parity", parityBits)
                             : getQueryParam(path, "parity", parityBits);
  const bool hasBits =
      encodedBody ? getEncodedParam(*encodedBody, "bits", watermarkBitCountText)
                  : getQueryParam(path, "bits", watermarkBitCountText);
  const bool hasSeed =
      encodedBody ? getEncodedParam(*encodedBody, "seed", seedText)
                  : getQueryParam(path, "seed", seedText);
  if (!hasParity || !hasBits || !hasSeed ||
      !parseUint32(watermarkBitCountText, watermarkBitCount) ||
      !parseUint32(seedText, seed)) {
    sendStatus(client, 400);
    return;
  }

  String decodedBits;
  WatermarkCodeStats stats{};
  String error;
  if (!watermarkDecodeBits(parityBits, watermarkBitCount, seed, decodedBits,
                           stats, error)) {
    logError("WM_DECODE", error);
    sendStatus(client, 400);
    return;
  }

  String body;
  body.reserve(decodedBits.length() + 32);
  body += "OK\nbit_count=";
  body += String(decodedBits.length());
  body += "\nbits=";
  body += decodedBits;
  body += "\n";
  Serial.print("WM decode rows=");
  Serial.print(stats.rows);
  Serial.print(" watermark_bits=");
  Serial.print(stats.watermarkBits);
  Serial.print(" parity_bits=");
  Serial.println(stats.parityBits);
  sendHttpText(client, 200, "OK", body);
}

void handleGetFile(WiFiClient &client, const String &filesystemPath) {
  if (!SPIFFS.exists(filesystemPath)) {
    logError("GET", "requested missing file " + filesystemPath);
    sendStatus(client, 404);
    return;
  }

  File file = SPIFFS.open(filesystemPath, FILE_READ);
  if (!file) {
    logError("GET", "failed to open file " + filesystemPath);
    sendStatus(client, 500);
    return;
  }

  sendHttpBinaryHeader(client, file.size());

  uint8_t buffer[chunkSize];
  while (true) {
    const size_t readNow = file.read(buffer, sizeof(buffer));
    if (readNow == 0) {
      break;
    }
    if (!writeAll(client, buffer, readNow)) {
      logError("GET", "socket write failed while sending " + filesystemPath);
      file.close();
      return;
    }
  }
  file.close();
}

void handlePutFile(WiFiClient &client, const String &filesystemPath,
                   uint32_t contentLength) {
  const uint32_t freeBytes = SPIFFS.totalBytes() - SPIFFS.usedBytes();
  if (contentLength > freeBytes) {
    logError("PUT", "insufficient free space for " + filesystemPath + " need=" +
                        String(contentLength) + " free=" + String(freeBytes));
    sendStatus(client, 507);
    return;
  }

  File file = SPIFFS.open(filesystemPath, FILE_WRITE);
  if (!file) {
    logError("PUT", "failed to open file for writing " + filesystemPath);
    sendStatus(client, 500);
    return;
  }

  uint8_t buffer[chunkSize];
  uint32_t received = 0;
  while (received < contentLength) {
    const uint32_t chunkNow =
        min(static_cast<uint32_t>(::chunkSize), contentLength - received);
    if (!readExact(client, buffer, chunkNow)) {
      logError("PUT", "timed out reading body for " + filesystemPath +
                          " at byte " + String(received));
      file.close();
      SPIFFS.remove(filesystemPath);
      sendStatus(client, 500);
      return;
    }
    if (!writeFileFully(file, buffer, chunkNow)) {
      logError("PUT", "write failed for " + filesystemPath + " at byte " +
                          String(received));
      file.close();
      SPIFFS.remove(filesystemPath);
      sendStatus(client, 500);
      return;
    }
    received += chunkNow;
  }
  file.close();

  sendHttpText(client, 200, "OK", "OK\nsize=" + String(contentLength) + "\n");
  Serial.print("Stored file: ");
  Serial.print(filesystemPath);
  Serial.print(" bytes=");
  Serial.print(contentLength);
  Serial.print(", SPIFFS: ");
  Serial.print(SPIFFS.usedBytes());
  Serial.print("/");
  Serial.println(SPIFFS.totalBytes());
}

void handleListFiles(WiFiClient &client) {
  File root = SPIFFS.open("/");
  if (!root || !root.isDirectory()) {
    logError("LIST", "failed to open root directory");
    sendStatus(client, 500);
    return;
  }

  String body;
  File file = root.openNextFile();
  while (file) {
    if (!file.isDirectory()) {
      String name = file.name();
      if (name.startsWith("/")) {
        name = name.substring(1);
      }
      body += name;
      body += " ";
      body += String(file.size());
      body += " bytes\n";
    }
    file = root.openNextFile();
  }
  root.close();

  if (body.isEmpty()) {
    body = "No files\n";
  }
  body += "free=";
  body += String(SPIFFS.totalBytes() - SPIFFS.usedBytes());
  body += "\n";
  sendHttpText(client, 200, "OK", body);
}

void handleTransformRoute(WiFiClient &client, const char *label,
                          const String &path, const String &defaultSuffix,
                          bool (*transform)(const String &, const String &,
                                            DctProcessStats &, String &)) {
  String inputName;
  if (!getQueryParam(path, "file", inputName) || !isValidFilename(inputName)) {
    logError(label, "missing or invalid file query param");
    sendStatus(client, 400);
    return;
  }

  String outputName;
  if (!getQueryParam(path, "out", outputName)) {
    outputName = inputName + defaultSuffix;
  }
  if (!isValidFilename(outputName)) {
    logError(label, "invalid output filename: " + outputName);
    sendStatus(client, 400);
    return;
  }

  const String inputPath = "/" + inputName;
  const String outputPath = "/" + outputName;
  DctProcessStats stats{};
  String error;
  if (!transform(inputPath, outputPath, stats, error)) {
    logError(label, error + " input=" + inputPath + " output=" + outputPath);
    if (error == "input file not found") {
      sendStatus(client, 404);
      return;
    }
    if (error.indexOf("insufficient free space") >= 0) {
      sendStatus(client, 507);
      return;
    }
    sendStatus(client, 400);
    return;
  }

  String body;
  body.reserve(32);
  body += "OK\nsize=";
  body += String(stats.outputBytes);
  body += "\n";
  Serial.print(label);
  Serial.print(" input=");
  Serial.print(inputName);
  Serial.print(" output=");
  Serial.print(outputName);
  Serial.print(" size=");
  Serial.print(stats.width);
  Serial.print("x");
  Serial.print(stats.height);
  Serial.print(" blocks=");
  Serial.print(stats.blocksX);
  Serial.print("x");
  Serial.print(stats.blocksY);
  Serial.print(" output_bytes=");
  Serial.println(stats.outputBytes);
  sendHttpText(client, 200, "OK", body);
}

void handleClient(WiFiClient &client) {
  String requestLine;
  if (!readHttpLine(client, requestLine) || requestLine.isEmpty()) {
    logError("HTTP", "failed to read request line");
    sendStatus(client, 400);
    return;
  }

  String method;
  String path;
  if (!parseRequestLine(requestLine, method, path)) {
    logError("HTTP", "invalid request line: " + requestLine);
    sendStatus(client, 400);
    return;
  }

  uint32_t contentLength = 0;
  bool hasContentLength = false;
  bool expectContinue = false;
  bool chunkedTransfer = false;
  String headerLine;
  while (readHttpLine(client, headerLine)) {
    if (headerLine.isEmpty()) {
      break;
    }
    uint32_t parsedLength = 0;
    if (parseContentLength(headerLine, parsedLength)) {
      hasContentLength = true;
      contentLength = parsedLength;
    }
    if (headerContainsValue(headerLine, "expect:", "100-continue")) {
      expectContinue = true;
    }
    if (headerContainsValue(headerLine, "transfer-encoding:", "chunked")) {
      chunkedTransfer = true;
    }
  }

  const String canonicalPath = stripQueryString(path);
  String filesystemPath;
  const bool hasFilenamePath = pathToFilesystemPath(path, filesystemPath);
  RouteLedScope routeLedScope(
      classifyRouteKind(method, canonicalPath, hasFilenamePath));

  if (method == "OPTIONS") {
    client.print("HTTP/1.1 204 No Content\r\nAccess-Control-Allow-Origin: "
                 "*\r\nAccess-Control-Allow-Methods: GET, PUT, "
                 "POST, "
                 "OPTIONS\r\nAccess-Control-Allow-Headers: Content-Type, "
                 "Content-Length\r\nConnection: close\r\n\r\n");
    return;
  }

  if (method == "GET" && canonicalPath == "/files") {
    handleListFiles(client);
    return;
  }

  if (method == "GET" && canonicalPath == "/dct") {
    handleTransformRoute(client, "DCT", path, ".dct", dctProcessPgmFile);
    return;
  }

  if (method == "GET" && canonicalPath == "/idct") {
    handleTransformRoute(client, "IDCT", path, ".pgm", idctProcessDctFile);
    return;
  }

  if (method == "GET" && canonicalPath == "/wm_encode") {
    handleWatermarkEncodeRoute(client, path, nullptr);
    return;
  }

  if (method == "GET" && canonicalPath == "/wm_embed") {
    handleWatermarkEmbedRoute(client, path, nullptr);
    return;
  }

  if (method == "GET" && canonicalPath == "/wm_extract") {
    handleWatermarkExtractRoute(client, path);
    return;
  }

  if (method == "GET" && canonicalPath == "/wm_decode") {
    handleWatermarkDecodeRoute(client, path, nullptr);
    return;
  }

  if (method == "POST" &&
      (canonicalPath == "/wm_encode" || canonicalPath == "/wm_embed" ||
       canonicalPath == "/wm_decode")) {
    if (chunkedTransfer) {
      sendStatus(client, 400);
      return;
    }
    if (!hasContentLength) {
      sendStatus(client, 400);
      return;
    }
    if (expectContinue) {
      static const uint8_t kContinue[] = "HTTP/1.1 100 Continue\r\n\r\n";
      if (!writeAll(client, kContinue, sizeof(kContinue) - 1)) {
        return;
      }
    }
    String encodedBody;
    if (!readRequestBody(client, contentLength, encodedBody)) {
      sendStatus(client, 400);
      return;
    }
    if (canonicalPath == "/wm_encode") {
      handleWatermarkEncodeRoute(client, path, &encodedBody);
    } else if (canonicalPath == "/wm_embed") {
      handleWatermarkEmbedRoute(client, path, &encodedBody);
    } else {
      handleWatermarkDecodeRoute(client, path, &encodedBody);
    }
    return;
  }

  if (method == "GET" && hasFilenamePath) {
    handleGetFile(client, filesystemPath);
    return;
  }
  if (method == "PUT" && hasFilenamePath) {
    if (chunkedTransfer) {
      logError("PUT", "chunked transfer not supported for " + path);
      sendStatus(client, 400);
      return;
    }
    if (!hasContentLength) {
      logError("PUT", "missing content-length for " + path);
      sendStatus(client, 400);
      return;
    }
    if (expectContinue) {
      static const uint8_t kContinue[] = "HTTP/1.1 100 Continue\r\n\r\n";
      if (!writeAll(client, kContinue, sizeof(kContinue) - 1)) {
        logError("PUT", "failed to send 100-continue");
        return;
      }
    }
    handlePutFile(client, filesystemPath, contentLength);
    return;
  }
  if (method == "GET" && canonicalPath == "/health") {
    sendHttpText(
        client, 200, "OK",
        "OK\nfree=" + String(SPIFFS.totalBytes() - SPIFFS.usedBytes()) + "\n");
    return;
  }
  if (method == "GET" && canonicalPath == "/format") {
    SPIFFS.format();
    sendHttpText(
        client, 200, "OK",
        "OK\nfree=" + String(SPIFFS.totalBytes() - SPIFFS.usedBytes()) + "\n");
    return;
  }
  if (method == "GET" && canonicalPath == "/remove") {
    String inputName;
    if (!getQueryParam(path, "file", inputName) ||
        !isValidFilename(inputName)) {
      logError("REMOVE", "missing or invalid file query param");
      sendStatus(client, 400);
      return;
    }
    const String inputPath = "/" + inputName;
    if (!SPIFFS.exists(inputPath)) {
      sendStatus(client, 404);
      return;
    }
    if (!SPIFFS.remove(inputPath)) {
      sendStatus(client, 500);
      return;
    }
    sendHttpText(
        client, 200, "OK",
        "OK\nfree=" + String(SPIFFS.totalBytes() - SPIFFS.usedBytes()) + "\n");
    return;
  }
  logError("HTTP", "route not found: " + method + " " + path);
  sendStatus(client, 404);
}
} // namespace

bool fileServerBegin(const char *ssid, const char *password) {
  ready = false;
  initRouteLed();

  if (!SPIFFS.begin(true)) {
    Serial.println("Failed to mount SPIFFS");
    return false;
  }

  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(ssid, password)) {
    Serial.println("Failed to start access point");
    return false;
  }

  server.begin();

  Serial.print("Network: ");
  Serial.print(ssid);
  Serial.print(", ");
  Serial.println(password);
  Serial.print("IP: ");
  Serial.print(WiFi.softAPIP());
  Serial.print(":");
  Serial.println(httpPort);
  Serial.print("SPIFFS: ");
  Serial.print(SPIFFS.usedBytes());
  Serial.print("/");
  Serial.println(SPIFFS.totalBytes());

  ready = true;
  return true;
}

void fileServerHandleClient() {
  if (!ready) {
    delay(1);
    return;
  }

  WiFiClient client = server.accept();
  if (!client) {
    delay(1);
    return;
  }
  handleClient(client);
  delay(2);
  client.stop();
}
