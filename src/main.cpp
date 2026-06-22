#include <Arduino.h>

#include "FileServer.h"

namespace {
constexpr char ssid[] = "ESP32";
constexpr char password[] = "12345678";
} // namespace

void setup() {
  Serial.begin(115200);
  delay(300);
  fileServerBegin(ssid, password);
}

void loop() { fileServerHandleClient(); }
