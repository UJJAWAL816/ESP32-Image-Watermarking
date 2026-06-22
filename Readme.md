# Imperceptible Image Watermarking for Tamper Detection (ESP32-C6 / ESP32)

An advanced, hardware-based implementation of a digital image and video watermarking system running on constrained embedded hardware. This project leverages the **2D Discrete Cosine Transform (2D-DCT)** for frequency-domain watermark embedding and **Reed-Solomon (RS) Error-Correcting Codes** to provide high resilience against cropping, compression, and tampering. 

The entire system operates in real-time on an **ESP32-C6** (or standard **ESP32**) and exposes an interactive, asynchronous Progressive Web App (PWA) interface for seamless image uploads, configuration, pipeline monitoring, and results verification.

---

## 🛠 System Architecture

The project splits digital signal processing (DSP) workflows across a high-performance web frontend (running in-browser) and a modular embedded C++ backend framework (running on the microcontroller).

              ┌────────────────────────────────────────┐
              │          Progressive Web App           │
              │   (HTML5 / Canvas / JavaScript PWA)    │
              └───────────────────┬────────────────────┘
                                  │
                     HTTP POST / PUT (via Wi-Fi)
                                  │
                                  ▼
              ┌────────────────────────────────────────┐
              │          ESP32 Web Server              │
              │       (FileServer Architecture)        │
              └───────────────────┬────────────────────┘
                                  │
                     Local SPIFFS File Operations
                                  │
                                  ▼
              ┌────────────────────────────────────────┐
              │          DctHandler Module             │
              │    (Forward 8x8 DCT / Inverse DCT)     │
              └───────────────────┬────────────────────┘
                                  │
                     Coefficient Manipulation
                                  │
                                  ▼
              ┌────────────────────────────────────────┐
              │        WatermarkCoding Module          │
              │   (Chaotic Map Sync + Reed-Solomon)    │
              └────────────────────────────────────────┘

### Core Hardware & Software Modules
* **`Main` (`src/main.cpp`)**: Coordinates system initialization, configures the ESP32 Wi-Fi Access Point/Station, provisions the local SPIFFS file system allocation, and hooks up routing tables.
* **`DctHandler` (`src/DctHandler.cpp`)**: Handles execution of forward and inverse 2D-DCT transforms on non-overlapping $8 \times 8$ pixel matrices. Operates down to individual block frequencies to execute coefficient-level embedding.
* **`WatermarkCoding` (`src/WatermarkCoding.cpp`)**: Governs information matrix compilation. Generates security profiles using a chaotic map equation ($x_{n+1} = \mu x_n(1 - x_n)$), updates parity matrices through Reed-Solomon block codes, and processes string-to-bit conversion layers.
* **`FileServer` (`src/FileServer.cpp`)**: Asynchronous communications bridge routing incoming frame structures, reading metadata blocks, and orchestrating server pipeline triggers.
* **`Interface` (`data/interface.html`)**: Complete responsive UI built on dark mode design semantics. Leverages native WebCodecs and canvas manipulation to support video/frame preprocessing and download pipelines directly inside mobile and desktop web browsers.

---

## Directory Setup

Organize your files exactly as follows before running your deployment scripts:

```text
.
├── include/
│   ├── DctHandler.h
│   ├── FileServer.h
│   └── WatermarkCoding.h
├── src/
│   ├── main.cpp
│   ├── DctHandler.cpp
│   ├── WatermarkCoding.cpp
│   └── FileServer.cpp
├── data/
│   ├── interface.html
│   ├── manifest.json
│   ├── favicon.ico
│   ├── apple-touch-icon.png
│   └── icon-192.png
├── .gitignore
├── partitions.csv
└── platformio.ini
```

---

## Deployment & Build Pipeline

This project is built on the **PlatformIO** ecosystem and uses a custom partition layout with an integrated **1.92 MB SPIFFS** filesystem for dynamic data storage.

### 1. Compile Configuration (`platformio.ini`)

The project supports two build environments:

#### **ESP32_C6_env**

* Optimized for the **ESP32-C6 RISC-V** architecture.
* Native USB CDC support enabled for debugging and monitoring.

#### **esp32dev**

* Compatible with legacy **ESP32 Xtensa dual-core** development boards.
* Suitable for testing and backward compatibility.

### 2. Build and Upload Tasks

Open a terminal in the project root directory and run the following commands:

```bash
# Compile the firmware
pio run

# Upload firmware to the connected board
pio run --target upload

# Upload web assets to SPIFFS
pio run --target uploadfs

# Open the serial monitor
pio run --target monitor


---

## Verification & Usage Pipeline

### **1. Connect to the Device**

Power on the ESP32 board and connect to the Wi-Fi Access Point created by the device.

### **2. Open the Web Interface**

Open a browser and navigate to:

```text
http://192.168.4.1
```

The dashboard interface will load automatically.

### **3. Embed Watermarks**

* Upload source images (`.png`, `.jpg`, `.pgm`).
* Enter custom text or enable the Timestamp Engine.
* Configure the Seed Key.
* Execute the embedding pipeline.

### **4. Extract & Verify**

* Upload a processed or watermarked image.
* Use the same extraction parameters and Seed Key.
* Run extraction and review the recovered data and verification metrics.

---

## Practical Applications

### CCTV Tamper Detection

Embed timestamps, frame signatures, and device identifiers directly into captured images to detect unauthorized modifications.

### Digital Evidence Verification

Maintain integrity and authenticity of forensic image assets during storage and transmission.

### Embedded Image Rights Management

Attach ownership and authentication metadata directly within images generated by low-power embedded systems.


