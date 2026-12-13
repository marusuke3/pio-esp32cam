#include <Arduino.h>
#include "esp_camera.h"
#include <WiFi.h>
#include <SPI.h>
#include <Wire.h>
#include <string.h>
#include <WiFiManager.h>
#include <DNSServer.h>
DNSServer dns;

#define CAMERA_MODEL_AI_THINKER // Has PSRAM
#include "camera_pins.h"

void startCameraServer();

const char* ssid = "HG8045-619E-bg";
const char* password = "mach2525Aloha-";



// // ===== IWRL6432 Packet Parser =====
// Magic Word for synchronization
#define MAGIC_WORD_0 0x0102
#define MAGIC_WORD_1 0x0304
#define MAGIC_WORD_2 0x0506
#define MAGIC_WORD_3 0x0708

// TLV Type definitions
#define MMWDEMO_OUTPUT_MSG_DETECTED_POINTS 301
#define MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MAJOR 302
#define MMWDEMO_OUTPUT_EXT_MSG_STATS 306

// Frame Header Structure (40 bytes)
typedef struct {
  uint16_t magicWord[4];
  uint32_t version;
  uint32_t totalPacketLen;
  uint32_t platform;
  uint32_t frameNumber;
  uint32_t timeCpuCycles;
  uint32_t numDetectedObj;
  uint32_t numTLVs;
  uint32_t subFrameNumber;
} FrameHeader_t;

// Point Cloud Structure (floating point format)
typedef struct {
  float x;
  float y;
  float z;
  float velocity;
  float snr;    // 1LSB = 0.1 dB
  float noise;  // 1LSB = 0.1 dB
} PointCloudCartesian_t;

// TLV Header (8 bytes)
typedef struct {
  uint32_t type;
  uint32_t length;
} TLVHeader_t;


// Helper function to read uint16_t (Little Endian)
uint16_t readUint16LE(const uint8_t* data, int offset) {
  return (uint16_t)data[offset] | ((uint16_t)data[offset + 1] << 8);
}
// Helper function to read int16_t (Little Endian)
int16_t readInt16LE(const uint8_t* data, int offset) {
  return (int16_t)data[offset] | ((int16_t)data[offset + 1] << 8);
}
// Helper function to read uint32_t (Little Endian)
uint32_t readUint32LE(const uint8_t* data, int offset) {
  return (uint32_t)data[offset] |
         ((uint32_t)data[offset + 1] << 8) |
         ((uint32_t)data[offset + 2] << 16) |
         ((uint32_t)data[offset + 3] << 24);
}
// Helper function to read float (Little Endian)
float readFloatLE(const uint8_t* data, int offset) {
  uint32_t intVal = readUint32LE(data, offset);
  float result;
  memcpy(&result, &intVal, sizeof(float));
  return result;
}


// Parse Frame Header
bool parseFrameHeader(const uint8_t* buffer, FrameHeader_t* header) {
  // Verify Magic Word
  if (readUint16LE(buffer, 0) != MAGIC_WORD_0 ||
      readUint16LE(buffer, 2) != MAGIC_WORD_1 ||
      readUint16LE(buffer, 4) != MAGIC_WORD_2 ||
      readUint16LE(buffer, 6) != MAGIC_WORD_3) {
    return false;
  }

  header->magicWord[0] = readUint16LE(buffer, 0);
  header->magicWord[1] = readUint16LE(buffer, 2);
  header->magicWord[2] = readUint16LE(buffer, 4);
  header->magicWord[3] = readUint16LE(buffer, 6);
  header->version = readUint32LE(buffer, 8);
  header->totalPacketLen = readUint32LE(buffer, 12);
  header->platform = readUint32LE(buffer, 16);
  header->frameNumber = readUint32LE(buffer, 20);
  header->timeCpuCycles = readUint32LE(buffer, 24);
  header->numDetectedObj = readUint32LE(buffer, 28);
  header->numTLVs = readUint32LE(buffer, 32);
  header->subFrameNumber = readUint32LE(buffer, 36);

  return true;
}


// Print Frame Header Info
void printFrameHeader(const FrameHeader_t* header) {
  Serial.println("\n=== Frame Header ===");
  Serial.print("Version: 0x");
  Serial.println(header->version, HEX);
  Serial.print("Total Packet Length: ");
  Serial.println(header->totalPacketLen);
  Serial.print("Frame Number: ");
  Serial.println(header->frameNumber);
  Serial.print("Detected Objects: ");
  Serial.println(header->numDetectedObj);
  Serial.print("Number of TLVs: ");
  Serial.println(header->numTLVs);
}

float Rmax=0.0f;
// Parse and display point clouds
void parsePointClouds(const uint8_t* buffer, int offset, uint16_t numPoints) {
  Serial.println("\n=== Detected Points ===");
  float xyzunit = readFloatLE(buffer, offset);
  float dopunit = readFloatLE(buffer, offset+4);
  float snrunit = readFloatLE(buffer, offset+8);
  float noiseunit = readFloatLE(buffer, offset+12); 
  Serial.printf("XYZ Unit: %f\n", xyzunit);  // Example of reading a float value (if needed)
  Serial.printf("Dop Unit: %f\n", dopunit);  // Example of reading a float value (if needed)
  Serial.printf("SNR Unit: %f\n", snrunit);  // Example of reading a float value (if needed)
  Serial.printf("Noise Unit: %f\n", noiseunit);  // Example of reading a float value (if needed)
  Serial.printf("Det num(major motion): %d\n", readUint16LE(buffer, offset+16));  // Example of reading a float value (if needed)
  Serial.printf("Det num(minor motion): %d\n", readUint16LE(buffer, offset+18));  // Example of reading a float value (if needed)

  offset += 20;
  PointCloudCartesian_t point;
  for (uint16_t i = 0; i < numPoints; i++) {
    point.x = readInt16LE(buffer, offset )*xyzunit;  // Convert to meters using unit
    point.y = readInt16LE(buffer, offset + 2)*xyzunit;
    point.z = readInt16LE(buffer, offset + 4)*xyzunit;
    point.velocity = readInt16LE(buffer, offset + 6)*dopunit;  // Convert to m/s using unit
    point.snr = (uint8_t)(buffer[offset + 8])*snrunit;  // Convert to actual SNR value using unit
    point.noise = (uint8_t)(buffer[offset + 9])*noiseunit;  // Convert to actual noise value using unit

    Serial.printf("Point %d: ", i);
    Serial.printf("X= %3.1f Y= %3.1f Z= %3.1f V= %3.1f SNR= %3.1f Noise= %3.1f\n", point.x, point.y, point.z, point.velocity, point.snr, point.noise);
    
    offset += 10; // 8 bytes for x,y,z,velocity + 2 bytes for SNR/Noise
  }
  Rmax=point.y;
}


// Main packet parser
void parsePacket(const uint8_t* buffer, int bufferLen) {
  if (bufferLen < 40) {
    Serial.println("Error: Buffer too small for frame header");
    return;
  }

  // Parse frame header
  FrameHeader_t header;
  if (!parseFrameHeader(buffer, &header)) {
    Serial.println("Error: Invalid magic word");
    return;
  }

  printFrameHeader(&header);

  // Parse TLVs
  int tlvOffset = 40; // After frame header
  for (uint32_t i = 0; i < header.numTLVs; i++) {
    if (tlvOffset + 8 > bufferLen) {
      Serial.println("Error: Not enough data for TLV header");
      break;
    }

    TLVHeader_t tlvHeader;
    tlvHeader.type = readUint32LE(buffer, tlvOffset);
    tlvHeader.length = readUint32LE(buffer, tlvOffset + 4);

    Serial.print("\nTLV ");
    Serial.print(i);
    Serial.print(": Type=");
    Serial.print(tlvHeader.type);
    Serial.print(" Length=");
    Serial.println(tlvHeader.length);

    int dataOffset = tlvOffset + 8;

    // Parse different TLV types
    switch (tlvHeader.type) {
      case MMWDEMO_OUTPUT_MSG_DETECTED_POINTS:
        parsePointClouds(buffer, dataOffset, header.numDetectedObj);
        break;

      case MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MAJOR:
        Serial.println("Range Profile TLV (Major Motion)");
        break;

      case MMWDEMO_OUTPUT_EXT_MSG_STATS:
        Serial.println("Statistics TLV");
        break;

      default:
        Serial.print("Unknown TLV Type: ");
        Serial.println(tlvHeader.type);
    }

    tlvOffset += 8 + tlvHeader.length;
  }
}


// Simple packet synchronization - look for magic word
int syncPos = 0;
bool findSyncWord(const uint8_t* buffer, int bufLen, int* syncPos) {
  for (int i = 0; i < bufLen - 7; i++) {
    uint16_t w0 = readUint16LE(buffer, i);
    uint16_t w1 = readUint16LE(buffer, i + 2);
    uint16_t w2 = readUint16LE(buffer, i + 4);
    uint16_t w3 = readUint16LE(buffer, i + 6);

    if (w0 == MAGIC_WORD_0 && w1 == MAGIC_WORD_1 &&
        w2 == MAGIC_WORD_2 && w3 == MAGIC_WORD_3) {
      *syncPos = i;
      return true;
    }
  }
  return false;
}





void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();

  Serial1.setTimeout(10);
  Serial1.begin(115200, SERIAL_8N1, 13,-1); 
  Serial1.setTimeout(10);
  delay(200);

  // Reset Radar Sensor
  pinMode(14, OUTPUT); // NRST for Radar
  digitalWrite(14,LOW);
  delay(1000);
  digitalWrite(14,HIGH);
  delay(100);

  // Setup display
  Serial.println("\n===== Hardware Serial Initialized =====");
  Serial.println("Ready for IWRL sensor data");

  // WiFiManager wm;

  // wm.resetSettings();
  // ESP.restart();

  // bool ok = wm.autoConnect("ESP32CAM-Setup");  
  // if(!ok)
  // {
  //     ESP.restart();
  // }

  WiFi.mode(WIFI_AP);
  WiFi.softAP("ESP32CAM");
  dns.start(53, "*", WiFi.softAPIP());

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda= SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  
  // if PSRAM IC present, init with UXGA resolution and higher JPEG quality
  //                      for larger pre-allocated frame buffer.
  if(psramFound()){
    config.frame_size = FRAMESIZE_UXGA;
    config.jpeg_quality = 10;
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_SVGA;
    config.jpeg_quality = 12;
    config.fb_count = 1;
  }

#if defined(CAMERA_MODEL_ESP_EYE)
  pinMode(13, INPUT_PULLUP);
  pinMode(14, INPUT_PULLUP);
#endif

  // camera init
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x", err);
    return;
  }

  sensor_t * s = esp_camera_sensor_get();
  // initial sensors are flipped vertically and colors are a bit saturated
  if (s->id.PID == OV3660_PID) {
    s->set_vflip(s, 1); // flip it back
    s->set_brightness(s, 1); // up the brightness just a bit
    s->set_saturation(s, -2); // lower the saturation
  }
  // drop down frame size for higher initial frame rate
  s->set_framesize(s, FRAMESIZE_QVGA);

#if defined(CAMERA_MODEL_M5STACK_WIDE) || defined(CAMERA_MODEL_M5STACK_ESP32CAM)
  s->set_vflip(s, 1);
  s->set_hmirror(s, 1);
#endif

  // WiFi.begin(ssid, password);

  // while (WiFi.status() != WL_CONNECTED) {
  //   delay(500);
  //   Serial.print(".");
  // }
  // Serial.println("");
  // Serial.println("WiFi connected");


  startCameraServer();

  Serial.print("Camera Ready! Use 'http://");
  Serial.print(WiFi.localIP());
  Serial.println("' to connect");
}



// Receive buffer - minimal for hardware serial (ISR buffering more efficient)
uint8_t rxBuffer[1024];  // Reduced from 2048 - hardware serial ISR handles overflow better
int rxBufferLen = 0;
unsigned long lastRxTime = 0;

void loop() {
  dns.processNextRequest();
  // Read available data from hardware serial into buffer
  while (Serial1.available() > 0) {
    if (rxBufferLen < sizeof(rxBuffer)) {
      rxBuffer[rxBufferLen++] = (uint8_t)Serial1.read();
      lastRxTime = millis();
    }
  }

  // Find synchronization word
  if (findSyncWord(rxBuffer, rxBufferLen, &syncPos)) {
    // Check if we have at least the frame header
    if (rxBufferLen - syncPos >= 40) {
      
      // Try to parse the packet
      FrameHeader_t header;
      if (parseFrameHeader(&rxBuffer[syncPos], &header)) {
        
        // Check if total packet is complete
        if (header.totalPacketLen <= rxBufferLen - syncPos) {
          
          Serial.println("\n========================================");
          Serial.print("Packet received: ");
          Serial.print(header.totalPacketLen);
          Serial.println(" bytes");
          
          // Parse and display the packet
          parsePacket(&rxBuffer[syncPos], header.totalPacketLen);
          
         
          // Remove processed data from buffer
          if (syncPos + header.totalPacketLen < rxBufferLen) {
            memmove(rxBuffer, &rxBuffer[syncPos + header.totalPacketLen],
                    rxBufferLen - syncPos - header.totalPacketLen);
            rxBufferLen -= syncPos + header.totalPacketLen;
          } else {
            rxBufferLen = 0;
          }
        }
      } else {
        // Invalid packet - skip one byte and try again
        if (syncPos + 1 < rxBufferLen) {
          memmove(rxBuffer, &rxBuffer[syncPos + 1], rxBufferLen - syncPos - 1);
          rxBufferLen--;
        } else {
          rxBufferLen = 0;
        }
      }
    }
  } else {
    // No sync word found - clear buffer if it's too large
    if (rxBufferLen > 512) {
      Serial.print("Buffer cleared (");
      Serial.print(rxBufferLen);
      Serial.println(" bytes) - no sync word found");
      rxBufferLen = 0;
    }
  }

  yield();  // Allow other tasks to run
  
  // delay(10000);
}