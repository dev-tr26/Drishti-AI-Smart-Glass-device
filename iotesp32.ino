#include "esp_camera.h"
#include "img_converters.h"
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebSocketsServer.h>
#include <Wire.h>

// Phone Mobile Hotspot Credentials (Must be 2.4 GHz band)
const char* ssid = "Manish Kumar";
const char* password = "Manish15192";

// Your PHP API Endpoint
const char* updateIpApiUrl = "https://cslab.manishkumardev.me/cslab_api/update_ip.php";
const char* deviceId = "esp32_cam_1";

// Custom Pins (Safe when SD card is not used)
#define I2C_SDA 14
#define I2C_SCL 15
#define BTN_PIN 13
#define MPU_ADDR 0x68

// AI-Thinker ESP32-CAM Pinout
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

WebSocketsServer webSocket = WebSocketsServer(81);
bool mpuReady = false;
bool cameraReady = false;

unsigned long lastSendTime = 0;
const unsigned long sendInterval = 1000; // 1 second

void webSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
  if (type == WStype_CONNECTED) {
    Serial.printf("[%u] Flutter client connected\n", num);
  } else if (type == WStype_DISCONNECTED) {
    Serial.printf("[%u] Flutter client disconnected\n", num);
  }
}

void sendIpToServer() {
  if (WiFi.status() != WL_CONNECTED) return;

  WiFiClientSecure client;
  client.setInsecure(); // Skip SSL certificate check for HTTPS

  HTTPClient http;
  if (http.begin(client, updateIpApiUrl)) {
    http.addHeader("Content-Type", "application/x-www-form-urlencoded");

    String postData = "device_id=" + String(deviceId) + "&ip_address=" + WiFi.localIP().toString();
    int httpCode = http.POST(postData);

    Serial.printf("IP Update HTTP Code: %d\n", httpCode);
    if (httpCode > 0) {
      Serial.println("Server Response: " + http.getString());
    } else {
      Serial.printf("HTTP POST failed: %s\n", http.errorToString(httpCode).c_str());
    }
    http.end();
  } else {
    Serial.println("Unable to connect to API server");
  }
}

bool initMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1 register
  Wire.write(0x00); // Wake up MPU6050
  return (Wire.endTransmission(true) == 0);
}

void readMPU6050(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // Starting register for Accel & Gyro readings
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  if (Wire.available() == 14) {
    int16_t rawAx = (Wire.read() << 8) | Wire.read();
    int16_t rawAy = (Wire.read() << 8) | Wire.read();
    int16_t rawAz = (Wire.read() << 8) | Wire.read();
    Wire.read(); Wire.read(); // Skip temperature registers
    int16_t rawGx = (Wire.read() << 8) | Wire.read();
    int16_t rawGy = (Wire.read() << 8) | Wire.read();
    int16_t rawGz = (Wire.read() << 8) | Wire.read();

    // Convert to m/s^2 (default +/-2g -> 16384 LSB/g)
    ax = (rawAx / 16384.0) * 9.81;
    ay = (rawAy / 16384.0) * 9.81;
    az = (rawAz / 16384.0) * 9.81;

    // Convert to rad/s (default +/-250 deg/s -> 131 LSB/(deg/s))
    gx = (rawGx / 131.0) * (PI / 180.0);
    gy = (rawGy / 131.0) * (PI / 180.0);
    gz = (rawGz / 131.0) * (PI / 180.0);
  }
}

void setupCamera() {
  camera_config_t config = {}; // Zero-initialize all fields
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
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;

  // Use RGB565 for compatibility with non-JPEG sensors (e.g., OV7670)
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size = FRAMESIZE_QVGA; // 320x240 to keep RAM usage safe
  config.fb_count = 1;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
  } else {
    cameraReady = true;
    Serial.println("Camera initialized");
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(BTN_PIN, INPUT_PULLUP);

  // 1. Initialize Camera FIRST (uses I2C Bus 1)
  setupCamera();

  // 2. Initialize MPU6050 on I2C Bus 0 (Wire)
  Wire.begin(I2C_SDA, I2C_SCL);
  if (initMPU6050()) {
    mpuReady = true;
    Serial.println("MPU6050 initialized");
  } else {
    Serial.println("Failed to find MPU6050 chip");
  }

  // 3. Connect to Phone's Mobile Hotspot
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to Mobile Hotspot");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  WiFi.setSleep(false); // Prevent Wi-Fi latency spikes

  Serial.println("\nConnected!");
  Serial.print("ESP32-CAM IP: ");
  Serial.println(WiFi.localIP());

  // 4. Push IP Address to PHP API
  sendIpToServer();

  // 5. Start WebSocket Server
  webSocket.begin();
  webSocket.onEvent(webSocketEvent);
}

void loop() {
  webSocket.loop();

  if (millis() - lastSendTime >= sendInterval) {
    lastSendTime = millis();

    if (webSocket.connectedClients() > 0) {
      // 1. Read MPU6050 & Button
      float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
      if (mpuReady) {
        readMPU6050(ax, ay, az, gx, gy, gz);
      }
      bool btnPressed = (digitalRead(BTN_PIN) == LOW);

      // 2. Send Sensor + Button Data as JSON
      String json = "{";
      json += "\"ax\":" + String(ax, 2) + ",";
      json += "\"ay\":" + String(ay, 2) + ",";
      json += "\"az\":" + String(az, 2) + ",";
      json += "\"gx\":" + String(gx, 2) + ",";
      json += "\"gy\":" + String(gy, 2) + ",";
      json += "\"gz\":" + String(gz, 2) + ",";
      json += "\"btn\":" + String(btnPressed ? "true" : "false");
      json += "}";
      webSocket.broadcastTXT(json);

      // 3. Capture RGB565 Frame & Convert to JPEG in Software
      if (cameraReady) {
        camera_fb_t * fb = esp_camera_fb_get();
        if (fb) {
          uint8_t * jpg_buf = NULL;
          size_t jpg_len = 0;
          if (frame2jpg(fb, 80, &jpg_buf, &jpg_len)) {
            webSocket.broadcastBIN(jpg_buf, jpg_len);
            free(jpg_buf); // Free allocated JPEG buffer to prevent memory leaks
          }
          esp_camera_fb_return(fb);
        }
      }
    }
  }
}