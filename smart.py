#include <WiFi.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <HardwareSerial.h>
#include <U8g2lib.h>
#include <TinyGPSPlus.h>
#include <MPU6050.h>

// ==================== CONFIGURATION ====================
const char* WIFI_SSID = "bm";
const char* WIFI_PASSWORD = "12345678";

// Backend endpoint running from run_system.bat (uvicorn on port 8000).
const char* updateURL = "http://10.163.230.174:8000/update";
const char* watchStateURL = "http://10.163.230.174:8000/watch/state?device_id=esp32c3-watch-01";
const char* policeURL = "http://10.163.230.250:8081/police";
const char* ambulanceURL = "http://10.163.230.250:8081/bm";
const char* DEVICE_ID = "esp32c3-watch-01";

WiFiClient client;

// ==================== PIN DEFINITIONS ====================
// ESP32-C3 Mini Pinout
#define GPS_RX_PIN 7       // UART RX (GPIO7)
#define GPS_TX_PIN 8       // UART TX (GPIO8)
#define HEART_RATE_PIN 0   // ADC pin for pulse sensor (GPIO0)
#define IMU_SDA 4          // I2C SDA (GPIO4)
#define IMU_SCL 5          // I2C SCL (GPIO5)
#define LED_STATUS_PIN 10  // Blue LED for connection status (GPIO10)
#define BTN1 2             // Police button
#define BTN2 3             // Ambulance button
#define BUZZER 6           // Buzzer pin

// ==================== SENSOR VARIABLES ====================
float latitude = 11.054696;
float longitude = 78.048065;
int heartRate = 78;
int displayBPM = 72;
String movement = "IDLE";
String statusMsg = "NORMAL";
float acceleration = 0.0;
String crowd_density = "MODERATE";
String weather_risk = "LOW";
String tourist_activity = "SIGHTSEEING";
String destinationName = "";
float destinationLat = 0.0;
float destinationLng = 0.0;
bool hasDestination = false;
bool destinationCoordsValid = false;
String watchEmergencyMessage = "";
bool watchEmergencyActive = false;
unsigned long watchEmergencyUntil = 0;

bool emergencyTriggered = false;
bool gpsReady = false;
bool fingerDetectedNow = false;
unsigned long lastUpdateTime = 0;
unsigned long lastBPMUpdate = 0;
unsigned long alertStartTime = 0;
unsigned long lastSend = 0;
unsigned long lastMotionPrint = 0;
unsigned long lastWatchPoll = 0;
unsigned long lastButtonTrigger = 0;
unsigned long lastWiFiReconnectAttempt = 0;
unsigned long lastWiFiStatusLog = 0;
unsigned long updateInterval = 3000;  // 3 seconds between updates

// Pulse sensor tuning values for adaptive threshold detection.
const int PULSE_MIN_VALID_SIGNAL = 250;
const int PULSE_MARGIN = 80;
const int PULSE_HYSTERESIS = 40;
bool pulseAboveThreshold = false;
unsigned long lastBeatTime = 0;
float pulseBaseline = 1800.0;
bool pulseBaselineReady = false;
int pulseFiltered = 0;

// ==================== TELEMETRY COUNTERS ====================
int updateCount = 0;
int errorCount = 0;

// ==================== OLED & SENSORS ====================
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0);
TinyGPSPlus gps;
HardwareSerial gpsSerial(1);
MPU6050 mpu;

// ==================== FUNCTION PROTOTYPES ====================
void connectToWiFi();
void ensureWiFiConnection();
void readGPS();
void readHeartRate();
void readAccelerometer();
void readEmergencyButton();
bool sendData(String type);
void pollWatchState();
void displayStatus();
bool sendDataWithRetry(String type, int attempts = 2);
void triggerEmergencyServicesDirect(String triggerType);

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);
  delay(2000);
  
  Serial.println("\n\n===============================================");
  Serial.println("  Smart Tourist Safety Watch - Enhanced");
  Serial.println("===============================================");
  
  // Initialize pins
  pinMode(BTN1, INPUT_PULLUP);
  pinMode(BTN2, INPUT_PULLUP);
  pinMode(LED_STATUS_PIN, OUTPUT);
  pinMode(BUZZER, OUTPUT);
  pinMode(HEART_RATE_PIN, INPUT);
  digitalWrite(LED_STATUS_PIN, LOW);
  
  // Initialize I2C for accelerometer and display
  Wire.begin(IMU_SDA, IMU_SCL);
  Serial.println("[INIT] I2C initialized");
  
  // Initialize OLED display
  u8g2.begin();
  Serial.println("[INIT] OLED display initialized");
  
  Serial.println("[INIT] Pulse sensor (ADC) initialized");
  
  // Initialize GPS UART
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println("[INIT] GPS UART initialized");
  Serial.println("[INIT] ⏳ Waiting for GPS FIX...");
  
  // Initialize MPU6050
  mpu.initialize();
  if (mpu.testConnection()) {
    Serial.println("[INIT] MPU6050 Connected ✅");
  } else {
    Serial.println("[INIT] MPU6050 Failed ❌");
  }
  
  // Connect to WiFi
  connectToWiFi();
  
  Serial.println("[INIT] Setup complete!\n");
}

// ==================== MAIN LOOP ====================
void loop() {
  // Keep WiFi alive without repeatedly restarting full joins.
  ensureWiFiConnection();

  // ===== GPS =====
  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
  }

  pollWatchState();

  if (gps.location.isValid()) {
    latitude = gps.location.lat();
    longitude = gps.location.lng();
    gpsReady = true;
  }

  // ===== READ BPM =====
  int pulseSignal = analogRead(HEART_RATE_PIN);
  bool fingerDetected = fingerDetectedNow;
  unsigned long nowMs = millis();

  if (!pulseBaselineReady) {
    pulseBaseline = pulseSignal;
    pulseFiltered = pulseSignal;
    pulseBaselineReady = true;
  }

  pulseFiltered = (pulseFiltered * 7 + pulseSignal) / 8;
  int dynamicThreshold = (int)pulseBaseline + PULSE_MARGIN;
  int releaseThreshold = (int)pulseBaseline + (PULSE_MARGIN - PULSE_HYSTERESIS);

  if (!pulseAboveThreshold && (nowMs - lastBeatTime) > 250 && pulseFiltered > dynamicThreshold && pulseFiltered > PULSE_MIN_VALID_SIGNAL) {
    pulseAboveThreshold = true;
    if (lastBeatTime > 0) {
      unsigned long ibi = nowMs - lastBeatTime;
      if (ibi > 300 && ibi < 2000) {
        int instantBpm = 60000 / (int)ibi;
        displayBPM = (displayBPM * 3 + instantBpm) / 4;
        fingerDetected = true;
      }
    }
    lastBeatTime = nowMs;
  } else if (pulseAboveThreshold && pulseFiltered < releaseThreshold) {
    pulseAboveThreshold = false;
  }

  if (!pulseAboveThreshold) {
    pulseBaseline = pulseBaseline * 0.995f + pulseFiltered * 0.005f;
  }

  if (lastBeatTime == 0 || (nowMs - lastBeatTime) > 3500) {
    fingerDetected = false;
  }
  fingerDetectedNow = fingerDetected;

  // ===== MPU6050 FALL DETECTION (REAL + ASSISTED) =====
  int16_t ax, ay, az;
  int16_t gx, gy, gz;

  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // Convert to g and degrees/second
  float AccX = ax / 16384.0;
  float AccY = ay / 16384.0;
  float AccZ = az / 16384.0;

  float GyroX = gx / 131.0;
  float GyroY = gy / 131.0;
  float GyroZ = gz / 131.0;

  // Calculate magnitudes
  float accel = sqrt(AccX * AccX + AccY * AccY + AccZ * AccZ);
  float gyro = sqrt(GyroX * GyroX + GyroY * GyroY + GyroZ * GyroZ);
  float angle = atan2(AccY, AccZ) * 180 / PI;
  acceleration = accel;

  // ===== PRINT DEBUG =====
  if (millis() - lastMotionPrint > 500) {
    lastMotionPrint = millis();
    Serial.print("Acc: "); Serial.print(accel);
    Serial.print(" | Gyro: "); Serial.print(gyro);
    Serial.print(" | Angle: "); Serial.print(angle);
    Serial.print(" | BPM: ");
    if (fingerDetected) {
      Serial.print(displayBPM);
    } else {
      Serial.print("No finger");
    }
    Serial.print(" | PulseADC: ");
    Serial.print(pulseSignal);
    Serial.print(" | Filt: ");
    Serial.println(pulseFiltered);
  }

  // ===== SMART FALL DETECTION =====
  static bool motionDetected = false;
  static unsigned long motionTime = 0;

  bool fallDetected = false;

  // STEP 1: Detect strong motion
  if (gyro > 120) {
    motionDetected = true;
    motionTime = millis();
    Serial.println("⚡ Motion Detected");
  }

  // STEP 2: Within 1.5 sec check impact + tilt
  if (motionDetected && millis() - motionTime < 1500) {
    if (accel > 1.7 && abs(angle) > 30) {
      fallDetected = true;
      motionDetected = false;
    }
  }

  // Reset if timeout
  if (millis() - motionTime > 2000) {
    motionDetected = false;
  }

  // ===== FINAL FALL =====
  if (fallDetected) {
    Serial.println("🚨 FALL DETECTED!");

    statusMsg = "FALL";
    alertStartTime = millis();

    // Send emergency request via HTTP (backend calls police + ambulance)
    triggerEmergencyServicesDirect("FALL");
    sendDataWithRetry("FALL", 3);

    delay(2000);
  }

  // ===== POLICE BUTTON =====
  if (digitalRead(BTN1) == LOW && millis() - lastButtonTrigger > 1500) {
    lastButtonTrigger = millis();
    statusMsg = "POLICE";
    alertStartTime = millis();

    Serial.println("🚨 Calling Police");
    
    // Police button should call only police endpoint.
    triggerEmergencyServicesDirect("POLICE_BUTTON");
    sendDataWithRetry("POLICE", 3);
    delay(500);
  }

  // ===== AMBULANCE BUTTON =====
  if (digitalRead(BTN2) == LOW && millis() - lastButtonTrigger > 1500) {
    lastButtonTrigger = millis();
    statusMsg = "AMBULANCE";
    alertStartTime = millis();

    Serial.println("🚨 Calling Ambulance");
    
    // Ambulance button should call only ambulance endpoint.
    triggerEmergencyServicesDirect("AMBULANCE_BUTTON");
    sendDataWithRetry("AMBULANCE", 3);
    delay(500);
  }

  // ===== AUTO RESET =====
  if (watchEmergencyActive && millis() > watchEmergencyUntil) {
    watchEmergencyActive = false;
    watchEmergencyMessage = "";
  }

  if ((statusMsg == "POLICE" || statusMsg == "AMBULANCE" || statusMsg == "FALL" || statusMsg == "EMERGENCY") &&
      millis() - alertStartTime > 5000 &&
      !(statusMsg == "EMERGENCY" && watchEmergencyActive)) {
    statusMsg = "NORMAL";
  }

  // Keep buzzer active while emergency is live.
  if (statusMsg == "POLICE" || statusMsg == "AMBULANCE" || statusMsg == "FALL" || statusMsg == "EMERGENCY") {
    tone(BUZZER, 2200);
  } else {
    noTone(BUZZER);
  }

  // ===== AUTO GPS SEND VIA HTTP =====
  if (gpsReady && millis() - lastSend > 5000) {
    lastSend = millis();
    sendDataWithRetry("NORMAL", 2);
  }

  // ===== OLED DISPLAY =====
  u8g2.clearBuffer();

  u8g2.setFont(u8g2_font_5x8_tr);
  u8g2.setCursor(30, 10);
  u8g2.print("Smart Watch");

  // Show network mode in header (HTTP/HTTPS)
  u8g2.setCursor(100, 10);
  if (WiFi.status() == WL_CONNECTED) {
    u8g2.print(String(updateURL).startsWith("https://") ? "TLS" : "IP");
  } else {
    u8g2.print("--");
  }
  u8g2.setFont(u8g2_font_ncenB14_tr);

  if (statusMsg == "POLICE" || statusMsg == "AMBULANCE" || statusMsg == "FALL" || statusMsg == "EMERGENCY") {
    u8g2.setFont(u8g2_font_ncenB14_tr);
    u8g2.drawStr(0, 26, "HELP");
    u8g2.setFont(u8g2_font_5x8_tr);
    if (statusMsg == "EMERGENCY" && watchEmergencyMessage.length() > 0) {
      u8g2.setCursor(0, 38);
      u8g2.print("WEB SOS");
      u8g2.setCursor(0, 48);
      String shortMsg = watchEmergencyMessage;
      if (shortMsg.length() > 20) {
        shortMsg = shortMsg.substring(0, 20);
      }
      u8g2.print(shortMsg);
      u8g2.setCursor(0, 60);
      u8g2.print("Buzzer ON");
    } else {
      u8g2.setCursor(0, 38);
      u8g2.print("ID:");
      u8g2.print(DEVICE_ID);
      u8g2.setCursor(0, 48);
      u8g2.print("Loc:");
      u8g2.print(latitude, 4);
      u8g2.print(",");
      u8g2.print(longitude, 4);
      u8g2.setCursor(0, 60);
      u8g2.print("Calling Police+Amb");
    }
  }
  else {
    // Normal status - show GPS destination/coordinates
    u8g2.setFont(u8g2_font_5x8_tr);

    // Route command sync remains unavailable without WebSocket
    u8g2.setCursor(0, 18);
    u8g2.print("SAFE");
    
    // Show destination whenever available, even while GPS is still acquiring fix.
    if (hasDestination) {
      u8g2.setCursor(0, 28);
      String shortDest = destinationName;
      if (shortDest.length() > 14) {
        shortDest = shortDest.substring(0, 14);
      }
      u8g2.print("Dest:");
      u8g2.print(shortDest);
    } else if (!gpsReady) {
      u8g2.drawStr(0, 28, "GPS:WAIT (LAST)");
    } else {
      u8g2.drawStr(0, 28, "Location:");
    }

    // Format latitude
    char latStr[20];
    u8g2.setCursor(0, 38);
    snprintf(latStr, sizeof(latStr), "Lat:%.4f", latitude);
    u8g2.print(latStr);

    // Format longitude
    char lngStr[20];
    u8g2.setCursor(0, 48);
    snprintf(lngStr, sizeof(lngStr), "Lng:%.4f", longitude);
    u8g2.print(lngStr);
    
    // Display BPM if finger detected
    if (fingerDetected) {
      u8g2.setCursor(0, 60);
      u8g2.print("BPM:");
      u8g2.print(displayBPM);
    } else {
      u8g2.drawStr(0, 60, "BPM: No finger");
    }
  }
  u8g2.sendBuffer();
  delay(40);
}

// ==================== WiFi FUNCTIONS ====================
void connectToWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  Serial.print("[WIFI] Connecting to: ");
  Serial.println(WIFI_SSID);
  
  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 40) {
    delay(250);
    Serial.print(".");
    digitalWrite(LED_STATUS_PIN, HIGH);
    delay(100);
    digitalWrite(LED_STATUS_PIN, LOW);
    attempts++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n[WIFI] ✓ Connected!");
    Serial.print("[WIFI] IP Address: ");
    Serial.println(WiFi.localIP());
    digitalWrite(LED_STATUS_PIN, HIGH);
  } else {
    Serial.println("\n[WIFI] ✗ Connection failed");
    digitalWrite(LED_STATUS_PIN, LOW);
  }
}

void ensureWiFiConnection() {
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  if (millis() - lastWiFiStatusLog > 8000) {
    lastWiFiStatusLog = millis();
    Serial.print("[WARN] WiFi not connected. Status=");
    Serial.println(WiFi.status());
  }

  if (millis() - lastWiFiReconnectAttempt > 15000) {
    lastWiFiReconnectAttempt = millis();
    Serial.println("[WIFI] Reconnect attempt...");
    WiFi.reconnect();
  }
}

// ==================== GPS FUNCTIONS ====================
void readGPS() {
  // GPS is handled directly in loop with TinyGPSPlus
  // This function is kept for compatibility
}

// ==================== HEART RATE FUNCTIONS ====================
void readHeartRate() {
  // Heart rate is handled with MAX30102 in loop
  // This function is kept for compatibility
}

// ==================== ACCELEROMETER FUNCTIONS ====================
void readAccelerometer() {
  // Accelerometer is handled with MPU6050 in loop for fall detection
  // This function is kept for compatibility
}

// ==================== EMERGENCY BUTTON FUNCTIONS ====================
void readEmergencyButton() {
  // Emergency buttons are handled directly in loop
  // This function is kept for compatibility
}

// ===== SEND FUNCTION =====
bool sendData(String type) {

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[HTTP] WiFi disconnected before POST. Scheduling reconnect...");
    ensureWiFiConnection();
  }
  if (WiFi.status() != WL_CONNECTED || !gpsReady) return false;

  float lat = gps.location.lat();
  float lng = gps.location.lng();

  String status = "NORMAL";
  if (type == "POLICE") {
    status = "POLICE";
  } else if (type == "AMBULANCE") {
    status = "AMBULANCE";
  } else if (type == "FALL") {
    status = "FALL";
  } else if (type == "EMERGENCY") {
    status = "EMERGENCY";
  }

  HTTPClient http;
  bool isHttps = String(updateURL).startsWith("https://");
  http.setTimeout(4000);
  http.begin(updateURL);
  http.addHeader("Content-Type", "application/json");

  String payload = "{";
  payload += "\"device_id\":\"" + String(DEVICE_ID) + "\",";
  payload += "\"lat\":" + String(lat, 6) + ",";
  payload += "\"lng\":" + String(lng, 6) + ",";
  if (fingerDetectedNow) {
    payload += "\"bpm\":" + String(displayBPM) + ",";
  } else {
    payload += "\"bpm\":null,";
  }
  payload += "\"status\":\"" + status + "\",";
  payload += "\"movement\":\"" + movement + "\",";
  payload += "\"accel\":" + String(acceleration, 3);
  payload += "}";

  int response = http.POST(payload);
  String responseBody = http.getString();
  bool success = response > 0 && response < 500;

  Serial.print(isHttps ? "[HTTPS] POST /update -> " : "[HTTP] POST /update -> ");
  Serial.println(response);
  if (response < 0) {
    Serial.print("[HTTP] Error text: ");
    Serial.println(http.errorToString(response));
    Serial.print("[HTTP] Target URL: ");
    Serial.println(updateURL);
    Serial.print("[HTTP] WiFi status: ");
    Serial.println(WiFi.status());
    Serial.print("[HTTP] Watch IP: ");
    Serial.println(WiFi.localIP());
  }
  Serial.print(isHttps ? "[HTTPS] Response: " : "[HTTP] Response: ");
  Serial.println(responseBody);
  Serial.print("[GPS] https://maps.google.com/?q=");
  Serial.print(lat, 6);
  Serial.print(",");
  Serial.println(lng, 6);

  http.end();
  return success;
}

bool sendDataWithRetry(String type, int attempts) {
  for (int i = 0; i < attempts; i++) {
    if (sendData(type)) return true;
    delay(250);
  }
  return false;
}

void triggerEmergencyServicesDirect(String triggerType) {
  if (WiFi.status() != WL_CONNECTED || !gpsReady) return;

  float lat = gps.location.lat();
  float lng = gps.location.lng();

  String payload = "{";
  payload += "\"device_id\":\"" + String(DEVICE_ID) + "\",";
  payload += "\"lat\":" + String(lat, 6) + ",";
  payload += "\"lng\":" + String(lng, 6) + ",";
  payload += "\"trigger_type\":\"" + triggerType + "\"";
  payload += "}";

  bool callPolice = (triggerType == "FALL" || triggerType == "EMERGENCY" || triggerType == "POLICE_BUTTON");
  bool callAmbulance = (triggerType == "FALL" || triggerType == "EMERGENCY" || triggerType == "AMBULANCE_BUTTON");

  if (callPolice) {
    HTTPClient policeHttp;
    policeHttp.setTimeout(3500);
    policeHttp.begin(policeURL);
    policeHttp.addHeader("Content-Type", "application/json");
    int policeCode = policeHttp.POST(payload);
    Serial.print("[DIRECT] POST /police -> ");
    Serial.println(policeCode);
    policeHttp.end();
  }

  if (callAmbulance) {
    HTTPClient ambulanceHttp;
    ambulanceHttp.setTimeout(3500);
    ambulanceHttp.begin(ambulanceURL);
    ambulanceHttp.addHeader("Content-Type", "application/json");
    int ambulanceCode = ambulanceHttp.POST(payload);
    Serial.print("[DIRECT] POST /bm -> ");
    Serial.println(ambulanceCode);
    ambulanceHttp.end();
  }
}

void pollWatchState() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (millis() - lastWatchPoll < 1500) return;
  lastWatchPoll = millis();

  HTTPClient http;
  http.begin(watchStateURL);
  int response = http.GET();
  if (response == 200) {
    String body = http.getString();

    bool isEmergencyActive = body.indexOf("\"active\":true") >= 0 || body.indexOf("\"active\": true") >= 0;
    if (isEmergencyActive) {
      statusMsg = "EMERGENCY";
      alertStartTime = millis();
      watchEmergencyActive = true;
      watchEmergencyUntil = millis() + 7000;

      int msgKey = body.indexOf("\"message\":\"");
      if (msgKey >= 0) {
        int msgStart = msgKey + 11;
        int msgEnd = body.indexOf("\"", msgStart);
        if (msgEnd > msgStart) {
          watchEmergencyMessage = body.substring(msgStart, msgEnd);
          watchEmergencyMessage.replace("\\u0027", "'");
          watchEmergencyMessage.replace("\\/", "/");
          watchEmergencyMessage.trim();
        }
      }
      Serial.println("[WATCH] Dashboard emergency synced");
    } else if (body.indexOf("\"active\":false") >= 0 || body.indexOf("\"active\": false") >= 0) {
      watchEmergencyActive = false;
      watchEmergencyMessage = "";
    }

    // Parse destination payload from backend polling response.
    int hasDestIdx = body.indexOf("\"has_destination\":true");
    if (hasDestIdx >= 0) {
      int nameKey = body.indexOf("\"destination\":\"");
      if (nameKey >= 0) {
        int nameStart = nameKey + 15;
        int nameEnd = body.indexOf("\"", nameStart);
        if (nameEnd > nameStart) {
          destinationName = body.substring(nameStart, nameEnd);
          destinationName.replace("\\u0027", "'");
          destinationName.replace("\\/", "/");
          destinationName.trim();
          hasDestination = destinationName.length() > 0;
        }
      }

      int latKey = body.indexOf("\"destination_lat\":");
      if (latKey >= 0) {
        int latStart = latKey + 18;
        int latEnd = body.indexOf(",", latStart);
        if (latEnd > latStart) {
          destinationLat = body.substring(latStart, latEnd).toFloat();
        }
      }

      int lngKey = body.indexOf("\"destination_lng\":");
      if (lngKey >= 0) {
        int lngStart = lngKey + 18;
        int lngEnd = body.indexOf(",", lngStart);
        if (lngEnd < 0) {
          lngEnd = body.indexOf("}", lngStart);
        }
        if (lngEnd > lngStart) {
          destinationLng = body.substring(lngStart, lngEnd).toFloat();
        }
      }

      destinationCoordsValid = (destinationLat != 0.0 || destinationLng != 0.0);
      if (hasDestination) {
        Serial.print("[WATCH] Destination synced: ");
        Serial.println(destinationName);
      }
    } else if (body.indexOf("\"has_destination\":false") >= 0) {
      hasDestination = false;
      destinationName = "";
      destinationLat = 0.0;
      destinationLng = 0.0;
      destinationCoordsValid = false;
    }
  }
  http.end();
}

// ==================== DISPLAY/DEBUG FUNCTIONS ====================
void displayStatus() {
  // Display is handled with OLED directly in loop
  // This function is kept for compatibility
}

// ==================== UTILITY FUNCTIONS ====================
String getDateTimeString() {
  time_t now = time(nullptr);
  struct tm* timeinfo = localtime(&now);
  char buffer[20];
  strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", timeinfo);
  return String(buffer);
}

void deepSleep(uint64_t sleepSeconds) {
  Serial.print("[SLEEP] Going to sleep for ");
  Serial.print(sleepSeconds);
  Serial.println(" seconds...");
  
  esp_sleep_enable_timer_wakeup(sleepSeconds * 1000000ULL);
  esp_deep_sleep_start();
}

// ==================== ERROR HANDLER ====================
void handleError(String errorMsg) {
  Serial.print("[ERROR] ");
  Serial.println(errorMsg);
  errorCount++;
  
  // Flash LED to indicate error
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_STATUS_PIN, HIGH);
    delay(100);
    digitalWrite(LED_STATUS_PIN, LOW);
    delay(100);
  }
}

