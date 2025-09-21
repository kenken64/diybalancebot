#include <Arduino.h>
#include <Wire.h>
#include <WiFiS3.h>
#include <ArduinoJson.h>
#include <EEPROM.h>

// MPU6050 Register addresses
#define MPU6050_ADDR 0x68
#define PWR_MGMT_1 0x6B
#define ACCEL_XOUT_H 0x3B
#define GYRO_XOUT_H 0x43

// L298N motor driver pin connections
#define ENA 3              // Left motor PWM
#define IN1 4              // Left motor direction 1
#define IN2 5              // Left motor direction 2
#define ENB 6              // Right motor PWM
#define IN3 7              // Right motor direction 1
#define IN4 8              // Right motor direction 2

// MPU6050 interrupt pin connection
#define MPU_INT 2          // Interrupt pin

// Constants
#define SAMPLE_TIME 0.01  // 10ms sampling time (100Hz)
#define RAD_TO_DEG 57.29578
#define DEG_TO_RAD 0.01745329

// WiFi credentials (can be overridden via -D build flags WIFI_SSID / WIFI_PASS)
#ifndef WIFI_SSID
#define WIFI_SSID "kenken64"
#endif
#ifndef WIFI_PASS
#define WIFI_PASS "7730112910100"
#endif
const char* ssid = WIFI_SSID;
const char* password = WIFI_PASS;

WiFiServer server(80);

// Forward declarations (prototypes)
void initMPU6050();
void setupMPUInterrupt();
void mpuDataReadyISR();
void readMPU6050();
float kalmanFilter(float accel_angle, float gyro_rate, float dt);
float calculateLQR(float angle, float angular_velocity, float position, float velocity);
void updatePosition(float dt);
void initMotors();
void setMotorSpeeds(float speed);
void setMotorSpeedsLR(float left_speed, float right_speed);
void stopMotors();
void initWiFi();
void printWiFiStatus();
void setupWebServer();
void handleWebServer();
void routeRequest(WiFiClient &client, String header, String postData);
void serveMainPage(WiFiClient &client);
void sendJSONResponse(WiFiClient &client, String json);
const char* getMainPagePtr();
size_t getMainPageLength();
void handleGetStatus(WiFiClient &client);
void handleGetParameters(WiFiClient &client);
void handleSetParameters(WiFiClient &client, String postData);
void handleGetLogs(WiFiClient &client);
void handleReset(WiFiClient &client);
void handleEmergencyStop(WiFiClient &client);
void handleBalanceEnable(WiFiClient &client, String postData);
void handleManualDrive(WiFiClient &client, String postData);
void logData(float timestamp);
void saveParameters();
void loadParameters();


// Kalman Filter Structure
struct KalmanFilter {
  float Q_angle = 0.001;     // Process noise variance for angle
  float Q_bias = 0.003;      // Process noise variance for bias
  float R_measure = 0.03;    // Measurement noise variance
  
  float angle = 0;           // The angle calculated by the Kalman filter
  float bias = 0;            // The gyro bias calculated by the Kalman filter
  float rate = 0;            // Unbiased rate calculated from the gyro
  
  float P[2][2] = {{0, 0}, {0, 0}}; // Error covariance matrix
  float K[2];                // Kalman gain
  float y;                   // Angle difference
  float S;                   // Estimate error
};

// LQR Controller Structure
struct LQRController {
  float K1 = 45.0;    // Angle gain
  float K2 = 1.8;     // Angular velocity gain
  float K3 = 0.8;     // Position gain
  float K4 = 0.15;    // Velocity gain
  
  float setpoint = 0.0;      // Target angle (0 for upright)
  float integral = 0.0;      // Integral term for steady-state error
  float Ki = 0.1;            // Integral gain
  float integral_limit = 100.0; // Anti-windup limit
};

// Tuning Parameters Structure
struct TuningParams {
  // Kalman Filter
  float kf_Q_angle = 0.001;
  float kf_Q_bias = 0.003;
  float kf_R_measure = 0.03;
  float angle_offset = 0.0;    // Calibration offset in degrees
  
  // LQR Controller
  float lqr_K1 = 45.0;
  float lqr_K2 = 1.8;
  float lqr_K3 = 0.8;
  float lqr_K4 = 0.15;
  float lqr_Ki = 0.1;
  
  // Safety limits
  float max_angle = 45.0;    // Maximum tilt angle before stopping
  float max_motor_speed = 100.0;
  int invert_motors = 0;      // 0 normal, 1 invert
  float resume_angle = 1.0;   // Hysteresis: resume balancing when |angle| <= resume_angle
};

// Global variables
KalmanFilter kf;
LQRController lqr;
TuningParams params;

// Sensor data
float accelX, accelY, accelZ;
float gyroX, gyroY, gyroZ;
float pitch = 0;
float pitch_rate = 0;

// MPU6050 interrupt handling
volatile bool mpuDataReady = false;
bool mpuInterruptEnabled = true;

// Motor control
float motor_speed = 0;
int left_motor_speed = 0;
int right_motor_speed = 0;
bool balancing_enabled = false; // start IDLE; user must enable balancing from UI
int manual_left_pwm = 0;
int manual_right_pwm = 0;

// Position tracking
float robot_position = 0;
float robot_velocity = 0;
float last_motor_speed = 0;

// Timing
unsigned long last_time = 0;
unsigned long last_log_time = 0;

// Logging
struct LogData {
  float timestamp;
  float angle;
  float angular_velocity;
  float motor_speed;
  float position;
  float velocity;
  bool is_balancing;
};

LogData log_buffer[100];
int log_index = 0;
bool logging_enabled = true;

// Safety
bool is_balancing = false;
unsigned long fall_detection_time = 0;
bool safety_lockout = false; // set true when exceeded max_angle; cleared when back within resume_angle

void setup() {
  Serial.begin(115200);
  Wire.begin();
  
  // Initialize MPU6050
  initMPU6050();
  
  // Initialize motors
  initMotors();
  stopMotors(); // ensure outputs are off at boot
  
  // Load parameters from EEPROM
  loadParameters();
  
  // Initialize WiFi
  initWiFi();
  
  // Setup web server routes
  setupWebServer();
  
  // Initialize Kalman filter
  kf.P[0][0] = 1.0;
  kf.P[1][1] = 1.0;
  
  // Setup MPU6050 interrupt
  setupMPUInterrupt();
  
  last_time = millis();
  
  Serial.println("Self-balancing robot initialized!");
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());
}

void loop() {
  unsigned long current_time = millis();
  float dt = (current_time - last_time) / 1000.0;
  
  if (dt >= SAMPLE_TIME) {
    // Read sensor data (interrupt-driven or polled)
    if (mpuInterruptEnabled) {
      if (mpuDataReady) {
        readMPU6050();
        mpuDataReady = false;
      } else {
        // Fallback to polling to keep status responsive even if INT is not wired
        readMPU6050();
      }
    } else {
      readMPU6050();
    }
    
  // Calculate angle from accelerometer (apply calibration offset)
  float accel_angle = atan2(accelY, sqrt(accelX*accelX + accelZ*accelZ)) * RAD_TO_DEG - params.angle_offset;
    
    // Apply Kalman filter
    pitch = kalmanFilter(accel_angle, gyroY, dt);
    pitch_rate = kf.rate;
    
    // Update position estimation
    updatePosition(dt);
    
    // Safety with hysteresis: lockout above max_angle, resume only when back within resume_angle
    if (abs(pitch) > params.max_angle) {
      safety_lockout = true;
    }
    if (safety_lockout && abs(pitch) <= params.resume_angle) {
      safety_lockout = false; // back within safe band; allow resume
    }

    if (safety_lockout) {
      is_balancing = false;
      stopMotors();
    } else if (!balancing_enabled) {
      // Manual mode: apply manual commands
      is_balancing = false;
      setMotorSpeedsLR(manual_left_pwm, manual_right_pwm);
    } else {
      // Balancing mode
      is_balancing = true;
      motor_speed = calculateLQR(pitch, pitch_rate, robot_position, robot_velocity);
      setMotorSpeeds(motor_speed);
    }
    
    // Logging
    if (logging_enabled && (current_time - last_log_time) >= 50) { // Log every 50ms
      logData(current_time / 1000.0);
      last_log_time = current_time;
    }
    
    last_time = current_time;
  }
  
  // Handle web server
  handleWebServer();
}

void initMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(PWR_MGMT_1);
  Wire.write(0);
  Wire.endTransmission(true);
  
  // Configure accelerometer (±2g)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission(true);
  
  // Configure gyroscope (±250°/s)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission(true);
  
  // Configure Digital Low Pass Filter (DLPF)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1A);
  Wire.write(0x03); // DLPF_CFG = 3, bandwidth ~44Hz
  Wire.endTransmission(true);
  
  // Configure sample rate (1kHz / (1 + SMPLRT_DIV))
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x19);
  Wire.write(0x09); // Sample rate = 100Hz
  Wire.endTransmission(true);
  
  // Enable data ready interrupt
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x38); // INT_ENABLE register
  Wire.write(0x01); // DATA_RDY_EN
  Wire.endTransmission(true);
  
  delay(100);
}

void setupMPUInterrupt() {
  pinMode(MPU_INT, INPUT);
  attachInterrupt(digitalPinToInterrupt(MPU_INT), mpuDataReadyISR, RISING);
  Serial.println("MPU6050 interrupt configured");
}

void mpuDataReadyISR() {
  mpuDataReady = true;
}

void readMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, 14, true);
  
  int16_t AcX = Wire.read() << 8 | Wire.read();
  int16_t AcY = Wire.read() << 8 | Wire.read();
  int16_t AcZ = Wire.read() << 8 | Wire.read();
  int16_t Tmp = Wire.read() << 8 | Wire.read();
  int16_t GyX = Wire.read() << 8 | Wire.read();
  int16_t GyY = Wire.read() << 8 | Wire.read();
  int16_t GyZ = Wire.read() << 8 | Wire.read();
  
  // Convert to physical units
  accelX = AcX / 16384.0;  // ±2g range
  accelY = AcY / 16384.0;
  accelZ = AcZ / 16384.0;
  
  gyroX = GyX / 131.0;     // ±250°/s range
  gyroY = GyY / 131.0;
  gyroZ = GyZ / 131.0;
}

float kalmanFilter(float accel_angle, float gyro_rate, float dt) {
  // Update Kalman filter parameters from tuning
  kf.Q_angle = params.kf_Q_angle;
  kf.Q_bias = params.kf_Q_bias;
  kf.R_measure = params.kf_R_measure;
  
  // Step 1: Predict
  kf.rate = gyro_rate - kf.bias;
  kf.angle += dt * kf.rate;
  
  // Update error covariance matrix
  kf.P[0][0] += dt * (dt * kf.P[1][1] - kf.P[0][1] - kf.P[1][0] + kf.Q_angle);
  kf.P[0][1] -= dt * kf.P[1][1];
  kf.P[1][0] -= dt * kf.P[1][1];
  kf.P[1][1] += kf.Q_bias * dt;
  
  // Step 2: Update
  kf.S = kf.P[0][0] + kf.R_measure;
  kf.K[0] = kf.P[0][0] / kf.S;
  kf.K[1] = kf.P[1][0] / kf.S;
  
  kf.y = accel_angle - kf.angle;
  kf.angle += kf.K[0] * kf.y;
  kf.bias += kf.K[1] * kf.y;
  
  float P00_temp = kf.P[0][0];
  float P01_temp = kf.P[0][1];
  
  kf.P[0][0] -= kf.K[0] * P00_temp;
  kf.P[0][1] -= kf.K[0] * P01_temp;
  kf.P[1][0] -= kf.K[1] * P00_temp;
  kf.P[1][1] -= kf.K[1] * P01_temp;
  
  return kf.angle;
}

float calculateLQR(float angle, float angular_velocity, float position, float velocity) {
  // Update LQR gains from tuning parameters
  lqr.K1 = params.lqr_K1;
  lqr.K2 = params.lqr_K2;
  lqr.K3 = params.lqr_K3;
  lqr.K4 = params.lqr_K4;
  lqr.Ki = params.lqr_Ki;
  
  // State errors
  float angle_error = angle - lqr.setpoint;
  float angular_velocity_error = angular_velocity;
  float position_error = position;
  float velocity_error = velocity;
  
  // Integral term for steady-state error elimination
  lqr.integral += angle_error * SAMPLE_TIME;
  
  // Anti-windup
  if (lqr.integral > lqr.integral_limit) lqr.integral = lqr.integral_limit;
  if (lqr.integral < -lqr.integral_limit) lqr.integral = -lqr.integral_limit;
  
  // LQR control law: u = -K * x
  float control_output = -(lqr.K1 * angle_error + 
                          lqr.K2 * angular_velocity_error + 
                          lqr.K3 * position_error + 
                          lqr.K4 * velocity_error +
                          lqr.Ki * lqr.integral);
  
  // Limit output
  if (control_output > params.max_motor_speed) control_output = params.max_motor_speed;
  if (control_output < -params.max_motor_speed) control_output = -params.max_motor_speed;
  
  return control_output;
}

void updatePosition(float dt) {
  // Simple position estimation based on APPLIED motor PWM (not just commanded)
  // Use left_motor_speed as representative applied output in [-255,255]
  robot_velocity = (robot_velocity * 0.9) + ((float)left_motor_speed * 0.1f); // Low-pass filter
  robot_position += robot_velocity * dt * 0.01; // Scale factor
}

void initMotors() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  
  stopMotors();
}

void setMotorSpeeds(float speed) {
  if (params.invert_motors) {
    speed = -speed;
  }
  // Convert to integer range and apply deadband
  int motor_pwm = constrain(abs(speed), 0, 255);
  
  // Motor deadband compensation (motors might not start below certain PWM)
  if (motor_pwm > 0 && motor_pwm < 60) {
    motor_pwm = 60; // Minimum PWM to overcome static friction
  }
  
  if (speed > 0) {
    // Forward direction
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    // Backward direction  
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }
  
  analogWrite(ENA, motor_pwm);
  analogWrite(ENB, motor_pwm);
  
  left_motor_speed = (speed > 0) ? motor_pwm : -motor_pwm;
  right_motor_speed = left_motor_speed;
}

void setMotorSpeedsLR(float left_speed, float right_speed) {
  // Optionally respect invert_motors by swapping signs consistently with setMotorSpeeds
  if (params.invert_motors) {
    left_speed = -left_speed;
    right_speed = -right_speed;
  }
  auto applyOne = [](int in, int in1, int in2, int ena, int &out, float spd){
    int pwm = constrain((int)abs(spd), 0, 255);
    if (pwm > 0 && pwm < 60) pwm = 60;
    if (spd > 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
    else if (spd < 0) { digitalWrite(in1, LOW); digitalWrite(in2, HIGH); }
    else { digitalWrite(in1, LOW); digitalWrite(in2, LOW); }
    analogWrite(ena, pwm);
    out = (spd > 0) ? pwm : (spd < 0 ? -pwm : 0);
  };
  applyOne(IN1, IN1, IN2, ENA, left_motor_speed, left_speed);
  applyOne(IN3, IN3, IN4, ENB, right_motor_speed, right_speed);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  
  left_motor_speed = 0;
  right_motor_speed = 0;
  motor_speed = 0; // Commanded speed reset for consistency with logs/status
  lqr.integral = 0; // Reset integral term
}

void initWiFi() {
  // Check for the WiFi module
  if (WiFi.status() == WL_NO_MODULE) {
    Serial.println("Communication with WiFi module failed!");
    while (true);
  }
  
  String fv = WiFi.firmwareVersion();
  if (fv < WIFI_FIRMWARE_LATEST_VERSION) {
    Serial.println("Please upgrade the firmware");
  }
  
  // Attempt to connect to WiFi network with limited retries, then start AP fallback
  const int maxAttempts = 5; // ~50 seconds total with current delay
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < maxAttempts) {
    Serial.print("Attempting to connect to SSID: ");
    Serial.println(ssid);
    WiFi.begin(ssid, password);
    attempts++;
    
    // Wait 10 seconds for connection
    delay(10000);
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("WiFi connected!");
    printWiFiStatus();
  } else {
    // Start Access Point fallback
    String apSsid = String("BalanceBot-") + String((uint32_t)(millis() & 0xFFFF), HEX);
    Serial.print("Starting AP mode: ");
    Serial.println(apSsid);
    int apResult = WiFi.beginAP(apSsid.c_str()); // Open AP
    if (apResult != WL_AP_LISTENING && apResult != WL_CONNECTED) {
      Serial.println("Failed to start AP mode");
    } else {
      IPAddress ip = WiFi.localIP();
      Serial.print("AP IP Address: ");
      Serial.println(ip);
    }
  }
}

void printWiFiStatus() {
  Serial.print("SSID: ");
  Serial.println(WiFi.SSID());
  
  IPAddress ip = WiFi.localIP();
  Serial.print("IP Address: ");
  Serial.println(ip);
  
  long rssi = WiFi.RSSI();
  Serial.print("Signal strength (RSSI):");
  Serial.print(rssi);
  Serial.println(" dBm");
}

void setupWebServer() {
  server.begin();
  Serial.println("Web server started");
}

void handleWebServer() {
  WiFiClient client = server.available();
  
  if (client) {
    Serial.println("New client connected");
    String currentLine = "";
    String header = "";
    String postData = "";
    bool isPost = false;
    bool handled = false;
    
    while (client.connected()) {
      if (handled) break;
      if (client.available()) {
        char c = client.read();
        header += c;
        
        if (c == '\n') {
          if (currentLine.length() == 0) {
            // End of headers, check if this is a POST request
            if (header.indexOf("POST") >= 0) {
              isPost = true;
              // Read Content-Length
              int contentLength = 0;
              int contentLengthIndex = header.indexOf("Content-Length: ");
              if (contentLengthIndex >= 0) {
                String lengthStr = header.substring(contentLengthIndex + 16);
                lengthStr = lengthStr.substring(0, lengthStr.indexOf('\r'));
                contentLength = lengthStr.toInt();
              }
              
              // Read POST data
              for (int i = 0; i < contentLength; i++) {
                if (client.available()) {
                  postData += (char)client.read();
                }
              }
            }
            
            // Route the request
            routeRequest(client, header, postData);
            handled = true;
            // loop will break next iteration
          } else {
            currentLine = "";
          }
        } else if (c != '\r') {
          currentLine += c;
        }
      }
    }
    
    client.stop();
    Serial.println("Client disconnected");
  }
}

void routeRequest(WiFiClient &client, String header, String postData) {
  if (header.indexOf("GET / ") >= 0) {
    serveMainPage(client);
  } else if (header.indexOf("GET /api/status") >= 0) {
    handleGetStatus(client);
  } else if (header.indexOf("GET /api/parameters") >= 0) {
    handleGetParameters(client);
  } else if (header.indexOf("POST /api/parameters") >= 0) {
    handleSetParameters(client, postData);
  } else if (header.indexOf("GET /api/logs") >= 0) {
    handleGetLogs(client);
  } else if (header.indexOf("POST /api/reset") >= 0) {
    handleReset(client);
  } else if (header.indexOf("POST /api/emergency_stop") >= 0) {
    handleEmergencyStop(client);
  } else if (header.indexOf("POST /api/zero_angle") >= 0) {
    params.angle_offset += pitch; // shift offset so current reading becomes ~0
    lqr.integral = 0;
    saveParameters();
    sendJSONResponse(client, "{\"status\":\"angle_zeroed\",\"new_offset\":" + String(params.angle_offset, 3) + "}");
  } else if (header.indexOf("POST /api/balance_enable") >= 0) {
    handleBalanceEnable(client, postData);
  } else if (header.indexOf("POST /api/manual_drive") >= 0) {
    handleManualDrive(client, postData);
  } else {
    // 404 Not Found
    client.println("HTTP/1.1 404 Not Found");
    client.println("Content-type:text/html");
    client.println();
    client.println("404 - Page not found");
  }
}

void serveMainPage(WiFiClient &client) {
  const char* page = getMainPagePtr();
  const size_t len = getMainPageLength();
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html; charset=utf-8");
  client.print("Content-Length: ");
  client.println(len);
  client.println("Connection: close");
  client.println();
  client.write((const uint8_t*)page, len);
}

void sendJSONResponse(WiFiClient &client, String json) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/json; charset=utf-8");
  client.println("Cache-Control: no-store, no-cache, must-revalidate, max-age=0");
  client.println("Pragma: no-cache");
  client.println("Access-Control-Allow-Origin: *");
  client.println("Connection: close");
  client.print("Content-Length: ");
  client.println(json.length());
  client.println();
  client.print(json);
}

void handleGetStatus(WiFiClient &client) {
  DynamicJsonDocument doc(1024);
  
  doc["timestamp"] = millis() / 1000.0;
  doc["angle"] = pitch;
  doc["angular_velocity"] = pitch_rate;
  doc["motor_speed"] = motor_speed;
  doc["applied_pwm"] = left_motor_speed; // kept for backward compat (left)
  doc["applied_pwm_left"] = left_motor_speed;
  doc["applied_pwm_right"] = right_motor_speed;
  doc["position"] = robot_position;
  doc["velocity"] = robot_velocity;
  doc["is_balancing"] = is_balancing;
  doc["wifi_rssi"] = WiFi.RSSI();
  const int l = left_motor_speed;
  const int r = right_motor_speed;
  const char* dir = "stopped";
  if (l == 0 && r == 0) dir = "stopped";
  else if ((l > 0 && r > 0) || (l < 0 && r < 0)) dir = (l > 0) ? "forward" : "backward";
  else if (l < 0 && r > 0) dir = "left"; // pivot left
  else if (l > 0 && r < 0) dir = "right"; // pivot right
  else {
    // Mixed case (e.g., one zero): infer by sign dominance
    if (abs(l) > abs(r)) dir = (l > 0) ? "forward" : "backward";
    else dir = (r > 0) ? "forward" : "backward";
  }
  doc["direction"] = dir;
  doc["balancing_enabled"] = balancing_enabled;
  doc["manual_left_pwm"] = manual_left_pwm;
  doc["manual_right_pwm"] = manual_right_pwm;
  
  String response;
  serializeJson(doc, response);
  sendJSONResponse(client, response);
}

void handleGetParameters(WiFiClient &client) {
  DynamicJsonDocument doc(1024);
  
  doc["kf_Q_angle"] = params.kf_Q_angle;
  doc["kf_Q_bias"] = params.kf_Q_bias;
  doc["kf_R_measure"] = params.kf_R_measure;
  doc["angle_offset"] = params.angle_offset;
  doc["lqr_K1"] = params.lqr_K1;
  doc["lqr_K2"] = params.lqr_K2;
  doc["lqr_K3"] = params.lqr_K3;
  doc["lqr_K4"] = params.lqr_K4;
  doc["lqr_Ki"] = params.lqr_Ki;
  doc["max_angle"] = params.max_angle;
  doc["max_motor_speed"] = params.max_motor_speed;
  doc["invert_motors"] = params.invert_motors;
  doc["resume_angle"] = params.resume_angle;
  
  String response;
  serializeJson(doc, response);
  sendJSONResponse(client, response);
}

void handleSetParameters(WiFiClient &client, String postData) {
  DynamicJsonDocument doc(1024);
  DeserializationError error = deserializeJson(doc, postData);
  
  if (error) {
    client.println("HTTP/1.1 400 Bad Request");
    client.println("Content-type:application/json");
    client.println();
    client.println("{\"error\":\"Invalid JSON\"}");
    return;
  }
  
  auto isNum = [](JsonVariant v){ return v.is<float>() || v.is<double>() || v.is<long>() || v.is<int>(); };
  if (doc.containsKey("kf_Q_angle") && isNum(doc["kf_Q_angle"])) params.kf_Q_angle = doc["kf_Q_angle"].as<float>();
  if (doc.containsKey("kf_Q_bias") && isNum(doc["kf_Q_bias"])) params.kf_Q_bias = doc["kf_Q_bias"].as<float>();
  if (doc.containsKey("kf_R_measure") && isNum(doc["kf_R_measure"])) params.kf_R_measure = doc["kf_R_measure"].as<float>();
  if (doc.containsKey("angle_offset") && isNum(doc["angle_offset"])) params.angle_offset = doc["angle_offset"].as<float>();
  if (doc.containsKey("lqr_K1") && isNum(doc["lqr_K1"])) params.lqr_K1 = doc["lqr_K1"].as<float>();
  if (doc.containsKey("lqr_K2") && isNum(doc["lqr_K2"])) params.lqr_K2 = doc["lqr_K2"].as<float>();
  if (doc.containsKey("lqr_K3") && isNum(doc["lqr_K3"])) params.lqr_K3 = doc["lqr_K3"].as<float>();
  if (doc.containsKey("lqr_K4") && isNum(doc["lqr_K4"])) params.lqr_K4 = doc["lqr_K4"].as<float>();
  if (doc.containsKey("lqr_Ki") && isNum(doc["lqr_Ki"])) params.lqr_Ki = doc["lqr_Ki"].as<float>();
  if (doc.containsKey("max_angle") && isNum(doc["max_angle"])) params.max_angle = doc["max_angle"].as<float>();
  if (doc.containsKey("max_motor_speed") && isNum(doc["max_motor_speed"])) params.max_motor_speed = doc["max_motor_speed"].as<float>();
  if (doc.containsKey("resume_angle") && isNum(doc["resume_angle"])) params.resume_angle = doc["resume_angle"].as<float>();
  if (doc.containsKey("invert_motors")) {
    if (doc["invert_motors"].is<bool>()) params.invert_motors = doc["invert_motors"].as<bool>() ? 1 : 0;
    else if (isNum(doc["invert_motors"])) params.invert_motors = doc["invert_motors"].as<int>() ? 1 : 0;
  }
  // Clamp critical ranges to safe values
  if (params.max_angle < 5) params.max_angle = 5;
  if (params.max_angle > 90) params.max_angle = 90;
  if (params.max_motor_speed < 0) params.max_motor_speed = 0;
  if (params.max_motor_speed > 100) params.max_motor_speed = 100;
  if (params.resume_angle < 0) params.resume_angle = 0;
  if (params.resume_angle > params.max_angle) params.resume_angle = min(10.0f, params.max_angle);
  
  saveParameters();
  sendJSONResponse(client, "{\"status\":\"success\"}");
}

void handleGetLogs(WiFiClient &client) {
  DynamicJsonDocument doc(2048);
  JsonArray logs = doc.createNestedArray("logs");
  
  for (int i = 0; i < min(log_index, 100); i++) {
    JsonObject entry = logs.createNestedObject();
    entry["timestamp"] = log_buffer[i].timestamp;
    entry["angle"] = log_buffer[i].angle;
    entry["angular_velocity"] = log_buffer[i].angular_velocity;
    entry["motor_speed"] = log_buffer[i].motor_speed;
    entry["position"] = log_buffer[i].position;
    entry["velocity"] = log_buffer[i].velocity;
    entry["is_balancing"] = log_buffer[i].is_balancing;
  }
  
  String response;
  serializeJson(doc, response);
  sendJSONResponse(client, response);
}

void handleReset(WiFiClient &client) {
  robot_position = 0;
  robot_velocity = 0;
  lqr.integral = 0;
  log_index = 0;
  
  sendJSONResponse(client, "{\"status\":\"reset_complete\"}");
}

void handleEmergencyStop(WiFiClient &client) {
  is_balancing = false;
  balancing_enabled = false;
  manual_left_pwm = 0;
  manual_right_pwm = 0;
  stopMotors();
  sendJSONResponse(client, "{\"status\":\"emergency_stop_activated\"}");
}

void handleBalanceEnable(WiFiClient &client, String postData) {
  DynamicJsonDocument doc(256);
  if (deserializeJson(doc, postData)) {
    client.println("HTTP/1.1 400 Bad Request");
    client.println("Content-type:application/json");
    client.println();
    client.println("{\"error\":\"Invalid JSON\"}");
    return;
  }
  bool enable = false;
  if (doc.containsKey("enable")) {
    if (doc["enable"].is<bool>()) enable = doc["enable"].as<bool>();
    else if (doc["enable"].is<int>()) enable = doc["enable"].as<int>() != 0;
  }
  balancing_enabled = enable;
  if (balancing_enabled) {
    manual_left_pwm = 0;
    manual_right_pwm = 0;
  }
  sendJSONResponse(client, String("{\"status\":\"ok\",\"balancing_enabled\":" ) + (balancing_enabled?"true":"false") + "}");
}

void handleManualDrive(WiFiClient &client, String postData) {
  DynamicJsonDocument doc(256);
  if (deserializeJson(doc, postData)) {
    client.println("HTTP/1.1 400 Bad Request");
    client.println("Content-type:application/json");
    client.println();
    client.println("{\"error\":\"Invalid JSON\"}");
    return;
  }
  String dir = doc["dir"] | String("stop");
  int speed = doc["speed"] | 100;
  speed = constrain(speed, 60, 100);
  int L=0, R=0;
  if (dir == "forward") { L = speed; R = speed; }
  else if (dir == "backward") { L = -speed; R = -speed; }
  else if (dir == "left") { L = -speed; R = speed; }
  else if (dir == "right") { L = speed; R = -speed; }
  else { L = 0; R = 0; }
  manual_left_pwm = L;
  manual_right_pwm = R;
  sendJSONResponse(client, String("{\"status\":\"ok\",\"L\":") + manual_left_pwm + ",\"R\":" + manual_right_pwm + "}");
}

void logData(float timestamp) {
  if (log_index < 100) {
    log_buffer[log_index].timestamp = timestamp;
    log_buffer[log_index].angle = pitch;
    log_buffer[log_index].angular_velocity = pitch_rate;
    log_buffer[log_index].motor_speed = (float)left_motor_speed; // log applied output
    log_buffer[log_index].position = robot_position;
    log_buffer[log_index].velocity = robot_velocity;
    log_buffer[log_index].is_balancing = is_balancing;
    log_index++;
  } else {
    // Circular buffer - overwrite oldest entry
    memmove(&log_buffer[0], &log_buffer[1], sizeof(LogData) * 99);
    log_buffer[99].timestamp = timestamp;
    log_buffer[99].angle = pitch;
    log_buffer[99].angular_velocity = pitch_rate;
    log_buffer[99].motor_speed = (float)left_motor_speed; // log applied output
    log_buffer[99].position = robot_position;
    log_buffer[99].velocity = robot_velocity;
    log_buffer[99].is_balancing = is_balancing;
  }
}

void saveParameters() {
  EEPROM.put(0, params);
}

void loadParameters() {
  TuningParams loaded_params;
  EEPROM.get(0, loaded_params);
  
  // Check if EEPROM data is valid (simple validation)
  if (loaded_params.lqr_K1 > 0 && loaded_params.lqr_K1 < 1000) {
    params = loaded_params;
    // Clamp critical ranges to safe values on load
    if (params.max_angle < 5) params.max_angle = 5;
    if (params.max_angle > 90) params.max_angle = 90;
    if (params.max_motor_speed < 0) params.max_motor_speed = 0;
    if (params.max_motor_speed > 100) params.max_motor_speed = 100;
    if (params.resume_angle < 0) params.resume_angle = 0;
    if (params.resume_angle > params.max_angle) params.resume_angle = min(10.0f, params.max_angle);
  }
  // Otherwise use default values already set
}

// Store HTML in flash and avoid dynamic String assembly
static const char MAIN_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html><head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>BalanceBot</title>
<style>
body{font-family:Arial,Helvetica,sans-serif;margin:16px;background:#f5f5f7;color:#111}
.card{background:#fff;border-radius:8px;box-shadow:0 1px 3px rgba(0,0,0,.12);padding:16px;margin:12px 0}
.grid{display:grid;gap:12px;grid-template-columns:repeat(auto-fit,minmax(180px,1fr))}
.k{font-size:12px;color:#666}.v{font-size:22px;font-weight:700}
button{padding:8px 12px;border:0;border-radius:6px;cursor:pointer}
.p{background:#0d6efd;color:#fff}.s{background:#198754;color:#fff}.w{background:#ffc107;color:#000}.d{background:#dc3545;color:#fff}
input{width:100%;padding:8px;border:1px solid #ddd;border-radius:6px}
.mono{font-family:monospace;white-space:pre;overflow:auto;max-height:300px;background:#fafafa;border:1px solid #eee;padding:8px}
</style>
</head>
<body>
<h2>BalanceBot Control</h2>
<div class="card">
  <div class="grid" id="status"></div>
</div>
<div class="card">
  <div class="grid">
    <div><div class="k">Q_angle</div><input id="kf_Q_angle" type="number" step="0.0001" min="0"></div>
    <div><div class="k">Q_bias</div><input id="kf_Q_bias" type="number" step="0.0001" min="0"></div>
    <div><div class="k">R_measure</div><input id="kf_R_measure" type="number" step="0.001" min="0"></div>
    <div><div class="k">K1</div><input id="lqr_K1" type="number" step="0.1"></div>
    <div><div class="k">K2</div><input id="lqr_K2" type="number" step="0.01"></div>
    <div><div class="k">K3</div><input id="lqr_K3" type="number" step="0.01"></div>
    <div><div class="k">K4</div><input id="lqr_K4" type="number" step="0.01"></div>
  <div><div class="k">Ki</div><input id="lqr_Ki" type="number" step="0.01"></div>
  <div><div class="k">Angle Offset (deg)</div><input id="angle_offset" type="number" step="0.1"></div>
  <div><div class="k">Invert Motors</div><input id="invert_motors" type="checkbox"></div>
    <div><div class="k">Max Angle</div><input id="max_angle" type="number" step="1" min="10" max="90"></div>
    <div><div class="k">Resume Angle</div><input id="resume_angle" type="number" step="0.1" min="0" max="10"></div>
  <div><div class="k">Max Motor Speed</div><input id="max_motor_speed" type="number" step="1" min="0" max="100"></div>
  </div>
  <div style="margin-top:8px">
    <button class="p" onclick="loadParams()">Load</button>
    <button class="s" onclick="saveParams()">Save</button>
  <button class="w" onclick="resetRobot()">Reset</button>
  <button class="w" onclick="zeroAngle()">Zero Angle</button>
    <button class="d" onclick="emergencyStop()">E-Stop</button>
  </div>
  <div class="mono" id="logs"></div>
  <small class="k">Tip: If status doesn't update, hard refresh (Ctrl+Shift+R).</small>
  </div>
<div class="card">
  <h3>Manual Control</h3>
  <div class="grid">
  <div><div class="k">Drive Speed (60-100)</div><input id="drive_speed" type="range" min="60" max="100" step="1" value="100" oninput="qs('speed_val').textContent=this.value"><div class="k">Speed: <span id="speed_val">100</span></div></div>
  </div>
  <div style="display:flex; gap:8px; flex-wrap:wrap; margin-top:8px">
    <button class="s" onclick="setBalancing(true)">Enable Balancing</button>
    <button class="w" onclick="setBalancing(false)">Disable Balancing</button>
    <button class="p" onclick="drive('forward')">Forward</button>
    <button class="p" onclick="drive('backward')">Backward</button>
    <button class="p" onclick="drive('left')">Turn Left</button>
    <button class="p" onclick="drive('right')">Turn Right</button>
    <button class="d" onclick="drive('stop')">Stop</button>
  </div>
  <small class="k">Note: Manual drive is intended for use with balancing disabled. With balancing enabled, manual commands are ignored.</small>
</div>
<script>
function qs(id){return document.getElementById(id)}
async function jget(u){
  const url = u + (u.includes('?')?'&':'?') + 't=' + Date.now();
  const r = await fetch(url,{cache:'no-store'});
  return r.json();
}
async function jpost(u,b){
  const url = u + (u.includes('?')?'&':'?') + 't=' + Date.now();
  const r = await fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b||{}),cache:'no-store'});
  return r.json();
}

async function refreshStatus(){
  try{
    const d=await jget('/api/status');
    const s=document.getElementById('status');
    s.innerHTML=`
      <div><div class='k'>State</div><div class='v'>${d.is_balancing?'BALANCING':'IDLE'}</div></div>
      <div><div class='k'>Angle</div><div class='v'>${d.angle.toFixed(2)}°</div></div>
      <div><div class='k'>Ang Vel</div><div class='v'>${d.angular_velocity.toFixed(2)}°/s</div></div>
      <div><div class='k'>Motor</div><div class='v'>${d.motor_speed.toFixed(0)}</div></div>
  <div><div class='k'>Direction</div><div class='v'>${(d.direction||'stopped').toUpperCase()} ${(d.applied_pwm_left!==undefined&&d.applied_pwm_right!==undefined)?`(L:${Math.abs(d.applied_pwm_left)} R:${Math.abs(d.applied_pwm_right)})`:''}</div></div>
      <div><div class='k'>Pos</div><div class='v'>${d.position.toFixed(2)}</div></div>
      <div><div class='k'>WiFi RSSI</div><div class='v'>${d.wifi_rssi} dBm</div></div>`
  }catch(e){console.log('status err',e)}
}

async function loadParams(){
  const p=await jget('/api/parameters');
  for (const k in p){
    if(qs(k)){
      if(k==='invert_motors') qs(k).checked=!!p[k];
      else qs(k).value=p[k];
    }
  }
}

async function saveParams(){
  const b={};
  const ids=['kf_Q_angle','kf_Q_bias','kf_R_measure','lqr_K1','lqr_K2','lqr_K3','lqr_K4','lqr_Ki','angle_offset','max_angle','resume_angle','max_motor_speed'];
  for(const id of ids){
    const el=qs(id);
    if(!el) continue;
    const v=el.value;
    if(v!=='' && !Number.isNaN(parseFloat(v))) b[id]=parseFloat(v);
  }
  b['invert_motors']=qs('invert_motors').checked?1:0;
  const r=await jpost('/api/parameters',b); alert(r.status||'saved');
}

async function resetRobot(){await jpost('/api/reset',{});}
async function zeroAngle(){await jpost('/api/zero_angle',{});}
async function emergencyStop(){await jpost('/api/emergency_stop',{});}

async function setBalancing(en){
  await jpost('/api/balance_enable',{enable: !!en});
}
async function drive(dir){
  const s=parseInt(qs('drive_speed').value,10);
  const speed=Math.max(60,Math.min(255,isNaN(s)?100:s));
  await jpost('/api/manual_drive',{dir, speed});
}

async function refreshLogs(){
  const d=await jget('/api/logs');
  const L=d.logs||[]; let t='time\tangle\tangVel\tmotor\tpos\tvel\tstate\n';
  for(const e of L){t+=`${e.timestamp.toFixed(2)}\t${e.angle.toFixed(2)}\t${e.angular_velocity.toFixed(2)}\t${e.motor_speed.toFixed(0)}\t${e.position.toFixed(2)}\t${e.velocity.toFixed(2)}\t${e.is_balancing?'BAL':'FALL'}\n`}
  qs('logs').textContent=t;
}

loadParams(); refreshStatus(); refreshLogs();
setInterval(refreshStatus,200);
setInterval(refreshLogs,2000);
</script>
</body></html>)HTML";

const char* getMainPagePtr(){ return MAIN_PAGE; }
size_t getMainPageLength(){ return sizeof(MAIN_PAGE) - 1; }