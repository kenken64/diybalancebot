// debug_utils.h - Add these functions to your main code for debugging

// Debug flags - set to true to enable specific debugging
bool DEBUG_SENSORS = false;
bool DEBUG_KALMAN = false;  
bool DEBUG_CONTROL = false;
bool DEBUG_MOTORS = false;
bool DEBUG_TIMING = false;

// Performance monitoring
unsigned long loop_count = 0;
unsigned long max_loop_time = 0;
unsigned long total_loop_time = 0;

// Sensor calibration
float accel_offset_x = 0, accel_offset_y = 0, accel_offset_z = 0;
float gyro_offset_x = 0, gyro_offset_y = 0, gyro_offset_z = 0;
bool calibration_complete = false;

// Test mode variables  
enum TestMode {
  NORMAL_OPERATION,
  SENSOR_TEST,
  MOTOR_TEST,
  KALMAN_TEST,
  STEP_RESPONSE_TEST,
  MANUAL_CONTROL
};

TestMode current_test_mode = NORMAL_OPERATION;

void calibrateSensors() {
  Serial.println("Starting sensor calibration...");
  Serial.println("Keep robot still and upright!");
  
  float accel_sum_x = 0, accel_sum_y = 0, accel_sum_z = 0;
  float gyro_sum_x = 0, gyro_sum_y = 0, gyro_sum_z = 0;
  int samples = 1000;
  
  for (int i = 0; i < samples; i++) {
    readMPU6050();
    
    accel_sum_x += accelX;
    accel_sum_y += accelY; 
    accel_sum_z += accelZ;
    
    gyro_sum_x += gyroX;
    gyro_sum_y += gyroY;
    gyro_sum_z += gyroZ;
    
    if (i % 100 == 0) {
      Serial.print("Calibration progress: ");
      Serial.print((i * 100) / samples);
      Serial.println("%");
    }
    
    delay(5);
  }
  
  // Calculate offsets
  accel_offset_x = accel_sum_x / samples;
  accel_offset_y = accel_sum_y / samples;
  accel_offset_z = (accel_sum_z / samples) - 1.0; // Account for gravity
  
  gyro_offset_x = gyro_sum_x / samples;
  gyro_offset_y = gyro_sum_y / samples;
  gyro_offset_z = gyro_sum_z / samples;
  
  calibration_complete = true;
  
  Serial.println("Calibration complete!");
  Serial.println("Offsets:");
  Serial.print("Accel: "); Serial.print(accel_offset_x); Serial.print(", ");
  Serial.print(accel_offset_y); Serial.print(", "); Serial.println(accel_offset_z);
  Serial.print("Gyro: "); Serial.print(gyro_offset_x); Serial.print(", ");
  Serial.print(gyro_offset_y); Serial.print(", "); Serial.println(gyro_offset_z);
}

void readMPU6050Calibrated() {
  readMPU6050(); // Call original function
  
  if (calibration_complete) {
    // Apply calibration offsets
    accelX -= accel_offset_x;
    accelY -= accel_offset_y;
    accelZ -= accel_offset_z;
    
    gyroX -= gyro_offset_x;
    gyroY -= gyro_offset_y;
    gyroZ -= gyro_offset_z;
  }
}

void debugSensors() {
  if (!DEBUG_SENSORS) return;
  
  static unsigned long last_debug = 0;
  if (millis() - last_debug < 500) return; // Debug every 500ms
  
  Serial.println("=== SENSOR DEBUG ===");
  Serial.print("Raw Accel: X="); Serial.print(accelX, 4);
  Serial.print(" Y="); Serial.print(accelY, 4);
  Serial.print(" Z="); Serial.println(accelZ, 4);
  
  Serial.print("Raw Gyro: X="); Serial.print(gyroX, 4);
  Serial.print(" Y="); Serial.print(gyroY, 4);
  Serial.print(" Z="); Serial.println(gyroZ, 4);
  
  // Calculate pitch from accelerometer for comparison
  float accel_pitch = atan2(accelY, sqrt(accelX*accelX + accelZ*accelZ)) * RAD_TO_DEG;
  Serial.print("Accel Pitch: "); Serial.println(accel_pitch, 2);
  Serial.print("Filtered Pitch: "); Serial.println(pitch, 2);
  Serial.print("Pitch Rate: "); Serial.println(pitch_rate, 2);
  
  last_debug = millis();
}

void debugKalman() {
  if (!DEBUG_KALMAN) return;
  
  static unsigned long last_debug = 0;
  if (millis() - last_debug < 200) return;
  
  Serial.println("=== KALMAN DEBUG ===");
  Serial.print("Angle: "); Serial.println(kf.angle, 4);
  Serial.print("Bias: "); Serial.println(kf.bias, 4);
  Serial.print("Rate: "); Serial.println(kf.rate, 4);
  Serial.print("P[0][0]: "); Serial.println(kf.P[0][0], 6);
  Serial.print("P[1][1]: "); Serial.println(kf.P[1][1], 6);
  Serial.print("K[0]: "); Serial.println(kf.K[0], 6);
  Serial.print("K[1]: "); Serial.println(kf.K[1], 6);
  
  last_debug = millis();
}

void debugControl() {
  if (!DEBUG_CONTROL) return;
  
  static unsigned long last_debug = 0;
  if (millis() - last_debug < 100) return;
  
  Serial.println("=== CONTROL DEBUG ===");
  Serial.print("Angle Error: "); Serial.println(pitch - lqr.setpoint, 4);
  Serial.print("Angular Vel: "); Serial.println(pitch_rate, 4);
  Serial.print("Position: "); Serial.println(robot_position, 4);
  Serial.print("Velocity: "); Serial.println(robot_velocity, 4);
  Serial.print("Integral: "); Serial.println(lqr.integral, 4);
  Serial.print("Motor Speed: "); Serial.println(motor_speed, 2);
  Serial.print("Balancing: "); Serial.println(is_balancing ? "YES" : "NO");
  
  last_debug = millis();
}

void debugMotors() {
  if (!DEBUG_MOTORS) return;
  
  static unsigned long last_debug = 0;
  if (millis() - last_debug < 300) return;
  
  Serial.println("=== MOTOR DEBUG ===");
  Serial.print("Commanded Speed: "); Serial.println(motor_speed, 2);
  Serial.print("Left Motor: "); Serial.println(left_motor_speed);
  Serial.print("Right Motor: "); Serial.println(right_motor_speed);
  
  // Read actual PWM values
  Serial.print("Left PWM Pin: "); Serial.println(analogRead(MOTOR_LEFT_PWM));
  Serial.print("Right PWM Pin: "); Serial.println(analogRead(MOTOR_RIGHT_PWM));
  
  last_debug = millis();
}

void debugTiming() {
  if (!DEBUG_TIMING) return;
  
  static unsigned long last_debug = 0;
  if (millis() - last_debug < 1000) return; // Every second
  
  float avg_loop_time = (float)total_loop_time / loop_count;
  Serial.println("=== TIMING DEBUG ===");
  Serial.print("Loop Count: "); Serial.println(loop_count);
  Serial.print("Average Loop Time: "); Serial.print(avg_loop_time); Serial.println(" us");
  Serial.print("Max Loop Time: "); Serial.print(max_loop_time); Serial.println(" us");
  Serial.print("Target Loop Time: "); Serial.print(SAMPLE_TIME * 1000000); Serial.println(" us");
  
  if (avg_loop_time > SAMPLE_TIME * 1000000 * 1.1) {
    Serial.println("WARNING: Loop time exceeding target!");
  }
  
  // Reset counters
  loop_count = 0;
  total_loop_time = 0;
  max_loop_time = 0;
  
  last_debug = millis();
}

void runSensorTest() {
  Serial.println("=== SENSOR TEST MODE ===");
  Serial.println("Commands: 'c' = calibrate, 'r' = raw data, 'n' = normal mode");
  
  while (current_test_mode == SENSOR_TEST) {
    if (Serial.available()) {
      char cmd = Serial.read();
      if (cmd == 'c') {
        calibrateSensors();
      } else if (cmd == 'r') {
        DEBUG_SENSORS = !DEBUG_SENSORS;
        Serial.print("Raw data debug: "); 
        Serial.println(DEBUG_SENSORS ? "ON" : "OFF");
      } else if (cmd == 'n') {
        current_test_mode = NORMAL_OPERATION;
        DEBUG_SENSORS = false;
        return;
      }
    }
    
    readMPU6050Calibrated();
    debugSensors();
    delay(100);
  }
}

void runMotorTest() {
  Serial.println("=== MOTOR TEST MODE ===");
  Serial.println("Commands: '+' = increase speed, '-' = decrease, 's' = stop, 'n' = normal mode");
  
  int test_speed = 0;
  
  while (current_test_