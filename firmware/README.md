# 🤖 Self-Balancing Robot Tuning Guide

## Step-by-Step Implementation and Verification

### Phase 1: Hardware Setup and Basic Testing

#### 1.1 Hardware Connections
```
Arduino Uno R4 WiFi Connections:

MPU6050:
- VCC → 3.3V
- GND → GND  
- SDA → A4 (Pin 18)
- SCL → A5 (Pin 19)
- INT → Pin 2 (Interrupt pin)

L298N Motor Driver:
- VCC → 5V (or external 7-12V for motors)
- GND → GND
- IN1 → Pin 4 (Left motor direction 1)
- IN2 → Pin 5 (Left motor direction 2) 
- IN3 → Pin 7 (Right motor direction 1)
- IN4 → Pin 8 (Right motor direction 2)
- ENA → Pin 3 (Left motor PWM)
- ENB → Pin 6 (Right motor PWM)

Motors:
- Left motor to OUT1, OUT2
- Right motor to OUT3, OUT4
```

#### 1.2 Initial Hardware Verification

**Test 1: MPU6050 Communication**
```cpp
// Add to setup() for testing
Serial.println("Testing MPU6050...");
for(int i = 0; i < 10; i++) {
  readMPU6050();
  Serial.print("Accel X: "); Serial.print(accelX);
  Serial.print(" Y: "); Serial.print(accelY); 
  Serial.print(" Z: "); Serial.println(accelZ);
  delay(100);
}
```

**Test 2: Motor Response**
```cpp
// Add to setup() for testing motors
Serial.println("Testing motors...");
setMotorSpeeds(100);  // Forward
delay(1000);
setMotorSpeeds(-100); // Backward  
delay(1000);
stopMotors();
```

**Test 3: WiFi Connection**
- Monitor serial output for successful WiFi connection
- Access the web interface at the displayed IP address

### Phase 2: Kalman Filter Tuning

#### 2.1 Understanding Kalman Filter Parameters

**Q_angle (Process noise - angle)**: How much you trust the gyroscope
- **Start with**: 0.001
- **Increase if**: Angle estimation is too smooth/slow to respond
- **Decrease if**: Angle estimation is too noisy
- **Range**: 0.0001 to 0.01

**Q_bias (Process noise - bias)**: How quickly gyro bias can change  
- **Start with**: 0.003
- **Increase if**: Gyro drift correction is too slow
- **Decrease if**: Bias estimation is unstable
- **Range**: 0.001 to 0.01

**R_measure (Measurement noise)**: How much you trust the accelerometer
- **Start with**: 0.03
- **Increase if**: Accelerometer readings are noisy (robot vibrates)
- **Decrease if**: Angle estimation reacts too slowly to tilts
- **Range**: 0.01 to 0.1

#### 2.2 Kalman Filter Tuning Procedure

1. **Start with default values** and observe angle estimation on web interface
2. **Manually tilt the robot** and observe response:
   - Should smoothly follow tilts without excessive noise
   - Should return to zero when upright
3. **Adjust parameters** one at a time:
   - If angle is noisy → Increase R_measure
   - If angle is sluggish → Decrease R_measure  
   - If there's drift → Adjust Q_bias
   - If response is too slow → Increase Q_angle

### Phase 3: Basic Balance Testing

#### 3.1 Safety Setup
- **Always test with the robot supported** (hand-held or on a stand)
- Set reasonable limits:
  - max_angle: 30° (initially)
  - max_motor_speed: 150 (initially)

#### 3.2 Initial Balance Verification

**Test the basic control loop:**
1. Hold robot at 0° (upright) → motors should be stopped
2. Tilt robot forward → motors should spin to counteract (move robot forward)
3. Tilt robot backward → motors should spin opposite direction

**Expected motor response:**
- Forward tilt (positive angle) → Positive motor speed (forward motion)
- Backward tilt (negative angle) → Negative motor speed (backward motion)

### Phase 4: LQR Controller Tuning

#### 4.1 Understanding LQR Gains

**K1 (Angle gain)**: Primary balancing control
- **Start with**: 45.0
- **Increase if**: Robot doesn't respond enough to tilts
- **Decrease if**: Robot oscillates or is too aggressive
- **Range**: 10.0 to 100.0

**K2 (Angular velocity gain)**: Damping control
- **Start with**: 1.8  
- **Increase if**: Robot oscillates (adds damping)
- **Decrease if**: Robot is too sluggish
- **Range**: 0.5 to 5.0

**K3 (Position gain)**: Keeps robot in place
- **Start with**: 0.8
- **Increase if**: Robot drifts away continuously  
- **Decrease if**: Robot oscillates back and forth
- **Range**: 0.1 to 2.0

**K4 (Velocity gain)**: Velocity damping
- **Start with**: 0.15
- **Increase if**: Robot has velocity oscillations
- **Decrease if**: Robot can't move when needed
- **Range**: 0.05 to 0.5

**Ki (Integral gain)**: Eliminates steady-state error
- **Start with**: 0.1
- **Increase if**: Robot has constant tilt offset
- **Decrease if**: Robot oscillates slowly
- **Range**: 0.0 to 0.5

#### 4.2 LQR Tuning Procedure

**Step 1: Start with only angle control**
1. Set K2, K3, K4, Ki to 0.0
2. Adjust K1 until robot can roughly balance when held
3. Typical starting value: K1 = 30-60

**Step 2: Add angular velocity damping**
1. Gradually increase K2 from 0
2. Stop when oscillations are minimized
3. Typical value: K2 = 1.0-3.0

**Step 3: Add position control**
1. Gradually increase K3 from 0
2. Robot should return to starting position
3. Typical value: K3 = 0.5-1.5

**Step 4: Add velocity damping**
1. Gradually increase K4 from 0
2. Should smooth out movement
3. Typical value: K4 = 0.1-0.3

**Step 5: Add integral control**
1. Add Ki if there's steady-state angle error
2. Start very small: Ki = 0.01
3. Increase until offset is eliminated

### Phase 5: Physical Robot Testing

#### 5.1 Progressive Testing Stages

**Stage 1: Supported Testing**
- Hold robot and verify control responses
- Check motor directions match expected behavior
- Verify angle readings are correct

**Stage 2: Constrained Testing** 
- Use a safety line or rail to prevent falls
- Allow robot to balance with limited movement
- Fine-tune K1 and K2 gains

**Stage 3: Free Balancing**
- Start with conservative gains
- Gradually increase performance
- Monitor for instability

#### 5.2 Common Issues and Solutions

**Robot falls immediately:**
- Check motor directions (swap motor wires if needed)
- Verify angle measurement (0° should be upright)
- Increase K1 gain
- Check for mechanical issues

**Robot oscillates back and forth:**
- Increase K2 (angular velocity damping)
- Decrease K1 if too aggressive
- Check for mechanical backlash

**Robot drifts away:**
- Increase K3 (position gain)
- Check wheel slippage
- Verify position estimation

**Robot has steady-state tilt:**
- Increase Ki (integral gain)
- Check for mechanical imbalance
- Verify sensor mounting

### Phase 6: Advanced Tuning

#### 6.1 Performance Optimization

**For better disturbance rejection:**
- Slightly increase K1 and K2
- Add small amount of Ki

**For smoother operation:**
- Decrease K1 slightly
- Increase K2 for more damping
- Fine-tune Kalman filter R_measure

**For faster response:**
- Increase K1 and K2 proportionally
- Decrease Kalman R_measure slightly

#### 6.2 Web Interface Tuning

**Real-time monitoring:**
- Watch angle and motor speed plots
- Look for smooth, stable responses
- Monitor for oscillations or drift

**Parameter adjustment:**
- Make small changes (10-20% at a time)
- Test each change thoroughly
- Save successful configurations

**Logging analysis:**
- Review log data for patterns
- Look for consistent steady-state errors
- Identify instability sources

### Phase 7: Validation Tests

#### 7.1 Performance Tests

**Stability Test:**
- Robot should balance for 60+ seconds without falling
- Monitor angle deviation (should stay within ±5°)

**Disturbance Rejection:**
- Gently push robot and observe recovery
- Should return to upright position smoothly

**Position Holding:**
- Robot should not drift significantly over time
- Position error should remain bounded

**Response Test:**
- Manually tilt and release
- Should recover quickly without overshooting

#### 7.2 Safety Verification

**Fall Detection:**
- Verify robot stops motors when tilted beyond max_angle
- Test emergency stop functionality

**Motor Limits:**
- Confirm motor speeds never exceed max_motor_speed
- Check for proper PWM limiting

**Electrical Safety:**
- Monitor current draw
- Check for overheating
- Verify proper grounding

### Troubleshooting Guide

#### Sensor Issues
- **No MPU6050 data**: Check I2C connections (SDA/SCL)
- **Noisy readings**: Add capacitors, check power supply
- **Wrong orientation**: Verify sensor mounting direction

#### Motor Issues  
- **Motors don't spin**: Check L298N connections and power
- **Wrong direction**: Swap motor wire pairs
- **Insufficient torque**: Check motor voltage, reduce load

#### Control Issues
- **Unstable**: Reduce gains, increase damping
- **Too slow**: Increase angle gain (K1)  
- **Oscillations**: Increase angular velocity gain (K2)

#### WiFi Issues
- **Connection fails**: Check credentials, signal strength
- **Web interface slow**: Reduce update frequency
- **Disconnections**: Add reconnection logic

### Optimal Parameter Ranges

Based on typical self-balancing robots:

```
Kalman Filter:
- Q_angle: 0.001 - 0.005
- Q_bias: 0.002 - 0.008  
- R_measure: 0.02 - 0.08

LQR Controller:
- K1: 30 - 80
- K2: 1.0 - 4.0
- K3: 0.3 - 1.5
- K4: 0.08 - 0.25
- Ki: 0.0 - 0.3

Safety:
- max_angle: 25 - 35°
- max_motor_speed: 200 - 255
```

### Final Verification Checklist

- [ ] Robot balances stably for 60+ seconds
- [ ] Recovers from small disturbances  
- [ ] Maintains approximate position
- [ ] Web interface shows stable readings
- [ ] Emergency stop functions properly
- [ ] Parameters saved to EEPROM
- [ ] No excessive current draw or heating
- [ ] Smooth motor operation without jerking

Remember: Tuning is an iterative process. Start conservative and gradually improve performance while maintaining stability!


# 🧪 Self-Balancing Robot Testing Protocol

## Pre-Testing Checklist

### Hardware Verification
- [ ] All connections match the wiring diagram
- [ ] MPU6050 INT pin connected to Arduino pin 2
- [ ] L298N power supply adequate (7-12V recommended)
- [ ] Motor direction verified (should spin same direction for forward)
- [ ] Arduino Uno R4 WiFi powered and programmed
- [ ] Serial monitor working at 115200 baud

### Software Verification
- [ ] Code compiles without errors
- [ ] WiFi credentials updated in code
- [ ] PlatformIO libraries installed correctly

## Phase 1: Basic Hardware Tests

### Test 1: Serial Communication
```
Expected Output:
- "Self-balancing robot initialized!"
- WiFi connection status
- IP address displayed
```

**Actions:**
1. Upload code to Arduino
2. Open Serial Monitor (115200 baud)
3. Reset Arduino
4. Verify startup messages

**Pass Criteria:** ✅ All startup messages appear correctly

---

### Test 2: MPU6050 Communication
```cpp
// Add this temporary code to setup() for testing
Serial.println("Testing MPU6050...");
for(int i = 0; i < 10; i++) {
  readMPU6050();
  Serial.print("Accel: X="); Serial.print(accelX, 3);
  Serial.print(" Y="); Serial.print(accelY, 3);
  Serial.print(" Z="); Serial.println(accelZ, 3);
  Serial.print("Gyro: X="); Serial.print(gyroX, 3);
  Serial.print(" Y="); Serial.print(gyroY, 3);
  Serial.print(" Z="); Serial.println(gyroZ, 3);
  Serial.println("---");
  delay(500);
}
```

**Actions:**
1. Keep robot stationary and upright
2. Observe sensor readings
3. Gently tilt robot and observe changes

**Pass Criteria:** 
- ✅ Accel Z ≈ 1.0 when upright
- ✅ Accel X, Y ≈ 0 when upright  
- ✅ Gyro values ≈ 0 when stationary
- ✅ Values change smoothly when tilted

---

### Test 3: MPU6050 Interrupt
**Actions:**
1. Monitor Serial output for interrupt activity
2. Tilt robot to generate motion

**Pass Criteria:**
- ✅ "MPU6050 interrupt configured" message appears
- ✅ Data updates consistently at ~100Hz

---

### Test 4: Motor Direction Test
```cpp
// Add this temporary code to setup() for testing
Serial.println("Testing motor directions...");
Serial.println("Left motor forward");
setMotorSpeeds(100);
delay(2000);
Serial.println("Right motor forward"); 
setMotorSpeeds(-100);
delay(2000);
stopMotors();
Serial.println("Motor test complete");
```

**Actions:**
1. Ensure robot is safely supported or secured
2. Observe motor rotation directions
3. Note which direction is "forward" for each motor

**Pass Criteria:**
- ✅ Both motors spin in correct direction for forward movement
- ✅ Motors stop completely when commanded
- ✅ No excessive current draw or heating

---

### Test 5: WiFi and Web Interface
**Actions:**
1. Connect to the same WiFi network as Arduino
2. Navigate to the IP address shown in Serial Monitor
3. Verify web interface loads correctly

**Pass Criteria:**
- ✅ Web page loads without errors
- ✅ Real-time status updates visible
- ✅ Parameter controls respond
- ✅ Emergency stop button works

## Phase 2: Sensor Calibration and Filtering

### Test 6: Sensor Calibration
**Actions:**
1. Place robot in perfectly upright position
2. Keep completely still for calibration period
3. Verify calibration values are reasonable

**Pass Criteria:**
- ✅ Gyro offsets typically < 2.0 deg/s
- ✅ Accel X,Y offsets typically < 0.1g
- ✅ Accel Z offset ≈ 0 (after gravity compensation)

---

### Test 7: Kalman Filter Response
**Actions:**
1. Start with default Kalman parameters
2. Manually tilt robot slowly (±30°)
3. Observe filtered angle response on web interface

**Test Scenarios:**
- **Slow tilt (2 sec to 30°):** Filter should follow smoothly
- **Fast tilt (0.5 sec to 30°):** Filter should respond quickly
- **Vibration test:** Shake robot gently, filter should be smooth
- **Step response:** Quick tilt and hold, should settle within 1 second

**Pass Criteria:**
- ✅ Angle readings follow actual tilt accurately
- ✅ No excessive noise in angle estimates
- ✅ Fast response to real motion
- ✅ Good rejection of vibration

## Phase 3: Control System Testing

### Test 8: Open-Loop Motor Response
```cpp
// Temporarily modify calculateLQR() to return fixed values
float calculateLQR(float angle, float angular_velocity, float position, float velocity) {
  // Test different motor speeds
  static int test_counter = 0;
  test_counter++;
  
  if (test_counter < 100) return 50;        // Forward
  else if (test_counter < 200) return -50;  // Backward  
  else if (test_counter < 300) return 100;  // Faster forward
  else { test_counter = 0; return 0; }      // Stop
}
```

**Actions:**
1. Support robot safely (hand-hold or test stand)
2. Enable balancing mode
3. Observe motor response patterns

**Pass Criteria:**
- ✅ Motors respond to control commands
- ✅ Direction changes work correctly
- ✅ Speed changes are smooth

---

### Test 9: Proportional Control Only
```cpp
// Modify LQR to test P-control only
float calculateLQR(float angle, float angular_velocity, float position, float velocity) {
  float angle_error = angle - lqr.setpoint;
  return -params.lqr_K1 * angle_error;  // Only proportional term
}
```

**Actions:**
1. Start with K1 = 20
2. Support robot and tilt ±10°
3. Observe motor response direction and magnitude
4. Gradually increase K1 until response is adequate

**Pass Criteria:**
- ✅ Forward tilt → positive motor speed (forward motion)
- ✅ Backward tilt → negative motor speed (backward motion)
- ✅ Proportional response (larger tilt → larger response)
- ✅ Stable oscillation around balance point

---

### Test 10: Damping Addition
```cpp
// Add derivative term to P-control
float calculateLQR(float angle, float angular_velocity, float position, float velocity) {
  float angle_error = angle - lqr.setpoint;
  return -(params.lqr_K1 * angle_error + params.lqr_K2 * angular_velocity);
}
```

**Actions:**
1. Use successful K1 from previous test
2. Start with K2 = 0.5
3. Gradually increase K2 while testing
4. Look for reduction in oscillations

**Pass Criteria:**
- ✅ Oscillations reduced compared to P-only control
- ✅ System more stable and responsive
- ✅ No excessive damping (sluggish response)

## Phase 4: Progressive Balance Testing

### Test 11: Supported Balance Test
**Setup:** Support robot with hands or test fixture, allowing limited movement

**Actions:**
1. Use tuned K1 and K2 from previous tests
2. Set K3 = K4 = Ki = 0
3. Hold robot near balance point
4. Release briefly and observe self-correction

**Pass Criteria:**
- ✅ Robot actively tries to return to upright position
- ✅ Control response is in correct direction
- ✅ No violent oscillations or runaway behavior

---

### Test 12: Constrained Free Balance
**Setup:** Use safety line, rail, or confined area to prevent robot from moving far

**Actions:**
1. Start with conservative gains (reduce K1 by 20% if needed)
2. Release robot to balance freely
3. Observe balance duration and stability
4. Gradually increase gains for better performance

**Initial Parameters:**
- K1: 30-40 (angle gain)
- K2: 1.0-2.0 (angular velocity damping)
- K3: 0 (position - disabled initially)
- K4: 0 (velocity - disabled initially)
- Ki: 0 (integral - disabled initially)

**Pass Criteria:**
- ✅ Robot balances for 10+ seconds without falling
- ✅ Recovers from small disturbances
- ✅ Oscillations are controlled and damped

---

### Test 13: Position Control Addition
**Actions:**
1. Start with successful balance from Test 12
2. Gradually increase K3 from 0 to 0.5
3. Observe if robot returns to starting position
4. Adjust if robot oscillates back and forth

**Pass Criteria:**
- ✅ Robot maintains approximate position
- ✅ Returns toward starting point after disturbances
- ✅ No sustained back-and-forth oscillation

---

### Test 14: Full LQR Controller
**Actions:**
1. Add small K4 (0.1-0.2) for velocity damping
2. Add small Ki (0.05-0.1) only if steady-state error exists
3. Fine-tune all parameters for optimal performance

**Final Tuning Parameters (typical ranges):**
- K1: 30-60 (main balance control)
- K2: 1.0-3.0 (angular damping)
- K3: 0.3-1.0 (position control)
- K4: 0.1-0.3 (velocity damping)
- Ki: 0-0.2 (integral, if needed)

## Phase 5: Performance Validation

### Test 15: Endurance Test
**Duration:** 5 minutes continuous balancing

**Pass Criteria:**
- ✅ Robot balances continuously without falling
- ✅ No component overheating
- ✅ Stable performance throughout test
- ✅ Battery/power consumption acceptable

---

### Test 16: Disturbance Rejection
**Test Scenarios:**
1. **Gentle push:** Light finger push (1-2N force)
2. **Floor vibration:** Tap the surface robot is on
3. **Load change:** Add/remove small weight (50-100g)
4. **External tilt:** Tilt the surface slightly

**Pass Criteria:**
- ✅ Recovers from all disturbances within 2-3 seconds
- ✅ Returns to upright position
- ✅ No instability or oscillations after disturbance

---

### Test 17: Parameter Sensitivity
**Actions:**
1. Record optimal parameter set
2. Vary each parameter ±20% individually
3. Test balance performance with each change
4. Document sensitivity of each parameter

**Expected Results:**
- K1: High sensitivity - small changes significantly affect balance
- K2: Medium sensitivity - affects oscillation damping
- K3, K4: Lower sensitivity - fine-tuning parameters
- Ki: Very low sensitivity - often not needed

---

### Test 18: Web Interface Validation
**Actions:**
1. Test real-time parameter adjustment during balancing
2. Verify emergency stop works immediately
3. Check data logging and plotting functionality
4. Test parameter save/load from EEPROM

**Pass Criteria:**
- ✅ Parameters update in real-time
- ✅ Emergency stop immediately halts motors
- ✅ Logging captures accurate data
- ✅ Saved parameters persist after reboot

## Phase 6: Final System Validation

### Test 19: Robustness Test
**Scenarios:**
1. Start from various initial angles (±15°)
2. Test on different surfaces (smooth, slightly rough)
3. Test with low battery conditions
4. Test after extended operation (thermal effects)

**Pass Criteria:**
- ✅ Consistent performance across all scenarios
- ✅ Graceful degradation if any issues
- ✅ No unexpected failures or instabilities

---

### Test 20: Documentation and Handoff
**Deliverables:**
1. Final parameter set documented
2. Performance characteristics recorded
3. Operating instructions created
4. Troubleshooting guide prepared

## Troubleshooting Quick Reference

### Robot Falls Immediately
- [ ] Check motor directions (may need to swap wires)
- [ ] Verify angle measurement (0° = upright)
- [ ] Increase K1 gain
- [ ] Check for mechanical binding

### Oscillations
- [ ] Increase K2 (angular velocity damping)
- [ ] Reduce K1 if too aggressive
- [ ] Check for mechanical backlash
- [ ] Verify timing loop consistency

### Drifting Away
- [ ] Increase K3 (position control)
- [ ] Check wheel slippage
- [ ] Verify position estimation
- [ ] Check for uneven motor responses

### Poor Disturbance Rejection
- [ ] Increase K1 and K2 proportionally
- [ ] Add Ki for steady-state error correction
- [ ] Check mechanical stiffness
- [ ] Verify sensor noise levels

### Web Interface Issues
- [ ] Check WiFi signal strength
- [ ] Verify JSON formatting in API calls
- [ ] Monitor for memory leaks
- [ ] Restart ESP if connection problems persist

## Success Metrics

**Minimum Performance Requirements:**
- Balance duration: 60+ seconds
- Recovery time from disturbance: <3 seconds
- Angle deviation: ±5° during normal operation
- Position drift: <50cm over 1 minute
- Web interface response: <500ms for parameter updates

**Excellent Performance Targets:**
- Balance duration: 10+ minutes
- Recovery time: <1 second
- Angle deviation: ±2°
- Position drift: <20cm over 1 minute
- Web interface response: <200ms

Remember: Tuning is iterative! Don't expect perfect results immediately. Each