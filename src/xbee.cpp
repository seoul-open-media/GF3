#include "xbee.h"
#include "motor_control.h"
#include "display.h"
#include "config.h"
#include <Moteus.h>

// External declarations from main.cpp
extern Moteus* motors[14];
extern Moteus::PositionMode::Format position_fmt;
extern ACAN2517FD can_bus1;
extern bool bus1_ok;

// XBee control state
bool xbeeControlActive = false;

// XBee raw data values (0~255) for display
uint8_t xbeeRawM1 = 0;      // data[0] - M1 position
uint8_t xbeeRawShoulderX = 0; // data[2] - M2/M3 Axis X
uint8_t xbeeRawShoulderY = 0; // data[3] - M2/M3 Axis Y
uint8_t xbeeRawElbowVel = 0; // data[7] - M4/M5 velocity raw
uint8_t xbeeRawM6 = 0;      // data[8] - M6 position

// Target positions for all 14 motors (in revolutions)
float motorTargets[14] = {0};
float motorVelocities[14] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
bool motorSettled[14] = {false};

// M4, M5 Differential Joint - Left Elbow (Axis1, Axis2)
float cachedM4M5_Axis1 = 0.0;
float cachedM4M5_Axis2 = 0.0;
float cachedM4M5_Axis1_Target = 0.0;
float cachedM4M5_Axis2_Target = 0.0;

// M2, M3 Differential Joint - Left Shoulder (AxisX, AxisY)
float cachedM2M3_AxisX = 0.0;
float cachedM2M3_AxisY = 0.0;
float cachedM2M3_AxisX_Target = 0.0;
float cachedM2M3_AxisY_Target = 0.0;

// Parse M1 (Left Shoulder Z) command from XBee data
void parseM1Command(const uint8_t* data) {
  // SAFETY: Constrain to ±90° (±0.25 rev) to prevent mechanical damage
  float m1_target = 0.25f - (data[0] / 255.0f) * 0.5f;  // 0.25 → -0.25 rev (+90°→-90°)
  motorTargets[0] = constrain(m1_target, -0.25f, 0.25f);
  
  // Quadratic curve for smoother low-speed control
  float m1_vel_norm = data[1] / 255.0f;
  motorVelocities[0] = 0.15f + m1_vel_norm * m1_vel_norm * 7.35f; // 0.15 ~ 7.5 rev/s
}

// Parse Left Shoulder Differential (M2/M3) command from XBee data
void parseShoulderCommand(const uint8_t* data) {
  // Store raw values for debugging
  xbeeRawShoulderX = 255 - data[2];  // Invert X axis for intuitive control
  xbeeRawShoulderY = 255 - data[3];
  
  // X,Y -60° ~ +60° (swapped: data[2]→Axis2, data[3]→Axis1)
  motorTargets[1] = ((xbeeRawShoulderY / 255.0) * 120.0 - 60.0) / 360.0;  // Axis1 ← data[3] (Y)
  motorTargets[2] = ((xbeeRawShoulderX / 255.0) * 120.0 - 60.0) / 360.0;  // Axis2 ← data[2] (X)
  
  // Quadratic curve for smoother low-speed control
  float ls_vel_norm = data[4] / 255.0;
  motorVelocities[1] = motorVelocities[2] = 0.1 + ls_vel_norm * ls_vel_norm * 4.9; // 0.1 ~ 5.0 rev/s
}

// Parse Left Elbow Differential (M4/M5) command from XBee data
void parseElbowCommand(const uint8_t* data) {
  // Axis1: -60° ~ +60° (-0.1667 ~ +0.1667 rev)
  // Axis2: 0° ~ +100° (0 ~ +0.2778 rev)
  motorTargets[3] = ((data[6] / 255.0) * 120.0 - 60.0) / 360.0;  // Axis1: -60~+60°
  motorTargets[4] = (data[5] / 255.0) * 0.2778;  // Axis2: 0~100°
  
  // Quadratic curve for smoother low-speed control
  float le_vel_norm = data[7] / 255.0;
  xbeeRawElbowVel = data[7];
  motorVelocities[3] = motorVelocities[4] = 0.1 + le_vel_norm * le_vel_norm * 4.9; // 0.1 ~ 5.0 rev/s
}

// Parse M6 (Left Wrist X) command from XBee data
void parseM6Command(const uint8_t* data) {
  // SAFETY: Constrain to ±90° (±0.25 rev) to prevent mechanical damage
  float m6_target = 0.25 - (data[8] / 255.0) * 0.5;  // 0.25 to -0.25 rev (+90°~-90°)
  motorTargets[5] = constrain(m6_target, -0.25, 0.25);
  motorVelocities[5] = 0.1 + (data[9] / 255.0) * 4.9;
}

void initXBee() {
  // Initialize Serial4 for XBee communication
  Serial4.begin(XBEE_BAUD);
  delay(100); // Give Serial4 time to initialize
}

void updateXBee() {
  // Debug: Show if data is available
  static unsigned long lastDebugTime = 0;
  unsigned long currentTime = millis();
  
  if (Serial4.available() > 0 && (currentTime - lastDebugTime > 1000)) {
    // XBee buffer debug disabled to reduce noise
    lastDebugTime = currentTime;
  }
  
  // Look for header bytes 0xFF 0xFF
  static bool foundFirstHeader = false;
  
  while (Serial4.available() > 0) {
    uint8_t byte = Serial4.peek();
    
    // Looking for first 0xFF
    if (!foundFirstHeader) {
      if (byte == 0xFF) {
        foundFirstHeader = true;
        Serial4.read(); // Consume first header
        return; // Wait for more data
      } else {
        Serial4.read(); // Discard non-header byte
        continue;
      }
    }
    
    // Looking for second 0xFF and full packet (26 bytes: 2 header + 23 data + 1 end)
    if (foundFirstHeader && Serial4.available() >= 25) {
      if (byte != 0xFF) {
        // Second byte is not 0xFF, reset and discard
        foundFirstHeader = false;
        Serial4.read();
        // Serial.print(F("[XBee] Second byte not 0xFF, got: 0x"));
        // Serial.println(byte, HEX);
        continue;
      }
      
      // Good header found, read complete packet
      // Serial.println(F("[XBee] Found complete header 0xFF 0xFF, reading packet..."));
      Serial4.read(); // Consume second header
      
      uint8_t data[23];
      for (int i = 0; i < 23; i++) {
        data[i] = Serial4.read();
      }
      
      // Read and verify end-byte
      uint8_t endByte = Serial4.read();
      if (endByte != 0xFE) {
        // Serial.print(F("[XBee] Invalid end-byte, expected 0xFE got: 0x"));
        // Serial.println(endByte, HEX);
        foundFirstHeader = false; // Reset for next packet
        continue; // Skip this invalid packet
      }
      
      foundFirstHeader = false; // Reset for next packet
      
      // Debug: Print validated packet (disabled)
      // Serial.print(F("[XBee] VALIDATED packet (26 bytes): 0xFF 0xFF "));
      // for (int i = 0; i < 23; i++) {
      //   Serial.print(data[i]);
      //   Serial.print(F(" "));
      // }
      // Serial.println(F("0xFE"));
      
      // Update raw data values for display
      xbeeRawM1 = data[0];
      xbeeRawElbowVel = data[7];
      xbeeRawM6 = data[8];
      
      // Parse packet using individual parsing functions
      parseM1Command(data);
      parseShoulderCommand(data);
      parseElbowCommand(data);
      parseM6Command(data);
      
      // Reset settled flags
      for (int i = 0; i < 14; i++) {
        motorSettled[i] = false;
      }
      
      xbeeControlActive = true;
      
      // Activate motors for control (enable torque)
      static bool motors_activated = false;
      if (!motors_activated) {
        Serial.println(F("[XBee] Activating motors for control..."));
        
        // Send activation commands to all motors that will be controlled
        for (int j = 0; j < 6; j++) {
          if (!bus1_ok) continue;
          
          Moteus::PositionMode::Command activate_cmd;
          activate_cmd.position = NaN;  // Don't specify position
          activate_cmd.velocity = 0.0;  // Start at zero velocity
          activate_cmd.velocity_limit = 2.0;
          activate_cmd.maximum_torque = 5.0;  // Higher torque to ensure engagement
          activate_cmd.kp_scale = 1.0;
          activate_cmd.kd_scale = 1.0;
          activate_cmd.feedforward_torque = 0.0;
          activate_cmd.watchdog_timeout = NaN;
          activate_cmd.accel_limit = 5.0;
          activate_cmd.stop_position = NaN;
          motors[j]->SetPosition(activate_cmd, &position_fmt);
          Serial.print(F("[XBee] Motor "));
          Serial.print(j);
          Serial.println(F(" activation command sent"));
        }
        
        // Transmit activation commands
        if (bus1_ok) can_bus1.poll();
        
        Serial.println(F("[XBee] Motors activated with torque enabled"));
        motors_activated = true;
      }
      
      return; // Successfully processed packet
    }
    
    // If we get here with foundFirstHeader but not enough data, wait
    if (foundFirstHeader) {
      return;
    }
  }
}



// Continuous XBee control - call from main loop
void updateXBeeControl() {
  if (!xbeeControlActive) return;
  
  static unsigned long lastUpdate = 0;
  if (millis() - lastUpdate < 40) return;   // 25Hz update rate
  lastUpdate = millis();
  
  // Motor values are already queried and cached by queryMotorsForDisplay()
  // Just send control commands here
  if (bus1_ok) {
    if (checkAndClearMotorFault(0, can_bus1)) {  // M1
      controlSingleMotor(m1_config, can_bus1, false);
    }
    
    if (checkAndClearMotorFault(1, can_bus1) && checkAndClearMotorFault(2, can_bus1)) {
      controlDifferentialJoint(shoulder_config, can_bus1, false);  // M2/M3
    }
    
    if (checkAndClearMotorFault(3, can_bus1) && checkAndClearMotorFault(4, can_bus1)) {
      controlDifferentialJoint(elbow_config, can_bus1, false);  // M4/M5
    }
    
    if (checkAndClearMotorFault(5, can_bus1)) {  // M6
      controlSingleMotor(m6_config, can_bus1, false);
    }
    
    can_bus1.poll();
  }
}

// Send motor status to Pure Data via XBee
// Binary format: [0xFE][0xFE][m1_temp][m2_temp][m1_pos][m2_pos][fault][checksum]
// Total: 8 bytes
void sendMotorStatusToPD() {
  static unsigned long lastSendTime = 0;
  unsigned long currentTime = millis();
  
  // Send at 5Hz (every 200ms)
  if (currentTime - lastSendTime < 200) return;
  lastSendTime = currentTime;
  
  // Use cached motor data
  float m1_temp = cachedM1Temp;
  float m1_pos_rev = cachedM1Current;  // Use actual cached value
  
  // Convert position from revolutions to degrees
  float m1_pos_deg = m1_pos_rev * 360.0;
  
  // Wrap to -180 to +180 range
  while (m1_pos_deg > 180.0) m1_pos_deg -= 360.0;
  while (m1_pos_deg < -180.0) m1_pos_deg += 360.0;
  
  // Convert to bytes
  uint8_t m1_temp_byte = constrain((int)m1_temp, 0, 127);
  uint8_t m2_temp_byte = 0;  // M2 temp not available
  uint8_t m1_pos_byte = (uint8_t)((m1_pos_deg + 180.0) * 255.0 / 360.0);
  uint8_t m2_pos_byte = 127;  // Center position for M2
  
  // Get fault code from motor temperatures
  uint8_t fault_code = getMotorTemperatureFaultCode(xbeeControlActive);
  
  // Calculate checksum
  uint8_t checksum = m1_temp_byte ^ m2_temp_byte ^ m1_pos_byte ^ m2_pos_byte ^ fault_code;
  
  // Send binary packet
  Serial4.write(0xFE);
  Serial4.write(0xFE);
  Serial4.write(m1_temp_byte);
  Serial4.write(m2_temp_byte);
  Serial4.write(m1_pos_byte);
  Serial4.write(m2_pos_byte);
  Serial4.write(fault_code);
  Serial4.write(checksum);
}
