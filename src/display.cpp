#include "display.h"
#include "config.h"
#include "xbee.h"
#include <ACAN2517FD.h>
#include <Moteus.h>

// Forward declare motor objects from main.cpp
extern Moteus* motors[14];
extern bool bus1_ok;
extern ACAN2517FD can_bus1;
extern Moteus::PositionMode::Format position_fmt;

// XBee control state from xbee.cpp
extern bool xbeeControlActive;

// Cached motor values for display (owned by display.cpp)
float cachedM1Abs = 0.0;
float cachedM1Current = 0.0;
float cachedM1Temp = 0.0;

float cachedM6Abs = 0.0;
float cachedM6Current = 0.0;
float cachedM6Temp = 0.0;

// M4, M5 Differential Joint values
extern float cachedM4M5_Axis1;
extern float cachedM4M5_Axis2;
extern float cachedM4M5_Axis1_Target;
extern float cachedM4M5_Axis2_Target;

// M2, M3 Differential Joint values (Left Shoulder)
extern float cachedM2M3_AxisX;
extern float cachedM2M3_AxisY;
extern float cachedM2M3_AxisX_Target;
extern float cachedM2M3_AxisY_Target;

// XBee raw data values (0~255) for display
extern uint8_t xbeeRawM1;     // data[0] - M1 position
extern uint8_t xbeeRawM4Axis1; // data[5] - M4/M5 Axis1
extern uint8_t xbeeRawM4Axis2; // data[6] - M4/M5 Axis2
extern uint8_t xbeeRawM6;     // data[8] - M6 position
extern uint8_t xbeeRawM7;     // data[10] - M7 position
extern uint8_t xbeeRawM12;    // data[18] - M12 position
extern uint8_t xbeeRawNeckX;  // data[20] - Neck X
extern uint8_t xbeeRawNeckY;  // data[21] - Neck Y

// Create display object using Wire1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire1, OLED_RESET);

// Debug message buffer (stores last 6 messages)
#define MAX_DEBUG_MESSAGES 6
String debugMessages[MAX_DEBUG_MESSAGES];
int debugMessageIndex = 0;
unsigned long lastDebugTime = 0;
bool showDebugScreen = false;

void initDisplay() {
  // Initialize Wire1 for I2C communication
  Wire1.begin();
  Wire1.setClock(400000); // Set I2C frequency to 400kHz
  
  delay(100); // Give display time to power up
  
  // Initialize display with I2C address
  if(!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    Serial.println(F("SSD1306 allocation failed"));
    Serial.println(F("Check I2C connections on Wire1"));
    Serial.println(F("Expected address: 0x3C"));
    // Don't halt - allow motor control to work even without display
    return;
  }
  
  // Clear the buffer
  display.clearDisplay();
  
  // Display startup message
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(F("Moteus Control"));
  display.println(F("Initializing..."));
  display.display();
  
  Serial.println(F("OLED display initialized successfully"));
}

void updateDisplay() {
  // Check if display was initialized successfully
  static bool displayInitialized = true;
  if (!displayInitialized) {
    return;
  }
  
  static unsigned long lastUpdateTime = 0;
  unsigned long currentTime = millis();
  
  // Update display at 10Hz (every 100ms)
  if (currentTime - lastUpdateTime < 100) {
    return;
  }
  lastUpdateTime = currentTime;
  
  // Debug: print occasionally to confirm display is updating
  static unsigned long lastDisplayDebug = 0;
  if (DEBUG_SERIAL && currentTime - lastDisplayDebug > 2000) {
    Serial.println(F("[Display] Updating..."));
    lastDisplayDebug = currentTime;
  }
  
  // Auto-return to normal display after 3 seconds of debug display
  if (showDebugScreen && (currentTime - lastDebugTime > 3000)) {
    showDebugScreen = false;
  }
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  // Show debug screen if active
  if (showDebugScreen) {
    display.setCursor(0, 0);
    display.println(F("DEBUG LOG:"));
    display.drawLine(0, 9, 127, 9, SSD1306_WHITE);
    
    // Display last 6 debug messages
    int yPos = 12;
    for (int i = 0; i < MAX_DEBUG_MESSAGES; i++) {
      int idx = (debugMessageIndex + i) % MAX_DEBUG_MESSAGES;
      if (debugMessages[idx].length() > 0) {
        display.setCursor(0, yPos);
        display.print(debugMessages[idx]);
        yPos += 9;
      }
    }
    display.display();
    return;
  }

  // Compute Left Arm angles from cached values
  // These cached values are updated by queryMotorsForDisplay() and motor control functions
  
  // Shoulder Z from M1 (revolutions -> degrees)
  float sh_z_deg = cachedM1Current * 360.0f;
  bool sh_z_valid = isfinite(cachedM1Current);
  
  // Get M1 fault status
  int m1_fault = 0;
  if (motors[0] != nullptr) {
    m1_fault = static_cast<int>(motors[0]->last_result().values.fault);
  }

  // Shoulder X/Y from M2/M3 differential (revolutions -> degrees)
  float sh_x_deg = cachedM2M3_AxisX * 360.0f;
  float sh_y_deg = cachedM2M3_AxisY * 360.0f;
  bool sh_x_valid = isfinite(cachedM2M3_AxisX);
  bool sh_y_valid = isfinite(cachedM2M3_AxisY);
  
  // Get M2, M3 fault status
  int m2_fault = 0;
  int m3_fault = 0;
  if (motors[1] != nullptr && motors[2] != nullptr) {
    m2_fault = static_cast<int>(motors[1]->last_result().values.fault);
    m3_fault = static_cast<int>(motors[2]->last_result().values.fault);
  }

  // Elbow A1/A2 from M4/M5 differential (revolutions -> degrees)
  float el_a1_deg = cachedM4M5_Axis1 * 360.0f;
  float el_a2_deg = cachedM4M5_Axis2 * 360.0f;
  bool el_a1_valid = isfinite(cachedM4M5_Axis1);
  bool el_a2_valid = isfinite(cachedM4M5_Axis2);
  
  // Get M4, M5 fault status
  int m4_fault = 0;
  int m5_fault = 0;
  if (motors[3] != nullptr && motors[4] != nullptr) {
    m4_fault = static_cast<int>(motors[3]->last_result().values.fault);
    m5_fault = static_cast<int>(motors[4]->last_result().values.fault);
  }

  // Wrist X from M6 (revolutions -> degrees)
  float wrist_x_deg = cachedM6Current * 360.0f;
  bool wrist_x_valid = isfinite(cachedM6Current);
  
  // Get M6 fault status
  int m6_fault = 0;
  if (motors[5] != nullptr) {
    m6_fault = static_cast<int>(motors[5]->last_result().values.fault);
  }
  
  // Debug print to serial - DISABLED (motor not connected)
  /*
  static unsigned long lastDebugPrint = 0;
  if (currentTime - lastDebugPrint > 1000) {
    Serial.print(F("[Display] M1_abs="));
    Serial.print(m1_abs, 4);
    Serial.print(F(" M1_cur="));
    Serial.print(m1_current, 4);
    Serial.print(F(" A1="));
    Serial.print(axis1_deg, 1);
    Serial.print(F("deg A2="));
    Serial.print(axis2_deg, 1);
    Serial.println(F("deg"));
    lastDebugPrint = currentTime;
  }
  */
  
  // Header
  display.setCursor(0, 0);
  display.setTextSize(1);
  display.print(F("Left Arm Angles"));
  display.drawLine(0, 9, 127, 9, SSD1306_WHITE);

  // Simple heartbeat to confirm display is updating
  // (Disabled to avoid overlapping the header text)
  // static uint32_t frame_counter = 0;
  // frame_counter++;
  // display.setCursor(96, 0);
  // display.print(frame_counter % 1000);
  
  // Shoulder Z (Line 1)
  display.setCursor(0, 12);
  display.print(F("S Z:"));
  if (sh_z_valid) {
    if (sh_z_deg >= 0) display.print(F(" "));
    display.print(sh_z_deg, 0);
    display.print((char)247);
    display.print(F(" ["));
    display.print(cachedM1Current, 2);
    display.print(F("r]"));
    if (m1_fault != 0) {
      display.print(F(" F"));
      display.print(m1_fault);
    }
  } else {
    display.print(F(" --"));
  }

  // Shoulder X (Line 2)
  display.setCursor(0, 21);
  display.print(F("S X:"));
  if (sh_x_valid) {
    if (sh_x_deg >= 0) display.print(F(" "));
    display.print(sh_x_deg, 0);
    display.print((char)247);
    display.print(F(" ["));
    display.print(cachedM2M3_AxisX, 2);
    display.print(F("r]"));
    if (m2_fault != 0) {
      display.print(F(" F"));
      display.print(m2_fault);
    }
  } else {
    display.print(F(" --"));
  }
  
  // Shoulder Y (Line 3)
  display.setCursor(0, 30);
  display.print(F("S Y:"));
  if (sh_y_valid) {
    if (sh_y_deg >= 0) display.print(F(" "));
    display.print(sh_y_deg, 0);
    display.print((char)247);
    display.print(F(" ["));
    display.print(cachedM2M3_AxisY, 2);
    display.print(F("r]"));
    if (m3_fault != 0) {
      display.print(F(" F"));
      display.print(m3_fault);
    }
  } else {
    display.print(F(" --"));
  }
  
  // Elbow A1 (Line 4)
  display.setCursor(0, 39);
  display.print(F("E A1:"));
  if (el_a1_valid) {
    if (el_a1_deg >= 0) display.print(F(" "));
    display.print(el_a1_deg, 0);
    display.print((char)247);
    display.print(F(" ["));
    display.print(cachedM4M5_Axis1, 2);
    display.print(F("r]"));
    if (m4_fault != 0) {
      display.print(F(" F"));
      display.print(m4_fault);
    }
  } else {
    display.print(F(" --"));
  }
  
  // Elbow A2 (Line 5)
  display.setCursor(0, 48);
  display.print(F("E A2:"));
  if (el_a2_valid) {
    if (el_a2_deg >= 0) display.print(F(" "));
    display.print(el_a2_deg, 0);
    display.print((char)247);
    display.print(F(" ["));
    display.print(cachedM4M5_Axis2, 2);
    display.print(F("r]"));
    if (m5_fault != 0) {
      display.print(F(" F"));
      display.print(m5_fault);
    }
  } else {
    display.print(F(" --"));
  }
  
  // Wrist X (Line 6)
  display.setCursor(0, 57);
  display.print(F("W X:"));
  if (wrist_x_valid) {
    if (wrist_x_deg >= 0) display.print(F(" "));
    display.print(wrist_x_deg, 0);
    display.print((char)247);
    display.print(F(" ["));
    display.print(cachedM6Current, 2);
    display.print(F("r]"));
    if (m6_fault != 0) {
      display.print(F(" F"));
      display.print(m6_fault);
    }
  } else {
    display.print(F(" --"));
  }
  
  display.display();
}

void displayStatus(const char* message) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(F("STATUS:"));
  display.setCursor(0, 12);
  display.println(message);
  display.display();
}

void displayError(const char* error) {
  // Print to serial FIRST before any display operations
  Serial.println(F("!!! displayError() CALLED !!!"));
  Serial.print(F("Error message: "));
  Serial.println(error);
  
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(F("ERROR!"));
  display.setTextSize(1);
  display.setCursor(0, 24);
  display.println(error);
  display.display();
  display.invertDisplay(true);
  
  Serial.println(F("Display inverted via displayError()"));
}

void displayDebug(const char* message) {
  // Add message to circular buffer
  debugMessages[debugMessageIndex] = String(message);
  debugMessageIndex = (debugMessageIndex + 1) % MAX_DEBUG_MESSAGES;
  
  // Set flag to show debug screen
  showDebugScreen = true;
  lastDebugTime = millis();
  
  // Also print to serial
  Serial.print(F("DEBUG: "));
  Serial.println(message);
}

void scanI2C() {
  Serial.println(F("\nScanning I2C bus (Wire1)..."));
  byte error, address;
  int nDevices = 0;
  
  for(address = 1; address < 127; address++) {
    Wire1.beginTransmission(address);
    error = Wire1.endTransmission();
    
    if (error == 0) {
      Serial.print(F("I2C device found at address 0x"));
      if (address < 16) Serial.print("0");
      Serial.print(address, HEX);
      Serial.println(" !");
      nDevices++;
    }
    else if (error == 4) {
      Serial.print(F("Unknown error at address 0x"));
      if (address < 16) Serial.print("0");
      Serial.println(address, HEX);
    }
  }
  
  if (nDevices == 0) {
    Serial.println(F("No I2C devices found"));
    Serial.println(F("Check wiring on Wire1:"));
    Serial.println(F("  SDA -> Wire1 SDA pin"));
    Serial.println(F("  SCL -> Wire1 SCL pin"));
    Serial.println(F("  VCC -> 3.3V or 5V"));
    Serial.println(F("  GND -> GND"));
  }
  else {
    Serial.print(F("Found "));
    Serial.print(nDevices);
    Serial.println(F(" device(s)"));
  }
}

// Query motors and cache values for display (called from main loop)
void queryMotorsForDisplay() {
  // Query M1 for display update
  static unsigned long lastM1Query = 0;
  if (millis() - lastM1Query > 50) {  // Query at 20Hz
    if (bus1_ok && motors[0]) {
      // Query M1 using simplified query format (just mode and abs_position)
      Moteus::Query::Format query_fmt;
      query_fmt.mode = Moteus::kInt8;
      query_fmt.position = Moteus::kFloat;
      query_fmt.abs_position = Moteus::kFloat;  // External encoder
      query_fmt.motor_temperature = Moteus::kInt8;
      
      motors[0]->SetQuery(&query_fmt);
      for (int r = 0; r < 3; r++) {
        can_bus1.poll();
        delay(2);
      }
      
      // Cache M1 values
      const auto& result = motors[0]->last_result().values;
      cachedM1Abs = isfinite(result.abs_position) ? result.abs_position : result.position;
      cachedM1Temp = result.motor_temperature;
      
      // Calculate current position: 0.5를 0점으로
      cachedM1Current = cachedM1Abs - 0.5;
      // M1: No wrap-around needed (±90° range only, limited by mechanical stops)
    }
    lastM1Query = millis();
  }
  
  // Query M4, M5 for differential joint display update (Bus 1)
  static unsigned long lastM4M5Query = 0;
  if (millis() - lastM4M5Query > 50) {  // Query at 20Hz
    if (bus1_ok && motors[3] && motors[4]) {
      // Query both M4 and M5
      Moteus::Query::Format query_fmt;
      query_fmt.mode = Moteus::kInt8;
      query_fmt.position = Moteus::kFloat;
      query_fmt.abs_position = Moteus::kFloat;
      query_fmt.motor_temperature = Moteus::kInt8;
    
      motors[3]->SetQuery(&query_fmt);
      motors[4]->SetQuery(&query_fmt);
      can_bus1.poll();
      delay(5);
    
      // Prefer external encoder if available, else fallback to motor position
      auto m4_vals = motors[3]->last_result().values;
      auto m5_vals = motors[4]->last_result().values;

      // If no response (NaN), send a safe wake command and re-query once
      if (!isfinite(m4_vals.abs_position) && !isfinite(m4_vals.position)) {
        Moteus::PositionMode::Command wake_cmd;
        wake_cmd.position = NaN;
        wake_cmd.velocity = 0.0;
        wake_cmd.maximum_torque = 0.0;
        wake_cmd.kp_scale = 0.0;
        wake_cmd.kd_scale = 0.0;
        motors[3]->SetPosition(wake_cmd, &position_fmt);
      }
      if (!isfinite(m5_vals.abs_position) && !isfinite(m5_vals.position)) {
        Moteus::PositionMode::Command wake_cmd;
        wake_cmd.position = NaN;
        wake_cmd.velocity = 0.0;
        wake_cmd.maximum_torque = 0.0;
        wake_cmd.kp_scale = 0.0;
        wake_cmd.kd_scale = 0.0;
        motors[4]->SetPosition(wake_cmd, &position_fmt);
      }

      if ((!isfinite(m4_vals.abs_position) && !isfinite(m4_vals.position)) ||
          (!isfinite(m5_vals.abs_position) && !isfinite(m5_vals.position))) {
        can_bus1.poll();
        delay(3);
        motors[3]->SetQuery(&query_fmt);
        motors[4]->SetQuery(&query_fmt);
        can_bus1.poll();
        delay(3);
        m4_vals = motors[3]->last_result().values;
        m5_vals = motors[4]->last_result().values;
      }

      float m4_pos = isfinite(m4_vals.abs_position) ? m4_vals.abs_position : m4_vals.position;
      float m5_pos = isfinite(m5_vals.abs_position) ? m5_vals.abs_position : m5_vals.position;
      
      // Apply zero offset: 0.5를 0점으로
      m4_pos -= 0.5;
      m5_pos -= 0.5;
    
      // Calculate Axis1, Axis2 using differential kinematics
      cachedM4M5_Axis1 = (m4_pos + m5_pos) / 2.0;  // Axis1 = (M4 + M5) / 2
      cachedM4M5_Axis2 = (m4_pos - m5_pos) / 2.0;  // Axis2 = (M4 - M5) / 2
    
      // Debug print every 2 seconds
      static unsigned long lastM4M5Debug = 0;
      if (millis() - lastM4M5Debug > 2000) {
        Serial.print(F("[Display] M4M5 Diff: M4="));
        Serial.print(m4_pos, 4);
        Serial.print(F(" M5="));
        Serial.print(m5_pos, 4);
        Serial.print(F(" Axis1="));
        Serial.print(cachedM4M5_Axis1, 4);
        Serial.print(F(" Axis2="));
        Serial.println(cachedM4M5_Axis2, 4);
        Serial.print(F("[Display] M4 raw: abs="));
        Serial.print(m4_vals.abs_position, 4);
        Serial.print(F(" pos="));
        Serial.print(m4_vals.position, 4);
        Serial.print(F(" | M5 raw: abs="));
        Serial.print(m5_vals.abs_position, 4);
        Serial.print(F(" pos="));
        Serial.println(m5_vals.position, 4);
        lastM4M5Debug = millis();
      }
    }
    lastM4M5Query = millis();
  }
  
  // Query M2, M3 for shoulder differential display update (Bus 1)
  static unsigned long lastM2M3Query = 0;
  if (millis() - lastM2M3Query > 50) {  // Query at 20Hz
    if (bus1_ok && motors[1] && motors[2]) {
      Moteus::Query::Format query_fmt;
      query_fmt.mode = Moteus::kInt8;
      query_fmt.position = Moteus::kFloat;
      query_fmt.abs_position = Moteus::kFloat;
      query_fmt.motor_temperature = Moteus::kInt8;

      motors[1]->SetQuery(&query_fmt);
      motors[2]->SetQuery(&query_fmt);
      can_bus1.poll();
      delay(5);

      auto m2_vals = motors[1]->last_result().values;
      auto m3_vals = motors[2]->last_result().values;
      float m2_pos = isfinite(m2_vals.abs_position) ? m2_vals.abs_position : m2_vals.position;
      float m3_pos = isfinite(m3_vals.abs_position) ? m3_vals.abs_position : m3_vals.position;

      // Apply zero offset: 0.5 as fixed zero
      m2_pos -= 0.5f;
      m3_pos -= 0.5f;

      // Normalize to -0.5 ~ +0.5 range after offset
      if (m2_pos > 0.5f) m2_pos -= 1.0f; else if (m2_pos < -0.5f) m2_pos += 1.0f;
      if (m3_pos > 0.5f) m3_pos -= 1.0f; else if (m3_pos < -0.5f) m3_pos += 1.0f;

      // Differential kinematics: AxisX, AxisY
      cachedM2M3_AxisX = (m2_pos + m3_pos) / 2.0f;
      cachedM2M3_AxisY = (m2_pos - m3_pos) / 2.0f;

      // Optional debug every 2s
      static unsigned long lastM2M3Debug = 0;
      if (millis() - lastM2M3Debug > 2000) {
        Serial.print(F("[Display] M2M3 Diff: M2="));
        Serial.print(m2_pos, 4);
        Serial.print(F(" M3="));
        Serial.print(m3_pos, 4);
        Serial.print(F(" AX="));
        Serial.print(cachedM2M3_AxisX, 4);
        Serial.print(F(" AY="));
        Serial.println(cachedM2M3_AxisY, 4);
        lastM2M3Debug = millis();
      }
    }
    lastM2M3Query = millis();
  }

  // Query M6 for display update (Bus 1)
  static unsigned long lastM6Query = 0;
  if (millis() - lastM6Query > 50) {  // Query at 20Hz
    if (bus1_ok && motors[5]) {
      // Query M6 using simplified query format (just mode and abs_position)
      Moteus::Query::Format query_fmt;
      query_fmt.mode = Moteus::kInt8;
      query_fmt.position = Moteus::kFloat;
      query_fmt.abs_position = Moteus::kFloat;  // External encoder
      query_fmt.motor_temperature = Moteus::kInt8;
      
      motors[5]->SetQuery(&query_fmt);
      for (int r = 0; r < 3; r++) {
        can_bus1.poll();
        delay(2);
      }
      
      // Cache M6 values
      const auto& result = motors[5]->last_result().values;
      cachedM6Abs = isfinite(result.abs_position) ? result.abs_position : result.position;
      cachedM6Temp = result.motor_temperature;
      
      // Calculate current position: 0.5를 0점으로
      cachedM6Current = cachedM6Abs - 0.5;
      // M6: No wrap-around needed (±90° range only, limited by mechanical stops)
    }
    lastM6Query = millis();
  }
}
