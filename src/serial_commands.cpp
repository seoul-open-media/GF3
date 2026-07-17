#include "serial_commands.h"
#include "config.h"
#include "display.h"
#include "xbee.h"
#include "motor_control.h"
#include <ACAN2517FD.h>
#include <Moteus.h>

// External declarations from main.cpp
extern Moteus* motors[14];
extern bool bus1_ok;
extern ACAN2517FD can_bus1;
extern Moteus::PositionMode::Format position_fmt;
extern String pendingCommand;

namespace {

bool usbTelemetryEnabled = true;
unsigned long lastUsbTelemetryMs = 0;
constexpr unsigned long kUsbTelemetryPeriodMs = 200;
unsigned long lastUsbCommandMs = 0;
constexpr unsigned long kUsbCommandTimeoutMs = 400;

float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

void clearSettledFlags() {
  for (int i = 0; i < 14; i++) {
    motorSettled[i] = false;
  }
}

void applyUsbControlFrame(
    float m1_pos_rev,
    float m1_vel,
    float sh_x_rev,
    float sh_y_rev,
    float sh_vel,
    float el_x_rev,
    float el_y_rev,
    float el_vel,
    float m6_pos_rev,
    float m6_vel) {
  constexpr float kUsbVelocityScale = 5.0f;

  motorTargets[0] = clampf(m1_pos_rev, -0.25f, 0.25f);
  motorVelocities[0] = clampf(m1_vel * kUsbVelocityScale, 0.05f, 20.0f);

  motorTargets[1] = clampf(sh_x_rev, -0.2083f, 0.2083f);
  motorTargets[2] = clampf(sh_y_rev, -0.2083f, 0.2083f);
  motorVelocities[1] = motorVelocities[2] = clampf(sh_vel * kUsbVelocityScale, 0.05f, 20.0f);

  motorTargets[3] = clampf(el_x_rev, -0.2083f, 0.2083f);
  motorTargets[4] = clampf(el_y_rev, 0.0f, 0.2778f);
  motorVelocities[3] = motorVelocities[4] = clampf(el_vel * kUsbVelocityScale, 0.05f, 960.0f);

  motorTargets[5] = clampf(m6_pos_rev, -0.25f, 0.25f);
  motorVelocities[5] = clampf(m6_vel * kUsbVelocityScale, 0.05f, 20.0f);

  clearSettledFlags();
  xbeeControlActive = true;
}

void applyUsbEngageMask(uint8_t mask) {
  for (int i = 0; i < 6; i++) {
    bool engaged = ((mask >> i) & 0x01) != 0;
    motorEngaged[i] = engaged;
    if (!engaged && motors[i]) {
      motors[i]->SetStop();
      motorSettled[i] = false;
    }
  }
  if (bus1_ok) can_bus1.poll();
}

uint8_t currentUsbEngageMask() {
  uint8_t mask = 0;
  for (int i = 0; i < 6; i++) {
    if (motorEngaged[i]) mask |= (1u << i);
  }
  return mask;
}

void printMotorTelemetry(int idx, float fallback_pos) {
  auto v = motors[idx]->last_result().values;
  float pos = isfinite(v.abs_position) ? (v.abs_position - 0.5f)
                                       : (isfinite(v.position) ? v.position : fallback_pos);
  float vel = isfinite(v.velocity) ? v.velocity : 0.0f;
  float torque = isfinite(v.torque) ? v.torque : 0.0f;
  float temp = isfinite(v.motor_temperature) ? v.motor_temperature : 0.0f;
  float fet_temp = isfinite(v.temperature) ? v.temperature : 0.0f;
  int fault = static_cast<int>(v.fault);
  int mode = static_cast<int>(v.mode);

  Serial.print(F(" m"));
  Serial.print(idx + 1);
  Serial.print(F("_pos="));
  Serial.print(pos, 5);
  Serial.print(F(" m"));
  Serial.print(idx + 1);
  Serial.print(F("_vel="));
  Serial.print(vel, 5);
  Serial.print(F(" m"));
  Serial.print(idx + 1);
  Serial.print(F("_temp="));
  Serial.print(temp, 2);
  Serial.print(F(" m"));
  Serial.print(idx + 1);
  Serial.print(F("_fet_temp="));
  Serial.print(fet_temp, 2);
  Serial.print(F(" m"));
  Serial.print(idx + 1);
  Serial.print(F("_torque="));
  Serial.print(torque, 5);
  Serial.print(F(" m"));
  Serial.print(idx + 1);
  Serial.print(F("_mode="));
  Serial.print(mode);
  Serial.print(F(" m"));
  Serial.print(idx + 1);
  Serial.print(F("_fault="));
  Serial.print(fault);
  Serial.print(F(" m"));
  Serial.print(idx + 1);
  Serial.print(F("_engaged="));
  Serial.print(motorEngaged[idx] ? 1 : 0);
}

void sendUsbTelemetry() {
  if (!usbTelemetryEnabled) return;
  if (millis() - lastUsbTelemetryMs < kUsbTelemetryPeriodMs) return;
  lastUsbTelemetryMs = millis();

  Serial.print(F("USBSTAT"));
  Serial.print(F(" ms="));
  Serial.print(lastUsbTelemetryMs);
  Serial.print(F(" active="));
  Serial.print(xbeeControlActive ? 1 : 0);
  Serial.print(F(" engage_mask="));
  Serial.print(static_cast<int>(currentUsbEngageMask()));

  Serial.print(F(" sh_x="));
  Serial.print(cachedM2M3_AxisX, 5);
  Serial.print(F(" sh_y="));
  Serial.print(cachedM2M3_AxisY, 5);
  Serial.print(F(" sh_x_target="));
  Serial.print(cachedM2M3_AxisX_Target, 5);
  Serial.print(F(" sh_y_target="));
  Serial.print(cachedM2M3_AxisY_Target, 5);

  Serial.print(F(" el_x="));
  Serial.print(cachedM4M5_Axis1, 5);
  Serial.print(F(" el_y="));
  Serial.print(cachedM4M5_Axis2, 5);
  Serial.print(F(" el_x_target="));
  Serial.print(cachedM4M5_Axis1_Target, 5);
  Serial.print(F(" el_y_target="));
  Serial.print(cachedM4M5_Axis2_Target, 5);

  printMotorTelemetry(0, cachedM1Current);
  printMotorTelemetry(1, cachedM2M3_AxisX);
  printMotorTelemetry(2, cachedM2M3_AxisY);
  printMotorTelemetry(3, cachedM4M5_Axis1);
  printMotorTelemetry(4, cachedM4M5_Axis2);
  printMotorTelemetry(5, cachedM6Current);

  Serial.println();
}

void stopAllMotorsAndDisableControl() {
  xbeeControlActive = false;
  for (int i = 0; i < 6; i++) {
    if (motors[i]) motors[i]->SetStop();
    motorTargets[i] = 0.0f;
    motorVelocities[i] = 1.0f;
    motorSettled[i] = false;
  }
  if (bus1_ok) can_bus1.poll();
}

}  // namespace

void initSerialCommands() {
  lastUsbCommandMs = millis();
}

void processSerialCommands() {
  if (xbeeControlActive && (millis() - lastUsbCommandMs > kUsbCommandTimeoutMs)) {
    stopAllMotorsAndDisableControl();
  }

  String val = "";
  
  // Check for pending command from XBee
  if (pendingCommand.length() > 0) {
    val = pendingCommand;
    pendingCommand = "";
  }
  // Non-blocking serial line parser (avoids 1s readStringUntil timeout stalls).
  else if (Serial.available() > 0) {
    static String lineBuffer = "";
    while (Serial.available() > 0) {
      char c = static_cast<char>(Serial.read());

      if (c == '\r') continue;

      if (c == '\n') {
        val = lineBuffer;
        lineBuffer = "";
        val.trim();
        break;
      }

      if (lineBuffer.length() < 220) {
        lineBuffer += c;
      } else {
        // Drop overlong lines to protect loop timing and parser behavior.
        lineBuffer = "";
      }
    }
  }
  
  // Process command if we have one
  if (val.length() > 0) {
    float m1_pos = 0.0f, m1_vel = 0.0f;
    float sh_x = 0.0f, sh_y = 0.0f, sh_vel = 0.0f;
    float el_x = 0.0f, el_y = 0.0f, el_vel = 0.0f;
    float m6_pos = 0.0f, m6_vel = 0.0f;
    int stream_enable = 0;
    int engage_value = 0;

    if (sscanf(val.c_str(), "USBCTRL %f %f %f %f %f %f %f %f %f %f",
               &m1_pos, &m1_vel,
               &sh_x, &sh_y, &sh_vel,
               &el_x, &el_y, &el_vel,
               &m6_pos, &m6_vel) == 10) {
      lastUsbCommandMs = millis();
      applyUsbControlFrame(
          m1_pos, m1_vel,
          sh_x, sh_y, sh_vel,
          el_x, el_y, el_vel,
          m6_pos, m6_vel);
      // Intentionally no per-frame ACK to keep USB control loop responsive.
    }
    else if (sscanf(val.c_str(), "USBSTREAM %d", &stream_enable) == 1) {
      usbTelemetryEnabled = (stream_enable != 0);
      Serial.print(F("OK USBSTREAM "));
      Serial.println(usbTelemetryEnabled ? 1 : 0);
    }
    else if (sscanf(val.c_str(), "USBENGAGE %d", &engage_value) == 1) {
      if (engage_value < 0) engage_value = 0;
      if (engage_value > 63) engage_value = 63;
      applyUsbEngageMask(static_cast<uint8_t>(engage_value));
      Serial.print(F("OK USBENGAGE "));
      Serial.println(engage_value);
    }
    else if (sscanf(val.c_str(), "USBENGAGEALL %d", &engage_value) == 1) {
      bool all_on = (engage_value != 0);
      applyUsbEngageMask(all_on ? 0x3F : 0x00);
      Serial.print(F("OK USBENGAGEALL "));
      Serial.println(all_on ? 1 : 0);
    }
    else if (val == "USBENABLE") {
      lastUsbCommandMs = millis();
      xbeeControlActive = true;
      Serial.println(F("OK USBENABLE"));
    }
    else if (val == "USBDISABLE") {
      stopAllMotorsAndDisableControl();
      Serial.println(F("OK USBDISABLE"));
    }
    else if (val == "USBSTOP") {
      stopAllMotorsAndDisableControl();
      Serial.println(F("OK USBSTOP"));
    }
    else if (val == "USBPING") {
      Serial.println(F("OK USBPONG"));
    }
    else if (val == "USBHELP") {
      Serial.println(F("USB CMDS:"));
      Serial.println(F(" USBCTRL <m1_pos_rev> <m1_vel> <sh_x_rev> <sh_y_rev> <sh_vel> <el_x_rev> <el_y_rev> <el_vel> <m6_pos_rev> <m6_vel>"));
      Serial.println(F(" USBSTREAM <0|1>"));
      Serial.println(F(" USBENGAGE <mask 0..63> | USBENGAGEALL <0|1>"));
      Serial.println(F(" USBENABLE | USBDISABLE | USBSTOP | USBPING"));
    }
    
    else if (val == "0" || val == "home") {
      // DISABLED: Zero point is now fixed at 0.5 (encoder midpoint)
      Serial.println(F("=== ENCODER ZERO SETTING DISABLED ==="));
      Serial.println(F("Zero point is fixed at encoder position 0.5"));
      Serial.println(F("Current encoder positions:"));
      displayDebug("Zero Fixed");
      
      Moteus::Query::Format query_fmt;
      query_fmt.abs_position = Moteus::kFloat;
      query_fmt.position = Moteus::kFloat;
      
      if (bus1_ok) {
        // Show M1 position
        motors[0]->SetQuery(&query_fmt);
        can_bus1.poll();
        delay(10);
        
        auto m1_result = motors[0]->last_result();
        Serial.print(F("M1 abs_position: "));
        Serial.print(m1_result.values.abs_position, 4);
        Serial.print(F(" (relative to 0.5: "));
        Serial.print(m1_result.values.abs_position - 0.5, 4);
        Serial.println(F(" rev)"));
        
        // Show M6 position
        motors[5]->SetQuery(&query_fmt);
        can_bus1.poll();
        delay(10);
        
        auto m6_result = motors[5]->last_result();
        Serial.print(F("M6 abs_position: "));
        Serial.print(m6_result.values.abs_position, 4);
        Serial.print(F(" (relative to 0.5: "));
        Serial.print(m6_result.values.abs_position - 0.5, 4);
        Serial.println(F(" rev)"));
        
        // Show M4 position
        motors[3]->SetQuery(&query_fmt);
        can_bus1.poll();
        delay(10);
        
        auto m4_result = motors[3]->last_result();
        Serial.print(F("M4 abs_position: "));
        Serial.print(m4_result.values.abs_position, 4);
        Serial.print(F(" (relative to 0.5: "));
        Serial.print(m4_result.values.abs_position - 0.5, 4);
        Serial.println(F(" rev)"));
        
        // Show M5 position
        motors[4]->SetQuery(&query_fmt);
        can_bus1.poll();
        delay(10);
        
        auto m5_result = motors[4]->last_result();
        Serial.print(F("M5 abs_position: "));
        Serial.print(m5_result.values.abs_position, 4);
        Serial.print(F(" (relative to 0.5: "));
        Serial.print(m5_result.values.abs_position - 0.5, 4);
        Serial.println(F(" rev)"));
      }
      
      Serial.println(F("XBee mapping: 0 = +90°, 127 = 0°, 255 = -90°"));
      Serial.println(F("=========================="));
    }
    else if (val == "rezero") {
      Serial.println(F("=== REZERO ALL EXTERNAL ENCODERS ==="));
      Serial.println(F("Setting current encoder positions as zero reference"));
      displayDebug("Rezero All");
      
      // Only motors 1-6 on bus1
      for (int i = 0; i < 6; i++) {
        if (!bus1_ok) continue;
        
        Serial.print(F("  Motor "));
        Serial.print(i + 1);
        Serial.print(F(": Sending rezero command... "));
        
        // Send "d rezero" command to reset external encoder offset
        String response = motors[i]->DiagnosticCommand("d rezero");
        Serial.print(F("Response: "));
        Serial.println(response);
        delay(50);
      }
      
      delay(100);
      Serial.println(F("All external encoder offsets reset to 0"));
      Serial.println(F("=========================="));
      displayDebug("Rezero Done");
    }
    else if (val == "s" || val == "scan") {
      Serial.println(F("=== SCANNING CAN BUS FOR MOTORS ==="));
      Serial.println(F("Testing motor IDs 1-20 on Bus1..."));
      
      // Scan Bus 1
      if (bus1_ok) {
        Serial.println(F("\n--- Bus 1 (SPI, CS=10) ---"));
        for (int id = 1; id <= 20; id++) {
          Moteus test_motor(can_bus1, [id]() { 
            Moteus::Options o; 
            o.id = id; 
            return o; 
          }());
          
          Moteus::Query::Format query_fmt;
          query_fmt.mode = Moteus::kInt8;
          query_fmt.position = Moteus::kFloat;
          
          test_motor.SetQuery(&query_fmt);
          can_bus1.poll();
          delay(5);
          
          auto result = test_motor.last_result();
          if (!isnan(result.values.position)) {
            Serial.print(F("  ID "));
            Serial.print(id);
            Serial.print(F(": FOUND - mode="));
            Serial.print((int)result.values.mode);
            Serial.print(F(", pos="));
            Serial.println(result.values.position, 4);
          }
        }
      }
      
      Serial.println(F("\n=== SCAN COMPLETE ==="));
    }
    else if (val == "pid") {
      Serial.println(F("=== LOWERING PID GAINS ON ALL MOTORS ==="));
      Serial.println(F("Setting gentle PID parameters..."));
      
      for (int i = 0; i < 6; i++) {  // Only Bus 1
        Serial.print(F("Motor "));
        Serial.print(i+1);
        Serial.print(F(": "));
        
        // Lower position PID gains (not too low)
        motors[i]->DiagnosticCommand("conf set servo.pid_position.kp 10.0");
        delay(10);
        motors[i]->DiagnosticCommand("conf set servo.pid_position.ki 0.0");
        delay(10);
        motors[i]->DiagnosticCommand("conf set servo.pid_position.kd 0.2");
        delay(10);
        
        // Write to persistent storage
        motors[i]->DiagnosticCommand("conf write");
        delay(50);
        
        Serial.println(F("OK"));
      }
      
      Serial.println(F("=== PID GAINS UPDATED ==="));
      Serial.println(F("Restarting motors..."));
      
      // Restart motors to apply new settings
      for (int i = 0; i < 6; i++) {
        motors[i]->SetStop();
      }
      
      if (bus1_ok) can_bus1.poll();
      delay(100);
      
      // Re-enable with zero torque idle
      for (int i = 0; i < 6; i++) {
        Moteus::PositionMode::Command idle_cmd;
        idle_cmd.position = NaN;
        idle_cmd.velocity = 0.0;
        idle_cmd.maximum_torque = 0.0;
        motors[i]->SetPosition(idle_cmd, &position_fmt);
      }
      
      if (bus1_ok) can_bus1.poll();
      
      Serial.println(F("Motors restarted"));
    }
    else if (val == "stop") {
      Serial.println(F("STOP: All motors"));
      displayDebug("STOP");
      for (int i = 0; i < 6; i++) {
        motors[i]->SetStop();
      }
    }
  }

  // Always stream telemetry in USB mode so GUI can plot status continuously.
  sendUsbTelemetry();
}
