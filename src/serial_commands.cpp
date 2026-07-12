#include "serial_commands.h"
#include "config.h"
#include "display.h"
#include "xbee.h"
#include <ACAN2517FD.h>
#include <Moteus.h>

// External declarations from main.cpp
extern Moteus* motors[14];
extern bool bus1_ok;
extern ACAN2517FD can_bus1;
extern Moteus::PositionMode::Format position_fmt;
extern String pendingCommand;

void initSerialCommands() {
  // No initialization needed for now
}

void processSerialCommands() {
  String val = "";
  
  // Check for pending command from XBee
  if (pendingCommand.length() > 0) {
    val = pendingCommand;
    pendingCommand = "";
    Serial.print(F("Processing pending: "));
    Serial.println(val);
  }
  // Check for serial input
  else if (Serial.available()) {
    Serial.println(F("[DEBUG] Serial data available!"));
    val = Serial.readStringUntil('\n');
    val.trim();
    Serial.print(F("[DEBUG] Read string: '"));
    Serial.print(val);
    Serial.print(F("' Length: "));
    Serial.println(val.length());
  }
  
  // Process command if we have one
  if (val.length() > 0) {
    Serial.print(F("Received: ["));
    Serial.print(val);
    Serial.println(F("]"));
    
    if (val == "0" || val == "home") {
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
}
