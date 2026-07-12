#include "motor_control.h"
#include "config.h"
#include "display.h"
#include "xbee.h"

// Global flags
volatile bool interruptCommand = false;
volatile bool commandRunning = false;
String pendingCommand = "";
unsigned long lastXBeeCommand = 0;

// Cached position values (extern - defined in xbee.cpp)
extern float cachedM1Abs, cachedM1Current;
extern float cachedM6Abs, cachedM6Current;
extern float cachedM2M3_AxisX, cachedM2M3_AxisY, cachedM2M3_AxisX_Target, cachedM2M3_AxisY_Target;
extern float cachedM4M5_Axis1, cachedM4M5_Axis2, cachedM4M5_Axis1_Target, cachedM4M5_Axis2_Target;

//——————————————————————————————————————————————————————————————————————————————
//  Motor Configuration Definitions
//——————————————————————————————————————————————————————————————————————————————

// M1 (Left Shoulder Z) - Single Motor Configuration
SingleMotorConfig m1_config = {
    .motor_id = 0,
    .encoder_zero = 0.5f,
    .gear_ratio = 0.047619f,  // 1:21 gear ratio
    .max_velocity = 7.2f,  // motorVelocities[0]
    .limit_min = -0.25f,   // ±90°
    .limit_max = +0.25f,
    .kp_velocity = 16.0f,
    .max_torque = 100.0f,
    .kp_scale = 0.25f,
    .kd_scale = 0.25f,
    .accel_limit = 32.0f,
    .velocity_limit_scale = 0.6f,
    .cache_abs = &cachedM1Abs,
    .cache_current = &cachedM1Current
};

// M6 (Left Wrist X) - Single Motor Configuration
SingleMotorConfig m6_config = {
    .motor_id = 5,
    .encoder_zero = 0.5f,
    .gear_ratio = 0.023284f,  
    .max_velocity = 2.4f,  // motorVelocities[5]
    .limit_min = -0.25f,   // ±90°
    .limit_max = +0.25f,
    .kp_velocity = 16.0f,
    .max_torque = 30.0f,  // Reduced from 100.0f to reduce noise
    .kp_scale = 0.25f,
    .kd_scale = 0.25f,
    .accel_limit = 32.0f,
    .velocity_limit_scale = 0.6f,
    .cache_abs = &cachedM6Abs,
    .cache_current = &cachedM6Current
};

// M2/M3 (Left Shoulder) - Differential Joint Configuration
DifferentialJointConfig shoulder_config = {
    .motor1_id = 1,           // M2
    .motor2_id = 2,           // M3
    .encoder_zero = 0.5f,
    .gear_ratio = 0.040476f,
    .max_velocity = 5.0f,
    .axis1_limit_min = -0.2083f,  // -75°
    .axis1_limit_max = +0.2083f,  // +75°
    .axis2_limit_min = -0.2083f,  // -75°
    .axis2_limit_max = +0.2083f,  // +75°
    .kp_velocity = 16.0f,
    .min_velocity = 0.12f,
    .max_torque = 100.0f,
    .kp_scale = 0.25f,
    .kd_scale = 0.25f,
    .accel_limit = 32.0f,
    .velocity_limit_scale = 4.8f,
    .cache_axis1_current = &cachedM2M3_AxisX,
    .cache_axis2_current = &cachedM2M3_AxisY,
    .cache_axis1_target = &cachedM2M3_AxisX_Target,
    .cache_axis2_target = &cachedM2M3_AxisY_Target
};

// M4/M5 (Left Elbow) - Differential Joint Configuration
DifferentialJointConfig elbow_config = {
    .motor1_id = 3,           // M4
    .motor2_id = 4,           // M5
    .encoder_zero = 0.5f,
    .gear_ratio = 0.0176f,
    .max_velocity = 2.0f,
    .axis1_limit_min = -0.2083f,  // -75° (Axis1: -60~+60 from XBee)
    .axis1_limit_max = +0.2083f,  // +75°
    .axis2_limit_min = 0.0f,      // 0° (Axis2: 0~+100 from XBee)
    .axis2_limit_max = +0.2778f,  // +100°
    .kp_velocity = 3.0f,
    .min_velocity = 0.01f,
    .max_torque = 20.0f,
    .kp_scale = 0.25f,
    .kd_scale = 0.25f,
    .accel_limit = 5.0f,
    .velocity_limit_scale = 2.8f,
    .cache_axis1_current = &cachedM4M5_Axis1,
    .cache_axis2_current = &cachedM4M5_Axis2,
    .cache_axis1_target = &cachedM4M5_Axis1_Target,
    .cache_axis2_target = &cachedM4M5_Axis2_Target
};

//——————————————————————————————————————————————————————————————————————————————
//  Differential Joint Control Function
//——————————————————————————————————————————————————————————————————————————————

bool controlDifferentialJoint(
    const DifferentialJointConfig& config,
    ACAN2517FD& can_bus,
    bool log_this_cycle
) {
    int m1_id = config.motor1_id;
    int m2_id = config.motor2_id;
    
    // Check if we have valid targets
    if (motorTargets[m1_id] == 0.0 && motorTargets[m2_id] == 0.0) {
        return true; // Settled (no targets)
    }
    
    float joint_velocity = motorVelocities[m1_id];
    // if (joint_velocity < 1.0f) joint_velocity = 1.0f;  // Minimum base speed
    
    // Current output positions (prefer external encoder abs_position)
    auto m1_vals = motors[m1_id]->last_result().values;
    auto m2_vals = motors[m2_id]->last_result().values;
    
    // Log faults for debugging
    int m1_fault = static_cast<int>(m1_vals.fault);
    int m2_fault = static_cast<int>(m2_vals.fault);
    if (m1_fault != 0 || m2_fault != 0) {
        if (log_this_cycle) {
            Serial.print(F("  [DIFF M"));
            Serial.print(m1_id + 1);
            Serial.print(F("/M"));
            Serial.print(m2_id + 1);
            Serial.print(F(" FAULT] M"));
            Serial.print(m1_id + 1);
            Serial.print(F("="));
            Serial.print(m1_fault);
            Serial.print(F(" M"));
            Serial.print(m2_id + 1);
            Serial.print(F("="));
            Serial.println(m2_fault);
        }
    }
    
    float m1_pos_raw = m1_vals.abs_position;
    float m2_pos_raw = m2_vals.abs_position;
    
    // Safety: Skip control if encoders invalid (prevent NaN propagation)
    if (!isfinite(m1_pos_raw) || !isfinite(m2_pos_raw)) {
        return false;
    }
    
    // Apply zero offset to get signed domain [-0.5, +0.5)
    float m1_pos = m1_pos_raw - config.encoder_zero;
    float m2_pos = m2_pos_raw - config.encoder_zero;
    
    // Forward kinematics: Direct encoder mapping (m1_id=1 is M2, m2_id=2 is M3)
    // axis1_current = M2의 인코더
    // axis2_current = M3의 인코더
    float axis1_current = m1_pos;  // M2의 인코더
    float axis2_current = m2_pos;  // M3의 인코더
    
    // Targets from XBee parsing (in revolutions)
    float axis1_target = motorTargets[m1_id];
    float axis2_target = motorTargets[m2_id];
    
    // Clamp joint targets to configured limits
    axis1_target = constrain(axis1_target, config.axis1_limit_min, config.axis1_limit_max);
    axis2_target = constrain(axis2_target, config.axis2_limit_min, config.axis2_limit_max);
    
    // Cache current/target for display
    if (config.cache_axis1_current) *config.cache_axis1_current = axis1_current;
    if (config.cache_axis2_current) *config.cache_axis2_current = axis2_current;
    if (config.cache_axis1_target) *config.cache_axis1_target = axis1_target;
    if (config.cache_axis2_target) *config.cache_axis2_target = axis2_target;
    
    // DEBUG: Moved to after velocity calculation to show computed values
    
    // Errors
    float axis1_error = axis1_target - axis1_current;
    float axis2_error = axis2_target - axis2_current;
    
    // Adaptive deadband
    float err_deg = sqrt(axis1_error*axis1_error + axis2_error*axis2_error) * 360.0;
    float deadband;
    if (err_deg > 30.0) deadband = 0.020;        // 7.2°
    else if (err_deg > 10.0) deadband = 0.015;   // 5.4°
    else deadband = 0.008;                       // 2.9°
    
    bool settled1 = fabs(axis1_error) < deadband;
    bool settled2 = fabs(axis2_error) < deadband;
    bool both_settled = settled1 && settled2;
    motorSettled[m1_id] = both_settled;
    motorSettled[m2_id] = both_settled;
    
    // Direct mapping: No inverse kinematics needed
    // M2 → Axis1, M3 → Axis2 (independent axes)
    float m1_target_relative = axis1_target;  // M2 목표 = Axis1 목표
    float m2_target_relative = axis2_target;  // M3 목표 = Axis2 목표
    
    // Clamp motor targets to axis limits
    m1_target_relative = constrain(m1_target_relative, config.axis1_limit_min, config.axis1_limit_max);
    m2_target_relative = constrain(m2_target_relative, config.axis2_limit_min, config.axis2_limit_max);
    
    if (both_settled) {
        if (log_this_cycle) {
            Serial.print(F("  [DIFF] M"));
            Serial.print(m1_id + 1);
            Serial.print(F(",M"));
            Serial.print(m2_id + 1);
            Serial.print(F(" SETTLED: Axis1="));
            Serial.print(axis1_current * 360.0, 1);
            Serial.print(F("° Axis2="));
            Serial.print(axis2_current * 360.0, 1);
            Serial.println(F("° -> HOLD"));
        }
        
        // Hold current using motor position
        float m1_motor_pos = motors[m1_id]->last_result().values.position;
        float m2_motor_pos = motors[m2_id]->last_result().values.position;
        
        Moteus::PositionMode::Command hold_cmd;
        hold_cmd.position = m1_motor_pos;
        hold_cmd.velocity = NaN;
        hold_cmd.velocity_limit = 0.1;
        hold_cmd.maximum_torque = 5.0;  // Medium motor: stronger holding torque
        hold_cmd.kp_scale = 1.0;
        hold_cmd.kd_scale = 1.0;
        hold_cmd.feedforward_torque = 0.0;
        hold_cmd.watchdog_timeout = NaN;
        hold_cmd.accel_limit = 1.0;
        hold_cmd.stop_position = NaN;
        motors[m1_id]->SetPosition(hold_cmd, &position_fmt);
        
        hold_cmd.position = m2_motor_pos;
        motors[m2_id]->SetPosition(hold_cmd, &position_fmt);
    } else {
        // Axis-based velocity control with INDEPENDENT limits per axis
        float axis1_err_deg = fabs(axis1_error) * 360.0;
        float axis2_err_deg = fabs(axis2_error) * 360.0;
        
        // Adaptive velocity limit per axis
        float adaptive_vel1, adaptive_vel2;
        if (axis1_err_deg > 30.0) adaptive_vel1 = joint_velocity * 1.25;
        else if (axis1_err_deg > 10.0) adaptive_vel1 = joint_velocity * 0.90;
        else adaptive_vel1 = joint_velocity * 0.65;
        
        if (axis2_err_deg > 30.0) adaptive_vel2 = joint_velocity * 1.25;
        else if (axis2_err_deg > 10.0) adaptive_vel2 = joint_velocity * 0.90;
        else adaptive_vel2 = joint_velocity * 0.65;
        
        // Velocity control in AXIS space
        float axis1_velocity = axis1_error * config.kp_velocity;
        float axis2_velocity = axis2_error * config.kp_velocity;
        axis1_velocity = constrain(axis1_velocity, -adaptive_vel1, adaptive_vel1);
        axis2_velocity = constrain(axis2_velocity, -adaptive_vel2, adaptive_vel2);
        
        // Minimum velocity for each axis
        if (fabs(axis1_error) > deadband && fabs(axis1_velocity) < config.min_velocity) {
            axis1_velocity = (axis1_error > 0) ? config.min_velocity : -config.min_velocity;
        }
        if (fabs(axis2_error) > deadband && fabs(axis2_velocity) < config.min_velocity) {
            axis2_velocity = (axis2_error > 0) ? config.min_velocity : -config.min_velocity;
        }
        
        // Inverse kinematics: Direct mapping (M2 → Axis1, M3 → Axis2)
        float m1_velocity = axis1_velocity;  // M2 직접 제어 Axis1
        float m2_velocity = axis2_velocity;  // M3 직접 제어 Axis2
        
        // Per-motor velocity limits (use corresponding axis limits)
        float m1_limit = adaptive_vel1;  // M2 uses Axis1 limit
        float m2_limit = adaptive_vel2;  // M3 uses Axis2 limit
        
        // DEBUG: M2/M3 velocity calculation (every 8 cycles = ~300ms)
        static uint16_t m2m3_debug_counter = 0;
        if (m1_id == 1 && m2_id == 2) {  // M2/M3 shoulder
            m2m3_debug_counter++;
            if (m2m3_debug_counter >= 8) {
                m2m3_debug_counter = 0;
                char debug_buf[140];
                snprintf(debug_buf, sizeof(debug_buf), 
                    "[M2/M3] AX1err:%.1f AX2err:%.1f | AX1v:%.3f AX2v:%.3f | M2v:%.3f M3v:%.3f\n",
                    axis1_error * 360.0, axis2_error * 360.0,
                    axis1_velocity, axis2_velocity,
                    m1_velocity, m2_velocity);
                Serial.write(debug_buf);
            }
        }
        
        // Motor commands
        Moteus::PositionMode::Command cmd1;
        cmd1.position = NaN;
        cmd1.stop_position = NaN;
        cmd1.velocity = m1_velocity;
        cmd1.velocity_limit = m1_limit * config.velocity_limit_scale;
        cmd1.accel_limit = config.accel_limit;
        cmd1.maximum_torque = config.max_torque;
        cmd1.kp_scale = config.kp_scale;
        cmd1.kd_scale = config.kd_scale;
        cmd1.feedforward_torque = 0.0;
        cmd1.watchdog_timeout = NaN;
        motors[m1_id]->SetPosition(cmd1, &position_fmt);
        
        Moteus::PositionMode::Command cmd2;
        cmd2.position = NaN;
        cmd2.stop_position = NaN;
        cmd2.velocity = m2_velocity;
        cmd2.velocity_limit = m2_limit * config.velocity_limit_scale;
        cmd2.accel_limit = config.accel_limit;
        cmd2.maximum_torque = config.max_torque;
        cmd2.kp_scale = config.kp_scale;
        cmd2.kd_scale = config.kd_scale;
        cmd2.feedforward_torque = 0.0;
        cmd2.watchdog_timeout = NaN;
        motors[m2_id]->SetPosition(cmd2, &position_fmt);
    }
    
    return both_settled;
}

//——————————————————————————————————————————————————————————————————————————————
//  Single Motor Control Function
//——————————————————————————————————————————————————————————————————————————————

bool controlSingleMotor(SingleMotorConfig& config, ACAN2517FD& can_bus, bool log_this_cycle) {
    int motor_id = config.motor_id;
    
    // Static state variables (per motor)
    static bool initialized[14] = {false};
    static unsigned long fault_clear_time[14] = {0};
    static bool fault_clearing[14] = {false};
    static float prev_target[14];
    static float vel_prev[14] = {0.0f};
    static float acc_prev[14] = {0.0f};
    static unsigned long last_ms[14] = {0};
    static bool hold_latched[14] = {false};
    static unsigned long settle_time[14] = {0};
    
    // Initialize on first call
    if (!initialized[motor_id]) {
        prev_target[motor_id] = NAN;
        initialized[motor_id] = true;
    }
    
    // Non-blocking fault clearing
    if (fault_clearing[motor_id]) {
        if (millis() - fault_clear_time[motor_id] >= 50) {
            fault_clearing[motor_id] = false;
        } else {
            return false; // Still waiting
        }
    }
    
    auto vals_check = motors[motor_id]->last_result().values;
    int fault = static_cast<int>(vals_check.fault);
    if (fault != 0) {
        Serial.print(F("  [M"));
        Serial.print(motor_id + 1);
        Serial.print(F("] Fault "));
        Serial.print(fault);
        Serial.println(F(" clearing with Stop..."));
        motors[motor_id]->MakeStop();
        can_bus.poll();
        fault_clearing[motor_id] = true;
        fault_clear_time[motor_id] = millis();
        return false;
    }
    
    // Get target from motorTargets array
    float target_rel = motorTargets[motor_id];
    
    // Detect target change
    bool target_changed = false;
    if (!isfinite(prev_target[motor_id])) {
        prev_target[motor_id] = target_rel;
    } else if (fabs(target_rel - prev_target[motor_id]) > 0.002f) { // ~0.72°
        target_changed = true;
        prev_target[motor_id] = target_rel;
    }
    
    // Get current position from external encoder
    auto vals = motors[motor_id]->last_result().values;
    float pos_raw = vals.abs_position;
    
    // Safety: Skip control if encoder invalid (prevent NaN propagation)
    if (!isfinite(pos_raw)) {
        motorSettled[motor_id] = false;
        return false;
    }
    
    // Apply zero offset to get signed domain [-0.5, 0.5)
    float cur_rel = pos_raw - config.encoder_zero;
    
    // Update cache
    if (config.cache_abs) *config.cache_abs = pos_raw;
    if (config.cache_current) *config.cache_current = cur_rel;
    
    // Calculate error (direct path - no wrapping due to physical limits)
    float diff = target_rel - cur_rel;
    float err_deg = fabs(diff) * 360.0f;
    
    // Adaptive deadband
    float deadband;
    if (err_deg > 30.0f) deadband = 0.020f;       // 7.2°
    else if (err_deg > 10.0f) deadband = 0.015f;  // 5.4°
    else deadband = 0.008f;                        // 2.9°
    
    // Hysteretic settle/exit bands
    bool settled = fabs(diff) < deadband;
    float deadband_exit = deadband * 10.0f; // ultra-wide band
    if (deadband_exit < deadband + 0.056f) deadband_exit = deadband + 0.056f; // +~20° minimum
    
    // Break hold if target changed
    if (target_changed) {
        hold_latched[motor_id] = false;
        settle_time[motor_id] = 0;
    }
    
    if (!hold_latched[motor_id] && settled) {
        hold_latched[motor_id] = true;
        settle_time[motor_id] = millis();
    }
    
    // Require minimum 500ms settle before allowing exit
    bool settle_timer_ok = (millis() - settle_time[motor_id]) > 500;
    if (hold_latched[motor_id] && fabs(diff) <= deadband_exit && settle_timer_ok) {
        // Position hold mode
        float motor_pos = motors[motor_id]->last_result().values.position;
        Moteus::PositionMode::Command stop_cmd;
        stop_cmd.position = motor_pos;
        stop_cmd.stop_position = NaN;
        stop_cmd.velocity = 0.0f;
        stop_cmd.velocity_limit = 0.1f;
        stop_cmd.accel_limit = 1.0f;
        stop_cmd.maximum_torque = config.max_torque;
        stop_cmd.kp_scale = 2.0f;  // Double stiffness
        stop_cmd.kd_scale = 1.5f;  // Extra damping
        stop_cmd.feedforward_torque = 0.0f;
        stop_cmd.watchdog_timeout = NaN;
        motors[motor_id]->SetPosition(stop_cmd, &position_fmt);
        
        // Reset smoothers
        vel_prev[motor_id] = 0.0f;
        acc_prev[motor_id] = 0.0f;
        last_ms[motor_id] = millis();
        
        motorSettled[motor_id] = true;
        return true;
    }
    
    motorSettled[motor_id] = false;
    
    // Adaptive velocity scaling
    float adaptive_velocity;
    if (err_deg > 4.0f) adaptive_velocity = config.max_velocity * 4.0f;
    else if (err_deg > 1.25f) adaptive_velocity = config.max_velocity * 2.8f;
    else adaptive_velocity = config.max_velocity * 2.0f;
    if (adaptive_velocity > 28.8f) adaptive_velocity = 28.8f;
    
    // Velocity control
    float velocity = diff * config.kp_velocity;
    velocity = constrain(velocity, -adaptive_velocity, adaptive_velocity);
    
    // Smooth acceleration with jerk limiting
    unsigned long now_ms = millis();
    float dt = (last_ms[motor_id] == 0) ? 0.02f : ((now_ms - last_ms[motor_id]) / 1000.0f);
    last_ms[motor_id] = now_ms;
    
    if (target_changed && dt > 0.05f) dt = 0.02f;
    
    float slew_rate = config.accel_limit;
    float a_des = (velocity - vel_prev[motor_id]) / dt;
    
    // Jerk limit (disabled)
    // float jerk_max = (err_deg > 8.0f) ? 80.0f : (err_deg > 2.5f) ? 40.0f : 20.0f;
    // float da_max = jerk_max * dt;
    // float a_delta = a_des - acc_prev[motor_id];
    // if (a_delta > da_max) a_delta = da_max;
    // if (a_delta < -da_max) a_delta = -da_max;
    // float a_cmd = acc_prev[motor_id] + a_delta;
    
    float a_cmd = a_des;  // Direct acceleration without jerk limiting
    if (a_cmd > slew_rate) a_cmd = slew_rate;
    if (a_cmd < -slew_rate) a_cmd = -slew_rate;
    
    float velocity_slewed = vel_prev[motor_id] + a_cmd * dt;
    acc_prev[motor_id] = a_cmd;
    vel_prev[motor_id] = velocity_slewed;
    
    // Send velocity command
    Moteus::PositionMode::Command cmd;
    cmd.position = NaN;
    cmd.stop_position = NaN;
    cmd.velocity = velocity_slewed;
    cmd.velocity_limit = adaptive_velocity * config.velocity_limit_scale;
    cmd.accel_limit = config.accel_limit * 0.5f;  // Reduced for wider decel zone
    cmd.maximum_torque = config.max_torque;
    cmd.kp_scale = config.kp_scale;
    cmd.kd_scale = config.kd_scale;
    cmd.feedforward_torque = 0.0f;
    cmd.watchdog_timeout = NaN;
    motors[motor_id]->SetPosition(cmd, &position_fmt);
    
    if (log_this_cycle) {
        Serial.print(F("  [M"));
        Serial.print(motor_id + 1);
        Serial.print(F("] tar="));
        Serial.print(target_rel * 360.0f, 1);
        Serial.print(F("° cur="));
        Serial.print(cur_rel * 360.0f, 1);
        Serial.print(F("° err="));
        Serial.print(diff * 360.0f, 1);
        Serial.print(F("° vel="));
        Serial.println(velocity_slewed, 2);
    }
    
    return true;
}

//——————————————————————————————————————————————————————————————————————————————
//  Fault Management
//——————————————————————————————————————————————————————————————————————————————

/**
 * Check motor for faults and perform non-blocking fault clearing if needed.
 * 
 * @param motor_id Motor index (0-13)
 * @param can_bus CAN bus instance to use for communication
 * @return true if motor is ready (no fault or fault cleared), false if fault clearing in progress (skip this cycle)
 */
bool checkAndClearMotorFault(int motor_id, ACAN2517FD& can_bus) {
    // Per-motor fault clearing state (static to persist across calls)
    static unsigned long fault_clear_time[14] = {0};
    static bool fault_clearing[14] = {false};
    
    // Check if currently in fault clearing wait period
    if (fault_clearing[motor_id]) {
        if (millis() - fault_clear_time[motor_id] >= 50) {
            // Wait period complete, ready to proceed
            fault_clearing[motor_id] = false;
            return true;
        } else {
            // Still waiting, skip this motor for now
            return false;
        }
    }
    
    // Check for faults
    auto motor_values = motors[motor_id]->last_result().values;
    int fault_code = static_cast<int>(motor_values.fault);
    
    if (fault_code != 0) {
        // Check temperature - if critical (>70°C), do NOT clear fault
        float temp = motor_values.motor_temperature;
        if (temp > 70.0) {
            Serial.print(F("  [M"));
            Serial.print(motor_id + 1);
            Serial.print(F("] CRITICAL TEMPERATURE "));
            Serial.print(temp, 1);
            Serial.println(F("°C - Motor stopped permanently!"));
            motors[motor_id]->MakeStop();
            can_bus.poll();
            return false;  // Do not clear fault, keep motor stopped
        }
        
        Serial.print(F("  [M"));
        Serial.print(motor_id + 1);
        Serial.print(F("] Fault "));
        Serial.print(fault_code);
        Serial.println(F(" clearing with Stop..."));
        
        // Send Stop command to clear fault
        motors[motor_id]->MakeStop();
        can_bus.poll();
        
        // Start fault clearing wait period
        fault_clearing[motor_id] = true;
        fault_clear_time[motor_id] = millis();
        
        return false;  // Skip this motor for now
    }
    
    // No fault, ready to proceed
    return true;
}

/**
 * Generate fault code based on motor temperatures (M1-M6) and control state.
 * Reads temperatures directly from motor status.
 * 
 * @param control_active Whether XBee control is active
 * @return Fault code byte with following bits:
 *         bit 0-5: M1-M6 Temperature warning (>60°C)
 *         bit 6: Any motor temperature critical (>70°C)
 *         bit 7: XBee control not active
 */
uint8_t getMotorTemperatureFaultCode(bool control_active) {
    uint8_t fault_code = 0;
    
    bool any_critical = false;
    
    // Check temperatures for motors 1-6
    for (int i = 0; i < 6; i++) {
        float temp = motors[i]->last_result().values.motor_temperature;
        
        // Set warning bit for this motor if >60°C
        if (temp > 60.0) {
            fault_code |= (1 << i);  // Set bit i for motor i+1
        }
        
        // Check for critical temperature >70°C
        if (temp > 70.0) {
            any_critical = true;
        }
    }
    
    // Set critical bit if any motor is >70°C
    if (any_critical) {
        fault_code |= 0x40;  // bit 6
    }
    
    // Control state
    if (!control_active) {
        fault_code |= 0x80;  // bit 7
    }
    
    return fault_code;
}

//——————————————————————————————————————————————————————————————————————————————
//  Diagnostics and Monitoring
//——————————————————————————————————————————————————————————————————————————————

void checkMotorTemperature() {
  static unsigned long lastTempCheckTime = 0;
  if (millis() - lastTempCheckTime < 1000) return;  // Check every second
  lastTempCheckTime = millis();
  
  for (int i = 0; i < 14; i++) {
    float temp = motors[i]->last_result().values.motor_temperature;
    if (temp > 60.0) {
      Serial.print(F("[TEMP WARNING] Motor ")); Serial.print(i + 1);
      Serial.print(F(": ")); Serial.print(temp, 1); Serial.println(F("°C"));
      
      // Stop all motors if temperature is critical
      if (temp > 70.0) {
        Serial.println(F("[EMERGENCY] Temperature critical! Stopping all motors"));
        for (int j = 0; j < 14; j++) {
          motors[j]->SetStop();
        }
        displayStatus("TEMP ERROR!");
        while(1) delay(1000);
      }
    }
  }
}
