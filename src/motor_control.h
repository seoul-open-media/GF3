#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <ACAN2517FD.h>
#include <Moteus.h>

// External references to motor objects (defined in main.cpp)
extern Moteus* motors[14];
extern Moteus::PositionMode::Command position_cmd[14];
extern Moteus::PositionMode::Format position_fmt;

// Motor control arrays (from xbee.cpp)
extern float motorTargets[14];
extern float motorVelocities[14];
extern bool motorSettled[14];
extern bool motorEngaged[14];

// Global flags
extern volatile bool interruptCommand;
extern volatile bool commandRunning;
extern String pendingCommand;
extern unsigned long lastXBeeCommand;

//——————————————————————————————————————————————————————————————————————————————
//  Motor Configuration Structures
//——————————————————————————————————————————————————————————————————————————————

// Differential Joint Configuration
struct DifferentialJointConfig {
    int motor1_id;              // 축1 모터 인덱스 (0-based array index)
    int motor2_id;              // 축2 모터 인덱스
    float encoder_zero;         // 엔코더 영점 (rev)
    float gear_ratio;           // 기어비
    float max_velocity;         // 최대 속도 (rev/s)
    
    // 축별 각도 제한
    float axis1_limit_min;      // 축1 최소 각도 (rev)
    float axis1_limit_max;      // 축1 최대 각도 (rev)
    float axis2_limit_min;      // 축2 최소 각도 (rev)
    float axis2_limit_max;      // 축2 최대 각도 (rev)
    
    // 제어 파라미터
    float kp_velocity;          // 속도 비례 게인
    float min_velocity;         // 최소 속도
    float max_torque;           // 최대 토크
    float kp_scale;             // PID kp 스케일
    float kd_scale;             // PID kd 스케일
    float accel_limit;          // 가속도 제한
    float velocity_limit_scale; // 속도 제한 배수
    // true  = moteus가 외부인코더(출력축)를 primary로 사용 → velocity 그대로 전송
    // false = moteus가 내부(모터축) 기준 → velocity *= 1/gear_ratio 변환 필요
    bool motor_uses_external_encoder_primary;
    // 외부인코더 방향 부호 (+1.0 또는 -1.0)
    // 모터 양수 회전 시 외부인코더가 증가하면 +1, 감소하면 -1
    float motor1_sign;
    float motor2_sign;
    
    // 캐시 변수 포인터 (디스플레이용)
    float* cache_axis1_current;
    float* cache_axis2_current;
    float* cache_axis1_target;
    float* cache_axis2_target;
};

// Single Motor Configuration
struct SingleMotorConfig {
    int motor_id;               // 모터 인덱스 (0-based array index)
    float encoder_zero;         // 엔코더 영점 (rev)
    float gear_ratio;           // 기어비
    float max_velocity;         // 기본 최대 속도 (rev/s)
    
    // 각도 제한
    float limit_min;            // 최소 각도 (rev, relative)
    float limit_max;            // 최대 각도 (rev, relative)
    
    // 제어 파라미터
    float kp_velocity;          // 속도 비례 게인
    float max_torque;           // 최대 토크
    float kp_scale;             // PID kp 스케일
    float kd_scale;             // PID kd 스케일
    float accel_limit;          // 가속도 제한
    float velocity_limit_scale; // 속도 제한 배수
    
    // 캐시 변수 포인터 (디스플레이용)
    float* cache_abs;           // 절대 위치 캐시
    float* cache_current;       // 상대 위치 캐시
};

//——————————————————————————————————————————————————————————————————————————————
//  Joint Type Enumeration
//——————————————————————————————————————————————————————————————————————————————
enum JointType {
  LEFT_SHOULDER_YAW,      // Motor 1 (single axis Z)
  LEFT_SHOULDER_DIFF,     // Motors 2,3 (differential X,Y)
  LEFT_ELBOW_DIFF,        // Motors 4,5 (differential X,Y)
  LEFT_WRIST_ROLL,        // Motor 6 (single axis X)
  RIGHT_SHOULDER_YAW,     // Motor 7 (single axis Z)
  RIGHT_SHOULDER_DIFF,    // Motors 8,9 (differential X,Y)
  RIGHT_ELBOW_DIFF,       // Motors 10,11 (differential X,Y)
  RIGHT_WRIST_ROLL,       // Motor 12 (single axis X)
  NECK_DIFF               // Motors 13,14 (differential X,Y)
};

//——————————————————————————————————————————————————————————————————————————————
//  Motor Configuration Instances (defined in motor_control.cpp)
//——————————————————————————————————————————————————————————————————————————————

// Cached position values (defined in xbee.cpp)
extern float cachedM1Abs, cachedM1Current;
extern float cachedM6Abs, cachedM6Current;
extern float cachedM2M3_AxisX, cachedM2M3_AxisY, cachedM2M3_AxisX_Target, cachedM2M3_AxisY_Target;
extern float cachedM4M5_Axis1, cachedM4M5_Axis2, cachedM4M5_Axis1_Target, cachedM4M5_Axis2_Target;

// Motor configuration instances
extern SingleMotorConfig m1_config;
extern SingleMotorConfig m6_config;
extern DifferentialJointConfig shoulder_config;
extern DifferentialJointConfig elbow_config;

//——————————————————————————————————————————————————————————————————————————————
//  Function Declarations
//——————————————————————————————————————————————————————————————————————————————

// Real-time motor control functions (used by XBee)
bool controlSingleMotor(SingleMotorConfig& config, ACAN2517FD& can_bus, bool log_this_cycle);
bool controlDifferentialJoint(const DifferentialJointConfig& config, ACAN2517FD& can_bus, bool log_this_cycle);

// Fault management
bool checkAndClearMotorFault(int motor_id, ACAN2517FD& can_bus);
uint8_t getMotorTemperatureFaultCode(bool control_active);

// Diagnostics
void checkMotorTemperature();

#endif
