#pragma once

typedef struct {
    float gyro_rad_s[3]; // 陀螺仪三轴角速度
    float accel_m_s2[3]; // 加速度计三轴加速度
    float dt_s;         // 时间间隔
} FcImuSample;


typedef struct {
    float motor[4];
} FcMotorOutput;
