#pragma once

#include <stdint.h>
#include "fc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t sample_count; // 采样计数
} FlightController;

void flight_controller_init(FlightController* fc);

void flight_controller_update(FlightController* fc, const FcImuSample* imu_sample, FcMotorOutput* motor_output);

#ifdef __cplusplus
}
#endif
