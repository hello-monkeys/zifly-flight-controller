#include <math.h>
#include "flight_controller.h"

void flight_controller_init(FlightController* fc) {
    fc->sample_count = 0U;
}

void flight_controller_update(
    FlightController* fc, 
    const FcImuSample* imu, 
    FcMotorOutput* motor_output) 
{

    // Increment the sample count
    fc->sample_count++;
    (void)imu;

    for (int i = 0; i < 4; ++i) {
        motor_output->motor[i] = 0.0f;
        // motor_output->motor[i] = NAN;
    }
    // motor_output->motor[2] = 0.12f;
}
