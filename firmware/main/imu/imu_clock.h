#pragma once

#include <cstdint>

// Clock output on the IMU module's shared INT2 / CLKIN / DEN pin. The LEDC is
// configured only after the sensor has been identified, and the pin stays high
// impedance until then.

namespace imu_clock {

bool startExternal32k();   // ICM-45686 CLKIN, 32.000 kHz
bool startDataEnable1600(); // LSM6DSV DEN, 1.600 kHz
void release();            // stop LEDC and return the pin to input

}  // namespace imu_clock
