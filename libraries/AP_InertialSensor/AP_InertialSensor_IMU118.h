/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  driver for the IMU118 UART inertial measurement unit. The sensor
  streams a fixed-size binary frame with raw gyro/accel/temperature
  data, no attitude output.
 */
#pragma once

#include "AP_InertialSensor_config.h"

#if AP_INERTIALSENSOR_IMU118_ENABLED

#include <AP_HAL/AP_HAL.h>
#include "AP_InertialSensor.h"
#include "AP_InertialSensor_Backend.h"

class AP_InertialSensor_IMU118 : public AP_InertialSensor_Backend
{
public:
    AP_InertialSensor_IMU118(AP_InertialSensor &imu, AP_HAL::UARTDriver *uart, uint8_t serial_port);

    void start() override;
    bool update() override;
    void accumulate() override;

    // get a startup banner to output to the GCS
    bool get_output_banner(char* banner, uint8_t banner_len) override;

private:
    // IMU118 Data Frame Protocol (manual Table 3)
    static constexpr uint8_t FRAME_LEN = 34;
    static constexpr uint8_t FRAME_HEADER[3] = { 0xBD, 0xDB, 0x0A };
    static constexpr uint32_t BAUDRATE = 921600;
    static constexpr uint16_t OUTPUT_RATE_HZ = 400;

    // parse a complete, checksum-verified frame and publish samples
    void parse_frame(const uint8_t *frame);

    // read and frame bytes available on the uart, calling parse_frame()
    // for each complete valid frame found
    void read_uart();

    AP_HAL::UARTDriver *uart;
    const uint8_t serial_port;
    bool started = false;

    // frame reassembly state
    uint8_t buf[FRAME_LEN];
    uint8_t buf_len = 0;
};

#endif  // AP_INERTIALSENSOR_IMU118_ENABLED
