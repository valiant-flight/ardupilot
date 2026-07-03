#include "AP_InertialSensor_IMU118.h"

#if AP_INERTIALSENSOR_IMU118_ENABLED

#include <stdio.h>

#include <AP_Math/AP_Math.h>

constexpr uint8_t AP_InertialSensor_IMU118::FRAME_HEADER[];

AP_InertialSensor_IMU118::AP_InertialSensor_IMU118(AP_InertialSensor &imu, AP_HAL::UARTDriver *_uart, uint8_t _serial_port) :
    AP_InertialSensor_Backend(imu),
    uart(_uart),
    serial_port(_serial_port)
{
}

void AP_InertialSensor_IMU118::start()
{
    if (uart == nullptr) {
        return;
    }

    uart->begin(BAUDRATE);

    if (!_imu.register_gyro(gyro_instance, OUTPUT_RATE_HZ,
                             AP_HAL::Device::make_bus_id(AP_HAL::Device::BUS_TYPE_SERIAL, serial_port, 1, DEVTYPE_SERIAL)) ||
        !_imu.register_accel(accel_instance, OUTPUT_RATE_HZ,
                              AP_HAL::Device::make_bus_id(AP_HAL::Device::BUS_TYPE_SERIAL, serial_port, 2, DEVTYPE_SERIAL))) {
        return;
    }

    started = true;
}

bool AP_InertialSensor_IMU118::update()
{
    if (started) {
        update_gyro(gyro_instance);
        update_accel(accel_instance);
    }
    return started;
}

void AP_InertialSensor_IMU118::accumulate()
{
    read_uart();
}

void AP_InertialSensor_IMU118::read_uart()
{
    if (uart == nullptr) {
        return;
    }

    uint8_t b;
    while (uart->read(b)) {
        if (buf_len < ARRAY_SIZE(FRAME_HEADER)) {
            if (b == FRAME_HEADER[buf_len]) {
                buf[buf_len++] = b;
            } else if (b == FRAME_HEADER[0]) {
                buf[0] = b;
                buf_len = 1;
            } else {
                buf_len = 0;
            }
            continue;
        }

        buf[buf_len++] = b;
        if (buf_len == FRAME_LEN) {
            uint8_t bcc = 0;
            for (uint8_t i=0; i<FRAME_LEN-2; i++) {
                bcc ^= buf[i];
            }
            if (bcc == buf[FRAME_LEN-1]) {
                parse_frame(buf);
            }
            buf_len = 0;
        }
    }
}

void AP_InertialSensor_IMU118::parse_frame(const uint8_t *frame)
{
    if (!started) {
        return;
    }

    float gyro_xyz[3];
    float accel_xyz[3];
    int16_t temp_raw;

    memcpy(gyro_xyz, &frame[3], sizeof(gyro_xyz));
    memcpy(accel_xyz, &frame[15], sizeof(accel_xyz));
    memcpy(&temp_raw, &frame[27], sizeof(temp_raw));

    Vector3f gyro{float(radians(gyro_xyz[0])), float(radians(gyro_xyz[1])), float(radians(gyro_xyz[2]))};
    Vector3f accel{accel_xyz[0], accel_xyz[1], accel_xyz[2]};
    const float temperature = temp_raw * (200.0f / 32768.0f);

    const uint64_t sample_us = AP_HAL::micros64();

    _notify_new_gyro_sensor_rate_sample(gyro_instance, gyro);
    _rotate_and_correct_gyro(gyro_instance, gyro);
    _notify_new_gyro_raw_sample(gyro_instance, gyro, sample_us);

    _rotate_and_correct_accel(accel_instance, accel);
    _notify_new_accel_raw_sample(accel_instance, accel, sample_us);

    _publish_temperature(accel_instance, temperature);
}

bool AP_InertialSensor_IMU118::get_output_banner(char* banner, uint8_t banner_len)
{
    snprintf(banner, banner_len, "IMU%u: IMU118 %uHz", gyro_instance, unsigned(OUTPUT_RATE_HZ));
    return true;
}

#endif  // AP_INERTIALSENSOR_IMU118_ENABLED
