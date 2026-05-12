#ifndef MOTION_SENSOR_H
#define MOTION_SENSOR_H

#include <stdint.h>
#include "esp_err.h"

typedef struct {
    int16_t accel_x_raw;
    int16_t accel_y_raw;
    int16_t accel_z_raw;

    int16_t temp_raw;

    int16_t gyro_x_raw;
    int16_t gyro_y_raw;
    int16_t gyro_z_raw;
} motion_sensor_raw_data_t;

typedef struct {
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;

    float temp_c;

    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;

    float roll_deg;
    float pitch_deg;

    float roll_filtered_deg;
    float pitch_filtered_deg;
} motion_sensor_data_t;

esp_err_t motion_sensor_init(void);

esp_err_t motion_sensor_read_raw(motion_sensor_raw_data_t *raw);

esp_err_t motion_sensor_read_data(motion_sensor_data_t *data);

void motion_sensor_calibrate(void);

#endif