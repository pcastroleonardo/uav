#include "motion_sensor.h"

#include <math.h>
#include <stddef.h>

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define I2C_SDA_GPIO GPIO_NUM_21
#define I2C_SCL_GPIO GPIO_NUM_22
#define I2C_PORT     I2C_NUM_0

#define MPU6050_ADDR           0x68
#define MPU6050_PWR_MGMT_1     0x6B
#define MPU6050_ACCEL_XOUT_H   0x3B

#define ACCEL_SENSITIVITY_2G      16384.0f
#define GYRO_SENSITIVITY_250DPS   131.0f

#define COMPLEMENTARY_FILTER_ALPHA 0.98f
#define CALIBRATION_SAMPLES        10000

#define RAD_TO_DEG 57.2957795131f

static const char *TAG = "MOTION_SENSOR";

static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t mpu_handle;

static float accel_x_offset = 0.0f;
static float accel_y_offset = 0.0f;
static float accel_z_offset = 0.0f;

static float gyro_x_offset = 0.0f;
static float gyro_y_offset = 0.0f;
static float gyro_z_offset = 0.0f;

static float roll_filtered_deg = 0.0f;
static float pitch_filtered_deg = 0.0f;
static int64_t last_filter_time_us = 0;

static esp_err_t motion_sensor_write_register(uint8_t reg_addr, uint8_t data) {
    uint8_t write_buf[2] = {reg_addr, data};

    return i2c_master_transmit(
        mpu_handle,
        write_buf,
        sizeof(write_buf),
        1000
    );
}

static esp_err_t motion_sensor_read_registers(
    uint8_t reg_addr,
    uint8_t *data,
    size_t len
) {
    return i2c_master_transmit_receive(
        mpu_handle,
        &reg_addr,
        1,
        data,
        len,
        1000
    );
}

static int16_t combine_bytes(uint8_t high, uint8_t low) {
    return (int16_t)((high << 8) | low);
}

static esp_err_t motion_sensor_i2c_init(void) {
    i2c_master_bus_config_t i2c_bus_config = {
        .i2c_port = I2C_PORT,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t ret = i2c_new_master_bus(&i2c_bus_config, &bus_handle);

    if (ret != ESP_OK) {
        return ret;
    }

    i2c_device_config_t mpu_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_ADDR,
        .scl_speed_hz = 400000,
    };

    return i2c_master_bus_add_device(
        bus_handle,
        &mpu_config,
        &mpu_handle
    );
}

esp_err_t motion_sensor_init(void) {
    ESP_LOGI(TAG, "Inicializando sensor de movimento...");

    esp_err_t ret = motion_sensor_i2c_init();

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Erro ao inicializar I2C: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "Inicializando MPU-6050 no endereco 0x%02X", MPU6050_ADDR);

    ret = motion_sensor_write_register(MPU6050_PWR_MGMT_1, 0x00);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Erro ao acordar MPU-6050: %s", esp_err_to_name(ret));
        return ret;
    }

    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(TAG, "Sensor de movimento inicializado");

    return ESP_OK;
}

esp_err_t motion_sensor_read_raw(motion_sensor_raw_data_t *raw) {
    if (raw == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t raw_data[14];

    esp_err_t ret = motion_sensor_read_registers(
        MPU6050_ACCEL_XOUT_H,
        raw_data,
        sizeof(raw_data)
    );

    if (ret != ESP_OK) {
        return ret;
    }

    raw->accel_x_raw = combine_bytes(raw_data[0], raw_data[1]);
    raw->accel_y_raw = combine_bytes(raw_data[2], raw_data[3]);
    raw->accel_z_raw = combine_bytes(raw_data[4], raw_data[5]);

    raw->temp_raw = combine_bytes(raw_data[6], raw_data[7]);

    raw->gyro_x_raw = combine_bytes(raw_data[8], raw_data[9]);
    raw->gyro_y_raw = combine_bytes(raw_data[10], raw_data[11]);
    raw->gyro_z_raw = combine_bytes(raw_data[12], raw_data[13]);

    return ESP_OK;
}

static void motion_sensor_convert_data(
    const motion_sensor_raw_data_t *raw,
    motion_sensor_data_t *data
) {
    float accel_x_corrected = raw->accel_x_raw - accel_x_offset;
    float accel_y_corrected = raw->accel_y_raw - accel_y_offset;
    float accel_z_corrected = raw->accel_z_raw - accel_z_offset;

    float gyro_x_corrected = raw->gyro_x_raw - gyro_x_offset;
    float gyro_y_corrected = raw->gyro_y_raw - gyro_y_offset;
    float gyro_z_corrected = raw->gyro_z_raw - gyro_z_offset;

    data->accel_x_g = accel_x_corrected / ACCEL_SENSITIVITY_2G;
    data->accel_y_g = accel_y_corrected / ACCEL_SENSITIVITY_2G;
    data->accel_z_g = accel_z_corrected / ACCEL_SENSITIVITY_2G;

    data->temp_c = (raw->temp_raw / 340.0f) + 36.53f;

    data->gyro_x_dps = gyro_x_corrected / GYRO_SENSITIVITY_250DPS;
    data->gyro_y_dps = gyro_y_corrected / GYRO_SENSITIVITY_250DPS;
    data->gyro_z_dps = gyro_z_corrected / GYRO_SENSITIVITY_250DPS;

    data->roll_deg = atan2f(
        data->accel_x_g,
        sqrtf(
            data->accel_y_g * data->accel_y_g +
            data->accel_z_g * data->accel_z_g
        )
    ) * RAD_TO_DEG;

    data->pitch_deg = atan2f(
        data->accel_y_g,
        sqrtf(
            data->accel_x_g * data->accel_x_g +
            data->accel_z_g * data->accel_z_g
        )
    ) * RAD_TO_DEG;
}

static void complementary_filter_update(motion_sensor_data_t *data) {
    int64_t now_us = esp_timer_get_time();

    if (last_filter_time_us == 0) {
        last_filter_time_us = now_us;

        roll_filtered_deg = data->roll_deg;
        pitch_filtered_deg = data->pitch_deg;

        data->roll_filtered_deg = roll_filtered_deg;
        data->pitch_filtered_deg = pitch_filtered_deg;

        return;
    }

    float dt = (now_us - last_filter_time_us) / 1000000.0f;
    last_filter_time_us = now_us;

    float roll_gyro = roll_filtered_deg + (data->gyro_x_dps * dt);
    float pitch_gyro = pitch_filtered_deg + (data->gyro_y_dps * dt);

    roll_filtered_deg =
        (COMPLEMENTARY_FILTER_ALPHA * roll_gyro) +
        ((1.0f - COMPLEMENTARY_FILTER_ALPHA) * data->roll_deg);

    pitch_filtered_deg =
        (COMPLEMENTARY_FILTER_ALPHA * pitch_gyro) +
        ((1.0f - COMPLEMENTARY_FILTER_ALPHA) * data->pitch_deg);

    data->roll_filtered_deg = roll_filtered_deg;
    data->pitch_filtered_deg = pitch_filtered_deg;
}

esp_err_t motion_sensor_read_data(motion_sensor_data_t *data) {
    if (data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    motion_sensor_raw_data_t raw;

    esp_err_t ret = motion_sensor_read_raw(&raw);

    if (ret != ESP_OK) {
        return ret;
    }

    motion_sensor_convert_data(&raw, data);
    complementary_filter_update(data);

    return ESP_OK;
}

void motion_sensor_calibrate(void) {
    ESP_LOGI(TAG, "Calibrando sensor de movimento...");
    ESP_LOGI(TAG, "Deixe o sensor parado e reto sobre a mesa.");

    int64_t accel_sum_x = 0;
    int64_t accel_sum_y = 0;
    int64_t accel_sum_z = 0;

    int64_t gyro_sum_x = 0;
    int64_t gyro_sum_y = 0;
    int64_t gyro_sum_z = 0;

    int valid_samples = 0;

    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
        motion_sensor_raw_data_t raw;

        esp_err_t ret = motion_sensor_read_raw(&raw);

        if (ret == ESP_OK) {
            accel_sum_x += raw.accel_x_raw;
            accel_sum_y += raw.accel_y_raw;
            accel_sum_z += raw.accel_z_raw;

            gyro_sum_x += raw.gyro_x_raw;
            gyro_sum_y += raw.gyro_y_raw;
            gyro_sum_z += raw.gyro_z_raw;

            valid_samples++;
        }

        vTaskDelay(pdMS_TO_TICKS(2));
    }

    if (valid_samples == 0) {
        ESP_LOGE(TAG, "Falha na calibracao: nenhuma amostra valida.");
        return;
    }

    float accel_x_avg = (float)accel_sum_x / valid_samples;
    float accel_y_avg = (float)accel_sum_y / valid_samples;
    float accel_z_avg = (float)accel_sum_z / valid_samples;

    float gyro_x_avg = (float)gyro_sum_x / valid_samples;
    float gyro_y_avg = (float)gyro_sum_y / valid_samples;
    float gyro_z_avg = (float)gyro_sum_z / valid_samples;

    accel_x_offset = accel_x_avg;
    accel_y_offset = accel_y_avg;
    accel_z_offset = accel_z_avg - ACCEL_SENSITIVITY_2G;

    gyro_x_offset = gyro_x_avg;
    gyro_y_offset = gyro_y_avg;
    gyro_z_offset = gyro_z_avg;

    ESP_LOGI(TAG, "Offsets do acelerometro:");
    ESP_LOGI(
        TAG,
        "X: %.2f | Y: %.2f | Z: %.2f",
        accel_x_offset,
        accel_y_offset,
        accel_z_offset
    );

    ESP_LOGI(TAG, "Offsets do giroscopio:");
    ESP_LOGI(
        TAG,
        "X: %.2f | Y: %.2f | Z: %.2f",
        gyro_x_offset,
        gyro_y_offset,
        gyro_z_offset
    );
}