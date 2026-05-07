#include <stdio.h>
#include <stdint.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"

#define I2C_SDA_GPIO GPIO_NUM_21 // Pino de dados
#define I2C_SCL_GPIO GPIO_NUM_22 // Pino de clock
#define I2C_PORT     I2C_NUM_0   // Canal de comunicação I2C

#define MPU6050_ADDR           0x68 // Endereço MPU6050 no barramento I2C
#define MPU6050_PWR_MGMT_1     0x6B // Endereço do registrador que liga o MPU6050
#define MPU6050_ACCEL_XOUT_H   0x3B // Endereço do registrador do acelerometro. Primeiro de todos os dados (accel x,y,z, temp, gyro x,y,z)

// Escalas padrão do MPU-6050
// ACCEL_CONFIG = 0x00 -> ±2g     -> 16384 LSB/g
// GYRO_CONFIG  = 0x00 -> ±250dps -> 131 LSB/(°/s)
#define ACCEL_SENSITIVITY_2G      16384.0f // Valor tirado do datasheet para conversao para g
#define GYRO_SENSITIVITY_250DPS   131.0f // Valor tirado do datasheet para conversao para °/s

#define COMPLEMENTARY_FILTER_ALPHA 0.98f // peso do gyro, geralmente 0.95 a 0.99
#define LOOP_DELAY_MS 100

#define CALIBRATION_SAMPLES 10000 // Quantidade de amostrar para tirar a calibração

#define RAD_TO_DEG 57.2957795131f // Conversão de radianos para graus

static const char *TAG = "MPU6050"; // Constante para mostrar na tela

static i2c_master_bus_handle_t bus_handle; // variavel referencia para barramento
static i2c_master_dev_handle_t mpu_handle; // Variavel referencia para o sensor mpu

// Variaveis para calibração do sensor
static float accel_x_offset = 0.0f;
static float accel_y_offset = 0.0f;
static float accel_z_offset = 0.0f;

static float gyro_x_offset = 0.0f;
static float gyro_y_offset = 0.0f;
static float gyro_z_offset = 0.0f;

static float roll_filtered_deg = 0.0f;
static float pitch_filtered_deg = 0.0f;
static int64_t last_filter_time_us = 0;

// Estrutura que irá conter todos os dados do sensor
typedef struct {
    int16_t accel_x_raw;
    int16_t accel_y_raw;
    int16_t accel_z_raw;

    int16_t temp_raw;

    int16_t gyro_x_raw;
    int16_t gyro_y_raw;
    int16_t gyro_z_raw;
} mpu6050_raw_data_t;


// Estrutura que conterá todos os dados convertidos do sensor
typedef struct {
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;

    float temp_c;

    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;

    float roll_deg;     // Roll  → inclinação lateral
    float pitch_deg;    // Pitch → inclinação para frente/trás

    float roll_filtered_deg;  // Roll com filtro do gyro
    float pitch_filtered_deg; // pitch com filtro do gyro
} mpu6050_data_t;

static esp_err_t mpu6050_write_register(uint8_t reg_addr, uint8_t data) {
    /*
    Função responsavel por escrever em um registrador do MPU

    Recebe um endereço do registrador e o dado a ser escrito
    */
    uint8_t write_buf[2] = { reg_addr, data };
    return i2c_master_transmit(
        mpu_handle, // Dispositivo 
        write_buf,  // 
        sizeof(write_buf), 
        1000
    );
}

static esp_err_t mpu6050_read_registers(uint8_t reg_addr, uint8_t *data, size_t len) {
    /*
    Função responsavel por ler as informações do acelerometro e do giroscopio

    Receve o endereçõ a ser ligo, uma variavel que contera os dados e o tamanho a ser lido (14 bytes no caso)
    */
    return i2c_master_transmit_receive(
        mpu_handle,  // dispositivo I2C
        &reg_addr,   // Endereço do registrador que será lido
        1,           // quantidade de bytes enviados (Aqui só o endereço do registrador)
        data,        // onde guardar os bytes recebidos
        len,         // quantidade de bytes para ler
        1000         // timeout em ms
    );
}

static int16_t combine_bytes(uint8_t high, uint8_t low){
    /*
        As informações de acelerometro e giroscopio vem em pares:. ex. acc_x_low, acc_x_high
        Esse função combina a parte superior com a inferior formando 16 bits de informação
    */
    return (int16_t)((high << 8) | low);
}

static esp_err_t mpu6050_read_raw(mpu6050_raw_data_t *raw) {
    /*
        Função responsavel por pela leitura dos registradores do acelerometro e gyroscopio

        Essa função recebe um ponteiro para a estrutura que contera os dados crus do MPU6050.
        Essa função retorna o status da resposta do sensor
    */

    uint8_t raw_data[14]; // Array que conterá os dados dos registradores de accel e gyro

    // Recupera 14 bytes de dados, sendo cada posição (low e high) um direcao x,y e z do aceel e gyro
    esp_err_t ret = mpu6050_read_registers(MPU6050_ACCEL_XOUT_H, raw_data, 14);

    // Em caso de erro retorne a response
    if (ret != ESP_OK) {
        return ret;
    }

    // Combina low e high para formar cada campo de 16 bits
    raw->accel_x_raw = combine_bytes(raw_data[0], raw_data[1]);
    raw->accel_y_raw = combine_bytes(raw_data[2], raw_data[3]);
    raw->accel_z_raw = combine_bytes(raw_data[4], raw_data[5]);

    raw->temp_raw = combine_bytes(raw_data[6], raw_data[7]);

    raw->gyro_x_raw = combine_bytes(raw_data[8], raw_data[9]);
    raw->gyro_y_raw = combine_bytes(raw_data[10], raw_data[11]);
    raw->gyro_z_raw = combine_bytes(raw_data[12], raw_data[13]);

    return ESP_OK;
}

static void mpu6050_convert_data(const mpu6050_raw_data_t *raw, mpu6050_data_t *data) {
    /*
        Função responsavel por converter os dados crus do sensor

        Recebe o ponteiro dos dados crus e o ponteiros dos dados convertidos
    */

    // Remove o erro  para calibração do sensor de acelerometro
    float accel_x_corrected = raw->accel_x_raw - accel_x_offset;
    float accel_y_corrected = raw->accel_y_raw - accel_y_offset;
    float accel_z_corrected = raw->accel_z_raw - accel_z_offset;

    // Remove o erro para calibração do sensor de giroscopio
    float gyro_x_corrected = raw->gyro_x_raw - gyro_x_offset;
    float gyro_y_corrected = raw->gyro_y_raw - gyro_y_offset;
    float gyro_z_corrected = raw->gyro_z_raw - gyro_z_offset;

    // Converte o tipo para g
    data->accel_x_g = accel_x_corrected / ACCEL_SENSITIVITY_2G;
    data->accel_y_g = accel_y_corrected / ACCEL_SENSITIVITY_2G;
    data->accel_z_g = accel_z_corrected / ACCEL_SENSITIVITY_2G;

    // Converte para graus
    data->temp_c = (raw->temp_raw / 340.0f) + 36.53f;

    // converte o tipo para graus por segundo 
    data->gyro_x_dps = gyro_x_corrected / GYRO_SENSITIVITY_250DPS;
    data->gyro_y_dps = gyro_y_corrected / GYRO_SENSITIVITY_250DPS;
    data->gyro_z_dps = gyro_z_corrected / GYRO_SENSITIVITY_250DPS;


    // Inclinação lateral
    data->roll_deg =  atan2f(
        data->accel_x_g,
        sqrtf(
            data->accel_y_g * data->accel_y_g +
            data->accel_z_g * data->accel_z_g
        )
    ) * RAD_TO_DEG;

    // Inclinacao frente/tras
    data->pitch_deg = atan2f(
        data->accel_y_g,
        sqrtf(
            data->accel_x_g * data->accel_x_g +
            data->accel_z_g * data->accel_z_g
        )
    ) * RAD_TO_DEG;
}

static void complementary_filter_update(mpu6050_data_t *data) {
    /*
        Filtro complementar para roll e pitch
    */
    int64_t now_us = esp_timer_get_time();

    // Inicializa as variaveis de filtro com o valor atual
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

static void mpu6050_calibrate(void) {
    /*
        Função responsavel por calibrar o sensor MPU6050
    */

    ESP_LOGI(TAG, "Calibrando MPU-6050...");
    ESP_LOGI(TAG, "Deixe o GY-521 parado e reto sobre a mesa.");

    // Variaveis que conterao a soma de cada eixo
    int64_t accel_sum_x = 0;
    int64_t accel_sum_y = 0;
    int64_t accel_sum_z = 0;

    int64_t gyro_sum_x = 0;
    int64_t gyro_sum_y = 0;
    int64_t gyro_sum_z = 0;

    // Quantidade de amostras
    int valid_samples = 0;

    // Itera sobre as extrações
    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
        mpu6050_raw_data_t raw;

        esp_err_t ret = mpu6050_read_raw(&raw);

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

    // Tira a media de cada eixo
    float accel_x_avg = (float)accel_sum_x / valid_samples;
    float accel_y_avg = (float)accel_sum_y / valid_samples;
    float accel_z_avg = (float)accel_sum_z / valid_samples;

    float gyro_x_avg = (float)gyro_sum_x / valid_samples;
    float gyro_y_avg = (float)gyro_sum_y / valid_samples;
    float gyro_z_avg = (float)gyro_sum_z / valid_samples;

    // Acelerômetro parado e reto:
    // X deve ser 0g, Y deve ser 0g, Z deve ser +1g
    accel_x_offset = accel_x_avg;
    accel_y_offset = accel_y_avg;
    accel_z_offset = accel_z_avg - ACCEL_SENSITIVITY_2G;

    // Giroscópio parado:
    // X, Y e Z devem ser 0 °/s
    gyro_x_offset = gyro_x_avg;
    gyro_y_offset = gyro_y_avg;
    gyro_z_offset = gyro_z_avg;

    ESP_LOGI(TAG, "Offsets do acelerometro:");
    ESP_LOGI(TAG, "X: %.2f | Y: %.2f | Z: %.2f",
             accel_x_offset,
             accel_y_offset,
             accel_z_offset);

    ESP_LOGI(TAG, "Offsets do giroscopio:");
    ESP_LOGI(TAG, "X: %.2f | Y: %.2f | Z: %.2f",
             gyro_x_offset,
             gyro_y_offset,
             gyro_z_offset);
}

static void i2c_init(void) {
    /*
        Função responsavel por iniciar a comunicação I2C
    */

   // Configura esp I2C
    i2c_master_bus_config_t i2c_bus_config = {
        .i2c_port = I2C_PORT,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, &bus_handle));

    // Configura sensor MPU I2C
    i2c_device_config_t mpu_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_ADDR,
        .scl_speed_hz = 400000,
    };

    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &mpu_config, &mpu_handle));
}

static void mpu6050_init(void) {
    /*
        Função responsavel por escrever no registrador PWR_MGMT
    */
    ESP_LOGI(TAG, "Inicializando MPU-6050 no endereco 0x%02X", MPU6050_ADDR);

    // Acorda o MPU-6050.
    // O registrador PWR_MGMT_1 inicia com SLEEP ativo.
    ESP_ERROR_CHECK(mpu6050_write_register(MPU6050_PWR_MGMT_1, 0x00));

    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(TAG, "MPU-6050 acordado");
}

void app_main(void) {
    i2c_init();         // Inicia barramento I2C
    mpu6050_init();     // Inicia MPU
    mpu6050_calibrate();// Calibra MPU

    while (1) {
        mpu6050_raw_data_t raw; // Inicializa dados crus do MPU
        mpu6050_data_t data;    // Inicializa dados convertidos MPU

        esp_err_t ret = mpu6050_read_raw(&raw); // Leitura dos dados do sensor

        if (ret == ESP_OK) {
            mpu6050_convert_data(&raw, &data); // Conversão dos dados
            complementary_filter_update(&data);
            /*
            ESP_LOGI(TAG,
                "ACCEL[g] X:%.2f Y:%.2f Z:%.2f | ACC_ANGLE R:%.2f P:%.2f | FILTER R:%.2f P:%.2f | GYRO[dps] X:%.2f Y:%.2f Z:%.2f",
                data.accel_x_g,
                data.accel_y_g,
                data.accel_z_g,
                data.roll_deg,
                data.pitch_deg,
                data.roll_filtered_deg,
                data.pitch_filtered_deg,
                data.gyro_x_dps,
                data.gyro_y_dps,
                data.gyro_z_dps);
            */
            ESP_LOGI(TAG,
                "ACC_ANGLE R:%.2f P:%.2f | FILTER R:%.2f P:%.2f",
                data.roll_deg,
                data.pitch_deg,
                data.roll_filtered_deg,
                data.pitch_filtered_deg
            );
        } else {
            ESP_LOGE(TAG, "Erro ao ler MPU-6050: %s", esp_err_to_name(ret));
        }

        vTaskDelay(pdMS_TO_TICKS(LOOP_DELAY_MS));
    }
}