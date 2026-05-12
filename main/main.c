#include "esp_log.h"
#include "esp_err.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "motion_sensor.h"

#define LOOP_DELAY_MS 100

static const char *TAG = "MAIN";

void app_main(void) {
    esp_err_t ret = motion_sensor_init();

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Erro ao inicializar sensor: %s", esp_err_to_name(ret));
        return;
    }

    motion_sensor_calibrate();

    while (1) {
        motion_sensor_data_t data;

        ret = motion_sensor_read_data(&data);

        if (ret == ESP_OK) {
            ESP_LOGI(
                TAG,
                "Roll:%.2f Pitch:%.2f",
                data.roll_filtered_deg,
                data.pitch_filtered_deg
            );
        } else {
            ESP_LOGE(TAG, "Erro ao ler sensor: %s", esp_err_to_name(ret));
        }

        vTaskDelay(pdMS_TO_TICKS(LOOP_DELAY_MS));
    }
}