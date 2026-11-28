#include <stdio.h>
#include <math.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

static const char *TAG = "ADC_S3_POT";

// Для ESP32-S3: GPIO1 відповідає ADC1_CHANNEL_0
#define POT_ADC_UNIT        ADC_UNIT_1
#define POT_ADC_CHANNEL     ADC_CHANNEL_6   // GPIO1 на ESP32-S3
#define POT_ADC_ATTEN       ADC_ATTEN_DB_12 // ~0..3300 мВ
#define POT_ADC_BITWIDTH    ADC_BITWIDTH_12 // 12 біт (0..4095)

#define VREF_MAX_MV         3300.0f         // Номінальна верхня межа для ручної формули (мВ)
#define SAMPLE_PERIOD_MS    100             // Період опитування (~100 мс)
#define MEASUREMENTS_COUNT  5               // Кількість рядків у кожній таблиці

static bool adc_s3_calibration_init(adc_unit_t unit,
                                    adc_channel_t channel,
                                    adc_atten_t atten,
                                    adc_bitwidth_t bitwidth,
                                    adc_cali_handle_t *out_handle)
{
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;
    bool calibrated = false;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = unit,
        .chan = channel,
        .atten = atten,
        .bitwidth = bitwidth,
    };
    ret = adc_cali_create_scheme_curve_fitting(&cali_config, &handle);
    if (ret == ESP_OK) {
        calibrated = true;
    }
#endif

    *out_handle = handle;
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Калібрування ESP32-S3 (curve fitting) увімкнено");
    } else if (ret == ESP_ERR_NOT_SUPPORTED) {
        ESP_LOGW(TAG, "eFuse калібрування недоступне, використовується резервне значення");
    } else {
        ESP_LOGE(TAG, "Помилка ініціалізації калібрування: %s", esp_err_to_name(ret));
    }

    return calibrated;
}

void app_main(void)
{
    adc_oneshot_unit_handle_t adc_handle = NULL;
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = POT_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle));

    adc_oneshot_chan_cfg_t chan_config = {
        .atten = POT_ADC_ATTEN,
        .bitwidth = POT_ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, POT_ADC_CHANNEL, &chan_config));

    adc_cali_handle_t cali_handle = NULL;
    bool is_calibrated = adc_s3_calibration_init(POT_ADC_UNIT,
                                                 POT_ADC_CHANNEL,
                                                 POT_ADC_ATTEN,
                                                 POT_ADC_BITWIDTH,
                                                 &cali_handle);

    const int max_raw = (1 << 12) - 1; // 4095

    printf("\nESP32-S3 ADC1 Ch%d (GPIO1) | 12-bit (0..%d) | Atten 12dB | Vref_max=%.0f mV\n",
           POT_ADC_CHANNEL, max_raw, VREF_MAX_MV);

    while (1) {
        printf("\nRAW   U_manual(mV)  U_cali(mV)  Error(%%)\n");
        printf("------------------------------------------\n");

        for (int i = 0; i < MEASUREMENTS_COUNT; i++) {
            int raw = 0;
            ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, POT_ADC_CHANNEL, &raw));

            float u_manual_mv = ((float)raw / (float)max_raw) * VREF_MAX_MV;

            int cali_mv = 0;
            if (is_calibrated && cali_handle != NULL) {
                ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali_handle, raw, &cali_mv));
            } else {
                cali_mv = (int)lroundf(u_manual_mv);
            }

            float error_pct = 0.0f;
            if (cali_mv > 0) {
                error_pct = (fabsf(u_manual_mv - (float)cali_mv) / (float)cali_mv) * 100.0f;
            }

            printf("%4d  %12.1f  %10d  %8.2f\n", raw, u_manual_mv, cali_mv, error_pct);

            vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
        }
    }
}