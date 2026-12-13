/* Gas sensor MQ-2 (module with heater + load resistor), reports gas_mv:
 * the module's AO voltage in calibrated millivolts.
 * Enabled by SENSOR_GAS_ENABLED in config.h; pin is SENSOR_GAS_GPIO (D9).
 *
 * Wiring: VCC to 5V (the heater needs 5 V, ~150 mA), GND to GND, AO through
 * a divider (SENSOR_GAS_DIV_TOP_OHM from AO to D9, SENSOR_GAS_DIV_BOTTOM_OHM
 * from D9 to GND) because AO swings up to 5 V and the ADC reads ~3.1 V max.
 * DO stays unconnected (pulled up to 5 V on the module).
 *
 * gas_mv is the AO voltage before the divider, so the hazard thresholds are
 * in the sensor's own millivolts. More gas or smoke -> lower sensor
 * resistance -> higher AO voltage.
 *
 * Warm-up: the heater needs SENSOR_GAS_WARMUP_S after power-on before the
 * reading means anything. Until then read() returns ESP_ERR_NOT_FINISHED, so
 * the registry leaves gas_mv out and the hazard rules omit the hazard key
 * (no false SMOKE, no false SAFE) instead of using a cold reading.
 * Hazard thresholds are NOT here: see HAZARD_SMOKE_* in config.h.
 */
#include "sensor.h"
#include "config.h"

#include <stdbool.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "gas";

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t         s_cali;
static adc_channel_t             s_chan;
static bool                      s_warm;          /* warm-up over (logged once) */
static bool                      s_clip_logged;   /* ADC at its limit (logged once) */

/* pin voltage -> AO voltage: undo the divider */
#define GAS_DIV_NUM (SENSOR_GAS_DIV_TOP_OHM + SENSOR_GAS_DIV_BOTTOM_OHM)
#define GAS_DIV_DEN (SENSOR_GAS_DIV_BOTTOM_OHM)

static esp_err_t gas_init(void)
{
    adc_unit_t unit;
    esp_err_t err = adc_oneshot_io_to_channel(SENSOR_GAS_GPIO, &unit, &s_chan);
    if (err != ESP_OK) return err;
    if (unit != ADC_UNIT_1) {   /* ADC2 is unusable while Wi-Fi is on */
        ESP_LOGE(TAG, "GPIO%d is not an ADC1 pin", SENSOR_GAS_GPIO);
        return ESP_ERR_INVALID_ARG;
    }
    adc_oneshot_unit_init_cfg_t ucfg = { .unit_id = unit, .ulp_mode = ADC_ULP_MODE_DISABLE };
    err = adc_oneshot_new_unit(&ucfg, &s_adc);
    if (err != ESP_OK) return err;
    adc_oneshot_chan_cfg_t ccfg = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT };
    err = adc_oneshot_config_channel(s_adc, s_chan, &ccfg);
    if (err != ESP_OK) return err;

    /* factory eFuse calibration -> real millivolts. Without it a raw
     * reading has no trustworthy unit, so the sensor stays off (no guess). */
    adc_cali_curve_fitting_config_t cal = {
        .unit_id = unit, .chan = s_chan, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    err = adc_cali_create_scheme_curve_fitting(&cal, &s_cali);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "no ADC calibration (%s): gas sensor off", esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "MQ-2 on GPIO%d (ADC1 ch%d), divider %d/%d ohm (x%.2f), %d samples, every %d ms; "
             "warming up for %d s", SENSOR_GAS_GPIO, (int)s_chan, SENSOR_GAS_DIV_TOP_OHM,
             SENSOR_GAS_DIV_BOTTOM_OHM, (double)GAS_DIV_NUM / GAS_DIV_DEN, SENSOR_GAS_SAMPLES,
             SENSOR_GAS_INTERVAL_MS, SENSOR_GAS_WARMUP_S);
    return ESP_OK;
}

static esp_err_t gas_read(sensor_value_t *out, size_t max, size_t *n)
{
    *n = 0;
    if (max < 1) return ESP_ERR_INVALID_SIZE;

    int sum_mv = 0;
    for (int i = 0; i < SENSOR_GAS_SAMPLES; i++) {   /* each conversion takes microseconds */
        int raw, mv;
        esp_err_t err = adc_oneshot_read(s_adc, s_chan, &raw);
        if (err == ESP_OK) err = adc_cali_raw_to_voltage(s_cali, raw, &mv);
        if (err != ESP_OK) return err;
        sum_mv += mv;
    }
    float pin_mv = (float)sum_mv / SENSOR_GAS_SAMPLES;
    float ao_mv = pin_mv * GAS_DIV_NUM / GAS_DIV_DEN;

    /* a cold heater gives meaningless values: no reading until warm */
    if (esp_timer_get_time() < (int64_t)SENSOR_GAS_WARMUP_S * 1000000) return ESP_ERR_NOT_FINISHED;
    if (!s_warm) {
        s_warm = true;
        ESP_LOGW(TAG, "warmed up: gas_mv %.0f now (in clean air this is the baseline; "
                 "SMOKE at %.0f, clears below %.0f)", (double)ao_mv,
                 (double)HAZARD_SMOKE_ON_MV, (double)HAZARD_SMOKE_OFF_MV);
    }
    if (pin_mv >= SENSOR_GAS_PIN_MAX_MV && !s_clip_logged) {
        s_clip_logged = true;   /* the value is then only a lower bound */
        ESP_LOGW(TAG, "ADC at its limit (%.0f mV on the pin): check the divider", (double)pin_mv);
    }

    out[0] = (sensor_value_t){ .key = "gas_mv", .value = ao_mv };
    *n = 1;
    return ESP_OK;
}

const sensor_driver_t sensor_gas_driver = {
    .name = "gas",
    .interval_ms = SENSOR_GAS_INTERVAL_MS,
    .init = gas_init,
    .read = gas_read,
};
