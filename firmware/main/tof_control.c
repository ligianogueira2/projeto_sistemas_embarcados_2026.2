#include "tof_control.h"
#include "driver/i2c_master.h"
#include "vl53l0x.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"

static const char *TAG = "TOF_SCAN";

static i2c_master_bus_handle_t s_i2c_bus = NULL;
static vl53l0x_handle_t s_sensor = NULL;
static bool s_sensor_ready = false;
static uint8_t s_consecutive_i2c_errors = 0;

static portMUX_TYPE s_tof_mux = portMUX_INITIALIZER_UNLOCKED;
static uint16_t s_min_dist_mm = TOF_DEFAULT_MIN_DIST_MM;
static uint16_t s_max_dist_mm = TOF_DEFAULT_MAX_DIST_MM;

static uint8_t  s_hit_counter = 0;
static float    s_first_hit_angle_deg = 0.0f;
static uint32_t s_dist_sum_mm = 0;
static uint16_t s_poll_count = 0;
static uint16_t s_last_distance_mm = 0;

static tof_target_t s_target = {
    .found = false,
    .angle_deg = 0.0f,
    .distance_mm = 0
};

static esp_err_t vl53l0x_try_setup_sensor(void)
{
    if (i2c_master_probe(s_i2c_bus, 0x29, 25) != ESP_OK) {
        ESP_LOGE(TAG, "[SENSOR] VL53L0X nao encontrado em 0x29 (SDA=%d, SCL=%d).",
                 TOF_I2C_SDA_GPIO, TOF_I2C_SCL_GPIO);
        s_sensor_ready = false;
        return ESP_ERR_NOT_FOUND;
    }

    if (s_sensor != NULL) {
        vl53l0x_destroy(s_sensor);
        s_sensor = NULL;
    }

    ESP_RETURN_ON_ERROR(vl53l0x_create(&s_sensor, s_i2c_bus), TAG, "Falha ao criar instancia VL53L0X");

    esp_err_t err = vl53l0x_init(s_sensor);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[SENSOR] Falha ao inicializar VL53L0X: %s", esp_err_to_name(err));
        vl53l0x_destroy(s_sensor);
        s_sensor = NULL;
        s_sensor_ready = false;
        return err;
    }

    s_sensor_ready = true;
    s_consecutive_i2c_errors = 0;
    ESP_LOGI(TAG, "[SENSOR] VL53L0X pronto (SDA=%d, SCL=%d | Faixa: %u-%u mm)",
             TOF_I2C_SDA_GPIO, TOF_I2C_SCL_GPIO, s_min_dist_mm, s_max_dist_mm);
    return ESP_OK;
}

static esp_err_t vl53l0x_read_raw_mm(uint16_t *out_mm)
{
    if (out_mm == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_sensor_ready || s_sensor == NULL) {
        if (vl53l0x_try_setup_sensor() != ESP_OK) {
            return ESP_ERR_INVALID_STATE;
        }
    }

    /* Guarda rápida de 20 ms: evita bloqueio caso o sensor não responda na bancada */
    esp_err_t probe = i2c_master_probe(s_i2c_bus, 0x29, 20);
    if (probe != ESP_OK) {
        s_consecutive_i2c_errors++;
        if (s_consecutive_i2c_errors >= 3) {
            s_sensor_ready = false;
        }
        return probe;
    }

    vl53l0x_data_t data = {0};
    esp_err_t err = vl53l0x_single_measure(s_sensor, &data);
    if (err != ESP_OK) {
        s_consecutive_i2c_errors++;
        ESP_LOGE(TAG, "[SENSOR] Erro de leitura I2C (%u/3): %s",
                 s_consecutive_i2c_errors, esp_err_to_name(err));
        if (s_consecutive_i2c_errors >= 3) {
            s_sensor_ready = false;
        }
        return err;
    }

    s_consecutive_i2c_errors = 0;

    if (!data.valid || data.distance_mm == 0 || data.distance_mm > 4000) {
        *out_mm = 8190;
        return ESP_OK;
    }

    *out_mm = data.distance_mm;
    return ESP_OK;
}

esp_err_t tof_scanner_init(void)
{
    if (s_i2c_bus == NULL) {
        i2c_master_bus_config_t bus_cfg = {
            .i2c_port = TOF_I2C_PORT,
            .sda_io_num = TOF_I2C_SDA_GPIO,
            .scl_io_num = TOF_I2C_SCL_GPIO,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
        };
        ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_i2c_bus), TAG, "Falha ao criar barramento I2C");
    }

    return vl53l0x_try_setup_sensor();
}

void tof_scanner_set_range_mm(uint16_t min_mm, uint16_t max_mm)
{
    taskENTER_CRITICAL(&s_tof_mux);
    s_min_dist_mm = min_mm;
    s_max_dist_mm = max_mm;
    taskEXIT_CRITICAL(&s_tof_mux);

    ESP_LOGI(TAG, "[SENSOR] Faixa ajustada: %u a %u mm", min_mm, max_mm);
}

void tof_scanner_get_range_mm(uint16_t *min_mm, uint16_t *max_mm)
{
    taskENTER_CRITICAL(&s_tof_mux);
    if (min_mm) *min_mm = s_min_dist_mm;
    if (max_mm) *max_mm = s_max_dist_mm;
    taskEXIT_CRITICAL(&s_tof_mux);
}

void tof_scanner_reset_target(void)
{
    taskENTER_CRITICAL(&s_tof_mux);
    s_target.found = false;
    s_target.angle_deg = 0.0f;
    s_target.distance_mm = 0;
    s_hit_counter = 0;
    s_first_hit_angle_deg = 0.0f;
    s_dist_sum_mm = 0;
    s_poll_count = 0;
    s_last_distance_mm = 0;
    taskEXIT_CRITICAL(&s_tof_mux);
}

bool tof_scanner_poll_at_angle(float current_angle_deg)
{
    uint16_t dist_mm = 0;

    if (vl53l0x_read_raw_mm(&dist_mm) != ESP_OK) {
        s_hit_counter = 0;
        s_dist_sum_mm = 0;
        taskENTER_CRITICAL(&s_tof_mux);
        s_last_distance_mm = 0;
        taskEXIT_CRITICAL(&s_tof_mux);
        ESP_LOGW(TAG, "[SENSOR] Angulo: %6.1f° | Sem resposta do VL53L0X", current_angle_deg);
        return false;
    }

    s_poll_count++;

    uint16_t min_mm, max_mm;
    taskENTER_CRITICAL(&s_tof_mux);
    min_mm = s_min_dist_mm;
    max_mm = s_max_dist_mm;
    s_last_distance_mm = (dist_mm >= 8000) ? 0 : dist_mm;
    taskEXIT_CRITICAL(&s_tof_mux);

    if (dist_mm >= min_mm && dist_mm <= max_mm) {
        if (s_poll_count == 1) {
            ESP_LOGW(TAG, "[SENSOR] Alvo ja detectado no 1o ponto (%u mm) — verifique se o sensor nao aponta para a mesa/garra ou esta com pelicula.",
                     dist_mm);
        }

        if (s_hit_counter == 0) {
            s_first_hit_angle_deg = current_angle_deg;
            s_dist_sum_mm = 0;
        }

        s_hit_counter++;
        s_dist_sum_mm += dist_mm;

        ESP_LOGI(TAG, "[SENSOR] Angulo: %6.1f° | Distancia: %4u mm (confirmacao %u/%u)",
                 current_angle_deg, dist_mm, s_hit_counter, TOF_CONFIRM_SAMPLES);

        if (s_hit_counter >= TOF_CONFIRM_SAMPLES) {
            float center_angle_deg = (s_first_hit_angle_deg + current_angle_deg) * 0.5f;
            uint16_t avg_dist_mm = (uint16_t)(s_dist_sum_mm / s_hit_counter);

            taskENTER_CRITICAL(&s_tof_mux);
            s_target.found = true;
            s_target.angle_deg = center_angle_deg;
            s_target.distance_mm = avg_dist_mm;
            taskEXIT_CRITICAL(&s_tof_mux);

            ESP_LOGI(TAG, "[SENSOR] OBJETO DETECTADO no percurso! Centro: %.1f° | Distancia media: %u mm",
                     center_angle_deg, avg_dist_mm);
            return true;
        }
    } else {
        s_hit_counter = 0;
        s_dist_sum_mm = 0;

        if (dist_mm >= 8000) {
            ESP_LOGI(TAG, "[SENSOR] Angulo: %6.1f° | Distancia: fora de alcance", current_angle_deg);
        } else {
            ESP_LOGI(TAG, "[SENSOR] Angulo: %6.1f° | Distancia: %4u mm (fora da faixa %u-%u mm)",
                     current_angle_deg, dist_mm, min_mm, max_mm);
        }
    }

    return false;
}

tof_target_t tof_scanner_get_target(void)
{
    tof_target_t copy;
    taskENTER_CRITICAL(&s_tof_mux);
    copy = s_target;
    taskEXIT_CRITICAL(&s_tof_mux);
    return copy;
}

uint16_t tof_scanner_get_last_distance_mm(void)
{
    uint16_t d;
    taskENTER_CRITICAL(&s_tof_mux);
    d = s_last_distance_mm;
    taskEXIT_CRITICAL(&s_tof_mux);
    return d;
}