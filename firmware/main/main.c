#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "button_control.h"
#include "led_control.h"
#include "tof_control.h"
#include "arm_control.h"
#include "telemetry_usb.h"

static const char *TAG = "MAIN_APP";

/* Tempo de estabilização mecânica antes de disparar a leitura do VL53L0X */
#define SCAN_SETTLE_DELAY_MS    200

static volatile bool s_emergency_logged = false;
static volatile bool s_emergency_pending_print = false;
static TaskHandle_t s_op_task_handle = NULL;

static const char *state_to_str(magnibot_state_t st)
{
    switch (st) {
        case ESTADO_1_IDLE:                 return "ESTADO_1_IDLE";
        case ESTADO_2_VARREDURA:            return "ESTADO_2_VARREDURA";
        case ESTADO_3_MAPEAMENTO_CONCLUIDO: return "ESTADO_3_MAPEAMENTO_CONCLUIDO";
        case ESTADO_4_CAPTURA_DEPOSITO:     return "ESTADO_4_CAPTURA_DEPOSITO";
        case ESTADO_EMERGENCIA:             return "ESTADO_EMERGENCIA";
        default:                            return "ESTADO_DESCONHECIDO";
    }
}

static void on_state_change(magnibot_state_t prev, magnibot_state_t next)
{
    ESP_LOGI(TAG, "[ESTADO] %s -> %s", state_to_str(prev), state_to_str(next));
    ESP_ERROR_CHECK(led_control_apply_state(next));

    if (next == ESTADO_1_IDLE) {
        s_emergency_logged = false;
    }
}

static void on_op_trigger(magnibot_state_t target_state, bool discard_previous)
{
    if (discard_previous) {
        tof_scanner_reset_target();
    }

    if (s_op_task_handle != NULL) {
        xTaskNotify(s_op_task_handle, (uint32_t)target_state, eSetValueWithOverwrite);
    }
}

static void on_emergency(void)
{
    s_emergency_pending_print = true;
}

static void magnibot_op_task(void *pvParameters)
{
    (void)pvParameters;
    uint32_t notified_state = 0;

    while (true) {
        if (xTaskNotifyWait(0, UINT32_MAX, &notified_state, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        magnibot_state_t op = (magnibot_state_t)notified_state;

        if (op == ESTADO_2_VARREDURA) {
            tof_scanner_reset_target();
            bool found = false;

            /* 1. Posiciona garra e vai para o ângulo inicial (-90°) */
            arm_move_to_scan_pose();

            /* 2. Varre 180° (-90° a +90°) lendo o VL53L0X a cada passo */
            for (float ang = ARM_SCAN_MIN_DEG; ang <= ARM_SCAN_MAX_DEG; ang += ARM_SCAN_STEP_DEG) {
                if (button_control_get_state() == ESTADO_EMERGENCIA) {
                    break;
                }

                arm_base_goto_angle(ang);
                vTaskDelay(pdMS_TO_TICKS(SCAN_SETTLE_DELAY_MS));

                if (tof_scanner_poll_at_angle(ang)) {
                    found = true;
                    break;
                }
            }

            /* 3. Retorna para IDLE e informa o resultado do percurso */
            if (button_control_get_state() != ESTADO_EMERGENCIA) {
                if (!found) {
                    uint16_t min_mm = 0, max_mm = 0;
                    tof_scanner_get_range_mm(&min_mm, &max_mm);
                    ESP_LOGI(TAG, "[VARREDURA] Percurso concluido: NENHUM objeto detectado na faixa (%u-%u mm).",
                             min_mm, max_mm);
                }
                arm_move_to_idle_pose();
                button_control_notify_op_finished(ESTADO_2_VARREDURA);
            }
        }
        else if (op == ESTADO_4_CAPTURA_DEPOSITO) {
            tof_target_t alvo = tof_scanner_get_target();

            if (!alvo.found) {
                ESP_LOGW(TAG, "[CAPTURA] Nenhum objeto mapeado para capturar.");
            } else {
                arm_pick_at_target(alvo.angle_deg, alvo.distance_mm);
            }

            if (button_control_get_state() != ESTADO_EMERGENCIA) {
                arm_move_to_idle_pose();
                tof_scanner_reset_target();
                button_control_notify_op_finished(ESTADO_4_CAPTURA_DEPOSITO);
            }
        }
    }
}

void app_main(void)
{
    /* Silencia logs verbosos internos dos drivers, mantendo apenas as saídas essenciais */
    esp_log_level_set("*", ESP_LOG_INFO);
    esp_log_level_set("VL53L0X", ESP_LOG_WARN);
    esp_log_level_set("SERVO360", ESP_LOG_WARN);
    esp_log_level_set("BTN_CTRL", ESP_LOG_WARN);

    ESP_LOGI(TAG, "MagniBot ESP32-S3 | Inicializando...");

    /* 1. LED RGB onboard */
    ESP_ERROR_CHECK(led_control_init());

    /* 2. Sensor VL53L0X (SDA=11, SCL=12) */
    if (tof_scanner_init() != ESP_OK) {
        ESP_LOGW(TAG, "[SENSOR] VL53L0X indisponivel no boot (tentara reconectar na varredura).");
    }

    /* Descomente e ajuste se o sensor estiver enxergando o tampo da mesa na pose de varredura: */
    // tof_scanner_set_range_mm(65, 160);

    /* 3. Inicializa os 6 servomotores */
    ESP_ERROR_CHECK(arm_control_init());

    /* 4. Task de operação */
    xTaskCreate(magnibot_op_task, "magnibot_op", 4096, NULL, 5, &s_op_task_handle);

    button_control_callbacks_t cbs = {
        .on_state_change = on_state_change,
        .on_op_trigger   = on_op_trigger,
        .on_emergency    = on_emergency,
    };

	/* 5. Botões (BTN1=GPIO1, BTN2=GPIO2) */
	    ESP_ERROR_CHECK(button_control_init(&cbs));

    /* 6. Canal USB Serial/JTAG dedicado ao Gêmeo Digital */
    ESP_ERROR_CHECK(telemetry_usb_init());

    while (true) {
        if (s_emergency_pending_print && !s_emergency_logged) {
            s_emergency_pending_print = false;
            s_emergency_logged = true;
            arm_emergency_stop();
            ESP_LOGE(TAG, "[EMERGENCIA] Sistema bloqueado!");
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}