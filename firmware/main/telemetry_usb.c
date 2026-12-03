#include "telemetry_usb.h"
#include "arm_control.h"
#include "tof_control.h"
#include "button_control.h"
#include "driver/usb_serial_jtag.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "USB_TEL";

#define TELEMETRY_PERIOD_MS     50   // 20 Hz
#define RX_LINE_BUF_SIZE        128

static int state_to_telemetry_code(magnibot_state_t st)
{
    switch (st) {
        case ESTADO_1_IDLE:                 return 0;
        case ESTADO_2_VARREDURA:            return 1;
        case ESTADO_3_MAPEAMENTO_CONCLUIDO: return 2;
        case ESTADO_4_CAPTURA_DEPOSITO:     return 3;
        case ESTADO_EMERGENCIA:             return 99;
        default:                            return 0;
    }
}

static void process_virtual_command(const char *cmd)
{
    if (strcmp(cmd, "CMD:BTN1_SINGLE") == 0) {
        button_control_virtual_btn1_single();
    } else if (strcmp(cmd, "CMD:BTN1_DOUBLE") == 0) {
        button_control_virtual_btn1_double();
    } else if (strcmp(cmd, "CMD:BTN1_LONG") == 0) {
        button_control_virtual_btn1_long();
    } else if (strcmp(cmd, "CMD:BTN2_EMERG") == 0) {
        button_control_virtual_btn2_emergency();
    } else if (strcmp(cmd, "CMD:CLEAR_EMERG") == 0) {
        button_control_clear_emergency();
    }
}

static void telemetry_usb_task(void *pvParameters)
{
    (void)pvParameters;
    char tx_buf[128];
    char rx_line[RX_LINE_BUF_SIZE];
    size_t rx_idx = 0;
    uint8_t byte_in = 0;

    while (true) {
        /* 1. Leitura não-bloqueante de comandos dos botões virtuais */
        while (usb_serial_jtag_read_bytes(&byte_in, 1, 0) > 0) {
            if (byte_in == '\n' || byte_in == '\r') {
                if (rx_idx > 0) {
                    rx_line[rx_idx] = '\0';
                    process_virtual_command(rx_line);
                    rx_idx = 0;
                }
            } else if (rx_idx < (RX_LINE_BUF_SIZE - 1)) {
                rx_line[rx_idx++] = (char)byte_in;
            } else {
                rx_idx = 0;
            }
        }

        /* 2. Coleta estado atual e envia pacote sincronizado com prefixo $TEL, */
        arm_telemetry_angles_t ang = {0};
        arm_control_get_angles(&ang);
        uint16_t dist_mm = tof_scanner_get_last_distance_mm();
        int st_code = state_to_telemetry_code(button_control_get_state());

        int len = snprintf(
            tx_buf,
            sizeof(tx_buf),
            "$TEL,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%u,%d\n",
            ang.j1_base_deg,
            ang.j2_ombro_deg,
            ang.j3_cotovelo_deg,
            ang.j4_rot_punho_deg,
            ang.j5_flex_punho_deg,
            ang.garra_pct,
            (unsigned int)dist_mm,
            st_code
        );

        if (len > 0 && len < (int)sizeof(tx_buf)) {
            usb_serial_jtag_write_bytes((const uint8_t *)tx_buf, (size_t)len, pdMS_TO_TICKS(10));
        }

        vTaskDelay(pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
    }
}

esp_err_t telemetry_usb_init(void)
{
    usb_serial_jtag_driver_config_t usb_cfg = {
        .tx_buffer_size = 512,
        .rx_buffer_size = 256,
    };

    ESP_RETURN_ON_ERROR(usb_serial_jtag_driver_install(&usb_cfg), TAG, "Falha ao instalar USB Serial/JTAG");
    xTaskCreate(telemetry_usb_task, "usb_tel_task", 4096, NULL, 4, NULL);
    ESP_LOGI(TAG, "Telemetria USB nativa ativa (porta USB-JTAG dedicada para Gemeo Digital).");
    return ESP_OK;
}