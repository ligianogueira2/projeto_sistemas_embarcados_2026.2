#include "arm_control.h"
#include "servo.h"
#include "servo_config.h"
#include "servo360.h"
#include "button_control.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ARM_CTRL";

/* Instâncias dos 6 eixos */
static servo360_t s_base;
static Servo s_ombro;
static Servo s_cotovelo;
static Servo s_rot_punho;
static Servo s_flex_punho;
static Servo s_garra;

/* Rastreamento da posição atual de cada servo */
static int   cur_ombro      = 90;
static int   cur_cotovelo   = 90;
static int   cur_rot_punho  = 90;
static int   cur_flex_punho = 90;
static int   cur_garra      = 90;
static float cur_base_deg   = 0.0f;

/* Poses de referência */
#define POSE_NEUTRO         90
#define SCAN_OMBRO          30
#define SCAN_COTOVELO       105
#define SCAN_FLEX_PUNHO     100
#define GARRA_ABERTA        90
#define GARRA_FECHADA       150

/* Controle de velocidade da rampa */
#define SERVO_STEP_DEG      2
#define SERVO_STEP_DELAY_MS 20

static void move_servo_smooth(const ServoConfig *cfg, Servo *servo, int *cur_angle, int target_angle)
{
    int start_angle = *cur_angle;
    if (start_angle == target_angle) {
        Servo_setAngulo(servo, target_angle);
        return;
    }

    ESP_LOGI(TAG, "[SERVO] %-16s (GPIO %2d): %3d -> %3d",
             cfg->nome, cfg->gpio, start_angle, target_angle);

    int step = (target_angle > start_angle) ? SERVO_STEP_DEG : -SERVO_STEP_DEG;

    while (*cur_angle != target_angle) {
        if (button_control_get_state() == ESTADO_EMERGENCIA) {
            return;
        }

        *cur_angle += step;
        if ((step > 0 && *cur_angle > target_angle) ||
            (step < 0 && *cur_angle < target_angle)) {
            *cur_angle = target_angle;
        }

        Servo_setAngulo(servo, *cur_angle);
        vTaskDelay(pdMS_TO_TICKS(SERVO_STEP_DELAY_MS));
    }
}

static esp_err_t move_base_logged(float target_deg)
{
    ESP_LOGI(TAG, "[SERVO] Base 360         (GPIO %2d): %6.1f° -> %6.1f°",
             s_base.gpio_num, cur_base_deg, target_deg);
    esp_err_t err = servo360_goto_angle(&s_base, target_deg);
    if (err == ESP_OK) {
        cur_base_deg = target_deg;
    }
    return err;
}

esp_err_t arm_control_init(void)
{
    ESP_RETURN_ON_ERROR(Servo_init(&s_ombro,      &SERVO_OMBRO),         TAG, "Erro Ombro");
    ESP_RETURN_ON_ERROR(Servo_init(&s_cotovelo,   &SERVO_COTOVELO),      TAG, "Erro Cotovelo");
    ESP_RETURN_ON_ERROR(Servo_init(&s_rot_punho,  &SERVO_ROTACAO_PUNHO), TAG, "Erro Rot Punho");
    ESP_RETURN_ON_ERROR(Servo_init(&s_flex_punho, &SERVO_FLEXAO_PUNHO),  TAG, "Erro Flex Punho");
    ESP_RETURN_ON_ERROR(Servo_init(&s_garra,      &SERVO_GARRA),         TAG, "Erro Garra");

    s_base.gpio_num = SERVO_GPIO_DEFAULT; // GPIO 15
    s_base.channel  = LEDC_CHANNEL_5;
    s_base.timer    = SERVO_LEDC_TIMER;
    ESP_RETURN_ON_ERROR(servo360_init(&s_base), TAG, "Erro Base 360");

    Servo_setAngulo(&s_ombro, POSE_NEUTRO);
    ESP_LOGI(TAG, "[INIT] Servo %-16s -> GPIO %2d | Angulo inicial: %3d", SERVO_OMBRO.nome, SERVO_OMBRO.gpio, POSE_NEUTRO);
    vTaskDelay(pdMS_TO_TICKS(150));

    Servo_setAngulo(&s_cotovelo, POSE_NEUTRO);
    ESP_LOGI(TAG, "[INIT] Servo %-16s -> GPIO %2d | Angulo inicial: %3d", SERVO_COTOVELO.nome, SERVO_COTOVELO.gpio, POSE_NEUTRO);
    vTaskDelay(pdMS_TO_TICKS(150));

    Servo_setAngulo(&s_rot_punho, POSE_NEUTRO);
    ESP_LOGI(TAG, "[INIT] Servo %-16s -> GPIO %2d | Angulo inicial: %3d", SERVO_ROTACAO_PUNHO.nome, SERVO_ROTACAO_PUNHO.gpio, POSE_NEUTRO);
    vTaskDelay(pdMS_TO_TICKS(150));

    Servo_setAngulo(&s_flex_punho, POSE_NEUTRO);
    ESP_LOGI(TAG, "[INIT] Servo %-16s -> GPIO %2d | Angulo inicial: %3d", SERVO_FLEXAO_PUNHO.nome, SERVO_FLEXAO_PUNHO.gpio, POSE_NEUTRO);
    vTaskDelay(pdMS_TO_TICKS(150));

    Servo_setAngulo(&s_garra, GARRA_ABERTA);
    ESP_LOGI(TAG, "[INIT] Servo %-16s -> GPIO %2d | Angulo inicial: %3d", SERVO_GARRA.nome, SERVO_GARRA.gpio, GARRA_ABERTA);
    vTaskDelay(pdMS_TO_TICKS(300));

    cur_ombro = cur_cotovelo = cur_rot_punho = cur_flex_punho = POSE_NEUTRO;
    cur_garra = GARRA_ABERTA;
    cur_base_deg = 0.0f;

    ESP_LOGI(TAG, "[INIT] Servo Base 360         -> GPIO %2d | Angulo inicial: 0.0°", s_base.gpio_num);
    return ESP_OK;
}

void arm_move_to_idle_pose(void)
{
    move_servo_smooth(&SERVO_OMBRO,         &s_ombro,      &cur_ombro,      POSE_NEUTRO);
    move_servo_smooth(&SERVO_COTOVELO,      &s_cotovelo,   &cur_cotovelo,   POSE_NEUTRO);
    move_servo_smooth(&SERVO_ROTACAO_PUNHO, &s_rot_punho,  &cur_rot_punho,  POSE_NEUTRO);
    move_servo_smooth(&SERVO_FLEXAO_PUNHO,  &s_flex_punho, &cur_flex_punho, POSE_NEUTRO);
    move_servo_smooth(&SERVO_GARRA,         &s_garra,      &cur_garra,      GARRA_ABERTA);
    vTaskDelay(pdMS_TO_TICKS(300));

    if (button_control_get_state() != ESTADO_EMERGENCIA && cur_base_deg != 0.0f) {
        move_base_logged(0.0f);
        vTaskDelay(pdMS_TO_TICKS(400));
    }
}

void arm_move_to_scan_pose(void)
{
    move_servo_smooth(&SERVO_GARRA,         &s_garra,      &cur_garra,      GARRA_ABERTA);
    move_servo_smooth(&SERVO_FLEXAO_PUNHO,  &s_flex_punho, &cur_flex_punho, SCAN_FLEX_PUNHO);
    move_servo_smooth(&SERVO_COTOVELO,      &s_cotovelo,   &cur_cotovelo,   SCAN_COTOVELO);
    move_servo_smooth(&SERVO_OMBRO,         &s_ombro,      &cur_ombro,      SCAN_OMBRO);
    vTaskDelay(pdMS_TO_TICKS(300));

    if (button_control_get_state() != ESTADO_EMERGENCIA) {
        move_base_logged(ARM_SCAN_MIN_DEG);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

esp_err_t arm_base_goto_angle(float angle_deg)
{
    return move_base_logged(angle_deg);
}

void arm_pick_at_target(float angle_deg, uint16_t distance_mm)
{
    (void)distance_mm;
    float target_angle = angle_deg + ARM_TOF_ANGLE_OFFSET_DEG;
    if (target_angle < ARM_SCAN_MIN_DEG) target_angle = ARM_SCAN_MIN_DEG;
    if (target_angle > ARM_SCAN_MAX_DEG) target_angle = ARM_SCAN_MAX_DEG;

    move_base_logged(target_angle);
    vTaskDelay(pdMS_TO_TICKS(600));
    if (button_control_get_state() == ESTADO_EMERGENCIA) return;

    move_servo_smooth(&SERVO_FLEXAO_PUNHO,  &s_flex_punho, &cur_flex_punho, SCAN_FLEX_PUNHO);
    move_servo_smooth(&SERVO_COTOVELO,      &s_cotovelo,   &cur_cotovelo,   SCAN_COTOVELO);
    move_servo_smooth(&SERVO_OMBRO,         &s_ombro,      &cur_ombro,      SCAN_OMBRO);
    vTaskDelay(pdMS_TO_TICKS(400));
    if (button_control_get_state() == ESTADO_EMERGENCIA) return;

    move_servo_smooth(&SERVO_GARRA,         &s_garra,      &cur_garra,      GARRA_FECHADA);
    vTaskDelay(pdMS_TO_TICKS(600));
    if (button_control_get_state() == ESTADO_EMERGENCIA) return;

    move_servo_smooth(&SERVO_OMBRO,         &s_ombro,      &cur_ombro,      POSE_NEUTRO);
    move_servo_smooth(&SERVO_COTOVELO,      &s_cotovelo,   &cur_cotovelo,   POSE_NEUTRO);
    vTaskDelay(pdMS_TO_TICKS(800));

    move_base_logged(90.0f);
    vTaskDelay(pdMS_TO_TICKS(800));
    if (button_control_get_state() == ESTADO_EMERGENCIA) return;

    move_servo_smooth(&SERVO_GARRA,         &s_garra,      &cur_garra,      GARRA_ABERTA);
    vTaskDelay(pdMS_TO_TICKS(500));
}

void arm_emergency_stop(void)
{
    servo360_stop(&s_base);
    ESP_LOGE(TAG, "[EMERGENCIA] Base 360 (GPIO %d) parada.", s_base.gpio_num);
}

static float local_to_physical_deg(const ServoConfig *cfg, int angulo_local, float neutral_phys_deg)
{
    float half_span_us = (float)(cfg->pulso_max_us - cfg->pulso_min_us) * 0.5f;
    float delta_deg = ((float)(angulo_local - 90) / 90.0f) * (half_span_us * 0.09f);
    if (cfg->inverter_sentido) {
        delta_deg = -delta_deg;
    }
    return neutral_phys_deg + delta_deg;
}

void arm_control_get_angles(arm_telemetry_angles_t *out)
{
    if (out == NULL) {
        return;
    }

    out->j1_base_deg       = cur_base_deg;
    out->j2_ombro_deg      = local_to_physical_deg(&SERVO_OMBRO,         cur_ombro,      127.0f);
    out->j3_cotovelo_deg   = local_to_physical_deg(&SERVO_COTOVELO,      cur_cotovelo,    40.0f);
    out->j4_rot_punho_deg  = local_to_physical_deg(&SERVO_ROTACAO_PUNHO, cur_rot_punho,   63.0f);
    out->j5_flex_punho_deg = local_to_physical_deg(&SERVO_FLEXAO_PUNHO,  cur_flex_punho,  81.0f);

    float pct = 50.0f * (float)(GARRA_FECHADA - cur_garra) / (float)(GARRA_FECHADA - GARRA_ABERTA);
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    out->garra_pct = pct;
}