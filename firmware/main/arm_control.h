#ifndef ARM_CONTROL_H
#define ARM_CONTROL_H

#include <stdint.h>
#include "esp_err.h"

/* Limites da varredura azimutal da base */
#define ARM_SCAN_MIN_DEG        -90.0f
#define ARM_SCAN_MAX_DEG         90.0f
#define ARM_SCAN_STEP_DEG         2.0f
#define ARM_TOF_ANGLE_OFFSET_DEG  0.0f  // Ajuste fino entre VL53L0X e centro da garra

esp_err_t arm_control_init(void);
void arm_move_to_idle_pose(void);
void arm_move_to_scan_pose(void);
esp_err_t arm_base_goto_angle(float angle_deg);
void arm_pick_at_target(float angle_deg, uint16_t distance_mm);
void arm_emergency_stop(void);

typedef struct {
    float j1_base_deg;
    float j2_ombro_deg;
    float j3_cotovelo_deg;
    float j4_rot_punho_deg;
    float j5_flex_punho_deg;
    float garra_pct;
} arm_telemetry_angles_t;

void arm_control_get_angles(arm_telemetry_angles_t *out);

#endif // ARM_CONTROL_H