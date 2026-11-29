#ifndef M8010_DIAG_H
#define M8010_DIAG_H

#include "bsp_m8010.h"

typedef enum {
    M8010_DIAG_OFF,
    M8010_DIAG_READY,
    M8010_DIAG_MOVING,
    M8010_DIAG_HOLDING,
    M8010_DIAG_STOPPING,
    M8010_DIAG_FAULT
} m8010_diag_phase_t;

typedef struct {
    m8010_diag_phase_t phase;
    platform_err_t error;
    uint8_t id;
    int8_t direction;
    uint16_t kp_x1000;
    uint16_t kd_x1000;
    float target_deg;
    bool feedback_valid;
    bsp_m8010_feedback_t feedback;
} m8010_diag_state_t;

/* 与主机协议运行在同一任务，独占 UART5。 */
platform_err_t m8010_diag_open(uint8_t id, int8_t direction);
platform_err_t m8010_diag_gains(uint16_t kp_x1000, uint16_t kd_x1000);
platform_err_t m8010_diag_move(float target, float min_deg, float max_deg, float rate_deg_s);
void m8010_diag_stop(void);
void m8010_diag_step(void);
bool m8010_diag_busy(void);
void m8010_diag_get(m8010_diag_state_t *out);

#endif
