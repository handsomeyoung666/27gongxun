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

typedef enum {
    M8010_DIAG_ISSUE_NONE,
    M8010_DIAG_ISSUE_FEEDBACK,
    M8010_DIAG_ISSUE_DEVICE,
    M8010_DIAG_ISSUE_MODE
} m8010_diag_issue_t;

typedef struct {
    m8010_diag_phase_t phase;
    platform_err_t error;
    m8010_diag_issue_t issue;
    uint8_t id;
    int8_t direction;
    float target_deg;
    float command_deg;
    bool command_valid;
    bool feedback_valid;
    bsp_m8010_feedback_t feedback;
} m8010_diag_state_t;

/* 与主机协议运行在同一任务，独占 UART5。 */
platform_err_t m8010_diag_open(uint8_t id, int8_t direction);
platform_err_t m8010_diag_move(float target);
void m8010_diag_stop(void);
void m8010_diag_step(void);
bool m8010_diag_busy(void);
void m8010_diag_get(m8010_diag_state_t *out);

#endif
