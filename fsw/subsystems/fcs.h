#ifndef PFC_FCS_H
#define PFC_FCS_H

#include <stdbool.h>
#include <stdint.h>

#define FCS_MOTOR_COUNT          4
#define FCS_MOTOR_SAT            40
#define FCS_MOTOR_CLEAR          5
#define FCS_RECOVER_THRESH_mdps  1000
#define FCS_HOLD_THRESH_udeg     80000
#define FCS_MAX_RATE_mdps        5000

typedef enum {
    FCS_IDLE      = 0,
    FCS_RECOVER   = 1,
    FCS_STABILIZE = 2,
    FCS_HOLD      = 3,
    FCS_DESAT     = 4,
    FCS_REORIENT  = 5,
} fcs_phase_t;

void        fcs_init(void);
void        fcs_tick(uint64_t mono_us);
fcs_phase_t fcs_phase(void);

int32_t  fcs_body_rate_mdps(void);
uint32_t fcs_att_est_udeg(void);
uint32_t fcs_att_ctrl_udeg(void);
int32_t  fcs_reorient_remaining_mdeg(void);
uint16_t fcs_saturation_events(void);

void fcs_inject_body_rate(int32_t mdps);
bool fcs_inject_motor(uint8_t motor_id, int32_t mnms);
bool fcs_cmd_reorient(int32_t target_mdeg);
void fcs_cmd_hold(void);

#endif
