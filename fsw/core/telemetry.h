#ifndef PFC_TELEMETRY_H
#define PFC_TELEMETRY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint64_t utc_us;
    uint64_t mono_us;
    uint8_t  mode;
    uint8_t  soc_pct;
    uint16_t rail_3v3_mv;
    uint16_t rail_5v_mv;
    uint16_t rail_12v_mv;
    uint32_t loop_count;
    uint32_t loop_jitter_max_us;
    uint32_t fault_count;
    uint32_t overcurrent_count;
    uint8_t  payload_inhibit;
    uint8_t  failsafe_latched;
    uint32_t boot_to_cmd_ms;
    uint64_t last_cmd_counter;
    int32_t  body_rate_mdps;
    uint32_t att_est_udeg;
    uint32_t att_ctrl_udeg;
    int32_t  reorient_remaining_mdeg;
    uint16_t motor_sat_events;
    uint8_t  fcs_phase;
} hk_sample_t;

#define HK_WIRE_SIZE 73

void   tlm_init(void);
void   tlm_push(const hk_sample_t *s);
bool   tlm_latest(hk_sample_t *out);
size_t tlm_capacity(void);
size_t tlm_count(void);

void tlm_pack(const hk_sample_t *s, uint8_t out[HK_WIRE_SIZE]);

#endif
