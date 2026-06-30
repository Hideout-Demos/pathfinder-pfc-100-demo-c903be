#include "telemetry.h"

#include "config.h"

#include <string.h>

static hk_sample_t g_ring[PFC_TLM_RING_SZ];
static size_t      g_head = 0;
static size_t      g_count = 0;

static void be_u16(uint8_t *p, uint16_t v) { p[0] = v >> 8; p[1] = v & 0xff; }
static void be_u32(uint8_t *p, uint32_t v) {
    p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v & 0xff;
}
static void be_u64(uint8_t *p, uint64_t v) {
    for (int i = 7; i >= 0; i--) { p[i] = v & 0xff; v >>= 8; }
}

void tlm_init(void) {
    g_head = 0;
    g_count = 0;
    memset(g_ring, 0, sizeof(g_ring));
}

void tlm_push(const hk_sample_t *s) {
    g_ring[g_head] = *s;
    g_head = (g_head + 1) % PFC_TLM_RING_SZ;
    if (g_count < PFC_TLM_RING_SZ) g_count++;
}

bool tlm_latest(hk_sample_t *out) {
    if (g_count == 0) return false;
    size_t idx = (g_head == 0 ? PFC_TLM_RING_SZ : g_head) - 1;
    *out = g_ring[idx];
    return true;
}

size_t tlm_capacity(void) { return PFC_TLM_RING_SZ; }
size_t tlm_count(void)    { return g_count; }

void tlm_pack(const hk_sample_t *s, uint8_t out[HK_WIRE_SIZE]) {
    be_u64(out + 0,  s->utc_us);
    be_u64(out + 8,  s->mono_us);
    out[16] = s->mode;
    out[17] = s->soc_pct;
    be_u16(out + 18, s->rail_3v3_mv);
    be_u16(out + 20, s->rail_5v_mv);
    be_u16(out + 22, s->rail_12v_mv);
    be_u32(out + 24, s->loop_count);
    be_u32(out + 28, s->loop_jitter_max_us);
    be_u32(out + 32, s->fault_count);
    be_u32(out + 36, s->overcurrent_count);
    out[40] = s->payload_inhibit;
    out[41] = s->failsafe_latched;
    be_u32(out + 42, s->boot_to_cmd_ms);
    be_u64(out + 46, s->last_cmd_counter);
    be_u32(out + 54, (uint32_t)s->body_rate_mdps);
    be_u32(out + 58, s->att_est_udeg);
    be_u32(out + 62, s->att_ctrl_udeg);
    be_u32(out + 66, (uint32_t)s->reorient_remaining_mdeg);
    be_u16(out + 70, s->motor_sat_events);
    out[72] = s->fcs_phase;
}
