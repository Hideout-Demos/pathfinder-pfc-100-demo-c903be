#include "scheduler.h"

#include "command.h"
#include "config.h"
#include "frame.h"
#include "mode_manager.h"
#include "telemetry.h"
#include "../hal/hal.h"
#include "../subsystems/fcs.h"
#include "../subsystems/power.h"

#include <string.h>

static uint32_t g_loop_count = 0;
static uint32_t g_jitter_max_us = 0;
static uint16_t g_tlm_seq = 0;
static bool     g_tlm_now = false;

void sched_init(uint64_t mono_us) {
    (void)mono_us;
    g_loop_count = 0;
    g_jitter_max_us = 0;
    g_tlm_seq = 0;
    g_tlm_now = false;
}

uint32_t sched_loop_count(void)    { return g_loop_count; }
uint32_t sched_jitter_max_us(void) { return g_jitter_max_us; }
void     sched_request_tlm(void)   { g_tlm_now = true; }

static void build_hk(hk_sample_t *s, uint64_t mono_us) {
    s->utc_us             = hal_utc_us();
    s->mono_us            = mono_us;
    s->mode               = (uint8_t)mode_current();
    s->soc_pct            = pwr_soc_pct();
    s->rail_3v3_mv        = pwr_rail_mv(PWR_RAIL_3V3);
    s->rail_5v_mv         = pwr_rail_mv(PWR_RAIL_5V);
    s->rail_12v_mv        = pwr_rail_mv(PWR_RAIL_12V);
    s->loop_count         = g_loop_count;
    s->loop_jitter_max_us = g_jitter_max_us;
    s->fault_count        = cmd_fault_count();
    s->overcurrent_count  = pwr_overcurrent_count();
    s->payload_inhibit    = pwr_payload_inhibited() ? 1 : 0;
    s->failsafe_latched   = (mode_current() == MODE_FAILSAFE) ? 1 : 0;
    s->boot_to_cmd_ms     = mode_boot_to_commandable_ms();
    s->last_cmd_counter   = cmd_last_counter();
    s->body_rate_mdps          = fcs_body_rate_mdps();
    s->att_est_udeg            = fcs_att_est_udeg();
    s->att_ctrl_udeg           = fcs_att_ctrl_udeg();
    s->reorient_remaining_mdeg = fcs_reorient_remaining_mdeg();
    s->motor_sat_events        = fcs_saturation_events();
    s->fcs_phase               = (uint8_t)fcs_phase();
}

static void emit_hk(uint64_t mono_us) {
    hk_sample_t s;
    build_hk(&s, mono_us);
    tlm_push(&s);
    uint8_t wire[HK_WIRE_SIZE];
    tlm_pack(&s, wire);
    frame_send(FRAME_TYPE_TLM, g_tlm_seq++, wire, HK_WIRE_SIZE);
}

void sched_run_forever(volatile bool *keep_running) {
    uint64_t next_deadline = hal_mono_us() + PFC_TICK_US;
    uint8_t  rxbuf[PFC_RXBUF_SZ];
    uint32_t ticks_since_hk = 0;

    while (*keep_running) {
        uint64_t now = hal_mono_us();
        mode_tick(now);
        pwr_tick(now);
        fcs_tick(now);

        size_t n = 0;
        if (hal_io_recv(rxbuf, sizeof(rxbuf), &n) == 0 && n > 0) {
            cmd_ingest(rxbuf, n);
        }
        cmd_dispatch_due(hal_utc_us());

        uint32_t hk_period = cmd_diag_active(now) ? PFC_HK_DIAG_TICKS : PFC_HK_RATE_TICKS;
        if (g_tlm_now || ++ticks_since_hk >= hk_period) {
            emit_hk(now);
            ticks_since_hk = 0;
            g_tlm_now = false;
        }

        g_loop_count++;

        uint64_t after = hal_mono_us();
        if (after < next_deadline) {
            hal_sleep_us(next_deadline - after);
        }
        uint64_t wake = hal_mono_us();
        uint64_t jitter = (wake > next_deadline) ? (wake - next_deadline) : 0;
        if (jitter > g_jitter_max_us) g_jitter_max_us = (uint32_t)jitter;

        next_deadline += PFC_TICK_US;
        if (wake > next_deadline + PFC_TICK_US) next_deadline = wake + PFC_TICK_US;
    }
}
