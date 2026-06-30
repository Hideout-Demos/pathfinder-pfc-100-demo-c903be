#include "fcs.h"

#include <stdlib.h>

#define TICK_S            0.1
#define RECOVER_TAU_S     0.30
#define STABILIZE_TAU_S   1.00
#define HOLD_TAU_S        0.50
#define DESAT_TAU_S       0.40
#define INITIAL_POINT_udeg 500000
#define COARSE_FLOOR_udeg  50000
#define FINE_FLOOR_udeg    20000

static int32_t  g_body_rate_mdps = 0;
static int32_t  g_motor_cmd[FCS_MOTOR_COUNT];
static uint32_t g_att_est_udeg  = INITIAL_POINT_udeg;
static uint32_t g_att_ctrl_udeg = INITIAL_POINT_udeg;
static int32_t  g_reorient_remaining_mdeg = 0;
static int8_t   g_reorient_sign = 0;
static bool     g_in_desat = false;
static uint16_t g_saturation_events = 0;
static bool     g_hold_requested = false;
static uint64_t g_last_tick_us = 0;

static int32_t abs32(int32_t v) { return v < 0 ? -v : v; }

static int32_t max_motor_abs(void) {
    int32_t m = 0;
    for (int i = 0; i < FCS_MOTOR_COUNT; i++) {
        int32_t a = abs32(g_motor_cmd[i]);
        if (a > m) m = a;
    }
    return m;
}

static double exp_decay(double x, double tau, double dt) {
    if (tau <= 0.0) return 0.0;
    double k = dt / tau;
    if (k > 10.0) return 0.0;
    double f = 1.0 - k;
    if (f < 0.0) f = 0.0;
    return x * f;
}

void fcs_init(void) {
    g_body_rate_mdps = 0;
    for (int i = 0; i < FCS_MOTOR_COUNT; i++) g_motor_cmd[i] = 0;
    g_att_est_udeg  = INITIAL_POINT_udeg;
    g_att_ctrl_udeg = INITIAL_POINT_udeg;
    g_reorient_remaining_mdeg = 0;
    g_reorient_sign = 0;
    g_in_desat = false;
    g_saturation_events = 0;
    g_hold_requested = false;
    g_last_tick_us = 0;
}

fcs_phase_t fcs_phase(void) {
    if (g_in_desat) return FCS_DESAT;
    if (abs32(g_body_rate_mdps) > FCS_RECOVER_THRESH_mdps) return FCS_RECOVER;
    if (g_reorient_remaining_mdeg != 0) return FCS_REORIENT;
    if (g_hold_requested && g_att_est_udeg < FCS_HOLD_THRESH_udeg) return FCS_HOLD;
    return FCS_STABILIZE;
}

int32_t  fcs_body_rate_mdps(void)          { return g_body_rate_mdps; }
uint32_t fcs_att_est_udeg(void)            { return g_att_est_udeg; }
uint32_t fcs_att_ctrl_udeg(void)           { return g_att_ctrl_udeg; }
int32_t  fcs_reorient_remaining_mdeg(void) { return g_reorient_remaining_mdeg; }
uint16_t fcs_saturation_events(void)       { return g_saturation_events; }

void fcs_inject_body_rate(int32_t mdps) { g_body_rate_mdps = mdps; }

bool fcs_inject_motor(uint8_t motor_id, int32_t mnms) {
    if (motor_id >= FCS_MOTOR_COUNT) return false;
    g_motor_cmd[motor_id] = mnms;
    return true;
}

bool fcs_cmd_reorient(int32_t target_mdeg) {
    if (target_mdeg == 0) { g_reorient_remaining_mdeg = 0; g_reorient_sign = 0; return true; }
    g_reorient_remaining_mdeg = abs32(target_mdeg);
    g_reorient_sign = target_mdeg < 0 ? -1 : 1;
    return true;
}

void fcs_cmd_hold(void) { g_hold_requested = true; }

static void tick_recover(double dt) {
    double r = (double)g_body_rate_mdps;
    r = exp_decay(r, RECOVER_TAU_S, dt);
    if (r < 0 && r > -1) r = 0;
    if (r > 0 && r <  1) r = 0;
    g_body_rate_mdps = (int32_t)r;
}

static void tick_reorient(double dt) {
    if (g_reorient_remaining_mdeg <= 0) return;
    int32_t step = (int32_t)(FCS_MAX_RATE_mdps * dt);
    if (step <= 0) step = 1;
    if (step > g_reorient_remaining_mdeg) step = g_reorient_remaining_mdeg;
    g_reorient_remaining_mdeg -= step;
    if (g_reorient_remaining_mdeg == 0) g_reorient_sign = 0;
}

static void tick_motors(double dt) {
    int32_t peak = max_motor_abs();
    if (!g_in_desat && peak > FCS_MOTOR_SAT) {
        g_in_desat = true;
        g_saturation_events++;
    }
    if (g_in_desat) {
        for (int i = 0; i < FCS_MOTOR_COUNT; i++) {
            double v = exp_decay((double)g_motor_cmd[i], DESAT_TAU_S, dt);
            g_motor_cmd[i] = (int32_t)v;
        }
        if (max_motor_abs() <= FCS_MOTOR_CLEAR) g_in_desat = false;
    }
}

static void tick_attitude(double dt) {
    uint32_t floor_udeg = g_hold_requested ? FINE_FLOOR_udeg : COARSE_FLOOR_udeg;
    double tau = g_hold_requested ? HOLD_TAU_S : STABILIZE_TAU_S;
    if (abs32(g_body_rate_mdps) > FCS_RECOVER_THRESH_mdps || g_in_desat) {
        g_att_est_udeg  = INITIAL_POINT_udeg;
        g_att_ctrl_udeg = INITIAL_POINT_udeg;
        return;
    }
    double k = (double)g_att_est_udeg - (double)floor_udeg;
    k = exp_decay(k, tau, dt);
    g_att_est_udeg  = (uint32_t)(k + (double)floor_udeg);
    g_att_ctrl_udeg = g_att_est_udeg * 2;
}

void fcs_tick(uint64_t mono_us) {
    if (g_last_tick_us == 0) { g_last_tick_us = mono_us; return; }
    double dt = (double)(mono_us - g_last_tick_us) / 1e6;
    g_last_tick_us = mono_us;
    if (dt <= 0 || dt > 1.0) dt = TICK_S;

    tick_recover(dt);
    tick_reorient(dt);
    tick_motors(dt);
    tick_attitude(dt);
}
