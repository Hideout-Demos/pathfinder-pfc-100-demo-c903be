#include "power.h"

#include "../core/config.h"
#include "../core/mode_manager.h"

#include <stdbool.h>

static const uint16_t NOMINAL_MV[PWR_RAIL_COUNT] = { 3300, 5000, 12000 };

static uint8_t  g_soc = 85;
static uint16_t g_rail_mv[PWR_RAIL_COUNT];
static bool     g_load_on[PWR_LOAD_COUNT];
static uint64_t g_overcurrent_since[PWR_LOAD_COUNT];
static uint32_t g_overcurrent_events = 0;
static bool     g_payload_inhibit = false;

void pwr_init(void) {
    g_soc = 85;
    for (int i = 0; i < PWR_RAIL_COUNT; i++) g_rail_mv[i] = NOMINAL_MV[i];
    for (int i = 0; i < PWR_LOAD_COUNT; i++) {
        g_load_on[i] = true;
        g_overcurrent_since[i] = 0;
    }
    g_overcurrent_events = 0;
    g_payload_inhibit = false;
}

uint8_t  pwr_soc_pct(void)              { return g_soc; }
void     pwr_set_soc(uint8_t s)         { g_soc = s > 100 ? 100 : s; }
uint16_t pwr_rail_mv(pwr_rail_t r)      { return r < PWR_RAIL_COUNT ? g_rail_mv[r] : 0; }
uint32_t pwr_overcurrent_count(void)    { return g_overcurrent_events; }
bool     pwr_payload_inhibited(void)    { return g_payload_inhibit; }

bool pwr_inject_overcurrent(uint8_t load_id, uint64_t mono_us) {
    if (load_id >= PWR_LOAD_COUNT) return false;
    g_overcurrent_since[load_id] = mono_us == 0 ? 1 : mono_us;
    return true;
}

static void update_payload_inhibit(void) {
    if (g_soc < PFC_SOC_FAILSAFE_LO) {
        g_payload_inhibit = true;
        mode_force_failsafe("soc<30");
    } else if (g_payload_inhibit && g_soc > PFC_SOC_PAYLOAD) {
        g_payload_inhibit = false;
    }
    if (g_payload_inhibit) g_load_on[PWR_LOAD_PAYLOAD] = false;
}

void pwr_tick(uint64_t mono_us) {
    for (int i = 0; i < PWR_LOAD_COUNT; i++) {
        if (g_overcurrent_since[i] != 0 && g_load_on[i]) {
            uint64_t elapsed_ms = (mono_us - g_overcurrent_since[i]) / 1000;
            if (elapsed_ms >= PFC_OVERCURRENT_MS) {
                g_load_on[i] = false;
                g_overcurrent_since[i] = 0;
                g_overcurrent_events++;
            }
        }
    }
    update_payload_inhibit();
}
