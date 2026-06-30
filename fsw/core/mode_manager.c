#include "mode_manager.h"

#include <stdio.h>

#define BOOT_DURATION_US        1000000ULL
#define CALIBRATING_DURATION_US 3000000ULL

static pfc_mode_t g_mode = MODE_BOOT;
static uint64_t g_mode_entry_us = 0;
static uint64_t g_first_commandable_us = 0;
static uint64_t g_boot_start_us = 0;

static bool transition_allowed(pfc_mode_t from, pfc_mode_t to, bool from_ground) {
    if (from == MODE_FAILSAFE && !from_ground) return false;
    if (to == MODE_BOOT) return false;
    if (from == MODE_BOOT && to != MODE_CALIBRATING) return false;
    return true;
}

void mode_init(void) {
    g_mode = MODE_BOOT;
    g_mode_entry_us = 0;
    g_first_commandable_us = 0;
    g_boot_start_us = 0;
}

void mode_tick(uint64_t mono_us) {
    if (g_boot_start_us == 0) {
        g_boot_start_us = mono_us;
        g_mode_entry_us = mono_us;
    }
    uint64_t in_mode = mono_us - g_mode_entry_us;

    switch (g_mode) {
        case MODE_BOOT:
            if (in_mode >= BOOT_DURATION_US) {
                g_mode = MODE_CALIBRATING;
                g_mode_entry_us = mono_us;
                if (g_first_commandable_us == 0) g_first_commandable_us = mono_us;
            }
            break;
        case MODE_CALIBRATING:
            if (in_mode >= CALIBRATING_DURATION_US) {
                g_mode = MODE_DISARMED;
                g_mode_entry_us = mono_us;
            }
            break;
        default:
            break;
    }
}

pfc_mode_t mode_current(void) { return g_mode; }

bool mode_commandable(void) { return g_mode != MODE_BOOT; }

uint32_t mode_boot_to_commandable_ms(void) {
    if (g_first_commandable_us == 0) return 0;
    return (uint32_t)((g_first_commandable_us - g_boot_start_us) / 1000);
}

bool mode_request(pfc_mode_t target, bool from_ground) {
    if (target >= MODE_COUNT) return false;
    if (!transition_allowed(g_mode, target, from_ground)) return false;
    g_mode = target;
    return true;
}

void mode_force_failsafe(const char *reason) {
    if (g_mode == MODE_FAILSAFE) return;
    fprintf(stderr, "[fsw] forcing FAILSAFE: %s\n", reason ? reason : "");
    g_mode = MODE_FAILSAFE;
}

bool mode_exit_failsafe(void) {
    if (g_mode != MODE_FAILSAFE) return false;
    g_mode = MODE_DISARMED;
    return true;
}
