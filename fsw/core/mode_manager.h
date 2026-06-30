#ifndef PFC_MODE_MANAGER_H
#define PFC_MODE_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    MODE_BOOT        = 0,
    MODE_CALIBRATING = 1,
    MODE_FAILSAFE    = 2,
    MODE_DISARMED    = 3,
    MODE_FLIGHT      = 4,
    MODE_RTH         = 5,
    MODE_SELFTEST    = 6,
    MODE_COUNT
} pfc_mode_t;

void        mode_init(void);
void        mode_tick(uint64_t mono_us);
pfc_mode_t  mode_current(void);
bool        mode_commandable(void);
uint32_t    mode_boot_to_commandable_ms(void);

bool mode_request(pfc_mode_t target, bool from_ground);
void mode_force_failsafe(const char *reason);
bool mode_exit_failsafe(void);

#endif
