#ifndef PFC_POWER_H
#define PFC_POWER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    PWR_RAIL_3V3 = 0,
    PWR_RAIL_5V  = 1,
    PWR_RAIL_12V = 2,
    PWR_RAIL_COUNT
} pwr_rail_t;

typedef enum {
    PWR_LOAD_PAYLOAD = 0,
    PWR_LOAD_RADIO   = 1,
    PWR_LOAD_FCS     = 2,
    PWR_LOAD_FMU     = 3,
    PWR_LOAD_COUNT
} pwr_load_t;

void     pwr_init(void);
void     pwr_tick(uint64_t mono_us);
uint8_t  pwr_soc_pct(void);
void     pwr_set_soc(uint8_t soc);
uint16_t pwr_rail_mv(pwr_rail_t rail);
bool     pwr_inject_overcurrent(uint8_t load_id, uint64_t mono_us);
uint32_t pwr_overcurrent_count(void);
bool     pwr_payload_inhibited(void);

#endif
