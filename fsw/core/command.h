#ifndef PFC_COMMAND_H
#define PFC_COMMAND_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    CMD_NOP                    = 0x01,
    CMD_SET_MODE               = 0x02,
    CMD_REQUEST_TLM            = 0x03,
    CMD_PWR_INJECT_OVERCURRENT = 0x04,
    CMD_PWR_SET_SOC            = 0x05,
    CMD_INJECT_FAULT           = 0x06,
    CMD_SET_DIAG_MODE          = 0x07,
    CMD_EXIT_FAILSAFE          = 0x08,
    CMD_FCS_SET_RATE           = 0x09,
    CMD_FCS_REORIENT           = 0x0A,
    CMD_FCS_SET_MOTOR          = 0x0B,
    CMD_FCS_HOLD               = 0x0C,
} cmd_id_t;

typedef enum {
    ACK_OK         = 0,
    ACK_AUTH_FAIL  = 1,
    ACK_REPLAY     = 2,
    ACK_INVALID    = 3,
    ACK_REJECTED   = 4,
} ack_status_t;

void cmd_init(void);
void cmd_ingest(const uint8_t *bytes, size_t len);
void cmd_dispatch_due(uint64_t utc_us);
uint64_t cmd_last_counter(void);
uint32_t cmd_fault_count(void);
bool     cmd_diag_active(uint64_t mono_us);

#endif
