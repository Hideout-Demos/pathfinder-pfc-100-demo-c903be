#ifndef PFC_CONFIG_H
#define PFC_CONFIG_H

#include <stdint.h>

#define PFC_PORT          0xE110
#define PFC_CONTROL_HZ    10
#define PFC_TICK_US       (1000000 / PFC_CONTROL_HZ)
#define PFC_HK_RATE_TICKS PFC_CONTROL_HZ
#define PFC_HK_DIAG_TICKS 1

#define PFC_TLM_RING_SZ   259200

#define PFC_FRAME_MAGIC0  0xEE
#define PFC_FRAME_MAGIC1  0x01
#define PFC_HMAC_LEN      32
#define PFC_MAX_PAYLOAD   256
#define PFC_RXBUF_SZ      4096

#define PFC_SOC_FAILSAFE_LO 30
#define PFC_SOC_PAYLOAD   50

#define PFC_OVERCURRENT_MS 100

static const uint8_t PFC_HMAC_KEY[32] = {
    0xA1,0x55,0x10,0x8B, 0xE7,0xD2,0x44,0x9C, 0x30,0xAE,0xBF,0x02, 0x4D,0x7C,0x91,0x6E,
    0x55,0x21,0x0C,0xFA, 0xB4,0x88,0x10,0x01, 0x9E,0x3F,0x72,0xCD, 0x44,0xA7,0x5B,0x20
};

#endif
