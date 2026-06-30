#include "frame.h"

#include "config.h"
#include "../hal/hal.h"

#include <string.h>

int frame_send(uint8_t type, uint16_t seq, const uint8_t *payload, size_t len) {
    if (len > PFC_MAX_PAYLOAD) return -1;
    uint8_t buf[7 + PFC_MAX_PAYLOAD];
    buf[0] = PFC_FRAME_MAGIC0;
    buf[1] = PFC_FRAME_MAGIC1;
    buf[2] = type;
    buf[3] = (uint8_t)(seq >> 8);
    buf[4] = (uint8_t)(seq & 0xff);
    buf[5] = (uint8_t)(len >> 8);
    buf[6] = (uint8_t)(len & 0xff);
    if (len) memcpy(buf + 7, payload, len);
    return hal_io_send(buf, 7 + len);
}
