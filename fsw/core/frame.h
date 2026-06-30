#ifndef PFC_FRAME_H
#define PFC_FRAME_H

#include <stddef.h>
#include <stdint.h>

#define FRAME_TYPE_CMD 0x01
#define FRAME_TYPE_TLM 0x02
#define FRAME_TYPE_ACK 0x03

int frame_send(uint8_t type, uint16_t seq, const uint8_t *payload, size_t len);

#endif
