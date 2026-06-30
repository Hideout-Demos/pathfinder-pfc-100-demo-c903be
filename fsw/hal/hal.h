#ifndef PFC_HAL_H
#define PFC_HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

uint64_t hal_mono_us(void);
uint64_t hal_utc_us(void);
void     hal_sleep_us(uint64_t us);

int  hal_io_open(uint16_t port);
void hal_io_close(void);
int  hal_io_recv(uint8_t *buf, size_t cap, size_t *out_len);
int  hal_io_send(const uint8_t *buf, size_t len);
bool hal_io_connected(void);

#endif
