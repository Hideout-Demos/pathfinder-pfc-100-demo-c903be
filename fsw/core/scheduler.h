#ifndef PFC_SCHEDULER_H
#define PFC_SCHEDULER_H

#include <stdbool.h>
#include <stdint.h>

void     sched_init(uint64_t mono_us);
void     sched_run_forever(volatile bool *keep_running);
uint32_t sched_loop_count(void);
uint32_t sched_jitter_max_us(void);
void     sched_request_tlm(void);

#endif
