#include "core/command.h"
#include "core/config.h"
#include "core/mode_manager.h"
#include "core/scheduler.h"
#include "core/telemetry.h"
#include "hal/hal.h"
#include "subsystems/fcs.h"
#include "subsystems/power.h"

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static volatile bool g_run = true;

static void on_sigint(int sig) { (void)sig; g_run = false; }

/*
 * Entry point for the Pathfinder PFC-100 flight-controller host simulation.
 * Initialises all subsystems in dependency order, then hands off to the
 * scheduler which runs the 10 Hz control tick and 1 Hz housekeeping loop
 * until SIGINT/SIGTERM is received.
 */
int main(int argc, char **argv) {
    uint16_t port = PFC_PORT;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            port = (uint16_t)atoi(argv[++i]);
        }
    }

    signal(SIGINT, on_sigint);
    signal(SIGTERM, on_sigint);

    if (hal_io_open(port) != 0) {
        fprintf(stderr, "hal_io_open failed on port %u\n", port);
        return 1;
    }

    mode_init();
    pwr_init();
    fcs_init();
    tlm_init();
    cmd_init();
    sched_init(hal_mono_us());

    fprintf(stderr, "pathfinder-fc listening on 127.0.0.1:%u\n", port);
    fflush(stderr);

    sched_run_forever(&g_run);

    hal_io_close();
    return 0;
}
