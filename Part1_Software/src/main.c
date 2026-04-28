/* ============================================================
 * main.c  — Satellite OS entry point
 *
 * Usage:  ./sat_os scenario.json > output.log
 * ============================================================ */
#include <stdio.h>
#include <stdlib.h>
#include "scenario.h"
#include "tasks.h"
#include "runtime.h"

int main(int argc, char *argv[]) {
    printf("==============================================\n");
    printf(" Satellite OS — Debris-Avoidance RTOS Simulator\n");
    printf("==============================================\n\n");

    const char *scenario_file = (argc > 1) ? argv[1] : "scenarios/default.json";

    if (scenario_load(scenario_file) != 0) {
        fprintf(stderr, "[FATAL] Could not load scenario '%s'\n", scenario_file);
        return 1;
    }

    tasks_init();
    os_scheduler_run();

    printf("Simulation complete.\n");
    return 0;
}
