#ifndef SMARTCAR_INTEGRATED_H
#define SMARTCAR_INTEGRATED_H
#include "robot_config.h"
#include <stdbool.h>
#if SERVO_TEST_MODE
void integrated_tick(float dt);
bool integrated_command(int argc, char **argv);
bool integrated_stations_ready(void);
void integrated_help(void);
const char *integrated_result(unsigned *completed_legs);
#endif
#endif
