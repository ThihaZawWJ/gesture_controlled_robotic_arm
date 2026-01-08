#include "global_declarations.h"
#include "math.h"

// Initial q positions at the start of the program
float q_0[6] = {0 * M_PI/180, 30* M_PI/180, -50* M_PI/180, 20* M_PI/180, 0* M_PI/180, 0* M_PI/180}; // In Radians

float q_target[6];
float q[6];

float T[4][4];
float J[6][6];

float servo_error[3];
float stepper_error[3];

unsigned long current_time;