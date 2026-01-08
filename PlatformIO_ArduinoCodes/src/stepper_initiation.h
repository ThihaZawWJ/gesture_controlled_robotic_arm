#ifndef STPPER_INITIATION_H
#define STPPER_INITIATION_H

extern const int EN_PIN;

extern const int STEP_X_PIN;
extern const int DIR_X_PIN;
extern const int LIMIT_X_PIN;

extern const int STEP_Y_PIN;
extern const int DIR_Y_PIN;
extern const int LIMIT_Y_PIN;

extern const int STEP_Z_PIN;
extern const int DIR_Z_PIN;
extern const int LIMIT_Z_PIN;

extern const unsigned long STEPS_PER_REV;
extern const int STEPS_PER_REV_2;
extern const int STEPS_PER_REV_3;
extern const int GEAR_X;
extern const unsigned long GEAR_Y;
extern const unsigned long GEAR_Z;

extern const unsigned long STEPS_PER_REV_X;
extern const unsigned long STEPS_PER_REV_Y;
extern const unsigned long STEPS_PER_REV_Z;

extern const int STEP_DELAY_X;
extern const int STEP_DELAY_Y;
extern const int STEP_DELAY_Z;

extern bool X_PIN_STATUS;
extern bool Y_PIN_STATUS;
extern bool Z_PIN_STATUS;

extern const float LIMIT_X_POSITION ;
extern const float LIMIT_Y_POSITION ;
extern const float LIMIT_Z_POSITION ;

extern unsigned long X_time_0;
extern unsigned long Y_time_0;
extern unsigned long Z_time_0;

extern const float q1_resolution;
extern const float q2_resolution;
extern const float q3_resolution;
extern const float stepper_resolution;

unsigned long angleToSteps(float angle, unsigned long step_per_rev);
void pin_declarations();
void moveMotorSteps(int stepPin, int dirPin, bool direction, long steps, int stepDelay);
void homeMotor(int stepPin, int dirPin, bool dir, int limitPin, int stepDelay);
void motorHoming();
void robotHoming();

#endif