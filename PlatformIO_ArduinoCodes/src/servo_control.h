#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

extern unsigned long previous_servo_time;

extern const int SERVO_4_PIN;
extern const int SERVO_5_PIN;
extern const int SERVO_6_PIN;

// J4
extern int servo4_0_pwm; // 0 Degrees
extern int servo4_90_pwm; // 0 Degrees
extern int servo4_m90_pwm; // 0 Degrees

// J5
extern int servo5_0_pwm; // 0 Degrees
extern int servo5_90_pwm; // 0 Degrees
extern int servo5_m90_pwm; // 0 Degrees

void servoPinsDeclaration();
void servoMapping();

#endif