#include "servo_control.h"
#include <Arduino.h>
#include <Servo.h>
#include "global_declarations.h"
#include "calculation_functions.h"

const int SERVO_4_PIN = 44;
const int SERVO_5_PIN = 45;
const int SERVO_6_PIN = 46;

Servo servo4, servo5, servo6;

// J4
int servo4_0_pwm = 1325; // 0 Degrees
int servo4_90_pwm = 2000; // 0 Degrees
int servo4_m90_pwm = 650; // 0 Degrees

// J5
int servo5_0_pwm = 1305; // 0 Degrees
int servo5_m90_pwm = 1960; // 0 Degrees
int servo5_90_pwm = 580; // 0 Degrees

// J6
int servo6_0_pwm = 1290; // 0 Degrees
int servo6_90_pwm = 1980; // 0 Degrees
int servo6_m90_pwm = 600; // 0 Degrees

unsigned long previous_servo_time = 0;

void servoPinsDeclaration(){
    servo4.attach(SERVO_4_PIN);
    servo5.attach(SERVO_5_PIN);
    servo6.attach(SERVO_6_PIN);

    q[3] = q_0[3]; q[4] = q_0[4]; q[5] = q_0[5];
}

void servoMapping(){
    current_time = micros();
    if((current_time - previous_servo_time) > 10000){
        if (q_target[3] > M_PI/2) q_target[3] = M_PI/2;
        if (q_target[3] < -M_PI/2) q_target[3] = -M_PI/2;

        if (q_target[4] > M_PI/2) q_target[4] = M_PI/2;
        if (q_target[4] < -M_PI/2) q_target[4] = -M_PI/2;

        if (q_target[5] > M_PI/2) q_target[5] = M_PI/2;
        if (q_target[5] < -M_PI/2) q_target[5] = -M_PI/2;

        

        float dq4 = (q_target[3] - q[3]);
        float dq5 = (q_target[4] - q[4]);
        float dq6 = (q_target[5] - q[5]);

        float q4_target = q_target[3];
        float q5_target = q_target[4];
        float q6_target = q_target[5];

        if (abs(dq4) > deg2rad(0.5)) q4_target = q[3] + deg2rad(0.5) * ((dq4 > 0)? 1:-1);
        if (abs(dq5) > deg2rad(0.5)) q5_target = q[4] + deg2rad(0.5) * ((dq5 > 0)? 1:-1);
        if (abs(dq6) > deg2rad(0.5)) q6_target = q[5] + deg2rad(0.5) * ((dq6 > 0)? 1:-1);        


        // if(abs(dq4)> 20*M_PI/180) float q4_target = q[3] + ((dq4 >0 )? 20*M_PI/180: -20*M_PI/180);
        // else if(abs(dq4)< 20*M_PI/180) float q4_target = q[3] + ((dq4 <0 )? -20*M_PI/180: 20*M_PI/180);
        
        // if(abs(dq5)> 20*M_PI/180) float q5_target = q[4] + ((dq5 >0 )? 20*M_PI/180: -20*M_PI/180);
        // else if(abs(dq5)< 20*M_PI/180) float q5_target = q[4] + ((dq5 <0 )? -20*M_PI/180: 20*M_PI/180);
        
        // if(abs(dq6)> 20*M_PI/180) float q6_target = q[5] + ((dq6 >0 )? 20*M_PI/180: -20*M_PI/180);
        // else if(abs(dq6)< 20*M_PI/180) float q6_target = q[5] + ((dq6 <0 )? -20*M_PI/180: 20*M_PI/180);

        // float q4_target = q[3] + (((q_target[3] - q[3]) >0 )? M_PI/720: -M_PI/720); //1380
        // float q5_target = q[4] + (((q_target[4] - q[4]) >0 )? M_PI/720: -M_PI/720); //1380
        // float q6_target = q[5] + (((q_target[5] - q[5]) >0 )? M_PI/720: -M_PI/720); //1380

        int pwm4 = ((servo4_90_pwm - servo4_0_pwm) *2/M_PI) * q4_target + servo4_0_pwm;
        int pwm5 = ((servo5_90_pwm - servo5_0_pwm) *2/M_PI) * q5_target + servo5_0_pwm; 
        int pwm6 = ((servo6_90_pwm - servo6_0_pwm) *2/M_PI) * q6_target + servo6_0_pwm;

        servo4.writeMicroseconds(pwm4);
        servo5.writeMicroseconds(pwm5);
        servo6.writeMicroseconds(pwm6);

        q[3] = q4_target; q[4] = q5_target; q[5] = q6_target;
        previous_servo_time = current_time;
    }

    // Serial.print("Target q5: ");
    // Serial.print(q_target[4]);
    // Serial.print("\t");
    // Serial.print("Current q5: ");
    // Serial.print(q[4]);
    // Serial.print("\t");
    // Serial.print("PWM 5: ");
    // Serial.print(pwm5);
    // Serial.println();
}