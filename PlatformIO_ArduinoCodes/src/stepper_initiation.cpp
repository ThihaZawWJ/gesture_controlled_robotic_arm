#include "stepper_initiation.h"
#include <Arduino.h>
#include "global_declarations.h"
#include "servo_control.h"
#include "calculation_functions.h"
#include "servo_control.h"

const int EN_PIN = 8;

const int STEP_X_PIN = 2;
const int DIR_X_PIN = 5;
const int LIMIT_X_PIN = 9;

const int STEP_Y_PIN = 3;
const int DIR_Y_PIN = 6;
const int LIMIT_Y_PIN = 10;

const int STEP_Z_PIN = 4;
const int DIR_Z_PIN = 7;
const int LIMIT_Z_PIN = 11;

// Micro Stepping period
const int STEP_DELAY_X = 2000; // 2000; //1000;
const int STEP_DELAY_Y = 100;  // 200;  // 400;
const int STEP_DELAY_Z = 1200;  // 800;  // 600;

const int STEP_DELAY_X_HOME = 1000; // 2000; //1000;
const int STEP_DELAY_Y_HOME = 300;  // 200;  // 400;
const int STEP_DELAY_Z_HOME = 800;  // 800;  // 600;

unsigned long X_time_0 = 0;
unsigned long Y_time_0 = 0;
unsigned long Z_time_0 = 0;

bool X_PIN_STATUS = 0;
bool Y_PIN_STATUS = 0;
bool Z_PIN_STATUS = 0;

// ----------------- Motor Parameters -----------------
const unsigned long STEPS_PER_REV = 1600;  // motor steps per revolution
const int STEPS_PER_REV_2 = 1600;
const int STEPS_PER_REV_3 = 200;

// gear Ratios
const int GEAR_X = 6;
const unsigned long GEAR_Y = 70;
const unsigned long GEAR_Z = 70;

const float LIMIT_X_POSITION = 92*M_PI/180;
const float LIMIT_Y_POSITION = 43*M_PI/180;
const float LIMIT_Z_POSITION = -74*M_PI/180;

// gear Ratios
const unsigned long STEPS_PER_REV_X = GEAR_X * STEPS_PER_REV;
const unsigned long STEPS_PER_REV_Y = GEAR_Y* STEPS_PER_REV_2;
const unsigned long STEPS_PER_REV_Z = GEAR_Z * STEPS_PER_REV_3;

const float q1_resolution = 2*M_PI/STEPS_PER_REV_X;
const float q2_resolution = 2*M_PI/STEPS_PER_REV_Y;
const float q3_resolution = 2*M_PI/STEPS_PER_REV_Z;
const float stepper_resolution = sqrt(pow(q1_resolution, 2) + pow(q2_resolution, 2) + pow(q3_resolution, 2));

unsigned long angleToSteps(float angle, unsigned long step_per_rev){
  // Serial.print("(angle * step_per_rev): ");
  // Serial.print((angle * step_per_rev));
  // Serial.println();
  return ((float)(angle * step_per_rev)/ (2*M_PI));
}

void pin_declarations(){
    pinMode(EN_PIN, OUTPUT);
    digitalWrite(EN_PIN, LOW); // enable all motors

    // Step/Dir pins
    pinMode(STEP_X_PIN, OUTPUT); pinMode(DIR_X_PIN, OUTPUT);
    pinMode(STEP_Y_PIN, OUTPUT); pinMode(DIR_Y_PIN, OUTPUT);
    pinMode(STEP_Z_PIN, OUTPUT); pinMode(DIR_Z_PIN, OUTPUT);

    // Limit switches
    pinMode(LIMIT_X_PIN, INPUT_PULLUP);
    pinMode(LIMIT_Y_PIN, INPUT_PULLUP);
    pinMode(LIMIT_Z_PIN, INPUT_PULLUP);
}

void moveMotorSteps(int stepPin, int dirPin, bool direction, long steps, int stepDelay){
  digitalWrite(dirPin, direction);
  for(long i = 0; i < steps; i++){
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(stepDelay);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(stepDelay);
  }
  delay(1000);
}

void homeMotor(int stepPin, int dirPin, bool dir, int limitPin, int stepDelay){
  digitalWrite(dirPin, dir); // move towards switch
  while(digitalRead(limitPin) == LOW){  // HIGH = not pressed
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(stepDelay);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(stepDelay);
  }
  delay(1000);
}

void motorHoming(){

  unsigned long STEPS_X = angleToSteps(abs(LIMIT_X_POSITION) + q_0[0], STEPS_PER_REV_X);  // Limit Switch is at +89 degrees
  unsigned long STEPS_Y = angleToSteps(abs(LIMIT_Y_POSITION) - q_0[1], STEPS_PER_REV_Y);  // Limit Switch is at +43 degrees
  unsigned long STEPS_Z = angleToSteps(abs(LIMIT_Z_POSITION) + q_0[2], STEPS_PER_REV_Z);  // Limit Switch is at -74 degrees
  
  Serial.println("Homing Y...");
  homeMotor(STEP_Y_PIN, DIR_Y_PIN, HIGH, LIMIT_Y_PIN, STEP_DELAY_Y_HOME);
  Serial.println("Homing Y Finished And Moving to target Y");
  moveMotorSteps(STEP_Y_PIN, DIR_Y_PIN, LOW, STEPS_Y, STEP_DELAY_Y_HOME);
  q[1] = q_0[1];

  Serial.println("Homing Z...");
  homeMotor(STEP_Z_PIN, DIR_Z_PIN, HIGH, LIMIT_Z_PIN, STEP_DELAY_Z_HOME);
  Serial.println("Homing Z Finished And Moving to target Z");
  moveMotorSteps(STEP_Z_PIN, DIR_Z_PIN, LOW, STEPS_Z, STEP_DELAY_Z_HOME);
  q[2] = q_0[2];
  
  Serial.println("Homing X...");
  homeMotor(STEP_X_PIN, DIR_X_PIN, LOW, LIMIT_X_PIN, STEP_DELAY_X_HOME);
  Serial.println("Homing X Finished And Moving to target X");
  moveMotorSteps(STEP_X_PIN, DIR_X_PIN, HIGH, STEPS_X, STEP_DELAY_X_HOME);
  q[0] = q_0[0];
  
  delay(1000);
}



void robotHoming(){
  // Homing 
  Serial.println("Moving Servos to a Safe Positios.");
  q_target[3] = 90*M_PI/180;
  q_target[4] = 45*M_PI/180;
  for(int i=0; i<3; i++) servo_error[i] = q_target[i+3] - q[i+3];
  while(norm3(servo_error) > M_PI/180){
    servoMapping();
    for(int i=0; i<3; i++) servo_error[i] = q_target[i+3] - q[i+3];
  }
  Serial.println("Servos have been sent to safe positions.");
  delay(1000);
  
  motorHoming();
  for(int i=0; i<6; i++) q_target[i] = q_0[i];

  for(int i=0; i<3; i++) servo_error[i] = q_target[i+3] - q[i+3];
  delay(100);

  //Move servos back to initial positions
  previous_servo_time = micros();
  while(norm3(servo_error) > M_PI/180){
    servoMapping();
    for(int i=0; i<3; i++) servo_error[i] = q_target[i+3] - q[i+3];
  }


  // Homing Ends
}