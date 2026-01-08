#include <Arduino.h>
#include "move_robot.h"
#include "dh_parameters.h"
#include "stepper_initiation.h"
#include "stepper_control.h"
#include <Servo.h>
#include "servo_control.h"
#include "global_declarations.h"
#include "calculation_functions.h"
#include <ctype.h>

// Gripper Pins
#define EN1 25
#define IN1 24
#define IN2 22

const uint32_t BAUD = 115200;
const int WAIT_LED_PIN = 30;
const int LEAP_LED_PIN = 37;

void waitForPushButton();
void gripperControl(bool close_gripper, int millis_econds);

float angle_sequence[][8] = {
  {-0.8847, -0.0635, -0.8198, 0.8833, 0.8847, 0.0000, 0, 1},    // [300, -200, 100, 0, 0, 0]
  {-0.8845, -0.4092, -0.8557, 1.2650, 0.8845, 0.0000, 0, 50},  // [300, -200, 30, 0, 0, 0] Target 1
  {-0.8845, -0.4092, -0.8557, 1.2650, 0.8845, 0.0000, 1, 1},   // close the Gripper
  {-0.8845, 0.1082, -0.7068, 0.5986, 0.8845, 0.0000, 1, 5},  // Clear

  {0.0, 0.5236, -0.8727, 0.3491, 0.0, 0.0, 1, 1}, // Mid Way

  {0.7842, -0.1767, 0.0905, -1.4850, -0.0001, 0.78451, 1, 1},   // [150, 150, 80, 0, pi/2, 0]
  //{0.7841, -0.2199, -0.1627, -1.1885, -0.0001, 0.7845, 1, 10},  // [150, 150, 20, 0, pi/2, 0]
  {0.6429, -0.4183, 0.1379, -1.2907, -0.0000, 0.6433, 1, 50},   // [200, 150, 20, 0, pi/2, 0] Target 2
  {0.6429, -0.4183, 0.1379, -1.2907, -0.0000, 0.6433, 0, 1},    // Open the Gripper
  {0.7842, -0.1767, 0.0905, -1.4850, -0.0001, 0.78451, 0, 50},  // Clear

  {0.0617, 0.1020, -1.0312, 0.9292, 1.5091, 0.0000, 0, 1},      // [220, 150, 100, pi/2, 0, 0]
  {0.0618, -0.3624, -1.0693, 1.4317, 1.5090, 0.0000, 0, 10},    // [220, 150, 25, pi/2, 0, 0]
  {0.0618, -0.3624, -1.0693, 1.4317, 1.5090, 0.0000, 1, 1},     // Close the Gripper
  {0.0617, 0.1020, -1.0312, 0.9292, 1.5091, 0.0000, 1, 10},     // Clear

  {-0.1932, -0.3593, -0.3634, 0.7227, -1.3776, -0.0000, 1, 1},  // [325, -200, 100, -pi/2, 0, 0]
  {-0.1933, -0.6499, -0.3880, 1.0379, -1.3775, -0.0000, 1, 10}, // [325, -200, 20, -pi/2, 0, 0]
  {-0.1933, -0.6499, -0.3880, 1.0379, -1.3775, -0.0000, 0, 1},  // Open the Gripper
  {-0.1932, -0.3593, -0.3634, 0.7227, -1.3776, -0.0000, 0, 10}, // Clear
};
int n_sequence = sizeof(angle_sequence) / sizeof(angle_sequence[0]);

bool gripping = 0; // 0 = gripper open, 1 = gripper close

void setup() {
  q_target[3] =M_PI/2; q_target[4] = 20*M_PI/180; q_target[5] = 45*M_PI/180;

  Serial.begin(BAUD);
  pin_declarations();
  servoPinsDeclaration();
  pinMode(WAIT_LED_PIN, OUTPUT);
  pinMode(LEAP_LED_PIN, OUTPUT);
  digitalWrite(WAIT_LED_PIN, LOW);

  waitForPushButton();

  gripperControl(0, 10000);
  gripperControl(1, 2000);  

  robotHoming();

  for(int i=0; i<6; i++) q[i] = q_0[i];

  pinMode(EN1, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  waitForPushButton();
  Serial.println("Loop In");
  gripping = 0;
}

void loop(){
  current_time = micros();
  
  for(int n=0; n<n_sequence; n++){
    for(int i=0; i<6; i++) q_target[i] = angle_sequence[n][i];
    moveJointsTo(q_target, angle_sequence[n][7]);
    delay(300);
    if(angle_sequence[n][6] != gripping){
      gripperControl(angle_sequence[n][6], (angle_sequence[n][6]==1)? 8000:5000);
    }
  }
}

void waitForPushButton(){
  Serial.println();
  Serial.println("Press Joint 2 Limit Switch to Continue...");
  while(digitalRead(LIMIT_Y_PIN)==LOW){
    digitalWrite(WAIT_LED_PIN, HIGH);
    delay(100);
    digitalWrite(WAIT_LED_PIN, LOW);
    delay(100);
  }
  delay(1000);
  Serial.println();
}

void gripperControl(bool close_gripper, int millis_econds){
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(EN1, 0);
  delay(1000);
  if(close_gripper){
    Serial.println("Gripper Closing!");
    // Close the Gripper
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(EN1, 255);
    delay(millis_econds);
    gripping = 1;
  }
  else{
    Serial.println("Gripper Opening!");
    // Open the Gripper
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(EN1, HIGH);
    delay(millis_econds);
    gripping = 0;
  }

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(EN1, LOW);
  delay(1000);
}