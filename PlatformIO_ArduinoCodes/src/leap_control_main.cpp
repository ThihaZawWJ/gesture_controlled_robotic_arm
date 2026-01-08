// Copy and Paste this entire codes into main.cpp to use Leap Motion Controller with the Robot


// #include <Arduino.h>
// #include "move_robot.h"
// #include "dh_parameters.h"
// #include "stepper_initiation.h"
// #include "stepper_control.h"
// #include <Servo.h>
// #include "servo_control.h"
// #include "global_declarations.h"
// #include "calculation_functions.h"
// #include <ctype.h>

// //#include "leap_motion.h" // Unused

// #define JOY_X A9
// #define JOY_Y A8
// int joy_x_reading, joy_y_reading;

// // Gripper Pins
// #define EN1 25
// #define IN1 24
// #define IN2 22

// // LEAP MOTION PART
// const uint32_t BAUD = 115200;
// const int WAIT_LED_PIN = 30;
// const int LEAP_LED_PIN = 37;

// const uint16_t BUF_LEN   = 192;   // big enough for the whole CSV line
// const uint8_t  MAX_FIELDS = 32;   // max comma-separated tokens

// char    buf[BUF_LEN];
// uint8_t bi = 0;

// // Parsed values (update each frame if present)
// unsigned long t_ms = 0;
// float px=0, py=0, pz=0;
// float yaw=0, pitch=0, roll=0;
// float grab=0, pinch=0;
// int   hands=0;
// // LEAP MOTION PART

// void waitForPushButton(){
//   Serial.println();
//   Serial.println("Press Joint 2 Limit Switch to Continue...");
//   while(digitalRead(LIMIT_Y_PIN)==LOW){
//     digitalWrite(WAIT_LED_PIN, HIGH);
//     delay(100);
//     digitalWrite(WAIT_LED_PIN, LOW);
//     delay(100);
//   }
//   delay(1000);
//   Serial.println();
// }

// void gripperControl(bool close_gripper, int millis_econds);

// void setup() {
//   q_target[3] =M_PI/2; q_target[4] = 20*M_PI/180; q_target[5] = 45*M_PI/180;

//   // LEAP
//   //Serial.begin(9600);
//   pin_declarations();
//   pinMode(WAIT_LED_PIN, OUTPUT);
//   pinMode(LEAP_LED_PIN, OUTPUT);

//   digitalWrite(WAIT_LED_PIN, LOW);
//   pinMode(JOY_X, INPUT);
//   pinMode(JOY_Y, INPUT);
//   servoPinsDeclaration();
//   Serial.begin(BAUD);
//   // LEAP 

//   waitForPushButton();  

//   robotHoming();

//   for(int i=0; i<6; i++) q[i] = q_0[i];

//   waitForPushButton();

//   Serial.println("Loop In");
// }


// // Small helper: parse unsigned long safely from C-string
// bool parseUL(const char* s, unsigned long &out){
//   char* end=nullptr;
//   unsigned long v = strtoul(s, &end, 10);
//   if (end==s) return false; // no digits
//   out = v; return true;
// }

// float v[6] = {0.0, 0.0, 0.0, 0.0, 0.000, 0.00};

// int JOY_UPPER_LIMIT = 850, JOY_LOWER_LIMIT = 150;
// float dX_resolution = 3, rotation_resolution = 0.05;


// void loop() { // Use this loop for Leap Motion Implementation
// // read until newline
//   while (Serial.available()) {
//     char c = (char)Serial.read();
//     if (c == '\r') continue;
//     if (c != '\n') {
//       if (bi < BUF_LEN - 1) buf[bi++] = c;
//       else bi = 0; // overflow, reset buffer
//       continue;
//     }

//     // newline: terminate string
//     buf[bi] = '\0';
//     bi = 0;

//     if (buf[0] == '\0') continue;           // empty line
//     if (!(buf[0]=='H' && buf[1]==',')) {
//       // Not our packet; ignore (or handle other message types)
//       continue;
//     }

//     // --- Split by comma into tokens ---
//     const char* fields[MAX_FIELDS];
//     uint8_t nf = 0;
//     fields[nf++] = buf + 2; // start after "H,"

//     for (char* p = buf + 2; *p && nf < MAX_FIELDS; ++p) {
//       if (*p == ',') {
//         *p = '\0';
//         fields[nf++] = p + 1;
//       }
//     }

//     if (nf > 0)  parseUL(fields[0], t_ms);
//     if (nf > 1)  px      = atof(fields[1]); // x -> -y
//     if (nf > 2)  py      = atof(fields[2]); // y -> z
//     if (nf > 3)  pz      = atof(fields[3]); // z -> -x
//     if (nf > 4)  yaw     = atof(fields[4]);
//     if (nf > 5)  pitch   = atof(fields[5]);
//     if (nf > 6)  roll    = atof(fields[6]);
//     if (nf > 7) grab    = atof(fields[7]);
//     if (nf > 8) pinch   = atof(fields[8]);
//     if (nf > 9) hands   = atof(fields[9]);

    
//     if(hands!=0){ // Control the Robot if only there is a hand    
//       digitalWrite(LEAP_LED_PIN, HIGH);

//       // Control Start
//       current_time = micros();

//       if((pz > -100) && (pz < 100)) v[0] = 0.0;
//       else if(pz > 100) v[0] = -dX_resolution;
//       else if(pz < -100) v[0] = dX_resolution;

//       if((px > -100) && (px < 100)) v[1] = 0.0;
//       else if(px > 100) v[1] = -dX_resolution;
//       else if(px < -100) v[1] = dX_resolution;

//       if((py > 150) && (py < 300)) v[2] = 0.0;
//       else if(py > 300) v[2] = dX_resolution;
//       else if(py < 150) v[2] = -dX_resolution;

//       if((yaw > -0.7) && (yaw < 0.7)) v[5] = 0.0;
//       else if(yaw > 0.7) v[5] = -rotation_resolution;
//       else if(yaw < -0.7) v[5] = rotation_resolution;

//       if((pitch > -0.7) && (pitch < 0.7)) v[4] = 0.0;
//       else if(pitch > 0.7) v[4] = -rotation_resolution;
//       else if(pitch < -0.7) v[4] = rotation_resolution;

  
//       movedX(q, v, q_target);

//       if(grab) gripperControl(1);
//       else if(!grab) gripperControl(0);

//       for(int i=0; i<3; i++ ) servo_error[i] = q_target[i+3] - q[i+3];
//       for(int i=0; i<3; i++ ) stepper_error[i] = q_target[i] - q[i];
//       while(norm3(stepper_error) > stepper_resolution || norm3(servo_error) > deg2rad(0.5)){
//         current_time = micros();
//         servoMapping();
//         updateStepper();

//         for(int i=0; i<3; i++ ) servo_error[i] = q_target[i+3] - q[i+3];
//         for(int i=0; i<3; i++ ) stepper_error[i] = q_target[i] - q[i];
//       }
//     }
//     else{
//       digitalWrite(LEAP_LED_PIN, LOW);
//     }

//   }
  
// }

// void gripperControl(bool close_gripper){
//   if(close_gripper){
//     Serial.println("Gripper Closing!");
//     // Close the Gripper
//     digitalWrite(IN1, HIGH);
//     digitalWrite(IN2, LOW);
//     digitalWrite(EN1, 255);
//   }
//   else{
//     Serial.println("Gripper Opening!");
//     // Open the Gripper
//     digitalWrite(IN1, LOW);
//     digitalWrite(IN2, HIGH);
//     digitalWrite(EN1, HIGH);
//   }
// }