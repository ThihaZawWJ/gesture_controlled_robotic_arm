#include "move_robot.h"
#include "dh_parameters.h"
#include "math.h"
#include "calculation_functions.h"
#include <Arduino.h>
#include "global_declarations.h"
#include "stepper_initiation.h"
#include "servo_control.h"
#include "stepper_control.h"

float o[3][7];
float transform_matrix[4][4];
float jacobian_matrix[6][6];
float InvJacobian[6][6];
float dq[6];

void moveJointsTo(float target_joints[6], int N){
  float current_joints[6];
  for(int i=0; i<6; i++){
    current_joints[i] = q[i];
  }

  float angle_difference[6];
  for(int i=0; i<6; i++){
    angle_difference[i] = target_joints[i] - current_joints[i];
  }
  for(int k=0; k<N; k++){
    for(int i=0; i<6; i++){
      q_target[i] = current_joints[i] + (k+1) * angle_difference[i] / N;
    }
    for(int i=0; i<3; i++ ) servo_error[i] = q_target[i+3] - q[i+3];
    for(int i=0; i<3; i++ ) stepper_error[i] = q_target[i] - q[i];
    while(norm3(stepper_error) > stepper_resolution || norm3(servo_error) > deg2rad(0.5)){
      current_time = micros();
      servoMapping();
      updateStepper();

      for(int i=0; i<3; i++ ) servo_error[i] = q_target[i+3] - q[i+3];
      for(int i=0; i<3; i++ ) stepper_error[i] = q_target[i] - q[i];
    }
  }
}

void movedX(float current_angles[6], float dX[6], float target_angles[6]){
  forwardKinematics(current_angles, transform_matrix, jacobian_matrix);
  inverse6(jacobian_matrix, InvJacobian);
  matrixVectorMultiplication(InvJacobian, dX, dq);
  for(int i=0; i<6; i++){
    target_angles[i] = current_angles[i] + dq[i];
  }
}

void goTo(float target[6]){
  float q0[6];
  for(int i=0; i<6; i++) q0[i] = q[i];
  float dX[6];
  float q_n[6];
  float T_n[4][4], J_n[6][6];

  for(int k=0; k<50; k++){
    forwardKinematics(q0, T_n, J_n);
    for (int j=0; j<3; j++){
      dX[j] = (target[j] - T_n[j][3])/10; // position difference
    }
    float yaw0 = atan2(T_n[1][0], T_n[0][0]);
    float pitch0 = asin(-T_n[2][0]);
    float roll0 = atan2(T_n[2][1], T_n[2][2]);
    
    dX[3] = 0;
    dX[4] = 0;
    dX[5] = target[3] - yaw0;

    movedX(q0, dX, q_n);
    for (int j=0; j<6; j++){
      q0[j] = q_n[j];
    }

    forwardKinematics(q0, T_n, J_n);
    dX[0] = 0; dX[1] = 0; dX[2] = 0;
    dX[3] = 0;
    dX[4] = target[4] - pitch0;
    dX[5] = 0;
    movedX(q0, dX, q_n);
    for (int j=0; j<6; j++){
      q0[j] = q_n[j]; 
    }

    forwardKinematics(q0, T_n, J_n);
    dX[0] = 0; dX[1] = 0; dX[2] = 0;
    dX[3] = target[5] - roll0;
    dX[4] = 0;
    dX[5] = 0;
    movedX(q0, dX, q_n);
    
    for (int j=0; j<6; j++){
      q0[j] = q_n[j]; // position difference
    }
  }
  for(int i=0; i<6; i++) q_target[i] = q_n[i];
}


void forwardKinematics(float current_angles[6], float Transform[4][4], float Jacobian[6][6]){
    float q1 = current_angles[0], q2 = current_angles[1], q3 = current_angles[2],
     q4 = current_angles[3], q5 = current_angles[4], q6 = current_angles[5];

    // Transfom Matrix Calculation Begins
    float T1[4][4] = {
      { cos(q1), 0,  sin(q1), 0 },
      { sin(q1), 0, -cos(q1), 0 },
      { 0,       1,  0,       d1 },
      { 0,       0,  0,        1 }
    };
    float T2[4][4] = {
      { cos(q2), -sin(q2), 0, a2*cos(q2) - b2*sin(q2) },
      { sin(q2),  cos(q2), 0, a2*sin(q2) + b2*cos(q2) },
      { 0,           0,          1, 0 },
      { 0,           0,          0, 1 }
    };
    float T3[4][4] = {
      { cos(q3), -sin(q3), 0, a3*cos(q3) - b3*sin(q3) },
      { sin(q3),  cos(q3), 0, a3*sin(q3) + b3*cos(q3) },
      { 0,           0,          1, 0 },
      { 0,           0,          0, 1 }
    };
    float T4[4][4] = {
      { cos(q4), 0, -sin(q4), a4*cos(q4) },
      { sin(q4), 0,  cos(q4), a4*sin(q4) },
      { 0,         -1,  0,          0 },
      { 0,          0,  0,          1 }
    };
    float T5[4][4] = {
      { cos(q5), -sin(q5), 0, a5*cos(q5) },
      { sin(q5),  cos(q5), 0, a5*sin(q5) },
      { 0,           0,          1, d5 },
      { 0,           0,          0, 1 }
    };
    float T6[4][4] = {
      { 1, 0,           0,            a6 },
      { 0, cos(q6), -sin(q6),  0 },
      { 0, sin(q6),  cos(q6),  0 },
      { 0, 0,           0,            1 }
    };

    float (*T_array[6])[4] = { T1, T2, T3, T4, T5, T6};

    for(int i = 0; i < 4; i++){
        for(int j = 0; j < 4; j++){
            if (i==j) Transform[i][j]=1;
            else{ Transform[i][j] = 0; }
        }
    }

    o[0][0] = 0; o[1][0] = 0; o[2][0] = 0;
    float T0[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
    for(int k=0; k<6; k++){
        multiplyMatrices4(T0, T_array[k], Transform);
        
        for(int i=0; i<3; i++){
          Jacobian[i+3][k] = T0[i][2];
          if(k==5) Jacobian[i+3][k] = T0[i][0];
          o[i][k+1] = Transform[i][3];
        }

        for(int i = 0; i < 4; i++){
          for(int j = 0; j < 4; j++){
              T0[i][j] = Transform[i][j];
          }
        }
    }
    
    // Transfom Matrix Calculation Ends

    // Jacobian Matrix Calculation Begins
    for(int i=0; i<5; i++){
      float z[3], d[3], Jv[3];
      z[0] = Jacobian[3][i]; z[1] = Jacobian[4][i]; z[2] = Jacobian[5][i];
      d[0] = o[0][6] - o[0][i];
      d[1] = o[1][6] - o[1][i];
      d[2] = o[2][6] - o[2][i];
      cross3(z, d, Jv);

      for(int j=0; j<3; j++) Jacobian[j][i] = Jv[j];
    }
    Jacobian[0][5] = 0; Jacobian[1][5] = 0; Jacobian[2][5] = 0;

    // Jacobian Matrix Calculation Ends

}

// Dumb Appraoch
// void forwardKinematics(float q[6], float T[4][4], float J[6][6]){
//     float q1 = q[0], q2 = q[1], q3 = q[2], q4 = q[3], q5 = q[4], q6 = q[5];

//     // Transfom Matrix Calculation Begins
//     float T1[4][4] = {
//       { cos(q1), 0,  sin(q1), 0 },
//       { sin(q1), 0, -cos(q1), 0 },
//       { 0,       1,  0,       d1 },
//       { 0,       0,  0,        1 }
//     };
//     float T2[4][4] = {
//       { cos(q2), -sin(q2), 0, a2*cos(q2) - b2*sin(q2) },
//       { sin(q2),  cos(q2), 0, a2*sin(q2) + b2*cos(q2) },
//       { 0,           0,          1, 0 },
//       { 0,           0,          0, 1 }
//     };
//     float T3[4][4] = {
//       { cos(q3), -sin(q3), 0, a3*cos(q3) - b3*sin(q3) },
//       { sin(q3),  cos(q3), 0, a3*sin(q3) + b3*cos(q3) },
//       { 0,           0,          1, 0 },
//       { 0,           0,          0, 1 }
//     };
//     float T4[4][4] = {
//       { cos(q4), 0, -sin(q4), a4*cos(q4) },
//       { sin(q4), 0,  cos(q4), a4*sin(q4) },
//       { 0,         -1,  0,          0 },
//       { 0,          0,  0,          1 }
//     };
//     float T5[4][4] = {
//       { cos(q5), -sin(q5), 0, a5*cos(q5) },
//       { sin(q5),  cos(q5), 0, a5*sin(q5) },
//       { 0,           0,          1, d5 },
//       { 0,           0,          0, 1 }
//     };
//     float T6[4][4] = {
//       { 1, 0,           0,            a6 },
//       { 0, cos(q6), -sin(q6),  0 },
//       { 0, sin(q6),  cos(q6),  0 },
//       { 0, 0,           0,            1 }
//     };

//     float (*T_array[6])[4] = { T1, T2, T3, T4, T5, T6};

//     for(int i = 0; i < 4; i++){
//         for(int j = 0; j < 4; j++){
//             if (i==j) T[i][j]=1;
//             else{ T[i][j] = 0; }
//         }
//     }

//     float T0[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     for(int k=0; k<6; k++){
//         multiplyMatrices4(T0, T_array[k], T);
//         for(int i = 0; i < 4; i++){
//           J[i+3][k] = T0[i][2];
//           if(k==5){
//             J[i+3][k] = T0[i][0];
//           }
//             for(int j = 0; j < 4; j++){
//                 T0[i][j] = T[i][j];
//             }
//         }
//     }
    
//     // Transfom Matrix Calculation Ends

//     // Jacobian Matrix Calculation Begins
//     float dT1[4][4] = {
//       { -sin(q1),  0,  cos(q1), 0 },
//       {  cos(q1),  0,  sin(q1), 0 },
//       {  0,        0,  0,       0 },
//       {  0,        0,  0,       0 }
//     };

//     float dT2[4][4] = {
//       { -sin(q2), -cos(q2), 0, -a2*sin(q2) - b2*cos(q2) },
//       {  cos(q2), -sin(q2), 0,  a2*cos(q2) - b2*sin(q2) },
//       {  0,        0,       0,  0 },
//       {  0,        0,       0,  0 }
//     };

//     float dT3[4][4] = {
//       { -sin(q3), -cos(q3), 0, -a3*sin(q3) - b3*cos(q3) },
//       {  cos(q3), -sin(q3), 0,  a3*cos(q3) - b3*sin(q3) },
//       {  0,        0,       0,  0 },
//       {  0,        0,       0,  0 }
//     };

//     float dT4[4][4] = {
//       { -sin(q4),  0, -cos(q4), -a4*sin(q4) },
//       {  cos(q4),  0, -sin(q4),  a4*cos(q4) },
//       {  0,        0,  0,        0 },
//       {  0,        0,  0,        0 }
//     };

//     float dT5[4][4] = {
//       { -sin(q5), -cos(q5), 0, -a5*sin(q5) },
//       {  cos(q5), -sin(q5), 0,  a5*cos(q5) },
//       {  0,        0,       0,  0 },
//       {  0,        0,       0,  0 }
//     };

//     float dT6[4][4] = {
//       { 0,  0,        0,        0 },
//       { 0, -sin(q6), -cos(q6), 0 },
//       { 0,  cos(q6), -sin(q6), 0 },
//       { 0,  0,        0,        0 }
//     };

//     //J1 Calculation Begins
//     float (*J1_array[6])[4] = {dT1, T2, T3, T4, T5, T6};
//     float J1[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     float J1_0[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     for(int k=0; k<6; k++){
//         multiplyMatrices4(J1_0, J1_array[k], J1);
        
//         for(int i = 0; i < 4; i++){
//             for(int j = 0; j < 4; j++){
//                 J1_0[i][j] = J1[i][j];
//             }
//         }       
//     }
//     // J1 Calculation Ends

//     // J2 Calculation Begins
//     float (*J2_array[6])[4] = {T1, dT2, T3, T4, T5, T6};
//     float J2[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     float J2_0[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     for(int k=0; k<6; k++){
//         multiplyMatrices4(J2_0, J2_array[k], J2);
        
//         for(int i = 0; i < 4; i++){
//             for(int j = 0; j < 4; j++){
//                 J2_0[i][j] = J2[i][j];
//             }
//         }  
//     }
//     // J2 Calculation Ends

//     // J3 Calculation Begins
//     float (*J3_array[6])[4] = {T1, T2, dT3, T4, T5, T6};
//     float J3[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     float J3_0[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     for(int k=0; k<6; k++){
//         multiplyMatrices4(J3_0, J3_array[k], J3);
        
//         for(int i = 0; i < 4; i++){
//             for(int j = 0; j < 4; j++){
//                 J3_0[i][j] = J3[i][j];
//             }
//         }
//     }
//     // J3 Calculation Ends

//     // J4 Calculation Begins
//     float (*J4_array[6])[4] = {T1, T2, T3, dT4, T5, T6};
//     float J4[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     float J4_0[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     for(int k=0; k<6; k++){
//         multiplyMatrices4(J4_0, J4_array[k], J4);
        
//         for(int i = 0; i < 4; i++){
//             for(int j = 0; j < 4; j++){
//                 J4_0[i][j] = J4[i][j];
//             }
//         }   
//     }
//     // J4 Calculation Ends

//     // J5 Calculation Begins
//     float (*J5_array[6])[4] = {T1, T2, T3, T4, dT5, T6};
//     float J5[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     float J5_0[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     for(int k=0; k<6; k++){
//         multiplyMatrices4(J5_0, J5_array[k], J5);
        
//         for(int i = 0; i < 4; i++){
//             for(int j = 0; j < 4; j++){
//                 J5_0[i][j] = J5[i][j];
//             }
//         }   
//     }
//     // J5 Calculation Ends

//     // J6 Calculation Begins
//     float (*J6_array[6])[4] = {T1, T2, T3, T4, T5, dT6};
//     float J6[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     float J6_0[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     for(int k=0; k<6; k++){
//         multiplyMatrices4(J6_0, J6_array[k], J6);
        
//         for(int i = 0; i < 4; i++){
//             for(int j = 0; j < 4; j++){
//                 J6_0[i][j] = J6[i][j];
//             }
//         }   
//     }
//     // J6 Calculation Ends

//     // Linear Jacobian Assignment Begins
//     J[0][0] = J1[0][3]; J[1][0] = J1[1][3]; J[2][0] = J1[2][3];
//     J[0][1] = J2[0][3]; J[1][1] = J2[1][3]; J[2][1] = J2[2][3];
//     J[0][2] = J3[0][3]; J[1][2] = J3[1][3]; J[2][2] = J3[2][3];
//     J[0][3] = J4[0][3]; J[1][3] = J4[1][3]; J[2][3] = J4[2][3];
//     J[0][4] = J5[0][3]; J[1][4] = J5[1][3]; J[2][4] = J5[2][3];
//     J[0][5] = J6[0][3]; J[1][5] = J6[1][3]; J[2][5] = J6[2][3];
//     //Linear Jacobian Assignment Ends

//     // Jacobian Matrix Calculation Ends

// }