#ifndef MOVE_ROBOT_H
#define MOVE_ROBOT_H

void moveJointsTo(float target_joints[6], int N);
void forwardKinematics(float q[6], float T[4][4], float J[6][6]);
void movedX(float current_angles[6], float dX[6], float target_angles[6]);
void goTo(float target[6]);

#endif // MOVE_VELOCITY_H




// // 2nd approach

// float T1[4][4], T2[4][4], T3[4][4], T4[4][4], T5[4][4], T6[4][4];
// float dT1[4][4], dT2[4][4], dT3[4][4], dT4[4][4], dT5[4][4], dT6[4][4];
// float TMP[4][4]; // reusable temporary matrix

// void forwardKinematics(float q[6][1], float T[4][4], float J[6][6]){
//     float q1 = q[0][0], q2 = q[1][0], q3 = q[2][0], q4 = q[3][0], q5 = q[4][0], q6 = q[5][0];

//     // --- Compute Transformation Matrices ---
//     T1[0][0]=cos(q1); T1[0][1]=0;      T1[0][2]=sin(q1);  T1[0][3]=0;
//     T1[1][0]=sin(q1); T1[1][1]=0;      T1[1][2]=-cos(q1); T1[1][3]=0;
//     T1[2][0]=0;       T1[2][1]=1;      T1[2][2]=0;       T1[2][3]=d1;
//     T1[3][0]=0; T1[3][1]=0; T1[3][2]=0; T1[3][3]=1;

//     T2[0][0]=cos(q2);  T2[0][1]=-sin(q2); T2[0][2]=0; T2[0][3]=a2*cos(q2)-b2*sin(q2);
//     T2[1][0]=sin(q2);  T2[1][1]=cos(q2);  T2[1][2]=0; T2[1][3]=a2*sin(q2)+b2*cos(q2);
//     T2[2][0]=0;        T2[2][1]=0;        T2[2][2]=1; T2[2][3]=0;
//     T2[3][0]=0; T2[3][1]=0; T2[3][2]=0; T2[3][3]=1;

//     T3[0][0]=cos(q3);  T3[0][1]=-sin(q3); T3[0][2]=0; T3[0][3]=a3*cos(q3)-b3*sin(q3);
//     T3[1][0]=sin(q3);  T3[1][1]=cos(q3);  T3[1][2]=0; T3[1][3]=a3*sin(q3)+b3*cos(q3);
//     T3[2][0]=0;        T3[2][1]=0;        T3[2][2]=1; T3[2][3]=0;
//     T3[3][0]=0; T3[3][1]=0; T3[3][2]=0; T3[3][3]=1;

//     T4[0][0]=cos(q4);  T4[0][1]=0;       T4[0][2]=-sin(q4); T4[0][3]=a4*cos(q4);
//     T4[1][0]=sin(q4);  T4[1][1]=0;       T4[1][2]=cos(q4);  T4[1][3]=a4*sin(q4);
//     T4[2][0]=0;        T4[2][1]=-1;      T4[2][2]=0;       T4[2][3]=0;
//     T4[3][0]=0; T4[3][1]=0; T4[3][2]=0; T4[3][3]=1;

//     T5[0][0]=cos(q5);  T5[0][1]=-sin(q5); T5[0][2]=0; T5[0][3]=a5*cos(q5);
//     T5[1][0]=sin(q5);  T5[1][1]=cos(q5);  T5[1][2]=0; T5[1][3]=a5*sin(q5);
//     T5[2][0]=0;        T5[2][1]=0;        T5[2][2]=1; T5[2][3]=d5;
//     T5[3][0]=0; T5[3][1]=0; T5[3][2]=0; T5[3][3]=1;

//     T6[0][0]=1;  T6[0][1]=0;       T6[0][2]=0;       T6[0][3]=a6;
//     T6[1][0]=0;  T6[1][1]=cos(q6); T6[1][2]=-sin(q6); T6[1][3]=0;
//     T6[2][0]=0;  T6[2][1]=sin(q6); T6[2][2]=cos(q6);  T6[2][3]=0;
//     T6[3][0]=0; T6[3][1]=0; T6[3][2]=0; T6[3][3]=1;

//     // --- Compute total Transformation Matrix T = T1*T2*...*T6 ---
//     float temporary_array[6][4][4] = {0}; // temporary array
//     for(int i=0;i<4;i++) for(int j=0;j<4;j++){
//         temporary_array[0][i][j] = T1[i][j];
//         temporary_array[1][i][j] = T2[i][j];
//         temporary_array[2][i][j] = T3[i][j];
//         temporary_array[3][i][j] = T4[i][j];
//         temporary_array[4][i][j] = T5[i][j];
//         temporary_array[5][i][j] = T6[i][j];
//     }

//     // Initialize T as identity
//     for(int i=0;i<4;i++) for(int j=0;j<4;j++)
//         T[i][j] = (i==j ? 1 : 0);

//     // Multiply T = T1*T2*...*T6 using TMP
//     for(int k=0;k<6;k++){
//         multiplyMatrices4(T, temporary_array[k], TMP);
//         for(int i=0;i<4;i++) for(int j=0;j<4;j++)
//             T[i][j] = TMP[i][j];
//     }

//     //Jacobian calculations Begins
//     // dT1
//     dT1[0][0] = -sin(q1);  dT1[0][1] = 0;       dT1[0][2] =  cos(q1);  dT1[0][3] = 0;
//     dT1[1][0] =  cos(q1);  dT1[1][1] = 0;       dT1[1][2] =  sin(q1);  dT1[1][3] = 0;
//     dT1[2][0] = 0;         dT1[2][1] = 0;       dT1[2][2] = 0;        dT1[2][3] = 0;
//     dT1[3][0] = 0;         dT1[3][1] = 0;       dT1[3][2] = 0;        dT1[3][3] = 0;

//     // dT2
//     dT2[0][0] = -sin(q2);  dT2[0][1] = -cos(q2);  dT2[0][2] = 0;  dT2[0][3] = -a2*sin(q2)-b2*cos(q2);
//     dT2[1][0] =  cos(q2);  dT2[1][1] = -sin(q2);  dT2[1][2] = 0;  dT2[1][3] =  a2*cos(q2)-b2*sin(q2);
//     dT2[2][0] = 0;          dT2[2][1] = 0;        dT2[2][2] = 0;  dT2[2][3] = 0;
//     dT2[3][0] = 0;          dT2[3][1] = 0;        dT2[3][2] = 0;  dT2[3][3] = 0;

//     // dT3
//     dT3[0][0] = -sin(q3);  dT3[0][1] = -cos(q3);  dT3[0][2] = 0;  dT3[0][3] = -a3*sin(q3)-b3*cos(q3);
//     dT3[1][0] =  cos(q3);  dT3[1][1] = -sin(q3);  dT3[1][2] = 0;  dT3[1][3] =  a3*cos(q3)-b3*sin(q3);
//     dT3[2][0] = 0;          dT3[2][1] = 0;        dT3[2][2] = 0;  dT3[2][3] = 0;
//     dT3[3][0] = 0;          dT3[3][1] = 0;        dT3[3][2] = 0;  dT3[3][3] = 0;

//     // dT4
//     dT4[0][0] = -sin(q4);  dT4[0][1] = 0;  dT4[0][2] = -cos(q4);  dT4[0][3] = -a4*sin(q4);
//     dT4[1][0] =  cos(q4);  dT4[1][1] = 0;  dT4[1][2] = -sin(q4);  dT4[1][3] =  a4*cos(q4);
//     dT4[2][0] = 0;         dT4[2][1] = 0;  dT4[2][2] = 0;         dT4[2][3] = 0;
//     dT4[3][0] = 0;         dT4[3][1] = 0;  dT4[3][2] = 0;         dT4[3][3] = 0;

//     // dT5
//     dT5[0][0] = -sin(q5);  dT5[0][1] = -cos(q5);  dT5[0][2] = 0;  dT5[0][3] = -a5*sin(q5);
//     dT5[1][0] =  cos(q5);  dT5[1][1] = -sin(q5);  dT5[1][2] = 0;  dT5[1][3] =  a5*cos(q5);
//     dT5[2][0] = 0;         dT5[2][1] = 0;        dT5[2][2] = 0;  dT5[2][3] = 0;
//     dT5[3][0] = 0;         dT5[3][1] = 0;        dT5[3][2] = 0;  dT5[3][3] = 0;

//     // dT6
//     dT6[0][0] = 0;  dT6[0][1] = 0;         dT6[0][2] = 0;         dT6[0][3] = 0;
//     dT6[1][0] = 0;  dT6[1][1] = -sin(q6);  dT6[1][2] = -cos(q6);  dT6[1][3] = 0;
//     dT6[2][0] = 0;  dT6[2][1] =  cos(q6);  dT6[2][2] = -sin(q6);  dT6[2][3] = 0;
//     dT6[3][0] = 0;  dT6[3][1] = 0;         dT6[3][2] = 0;         dT6[3][3] = 0;

//     //J1 Calculation Begins
//     for(int i=0;i<4;i++) for(int j=0;j<4;j++){
//         temporary_array[0][i][j] = dT1[i][j];
//         temporary_array[1][i][j] = T2[i][j];
//         temporary_array[2][i][j] = T3[i][j];
//         temporary_array[3][i][j] = T4[i][j];
//         temporary_array[4][i][j] = T5[i][j];
//         temporary_array[5][i][j] = T6[i][j];
//     }
//     float J1[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     for(int k=0; k<6; k++){
//         multiplyMatrices4(J1, temporary_array[k], TMP);
        
//         for(int i=0;i<4;i++) for(int j=0;j<4;j++)
//             J1[i][j] = TMP[i][j];  
//     }
//     // J1 Calculation Ends

//     //J2 Calculation Begins
//     for(int i=0;i<4;i++) for(int j=0;j<4;j++){
//         temporary_array[0][i][j] = T1[i][j];
//         temporary_array[1][i][j] = dT2[i][j];
//         temporary_array[2][i][j] = T3[i][j];
//         temporary_array[3][i][j] = T4[i][j];
//         temporary_array[4][i][j] = T5[i][j];
//         temporary_array[5][i][j] = T6[i][j];
//     }
//     float J2[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     for(int k=0; k<6; k++){
//         multiplyMatrices4(J2, temporary_array[k], TMP);
        
//         for(int i=0;i<4;i++) for(int j=0;j<4;j++)
//             J2[i][j] = TMP[i][j];  
//     }
//     // J2 Calculation Ends

//     //J3 Calculation Begins
//     for(int i=0;i<4;i++) for(int j=0;j<4;j++){
//         temporary_array[0][i][j] = T1[i][j];
//         temporary_array[1][i][j] = T2[i][j];
//         temporary_array[2][i][j] = dT3[i][j];
//         temporary_array[3][i][j] = T4[i][j];
//         temporary_array[4][i][j] = T5[i][j];
//         temporary_array[5][i][j] = T6[i][j];
//     }
//     float J3[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     for(int k=0; k<6; k++){
//         multiplyMatrices4(J3, temporary_array[k], TMP);
        
//         for(int i=0;i<4;i++) for(int j=0;j<4;j++)
//             J3[i][j] = TMP[i][j];  
//     }
//     // J3 Calculation Ends

//     //J4 Calculation Begins
//     for(int i=0;i<4;i++) for(int j=0;j<4;j++){
//         temporary_array[0][i][j] = T1[i][j];
//         temporary_array[1][i][j] = T2[i][j];
//         temporary_array[2][i][j] = T3[i][j];
//         temporary_array[3][i][j] = dT4[i][j];
//         temporary_array[4][i][j] = T5[i][j];
//         temporary_array[5][i][j] = T6[i][j];
//     }
//     float J4[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     for(int k=0; k<6; k++){
//         multiplyMatrices4(J4, temporary_array[k], TMP);
        
//         for(int i=0;i<4;i++) for(int j=0;j<4;j++)
//             J4[i][j] = TMP[i][j];  
//     }
//     // J4 Calculation Ends

//     //J5 Calculation Begins
//     for(int i=0;i<4;i++) for(int j=0;j<4;j++){
//         temporary_array[0][i][j] = T1[i][j];
//         temporary_array[1][i][j] = T2[i][j];
//         temporary_array[2][i][j] = T3[i][j];
//         temporary_array[3][i][j] = T4[i][j];
//         temporary_array[4][i][j] = dT5[i][j];
//         temporary_array[5][i][j] = T6[i][j];
//     }
//     float J5[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     for(int k=0; k<6; k++){
//         multiplyMatrices4(J5, temporary_array[k], TMP);
        
//         for(int i=0;i<4;i++) for(int j=0;j<4;j++)
//             J5[i][j] = TMP[i][j];  
//     }
//     // J5 Calculation Ends

//     //J6 Calculation Begins
//     for(int i=0;i<4;i++) for(int j=0;j<4;j++){
//         temporary_array[0][i][j] = T1[i][j];
//         temporary_array[1][i][j] = T2[i][j];
//         temporary_array[2][i][j] = T3[i][j];
//         temporary_array[3][i][j] = T4[i][j];
//         temporary_array[4][i][j] = T5[i][j];
//         temporary_array[5][i][j] = dT6[i][j];
//     }
//     float J6[4][4] = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
//     for(int k=0; k<6; k++){
//         multiplyMatrices4(J6, temporary_array[k], TMP);
        
//         for(int i=0;i<4;i++) for(int j=0;j<4;j++)
//             J6[i][j] = TMP[i][j];  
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

//     //Jacobian calculations Ends
// }