#ifndef CALCULATION_FUNCTIONS_H
#define CALCULATION_FUNCTIONS_H

float norm3(float a[3]);

void multiplyMatrices4(float A[4][4], float B[4][4], float C[4][4]);

void cross3(float a[3], float b[3], float result[3]);

void matrixVectorMultiplication(float A[6][6], float B[6], float C[6]);

void multiplyMatrices3(float A[3][3], float B[3][3], float C[3][3]);

bool inverse6(float A[6][6], float invA[6][6]);

void multiplyMatrices(float **m1, int m1_row, int m1_col, 
    float **m2, int m2_row, int m2_col, float **result);

float deg2rad(float deg);

#endif // CALCULATION_FUNCTIONS_H