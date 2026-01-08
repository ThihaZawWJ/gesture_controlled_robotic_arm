#include "dh_parameters.h"
#include "math.h"


float deg2rad(float deg){
    return deg*M_PI/180;
}

float norm3(float a[3])
{
  float sum = 0.0;
  for(int i = 0; i < 3; i++)
  {
    sum += a[i] * a[i];
  }
  return sqrt(sum);
}

bool inverse6(float A[6][6], float invA[6][6]) {
  float aug[6][12];

  // Build augmented matrix [A | I]
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 6; j++) {
      aug[i][j] = A[i][j];
      aug[i][j + 6] = (i == j) ? 1 : 0;
    }
  }

  // Gauss-Jordan with partial pivoting
  for (int i = 0; i < 6; i++) {

    // ---- 1. Find best pivot row ----
    int pivotRow = i;
    float maxVal = fabs(aug[i][i]);
    for (int r = i + 1; r < 6; r++) {
      if (fabs(aug[r][i]) > maxVal) {
        maxVal = fabs(aug[r][i]);
        pivotRow = r;
      }
    }

    // Matrix is singular
    if (maxVal < 1e-8) return false;

    // ---- 2. Swap rows if needed ----
    if (pivotRow != i) {
      for (int j = 0; j < 12; j++) {
        float temp = aug[i][j];
        aug[i][j] = aug[pivotRow][j];
        aug[pivotRow][j] = temp;
      }
    }

    // ---- 3. Normalize pivot row ----
    float pivot = aug[i][i];
    for (int j = 0; j < 12; j++)
      aug[i][j] /= pivot;

    // ---- 4. Eliminate column entries ----
    for (int r = 0; r < 6; r++) {
      if (r != i) {
        float factor = aug[r][i];
        for (int j = 0; j < 12; j++) {
          aug[r][j] -= factor * aug[i][j];
        }
      }
    }
  }

  // Extract inverse
  for (int i = 0; i < 6; i++)
    for (int j = 0; j < 6; j++)
      invA[i][j] = aug[i][j + 6];

  return true;
}

void cross3(float a[3], float b[3], float result[3]) {
  result[0] = a[1]*b[2] - a[2]*b[1];
  result[1] = a[2]*b[0] - a[0]*b[2];
  result[2] = a[0]*b[1] - a[1]*b[0];
}

void matrixVectorMultiplication(float A[6][6], float B[6], float C[6]) {

  for (int i = 0; i < 6; i++) {
    C[i] = 0;
    for (int j = 0; j < 6; j++) {
      C[i] += A[i][j] * B[j];
    }
  }
}

void multiplyMatrices3(float A[3][3], float B[3][3], float C[3][3]) {

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      C[i][j] = 0;
    }
  }

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      for (int k = 0; k < 3; k++) {
        C[i][j] += A[i][k] * B[k][j];
      }
    }
  }
}

void multiplyMatrices4(float A[4][4], float B[4][4], float C[4][4]) {

  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      C[i][j] = 0;
    }
  }

  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      for (int k = 0; k < 4; k++) {
        C[i][j] += A[i][k] * B[k][j];
      }
    }
  }
}