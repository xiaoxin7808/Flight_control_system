#ifndef COM_IMU_H
#define COM_IMU_H

#include "Com_Types.h"
#include "math.h"

/* 表示四元数的结构体 */
typedef struct
{
    float q0;
    float q1;
    float q2;
    float q3;
} Quaternion_Struct;

extern float RtA;
extern float Gyro_G;
extern float Gyro_Gr;

void Common_IMU_GetEulerAngle(A_G_STRUCT_t *gyroAccel, EulerAngle_Struct *eulerAngle, float dt);
float Common_IMU_GetNormAccZ(void);

#endif


