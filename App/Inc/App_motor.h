#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#include "Com_Types.h"
#include "Int_mpu6050.h"
#include "Com_filter.h"
#include "Com_PID.h"
#include "Com_IMU.h"

extern single_PID_Handle_t pit_outter_pid;
extern single_PID_Handle_t pit_inner_pid;

extern single_PID_Handle_t rol_outter_pid;
extern single_PID_Handle_t rol_inner_pid;

extern single_PID_Handle_t yaw_outter_pid;
extern single_PID_Handle_t yaw_inner_pid;

extern single_PID_Handle_t height_outter_pid;
extern single_PID_Handle_t accel_x_inner_pid;

void App_motor_getAG_ByFilter(A_G_STRUCT_t *ag_struct);
void App_motor_RanPID(Rcdata_t *rcdata,EulerAngle_Struct *euler, A_G_STRUCT_t *ag_struct);
void App_height_RanPID(uint16_t fix_height, uint16_t current_height);

#endif
