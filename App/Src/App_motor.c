/*
 * @Author: tj
 * @Date: 2026-01-25 13:46:51
 * @LastEditTime: 2026-01-28 13:01:38
 * @FilePath: \MDK-ARMc:\project\drone_2026_1_16\drone\App\Src\App_motor.c
 * @Description:
 *
 * Copyright (c) 2026 by ${git_name_email}, All Rights Reserved.
 */
#include "App_motor.h"

int16_t last_gyro_x_out = 0;
int16_t last_gyro_y_out = 0;
int16_t last_gyro_z_out = 0;
extern float static_az;
/**
 * @description: 获取滤波后的角速度和加速度值
 * @param {A_G_STRUCT_t} *ag_struct 存放角速度和加速度值的结构体
 * @return {*}
 */
void App_motor_getAG_ByFilter(A_G_STRUCT_t *ag_struct)
{

    Int_mpu6050_readDataByCalirbration(&ag_struct->accel, &ag_struct->gyro);
    // 对角速度x，y，z进行滤波
    ag_struct->gyro.x = Com_LPF(ag_struct->gyro.x, last_gyro_x_out, 0.85);
    ag_struct->gyro.y = Com_LPF(ag_struct->gyro.y, last_gyro_y_out, 0.85);
    ag_struct->gyro.z = Com_LPF(ag_struct->gyro.z, last_gyro_z_out, 0.85);
    // 保存上次的滤波值
    last_gyro_x_out = ag_struct->gyro.x;
    last_gyro_y_out = ag_struct->gyro.y;
    last_gyro_z_out = ag_struct->gyro.z;
    // 对加速度x，y，z进行滤波（加速度噪声更大
    ag_struct->accel.x = Common_Filter_KalmanFilter(&kfs[0], ag_struct->accel.x);
    ag_struct->accel.y = Common_Filter_KalmanFilter(&kfs[1], ag_struct->accel.y);
    ag_struct->accel.z = Common_Filter_KalmanFilter(&kfs[2], ag_struct->accel.z);
}

single_PID_Handle_t pit_outter_pid = {.kp = 5.0f, .ki = 0.0f, .kd = 0.0f, .dt = 0.006};  // 外环参数
single_PID_Handle_t pit_inner_pid = {.kp = -2.0f, .ki = 0.0f, .kd = -0.1f, .dt = 0.006}; // 内环参数

single_PID_Handle_t rol_outter_pid = {.kp = 5.0f, .ki = 0.0f, .kd = 0.0f, .dt = 0.006}; // dt = 0.006   飞控任务每次的执行时间
single_PID_Handle_t rol_inner_pid = {.kp = 2.0f, .ki = 0.0f, .kd = 0.1f, .dt = 0.006};

single_PID_Handle_t yaw_outter_pid = {.kp = 2.0f, .ki = 0.0f, .kd = 0.0f, .dt = 0.006};
single_PID_Handle_t yaw_inner_pid = {.kp = -4.0f, .ki = 0.0f, .kd = 0.0f, .dt = 0.006};
float yaw_target = 0;
float roll_target = 3;
/**
 * @description: 串行pid算法
 * @param {EulerAngle_Struct} *euler 存放欧拉角的结构体
 * @param {A_G_STRUCT_t} *ag_struct 存放角速度和加速度值的结构体
 * @return {*}
 */
void App_motor_RanPID(Rcdata_t *rcdata, EulerAngle_Struct *euler, A_G_STRUCT_t *ag_struct)
{

    pit_outter_pid.target = (rcdata->pit - 500) * 0.03;                // 将遥杆值限幅到-15到+15并赋值给外环目标值
    rol_outter_pid.target = roll_target + (rcdata->roll - 500) * 0.03; // 将遥杆值限幅到-15到+15并赋值给外环目标值
    yaw_outter_pid.target = yaw_target + (rcdata->yaw - 500) * 0.03;   // 将遥杆值限幅到-15到+15并赋值给外环目标值

    pit_outter_pid.measure = euler->pitch; // 给外环测量值赋值
    rol_outter_pid.measure = euler->roll;  // 给外环测量值赋值
    yaw_outter_pid.measure = euler->yaw;   // 给外环测量值赋值
    if (rcdata->yaw < 450 || rcdata->yaw > 550)
    {
        yaw_target = euler->yaw;
    }
    pit_inner_pid.measure = ag_struct->gyro.y * 4000.0 / 65535; // 将adc采集的值转为正常的角速度值并赋值给内环pid的测量值
    rol_inner_pid.measure = ag_struct->gyro.x * 4000.0 / 65535; // 将adc采集的值转为正常的角速度值并赋值给内环pid的测量值
    yaw_inner_pid.measure = ag_struct->gyro.z * 4000.0 / 65535; // 将adc采集的值转为正常的角速度值并赋值给内环pid的测量值

    Com_serial_PID(&pit_outter_pid, &pit_inner_pid); // 运行串级PID
    Com_serial_PID(&rol_outter_pid, &rol_inner_pid);
    Com_serial_PID(&yaw_outter_pid, &yaw_inner_pid);
}

single_PID_Handle_t height_outter_pid = {.kp = -1.2f, .ki = 0.0f, .kd = -0.085f, .dt = 0.006};
single_PID_Handle_t accel_x_inner_pid = {.kp = -1.2f, .ki = 0.0f, .kd = -0.085f, .dt = 0.006};
uint16_t last_height = 0;
float speed2 = 0;
/**
 * @description: 串行pid算法
 * @param {uint16_t} fix_height 定高高度
 * @param {uint16_t} current_height 当前测量高度
 * @return {*}
 */
void App_height_RanPID(uint16_t fix_height, uint16_t current_height)
{
    height_outter_pid.target = fix_height;      // 将定高高度赋值给外环目标值
    height_outter_pid.measure = current_height; // 将当前高度赋值给外环测量值

    // 算内环方向垂直速度
    float speed1 = (current_height - last_height) / accel_x_inner_pid.dt;
    last_height = current_height;

    // 加速度求积分
    speed2 += (Common_IMU_GetNormAccZ() - static_az) * accel_x_inner_pid.dt;
    accel_x_inner_pid.measure = (speed1 * 0.02 + speed2 * 0.98);
    speed2 = (speed1 * 0.02 + speed2 * 0.98);
    Com_serial_PID(&height_outter_pid, &accel_x_inner_pid);
}
