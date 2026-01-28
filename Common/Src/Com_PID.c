/*
 * @Author: tj
 * @Date: 2026-01-26 11:41:24
 * @LastEditTime: 2026-01-26 15:36:54
 * @FilePath: \MDK-ARMc:\project\drone_2026_1_16\drone\Common\Src\Com_PID.c
 * @Description:
 *
 * Copyright (c) 2026 by ${git_name_email}, All Rights Reserved.
 */
#include "Com_PID.h"

/**
 * @description: pid算法
 * @param {single_PID_Handle_t} *pid_handle 存放pid值的结构体
 * @return {*}
 */
void Com_single_PID(single_PID_Handle_t *pid_handle)
{
    float current_error = pid_handle->target - pid_handle->measure;                            // 误差值等于目标值减去测量值
    float p_part = pid_handle->kp * current_error;                                             // 比例部分等于kp乘误差值
    pid_handle->sum += current_error * pid_handle->dt;                                         // 保存每轮误差
    float i_part = pid_handle->ki * pid_handle->sum;                                           // 积分部分等于ki乘每轮误差之和
    float d_part = pid_handle->kd * (current_error - pid_handle->last_error) / pid_handle->dt; // 微分部分等于kp乘当前误差值减去上次误差的结果，再除时间间隔
    pid_handle->out = p_part + i_part + d_part;                                                // 输出结果等于比例部分加积分部分加微分部分
    pid_handle->last_error = current_error;                                                    // 保存上次误差值
}

/**
 * @description: 串级pid算法
 * @param {single_PID_Handle_t} *outter_pid 存放外环pid值的结构体
 * @param {single_PID_Handle_t} *inner_pid 存放内环pid值的结构体
 * @return {*}
 */
void Com_serial_PID(single_PID_Handle_t *outter_pid, single_PID_Handle_t *inner_pid)
{
    Com_single_PID(outter_pid);          // 先计算出外环pid的out
    inner_pid->target = outter_pid->out; // 将外环pid的out赋值给内环pid的target
    Com_single_PID(inner_pid);           // 再计算内环pid的out
}

