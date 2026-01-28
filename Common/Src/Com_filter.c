/*
 * @Author: tj
 * @Date: 2026-01-25 12:33:27
 * @LastEditTime: 2026-01-25 16:26:39
 * @FilePath: \MDK-ARMc:\project\drone_2026_1_16\drone\Common\Src\Com_filter.c
 * @Description:
 *
 * Copyright (c) 2026 by ${git_name_email}, All Rights Reserved.
 */
#include "Com_filter.h"

/**
 * @description: 一阶低通滤波
 * @param {int16_t} cuurrent_measure 原始测量数据
 * @param {int16_t} last_output 上一次滤波器的输出
 * @param {float} alpha 系数
 * @return {*} 一阶低通滤波后的值
 */
int16_t Com_LPF(int16_t cuurrent_measure, int16_t last_output, float alpha)
{
    return (int16_t)(alpha * last_output + (1 - alpha) * cuurrent_measure);
}



/* 卡尔曼滤波参数 */
KalmanFilter_Struct kfs[3] = {
    {0.02, 0, 0, 0, 0.001, 0.543},
    {0.02, 0, 0, 0, 0.001, 0.543},
    {0.02, 0, 0, 0, 0.001, 0.543}};

/**
 * @description: 卡尔曼滤波函数
 * @param {KalmanFilter_Struct} *kf 卡尔曼滤波参数
 * @param {int16_t} input 需要滤波的数值
 * @return {*} 滤波后的值
 */
int16_t Common_Filter_KalmanFilter(KalmanFilter_Struct *kf, int16_t input)
{
    kf->Now_P = kf->LastP + kf->Q;
    kf->Kg = kf->Now_P / (kf->Now_P + kf->R);
    kf->out = kf->out + kf->Kg * (input - kf->out);
    kf->LastP = (1 - kf->Kg) * kf->Now_P;
    return kf->out;
}
