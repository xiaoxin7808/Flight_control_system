/*
 * @Author: tj 2854941213@qq.com
 * @Date: 2026-01-19 22:55:41
 * @LastEditTime: 2026-01-28 18:27:37
 * @LastEditors: xiaoxon7808 2854941213@qq.com
 * @Description:
 * @FilePath: \MDK-ARMc:\project\drone_2026_1_16\drone\App\Src\App_data.c
 * Copyright (c) 2026 by 2854941213@qq.com, All Rights Reserved.
 */

#include "App_data.h"

uint8_t flag = 0;
uint8_t flag2 = 0;

/**
 * @description: 接收遥控数据并判断帧头和校验位是否正确
 * @param {Rcdata_t} *data 存放遥控数据的结构体
 * @return {*}
 */
void App_data_receive(Rcdata_t *data)
{
    uint8_t ret = Int_SI24R1_RxPacket(rx_buffer);
    if (ret == 0)
    {
        if (flag == 0)
        {
            rc_status = eRc_CONNECTED;
            flag = 1;
        }
        flag2 = 0;
        uint32_t check_sum = 0;
        for (uint8_t i = 0; i < 13; i++)
        {
            check_sum += rx_buffer[i];
        }
        check_sum = check_sum >> 24;
        if (rx_buffer[0] == FH_0 && rx_buffer[1] == FH_1 && rx_buffer[2] == FH_2 && rx_buffer[13] == check_sum)
        {
            data->thr = (rx_buffer[3] << 8) | rx_buffer[4];
            data->pit = (rx_buffer[5] << 8) | rx_buffer[6];
            data->roll = (rx_buffer[7] << 8) | rx_buffer[8];
            data->yaw = (rx_buffer[9] << 8) | rx_buffer[10];
            data->off = rx_buffer[11];
            data->hold_height = rx_buffer[12];
        }
    }
    if ((flag2++) >= 10)
    {
        rc_status = eRc_UNCONNECTED;
        flag = 0;
        flag2 = 0;
    }
}

uint32_t enter_max_tick = 0;
uint32_t enter_min_tick = 0;
/**
 * @description: 飞机解锁操作，判断油门状态
 * @param {Rcdata_t} *data 存放遥控数据的结构体
 * @return {*} 返回油门状态
 */

THE_status_e App_data_unlock(Rcdata_t *data)
{
    switch (current_thr_state)
    {
    case eFREE:
        if (data->thr > 900)
        {
            current_thr_state = eMAX;
            enter_max_tick = xTaskGetTickCount();
        }
        break;
    case eMAX:
        if (data->thr < 900)
        {
            if ((xTaskGetTickCount() - enter_max_tick) >= 1500)
            {
                current_thr_state = eLEAVE_MAX;
            }
            else
            {
                current_thr_state = eFREE;
            }
        }
        break;
    case eLEAVE_MAX:
        if (data->thr <= 100)
        {
            current_thr_state = eMIN;
            enter_min_tick = xTaskGetTickCount();
        }
        break;
    case eMIN:
        if (data->thr > 100)
        {
            if ((xTaskGetTickCount() - enter_min_tick) < 1500)
            {
                current_thr_state = eFREE;
            }
        }
        else
        {
            if ((xTaskGetTickCount() - enter_min_tick) >= 1500)
            {
                current_thr_state = eUNLOCK;
            }
        }
        break;
    case eUNLOCK:
        break;
    }
    return current_thr_state;
}

extern uint16_t height;
extern uint16_t fix_height; // 定高目标值
extern float static_az;

/**
 * @description: 飞机状态切换
 * @param {Rcdata_t} *data 存放遥控数据的结构体
 * @param {Drone_status_e} *dr_status 定义飞机状态的枚举
 * @param {Rc_Status_e} *rc_status 飞机与遥控连接状态的枚举
 * @return {*}
 */
void App_data_processDroneState(Rcdata_t *data, Drone_status_e *dr_status, Rc_Status_e *rc_status)
{
    switch (*dr_status)
    {
    case eDrone_IDLE:
        if (App_data_unlock(data) == eUNLOCK)
        {
            *dr_status = eDrone_NORMAL;
            static_az = Common_IMU_GetNormAccZ();
        }
        break;
    case eDrone_NORMAL:
        if (*rc_status == eRc_UNCONNECTED)
        {
            *dr_status = eDrone_FAULT;
        }

        else
        {
            if (data->hold_height == 1)
            {
                *dr_status = eDrone_HOLD_HIGHT;
                fix_height = height; // 定高目标值
            }
        }
        break;
    case eDrone_HOLD_HIGHT:
        if (*rc_status == eRc_UNCONNECTED)
        {
            *dr_status = eDrone_FAULT;
        }
        else
        {
            if (data->hold_height == 0)
            {
                *dr_status = eDrone_NORMAL;
            }
        }
        break;
    case eDrone_FAULT:
        if (*rc_status == eRc_CONNECTED)
        {
            *dr_status = eDrone_NORMAL;
        }
        break;
    }
}
