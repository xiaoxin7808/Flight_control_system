/*
 * @Author: tj 2854941213@qq.com
 * @Date: 2026-01-17 01:22:02
 * @LastEditTime: 2026-01-28 18:02:53
 * @LastEditors: tj 2854941213@qq.com
 * @Description:
 * @FilePath: \MDK-ARMc:\project\drone_2026_1_16\drone\Drone_Task\drone_task.c
 * Copyright (c) 2026 by 2854941213@qq.com, All Rights Reserved.
 */

#include "drone_task.h"

/*全局变量区 Start*/
GYRO_t gyro = {0};       // 角速度值
ACCEL_t accel = {0};     // 加速度值
uint16_t height = 0;     // 当前高度
uint16_t fix_height = 0; // 定高目标值
float static_az = 0;     //
/*全局变量区 End*/

// 电源任务
void Power_Task(void *param);
#define POWER_TASK_NAME "Power_Task"
#define POWER_TASK_STACK_SIZE 128 // 512字节
#define POWER_TASK_PRIORITY 4     // 优先级
TaskHandle_t Power_Task_Handler;  // 句柄

// 灯控任务
void Led_Task(void *param);
#define LED_TASK_NAME "Led_Task"
#define LED_TASK_STACK_SIZE 128 // 512字节
#define LED_TASK_PRIORITY 1     // 优先级
TaskHandle_t Led_Task_Handler;  // 句柄

// 飞控任务
void Flight_Control_Task(void *param);
#define FLIGHT_CONTROL_TASK_NAME "Flight_Control_Task"
#define FLIGHT_CONTROL_STACK_SIZE 128     // 512字节
#define FLIGHT_CONTROL_PRIORITY 2         // 优先级
TaskHandle_t Flight_Control_Task_Handler; // 句柄

// 通信任务
void Comm_Task(void *param);
#define COMM_TASK_NAME "Comm_Task"
#define COMM_STACK_SIZE 128     // 512字节
#define COMM_TASK_PRIORITY 3    // 优先级
TaskHandle_t Comm_Task_Handler; // 句柄

void start_all_tasks(void)
{

    // si24r1初始化
    Int_SI24R1_Init(RX_MODE);

    // 电机初始化
    Int_Motor_Init();

    // mpu6050初始化
    Int_mpu6050_init();

    // 激光测距仪初始化
    Int_vl53l1x_init();

    // 电源任务
    xTaskCreate(
        Power_Task,
        POWER_TASK_NAME,
        POWER_TASK_STACK_SIZE,
        NULL,
        POWER_TASK_PRIORITY,
        &Power_Task_Handler);

    // LED任务
    xTaskCreate(
        Led_Task,
        LED_TASK_NAME,
        LED_TASK_STACK_SIZE,
        NULL,
        LED_TASK_PRIORITY,
        &Led_Task_Handler);

    // 飞控任务
    xTaskCreate(
        Flight_Control_Task,
        FLIGHT_CONTROL_TASK_NAME,
        FLIGHT_CONTROL_STACK_SIZE,
        NULL,
        FLIGHT_CONTROL_PRIORITY,
        &Flight_Control_Task_Handler);

    // 创建通信任务
    xTaskCreate(
        Comm_Task,
        COMM_TASK_NAME,
        COMM_STACK_SIZE,
        NULL,
        COMM_TASK_PRIORITY,
        &Comm_Task_Handler);

    // 启动任务调度器
    vTaskStartScheduler();
}

void Power_Task(void *param)
{
    while (1)
    {
        uint32_t ret = ulTaskNotifyTake(pdTRUE, 10 * 1000); // 返回值等于0是超时，大于0是收到了别人的give，会给ret++
        if (ret == 0)
        {
            vTaskDelay(1000);
            // 拉低
            HAL_GPIO_WritePin(IP5305T_KEY_GPIO_Port, IP5305T_KEY_Pin, GPIO_PIN_RESET);
            // 等待50ms
            vTaskDelay(100);
            // 断开
            HAL_GPIO_WritePin(IP5305T_KEY_GPIO_Port, IP5305T_KEY_Pin, GPIO_PIN_SET);
        }
        else if (ret > 0)
        {
            // 拉低
            HAL_GPIO_WritePin(IP5305T_KEY_GPIO_Port, IP5305T_KEY_Pin, GPIO_PIN_RESET);
            // 等待100ms
            HAL_Delay(100);
            // 断开
            HAL_GPIO_WritePin(IP5305T_KEY_GPIO_Port, IP5305T_KEY_Pin, GPIO_PIN_SET);

            HAL_Delay(500);

            // 拉低
            HAL_GPIO_WritePin(IP5305T_KEY_GPIO_Port, IP5305T_KEY_Pin, GPIO_PIN_RESET);
            // 等待100ms
            HAL_Delay(100);
            // 断开
            HAL_GPIO_WritePin(IP5305T_KEY_GPIO_Port, IP5305T_KEY_Pin, GPIO_PIN_SET);
        }
    }
}

void Led_Task(void *param)
{

    while (1)
    {
        static uint32_t LastTickCount = 0;
        static uint8_t led_falg = 0x00;
        // 根据飞控与遥控的连接状态，改变前两个灯的状态
        switch (rc_status)
        {
        case eRc_UNCONNECTED:
            // 关闭前两个灯
            Int_LED_Off(&led_left_top);
            Int_LED_Off(&led_right_top);

            break;
        case eRc_CONNECTED:
            // 常量前两个灯
            Int_LED_On(&led_left_top);
            Int_LED_On(&led_right_top);
            break;
        }

        // 飞机自身状态
        switch (drone_status)
        {
        case eDrone_IDLE:
            // 上锁时关闭后两个灯
            Int_LED_Off(&led_left_bottom);
            Int_LED_Off(&led_right_bottom);
            led_falg &= ~HOLD_HIGHT_FLAG;
            break;
        case eDrone_NORMAL:
            // 正常状态后两个灯常量
            Int_LED_On(&led_left_bottom);
            Int_LED_On(&led_right_bottom);
            led_falg &= ~HOLD_HIGHT_FLAG;
            break;
        case eDrone_HOLD_HIGHT:
            // 两个灯交替闪烁
            if ((xTaskGetTickCount() - LastTickCount) > 500)
            {
                if ((led_falg & HOLD_HIGHT_FLAG) == 0)
                {
                    Int_LED_On(&led_left_bottom);
                    Int_LED_Off(&led_right_bottom);
                    led_falg |= HOLD_HIGHT_FLAG;
                    led_falg |= FAULT_FLAG;
                }
                Int_LED_Toggle(&led_left_bottom);
                Int_LED_Toggle(&led_right_bottom);
                LastTickCount = xTaskGetTickCount();
            }
            break;
        case eDrone_FAULT:
            // 后两个灯快速闪烁
            if ((xTaskGetTickCount() - LastTickCount) > 200)
            {

                if ((led_falg & FAULT_FLAG) != 0)
                {
                    Int_LED_Off(&led_left_bottom);
                    Int_LED_Off(&led_right_bottom);
                    led_falg &= ~FAULT_FLAG;
                    led_falg &= ~HOLD_HIGHT_FLAG;
                }
                Int_LED_Toggle(&led_left_bottom);
                Int_LED_Toggle(&led_right_bottom);
                LastTickCount = xTaskGetTickCount();
            }
            break;
        }
        vTaskDelay(100);
    }
}

void Flight_Control_Task(void *param)
{
    TickType_t last_tick = xTaskGetTickCount();
    while (1)
    {
        App_motor_getAG_ByFilter(&ag_struct);
        Common_IMU_GetEulerAngle(&ag_struct, &eulerAngle, 0.006f);
        Int_vl53l1x_getDistance(&height);

        if (drone_status == eDrone_IDLE)
        {
            motor_Left_Top.speed = 0;
            motor_Left_Bottom.speed = 0;
            motor_Right_Top.speed = 0;
            motor_Right_Bottom.speed = 0;
        }
        else if (drone_status == eDrone_NORMAL)
        {
            App_motor_RanPID(&rcData, &eulerAngle, &ag_struct);
            motor_Left_Top.speed = LIMIT(((LIMIT(rcData.thr, 0, 800)) + pit_inner_pid.out + rol_inner_pid.out + yaw_inner_pid.out), 0, 1000);
            motor_Left_Bottom.speed = LIMIT(((LIMIT(rcData.thr, 0, 800)) - pit_inner_pid.out + rol_inner_pid.out - yaw_inner_pid.out), 0, 1000);
            motor_Right_Top.speed = LIMIT(((LIMIT(rcData.thr, 0, 800)) + pit_inner_pid.out - rol_inner_pid.out - yaw_inner_pid.out), 0, 1000);
            motor_Right_Bottom.speed = LIMIT(((LIMIT(rcData.thr, 0, 800)) - pit_inner_pid.out - rol_inner_pid.out + yaw_inner_pid.out), 0, 1000);
        }
        else if (drone_status == eDrone_HOLD_HIGHT)
        {
            App_motor_RanPID(&rcData, &eulerAngle, &ag_struct);
            App_height_RanPID(fix_height, height);
            motor_Left_Top.speed = LIMIT(((LIMIT(rcData.thr, 0, 800)) + pit_inner_pid.out + rol_inner_pid.out + yaw_inner_pid.out + (LIMIT(accel_x_inner_pid.out, -150, 150))), 0, 1000);
            motor_Left_Bottom.speed = LIMIT(((LIMIT(rcData.thr, 0, 800)) - pit_inner_pid.out + rol_inner_pid.out - yaw_inner_pid.out + (LIMIT(accel_x_inner_pid.out, -150, 150))), 0, 1000);
            motor_Right_Top.speed = LIMIT(((LIMIT(rcData.thr, 0, 800)) + pit_inner_pid.out - rol_inner_pid.out - yaw_inner_pid.out + (LIMIT(accel_x_inner_pid.out, -150, 150))), 0, 1000);
            motor_Right_Bottom.speed = LIMIT(((LIMIT(rcData.thr, 0, 800)) - pit_inner_pid.out - rol_inner_pid.out + yaw_inner_pid.out + (LIMIT(accel_x_inner_pid.out, -150, 150))), 0, 1000);
        }

        if (rcData.thr < 50)
        {

            motor_Left_Top.speed = 0;
            motor_Left_Bottom.speed = 0;
            motor_Right_Top.speed = 0;
            motor_Right_Bottom.speed = 0;
        }
        Int_Motor_UpdateSpeed(&motor_Left_Top);
        Int_Motor_UpdateSpeed(&motor_Right_Top);
        Int_Motor_UpdateSpeed(&motor_Right_Bottom);
        Int_Motor_UpdateSpeed(&motor_Left_Bottom);
        xTaskDelayUntil(&last_tick, 6);
    }
}

void Comm_Task(void *param)
{
    while (1)
    {
        TickType_t xLastWakeTime = xTaskGetTickCount();
        App_data_receive(&rcData);
        // 判断rcdata.off是否等于1，是的话就给电源做一个give 让他去执行关机任务
        if (rcData.off == 1)
        {
            xTaskNotifyGive(Power_Task_Handler);
        }
        App_data_processDroneState(&rcData, &drone_status, &rc_status);
        vTaskDelayUntil(&xLastWakeTime, 6);
    }
}
