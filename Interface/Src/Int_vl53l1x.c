/*
 * @Author: tj
 * @Date: 2026-01-27 21:00:26
 * @LastEditTime: 2026-01-28 17:30:55
 * @FilePath: \MDK-ARMc:\project\drone_2026_1_16\drone\Interface\Src\Int_vl53l1x.c
 * @Description:
 *
 * Copyright (c) 2026 by ${git_name_email}, All Rights Reserved.
 */
#include "Int_vl53l1x.h"

void Int_vl53l1x_init(void)
{

    uint8_t byteData = 0;
    int8_t status = 0;
    uint16_t wordData = 0;
    uint8_t sensorState = 0;

    // 复位传感器 开始
    XSHUT_LOW;
    HAL_Delay(2);
    XSHUT_HIGT;
    HAL_Delay(2);
    // 复位传感器 结束

    /* Those basic I2C read functions can be used to check your own I2C functions */
    // 自检模块
    status = VL53L1_RdByte(VL53Addr, 0x010F, &byteData);
    printf("VL53L1X Model_ID: %X\n", byteData);
    status = VL53L1_RdByte(VL53Addr, 0x0110, &byteData);
    printf("VL53L1X Module_Type: %X\n", byteData);
    status = VL53L1_RdWord(VL53Addr, 0x010F, &wordData);
    printf("VL53L1X: %X\n", wordData);
    while (sensorState == 0)
    {
        status = VL53L1X_BootState(VL53Addr, &sensorState);
        HAL_Delay(2);
    }
    printf("Chip booted\n");

    /* This function must to be called to initialize the sensor with the default setting  */
    status = VL53L1X_SensorInit(VL53Addr);
    /* Optional functions to be used to change the main ranging parameters according the application requirements to get the best ranging performances */
    status = VL53L1X_SetDistanceMode(VL53Addr, 2);           /* 1=short, 2=long */
    status = VL53L1X_SetTimingBudgetInMs(VL53Addr, 100);     /* in ms possible values [20, 50, 100, 200, 500] */
    status = VL53L1X_SetInterMeasurementInMs(VL53Addr, 100); /* in ms, IM must be > = TB */
    status = VL53L1X_StartRanging(VL53Addr);                 /* This function has to be called to enable the ranging */
}

void Int_vl53l1x_getDistance(uint16_t *Distance)
{
    uint8_t dataReady = 0;
    int8_t status = 0;

    status = VL53L1X_CheckForDataReady(VL53Addr, &dataReady);
    if (dataReady == 1)
    {
        status = VL53L1X_GetDistance(VL53Addr, Distance);
        dataReady = 0;
        status = VL53L1X_ClearInterrupt(VL53Addr); /* clear interrupt has to be called to enable next interrupt*/
    }
}
void vl(void)
{
}