#ifndef INT_VL53L1X_H
#define INT_VL53L1X_H

#include "main.h"
#include "VL53L1X_api.h"

#define XSHUT_HIGT HAL_GPIO_WritePin(X_SHUT_GPIO_Port, X_SHUT_Pin, GPIO_PIN_SET)
#define XSHUT_LOW HAL_GPIO_WritePin(X_SHUT_GPIO_Port, X_SHUT_Pin, GPIO_PIN_RESET)
#define VL53Addr 0x52

void Int_vl53l1x_init(void);

void Int_vl53l1x_getDistance(uint16_t *Distance);

#endif


