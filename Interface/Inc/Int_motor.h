#ifndef INT_MOTOR_H
#define INT_MOTOR_H

#include "main.h"
#include "tim.h"

typedef struct
{
    TIM_HandleTypeDef *htim;
    uint32_t Channel;
    uint16_t speed; // 电机速度

} Motor_Handler_t;

extern Motor_Handler_t motor_Left_Top;
extern Motor_Handler_t motor_Right_Top;
extern Motor_Handler_t motor_Right_Bottom;
extern Motor_Handler_t motor_Left_Bottom;

void Int_Motor_Init(void);
void Int_Motor_UpdateSpeed(Motor_Handler_t *motor_handler);

#endif
