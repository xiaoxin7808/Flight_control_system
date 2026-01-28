#include "Int_motor.h"

Motor_Handler_t motor_Left_Top = {.htim = &htim3, .Channel = TIM_CHANNEL_1};
Motor_Handler_t motor_Right_Top = {.htim = &htim2, .Channel = TIM_CHANNEL_2};
Motor_Handler_t motor_Right_Bottom = {.htim = &htim1, .Channel = TIM_CHANNEL_3};
Motor_Handler_t motor_Left_Bottom = {.htim = &htim4, .Channel = TIM_CHANNEL_4};

/**
 * @description: 开启PWM生成
 * @return {*}
 */
void Int_Motor_Init(void)
{
    HAL_TIM_PWM_Start(motor_Left_Top.htim, motor_Left_Top.Channel);
    HAL_TIM_PWM_Start(motor_Right_Top.htim, motor_Right_Top.Channel);
    HAL_TIM_PWM_Start(motor_Right_Bottom.htim, motor_Right_Bottom.Channel);
    HAL_TIM_PWM_Start(motor_Left_Bottom.htim, motor_Left_Bottom.Channel);
}

/**
 * @description: 更新电机的转速
 * @param {Motor_Handler_t} *motor_handler 电机的句柄
 * @return {*}
 */
void Int_Motor_UpdateSpeed(Motor_Handler_t *motor_handler)
{
    __HAL_TIM_SET_COMPARE(motor_handler->htim, motor_handler->Channel, motor_handler->speed);
}
