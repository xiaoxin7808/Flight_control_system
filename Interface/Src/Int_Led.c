/*
 * @Author: tj
 * @Date: 2026-01-17 05:07:12
 * @LastEditTime: 2026-01-17 18:07:59
 * @FilePath: \MDK-ARMc:\project\drone_2026_1_16\drone\InterFace\Src\Int_Led.c
 * @Description:
 *
 * Copyright (c) 2026 by ${git_name_email}, All Rights Reserved.
 */

#include "Int_Led.h"

LED_Hamdler_t led_left_top = {.GPIOx = LED1_GPIO_Port, .GPIO_Pin = LED1_Pin};
LED_Hamdler_t led_right_top = {.GPIOx = LED2_GPIO_Port, .GPIO_Pin = LED2_Pin};
LED_Hamdler_t led_right_bottom = {.GPIOx = LED3_GPIO_Port, .GPIO_Pin = LED3_Pin};
LED_Hamdler_t led_left_bottom = {.GPIOx = LED4_GPIO_Port, .GPIO_Pin = LED4_Pin};

/**
 * @description: ¿ªµÆ
 * @param {LED_Hamdler_t} *led_handler led¾ä±ú
 * @return {*}
 */
void Int_LED_On(LED_Hamdler_t *led_handler)
{
    HAL_GPIO_WritePin(led_handler->GPIOx, led_handler->GPIO_Pin, GPIO_PIN_RESET);
}

/**
 * @description: ¹ØµÆ
 * @param {LED_Hamdler_t} *led_handler led¾ä±ú
 * @return {*}
 */
void Int_LED_Off(LED_Hamdler_t *led_handler)
{
    HAL_GPIO_WritePin(led_handler->GPIOx, led_handler->GPIO_Pin, GPIO_PIN_SET);
}

/**
 * @description: ·­×ªled×´Ì¬
 * @param {LED_Hamdler_t} *led_handler led¾ä±ú
 * @return {*}
 */
void Int_LED_Toggle(LED_Hamdler_t *led_handler)
{
    HAL_GPIO_TogglePin(led_handler->GPIOx, led_handler->GPIO_Pin);
}
