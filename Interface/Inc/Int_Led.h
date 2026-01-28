/*
 * @Author: tj
 * @Date: 2026-01-17 05:06:34
 * @LastEditTime: 2026-01-17 05:56:36
 * @FilePath: \MDK-ARMc:\project\drone_2026_1_16\drone\InterFace\Inc\Int_Led.h
 * @Description:
 *
 * Copyright (c) 2026 by ${git_name_email}, All Rights Reserved.
 */
#ifndef __INT_LED_H
#define __INT_LED_H

#include "main.h"

typedef struct
{
    GPIO_TypeDef *GPIOx;
    uint16_t GPIO_Pin;
} LED_Hamdler_t;

extern LED_Hamdler_t led_left_top;
extern LED_Hamdler_t led_right_top;
extern LED_Hamdler_t led_right_bottom;
extern LED_Hamdler_t led_left_bottom;

void Int_LED_On(LED_Hamdler_t *led_handler);
void Int_LED_Off(LED_Hamdler_t *led_handler);
void Int_LED_Toggle(LED_Hamdler_t *led_handler);

#endif
