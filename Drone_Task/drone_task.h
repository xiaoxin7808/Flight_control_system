/*
 * @Author: tj
 * @Date: 2026-01-17 01:22:10
 * @LastEditTime: 2026-01-27 22:52:19
 * @FilePath: \MDK-ARMc:\project\drone_2026_1_16\drone\Drone_Task\drone_task.h
 * @Description:
 *
 * Copyright (c) 2026 by ${git_name_email}, All Rights Reserved.
 */
#ifndef __DRONE_TASK
#define __DRONE_TASK

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "Com_Types.h"
#include "Com_filter.h"
#include "Int_Led.h"
#include "Int_motor.h"
#include "Int_Si24r1.h"
#include "string.h"
#include "App_data.h"
#include "App_motor.h"
#include "Int_mpu6050.h"
#include "Com_filter.h"
#include "Com_IMU.h"
#include "Int_vl53l1x.h"

#define HOLD_HIGHT_FLAG 0x01
#define FAULT_FLAG 0x02
#define LIMIT(X, MIN, MAX) ((X < MIN) ? MIN : ((X > MAX) ? MAX : X))

void start_all_tasks(void);

#endif
