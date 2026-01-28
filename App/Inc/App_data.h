/*
 * @Author: tj
 * @Date: 2026-01-19 22:55:18
 * @LastEditTime: 2026-01-22 01:28:37
 * @FilePath: \MDK-ARMc:\project\drone_2026_1_16\drone\App\Inc\App_data.h
 * @Description:
 *
 * Copyright (c) 2026 by ${git_name_email}, All Rights Reserved.
 */
#ifndef APP_DATA_H
#define APP_DATA_H

#include "Int_Si24r1.h"
#include "Com_Types.h"
#include "Com_IMU.h"

// ֡ͷ
#define FH_0 0x14
#define FH_1 0x15
#define FH_2 0x16

void App_data_receive(Rcdata_t *data);
THE_status_e App_data_unlock(Rcdata_t *data);
void App_data_processDroneState(Rcdata_t *data,Drone_status_e *dr_status,Rc_Status_e *rc_status);
#endif


