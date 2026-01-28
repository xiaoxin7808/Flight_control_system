/*
 * @Author: tj
 * @Date: 2026-01-19 23:04:17
 * @LastEditTime: 2026-01-25 13:49:33
 * @FilePath: \MDK-ARMc:\project\drone_2026_1_16\drone\Common\Src\Com_Types.c
 * @Description:
 *
 * Copyright (c) 2026 by ${git_name_email}, All Rights Reserved.
 */
#include "Com_Types.h"

/*公共数据start*/

Rcdata_t rcData = {0};                     // 接收的遥控数据
Rc_Status_e rc_status = eRc_UNCONNECTED;   // 遥控器状态
Drone_status_e drone_status = eDrone_IDLE; // 飞机状态
THE_status_e current_thr_state = eFREE;    // 油门状态
A_G_STRUCT_t ag_struct = {{0}, {0}};       // 存放加速度和角速度滤波后的结构体
EulerAngle_Struct eulerAngle;              // 存放欧拉角的结构体

/*公共数据end*/
