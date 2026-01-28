#ifndef COM_TYPES_H
#define COM_TYPES_H

#include <stdint.h>

// 遥控数据
typedef struct
{
    int16_t thr;         // 油门
    int16_t yaw;         // 偏航
    int16_t pit;         // 俯仰
    int16_t roll;        // 横滚
    uint8_t off;         // 关闭电机
    uint8_t hold_height; // 定高

} Rcdata_t;

extern Rcdata_t rcData;

// 遥控器状态
typedef enum
{
    eRc_UNCONNECTED, // 未连接
    eRc_CONNECTED,   // 已连接
} Rc_Status_e;

// 飞机状态
typedef enum
{
    eDrone_IDLE,       // 上锁
    eDrone_NORMAL,     // 正常
    eDrone_HOLD_HIGHT, // 定高
    eDrone_FAULT,      // 故障
} Drone_status_e;

// 油门状态
typedef enum
{
    eFREE,
    eMAX,
    eLEAVE_MAX,
    eMIN,
    eUNLOCK
} THE_status_e;

// 角速度值结构体
typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;
} GYRO_t;

// 加速度值结构体
typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;
} ACCEL_t;

typedef struct
{
    GYRO_t gyro;
    ACCEL_t accel;
} A_G_STRUCT_t;

/* 飞行器姿态的欧拉角 */
typedef struct
{
    float pitch; /* 俯仰角 */
    float roll;  /* 横滚角 */
    float yaw;   /* 偏航角 */
} EulerAngle_Struct;

extern Rc_Status_e rc_status;          // 遥控器状态
extern Drone_status_e drone_status;    // 飞机状态
extern THE_status_e current_thr_state; // 油门状态
extern A_G_STRUCT_t ag_struct;         // 存放加速度和角速度滤波后的结构体
extern EulerAngle_Struct eulerAngle;   // 存放欧拉角
#endif
