#ifndef COM_PID_H
#define COM_PID_H

//pid值结体
typedef struct
{
    float kp;
    float ki;
    float kd;
    float sum;        // 误差和
    float dt;         // 时间
    float target;     // 目标值
    float measure;    // 测量值
    float last_error; // 上次误差值
    float out;        // 输出结果
} single_PID_Handle_t;

void Com_single_PID(single_PID_Handle_t *pid_handle);
void Com_serial_PID(single_PID_Handle_t *outter_pid, single_PID_Handle_t *inner_pid);

#endif
