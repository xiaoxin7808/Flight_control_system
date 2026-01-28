#include "Int_mpu6050.h"

uint8_t mpu6050_raw_data_buff[14] = {0};

/**
 * @description: 通过i2c对mpu6050内的某个寄存器进行写操作
 * @param {uint8_t} regAddr 寄存器地址
 * @param {uint8_t} data 数据缓冲器
 * @return {*}
 */
void Int_mpu6050_writeReg(uint8_t regAddr, uint8_t data)
{
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, (uint16_t)regAddr, I2C_MEMADD_SIZE_8BIT, &data, 1, 2000);
}

/**
 * @description: 通过i2c对mpu6050内的某个寄存器连续读操作
 * @param {uint8_t} regStartAddr 寄存器地址
 * @param {uint8_t} *pbuff 数据缓冲器
 * @param {uint16_t} len 读取数据长度 （字节）
 * @return {*}
 */
void Int_mpu6050_readRegs(uint8_t regStartAddr, uint8_t *pbuff, uint16_t len)
{
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, regStartAddr, I2C_MEMADD_SIZE_8BIT, pbuff, len, 2000);
}

/**
 * @description: mpu6050初始化
 * @return {*}
 */
void Int_mpu6050_init(void)
{
    Int_mpu6050_writeReg(MPU6050_REG_PWR_MGMT_1, 0x80);   // 复位6050里的所有寄存器
    HAL_Delay(150);                                       // 复位后延时一段时间
    Int_mpu6050_writeReg(MPU6050_REG_PWR_MGMT_1, 0x00);   // 退出6050的睡眠模式
    Int_mpu6050_writeReg(MPU6050_REG_GYRO_CONFIG, 0x18);  // 陀螺仪量程设为2000dps
    Int_mpu6050_writeReg(MPU6050_REG_ACCEL_CONFIG, 0x00); // 陀螺仪加速度量程设为+-2g
    Int_mpu6050_writeReg(MPU6050_REG_CONFIG, 0x01);       // mpu6060的硬件滤波（数字低通滤波器）开一档（高档位延迟太高）
    Int_mpu6050_writeReg(MPU6050_REG_SMPRT_DIV, 0x00);    // 采样率保持1khz，不分频
    Int_mpu6050_writeReg(MPU6050_REG_INT_ENABLE, 0x00);   // 关闭所有中断
    Int_mpu6050_writeReg(MPU6050_REG_FIFO_EN, 0x00);      // 关闭所有FIFO的子开关
    Int_mpu6050_writeReg(MPU6050_REG_PWR_MGMT_1, 0x01);   // 选择机械时钟
    Int_mpu6050_writeReg(MPU6050_REG_PWR_MGMT_2, 0x00);   // 6个轴都不需要待机
    Int_mpu6050_calibration();
}


void Int_mpu6050_readDataRaw(ACCEL_t *accel,GYRO_t *gyro)
{
    Int_mpu6050_readRegs(MPU6050_REG_ACCEL_XOUT_H, mpu6050_raw_data_buff, 14);
    //取出缓冲区中的加速度原始值放入结构体中
    accel->x = (mpu6050_raw_data_buff[0] << 8) | mpu6050_raw_data_buff[1];
    accel->y = (mpu6050_raw_data_buff[2] << 8) | mpu6050_raw_data_buff[3];
    accel->z = (mpu6050_raw_data_buff[4] << 8) | mpu6050_raw_data_buff[5];
    //取出缓冲区中的角速度原始值放入结构体中
    gyro->x = (mpu6050_raw_data_buff[8] << 8) | mpu6050_raw_data_buff[9];
    gyro->y = (mpu6050_raw_data_buff[10] << 8) | mpu6050_raw_data_buff[11];
    gyro->z = (mpu6050_raw_data_buff[12] << 8) | mpu6050_raw_data_buff[13];
    
    
}

int16_t gyro_x_avg = 0;
int16_t gyro_y_avg = 0;
int16_t gyro_z_avg = 0;
int16_t accel_x_avg = 0;
int16_t accel_y_avg = 0;
int16_t accel_z_avg = 0;
/**
 * @description: 对mpu6050进行校准
 * @return {*}
 */
void Int_mpu6050_calibration(void)
{
    //先判断是否稳定（以角速度为标准，判断是否稳定）
    //当前的角速度减去上次的角速度 小于50 就让计数器++一次，计数器等于400就稳定了
    GYRO_t current_gyro = {0};  //角速度值
    ACCEL_t current_accel = {0};  //加速度值
    GYRO_t last_gyro = {0};
    uint16_t count = 0;
    int32_t gyro_x_sum = 0;
    int32_t gyro_y_sum = 0;
    int32_t gyro_z_sum = 0;
    int32_t accel_x_sum = 0;
    int32_t accel_y_sum = 0;
    int32_t accel_z_sum = 0;
    while (1)
    {
        Int_mpu6050_readDataRaw(&current_accel, &current_gyro);
        if((abs(current_gyro.x - last_gyro.x) < 50) && (abs(current_gyro.y - last_gyro.y) < 50) && (abs(current_gyro.z - last_gyro.z) < 50))
        {
            count++;
            gyro_x_sum += current_gyro.x;
            gyro_y_sum += current_gyro.y;
            gyro_z_sum += current_gyro.z;
            accel_x_sum += current_accel.x;
            accel_y_sum += current_accel.y;
            accel_z_sum += current_accel.z;
        }
        else
        {
            count = 0;
            gyro_x_sum += 0;
            gyro_y_sum += 0;
            gyro_z_sum += 0;
            accel_x_sum += 0;
            accel_y_sum += 0;
            accel_z_sum += 0;
        }
        last_gyro = current_gyro;
        if(count == 400)
        {
            gyro_x_avg = gyro_x_sum / 400;
            gyro_y_avg = gyro_y_sum / 400;
            gyro_z_avg = gyro_z_sum / 400;
            accel_x_avg = accel_x_sum / 400;
            accel_y_avg = accel_y_sum / 400;
            accel_z_avg = accel_z_sum / 400;
            break;
        }
        HAL_Delay(1);
    }
}

/**
 * @description: 获取mpu6050校准后的值
 * @param {ACCEL_t} *accel
 * @param {GYRO_t} *gyro
 * @return {*}
 */
void Int_mpu6050_readDataByCalirbration(ACCEL_t *accel,GYRO_t *gyro)
{
    Int_mpu6050_readDataRaw(accel, gyro);
    //用最新的原始数据减去平均值
    accel->x -= accel_x_avg;
    accel->y -= accel_y_avg;
    accel->z -= accel_z_avg;
    accel->z += 16384;
    gyro->x -= gyro_x_avg;
    gyro->y -= gyro_y_avg;
    gyro->z -= gyro_z_avg;
}

