#include "Int_Si24r1.h"

uint8_t TX_ADDRESS[TX_ADR_WIDTH] = {0x0A, 0x01, 0x07, 0x0E, 0x01}; // 主机地址
uint8_t rx_buffer[32] = {0};                                         // 数据发送缓冲区

/**
 * @description: SI24R1初始化
 * @param {uint8_t} mode 选择发送或接收模式
 * @return {*}
 */
void Int_SI24R1_Init(uint8_t mode)
{
    while (1)
    {
        // 检查si24r1是否已经启动
        Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_CH, CH);
        uint8_t ret = Int_SI24R1_Read_Reg(RF_CH);
        if (ret == CH)
        {
            break;
        }
    }
    switch (mode)
    {
    case 0:
        HAL_Delay(200);
        Int_SI24R1_RX_Mode();
        uint8_t status1 = Int_SI24R1_Read_Reg(STATUS);  //1110
        uint8_t fifo = Int_SI24R1_Read_Reg(FIFO_STATUS);//10001 
        break;
    case 1:
        Int_SI24R1_TX_Mode();
        break;
    }
}

/**
 * @description: 双方交换数据。给对方发一个数据，同时对方也给你发一个
 * @param {uint8_t} data 要发给硬件的数据
 * @return {*}
 */
static uint8_t SPI_ReadWriteByte(uint8_t data)
{
    uint8_t rx_data;
    HAL_SPI_TransmitReceive(&hspi1, &data, &rx_data, 1, 100);
    return rx_data; // 对方发给你的数据
}

/**
 * @description: 写寄存器（单字节）
 * @param {uint8_t} reg 寄存器映射地址
 * @param {uint8_t} value 寄存器的值
 * @return {*}  寄存器状态值
 */
uint8_t Int_SI24R1_Write_Reg(uint8_t reg, uint8_t value)
{
    SPI_NSS_LOW;
    uint8_t status = SPI_ReadWriteByte(reg);
    SPI_ReadWriteByte(value);
    SPI_NSS_HIGH;
    return status;
}

/**
 * @description: 写寄存器（多字节）
 * @param {uint8_t} reg 寄存器映射地址
 * @param {uint8_t} *pBuf 写数据首地址
 * @param {uint8_t} len 写数据字节数
 * @return {*}  寄存器状态值
 */
uint8_t Int_SI24R1_Write_Buf(uint8_t reg, const uint8_t *pBuf, uint8_t len)
{
    SPI_NSS_LOW;
    uint8_t status = SPI_ReadWriteByte(reg);
    for (uint8_t i = 0; i < len; i++)
    {
        SPI_ReadWriteByte(pBuf[i]);
    }
    SPI_NSS_HIGH;
    return status;
}

/********************************************************
函数功能：读寄存器的值（单字节）
入口参数：reg:寄存器映射地址（格式：WRITE_REG｜reg）
返回  值：寄存器存放的值
*********************************************************/
uint8_t Int_SI24R1_Read_Reg(uint8_t reg)
{
    SPI_NSS_LOW;
    SPI_ReadWriteByte(reg);
    uint8_t status = SPI_ReadWriteByte(0);
    SPI_NSS_HIGH;
    return status;
}

/********************************************************
函数功能：读取寄存器的值（多字节）
入口参数：reg:寄存器映射地址（READ_REG｜reg）
        pBuf:接收缓冲区的首地址
        len:读取字节数
返回  值：状态寄存器的值
*********************************************************/
uint8_t Int_SI24R1_Read_Buf(uint8_t reg, uint8_t *pBuf, uint8_t len)
{
    SPI_NSS_LOW;
    uint8_t status = SPI_ReadWriteByte(reg);
    for (uint8_t i = 0; i < len; i++)
    {
        pBuf[i] = SPI_ReadWriteByte(0); // 读取数据，低字节在前
    }
    SPI_NSS_HIGH;
    return status;
}

void Int_SI24R1_RX_Mode(void)
{
    SPI_EN_LOW;
    Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + RX_ADDR_P0, TX_ADDRESS, TX_ADR_WIDTH); // 接收设备接收通道0使用和发送设备相同的发送地址
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_AA, 0x01);                          // 使能接收通道0自动应答
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_RXADDR, 0x01);                      // 使能接收通道0
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_CH, CH);                            // 选择信道
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RX_PW_P0, TX_PLOAD_WIDTH);             // 接收通道0选择和发送通道相同有效数据宽度
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_SETUP, 0x0f);                       // 数据传输率2Mbps，发射功率7dBm
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + CONFIG, 0x0f);                         // CRC使能，16位CRC校验，上电，接收模式
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + STATUS, 0xff);                         // 清除所有的中断标志位
    Int_SI24R1_Write_Reg(FLUSH_RX, 0xff);                                          // 清除RX FIFO寄存器
    SPI_EN_HIGH;                                                            // 拉高CE启动接收设备
}

/********************************************************
函数功能：SI24R1发送模式初始化
入口参数：无
返回  值：无
*********************************************************/
void Int_SI24R1_TX_Mode(void)
{
    SPI_EN_LOW;
    Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + TX_ADDR, TX_ADDRESS, TX_ADR_WIDTH);    // 写入发送地址
    Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + RX_ADDR_P0, TX_ADDRESS, TX_ADR_WIDTH); // 为了应答接收设备，接收通道0地址和发送地址相同
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_AA, 0x01);                          // 使能接收通道0自动应答
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_RXADDR, 0x01);                      // 使能接收通道0
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + SETUP_RETR, 0x0a);                     // 自动重发延时等待250us+86us，自动重发10次
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_CH, CH);                            // 选择射频信道
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_SETUP, 0x0f);                       // 数据传输率2Mbps，发射功率7dBm
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + CONFIG, 0x0e);                         // CRC使能，16位CRC校验，上电
}

/********************************************************
函数功能：读取接收数据
入口参数：rxbuf:接收数据存放首地址
返回  值：0:接收到数据
        1:没有接收到数据
*********************************************************/
uint8_t Int_SI24R1_RxPacket(uint8_t *rxbuf)
{

    uint8_t state = Int_SI24R1_Read_Reg(STATUS);     // 读取状态寄存器的值
    Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + STATUS, state); // 清除RX_DR中断标志

    if (state & RX_DR) // 接收到数据
    {
        
        Int_SI24R1_Read_Buf(RD_RX_PLOAD, rxbuf, TX_PLOAD_WIDTH); // 读取数据
        Int_SI24R1_Write_Reg(FLUSH_RX, 0xff);                    // 清除RX FIFO寄存器
        return 0;
    }
    return 1; // 没收到任何数据
}

/********************************************************
函数功能：发送一个数据包
入口参数：txbuf:要发送的数据
返回  值：0x10:达到最大重发次数，发送失败
        0x20:发送成功
        0xff:发送失败
*********************************************************/
uint8_t Int_SI24R1_TxPacket(uint8_t *txbuf)
{
    uint8_t state;
    SPI_EN_LOW;                                               // CE拉低，使能SI24R1配置
    Int_SI24R1_Write_Buf(WR_TX_PLOAD, txbuf, TX_PLOAD_WIDTH); // 写数据到TX FIFO,32个字节
    SPI_EN_HIGH;                                              // CE置高，使能发送

    while (1)
    {
        state = Int_SI24R1_Read_Reg(STATUS);             // 读取状态寄存器的值
        Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + STATUS, state); // 清除TX_DS或MAX_RT中断标志
        if (state & MAX_RT)
        {
            // 达到最大重发次数
            Int_SI24R1_Write_Reg(FLUSH_TX, 0xff); // 清除TX FIFO寄存器
            return MAX_RT;
        }
        if (state & TX_DS)
        {
            // 发送完成
            return TX_DS;
        }
        return 0XFF; // 发送失败
    }
}
