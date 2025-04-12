#include "unitree_a1.h"
#include "bsp_usart.h"
#include "arm_math.h"


/**
  * @brief  修改电机参数
  * @param  修改对象结构体指针
  */
void ModifyData(MOTOR_send* motor_s,uint8_t ID,uint8_t MODE,float Torque, float W, float POS, float KP, float KW)
{
    motor_s->id=ID;
		motor_s->mode=MODE;
		motor_s->T = Torque;
		motor_s->W = W * 9.1f; //减速比
		motor_s->Pos = POS* 9.1f; //减速比;
		motor_s->K_P = KP;
    motor_s->K_W = KW;
    motor_s->motor_send_data.head.start[0] = 0xFE;
    motor_s->motor_send_data.head.start[1] = 0xEE;
    motor_s->motor_send_data.head.motorID = motor_s->id;
    motor_s->motor_send_data.head.reserved = 0x00;
    motor_s->motor_send_data.Mdata.mode = motor_s->mode;
    motor_s->motor_send_data.Mdata.ModifyBit = 0xFF;
    motor_s->motor_send_data.Mdata.ReadBit = 0x00;
    motor_s->motor_send_data.Mdata.reserved = 0x00;
    motor_s->motor_send_data.Mdata.Modify = 0;
    motor_s->motor_send_data.Mdata.T = motor_s->T * 256;
    motor_s->motor_send_data.Mdata.W = motor_s->W * 128;
    motor_s->motor_send_data.Mdata.Pos = (int)((motor_s->Pos / 6.2832f) * 16384.0f);
    motor_s->motor_send_data.Mdata.K_P = (int16_t)(motor_s->K_P * 2048);

    motor_s->motor_send_data.Mdata.K_W = (int16_t)(motor_s->K_W * 1024);

    motor_s->motor_send_data.Mdata.LowHzMotorCmdIndex = 0;
    motor_s->motor_send_data.Mdata.LowHzMotorCmdByte = 0;
    motor_s->motor_send_data.CRCdata = crc32_core((uint32_t*)(&(motor_s->motor_send_data)), 7);
}


/**
  * @brief  发送电机控制命令
  * @param  发送对象结构体指针
  */
void UnitreeSend(MOTOR_send* motor_left, MOTOR_send* motor_right)
{
    HAL_UART_Transmit_DMA(&huart1, (uint8_t*) & (motor_left->motor_send_data), 34);
    HAL_UART_Transmit_DMA(&huart6, (uint8_t*) & (motor_right->motor_send_data), 34);
}


/**
  * @brief  解包电机返回数据
  * @param  接收对象结构体指针，接收数据包
  */
void ExtractData(MOTOR_recv* motor_r, ServoComdDataV3* data_rx)
{
    if(data_rx->head.motorID == 0)motor_r = motor_r + 0;

    if(data_rx->head.motorID == 1)motor_r = motor_r + 1;

    if(data_rx->head.motorID == 2)motor_r = motor_r + 2;

    motor_r->motor_id = data_rx->head.motorID;
    motor_r->mode = data_rx->Mdata.mode;
    motor_r->Temp = data_rx->Mdata.Temp;
    motor_r->MError = data_rx->Mdata.MError;
    motor_r->T = ((float)data_rx->Mdata.T) / 256 * 9.1f;
    motor_r->W = ((float)data_rx->Mdata.W) / 128 / 9.1f;
    motor_r->LW = data_rx->Mdata.LW / 9.1f;
//		motor_r->LW = (float)(data_rx->Mdata.LW>>31);

    motor_r->Acc = ((float)data_rx->Mdata.Acc) / 128 / 9.1f;
    motor_r->Pos = 6.2832f * ((float)data_rx->Mdata.Pos) / 16384 / 9.1f;

//    motor_r->gyro[0] = ((float)data_rx->Mdata.gyro[0]) * 0.00107993176f;
//    motor_r->gyro[1] = ((float)data_rx->Mdata.gyro[1]) * 0.00107993176f;
//    motor_r->gyro[2] = ((float)data_rx->Mdata.gyro[2]) * 0.00107993176f;

//    motor_r->acc[0] = ((float)data_rx->Mdata.acc[0]) * 0.0023911132f;
//    motor_r->acc[1] = ((float)data_rx->Mdata.acc[1]) * 0.0023911132f;
//    motor_r->acc[2] = ((float)data_rx->Mdata.acc[2]) * 0.0023911132f;
}


/**
  * @brief  校验数据并复制接收数据到数据包
  * @param  串口接收数据指针
  */
void data_rx_copy(ServoComdDataV3*motor_data_rx, uint8_t* data)
{
    uint32_t CRC_data = *((uint32_t*)(data + 74));

    if(CRC_data == crc32_core((uint32_t*)data, 18))
    {
        memcpy(motor_data_rx, data, Unitree_RX_BUF_NUM);
    }
}


/**
  * @brief  CRC校验
  */
uint32_t crc32_core(uint32_t* ptr, uint32_t len)
{
    uint32_t xbit = 0;
    uint32_t data = 0;
    uint32_t CRC32 = 0xFFFFFFFF;
    const uint32_t dwPolynomial = 0x04c11db7;

    for (uint32_t i = 0; i < len; i++)
    {
        xbit = (uint32_t)1 << 31;
        data = ptr[i];

        for (uint32_t bits = 0; bits < 32; bits++)
        {
            if (CRC32 & 0x80000000)
            {
                CRC32 <<= 1;
                CRC32 ^= dwPolynomial;
            }
            else
                CRC32 <<= 1;

            if (data & xbit)
                CRC32 ^= dwPolynomial;

            xbit >>= 1;
        }
    }

    return CRC32;
}


/**
  * @brief  电机串口初始化
  */
void Unitree_Usart6_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    //使能DMA串口接收
    SET_BIT(huart6.Instance->CR3, USART_CR3_DMAR);
    //使能空闲中断
    __HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_usart6_rx);

    while(hdma_usart6_rx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart6_rx);
    }

    hdma_usart6_rx.Instance->PAR = (uint32_t) & (USART6->DR);
    //内存缓冲区1
    hdma_usart6_rx.Instance->M0AR = (uint32_t)(rx1_buf);
    //内存缓冲区2
    hdma_usart6_rx.Instance->M1AR = (uint32_t)(rx2_buf);
    //数据长度
    hdma_usart6_rx.Instance->NDTR = 2 * dma_buf_num;
    //使能双缓冲区
    SET_BIT(hdma_usart6_rx.Instance->CR, DMA_SxCR_DBM);
    //使能DMA
    __HAL_DMA_ENABLE(&hdma_usart6_rx);
}

/**
  * @brief  电机串口初始化
  */
void Unitree_Usart1_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    //使能DMA串口接收
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);
    //使能空闲中断
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_usart1_rx);

    while(hdma_usart1_rx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart1_rx);
    }

    hdma_usart1_rx.Instance->PAR = (uint32_t) & (USART1->DR);
    //内存缓冲区1
    hdma_usart1_rx.Instance->M0AR = (uint32_t)(rx1_buf);
    //内存缓冲区2
    hdma_usart1_rx.Instance->M1AR = (uint32_t)(rx2_buf);
    //数据长度
    hdma_usart1_rx.Instance->NDTR = 2 * dma_buf_num;
    //使能双缓冲区
    SET_BIT(hdma_usart1_rx.Instance->CR, DMA_SxCR_DBM);
    //使能DMA
    __HAL_DMA_ENABLE(&hdma_usart1_rx);
}

/**
  * @brief  中断处理
  */
void USART6_IRQHandler_1(void)
{
    if(huart6.Instance->SR & UART_FLAG_RXNE)//接收到数据
    {
        __HAL_UART_CLEAR_PEFLAG(&huart6);
    }
    else if(USART6->SR & UART_FLAG_IDLE)
    {
        static uint16_t this_time_rx_len = 0;

        __HAL_UART_CLEAR_PEFLAG(&huart6);

        if ((hdma_usart6_rx.Instance->CR & DMA_SxCR_CT) == RESET)
        {
            //失效DMA
            __HAL_DMA_DISABLE(&hdma_usart6_rx);
            //获取接收数据长度,长度 = 设定长度 - 剩余长度
            this_time_rx_len = 2 * Unitree_RX_BUF_NUM - hdma_usart6_rx.Instance->NDTR;
            //重新设定数据长度
            hdma_usart6_rx.Instance->NDTR = 2 * Unitree_RX_BUF_NUM;
            //设定缓冲区1
            hdma_usart6_rx.Instance->CR |= DMA_SxCR_CT;
            //使能DMA
            __HAL_DMA_ENABLE(&hdma_usart6_rx);

            if(this_time_rx_len == Unitree_RX_BUF_NUM)
            {
                data_rx_copy(&motor_data_rx6, Unitree_rx6_buf[0]);
            }
        }
        else
        {
            //失效DMA
            __HAL_DMA_DISABLE(&hdma_usart6_rx);
            //获取接收数据长度,长度 = 设定长度 - 剩余长度
            this_time_rx_len = 2 * Unitree_RX_BUF_NUM - hdma_usart6_rx.Instance->NDTR;
            //重新设定数据长度
            hdma_usart6_rx.Instance->NDTR = 2 * Unitree_RX_BUF_NUM;
            //设定缓冲区0
            DMA2_Stream1->CR &= ~(DMA_SxCR_CT);//////////////////
            //使能DMA
            __HAL_DMA_ENABLE(&hdma_usart6_rx);

            if(this_time_rx_len == Unitree_RX_BUF_NUM)
            {
                data_rx_copy(&motor_data_rx6, Unitree_rx6_buf[1]);
            }
        }
    }
}

/**
  * @brief  中断处理
  */
void USART1_IRQHandler_1(void)
{
    if(huart1.Instance->SR & UART_FLAG_RXNE)//接收到数据
    {
        __HAL_UART_CLEAR_PEFLAG(&huart1);
    }
    else if(USART1->SR & UART_FLAG_IDLE)
    {
        static uint16_t this_time_rx_len = 0;

        __HAL_UART_CLEAR_PEFLAG(&huart1);

        if ((hdma_usart1_rx.Instance->CR & DMA_SxCR_CT) == RESET)
        {
            //失效DMA
            __HAL_DMA_DISABLE(&hdma_usart1_rx);
            //获取接收数据长度,长度 = 设定长度 - 剩余长度
            this_time_rx_len = 2 * Unitree_RX_BUF_NUM - hdma_usart1_rx.Instance->NDTR;
            //重新设定数据长度
            hdma_usart1_rx.Instance->NDTR = 2 * Unitree_RX_BUF_NUM;
            //设定缓冲区1
            hdma_usart1_rx.Instance->CR |= DMA_SxCR_CT;
            //使能DMA
            __HAL_DMA_ENABLE(&hdma_usart1_rx);

            if(this_time_rx_len == Unitree_RX_BUF_NUM)
            {
//							memcpy(&motor_data_rx,Unitree_rx_buf[0],Unitree_RX_BUF_NUM);
                data_rx_copy(&motor_data_rx1, Unitree_rx1_buf[0]);
            }
        }
        else
        {
            //失效DMA
            __HAL_DMA_DISABLE(&hdma_usart1_rx);
            //获取接收数据长度,长度 = 设定长度 - 剩余长度
            this_time_rx_len = 2 * Unitree_RX_BUF_NUM - hdma_usart1_rx.Instance->NDTR;
            //重新设定数据长度
            hdma_usart1_rx.Instance->NDTR = 2 * Unitree_RX_BUF_NUM;
            //设定缓冲区0
            DMA2_Stream1->CR &= ~(DMA_SxCR_CT);//////////////////
            //使能DMA
            __HAL_DMA_ENABLE(&hdma_usart1_rx);

            if(this_time_rx_len == Unitree_RX_BUF_NUM)
            {
//							memcpy(&motor_data_rx,Unitree_rx_buf[1],Unitree_RX_BUF_NUM);
                data_rx_copy(&motor_data_rx1, Unitree_rx1_buf[1]);
            }
        }
    }
}
