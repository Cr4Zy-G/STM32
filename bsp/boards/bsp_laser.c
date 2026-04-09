#include "bsp_laser.h"
#include "main.h"
#include "usart.h"
#include "string.h"
#include "selfcheck_task.h"

uint8_t Tof_rx_buf[2][TOF_UART_RX_BUF_LENGTH];
uint8_t Tof_rx[TOF_UART_RX_BUF_LENGTH];
Tof_usart_t Tof_data;

/******************************************************************************
函数名称  Tof_usart_Unpack_Data
函数功能 ： 将接收到一帧数据进行解包，并将解包后的数据存入结构体变量中
参    数 ： 无
返 回 值 ： 无
调用方法：在中断中调用Tof_usart_Unpack_Data;进行解包操作
支持模块：TFMINI-S
*******************************************************************************/
void Tof_usart_Unpack_Data(uint8_t* usart_rx_buf,Tof_usart_t* Tof)
{
	if(usart_rx_buf[0]==0x59&&usart_rx_buf[1]==0x59)
	{
			Tof->dis = usart_rx_buf[2]| usart_rx_buf[3] << 8;								
			Tof->signal_strength = usart_rx_buf[4]| usart_rx_buf[5] << 8;				//此帧距离状态指示
			Tof->temp = usart_rx_buf[6] | usart_rx_buf[7] <<8;	//温度
			Tof->sum = 	usart_rx_buf[8]; 
	}
}

void Tof_Usart_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    //enable the DMA transfer for the receiver and tramsmit request
    //使能DMA串口接收和发送
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAT);

    //enalbe idle interrupt
    //使能空闲中断
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_usart1_rx);
    
    while(hdma_usart1_rx.Instance->CR & DMA_SxCR_EN){
        __HAL_DMA_DISABLE(&hdma_usart1_rx);
    }
    __HAL_DMA_CLEAR_FLAG(&hdma_usart1_rx, DMA_LISR_TCIF1);

    hdma_usart1_rx.Instance->PAR = (uint32_t) & (USART1->DR);
    //memory buffer 1
    //内存缓冲区1
    hdma_usart1_rx.Instance->M0AR = (uint32_t)(rx1_buf);
    //memory buffer 2
    //内存缓冲区2
    hdma_usart1_rx.Instance->M1AR = (uint32_t)(rx2_buf);
    //data length
    //数据长度
    __HAL_DMA_SET_COUNTER(&hdma_usart1_rx, dma_buf_num);

    //enable double memory buffer
    //使能双缓冲区
    SET_BIT(hdma_usart1_rx.Instance->CR, DMA_SxCR_DBM);

    //enable DMA
    //使能DMA
    __HAL_DMA_ENABLE(&hdma_usart1_rx);


    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_usart1_tx);

    while(hdma_usart1_tx.Instance->CR & DMA_SxCR_EN){
        __HAL_DMA_DISABLE(&hdma_usart1_tx);
    }

    hdma_usart1_tx.Instance->PAR = (uint32_t) & (USART1->DR);
}

void Tof_IRQHandler(void)
{
	if(huart1.Instance->SR & UART_FLAG_RXNE)//?????
    {
        __HAL_UART_CLEAR_PEFLAG(&huart1);
    }
    else if(USART1->SR & UART_FLAG_IDLE)
    {
        static uint16_t this_time_rx_len = 0;

        __HAL_UART_CLEAR_PEFLAG(&huart1);
			
			lost_count[UART_LASER] = 0;

        if ((hdma_usart1_rx.Instance->CR & DMA_SxCR_CT) == RESET)
        {
            //??DMA
            __HAL_DMA_DISABLE(&hdma_usart1_rx);
            //????????,?? = ???? - ????
            this_time_rx_len = 2 * TOF_UART_RX_BUF_LENGTH - hdma_usart1_rx.Instance->NDTR;
            //????????
            hdma_usart1_rx.Instance->NDTR = 2 * TOF_UART_RX_BUF_LENGTH;
            //?????1
            hdma_usart1_rx.Instance->CR |= DMA_SxCR_CT;
            //??DMA
            __HAL_DMA_ENABLE(&hdma_usart1_rx);

            if(this_time_rx_len == TOF_UART_RX_BUF_LENGTH)
            {
							memcpy(&Tof_rx,Tof_rx_buf[0],TOF_UART_RX_BUF_LENGTH);
							Tof_usart_Unpack_Data(Tof_rx, &Tof_data);
            }
        }
        else
        {
            //??DMA
            __HAL_DMA_DISABLE(&hdma_usart1_rx);
            //????????,?? = ???? - ????
            this_time_rx_len = 2 * TOF_UART_RX_BUF_LENGTH - hdma_usart1_rx.Instance->NDTR;
            //????????
            hdma_usart1_rx.Instance->NDTR = 2 * TOF_UART_RX_BUF_LENGTH;
            //?????0
            DMA2_Stream1->CR &= ~(DMA_SxCR_CT);//////////////////
            //??DMA
            __HAL_DMA_ENABLE(&hdma_usart1_rx);

            if(this_time_rx_len == TOF_UART_RX_BUF_LENGTH)
            {
							memcpy(&Tof_rx,Tof_rx_buf[1],TOF_UART_RX_BUF_LENGTH);
							Tof_usart_Unpack_Data(Tof_rx,&Tof_data);
            }
        }
    }

}
