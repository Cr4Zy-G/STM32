#ifndef BSP_LASER_H
#define BSP_LASER_H
#include "struct_typedef.h"
#include "dma.h"

#define TOF_UART_RX_BUF_LENGTH 9

extern DMA_HandleTypeDef hdma_usart1_tx;
extern DMA_HandleTypeDef hdma_usart1_rx;

//TFmini数据结构体
typedef struct{
	uint16_t dis;					//解包后的距离数据
	uint16_t signal_strength;			//解包后的距离状态指示
	uint16_t temp;	//解包后的信号强度
	int8_t sum;//和校验
}Tof_usart_t;



void Tof_usart_Unpack_Data(uint8_t* usart_rx_buf,Tof_usart_t* Tof);
void Tof_Usart_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num);
void Tof_IRQHandler(void);

extern uint8_t Tof_rx_buf[2][TOF_UART_RX_BUF_LENGTH];
extern Tof_usart_t Tof_data;

#endif
