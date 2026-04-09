#include "Ano_DT.h"
#include "cmsis_os.h"
#include "bsp_usart.h"
#include "string.h"
#include "main.h"
//#include "usbd_cdc_if.h"
#include "INS_task.h"
#include "gimbal_task.h"
/////////////////////////////////////////////////////////////////////////////////////
//数据拆分宏定义，在发送大于1字节的数据类型时，比如uint16_t、float等，需要把数据拆分成单独字节进行发送
#define BYTE0(dwTemp)       ( *( (char *)(&dwTemp)		) )
#define BYTE1(dwTemp)       ( *( (char *)(&dwTemp) + 1) )
#define BYTE2(dwTemp)       ( *( (char *)(&dwTemp) + 2) )
#define BYTE3(dwTemp)       ( *( (char *)(&dwTemp) + 3) )

int32_t userPar11 = 0;
int32_t userPar12 = 0;
int32_t userPar13 = 0;
int32_t userPar14 = 0;
int32_t userPar15 = 0;
int32_t userPar16 = 0;

uint8_t data_to_send[50];	//发送数据缓存
gimbal_control_t gimbal_data;


uint8_t DataGet[60];
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart6;

void Vofa_Send_Data(Vofa_data_m *Vofa_data, fp32 data1, fp32 data2)
{
    Vofa_data->ch_data[0] = data1;
    Vofa_data->ch_data[1] = data2;
    HAL_UART_Transmit_DMA(&huart6, (uint8_t *)Vofa_data, sizeof(Vofa_data_m));
}
void ANO_DT_Send_Data(uint8_t *dataToSend, uint8_t length)
{
//   HAL_UART_Transmit(&huart6, dataToSend, length, 0xffff);   //串口发送数组，最大传输时间0xffff

//   	CDC_Transmit_FS(dataToSend,length);
//		static uint8_t usart_tx_buf[100];
//    memcpy(usart_tx_buf, dataToSend, length);
    HAL_UART_Transmit_DMA(&huart6, dataToSend, length);
//    usart6_tx_dma_enable(usart_tx_buf, length);
}

void Test_Send_User(int16_t data1, int16_t data2, int16_t data3)	//发送用户数据，这里有3个数据，分别对应本教程3个数据
{
    uint8_t _cnt = 0;
    data_to_send[_cnt++] = 0xAA; //0xAA为帧头
    data_to_send[_cnt++] = 0xFF; //表示本帧数据发送到哪个设备，参考硬件地址定义
    data_to_send[_cnt++] = 0xF1; //0xF1，表示本帧为F1用户自定义帧，对应高级收码的F1功能帧
    data_to_send[_cnt++] = 0; //本字节表示数据长度，这里先=0，函数最后再赋值，这样就不用人工计算长度了
    data_to_send[_cnt++] = BYTE0(data1); //将要发送的数据放至发送缓冲区	小端模式，数据的高字节保存在内存的高地址中，而数据的低字节保存在内存的低地址
    data_to_send[_cnt++] = BYTE1(data1);
    data_to_send[_cnt++] = BYTE0(data2);
    data_to_send[_cnt++] = BYTE1(data2);
    data_to_send[_cnt++] = BYTE0(data3);
    data_to_send[_cnt++] = BYTE1(data3);
    data_to_send[3] = _cnt - 4; //_cnt用来计算数据长度，减4为减去帧开头4个非数据字节

    uint8_t sc = 0;	//以下为计算sum校验字节，从0xAA也就是首字节，一直到sum字节前一字节
    uint8_t ac = 0;

    for(uint8_t i = 0; i < _cnt; i++)
    {
        sc += data_to_send[i];
        ac += sc;
    }

    data_to_send[_cnt++] = sc;	//将sc校验数据放置倒数第二字节
    data_to_send[_cnt++] = ac;	//将ac校验数据放置最后一字节

    ANO_DT_Send_Data(data_to_send, _cnt);	//调用发送数据函数
}


void ANODT_SendPar(uint16_t _id, int32_t val)
{
    uint8_t _cnt = 0;
    data_to_send[_cnt++] = 0xAA; //0xAA为帧头
    data_to_send[_cnt++] = 0xFF; //表示本帧数据发送到哪个设备，参考硬件地址定义
    data_to_send[_cnt++] = 0xE2; //0xF1，表示本帧为F1用户自定义帧，对应高级收码的F1功能帧
    data_to_send[_cnt++] = 0; //本字节表示数据长度，这里先=0，函数最后再赋值，这样就不用人工计算长度了
    data_to_send[_cnt++] = BYTE0(_id); //将要发送的数据放至发送缓冲区	小端模式，数据的高字节保存在内存的高地址中，而数据的低字节保存在内存的低地址
    data_to_send[_cnt++] = BYTE1(_id);
    data_to_send[_cnt++] = BYTE0(val);
    data_to_send[_cnt++] = BYTE1(val);
    data_to_send[_cnt++] = BYTE2(val);
    data_to_send[_cnt++] = BYTE3(val);
    data_to_send[3] = _cnt - 4; //_cnt用来计算数据长度，减4为减去帧开头4个非数据字节

    uint8_t sc = 0;	//以下为计算sum校验字节，从0xAA也就是首字节，一直到sum字节前一字节
    uint8_t ac = 0;

    for(uint8_t i = 0; i < _cnt; i++)
    {
        sc += data_to_send[i];
        ac += sc;
    }

    data_to_send[_cnt++] = sc;	//将sc校验数据放置倒数第二字节
    data_to_send[_cnt++] = ac;	//将ac校验数据放置最后一字节

    ANO_DT_Send_Data(data_to_send, _cnt);	//调用发送数据函数
}

void ANODT_SendCheck(uint8_t _id, uint8_t sc, uint8_t ac)
{
    uint8_t _cnt = 0;
    data_to_send[_cnt++] = 0xAA; //0xAA为帧头
    data_to_send[_cnt++] = 0xFF; //表示本帧数据发送到哪个设备，参考硬件地址定义
    data_to_send[_cnt++] = 0x00; //0X00,表示本帧为F1用户自定义帧，对应高级收码的F1功能帧
    data_to_send[_cnt++] = 0; //本字节表示数据长度，这里先=0，函数最后再赋值，这样就不用人工计算长度了
    data_to_send[_cnt++] = _id; //将要发送的数据放至发送缓冲区	小端模式，数据的高字节保存在内存的高地址中，而数据的低字节保存在内存的低地址
    data_to_send[_cnt++] = sc;
    data_to_send[_cnt++] = ac;
    data_to_send[3] = _cnt - 4; //_cnt用来计算数据长度，减4为减去帧开头4个非数据字节

    uint8_t check_sum1 = 0, check_sum2 = 0;

    for(uint8_t i = 0; i < _cnt; i++)

    {
        check_sum1 += data_to_send[i];
        check_sum2 += check_sum1;
    }

    data_to_send[_cnt++] = check_sum1;	//将sc校验数据放置倒数第二字节
    data_to_send[_cnt++] = check_sum2;	//将ac校验数据放置最后一字节

    ANO_DT_Send_Data(data_to_send, _cnt);	//调用发送数据函数
}

void ANODT_Anl(void)
{
    uint8_t sc = 0;
    uint8_t ac = 0;

//    uint8_t _datalen=DataGet[3];
    for (uint8_t i = 0; i < DataGet[3] + 4; i++)
    {
        sc += DataGet[i];
        ac += sc;
    }

    if(sc != DataGet[DataGet[3] + 4] || ac != DataGet[DataGet[3] + 5])
        return;

    if(DataGet[2] == 0xE0)
    {
        switch(DataGet[4])
        {
            case 0x01:
                if(DataGet[5] == 0x00 && DataGet[6] == 0x01)
                {

                }

                break;
        }

        ANODT_SendCheck(DataGet[2], DataGet[DataGet[3] + 4], DataGet[DataGet[3] + 5]);
    }
    else if(DataGet[2] == 0xE1)
    {
        uint16_t _id = DataGet[4] + (uint16_t)(DataGet[5] << 8);

        switch(_id)
        {
                //		case 1:		ANODT_SendPar(_id,0x05); break;//模拟为匿名拓空者飞控，使用多参数读写
            case 11:
//            ANODT_SendPar(_id,100*K1);
//            break;
//        case 12:
//            ANODT_SendPar(_id,Balance_Kp);
//            break;
//        case 13:
//            ANODT_SendPar(_id,100*Balance_Kd);
//            break;
//        case 14:
//            ANODT_SendPar(_id,Velocity_Kp);
//            break;
//        case 15:
//            ANODT_SendPar(_id,100*Velocity_Ki);
//            break;
//        case 16:
//            ANODT_SendPar(_id,100*ZHONGZHI);
                break;

            default:
                ANODT_SendPar(_id, _id);
                break;
        }
    }
    else if(DataGet[2] == 0xE2)
    {
        uint16_t _id = DataGet[4] + (uint16_t)(DataGet[5] << 8);

        switch(_id)
        {
            case 11:
                userPar11 = *(int32_t*)(&DataGet[6]);
                break;

            case 12:
                userPar12 = *(int32_t*)(&DataGet[6]);
                break;

            case 13:
                userPar13 = *(int32_t*)(&DataGet[6]);
                break;

            case 14:
                userPar14 = *(int32_t*)(&DataGet[6]);
                break;

            case 15:
                userPar15 = *(int32_t*)(&DataGet[6]);
                break;

            case 16:
                userPar16 = *(int32_t*)(&DataGet[6]);
                break;
        }

//        K1=(float)userPar11/100;
//        Balance_Kp=(float)userPar12;
//        Balance_Kd=(float)userPar13/10;
//        Velocity_Kp=(float)userPar14/100;
//        Velocity_Ki=(float)userPar15/100;
//        ZHONGZHI=(float)userPar16/1000;
        ANODT_SendCheck(DataGet[2], DataGet[DataGet[3] + 4], DataGet[DataGet[3] + 5]);
    }
}

void ANODT_GetByte(uint8_t data)
{
    static uint8_t _sta = 0;
    static uint8_t _datalen = 0; //协议数据长度
    static uint8_t _datacnt = 0; //接收到的数据长度

    if(_sta == 0)
    {
        DataGet[0] = data;
        _datacnt = 0;
        _datalen = 0;

        if(data == 0xAA)
            _sta = 1;
    }
    else if(_sta == 1)
    {
        DataGet[1] = data;
        _sta = 2;
    }
    else if(_sta == 2)
    {
        DataGet[2] = data;
        _sta = 3;
    }
    else if(_sta == 3)
    {
        if(data > 50)
            _sta = 0;
        else
        {
            _sta = 4;
            DataGet[3] = data;
            _datalen = data;
        }
    }
    else if(_sta == 4)
    {
        DataGet[4 + _datacnt++] = data;

        if(_datacnt >= _datalen)
            _sta = 5;
    }
    else if(_sta == 5)
    {
        DataGet[4 + _datacnt++] = data;
        _sta = 6;
    }
    else if(_sta == 6)
    {
        DataGet[4 + _datacnt++] = data;
        _sta = 0;
        ANODT_Anl();

    }
}

void scope_task(void const * argument)
{
    int16_t amplitude;
    gimbal_data.gimbal_INT_angle_point = get_INS_angle_point();
    gimbal_data.gimbal_INT_gyro_point = get_gyro_data_point();

    while(1)
    {
//			amplitude=Step_signal();
        Test_Send_User((int16_t)(100 * (*(gimbal_data.gimbal_INT_angle_point + INS_PITCH_ADDRESS_OFFSET))), (int16_t)(100 * (*(gimbal_data.gimbal_INT_gyro_point + INS_GYRO_Y_ADDRESS_OFFSET))), 0);
        osDelay(100);
    }
}

