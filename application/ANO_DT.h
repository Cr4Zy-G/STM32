#ifndef _ANO_DT_H
#define	_ANO_DT_H
#include "struct_typedef.h"

#define CH_COUNT 2

typedef struct
{
    fp32 ch_data[CH_COUNT];
    uint8_t  tail[4];
} Vofa_data_m;

extern void Test_Send_User(int16_t data1, int16_t data2, int16_t data3);	//发送用户数据，这里有3个数据，分别对应本教程3个数据
extern void ANODT_GetByte(uint8_t data);
extern void scope_task(void const * argument);
extern void Vofa_Send_Data(Vofa_data_m *Vofa_data, fp32 data1, fp32 data2);
#endif




