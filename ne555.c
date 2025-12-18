#include "ne555.h"


void Timer0_Init(void)		//1毫秒@12.000MHz
{
	TMOD &= 0xf0;			//定时器时钟12T模式
	TMOD |= 0x05;			//设置定时器模式
	TL0 = 0;				//设置定时初始值
	TH0 = 0;				//设置定时初始值
	TR0= 1;				//定时器1开始计时
}