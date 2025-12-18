#include "ultrasonic.h"
#include "intrins.h"
sbit TX = P1^0;
sbit RX = P1^1;
extern float xdata g_temp;

void Delay12us(void)	//@12.000MHz
{
	unsigned char data i;

	_nop_();
	_nop_();
	i = 38;
	while (--i);
}


void wave_send()
{
	unsigned char i;
	
	for(i=0;i<=7;i++)
	{
		TX = 1;
		Delay12us();
		TX = 0;
		Delay12us();
	}
}

unsigned int wave_recv()
{
    unsigned long time;
    unsigned int dist;
    float v;

    CH = CL = 0;
    CCON = 0;

    EA = 0;
    wave_send();
    EA = 1;

    CR = 1;
    while(RX && !CF);
    CR = 0;

    if(CF == 1)
    {
        CF = 0;
        dist = 9999;
    }
    else
    {
        time = (CH << 8) | CL;
        v = 330 + 0.6 * g_temp;
        dist = (time * v / 20000);
			//dist = ((CH<<8)|CL) * 0.017;
    }
    return dist;
}


