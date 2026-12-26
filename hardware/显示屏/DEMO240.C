//MPU:STC8H8K64U
#define uchar unsigned char
#define uint  unsigned int
#include<INTRINS.h>
#include<STC15.h>
/***PIN DEFINE********************************/
sbit DISP=P3^4;	//LCD
sbit LP=P3^5;	//LCD
sbit EI=P3^6;	//LCD
sbit FR=P3^7;	//LCD
/******************* Y240----------------------------------------------------------------------------------------------------------------------------------------------Y1 */
uchar code DALL[]=	{0x00,0xFF,0xFF,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,};
uchar code DOFF[]=	{0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,};
uchar code DAA[]  =	{0x00,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,0xAA,};
uchar code D55[]=	{0x00,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,0X55,};
/*********************************************/
void Timer0Init(void)		//10毫秒@11.0592MHz
{
	AUXR &= 0x7F;			//定时器时钟12T模式
	TMOD &= 0xF0;			//设置定时器模式
	TL0 = 0x00;				//设置定时初始值
	TH0 = 0xDC;				//设置定时初始值
	TF0 = 0;				//清除TF0标志
	TR0 = 1;				//定时器0开始计时
	EA=1;
	ET0=1;
}
/**********************/
void Delay2us(void)	//@11.0592MHz
{
	unsigned char data i;

	i = 3;
	while (--i);
}
/****************************/
void Delay1000ms(void)	//@11.0592MHz
{
	unsigned char data i, j, k;

	_nop_();
	_nop_();
	i = 43;
	j = 6;
	k = 203;
	do
	{
		do
		{
			while (--k);
		} while (--j);
	} while (--i);
}
/**********************************************/
void wr_dat(uchar a){
	uchar i;
	for(i=0;i<8;i++){	   
		if((a&0x01)!=0){EI=1;};
		if((a&0x01)==0){EI=0;};
		LP=1;Delay2us();LP=0;Delay2us();
		a=a>>1;	 
	}
}
/*************************************************/
void disp() interrupt 1{FR=~FR;} //FR通过定时器产生32~96HZ的方波
/**********************************************/
main(){
	uchar i;
	P1M1=0X00;P1M0=0X00;	//准双向口
	P3M1=0X00;P3M0=0XFF;   	//推挽输出
	Timer0Init();			//打开定时器
	DISP=1;     			//打开显示控制器


	for(i=0;i<30;i++){wr_dat(DALL[i]);}Delay1000ms();
	for(i=0;i<30;i++){wr_dat(DOFF[i]);}Delay1000ms();
	for(i=0;i<30;i++){wr_dat(DAA[i]);}Delay1000ms();
	for(i=0;i<30;i++){wr_dat(D55[i]);}Delay1000ms();

	DISP=0;  //当显示器不工作时，关闭显示控制器 -------此项很重要，不然会造成显示器损坏	
}