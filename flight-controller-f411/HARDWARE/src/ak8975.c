/******************** (C) COPYRIGHT 2017 xyd ********************************
 * 描述    ：电子罗盘驱动
**********************************************************************************/
#include "ak8975.h" 
#include "spi.h"
 


void Drv_AK8975CSPin_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_AHB1PeriphClockCmd(AK8975_CS_RCC, ENABLE);

	GPIO_InitStructure.GPIO_Pin = AK8975_CS_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
	GPIO_Init(AK8975_CS_GPIO, &GPIO_InitStructure);

	GPIO_SetBits(AK8975_CS_GPIO, AK8975_CS_PIN);
}

static void ak8975_enable(u8 ena)
{
	if(ena)
		GPIO_ResetBits(AK8975_CS_GPIO, AK8975_CS_PIN);
	else
		GPIO_SetBits(AK8975_CS_GPIO, AK8975_CS_PIN);
}

static void ak8975_Trig(void)
{
	u8 regadr = AK8975_CNTL_REG;
	u8 val = 0x01;
	spiBeginTransaction();	
	ak8975_enable(1);
	spiExchange(1, &regadr, &regadr);	
	spiExchange(1, &val, &val);	
	ak8975_enable(0);
	spiEndTransaction();		
}

static u8 ak8975_buf[6];
void Drv_AK8975_Read(void)
{	
	u8 regadr	= AK8975_HXL_REG|0x80;
	
	ak8975_enable(1);
	spiExchange(1, &regadr, &regadr);	
	spiExchange(6, ak8975_buf, ak8975_buf);	
	ak8975_enable(0);	
	spiEndTransaction();
	
	ak8975_Trig();	
}
void AK8975_Read(uint8_t *buffer)
{	
	#define READ_LEN 7		
	u8 regadr	= AK8975_ST1_REG|0x80;	
	
	ak8975_enable(1);	
	spiExchange(1, &regadr, &regadr);		
	spiExchange(READ_LEN, buffer, buffer);  
	ak8975_enable(0);
	spiEndTransaction();
	
	ak8975_Trig();	
}


void Mag_Get(s16 mag_val[3])
{
	s16 t[3];
	
	t[0] = ((((int16_t)ak8975_buf[1]) << 8) | ak8975_buf[0]) ;
	t[1] = ((((int16_t)ak8975_buf[3]) << 8) | ak8975_buf[2]) ;
	t[2] = ((((int16_t)ak8975_buf[5]) << 8) | ak8975_buf[4]) ;
	
	/*转换坐标轴为ANO坐标*/
	mag_val[0] = +t[0];
	mag_val[1] = -t[1];
	mag_val[2] = -t[2];
}


/******************* (C) COPYRIGHT 2017 ANO TECH *****END OF FILE************/

