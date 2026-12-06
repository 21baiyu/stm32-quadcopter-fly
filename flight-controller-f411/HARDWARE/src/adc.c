#include "adc.h"
/*FreeRTOS相关头文件*/
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"

/********************************************************************************	 
 
 * 扩展模块检测驱动代码	
 
********************************************************************************/
 
#define  ADC_SAMPLE_NUM		200	 //采样次数
#define ADC_DIS_NUM (ADC_SAMPLE_NUM*0.5)  // 剔除ADC_DIS_NUM个数据

static u16 adcValue[ADC_SAMPLE_NUM];
 
void adcInit(void)	/*PA1*/
{
	GPIO_InitTypeDef  GPIO_InitStructure;
	ADC_InitTypeDef  		ADC_InitStructure;
	ADC_CommonInitTypeDef 	ADC_CommonInitStructure;
	DMA_InitTypeDef       	DMA_InitStructure; 
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);	//使能PORTA时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);  	//使能ADC1时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);	//使能DMA时钟
	
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_1;					//PA1
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AN;				//模拟输入
	GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_NOPULL;        	//不上拉、下拉
	GPIO_Init(GPIOA,&GPIO_InitStructure);              		//初始化PA1
	
	/*DMA2_Stream0 channel0 配置*/
	DMA_DeInit(DMA2_Stream0);
	DMA_InitStructure.DMA_Channel = DMA_Channel_0;  
	DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)&ADC1->DR;
	DMA_InitStructure.DMA_Memory0BaseAddr = (u32)&adcValue;
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;
	DMA_InitStructure.DMA_BufferSize = ADC_SAMPLE_NUM;
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
	
	DMA_InitStructure.DMA_Mode = DMA_Mode_Circular;	
//	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;	//单次
	
	DMA_InitStructure.DMA_Priority = DMA_Priority_High;
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;         
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull;
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
	DMA_Init(DMA2_Stream0, &DMA_InitStructure);
	DMA_Cmd(DMA2_Stream0, ENABLE);//使能DMA2_Stream0
	
	/*ADC1 配置*/
	ADC_CommonInitStructure.ADC_Mode = ADC_Mode_Independent;//独立模式
	ADC_CommonInitStructure.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles;//两个采样阶段之间的延迟5个时钟	
//	ADC_CommonInitStructure.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_20Cycles;	
	
	ADC_CommonInitStructure.ADC_DMAAccessMode = ADC_DMAAccessMode_Disabled; //多个ADC模式DMA失能
	ADC_CommonInitStructure.ADC_Prescaler = ADC_Prescaler_Div4;//预分频4分频。ADCCLK=PCLK2/4=100/4=25Mhz,ADC时钟最好不要超过36Mhz 
	ADC_CommonInit(&ADC_CommonInitStructure);//初始化

	ADC_InitStructure.ADC_Resolution = ADC_Resolution_12b;//12位模式
	ADC_InitStructure.ADC_ScanConvMode = DISABLE;//非扫描模式	
	
	ADC_InitStructure.ADC_ContinuousConvMode = ENABLE;//连续转换
//	ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;//单次转换	
	
	
	ADC_InitStructure.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_None;//禁止触发检测，使用软件触发
	ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;//右对齐	
	ADC_InitStructure.ADC_NbrOfConversion = 1;//1个转换在规则序列中 也就是只转换规则序列1 
	ADC_Init(ADC1, &ADC_InitStructure);//ADC初始化
	
	ADC_RegularChannelConfig(ADC1, ADC_Channel_1,1,ADC_SampleTime_480Cycles);//配置PA1规则通道1
	ADC_DMARequestAfterLastTransferCmd(ADC1, ENABLE);
	ADC_DMACmd(ADC1, ENABLE);//使能DMA
	ADC_Cmd(ADC1, ENABLE);//使能AD转换器
	ADC_SoftwareStartConv(ADC1);//开启转换
}
#if 0
void adcInit(void)	/*PA0*/
{
	GPIO_InitTypeDef  GPIO_InitStructure;
	ADC_InitTypeDef  		ADC_InitStructure;
	ADC_CommonInitTypeDef 	ADC_CommonInitStructure;
	DMA_InitTypeDef       	DMA_InitStructure; 
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);	//使能PORTA时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);  	//使能ADC1时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);	//使能DMA时钟
	
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_0;					//PA0
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AN;				//模拟输入
	GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_NOPULL;        	//不上拉、下拉
	GPIO_Init(GPIOA,&GPIO_InitStructure);              		//初始化PA0
	
	/*DMA2_Stream0 channel0 配置*/
	DMA_DeInit(DMA2_Stream0);
	DMA_InitStructure.DMA_Channel = DMA_Channel_0;  
	DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)&ADC1->DR;
	DMA_InitStructure.DMA_Memory0BaseAddr = (u32)&adcValue;
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;
	DMA_InitStructure.DMA_BufferSize = ADC_SAMPLE_NUM;
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
	DMA_InitStructure.DMA_Mode = DMA_Mode_Circular;
	DMA_InitStructure.DMA_Priority = DMA_Priority_High;
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;         
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull;
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
	DMA_Init(DMA2_Stream0, &DMA_InitStructure);
	DMA_Cmd(DMA2_Stream0, ENABLE);//使能DMA2_Stream0
	
	/*ADC1 配置*/
	ADC_CommonInitStructure.ADC_Mode = ADC_Mode_Independent;//独立模式
	ADC_CommonInitStructure.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles;//两个采样阶段之间的延迟5个时钟
	ADC_CommonInitStructure.ADC_DMAAccessMode = ADC_DMAAccessMode_Disabled; //多个ADC模式DMA失能
	ADC_CommonInitStructure.ADC_Prescaler = ADC_Prescaler_Div4;//预分频4分频。ADCCLK=PCLK2/4=100/4=25Mhz,ADC时钟最好不要超过36Mhz 
	ADC_CommonInit(&ADC_CommonInitStructure);//初始化

	ADC_InitStructure.ADC_Resolution = ADC_Resolution_12b;//12位模式
	ADC_InitStructure.ADC_ScanConvMode = DISABLE;//非扫描模式	
	ADC_InitStructure.ADC_ContinuousConvMode = ENABLE;//连续转换
	ADC_InitStructure.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_None;//禁止触发检测，使用软件触发
	ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;//右对齐	
	ADC_InitStructure.ADC_NbrOfConversion = 1;//1个转换在规则序列中 也就是只转换规则序列1 
	ADC_Init(ADC1, &ADC_InitStructure);//ADC初始化
	
	ADC_RegularChannelConfig(ADC1, ADC_Channel_0,1,ADC_SampleTime_480Cycles);//配置PA0规则通道0
	ADC_DMARequestAfterLastTransferCmd(ADC1, ENABLE);
	ADC_DMACmd(ADC1, ENABLE);//使能DMA
	ADC_Cmd(ADC1, ENABLE);//使能AD转换器
	ADC_SoftwareStartConv(ADC1);//开启转换
}
#endif

#if 0
float getVoltage(void)
{	  
	static float volPre = 0;
	float vol = 0;
	
	u32 sum=0;
	for(int i=0; i<ADC_SAMPLE_NUM; i++)
	{
		sum += adcValue[i];
	} 
	sum = sum/ADC_SAMPLE_NUM;

	vol = (float)sum*3.09f*2/4096;
	
	vol = volPre*0.9 + vol*0.1;
	volPre = vol;
	
	return vol;
	
//	return (float)sum*3.09f*2/4096; //3.0是因为供电电压是3.0V,*2是因为采样电压经过电阻降压到1/2
//	return (float)sum*3.4f*2/4096; //3.3是因为供电电压是3.3V,*2是因为采样电压经过电阻降压到1/2	
} 
#endif

static u16 adcValueBuf[ADC_SAMPLE_NUM];
float getVoltage(void)//电路原因ADC采样电压不稳定，剔除误差大的数据
{	  
	u32 adcAvg = 0;
	u16 i = 0;
 
	for(i = 0; i < ADC_SAMPLE_NUM; i++) 
	{
			adcValueBuf[i] = adcValue[i];
	}
	 
	for(i = 0; i < ADC_SAMPLE_NUM - 1; i++) 
	{
		for(u16 j = 0; j < ADC_SAMPLE_NUM - i - 1; j++) 
		{
			if(adcValueBuf[j] > adcValueBuf[j + 1]) 
			{
					u16 temp = adcValueBuf[j];
					adcValueBuf[j] = adcValueBuf[j + 1];
					adcValueBuf[j + 1] = temp;
			}
		}
	}

#if 0	/*计算中间有效数据的平均值 */ 
	u16 adcDisNum = ADC_DIS_NUM/2;
	for(i = adcDisNum; i < ADC_SAMPLE_NUM - adcDisNum; i++) 
	{
		adcAvg += adcValueBuf[i];
	}
	adcAvg /= (ADC_SAMPLE_NUM - adcDisNum*2); 	
#else	/*计算后面有效数据的平均值*/ 
	for(i = ADC_DIS_NUM; i < ADC_SAMPLE_NUM; i++) 
	{
		adcAvg += adcValueBuf[i];
	}	
	adcAvg /= (ADC_SAMPLE_NUM - ADC_DIS_NUM); 	
#endif	
	
	
//	return (float)adcAvg*3.06f*2/4096; //3.0是因为供电电压是3.0V,*2是因为采样电压经过电阻降压到1/2
	return (float)adcAvg*3.35f*2/4096; //3.3是因为供电电压是3.3V,*2是因为采样电压经过电阻降压到1/2	
}


float getVoltage2(void)
{	  
	u32 sum=0;
	for(int i=0; i<ADC_SAMPLE_NUM; i++)
	{
		sum += adcValue[i];
	}
	sum = sum/ADC_SAMPLE_NUM;
		
	
	return (float)sum*3.09f*2/4096; //3.0是因为供电电压是3.0V,*2是因为采样电压经过电阻降压到1/2
//	return (float)sum*3.4f*2/4096; //3.3是因为供电电压是3.3V,*2是因为采样电压经过电阻降压到1/2	
}
