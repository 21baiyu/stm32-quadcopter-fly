#include "system.h"
#include "spi.h"
#include "24l01.h"
#include "motors.h"
#include "usbd_cdc_vcp.h"
#include "uart_syslink.h" 

/********************************************************************************	 
 
 * 系统初始化函数	
 * 包括系统和底层硬件初始化
 
********************************************************************************/

static bool systemTest(void);
/*底层硬件初始化*/
void systemInit(void)
{
	u8 cnt = 0;
	
	nvicInit();			/*中断配置初始化*/
	extiInit();			/*外部中断初始化*/	
	delay_init(96);		/*delay初始化*/
	
	delay_ms(1500);//等待ESP32启动后在运行，避免电机灯提前点亮
	
	ledInit();			/*led初始化*/
	ledseqInit();		/*led灯序列初始化*/
	
 
	spi2Init();
	commInit();			/*通信初始化  STM32 & NRF51822 */
	uartslkInit();
	
	atkpInit();			/*传输协议初始化*/
	consoleInit();		/*打印初始化*/

//	delay_xms(1000);
//	usb_printf("systemInit...\n");
 
#if 0
	
	while(1)
	{
 
//		usb_printf("systemInit ...\n");				
		ledSetAll();
		delay_xms(1000);
		ledClearAll();
		delay_xms(1000);		
	}
#endif		
	
	
	configParamInit();	/*初始化配置参数*/
	pmInit();			/*电源管理初始化*/
	stabilizerInit();	/*电机 传感器 PID初始化*/
  
#if ESC_PWM_CTR_EN	

#if 0 //电调测试
	TIM_SetCompare1(TIM4, MOTORS_ESC_PWM_MIN * 256);
	TIM_SetCompare1(TIM4,105);	
	delay_xms(3*1000);
	
	TIM_SetCompare1(TIM4,200);	
	motorsSetRatio(0, MOTORS_TEST_RATIO);
	while(1);
#endif	
	escInit();
#endif	
	
	if(systemTest() == true)
	{	
//		while(cnt++ < 5)	/*初始化通过 左上绿灯快闪5次*/
//		{
//			ledFlashOne(LED_GREEN_L, 50, 50);
//		}			
	}else
	{		
		while(1)		/*初始化错误 右上红灯间隔1s快闪5次*/
		{
			if(cnt++ > 4)
			{
				cnt=0;
				delay_xms(1000);
			}
			ledFlashOne(LED_RED_R, 50, 50);		
		}
	}

//	watchdogInit(WATCHDOG_RESET_MS);	/*看门狗初始化*/
	
}
static bool systemTest(void)
{
	bool pass = true;
	
	pass &= ledseqTest();
	pass &= pmTest();
	pass &= configParamTest();
	pass &= commTest();
	pass &= stabilizerTest();	
	pass &= watchdogTest();
	
	return pass;
}

