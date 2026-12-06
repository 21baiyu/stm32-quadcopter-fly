#ifndef __IAP_H
#define __IAP_H
#include "sys.h"  

/********************************************************************************	 
 
 * IAP代码	
 
********************************************************************************/  


typedef  void (*iapfun)(void);				//定义一个函数类型的参数.   
	   
void iap_load_app(u32 appxaddr);			//跳转到APP程序执行
void iap_write_appbin(u32 appxaddr,u8 *appbuf,u32 applen);	//在指定地址开始,写入bin

#endif







































