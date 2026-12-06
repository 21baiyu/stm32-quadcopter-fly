#ifndef __EXP_MODULE_H
#define __EXP_MODULE_H
#include "sys.h"
 

/********************************************************************************	 
 
 * 扩展模块管理驱动代码	
 
********************************************************************************/

enum expModuleID getModuleID(void);
 
void expModuleMgtTask(void* param);


#endif /* __EXP_MODULE_H */

