#ifndef __VL53LXX_H
#define __VL53LXX_H

#include "vl53l0x.h"
#include "vl53l1x.h"

#include "stabilizer_types.h"
#include "module_mgt.h"

/********************************************************************************	 
 	
 * vl53lxx应用代码, 包括vl53l0x和vl53l1x
 
********************************************************************************/


extern u16 vl53lxxId;	/*vl53芯片ID*/
extern bool isEnableVl53lxx;
extern zRange_t vl53lxx;


void vl53lxxInit(void);
bool vl53lxxReadRange(zRange_t* zrange);
void setVl53lxxState(u8 enable);

#endif /* __VL53LXX_H */

