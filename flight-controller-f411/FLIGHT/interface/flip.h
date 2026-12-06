#ifndef __FLIP_H
#define __FLIP_H 
#include "stabilizer_types.h"

/********************************************************************************	 
 
 * ËÄÖá¿Õ·­¿ØÖÆ´úÂë	
 
********************************************************************************/


void flyerFlipCheck(setpoint_t* setpoint,control_t* control,state_t* state);	/* Flyer ·­¹ö¼ì²â*/

void setFlipDir(u8 dir);

#endif 

