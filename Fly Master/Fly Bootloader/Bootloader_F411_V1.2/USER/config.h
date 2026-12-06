#ifndef __CONFIG_H
#define __CONFIG_H

/********************************************************************************	  
 * ÅäÖÃÎÄ¼þ 
********************************************************************************/

#define BOOTLOADER_SIZE		(16*1024)	
#define CONFIG_PARAM_SIZE	(16*1024)

#define CONFIG_PARAM_ADDR 	(FLASH_BASE + BOOTLOADER_SIZE)	/*16K bootloader*/
#define FIRMWARE_START_ADDR (FLASH_BASE + BOOTLOADER_SIZE + CONFIG_PARAM_SIZE)	/*16K bootloader+ 16K Ä£Äâeeprom*/


#endif










