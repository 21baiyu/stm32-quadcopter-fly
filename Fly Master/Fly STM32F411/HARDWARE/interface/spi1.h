#ifndef __SPI1_H
#define __SPI1_H
#include "sys.h"
 						  
////////////////////////////////////////////////////////////////////////////////// 	
#define SPI1_CLOCK_PERIPH		RCC_AHB1Periph_GPIOB 
#define SPI1_CLK						RCC_APB2Periph_SPI1 
#define SPI1_CLK_INIT				RCC_APB2PeriphClockCmd
#define SPI1_PORT						GPIOB	
#define SPI1_AF							GPIO_AF_SPI1	

#if 0
#define SPI1_DMA_IRQ_PRIO        (7)
#define SPI1_DMA                 DMA1
#define SPI1_DMA_CLK             RCC_AHB1Periph_DMA1
#define SPI1_DMA_CLK_INIT        RCC_AHB1PeriphClockCmd

#define SPI1_TX_DMA_STREAM       DMA1_Stream4
#define SPI1_TX_DMA_IRQ          DMA1_Stream4_IRQn
#define SPI1_TX_DMA_IRQHandler	DMA1_Stream4_IRQHandler
#define SPI1_TX_DMA_CHANNEL      DMA_Channel_0
#define SPI1_TX_DMA_FLAG_TCIF    DMA_FLAG_TCIF4

#define SPI1_RX_DMA_STREAM       DMA1_Stream3
#define SPI1_RX_DMA_IRQ          DMA1_Stream3_IRQn
#define spiRxDmaIsr   			DMA1_Stream3_IRQHandler
#define SPI1_RX_DMA_CHANNEL      DMA_Channel_0
#define SPI1_RX_DMA_FLAG_TCIF    DMA_FLAG_TCIF3
#endif

#define SPI1_SCK_PIN           	GPIO_Pin_3
#define SPI1_SCK_GPIO_PORT 		GPIOB
#define SPI1_SCK_GPIO_CLK		RCC_AHB1Periph_GPIOB
#define SPI1_SCK_SOURCE			GPIO_PinSource3
#define SPI1_SCK_AF				GPIO_AF_SPI1

#define SPI1_MISO_PIN			GPIO_Pin_4
#define SPI1_MISO_GPIO_PORT		GPIOB
#define SPI1_MISO_GPIO_CLK		RCC_AHB1Periph_GPIOB
#define SPI1_MISO_SOURCE			GPIO_PinSource4
#define SPI1_MISO_AF				GPIO_AF_SPI1

#define SPI1_MOSI_PIN			GPIO_Pin_5
#define SPI1_MOSI_GPIO_PORT		GPIOB
#define SPI1_MOSI_GPIO_CLK		RCC_AHB1Periph_GPIOB
#define SPI1_MOSI_SOURCE			GPIO_PinSource5
#define SPI1_MOSI_AF				GPIO_AF_SPI1


// Based on 48MHz peripheral clock
#define SPI_BAUDRATE_24MHZ  SPI_BaudRatePrescaler_2		// 24MHz
#define SPI_BAUDRATE_12MHZ  SPI_BaudRatePrescaler_4		// 12MHz
#define SPI_BAUDRATE_6MHZ   SPI_BaudRatePrescaler_8		// 6MHz
#define SPI_BAUDRATE_3MHZ   SPI_BaudRatePrescaler_16	// 3MHz
#define SPI_BAUDRATE_2MHZ   SPI_BaudRatePrescaler_32	// 1.5MHz

void SPI1_Init(void);			 //初始化SPI1口
void SPI1_SetSpeed(u8 SpeedSet); //设置SPI1速度   
u8 SPI1_ReadWriteByte(u8 TxData);//SPI1总线读写一个字节
		 
#endif

