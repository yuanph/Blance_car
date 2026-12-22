#ifndef TEST_HARDWARE_H
#define TEST_HARDWARE_H
#include <stdint.h>
typedef struct { uint32_t AHBENR, CR3, DR, CCR, IFCR, CPAR, CMAR, CNDTR, ISR, ODR; } Registers;
extern Registers hw[5];
#define RCC (&hw[0])
#define DMA1 (&hw[1])
#define DMA1_Channel2 (&hw[2])
#define USART3 (&hw[3])
#define GPIOA (&hw[4])
#define GPIO_Pin_1 2u
#define DMA_CCR1_DIR 16u
#define DMA_CCR1_MINC 128u
#define DMA_CCR1_EN 1u
#define DMA_ISR_TCIF2 32u
#define DMA_ISR_TEIF2 128u
#define DMA_IFCR_CGIF2 16u
#define RCC_AHBENR_DMA1EN 1u
#define USART_CR3_DMAT 128u
#define __DMB() ((void)0)
#endif
