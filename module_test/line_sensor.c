#include "stm32f4xx.h"
#include <stdio.h>

void GPIO_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;

    GPIOB->MODER &= ~((3U << (1 * 2))  |
                      (3U << (2 * 2))  |
                      (3U << (13 * 2)) |
                      (3U << (14 * 2)) |
                      (3U << (15 * 2)));

    GPIOB->PUPDR &= ~((3U << (1 * 2))  |
                      (3U << (2 * 2))  |
                      (3U << (13 * 2)) |
                      (3U << (14 * 2)) |
                      (3U << (15 * 2)));
}

void USART2_Init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;

    GPIOA->MODER &= ~((3U << (2 * 2)) | (3U << (3 * 2)));
    GPIOA->MODER |=  ((2U << (2 * 2)) | (2U << (3 * 2)));

    GPIOA->AFR[0] &= ~((0xFU << (2 * 4)) | (0xFU << (3 * 4)));
    GPIOA->AFR[0] |=  ((7U << (2 * 4)) | (7U << (3 * 4)));

    USART2->BRR = 0x0683;

    USART2->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

void USART2_Write(int ch) {
    while (!(USART2->SR & USART_SR_TXE));
    USART2->DR = (ch & 0xFF);
}

void USART2_SendString(char *str) {
    while (*str) {
        USART2_Write(*str++);
    }
}

void Delay_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms * 2000; i++) {
        __NOP();
    }
}

int main(void) {
    GPIO_Init();
    USART2_Init();

    USART2_SendString("--- Kiem tra 5 cam bien Line (Port B) ---\r\n");

    char buffer[120];

    while (1) {
        uint8_t pb2  = (GPIOB->IDR & GPIO_IDR_IDR_2)  ? 1 : 0;
        uint8_t pb1  = (GPIOB->IDR & GPIO_IDR_IDR_1)  ? 1 : 0;
        uint8_t pb15 = (GPIOB->IDR & GPIO_IDR_IDR_15) ? 1 : 0;
        uint8_t pb14 = (GPIOB->IDR & GPIO_IDR_IDR_14) ? 1 : 0;
        uint8_t pb13 = (GPIOB->IDR & GPIO_IDR_IDR_13) ? 1 : 0;

        sprintf(buffer, "PB2:%d | PB1:%d | PB15:%d | PB14:%d | PB13:%d\r\n",
                pb2, pb1, pb15, pb14, pb13);

        USART2_SendString(buffer);

        Delay_ms(200);
    }
}
