#include "stm32f4xx.h"
#include <stdio.h>

volatile uint32_t pulse_left = 0;
volatile uint32_t pulse_right = 0;

volatile uint32_t speed_left = 0;
volatile uint32_t speed_right = 0;

void Motor_GPIO_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;

    GPIOA->MODER &= ~((3U << (6 * 2)) | (3U << (7 * 2)));
    GPIOA->MODER |=  ((1U << (6 * 2)) | (1U << (7 * 2)));

    GPIOB->MODER &= ~(3U << (6 * 2));
    GPIOB->MODER |=  (1U << (6 * 2));

    GPIOC->MODER &= ~(3U << (7 * 2));
    GPIOC->MODER |=  (1U << (7 * 2));
}

void Motor_PWM_Init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;

    GPIOA->MODER &= ~((3U << (5 * 2)) | (3U << (9 * 2)));
    GPIOA->MODER |=  ((2U << (5 * 2)) | (2U << (9 * 2)));

    GPIOA->AFR[0] &= ~(0xFU << (5 * 4));
    GPIOA->AFR[0] |=  (1U << (5 * 4));
    GPIOA->AFR[1] &= ~(0xFU << ((9 - 8) * 4));
    GPIOA->AFR[1] |=  (1U << ((9 - 8) * 4));

    TIM2->PSC = 15;
    TIM2->ARR = 99;
    TIM2->CCMR1 &= ~TIM_CCMR1_OC1M;
    TIM2->CCMR1 |= (6U << TIM_CCMR1_OC1M_Pos);
    TIM2->CCMR1 |= TIM_CCMR1_OC1PE;
    TIM2->CCER |= TIM_CCER_CC1E;
    TIM2->CR1 |= TIM_CR1_CEN;

    TIM1->PSC = 15;
    TIM1->ARR = 99;
    TIM1->CCMR1 &= ~TIM_CCMR1_OC2M;
    TIM1->CCMR1 |= (6U << TIM_CCMR1_OC2M_Pos);
    TIM1->CCMR1 |= TIM_CCMR1_OC2PE;
    TIM1->CCER |= TIM_CCER_CC2E;
    TIM1->BDTR |= TIM_BDTR_MOE;
    TIM1->CR1 |= TIM_CR1_CEN;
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

void Encoder_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;

    GPIOC->MODER &= ~((3U << (10 * 2)) | (3U << (11 * 2)));

    GPIOC->PUPDR &= ~((3U << (10 * 2)) | (3U << (11 * 2)));
    GPIOC->PUPDR |=  ((1U << (10 * 2)) | (1U << (11 * 2)));

    SYSCFG->EXTICR[2] &= ~((0xFU << 8) | (0xFU << 12));
    SYSCFG->EXTICR[2] |=  ((0x2U << 8) | (0x2U << 12));

    EXTI->IMR |= (1U << 10) | (1U << 11);
    EXTI->RTSR |= (1U << 10) | (1U << 11);
    EXTI->FTSR &= ~((1U << 10) | (1U << 11));

    NVIC_SetPriority(EXTI15_10_IRQn, 2);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
}

void Timer3_Report_Init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

    TIM3->PSC = 15999;
    TIM3->ARR = 99;

    TIM3->DIER |= TIM_DIER_UIE;

    NVIC_SetPriority(TIM3_IRQn, 3);
    NVIC_EnableIRQ(TIM3_IRQn);

    TIM3->CR1 |= TIM_CR1_CEN;
}

void EXTI15_10_IRQHandler(void) {
    if (EXTI->PR & (1U << 10)) {
        pulse_left++;
        EXTI->PR = (1U << 10);
    }
    if (EXTI->PR & (1U << 11)) {
        pulse_right++;
        EXTI->PR = (1U << 11);
    }
}

void TIM3_IRQHandler(void) {
    if (TIM3->SR & TIM_SR_UIF) {
        char uart_buf[64];

        speed_left = pulse_left;
        speed_right = pulse_right;

        pulse_left = 0;
        pulse_right = 0;

        sprintf(uart_buf, "Speed L: %lu p/100ms | Speed R: %lu p/100ms\r\n", speed_left, speed_right);
        USART2_SendString(uart_buf);

        TIM3->SR &= ~TIM_SR_UIF;
    }
}

void Set_Speed_Right(uint32_t duty) {
    if(duty > 100) duty = 100;
    TIM2->CCR1 = duty;
}

void Set_Speed_Left(uint32_t duty) {
    if(duty > 100) duty = 100;
    TIM1->CCR2 = duty;
}

void Robot_Forward(uint32_t speed) {
    GPIOA->BSRR = GPIO_BSRR_BR_7; GPIOA->BSRR = GPIO_BSRR_BS_6;
    GPIOB->BSRR = GPIO_BSRR_BR_6; GPIOC->BSRR = GPIO_BSRR_BS_7;
    Set_Speed_Right(speed);   Set_Speed_Left(speed);
}

void Robot_Backward(uint32_t speed) {
    GPIOA->BSRR = GPIO_BSRR_BS_7; GPIOA->BSRR = GPIO_BSRR_BR_6;
    GPIOB->BSRR = GPIO_BSRR_BS_6; GPIOC->BSRR = GPIO_BSRR_BR_7;
    Set_Speed_Right(speed);   Set_Speed_Left(speed);
}

void Robot_TurnLeft(uint32_t speed) {
    GPIOA->BSRR = GPIO_BSRR_BR_7; GPIOA->BSRR = GPIO_BSRR_BS_6;
    GPIOB->BSRR = GPIO_BSRR_BS_6; GPIOC->BSRR = GPIO_BSRR_BR_7;
    Set_Speed_Right(speed);   Set_Speed_Left(speed);
}

void Robot_TurnRight(uint32_t speed) {
    GPIOA->BSRR = GPIO_BSRR_BS_7; GPIOA->BSRR = GPIO_BSRR_BR_6;
    GPIOB->BSRR = GPIO_BSRR_BR_6; GPIOC->BSRR = GPIO_BSRR_BS_7;
    Set_Speed_Right(speed);   Set_Speed_Left(speed);
}

void Robot_Stop(void) {
    Set_Speed_Right(0);   Set_Speed_Left(0);
    GPIOA->BSRR = GPIO_BSRR_BR_7 | GPIO_BSRR_BR_6;
    GPIOB->BSRR = GPIO_BSRR_BR_6;   GPIOC->BSRR = GPIO_BSRR_BR_7;
}

void Delay_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms * 2000; i++) {
        __NOP();
    }
}

int main(void) {
    Motor_GPIO_Init();
    Motor_PWM_Init();
    USART2_Init();
    Encoder_Init();
    Timer3_Report_Init();

    while (1) {
        Robot_TurnLeft(50);
        Delay_ms(500);

        Robot_TurnRight(50);
        Delay_ms(500);

        Robot_Stop();
        Delay_ms(1000);
    }
}
