#include "stm32f4xx.h"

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

void Set_Speed_Right(uint32_t duty) {
    if(duty > 100) duty = 100;
    TIM2->CCR1 = duty;
}

void Set_Speed_Left(uint32_t duty) {
    if(duty > 100) duty = 100;
    TIM1->CCR2 = duty;
}

void Robot_Backward(uint32_t speed) {
    GPIOA->BSRR = GPIO_BSRR_BS_7;
    GPIOA->BSRR = GPIO_BSRR_BR_6;
    GPIOB->BSRR = GPIO_BSRR_BS_6;
    GPIOC->BSRR = GPIO_BSRR_BR_7;

    Set_Speed_Right(speed);
    Set_Speed_Left(speed);
}

void Robot_Forward(uint32_t speed) {
    GPIOA->BSRR = GPIO_BSRR_BR_7;
    GPIOA->BSRR = GPIO_BSRR_BS_6;
    GPIOB->BSRR = GPIO_BSRR_BR_6;
    GPIOC->BSRR = GPIO_BSRR_BS_7;

    Set_Speed_Right(speed);
    Set_Speed_Left(speed);
}

void Robot_Stop(void) {
    Set_Speed_Right(0);
    Set_Speed_Left(0);
    GPIOA->BSRR = GPIO_BSRR_BR_7 | GPIO_BSRR_BR_6;
    GPIOB->BSRR = GPIO_BSRR_BR_6;
    GPIOC->BSRR = GPIO_BSRR_BR_7;
}

void Delay_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms * 2000; i++) {
        __NOP();
    }
}

int main(void) {
    Motor_GPIO_Init();
    Motor_PWM_Init();

    while (1) {
        Robot_Forward(80);
        Delay_ms(2000);

        Robot_Stop();
        Delay_ms(1000);

        Robot_Backward(80);
        Delay_ms(2000);

        Robot_Stop();
        Delay_ms(1000);
    }
}
