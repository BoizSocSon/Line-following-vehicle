#include "stm32f4xx.h"

#define SPEED_BASE   60
#define SPEED_SLOW   25
#define SPEED_FAST   80
#define SPEED_TURN   65

void Sensor_GPIO_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;

    GPIOB->MODER &= ~((3U << (1 * 2))  | (3U << (2 * 2))  |
                      (3U << (13 * 2)) | (3U << (14 * 2)) | (3U << (15 * 2)));

    GPIOB->PUPDR &= ~((3U << (1 * 2))  | (3U << (2 * 2))  |
                      (3U << (13 * 2)) | (3U << (14 * 2)) | (3U << (15 * 2)));
}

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

void Action_Forward(uint32_t speed_l, uint32_t speed_r) {
    GPIOA->BSRR = GPIO_BSRR_BR_7;
    GPIOA->BSRR = GPIO_BSRR_BS_6;
    GPIOB->BSRR = GPIO_BSRR_BR_6;
    GPIOC->BSRR = GPIO_BSRR_BS_7;

    Set_Speed_Left(speed_l);
    Set_Speed_Right(speed_r);
}

void Action_Stop(void) {
    Set_Speed_Left(0);
    Set_Speed_Right(0);
    GPIOA->BSRR = GPIO_BSRR_BR_7 | GPIO_BSRR_BR_6;
    GPIOB->BSRR = GPIO_BSRR_BR_6;
    GPIOC->BSRR = GPIO_BSRR_BR_7;
}

int main(void) {
    Sensor_GPIO_Init();
    Motor_GPIO_Init();
    Motor_PWM_Init();

    while (1) {
        uint8_t pb2  = (GPIOB->IDR & GPIO_IDR_IDR_2)  ? 1 : 0;
        uint8_t pb1  = (GPIOB->IDR & GPIO_IDR_IDR_1)  ? 1 : 0;
        uint8_t pb15 = (GPIOB->IDR & GPIO_IDR_IDR_15) ? 1 : 0;
        uint8_t pb14 = (GPIOB->IDR & GPIO_IDR_IDR_14) ? 1 : 0;
        uint8_t pb13 = (GPIOB->IDR & GPIO_IDR_IDR_13) ? 1 : 0;

        uint8_t line_state = (pb2 << 4) | (pb1 << 3) | (pb15 << 2) | (pb14 << 1) | pb13;

        switch (line_state) {
            case 0b11011:
            case 0b10001:
            case 0b00000:
                Action_Forward(SPEED_BASE, SPEED_BASE);
                break;

            case 0b10111:
            case 0b10011:
                Action_Forward(SPEED_SLOW, SPEED_TURN);
                break;

            case 0b01111:
            case 0b00111:
            case 0b00011:
            case 0b00001:
                Action_Forward(SPEED_SLOW, SPEED_FAST);
                break;

            case 0b11101:
            case 0b11001:
                Action_Forward(SPEED_TURN, SPEED_SLOW);
                break;

            case 0b11110:
            case 0b11100:
            case 0b11000:
            case 0b10000:
                Action_Forward(SPEED_FAST, SPEED_SLOW);
                break;

            case 0b11111:
                Action_Stop();
                break;

            default:
                break;
        }
    }
}
