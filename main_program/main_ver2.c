#include "stm32f4xx.h"

#define SPEED_MAX        60
#define SPEED_BASE       40

float Kp = 15.0f;
float Ki = 0.0f;
float Kd = 5.0f;

float error = 0, last_error = 0, integral = 0;
int8_t last_valid_direction = 0; // -1: trai, 1: phai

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

    GPIOB->MODER &= ~(3U << (6 * 2));   GPIOB->MODER |=  (1U << (6 * 2));
    GPIOC->MODER &= ~(3U << (7 * 2));   GPIOC->MODER |=  (1U << (7 * 2));
}

void Motor_PWM_Init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;

    GPIOA->MODER &= ~((3U << (5 * 2)) | (3U << (9 * 2)));
    GPIOA->MODER |=  ((2U << (5 * 2)) | (2U << (9 * 2)));

    GPIOA->AFR[0] &= ~(0xFU << (5 * 4));        GPIOA->AFR[0] |=  (1U << (5 * 4));
    GPIOA->AFR[1] &= ~(0xFU << ((9 - 8) * 4));  GPIOA->AFR[1] |=  (1U << ((9 - 8) * 4));

    TIM2->PSC = 15; TIM2->ARR = 99;
    TIM2->CCMR1 |= (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM2->CCER |= TIM_CCER_CC1E;
    TIM2->CR1 |= TIM_CR1_CEN;

    TIM1->PSC = 15; TIM1->ARR = 99;
    TIM1->CCMR1 |= (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM1->CCER |= TIM_CCER_CC2E;
    TIM1->BDTR |= TIM_BDTR_MOE;
    TIM1->CR1 |= TIM_CR1_CEN;
}

void Control_Motor_Left(int32_t speed) {
    if (speed > 100)  speed = 100;
    if (speed < -100) speed = -100;

    if (speed >= 0) {
        GPIOB->BSRR = GPIO_BSRR_BR_6; GPIOC->BSRR = GPIO_BSRR_BS_7;
        TIM1->CCR2 = speed;
    } else {
        GPIOB->BSRR = GPIO_BSRR_BS_6; GPIOC->BSRR = GPIO_BSRR_BR_7;
        TIM1->CCR2 = -speed;
    }
}

void Control_Motor_Right(int32_t speed) {
    if (speed > 100)  speed = 100;
    if (speed < -100) speed = -100;

    if (speed >= 0) {
        GPIOA->BSRR = GPIO_BSRR_BR_7; GPIOA->BSRR = GPIO_BSRR_BS_6;
        TIM2->CCR1 = speed;
    } else {
        GPIOA->BSRR = GPIO_BSRR_BS_7; GPIOA->BSRR = GPIO_BSRR_BR_6;
        TIM2->CCR1 = -speed;
    }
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

        uint8_t is_lost = 0;

        switch (line_state) {
            case 0b11011: error = 0;   break;
            case 0b10011: error = -1;  last_valid_direction = -1; break;
            case 0b10111: error = -2;  last_valid_direction = -1; break;
            case 0b00111: error = -3;  last_valid_direction = -1; break;
            case 0b01111: error = -4;  last_valid_direction = -1; break;
            case 0b00011: error = -5;  last_valid_direction = -1; break;

            case 0b11001: error = 1;   last_valid_direction = 1; break;
            case 0b11101: error = 2;   last_valid_direction = 1; break;
            case 0b11100: error = 3;   last_valid_direction = 1; break;
            case 0b11110: error = 4;   last_valid_direction = 1; break;
            case 0b11000: error = 5;   last_valid_direction = 1; break;

            case 0b00000:
            case 0b10001: error = 0;   break;

            case 0b11111:
                is_lost = 1;
                break;
            default: break;
        }

        if (is_lost) {
            if (last_valid_direction == -1) {
                Control_Motor_Left(-30);
                Control_Motor_Right(50);
            } else if (last_valid_direction == 1) {
                Control_Motor_Left(50);
                Control_Motor_Right(-30);
            } else {
                Control_Motor_Left(0);
                Control_Motor_Right(0);
            }
        } else {
            integral += error;
            if(integral > 100) integral = 100;
            if(integral < -100) integral = -100;

            float derivative = error - last_error;
            float turn_output = (Kp * error) + (Ki * integral) + (Kd * derivative);
            last_error = error;

            int32_t speed_left  = SPEED_BASE + (int32_t)turn_output;
            int32_t speed_right = SPEED_BASE - (int32_t)turn_output;

            if(speed_left > SPEED_MAX)  speed_left = SPEED_MAX;
            if(speed_right > SPEED_MAX) speed_right = SPEED_MAX;

            Control_Motor_Left(speed_left);
            Control_Motor_Right(speed_right);
        }

        for(volatile uint32_t i = 0; i < 2000; i++);
    }
}
