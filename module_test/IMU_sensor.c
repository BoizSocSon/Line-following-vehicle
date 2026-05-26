#include "stm32f4xx.h"
#include <stdio.h>

#define MPU6050_ADDR  (0x68 << 1)

void delay_ms(uint32_t ms);

void UART2_Init(void);
void UART2_SendChar(char c);
void UART2_SendString(char *str);

void I2C1_Init(void);
void I2C1_Write(uint8_t reg, uint8_t data);
uint8_t I2C1_Read(uint8_t reg);

void MPU6050_Init(void);

int16_t MPU_Read16(uint8_t reg);

char buffer[100];

int main(void)
{
    UART2_Init();
    I2C1_Init();

    MPU6050_Init();

    UART2_SendString("MPU6050 Started\r\n");

    int16_t ax_offset = -780;
    int16_t ay_offset = 0;
    int16_t az_offset = 16800;

    int16_t ax;
	int16_t ay;
	int16_t az;

    while(1)
    {
        int32_t sum_ax = 0;
        int32_t sum_ay = 0;
        int32_t sum_az = 0;

        for(int i = 0; i < 10; i++)
        {
            sum_ax += MPU_Read16(0x3B);
            sum_ay += MPU_Read16(0x3D);
            sum_az += MPU_Read16(0x3F);
        }

        ax = (sum_ax / 10) - ax_offset;
        ay = (sum_ay / 10) - ay_offset;
        az = (sum_az / 10) - az_offset;

        sprintf(buffer,
                "AX=%d AY=%d AZ=%d\r\n",
                ax, ay, az);

        UART2_SendString(buffer);

        delay_ms(500);
    }
}

void delay_ms(uint32_t ms)
{
    for(uint32_t i = 0; i < ms * 4000; i++);
}

void UART2_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    GPIOA->MODER |= (2 << 4);

    GPIOA->AFR[0] |= (7 << 8);

    USART2->BRR = 0x0683;

    USART2->CR1 |= USART_CR1_TE;
    USART2->CR1 |= USART_CR1_UE;
}

void UART2_SendChar(char c)
{
    while(!(USART2->SR & USART_SR_TXE));
    USART2->DR = c;
}

void UART2_SendString(char *str)
{
    while(*str)
    {
        UART2_SendChar(*str++);
    }
}

void I2C1_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;

    // PB8 PB9 AF mode
    GPIOB->MODER |= (2 << 16) | (2 << 18);

    // Open drain
    GPIOB->OTYPER |= (1 << 8) | (1 << 9);

    // Pull-up
    GPIOB->PUPDR |= (1 << 16) | (1 << 18);

    // AF4
    GPIOB->AFR[1] |= (4 << 0) | (4 << 4);

    // Reset I2C
    I2C1->CR1 |= I2C_CR1_SWRST;
    I2C1->CR1 &= ~I2C_CR1_SWRST;

    I2C1->CR2 = 16;

    I2C1->CCR = 80;

    I2C1->TRISE = 17;

    I2C1->CR1 |= I2C_CR1_PE;
}

void I2C1_Write(uint8_t reg, uint8_t data)
{
    while(I2C1->SR2 & I2C_SR2_BUSY);

    I2C1->CR1 |= I2C_CR1_START;
    while(!(I2C1->SR1 & I2C_SR1_SB));

    I2C1->DR = MPU6050_ADDR;
    while(!(I2C1->SR1 & I2C_SR1_ADDR));

    (void)I2C1->SR2;

    while(!(I2C1->SR1 & I2C_SR1_TXE));
    I2C1->DR = reg;

    while(!(I2C1->SR1 & I2C_SR1_TXE));
    I2C1->DR = data;

    while(!(I2C1->SR1 & I2C_SR1_BTF));

    I2C1->CR1 |= I2C_CR1_STOP;
}

uint8_t I2C1_Read(uint8_t reg)
{
    uint8_t data;

    while(I2C1->SR2 & I2C_SR2_BUSY);

    I2C1->CR1 |= I2C_CR1_START;
    while(!(I2C1->SR1 & I2C_SR1_SB));

    I2C1->DR = MPU6050_ADDR;
    while(!(I2C1->SR1 & I2C_SR1_ADDR));

    (void)I2C1->SR2;

    while(!(I2C1->SR1 & I2C_SR1_TXE));

    I2C1->DR = reg;

    while(!(I2C1->SR1 & I2C_SR1_BTF));

    I2C1->CR1 |= I2C_CR1_START;
    while(!(I2C1->SR1 & I2C_SR1_SB));

    I2C1->DR = MPU6050_ADDR | 1;

    while(!(I2C1->SR1 & I2C_SR1_ADDR));

    I2C1->CR1 &= ~I2C_CR1_ACK;

    (void)I2C1->SR2;

    I2C1->CR1 |= I2C_CR1_STOP;

    while(!(I2C1->SR1 & I2C_SR1_RXNE));

    data = I2C1->DR;

    return data;
}

int16_t MPU_Read16(uint8_t reg)
{
    uint8_t high = I2C1_Read(reg);
    uint8_t low  = I2C1_Read(reg + 1);

    return (high << 8) | low;
}

void MPU6050_Init(void)
{
	I2C1_Write(0x1A, 0x03);
}
