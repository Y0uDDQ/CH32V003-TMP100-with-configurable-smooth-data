/********************************** (C) COPYRIGHT *******************************
 * File Name          : main.c
 * Author             : WCH
 * Version            : V1.0.0
 * Date               : 2023/12/25
 * Description        : Main program body.
 *********************************************************************************
 * Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
 * Attention: This software (modified or not) and binary are used for 
 * microcontroller manufactured by Nanjing Qinheng Microelectronics.
 *******************************************************************************/



#include "debug.h"
#include "ch32v00x_i2c.h"
#include "ch32v00x_usart.h"
#include "ch32v00x_tim.h"
#include <stdlib.h>   // §Õ§Ý§ñ labs()



/* Global define */

// TMP100
#define SENSOR_I2C_ADDR      0x48u  // for ADD0, ADD1 = 1 from TMP100 datasheet (addr select pins - slave address)
#define SENSOR_REG_TEMP      0x00u  // TMP100 uses poiner reg for selecting needed to transive data to I/O control interface, 00 is temperature reg
#define SENSOR_REG_CONFIG    0x01u  // 01 is configuration reg
#define SENSOR_DATA_BYTES    2u     // for 12 bit resolution temperature data is 2 bytes, 4 low-order bits in second byte is empty
#define SENSOR_CFG_12BIT     0x60u  // 6,7-th bits for setting resolution mode R0, R1 from datasheet

#define SMOOTH_SAMPLES       5u     // for 11 - 12 bit resolution mode delay is 320 - 640 ms!



/* Global Variable */

// Interfaces
I2C_InitTypeDef I2C_InitStruct;
USART_InitTypeDef USART_InitStruct;

// Flags
volatile uint8_t sensor_read_event = 0;
static int32_t  smooth_sum   = 0;
static uint16_t smooth_count = 0;


/*********************************************************************
 * @fn      I2C_My_Init
 *
 * @brief   Enables needed CLK, GPIO and I2C conf
 *
 * @return  none
 */
void I2C_My_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    // GPIOC and AFIO CLK
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO, ENABLE);

    // I2C1 CLK
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);

    // Default values for GPIO struct
    GPIO_StructInit(&GPIO_InitStructure);

    // Change fields of structure (all of them in this case)
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_1 | GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_OD;

    GPIO_Init(GPIOC, &GPIO_InitStructure);

    I2C_StructInit(&I2C_InitStruct);
    I2C_Init(I2C1, &I2C_InitStruct);
    I2C_Cmd(I2C1, ENABLE);
}

/*********************************************************************
 * @fn      USART_My_Init
 *
 * @brief   Enables needed CLK, GPIO and USART conf
 *
 * @return  none
 */
void USART_My_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD | RCC_APB2Periph_AFIO
                          | RCC_APB2Periph_USART1, ENABLE);

    // PD5 (TX)
    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    USART_StructInit(&USART_InitStruct);
    USART_InitStruct.USART_BaudRate            = baudrate;
    USART_InitStruct.USART_WordLength          = USART_WordLength_8b;
    USART_InitStruct.USART_StopBits            = USART_StopBits_1;
    USART_InitStruct.USART_Parity              = USART_Parity_No;
    USART_InitStruct.USART_Mode                = USART_Mode_Tx;
    USART_InitStruct.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(USART1, &USART_InitStruct);

    USART_Cmd(USART1, ENABLE);
}

/*********************************************************************
 * @fn      Temp_Timer_Config
 *
 * @brief   Enables needed CLK, interrupt and TIM conf
 *
 * @return  none
 */
void Temp_Timer_Config(uint16_t period_ms)
{
    TIM_TimeBaseInitTypeDef TIM_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_TimeBaseStructInit(&TIM_InitStructure);

    TIM_InitStructure.TIM_Prescaler = 4799;                 // 48MHz / 4800 = 10kHz (1 tick = 0.1 ms) 4799 - because of specific CH, STM prescaler reg
    TIM_InitStructure.TIM_Period    = period_ms * 10 - 1;   // for generating interrupt ~period ms
    TIM_TimeBaseInit(TIM2, &TIM_InitStructure);

    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);
    TIM_Cmd(TIM2, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

void TIM2_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM2_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)
    {
        sensor_read_event = 1;      // all in main function because of I2C can broke all
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    }
}

/*********************************************************************
 * @fn      TMP100_SetResolution12Bit
 *
 * @brief   Writes 11 into R0, R1 fields of configuration register of TMP100 sensor
 *
 * @return  none
 */
void TMP100_SetResolution12Bit(void)
{
    while(I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY));
    I2C_GenerateSTART(I2C1, ENABLE);
    while(!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT));

    I2C_Send7bitAddress(I2C1, SENSOR_I2C_ADDR << 1, I2C_Direction_Transmitter);
    while(!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED));

    I2C_SendData(I2C1, SENSOR_REG_CONFIG);
    while(!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED));

    I2C_SendData(I2C1, SENSOR_CFG_12BIT);
    while(!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED));

    I2C_GenerateSTOP(I2C1, ENABLE);
}

/*********************************************************************
 * @fn      TMP100_ReadTempRaw12
 *
 * @brief   Reads temperature data from TMP100 sensor that works in 12 bit resolution format
 *          Structure of data according to datasheet:
 *            Byte1: T11 T10 T9 T8 T7 T6 T5 T4
 *            Byte2: T3  T2  T1  T0  0  0  0  0
 *
 * @return  int16_t - 12 bit temperature format shifted by 4
 */
int16_t TMP100_ReadTempRaw12(void)
{
    uint8_t data[SENSOR_DATA_BYTES] = {0};

    // Writing stage: Pointer Register = Temperature
    while(I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY));
    I2C_GenerateSTART(I2C1, ENABLE);
    while(!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT));

    I2C_Send7bitAddress(I2C1, SENSOR_I2C_ADDR << 1, I2C_Direction_Transmitter);
    while(!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED));

    I2C_SendData(I2C1, SENSOR_REG_TEMP);
    while(!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED));

    // Reading stage: repeated START and reading 2 bytes
    I2C_GenerateSTART(I2C1, ENABLE);
    while(!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT));

    I2C_Send7bitAddress(I2C1, SENSOR_I2C_ADDR << 1, I2C_Direction_Receiver);
    while(!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED));

    for(uint8_t i = 0; i < SENSOR_DATA_BYTES; i++)
    {
        if(i == SENSOR_DATA_BYTES - 1)
        {
            // Before receiving the last byte - remove ACK and set STOP
            I2C_AcknowledgeConfig(I2C1, DISABLE);
            I2C_GenerateSTOP(I2C1, ENABLE);
        }
        while(!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_RECEIVED));
        data[i] = I2C_ReceiveData(I2C1);
    }

    I2C_AcknowledgeConfig(I2C1, ENABLE); // return ACK for future transaction

    // Assemble the 16-bit word (MSB first) and shift it right by 4, to get the true 12-bit two's complement code.
    int16_t raw16 = (int16_t)((data[0] << 8) | data[1]);
    int16_t code12 = (int16_t)(raw16 >> 4); // arithmetic shift preserves sign

    return code12;
}

/*********************************************************************
 * @fn      TMP100_CodeToMilliCelsius
 *
 * @brief   Converts 12 bit binary value to temperature mC to avoid floats
 *          
 *
 * @return  Temperature in mC
 */
static inline int32_t TMP100_CodeToMilliCelsius(int16_t code12)
{
    // According to datasheet - step is 62.5 mC, to convert avoiding float code12 * 62.5 = code * (125/2)
    return ((int32_t)code12 * 125) / 2;
}

/*********************************************************************
 * @fn      main
 *
 * @brief   Main program.
 *
 * @return  none
 */
int main(void)
{
    I2C_My_Init();
    USART_My_Init(115200);

    TMP100_SetResolution12Bit();

    Temp_Timer_Config(200);

    while(1)
    {
        if(sensor_read_event)   // After IRQHandler set sensor_read_event flag
        {
            sensor_read_event = 0;

            int16_t code12 = TMP100_ReadTempRaw12();

            smooth_sum += code12;
            smooth_count++;

            if(smooth_count >= SMOOTH_SAMPLES)  // SMOOTH_SAMPLES samples before smoothing data
            {
                int32_t avg_code12 = smooth_sum / (int32_t)SMOOTH_SAMPLES;
                int32_t milli_c    = TMP100_CodeToMilliCelsius((int16_t)avg_code12);

                // printf may work from debug.h
                printf("T=%ld.%03ld C\r\n", (long)(milli_c / 1000), (long)(labs(milli_c) % 1000)); // mC to C with three decimal places to the right of the point.

                smooth_sum   = 0;
                smooth_count = 0;
            }
        }
    }
}