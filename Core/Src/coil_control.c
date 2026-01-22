/*
 * coil_control.c
 *
 *  Created on: Jan 7, 2026
 *      Author: ARozin
 */


#include "coil_control.h"
#include "gpio.h"

static volatile CoilState coil_state = COIL_OFF;

void COIL_Init(void)
{
    COIL_SetSafeOff();
}

void COIL_SetSafeOff(void)
{
    HAL_GPIO_WritePin(OUT1_GPIO_Port, OUT1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(OUT2_GPIO_Port, OUT2_Pin, GPIO_PIN_RESET);
    coil_state = COIL_OFF;
}

void COIL_StartDwell(void)
{
    HAL_GPIO_WritePin(OUT1_GPIO_Port, OUT1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(OUT2_GPIO_Port, OUT2_Pin, GPIO_PIN_SET);
    coil_state = COIL_DWELL;
}

void COIL_SparkEdge(void)
{
    HAL_GPIO_WritePin(OUT1_GPIO_Port, OUT1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(OUT2_GPIO_Port, OUT2_Pin, GPIO_PIN_RESET);
    coil_state = COIL_SPARK;
}

void COIL_StopAll(void)
{
    COIL_SetSafeOff();
}

CoilState COIL_GetState(void)
{
    return coil_state;
}

