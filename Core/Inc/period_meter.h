/*
 * period_meter.h
 *
 *  Created on: Dec 26, 2025
 *      Author: ARozin
 */

#ifndef INC_PERIOD_METER_H_
#define INC_PERIOD_METER_H_


#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "stm32f0xx_hal.h"

void     PM_Init(void);
bool     PM_OnEdge(uint16_t gpio_Pin);
bool     PM_Ready(void);
uint32_t PM_GetPeriodUs(void);
uint32_t PM_GetRPM(uint32_t period_us);

static inline uint32_t PM_UsTo10usTicks(uint32_t us) {
    return us / 10u;
}




#endif /* INC_PERIOD_METER_H_ */
