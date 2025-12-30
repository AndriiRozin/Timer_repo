/*
 * ignition.c
 *
 *  Created on: Dec 26, 2025
 *      Author: ARozin
 */


#include "ignition.h"
#include "gpio.h"

// ---- GLOBAL VARIABLES ----
volatile uint8_t  onlineDegree = 0;
volatile uint16_t timeStorage  = 0;

volatile uint32_t timeDegree   = 0;
volatile uint16_t tenDegree    = 0;
volatile uint32_t rpm          = 0;

volatile uint16_t delayPin6    = 0;
volatile uint8_t  zeroSpark    = 0;
volatile uint32_t zeroRPM_cnt  = 0;

// LOCAL COUNTERS
static volatile uint16_t timeCharge  = 0;

void IG_Init(void)
{
    onlineDegree = 0;
    timeStorage  = 0;
    zeroSpark    = 0;
    timeCharge   = 0;
    zeroSpark    = 0;
}

void IG_UpdateFromPeriodUs(uint32_t period_us)
{
    timeDegree = period_us / 10u;
    tenDegree  = (10u * timeDegree) / 360u;
    rpm        = (period_us == 0u) ? 0u : (60000000u / period_us);
}

void IG_RecalcDelay(void)
{
    // DelayPin6 = T_rev - T_adv - dwell
    delayPin6 = timeDegree - (tenDegree * onlineDegree) / 10u - timeStorage;
}


// Вспомогательная функция, чтобы сбрасывать «двигатель стоит» при фронтах датчика
void Ignition_ResetZeroRpmTimer(void)
{
    zeroRPM_cnt = 0;
}

