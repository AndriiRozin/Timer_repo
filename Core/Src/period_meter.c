/*
 * period_meter.c
 *
 *  Created on: Dec 26, 2025
 *      Author: ARozin
 */

#include <stdbool.h>
#include "period_meter.h"
#include "tim.h"

// ---- PARAMETERS ----
#define MIN_EDGE_US     (150u)    // anti-chatter
#define EDGE_PIN        IN2_Pin   // PA4 (main.h)

// ---- INTERNAL VARIABLESS (ISR + main) ----
static volatile uint32_t s_last_tick = 0;   // TIM1->CNT last
static volatile uint32_t s_period_us = 0;   // period
static volatile bool s_ready = 0;

static inline uint32_t diff16(uint32_t cur, uint32_t prev)
{
    return (cur >= prev) ? (cur - prev) : (65536u - prev + cur);
}

void PM_Init(void)
{
//    s_last_tick = htim1.Instance->CNT;
//    s_period_us = 0;
//    s_ready     = false;
}

bool PM_OnEdge(uint16_t GPIO_Pin)
{
//    if (GPIO_Pin != EDGE_PIN) {
//    	return false;
//    }
//
//    uint32_t cur = htim1.Instance->CNT;
//    uint32_t dt  = diff16(cur, s_last_tick);
//    s_last_tick  = cur;
//
//    if (dt < MIN_EDGE_US) {
//        return false; // cut noise
//    }

//    s_period_us = dt;
//    s_ready     = true;
    return true;
}

bool PM_Ready(void)
{
    return s_ready;
}

uint32_t PM_GetPeriodUs(void)
{
    s_ready = false;
    return s_period_us;
}

uint32_t PM_GetRPM(uint32_t period_us)
{
    return (period_us == 0u) ? 0u : (60000000u / period_us);
}
