/*
 * ignition.h
 *
 *  Created on: Dec 26, 2025
 *      Author: ARozin
 */

#ifndef INC_IGNITION_H_
#define INC_IGNITION_H_


#pragma once
#include <stdint.h>
#include "stm32f0xx_hal.h"

// Public parameters
extern volatile uint8_t  onlineDegree;  // lead angle (degrees)
extern volatile uint16_t timeCharging;  // coil charging time (in ticks of 10 µs)

// RPM
extern volatile uint32_t timeDegree;    // full revolution in ticks of 10 µs
extern volatile uint16_t tenDegree;     // 10 degrees in the same ticks
extern volatile uint32_t rpm;       	// RPM

// FLAGS
extern volatile uint16_t delayPin6;
extern volatile uint8_t  zeroSpark;
extern volatile uint32_t zeroRPM_cnt;


void IG_Init(void);
void IG_UpdateFromPeriodUs(uint32_t period_us);
void IG_RecalcDelay(void);
void IG_ProcessTick_10us(void);

// API Coil
//void IG_SparkOn(void);
//void IG_SparkOff(void);
//void IG_StartSpark(uint8_t time);


#endif /* INC_IGNITION_H_ */
