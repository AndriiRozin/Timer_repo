/*
 * ignition_fsm.h
 *
 *  Created on: Dec 26, 2025
 *      Author: ARozin
 */

#ifndef SRC_IGNITION_FSM_H_
#define SRC_IGNITION_FSM_H_


// ignition_fsm.h
#pragma once
#include <stdint.h>

typedef enum {
    IGN_STATE_IDLE = 0,  		// ready to work
    IGN_STATE_DELAY,			// waiting coil charge activate
	IGN_STATE_MONO_SPARK,		// coil mono spark process
	IGN_STATE_MULTI_SPARK,		// coil multi spark process
    IGN_STATE_STOP				// engine stopped ERROR
} IgnState;

extern volatile IgnState ig_state;

void FSM_Init(void);
void FSM_Tick10us(void);

void FSM_OnNewPeriodUs(uint32_t period_us); // постоянно обновляет rpm/TimeDegree/TenDegree, пересчитывает DelayPin6
void FSM_ResetEngineStallTimer(void);       // вызывать на каждом валидном фронте датчика (EXTI)


#endif /* SRC_IGNITION_FSM_H_ */
