/*
 * tim_scheduler.h
 *
 *  Created on: Dec 30, 2025
 *      Author: ARozin
 */

#ifndef INC_TIM_SCHEDULER_H_
#define INC_TIM_SCHEDULER_H_


#include <stdint.h>



/********************************************************************************************
 * @enum  TimerRole
 * @brief Semantic role of a single-shot TIM16 interval within the ignition sequence.
 * ------------------------------------------------------------------------------------------
 * @details
 * Each timer interval is assigned a role which determines which FSM callback
 * will be dispatched when TIM16 expires. This isolates timing mechanics from
 * ignition logic and makes the sequence strictly deterministic.
 *
 * Typical flow for one spark (or one element of a multi-spark packet):
 *
 *   DELAY_START → DWELL_END → SPARK_END → RECOVERY → GAP_NEXT_DWELL → DWELL_END → ...
 *
 * Roles:
 *
 * - TIMER_ROLE_NONE
 *      The scheduler is idle; no interval is armed.
 *      This role is set whenever TIM16 is stopped (TM_stop) or after a callback
 *      has been dispatched and no follow-up interval was scheduled.
 *
 * - TIMER_ROLE_DELAY_START
 *      Final short delay before the start of the dwell phase.
 *      On expiry: FSM_OnDelayStartElapsed() must start coil charging and schedule DWELL_END.
 *
 * - TIMER_ROLE_DELAY_CHUNK
 *      Internal transport role for long delays that do not fit into 16‑bit ARR.
 *      Each expiry schedules the next chunk until the full delay is exhausted.
 *      No FSM callback is invoked for this role.
 *
 * - TIMER_ROLE_DWELL_END
 *      End of the coil charging (dwell) phase.
 *      On expiry: FSM_OnDwellEndElapsed() issues the spark edge and schedules SPARK_END.
 *
 * - TIMER_ROLE_SPARK_END
 *      End of the spark window.
 *      On expiry: FSM_OnSparkEndElapsed() must safe-off the coil and schedule RECOVERY.
 *
 ************************************************************************************************/
typedef enum {
    TIMER_ROLE_NONE = 0,
    TIMER_ROLE_DELAY_START,
    TIMER_ROLE_DELAY_CHUNK,
    TIMER_ROLE_DWELL_END,
    TIMER_ROLE_SPARK_END,

	TIMER_ROLE_RECOVERY,
	TIMER_ROLE_GAP_NEXT_DWELL

} TimerRole;

extern volatile TimerRole current_timer_role;

#define TIM16_MAX_US   (60000u)   // stock below 65535 (to exclude off-by-one margins)
#define DELAY_CHUNK_US (50000u)   // chunk size for long delay

// ---- Schedulers ----
void TM_schedule_delay_us(uint32_t delay_us);
void TM_schedule_after_us16(uint32_t us, TimerRole role);
void TM_cancel_current_delay(void);
void TM_internal_stop(void);

// Role Handler (TIM16), executed from HAL_TIM_PeriodElapsedCallback()
void TIM16_PeriodElapsedHandler(void);

#endif /* INC_TIM_SCHEDULER_H_ */
