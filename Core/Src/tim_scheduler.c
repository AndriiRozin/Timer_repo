/*
 * tim_scheduler.c
 *
 *  Created on: Dec 30, 2025
 *      Author: ARozin
 */


#include "tim_scheduler.h"
#include "tim.h"
#include "fsm.h"

// variables
volatile TimerRole current_timer_role = TIMER_ROLE_NONE;
static volatile uint32_t remaining_delay_us = 0;




/*****************************№№№***********************************************
 * @brief Schedule a microsecond delay using 16‑bit hardware timer.
 * -----------------------------------------------------------------------------
 * The function handles both short delays (which fit into a 16‑bit timer period)
 * and very long delays by splitting them into multiple chunks.
 *
 * Logic:
 *  - If delay_us == 0:
 *        Schedules minimum possible delay (1 µs).
 *
 *  - If delay_us <= TIM16_MAX_US:
 *        The full delay fits into 16-bit timer → load directly.
 *
 *  - If delay_us > TIM16_MAX_US:
 *        The delay is too large for one timer load → switch to LONG DELAY mode:
 *        * Store total remaining time.
 *        * Schedule the first chunk (DELAY_CHUNK_US or remaining value).
 *        * When chunk finishes, FSM callback will schedule next chunk.
 *
 * @param delay_us  Required delay in microseconds.
 *
 * @note Timer roles:
 *        - TIMER_ROLE_DELAY_START: first/normal delay.
 *        - TIMER_ROLE_DELAY_CHUNK: long-delay continuation chunks.
 ***********************************************************************************/
void TM_schedule_delay_us(uint32_t delay_us)
{
    if (delay_us == 0u) {
        // set short interval = 1 uS -> FSM_OnDelayElapsed()
        TM_schedule_after_us16(1u, TIMER_ROLE_DELAY_START);
        return;
    }

    if (delay_us <= TIM16_MAX_US) {
    	// delay_us can be load to 16-bit timer
        TM_schedule_after_us16(delay_us, TIMER_ROLE_DELAY_START);
    } else {
    	// delay_us very big: can't load to 16-bit timer.
    	// use DELAY_LONG mode
        remaining_delay_us = delay_us;
        // start first «part» of delay_us
        uint32_t chunk = (remaining_delay_us > DELAY_CHUNK_US) ? DELAY_CHUNK_US : remaining_delay_us;
        remaining_delay_us -= chunk;
        TM_schedule_after_us16(chunk, TIMER_ROLE_DELAY_CHUNK);
    }
}


/* -------------------------------------------------------------------------------------------
 * @brief  Schedule a single-shot TIM16 interval (in microseconds) with a specific role.
 * -------------------------------------------------------------------------------------------
 * @param  us    Interval in microseconds. When TIM16 runs at 1 MHz (1 tick = 1 μs),
 *               the function programs ARR = (us > 0) ? (us - 1) : 0 to achieve the
 *               requested delay. For us == 0, the timer will fire on the next update.
 * ------------------------------------------------------------------------------------------
 * @param  role  Timer role to be dispatched on update interrupt (see @ref TimerRole)
 * ------------------------------------------------------------------------------------------
 * @note   This function:
 *         - Disables TIM16, clears counter and update flag, programs ARR for 1 μs tick.
 *         - Stores the desired role in @ref current_timer_role.
 *         - Enables update interrupt and starts TIM16.
 *         - The actual callback should be dispatched from HAL_TIM_PeriodElapsedCallback()
 *           via your @ref TIM16_PeriodElapsedHandler(), which routes by @ref current_timer_role.
 *
 * @warning Ensure @p us fits 16-bit ARR (typically ≤ 65535 for 1 μs tick).
 *          Use @ref TM_schedule_delay_us() for longer delays: it chunks large intervals
 *          under TIMER_ROLE_DELAY_LONG and finishes with TIMER_ROLE_DELAY_TO_DWELL.
 *
 * @pre    TIM16 must be configured to 1 MHz (1 μs per tick). GPIO/coil safety defaults
 *         should be guaranteed outside this function.
 *
 * @impl   The function is non-blocking; it arms the timer and returns immediately.
 * ------------------------------------------------------------------------------------------ */
void TM_schedule_after_us16(uint32_t us, TimerRole role)
{
    // fully stop previous state
    TM_internal_stop();

    // configure timer
    __HAL_TIM_SET_COUNTER(&htim16, 0);
    // set timer:   1 tick = 1 μs → ARR = us - 1
    __HAL_TIM_SET_AUTORELOAD(&htim16, (us > 0) ? (us - 1) : 0);

    // set role
    current_timer_role = role;

    // enable interrupt cleanly
    __HAL_TIM_CLEAR_IT(&htim16, TIM_IT_UPDATE);
    NVIC_ClearPendingIRQ(TIM16_IRQn);

    // start timer + IT
    __HAL_TIM_ENABLE_IT(&htim16, TIM_IT_UPDATE);
    __HAL_TIM_ENABLE(&htim16);
}

/*----------------------------------------------------------------------------------------------
 * @brief  Cancel the currently scheduled initial delay (DELAY_TO_DWELL / DELAY_LONG).
 * ---------------------------------------------------------------------------------------------
 * @note   This function aborts the delay chain used by @ref TM_schedule_delay_us():
 *         - If the active role is TIMER_ROLE_DELAY_TO_DWELL (final short delay before dwell),
 *           or TIMER_ROLE_DELAY_LONG (chunked long delay), the function:
 *             • Disables TIM16 update interrupt.
 *             • Stops TIM16.
 *             • Resets @ref current_timer_role to TIMER_ROLE_NONE.
 *             • Clears @ref remaining_delay_us (sets to 0).
 *         - For any other role (e.g., DWELL, SPARK_END, INTERSPARK, MS_GAP), the function
 *           does nothing — it only targets the "initial delay" phase.
 * ----------------------------------------------------------------------------------------------
 * @warning Use this to cancel the **pre‑dwell delay** (new sensor edge, period changed, or
 *          entering safe‑state). It does not cancel already running DWELL/SPARK sequences.
 *          If you must abort all scheduled ignition timers, provide a broader API
 *          (e.g., TM_cancel_all_roles()) and call it instead.
 * ----------------------------------------------------------------------------------------------
 * @pre    TIM16 is configured to 1 MHz (1 μs per tick). Ensure GPIO/coil safe‑off state
 *         is enforced by the FSM when aborting the ignition cycle.
 * ----------------------------------------------------------------------------------------------
 * @impl   Non‑blocking: stops the timer and returns immediately. Safe to call from
 *         main context; avoid calling from inside TIM16 ISR unless designed for it.
 * ---------------------------------------------------------------------------------------------*/
void TM_cancel_current_delay(void)
{
    if (current_timer_role == TIMER_ROLE_DELAY_START ||
        current_timer_role == TIMER_ROLE_DELAY_CHUNK)
    {
        __HAL_TIM_DISABLE_IT(&htim16, TIM_IT_UPDATE);
        __HAL_TIM_CLEAR_IT(&htim16, TIM_IT_UPDATE);
        __HAL_TIM_DISABLE(&htim16);
        NVIC_ClearPendingIRQ(TIM16_IRQn);

        current_timer_role = TIMER_ROLE_NONE;
        remaining_delay_us = 0;
    }
}


/*************************************************************************************
 * @brief Stop the 16‑bit timer and reset delay state.
 *
 * This function performs a universal and explicit shutdown of the timer used
 * for delay scheduling. It disables the update interrupt, stops the hardware
 * timer, and clears internal state variables responsible for delay tracking.
 *
 * Actions performed:
 *   - Disable TIM16 update interrupt.
 *   - Stop TIM16 counter.
 *   - Reset current timer role to TIMER_ROLE_NONE.
 *   - Clear remaining_delay_us to abort any long-delay sequence.
 *
 * @note Use this function when you need a guaranteed full stop of the timer,
 *       including cleanup of all delay-related FSM states.
 ************************************************************************************/
void TM_internal_stop(void)
{
    // 1: Disable TIM16 interrupt source
    __HAL_TIM_DISABLE_IT(&htim16, TIM_IT_UPDATE);

    // 2: Clear TIM16 update flag
    __HAL_TIM_CLEAR_IT(&htim16, TIM_IT_UPDATE);

    // 3: Clear NVIC pending bit (CRITICAL!)
    NVIC_ClearPendingIRQ(TIM16_IRQn);

    // 4: Stop the timer
    __HAL_TIM_DISABLE(&htim16);

    current_timer_role = TIMER_ROLE_NONE;
    remaining_delay_us = 0;
}



/*****************************************************************************
 * @brief TIM16 update interrupt handler for delay/FSM timing events.
 *
 * This handler is called when TIM16 reaches its configured period.
 * It disables the timer and dispatches the event to the correct FSM handler
 * depending on the current timer role. It also manages long delays that
 * require chunked processing.
 *
 * Behavior by timer role:
 *   - TIMER_ROLE_DELAY_START:
 *        One-shot delay completed → call FSM_OnDelayStartElapsed().
 *
 *   - TIMER_ROLE_DELAY_CHUNK:
 *        Part of a long delay elapsed.
 *        If remaining_delay_us > 0:
 *            Schedule next chunk (DELAY_CHUNK_US or remaining remainder).
 *        Else:
 *            Long delay finished → call FSM_OnDelayStartElapsed().
 *
 *   - TIMER_ROLE_DWELL_END:
 *        Dwell interval finished → call FSM_OnDwellEndElapsed().
 *
 *   - TIMER_ROLE_SPARK_END:
 *        Spark interval finished → call FSM_OnSparkEndElapsed().
 *
 *   - Default:
 *        No valid role → ignore (failsafe).
 *
 * @note This function must be called from HAL_TIM_PeriodElapsedCallback()
 *       or directly from the IRQ handler depending on HAL configuration.
 ****************************************************************************/
void TIM16_PeriodElapsedHandler(void)
{
    __HAL_TIM_DISABLE_IT(&htim16, TIM_IT_UPDATE);
    __HAL_TIM_DISABLE(&htim16);
    __HAL_TIM_CLEAR_IT(&htim16, TIM_IT_UPDATE);
    NVIC_ClearPendingIRQ(TIM16_IRQn);

    // dispatch FSM callback by timer role
    switch (current_timer_role) {
        case TIMER_ROLE_DELAY_START:				// before dwell
        	current_timer_role = TIMER_ROLE_NONE;
        	FSM_OnDelayStartElapsed();
            break;

        case TIMER_ROLE_DELAY_CHUNK:
            if (remaining_delay_us > 0u) {
                uint32_t chunk = (remaining_delay_us > DELAY_CHUNK_US) ? DELAY_CHUNK_US : remaining_delay_us;
                remaining_delay_us -= chunk;
                TM_schedule_after_us16(chunk, TIMER_ROLE_DELAY_CHUNK);
            } else {
            	current_timer_role = TIMER_ROLE_NONE;
            	FSM_OnDelayStartElapsed();
            }
            break;

        case TIMER_ROLE_DWELL_END:					// dwell finished → spark edge
        	current_timer_role = TIMER_ROLE_NONE;
        	FSM_OnDwellEndElapsed();
            break;

        case TIMER_ROLE_SPARK_END:					// spark finished → recovery
        	current_timer_role = TIMER_ROLE_NONE;
            FSM_OnSparkEndElapsed();
            break;

        default:
        	current_timer_role = TIMER_ROLE_NONE;
            break;
    }
}

