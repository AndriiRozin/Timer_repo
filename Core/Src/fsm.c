/*
 * ignition_fsm.c
 *
 *  Created on: Dec 26, 2025
 *      Author: ARozin
 *
 *
 *	EXTI Pin (IN2) → period_us TIM14 → FSM_new_period → TM_schedule_delay → TIM16 → FSM callback → coil
 *
 *  Single Spark:
 *				DELAY_START → DWELL_END (SparkEdge) → SPARK_END (SafeOff, done++) →
 *				→  RECOVERY → (done==total) → SafeOff + WAITING_SPARK.
 *
 *	Multi Spark:
 *				SPARK_END (done++) → RECOVERY → GAP_NEXT_DWELL → DWELL_END → … пока done < total. *
 */

#include "fsm.h"              // public API FSM
#include "tim_scheduler.h"    // schedule_after_us16(...), TimerRole
#include "coil_control.h"
#include "gpio.h"
#include "tim.h"
#include <stddef.h>

/* ----------- Global variables FSM ----------- */
extern volatile uint32_t tim14_overflows;
extern TIM_HandleTypeDef htim14;
extern TIM_HandleTypeDef htim16;

/* ------------ FSM structures ---------------- */
FsmState fsm_state =
{
	.first_flag = true,
	.state = STATE_INIT
};

static SparkCtx ms_ctx = {0};

/* -------------- FSM functions ----------------- */
static inline uint32_t READ_US_SNAPSHOT_TIM14(void);


/* ------------ FSM_new_period ------------------
 * Accepts the period value measured by timer 14.
 * Checks for range errors.
 * Stores in a structure.
 * ----------------------------------------------
 * Input parameter  : period in microseconds
 * Output parameters: void
 * ----------------------------------------------*/
void FSM_new_period(uint32_t period_us)
{
	if (period_us < PERIOD_MIN_US) {
		period_us = PERIOD_MIN_US;
	}
    else if (period_us > PERIOD_MAX_US) {
    	period_us = PERIOD_MAX_US;
    }

	ms_ctx.period_us = period_us;
	COIL_SetSafeOff();
	FSM_setState(STATE_WAITING_SPARK);
	FSM_enter_WaitingSpark();
}


/* ------------ FSM_enter_WaitingSpark -----------
 * FSM: Enter to STATE_WAITING_SPARK state.
 * Calculate RPM for current period.
 * Find next FSM-state according RPM.
 * Jump to next FSM-state
 * ----------------------------------------------
 * Input parameter  : void
 * Output parameters: void
 * ----------------------------------------------*/
void FSM_enter_WaitingSpark(void)
{
	if(fsm_state.state != STATE_WAITING_SPARK) {
		return;
	}
	fsm_state.first_flag = false;

	FSM_CalculateRpm();
    if(ms_ctx.rpm <= RPM_MULTI_THRESHOLD) {
    	FSM_setState(STATE_MULTI_SPARK);
    	FSM_enter_IgnitionCommon();
    }
    else {
    	FSM_setState(STATE_SINGLE_SPARK);
    	FSM_enter_IgnitionCommon();
    }
}

/* ------------ FSM_enter_IgnitionCommon -----------
 * Check the FSM-state.
 * Calculate all time intervals for Sparks in this period.
 * Configure data to SingleSpark or MonoSpark mode.
 * Calculate correct spark time according Timer14
 * Start Timer16 to spark sequence
 * ----------------------------------------------
 * Input parameter  : void
 * Output parameters: void
 * ----------------------------------------------*/
void FSM_enter_IgnitionCommon(void)
{
    if ((fsm_state.state != STATE_SINGLE_SPARK) &&
    	 (fsm_state.state != STATE_MULTI_SPARK)) {
    	return;
    }
    if(!fsm_state.first_flag) {
        return;
    }
    fsm_state.first_flag = false;

    const int32_t  corrected_sensor_deg	= FSM_CorrectedSensorAngle();
    const uint32_t first_spark_us     	= FSM_AbsolutSparkPointInCurrentPeriod(corrected_sensor_deg);
    const uint32_t dwell_us           	= FSM_DwellDuration();

    ms_ctx.dwell_us       = dwell_us;
    ms_ctx.spark_us       = FSM_SparkDuration(first_spark_us);
    ms_ctx.first_spark_us = first_spark_us;
    ms_ctx.done           = 0;

    if (fsm_state.state == STATE_SINGLE_SPARK) {
        ms_ctx.total = SINGLE_PULSE;
    }
    else {
        ms_ctx.total = MULTI_PULSES;
    }

    const uint32_t delay_from_now = FSM_DwellStartPointInCurrentPeriod(first_spark_us, dwell_us);

    TM_schedule_delay_us(delay_from_now);
}


/************************************************************************************
 * @brief Exit routine for SINGLE_SPARK mode.
 *
 * This function performs a clean and immediate termination of the
 * single‑spark ignition sequence. It ensures the coil is safely turned off,
 * stops all Timer16 activity, clears any pending update interrupts, and resets
 * spark‑sequence counters.
 *
 * Actions performed:
 *   - Force the coil into a guaranteed safe‑off state via COIL_StopAll().
 *   - Fully stop TIM16 using TM_stop().
 *   - Clear any pending TIM16 IRQ to prevent late/delayed callbacks.
 *   - Reset multi‑spark context counters (done/total) to zero.
 *
 * @note Call this when leaving STATE_SINGLE_SPARK, typically from FSM_setState().
 *       Ensures no residual timing event or coil state persists after exit.
 *************************************************************************************/
void FSM_exit_SingleSpark(void)
{
	COIL_StopAll();  			//turn off coil safety
	TM_internal_stop();			//stop all Timer16
    NVIC_ClearPendingIRQ(TIM16_IRQn);

    ms_ctx.done = 0;
    ms_ctx.total = 0;
}

/************************************************************************************
 * @brief Exit routine for MULTI_SPARK mode.
 *
 * This function performs a clean and immediate termination of the
 * single‑spark ignition sequence. It ensures the coil is safely turned off,
 * stops all Timer16 activity, clears any pending update interrupts, and resets
 * spark‑sequence counters.
 *
 * Actions performed:
 *   - Force the coil into a guaranteed safe‑off state via COIL_StopAll().
 *   - Fully stop TIM16 using TM_stop().
 *   - Clear any pending TIM16 IRQ to prevent late/delayed callbacks.
 *   - Reset multi‑spark context counters (done/total) to zero.
 *
 * @note Call this when leaving STATE_SINGLE_SPARK, typically from FSM_setState().
 *       Ensures no residual timing event or coil state persists after exit.
 *************************************************************************************/
void FSM_exit_MultiSpark(void)
{
	COIL_StopAll();
	TM_internal_stop();
    NVIC_ClearPendingIRQ(TIM16_IRQn);

    ms_ctx.done = 0;
    ms_ctx.total = 0;
}



/* ------------ FSM_AbsolutSparkPointInCurrentPeriod -------------
 * Calculate time for 1 degree (with rounding) for current period.
 * Calculate spark time for real degree
 * ---------------------------------------------------------------
 * Input parameter  : sensor angle according sensor offset (+4 degree)
 * Output parameters: spark time in microseconds for this angle
 * -------------------------------------------------------------*/
uint32_t FSM_AbsolutSparkPointInCurrentPeriod(int32_t corrected_sensor_deg)
{
	const uint32_t one_degree_us = (ms_ctx.period_us + 180u) / 360u;  // round to nearest

	int64_t deg_us = (int64_t)corrected_sensor_deg * (int64_t)one_degree_us;
	int64_t P      = (int64_t)ms_ctx.period_us;
	int64_t t      = deg_us % P;
	if (t < 0) {
		t = t + P;
	}
	return (uint32_t)t;
}


/* ------------ FSM_CorrectedSensorAngle ------------------------
 * Calculate angle according sensor offset angle +4 degree.
 * ---------------------------------------------------------------
 * Input parameter  : void
 * Output parameters: angle in degree
 * -------------------------------------------------------------*/
int32_t FSM_CorrectedSensorAngle(void)
{
	const int32_t selected_deg   = FSM_GetAngle();
	return selected_deg - TDC_SENSOR_OFFSET_DEG;
}


/* ------------ FSM_DwellDuration --------------------------------
 * Calculate dwell duration (charge time).
 * ---------------------------------------------------------------
 * Input parameter  : void
 * Output parameters: dwell time in microseconds
 * -------------------------------------------------------------*/
uint32_t FSM_DwellDuration(void)
{
	uint32_t dwell_us = DWELL_PULSE_US;
	const uint32_t max_dwell_us = (uint32_t)(((uint64_t)ms_ctx.period_us * DWELL_MAX_FRACTION_Q15) >> 15);
	if (dwell_us > max_dwell_us) {
		dwell_us = max_dwell_us;
	}
	return dwell_us;
}


/* ------------ FSM_DwellStartPointInCurrentPeriod -------------------------
 * Calculate dwell start time in current period
 * according FSM-time consuming (calculated from Timer14)
 * -------------------------------------------------------------------------
 * Input parameter  : spark duration in microseconds
 *                  : dwell duration in microseconds
 * Output parameters: dwell start time in microseconds
 * ------------------------------------------------------------------------*/
uint32_t FSM_DwellStartPointInCurrentPeriod(uint32_t t_spark_us, uint32_t dwell_us)
{
	const uint32_t dwell_end_us   = t_spark_us;
	uint32_t dwell_start_us = 0;

	if(dwell_end_us > dwell_us) {
		dwell_start_us = dwell_end_us - dwell_us;
	}
	else {
		dwell_start_us = 0;
	}

	// Current time since the beginning of this period
	const uint32_t now_us = READ_US_SNAPSHOT_TIM14();
	uint32_t delay_from_now = 0;

	if(dwell_start_us > now_us) {
		delay_from_now = dwell_start_us - now_us;
	}
	else {
		delay_from_now = (ms_ctx.period_us - now_us) + dwell_start_us;
	}
	return delay_from_now;
}


/* ------------ FSM_SparkDuration -------------------------
 * Calculate spark duration in current period
 * --------------------------------------------------------
 * Input parameter  : first spark time in microseconds
 * Output parameters: spark duration start time in microseconds
 * --------------------------------------------------------*/
uint32_t FSM_SparkDuration(uint32_t first_spark_us)
{
	uint32_t spark_us = SPARK_PULSE_US;
	if (first_spark_us + spark_us > ms_ctx.period_us) {
		const uint32_t room = ms_ctx.period_us - first_spark_us;
		spark_us = (room > 0u) ? room : 0u;
	}
	return spark_us;
}


/* ------------ FSM_OnDelayElapsed -------------------------
 * Start coil dwell when delay timer elapsed
 * --------------------------------------------------------
 * Input parameter  : void
 * Output parameters: void
 * --------------------------------------------------------*/
void FSM_OnDelayStartElapsed(void)
{
	COIL_StartDwell();  									 	// turn on IGBT → start charge
    TM_schedule_after_us16(ms_ctx.dwell_us, TIMER_ROLE_DWELL_END);	// added to schedule dwell end
}


/* ------------ FSM_OnDwellElapsed -------------------------
 * Start spark when dwell timer elapsed
 * --------------------------------------------------------
 * Input parameter  : void
 * Output parameters: void
 * --------------------------------------------------------*/
void FSM_OnDwellEndElapsed(void)
{
    COIL_SparkEdge(); 											// charge finished → start spark
	TM_schedule_after_us16(ms_ctx.spark_us, TIMER_ROLE_SPARK_END); 	// add to schedule timer SPARK_END
}

/* ------------ FSM_OnRecoveryElapsed -------------------
 * InterSpark timer elapsed
 * if spark counter = 0 -> jump to FSM-state STATE_WAITING_SPARK
 * else -> continue MultiSpark sequence
 * --------------------------------------------------------
 * Input parameter  : void
 * Output parameters: void
 * --------------------------------------------------------*/
void FSM_OnRecoveryElapsed(void)
{
	if (ms_ctx.done < ms_ctx.total) {
		// go to new dwell->spark sequence
	    TM_schedule_after_us16(MS_COIL_RECOVERY_US, TIMER_ROLE_GAP_NEXT_DWELL);
	}
	else {
		// sequence finished → jump to FSM state STATE_WAITING_SPARK
		COIL_SetSafeOff();
	    FSM_setState(STATE_WAITING_SPARK);
	}
}

/* ------------ FSM_OnSparkEndElapsed -------------------
 * Spark timer elapsed
 * Start coil recovery timer
 * --------------------------------------------------------
 * Input parameter  : void
 * Output parameters: void
 * --------------------------------------------------------*/
void FSM_OnSparkEndElapsed(void) // TIMER_ROLE_SPARK_END
{
	COIL_SetSafeOff();		// Safety turn off coil

    ms_ctx.done++;			// count finished sparks

    // schedule next recovery timer
    TM_schedule_after_us16(MS_COIL_RECOVERY_US, TIMER_ROLE_RECOVERY);
}

/* ------------ FSM_OnMsGapElapsed -------------------
 * Gap Timer elapsed (delay between sparks including charge)
 * Start Dwell Timer
 * --------------------------------------------------------
 * Input parameter  : void
 * Output parameters: void
 * --------------------------------------------------------*/
void FSM_OnGapNextDwellElapsed(void)   // TIMER_ROLE_MS_GAP
{
    // new dwell → new spark when dwell elapsed
    TM_schedule_after_us16(ms_ctx.dwell_us, TIMER_ROLE_DWELL_END);
}

/* ------------ FSM_setState -------------------------------
 * Clean SINGLE_SPARK and MULTI_SPARK
 * Set new FSM-state
 * Set first state execution (true - first, false - next)
 * --------------------------------------------------------
 * Input parameter  : new FSM-state
 * Output parameters: void
 * --------------------------------------------------------*/
void FSM_setState(FsmEnum new_state)
{
	//clean Sparks states
    switch (fsm_state.state) {
        case STATE_SINGLE_SPARK:
            FSM_exit_SingleSpark();
            break;
        case STATE_MULTI_SPARK:
            FSM_exit_MultiSpark();
            break;
        default:
            break; // for WAITING_SPARK/INIT nothing to clean
    }

	fsm_state.state = new_state;
	fsm_state.first_flag = true;
}


/* ------------ FSM_CalculateRpm ---------------------------
 * Calculate RPM for current period
 * --------------------------------------------------------
 * Input parameter  : void
 * Output parameters: bool (true -OK, false - NOK)
 * --------------------------------------------------------*/
bool FSM_CalculateRpm(void)
{
	if(ms_ctx.period_us == 0u) {
		ms_ctx.rpm = 0;
		return false;
	}
	else {
		uint64_t rpm64 = (uint64_t)RPM_COEFF_INT / (uint64_t)ms_ctx.period_us;
		ms_ctx.rpm = (uint32_t)rpm64;
		return true;
	}
}

/* ------------ FSM_GetAngle ---------------------------
 * returns target ignition angle depending on RPM
 *   -low RPM (starter) → +4° ATDC
 *   -high RPM → -10° BTDC
 * --------------------------------------------------------
 * Input parameter  : void
 * Output parameters: angle in degree
 *          "+" -> ATDC (after  TDC)
 *          "-" -> BTDC (before TDC)
 * --------------------------------------------------------*/
int32_t FSM_GetAngle(void)
{
	const uint32_t rpm = ms_ctx.rpm;

if (rpm < 500u) return ANGLE_0_500_DEG;
if (rpm < 800u) return ANGLE_500_800_DEG;
if (rpm < 1000u) return ANGLE_800_1000_DEG;
if (rpm < 1250u) return ANGLE_1000_1250_DEG;
if (rpm < 1500u) return ANGLE_1250_1500_DEG;
if (rpm < 1750u) return ANGLE_1500_1750_DEG;
if (rpm < 2000u) return ANGLE_1750_2000_DEG;
if (rpm < 2250u) return ANGLE_2000_2250_DEG;
if (rpm < 2500u) return ANGLE_2250_2500_DEG;
if (rpm < 2750u) return ANGLE_2500_2750_DEG;
if (rpm < 3000u) return ANGLE_2750_3000_DEG;
if (rpm < 3250u) return ANGLE_3000_3250_DEG;
if (rpm < 3500u) return ANGLE_3250_3500_DEG;
if (rpm < 3750u) return ANGLE_3500_3750_DEG;
if (rpm < 4000u) return ANGLE_3750_4000_DEG;
if (rpm < 4250u) return ANGLE_4000_4250_DEG;
if (rpm < 4500u) return ANGLE_4250_4500_DEG;
if (rpm < 4750u) return ANGLE_4500_4750_DEG;
if (rpm < 5000u) return ANGLE_4750_5000_DEG;
if (rpm < 5250u) return ANGLE_5000_5250_DEG;
if (rpm < 5500u) return ANGLE_5250_5500_DEG;
if (rpm < 5750u) return ANGLE_5500_5750_DEG;
if (rpm < 6000u) return ANGLE_5750_6000_DEG;
if (rpm < 7000u) return ANGLE_6000_7000_DEG;   		//brake by wall of small angle
return ANGLE_7000_DEG;								//prevent owerturn

}

static inline uint32_t READ_US_SNAPSHOT_TIM14(void)
{
    uint32_t o_before, o_after;
    uint16_t cnt;
    do {
        o_before = tim14_overflows;
        cnt      = __HAL_TIM_GET_COUNTER(&htim14);
        o_after  = tim14_overflows;
    } while (o_after != o_before);

    return ((o_before << 16) | cnt);
}

