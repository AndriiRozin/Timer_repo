/*
 * ignition_fsm.c
 *
 *  Created on: Dec 26, 2025
 *      Author: ARozin
 */

#include "ignition_fsm.h"
#include "gpio.h"
#include "ignition.h"


// ==== FSM State ====
volatile IgnState ig_state = IGN_STATE_IDLE;

// ==== Internal Coil Charge Timer ====
static volatile uint16_t timeCharge = 0;

void run_state_idle();
void run_state_delay();
void run_state_mono_spark();
void run_state_multi_spark();
void run_state_stop();



// ==== API Coil manage ====
static inline void SparkOn(void)
{
    HAL_GPIO_WritePin(GPIOA, OUT1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, OUT2_Pin, GPIO_PIN_SET);
}

static inline void SparkOff(void)
{
    HAL_GPIO_WritePin(GPIOA, OUT1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, OUT2_Pin, GPIO_PIN_RESET);
}

static inline void StartSpark(uint16_t delay_10us)
{
    timeCharge = delay_10us;
    SparkOn();
}

// ==== FSM Init ====
void FSM_Init(void)
{
    ig_state     = IGN_STATE_IDLE;
    zeroRPM_cnt  = 0;
    timeCharge   = 0;
    delayPin6    = 0;
}

void FSM_OnNewPeriodUs(uint32_t period_us)
{
    // Пересчёт метрик
    timeDegree = period_us / 10u;
    tenDegree  = (10u * timeDegree) / 360u;      // 2-тактный, 1 импульс = 1 оборот
    rpm        = (period_us == 0u) ? 0u : (60000000u / period_us);

    // Пересчёт задержки
    delayPin6  = timeDegree - (tenDegree * onlineDegree) / 10u - timeCharge;

    // Сброс счётчика "двигатель стоит"
    zeroRPM_cnt = 0;

    // Если мы в состоянии stall — вернёмся в IDLE, дальше Tick решит следующий шаг
    if (ig_state == IGN_STATE_STOP) {
        ig_state = IGN_STATE_IDLE;
    }
}

// Сбрасывать «двигатель стоит» при каждом валидном фронте
void FSM_ResetEngineStallTimer(void)
{
    zeroRPM_cnt = 0;
}

// Главный тик FSM: каждые 10 мкс (TIM14 ISR)
void FSM_Tick10us(void)
{
    // Общая защита "двигатель стоит"
    if (zeroRPM_cnt >= 50000u) {    // 0.5 сек при 10 мкс
        rpm      = 0;
        SparkOff();
        ig_state = IGN_STATE_STOP;
        // В этом состоянии остаёмся, пока не придёт валидный период (см. IG_OnNewPeriodUs)
        return;
    }
    else {
        zeroRPM_cnt++;
    }

    switch (ig_state)
    {
    case IGN_STATE_IDLE:
    	run_state_idle();
        break;

    case IGN_STATE_DELAY:
    	run_state_delay();
        break;

    case IGN_STATE_MONO_SPARK:
    	run_state_mono_spark();
        break;

    case IGN_STATE_MULTI_SPARK:
    	run_state_multi_spark();
        break;

    case IGN_STATE_STOP:
    	run_state_stop();
        break;
    }
}

void run_state_idle()
{
    // Если есть ненулевая DelayPin6 и обороты высокие — уходим в DelayAdv
    if (delayPin6 > 0 && rpm >= 1000) {
        ig_state = IGN_STATE_DELAY;
    }
    // При низких оборотах можно запускать искру сразу (как у тебя в исходнике):
    else if (rpm > 0 && rpm < 1000) {
        StartSpark(timeCharge);
        //ig_state = IGN_STATE_SPARK;
    }
}

void run_state_delay()
{
	if (delayPin6 > 1) {
		delayPin6 --;
	}
	else if (delayPin6 == 1) {
		delayPin6--;
		// Старт dwell на высоких оборотах
		if (rpm >= 1000) {
			StartSpark(timeCharge);
			//ig_state = IGN_STATE_SPARK;
		} else {
			// Если обороты успели упасть — просто вернёмся в IDLE
			ig_state = IGN_STATE_IDLE;
		}
	}
}
void run_state_mono_spark()
{
	if (timeCharge != 0) {
		timeCharge --;
	}
	else {
		SparkOff();
		// После завершения dwell — назад в IDLE
		ig_state = IGN_STATE_IDLE;
	}
}

void run_state_multi_spark()
{
	if (timeCharge != 0) {
		timeCharge --;
	}
	else {
		SparkOff();
		// После завершения dwell — назад в IDLE
		ig_state = IGN_STATE_IDLE;
	}
}
void run_state_stop()
{
	// Ничего не делаем: остаёмся тут, пока IG_OnNewPeriodUs() не переведёт в IDLE
}

