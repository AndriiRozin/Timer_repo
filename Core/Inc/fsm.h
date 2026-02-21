
#ifndef FSM_H
#define FSM_H

#include <stdint.h>
#include <stdbool.h>
#include "tim_scheduler.h"

#ifdef __cplusplus
extern "C" {
#endif



// ==== Ignition FSM states ====
typedef enum {
    STATE_INIT = 0,
    STATE_WAITING_SPARK,
    STATE_SINGLE_SPARK,
    STATE_MULTI_SPARK
} FsmEnum;



typedef struct
{
	FsmEnum state;
	bool first_flag;
}FsmState;

typedef struct {
	uint32_t period_us;			// current period in us
	uint32_t rpm;				// RPM for this period
    uint8_t  total;				// planned pulses in the package
    uint8_t  done;				// pulses already executed
    uint32_t dwell_us;			// dwell duration for this period
    uint32_t spark_us;			// spark duration for this period
    uint32_t first_spark_us;	// absolute time of the first spark within the current period
} SparkCtx;

#define TIMER_TICK_US 				1u             	// 1 uS
#define RPM_COEFF_INT  				60000000u  		// 60 * 1e6 / 1 µs

#define PERIOD_MIN_US   			200u			// 200uS → 30 000 RPM
#define PERIOD_MAX_US   			1000000u		// 1 000 000μS → 1 second → 60 RPM

#define RPM_MULTI_THRESHOLD 		480u			// ~480 RPM period ≈ 125 000 μs
#define TDC_SENSOR_OFFSET_DEG  		4  				// TDC +4° (ATDC)

#define ANGLE_0_500_DEG             25 				//Start from late angle +25°
#define ANGLE_500_800_DEG           22 				//Slightly move angle to +22° if burst
#define ANGLE_800_1000_DEG         -18  			//Rapid shifts to early angle -15°
#define ANGLE_1000_1250_DEG        -20	  			//start slope to optimal -43°
#define ANGLE_1250_1500_DEG        -21  			//slope to -43°
#define ANGLE_1500_1750_DEG        -22  			//slope to -43°
#define ANGLE_1750_2000_DEG        -23  			//slope to -43°
#define ANGLE_2000_2250_DEG        -26  			//slope to -43°
#define ANGLE_2250_2500_DEG        -29  			//slope to -43°
#define ANGLE_2500_2750_DEG        -32  			//slope to -43°
#define ANGLE_2750_3000_DEG        -35  			//slope to -43°
#define ANGLE_3000_3250_DEG        -38  			//slope to -43°
#define ANGLE_3250_3500_DEG        -40  			//slope to -43°
#define ANGLE_3500_3750_DEG        -42  			//slope to -43°
#define ANGLE_3750_4000_DEG        -43  			//slope to -43°
#define ANGLE_4000_4250_DEG        -42   			//downslope to -30°
#define ANGLE_4250_4500_DEG        -40   			//
#define ANGLE_4500_4750_DEG        -38   			//
#define ANGLE_4750_5000_DEG        -37 	 	 		//
#define ANGLE_5000_5250_DEG        -36 				//
#define ANGLE_5250_5500_DEG        -34 				//
#define ANGLE_5500_5750_DEG        -33 				//
#define ANGLE_5750_6000_DEG        -31 				//
#define ANGLE_6000_7000_DEG        -30 				//Flat wall up to 7000rpm
#define ANGLE_7000_DEG      	   -5  				//rapid move to prevent owerturn



#define DWELL_MAX_FRACTION 			0.30f    		// no more than 30% of the period per dwelling
#define DWELL_MAX_FRACTION_Q15 		9830u 			// 0.30 * 32768 ≈ 9830

#define DWELL_PULSE_US 				3000u			// dwell time = 3000uS = 3 mS
#define SPARK_PULSE_US 				150u         	// spark time = 150 us

#define SINGLE_PULSE				1				// single spark in one sequence
#define MULTI_PULSES            	3       		// many sparks in one sequence
#define MS_COIL_RECOVERY_US      	200u    		// coil recovery time before dwell



void FSM_new_period(uint32_t period_us);

// Life cycle of each states
void FSM_enter_WaitingSpark(void);
void FSM_enter_IgnitionCommon(void);
void FSM_exit_SingleSpark(void);
void FSM_exit_MultiSpark(void);

void FSM_setState(FsmEnum state);


// Timer16 callback
//DELAY → DWELL → SPARK_EDGE → SPARK_END → RECOVERY → DWELL → …

void FSM_OnDelayStartElapsed(void);		//Timer Delay elapsed
void FSM_OnDwellEndElapsed(void);		//Timer Dwell elapsed
void FSM_OnSparkEndElapsed(void);		//Timer Spark elapsed
void FSM_OnRecoveryElapsed(void);		//Timer Recovery elapsed
void FSM_OnGapNextDwellElapsed(void);	//Timer Gap   elapsed


bool     FSM_CalculateRpm(void);
int32_t  FSM_GetAngle(void);
int32_t  FSM_CorrectedSensorAngle(void);
uint32_t FSM_AbsolutSparkPointInCurrentPeriod(int32_t desired_sensor_deg);
uint32_t FSM_DwellDuration(void);
uint32_t FSM_DwellStartPointInCurrentPeriod(uint32_t t_spark_us, uint32_t dwell_us);
uint32_t FSM_SparkDuration(uint32_t t_spark_us);

void FSM_Coil_StartDwell(void);
void FSM_Coil_SparkEdge(void);
void FSM_Coil_SafeOff(void);

#ifdef __cplusplus
}
#endif

#endif /* FSM_H */
