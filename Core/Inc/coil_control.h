/*
 * coil_control.h
 *
 *  Created on: Jan 7, 2026
 *      Author: ARozin
 */

#ifndef INC_COIL_CONTROL_H_
#define INC_COIL_CONTROL_H_

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    COIL_OFF = 0,
    COIL_DWELL,      // charging
    COIL_SPARK       // discharge window
} CoilState;

void COIL_Init(void);
void COIL_StopAll(void);
void COIL_SetSafeOff(void);
void COIL_StartDwell(void);
void COIL_SparkEdge(void);
CoilState COIL_GetState(void);

#endif /* INC_COIL_CONTROL_H_ */
