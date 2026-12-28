/*
 * bldc_6step.h
 *
 *  Created on: 2026. 12. 13.
 *      Author: Jung-JJ
 */

#ifndef INC_BLDC_6STEP_H_
#define INC_BLDC_6STEP_H_

#include "bldc_driver.h"

#define MOTOR_POLE_PAIRS  7.0f

void BLDC_6Step_Apply(uint8_t step, uint16_t duty);

float BLDC_6Step_GetElectricalAngle(
    float mechanicalAngle,
    float alignAngle,
    int8_t direction
);

uint8_t BLDC_6Step_GetSector(float electricalAngle, int8_t torqueDirection);

#endif /* INC_BLDC_6STEP_H_ */
