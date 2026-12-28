/*
 * motor_speed.h
 *
 *  Created on: 2026. 12. 14.
 *      Author: Jung-JJ
 */

#ifndef INC_MOTOR_SPEED_H_
#define INC_MOTOR_SPEED_H_

#include <stdint.h>
#define SPEED_PERIOD_MS     20U
#define SPEED_LPF_FC        5.0f

extern volatile float motorRPM;
extern volatile float filteredRPM;
extern volatile uint32_t speedPeriodMs;

void MotorSpeed_Reset(void);

uint8_t MotorSpeed_Update(float angle,
                          int8_t direction,
                          uint32_t now);

#endif /* INC_MOTOR_SPEED_H_ */
