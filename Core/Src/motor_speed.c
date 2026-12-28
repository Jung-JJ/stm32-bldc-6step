/*
 * motor_speed.c
 *
 *  Created on: 2026. 12. 14.
 *      Author: Jung-JJ
 */


#include "motor_speed.h"

volatile float motorRPM = 0.0f;
volatile float filteredRPM = 0.0f;
volatile uint32_t speedPeriodMs = 0U;

static float prevAngle = 0.0f;
static uint32_t prevTick = 0U;
static uint8_t initialized = 0U;


void MotorSpeed_Reset(void)
{
    motorRPM = 0.0f;
    filteredRPM = 0.0f;
    speedPeriodMs = 0U;

    prevAngle = 0.0f;
    prevTick = 0U;
    initialized = 0U;
}


uint8_t MotorSpeed_Update(float angle, int8_t direction, uint32_t now)
{
    if (initialized == 0U)
    {
        prevAngle = angle;
        prevTick = now;
        initialized = 1U;

        return 0U;
    }

    /* Sampling period */
    uint32_t dt = now - prevTick;

    if (dt < SPEED_PERIOD_MS)
        return 0U;

    float deltaAngle = angle - prevAngle;

    if (deltaAngle > 180.0f)
        deltaAngle -= 360.0f;

    else if (deltaAngle < -180.0f)
        deltaAngle += 360.0f;

    deltaAngle *= (float)direction;

    motorRPM = (deltaAngle * 1000.0f)
               / (6.0f * (float)dt);

    float dtSec = (float)dt * 0.001f;

    float tau = 1.0f / (6.2831853f * SPEED_LPF_FC);

    float alpha = dtSec / (tau + dtSec);

    filteredRPM += alpha *
                   (motorRPM - filteredRPM);

    prevAngle = angle;
    prevTick = now;

    speedPeriodMs = dt;

    return 1U;
}
