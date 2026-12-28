/*
 * bldc_6step.c
 *
 *  Created on: 2026. 12. 13.
 *      Author: Jung-JJ
 */


#include "bldc_6step.h"

static const uint8_t commutationTable[6][3] =
{
    {1, 0, 0},
    {1, 1, 0},
    {0, 1, 0},
    {0, 1, 1},
    {0, 0, 1},
    {1, 0, 1}
};

static float BLDC_WrapAngle(float angle)
{
    while (angle >= 360.0f)
        angle -= 360.0f;

    while (angle < 0.0f)
        angle += 360.0f;

    return angle;
}

void BLDC_6Step_Apply(uint8_t step, uint16_t duty)
{
    if (step >= 6U)
    {
        BLDC_Driver_Disable();
        return;
    }

    BLDC_Driver_SetPWM(
        commutationTable[step][0] * duty,
        commutationTable[step][1] * duty,
        commutationTable[step][2] * duty
    );
}

float BLDC_6Step_GetElectricalAngle(float mechanicalAngle, float alignAngle, int8_t direction)
{
    return BLDC_WrapAngle(MOTOR_POLE_PAIRS * direction * (mechanicalAngle - alignAngle));
}

uint8_t BLDC_6Step_GetSector(float electricalAngle,
                            int8_t torqueDirection)
{
    float fieldAngle;

    if (torqueDirection >= 0)
    {
        fieldAngle = electricalAngle + 90.0f;
    }
    else
    {
        fieldAngle = electricalAngle - 90.0f;
    }

    fieldAngle += 30.0f;

    while (fieldAngle >= 360.0f)
    {
        fieldAngle -= 360.0f;
    }

    while (fieldAngle < 0.0f)
    {
        fieldAngle += 360.0f;
    }

    return (uint8_t)(fieldAngle / 60.0f);
}
