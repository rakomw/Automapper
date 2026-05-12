/**
 * @file sonar.c
 * @brief MaxSonar analog rangefinder driver.
 */

#include "../inc/sonar.h"

#include "msp.h"

#define SONAR_ADC_MAX_COUNTS 16383.0f
#define SONAR_SUPPLY_MV 3300.0f
#define SONAR_MV_PER_INCH (SONAR_SUPPLY_MV / 512.0f)
#define SONAR_CM_PER_INCH 2.54f

void Sonar_Init(void)
{
    /*
     * Use P4.4 / A9 for sonar AN. P4.5 / A8 is one of the RSLK bumper
     * switch inputs, so sharing it with an active sensor causes false hits.
     */
    P4->SEL0 |= 0x10;
    P4->SEL1 |= 0x10;
    P4->DIR &= ~0x10;

    P2->SEL0 &= ~0x10;  /* P2.4 controls the sonar RX pin. */
    P2->SEL1 &= ~0x10;
    P2->DIR |= 0x10;
    P2->OUT |= 0x10;   /* Hold high for continuous ranging on MaxSonar modules. */

    ADC14->CTL0 &= ~ADC14_CTL0_ENC;
    ADC14->CTL0 = ADC14_CTL0_SHT0_4 | ADC14_CTL0_SHP | ADC14_CTL0_ON;
    ADC14->CTL1 = ADC14_CTL1_RES_3;
    ADC14->MCTL[0] = ADC14_MCTLN_INCH_9;
    ADC14->CTL0 |= ADC14_CTL0_ENC;
}

uint16_t Sonar_ReadRawAdc(void)
{
    ADC14->CLRIFGR0 = ADC14_CLRIFGR0_CLRIFG0;
    ADC14->CTL0 |= ADC14_CTL0_SC;

    while ((ADC14->IFGR0 & ADC14_IFGR0_IFG0) == 0)
    {
    }

    return (uint16_t)(ADC14->MEM[0] & 0x3FFF);
}

float Sonar_ReadDistanceCm(void)
{
    uint16_t raw = Sonar_ReadRawAdc();
    float millivolts = ((float)raw * SONAR_SUPPLY_MV) / SONAR_ADC_MAX_COUNTS;
    float inches = millivolts / SONAR_MV_PER_INCH;
    return inches * SONAR_CM_PER_INCH;
}

uint8_t Sonar_IsObstacleClose(float distance_cm)
{
    return (distance_cm > 0.0f) && (distance_cm < SONAR_OBSTACLE_THRESHOLD_CM);
}
