/**
 * @file sonar.h
 * @brief MaxSonar analog rangefinder interface.
 */

#ifndef INC_SONAR_H_
#define INC_SONAR_H_

#include <stdint.h>

#define SONAR_OBSTACLE_THRESHOLD_CM 25.0f

void Sonar_Init(void);
uint16_t Sonar_ReadRawAdc(void);
float Sonar_ReadDistanceCm(void);
uint8_t Sonar_IsObstacleClose(float distance_cm);

#endif /* INC_SONAR_H_ */
