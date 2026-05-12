/**
 * @file navigation.h
 * @brief Grid path planning and exploration decisions.
 */

#ifndef INC_NAVIGATION_H_
#define INC_NAVIGATION_H_

#include <stdint.h>

typedef enum
{
    NAV_ACTION_STOP = 0,
    NAV_ACTION_FORWARD,
    NAV_ACTION_TURN_LEFT,
    NAV_ACTION_TURN_RIGHT,
    NAV_ACTION_TURN_AROUND,
    NAV_ACTION_WAIT
} NavigationAction;

void Navigation_Init(void);
uint8_t Navigation_FindPathTo(uint8_t target_x, uint8_t target_y);
NavigationAction Navigation_NextStepToward(uint8_t target_x, uint8_t target_y);
NavigationAction Navigation_ExploreStep(float sonar_distance_cm);
NavigationAction Navigation_SonarExploreStep(float sonar_distance_cm, uint8_t *exploration_complete);
NavigationAction Navigation_ReturnToStartStep(float sonar_distance_cm);
void Navigation_InvalidatePath(void);
const char *NavigationAction_ToString(NavigationAction action);

#endif /* INC_NAVIGATION_H_ */
