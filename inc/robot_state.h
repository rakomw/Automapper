/**
 * @file robot_state.h
 * @brief Main Checkpoint PathFinder robot state definitions.
 */

#ifndef INC_ROBOT_STATE_H_
#define INC_ROBOT_STATE_H_

typedef enum
{
    ROBOT_IDLE = 0,
    ROBOT_SONAR_EXPLORING,
    ROBOT_BUMPER_EXPLORING,
    ROBOT_RETURNING_HOME,
    ROBOT_DONE,
    ROBOT_ERROR
} RobotState;

#endif /* INC_ROBOT_STATE_H_ */
