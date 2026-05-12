/**
 * @file odometry.h
 * @brief Grid-based dead-reckoning pose estimate.
 */

#ifndef INC_ODOMETRY_H_
#define INC_ODOMETRY_H_

#include <stdint.h>

typedef enum
{
    HEADING_NORTH = 0,
    HEADING_EAST,
    HEADING_SOUTH,
    HEADING_WEST
} Heading;

typedef struct
{
    uint8_t x;
    uint8_t y;
    Heading heading;
} Pose;

void Odometry_Init(uint8_t start_x, uint8_t start_y, Heading heading);
Pose Odometry_GetPose(void);
void Odometry_SetPose(uint8_t x, uint8_t y, Heading heading);
void Odometry_UpdateAfterForward(void);
void Odometry_UpdateAfterTurnLeft(void);
void Odometry_UpdateAfterTurnRight(void);
void Odometry_UpdateAfterTurnAround(void);
uint8_t Odometry_GetFrontCell(uint8_t *x, uint8_t *y);
uint8_t Odometry_GetNeighborForHeading(Heading heading, uint8_t *x, uint8_t *y);
Heading Odometry_HeadingToCell(uint8_t from_x, uint8_t from_y, uint8_t to_x, uint8_t to_y);
const char *Heading_ToString(Heading heading);

#endif /* INC_ODOMETRY_H_ */
