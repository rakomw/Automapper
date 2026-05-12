/**
 * @file odometry.c
 * @brief Simple grid dead reckoning.
 */

#include "../inc/odometry.h"

#include "../inc/map.h"

static Pose g_pose;

static Heading RotateLeft(Heading heading)
{
    return (Heading)((heading + 3) % 4);
}

static Heading RotateRight(Heading heading)
{
    return (Heading)((heading + 1) % 4);
}

void Odometry_Init(uint8_t start_x, uint8_t start_y, Heading heading)
{
    g_pose.x = start_x;
    g_pose.y = start_y;
    g_pose.heading = heading;
    Map_SetCurrentPosition(g_pose.x, g_pose.y);
}

Pose Odometry_GetPose(void)
{
    return g_pose;
}

void Odometry_SetPose(uint8_t x, uint8_t y, Heading heading)
{
    if (!Map_IsInBounds(x, y))
    {
        return;
    }

    g_pose.x = x;
    g_pose.y = y;
    g_pose.heading = heading;
    Map_SetCurrentPosition(g_pose.x, g_pose.y);
}

void Odometry_UpdateAfterForward(void)
{
    uint8_t x;
    uint8_t y;

    if (Odometry_GetFrontCell(&x, &y))
    {
        g_pose.x = x;
        g_pose.y = y;
        Map_SetCurrentPosition(g_pose.x, g_pose.y);
    }
}

void Odometry_UpdateAfterTurnLeft(void)
{
    g_pose.heading = RotateLeft(g_pose.heading);
}

void Odometry_UpdateAfterTurnRight(void)
{
    g_pose.heading = RotateRight(g_pose.heading);
}

void Odometry_UpdateAfterTurnAround(void)
{
    g_pose.heading = RotateRight(RotateRight(g_pose.heading));
}

uint8_t Odometry_GetFrontCell(uint8_t *x, uint8_t *y)
{
    return Odometry_GetNeighborForHeading(g_pose.heading, x, y);
}

uint8_t Odometry_GetNeighborForHeading(Heading heading, uint8_t *x, uint8_t *y)
{
    int16_t next_x = g_pose.x;
    int16_t next_y = g_pose.y;

    switch (heading)
    {
        case HEADING_NORTH: next_y--; break;
        case HEADING_EAST: next_x++; break;
        case HEADING_SOUTH: next_y++; break;
        case HEADING_WEST: next_x--; break;
        default: break;
    }

    if (!Map_IsInBounds(next_x, next_y))
    {
        return 0;
    }

    if (x != 0)
    {
        *x = (uint8_t)next_x;
    }
    if (y != 0)
    {
        *y = (uint8_t)next_y;
    }
    return 1;
}

Heading Odometry_HeadingToCell(uint8_t from_x, uint8_t from_y, uint8_t to_x, uint8_t to_y)
{
    if ((to_y + 1U == from_y) && (to_x == from_x)) return HEADING_NORTH;
    if ((to_x == from_x + 1U) && (to_y == from_y)) return HEADING_EAST;
    if ((to_y == from_y + 1U) && (to_x == from_x)) return HEADING_SOUTH;
    if ((to_x + 1U == from_x) && (to_y == from_y)) return HEADING_WEST;
    return HEADING_NORTH;
}

const char *Heading_ToString(Heading heading)
{
    switch (heading)
    {
        case HEADING_NORTH: return "NORTH";
        case HEADING_EAST: return "EAST";
        case HEADING_SOUTH: return "SOUTH";
        case HEADING_WEST: return "WEST";
        default: return "UNKNOWN";
    }
}
