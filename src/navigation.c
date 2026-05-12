/**
 * @file navigation.c
 * @brief Exploration and BFS path planning over the known grid.
 */

#include "../inc/navigation.h"

#include "../inc/map.h"
#include "../inc/odometry.h"
#include "../inc/sonar.h"

#define NAV_NO_PARENT 0xFFFF

static uint16_t g_path[MAP_CELL_COUNT];
static uint16_t g_path_length = 0;
static uint16_t g_path_index = 0;
static uint8_t g_path_valid = 0;
static uint8_t g_cached_target_x = 0;
static uint8_t g_cached_target_y = 0;
static uint8_t g_cached_known_only = 0;

static uint16_t CellIndex(uint8_t x, uint8_t y)
{
    return (uint16_t)y * MAP_WIDTH + x;
}

static uint8_t CellFromIndex(uint16_t index, uint8_t *x, uint8_t *y)
{
    if (index >= MAP_CELL_COUNT)
    {
        return 0;
    }
    *x = (uint8_t)(index % MAP_WIDTH);
    *y = (uint8_t)(index / MAP_WIDTH);
    return 1;
}

static NavigationAction TurnToward(Heading desired)
{
    Pose pose = Odometry_GetPose();
    uint8_t current = (uint8_t)pose.heading;
    uint8_t target = (uint8_t)desired;
    uint8_t delta = (uint8_t)((target + 4U - current) % 4U);

    if (delta == 0) return NAV_ACTION_FORWARD;
    if (delta == 1) return NAV_ACTION_TURN_RIGHT;
    if (delta == 3) return NAV_ACTION_TURN_LEFT;
    return NAV_ACTION_TURN_AROUND;
}

static uint8_t NeighborAt(uint8_t x, uint8_t y, Heading heading, uint8_t *nx, uint8_t *ny)
{
    int16_t tx = x;
    int16_t ty = y;

    switch (heading)
    {
        case HEADING_NORTH: ty--; break;
        case HEADING_EAST: tx++; break;
        case HEADING_SOUTH: ty++; break;
        case HEADING_WEST: tx--; break;
        default: break;
    }

    if (!Map_IsInBounds(tx, ty))
    {
        return 0;
    }

    *nx = (uint8_t)tx;
    *ny = (uint8_t)ty;
    return 1;
}

static uint8_t DirectionIsPassable(Heading heading)
{
    uint8_t x;
    uint8_t y;
    Pose pose = Odometry_GetPose();

    if (!NeighborAt(pose.x, pose.y, heading, &x, &y))
    {
        return 0;
    }
    return Map_IsPassable(x, y);
}

static uint8_t CellIsPathPassable(uint8_t x, uint8_t y, uint8_t known_only)
{
    if (known_only)
    {
        return Map_IsKnownPassable(x, y);
    }
    return Map_IsPassable(x, y);
}

static Heading HeadingForSearchIndex(Heading preferred, uint8_t relative, uint8_t index)
{
    if (!relative)
    {
        return (Heading)index;
    }

    switch (index)
    {
        case 0: return preferred;
        case 1: return (Heading)((preferred + 3U) % 4U);
        case 2: return (Heading)((preferred + 1U) % 4U);
        case 3:
        default:
            return (Heading)((preferred + 2U) % 4U);
    }
}

static uint8_t FindUnseenNeighbor(uint8_t x,
                                  uint8_t y,
                                  Heading preferred,
                                  uint8_t relative,
                                  Heading *heading)
{
    uint8_t i;

    for (i = 0; i < 4; i++)
    {
        Heading candidate = HeadingForSearchIndex(preferred, relative, i);
        uint8_t nx;
        uint8_t ny;

        if (NeighborAt(x, y, candidate, &nx, &ny) &&
            (Map_GetCell(nx, ny) == MAP_CELL_UNKNOWN))
        {
            if (heading != 0)
            {
                *heading = candidate;
            }
            return 1;
        }
    }
    return 0;
}

static uint8_t FindNearestAccessibleFrontier(uint8_t *frontier_x,
                                             uint8_t *frontier_y,
                                             Heading *frontier_heading)
{
    static uint16_t queue[MAP_CELL_COUNT];
    static uint8_t visited[MAP_CELL_COUNT];
    uint16_t head = 0;
    uint16_t tail = 0;
    uint16_t i;
    Pose pose = Odometry_GetPose();

    if (!Map_IsKnownPassable(pose.x, pose.y))
    {
        return 0;
    }

    for (i = 0; i < MAP_CELL_COUNT; i++)
    {
        visited[i] = 0;
    }

    i = CellIndex(pose.x, pose.y);
    queue[tail++] = i;
    visited[i] = 1;

    while (head < tail)
    {
        uint16_t current = queue[head++];
        uint8_t cx;
        uint8_t cy;
        uint8_t nx;
        uint8_t ny;
        uint8_t d;

        CellFromIndex(current, &cx, &cy);
        if (FindUnseenNeighbor(cx,
                               cy,
                               pose.heading,
                               (uint8_t)((cx == pose.x) && (cy == pose.y)),
                               frontier_heading))
        {
            if (frontier_x != 0)
            {
                *frontier_x = cx;
            }
            if (frontier_y != 0)
            {
                *frontier_y = cy;
            }
            return 1;
        }

        for (d = 0; d < 4; d++)
        {
            uint16_t ni;

            if (!NeighborAt(cx, cy, (Heading)d, &nx, &ny))
            {
                continue;
            }
            if (!Map_IsKnownPassable(nx, ny))
            {
                continue;
            }

            ni = CellIndex(nx, ny);
            if (visited[ni])
            {
                continue;
            }

            visited[ni] = 1;
            queue[tail++] = ni;
        }
    }
    return 0;
}

void Navigation_Init(void)
{
    Navigation_InvalidatePath();
}

void Navigation_InvalidatePath(void)
{
    g_path_length = 0;
    g_path_index = 0;
    g_path_valid = 0;
}

static uint8_t FindPathTo(uint8_t target_x, uint8_t target_y, uint8_t known_only)
{
    static uint16_t queue[MAP_CELL_COUNT];
    static uint16_t parent[MAP_CELL_COUNT];
    uint16_t head = 0;
    uint16_t tail = 0;
    uint16_t i;
    uint16_t start_index;
    uint16_t target_index;
    Pose pose = Odometry_GetPose();

    if ((!Map_IsInBounds(target_x, target_y)) ||
        (!CellIsPathPassable(target_x, target_y, known_only)))
    {
        Navigation_InvalidatePath();
        return 0;
    }

    for (i = 0; i < MAP_CELL_COUNT; i++)
    {
        parent[i] = NAV_NO_PARENT;
    }

    start_index = CellIndex(pose.x, pose.y);
    target_index = CellIndex(target_x, target_y);
    queue[tail++] = start_index;
    parent[start_index] = start_index;

    while (head < tail)
    {
        uint16_t current = queue[head++];
        uint8_t cx;
        uint8_t cy;
        uint8_t nx;
        uint8_t ny;
        uint8_t d;

        if (current == target_index)
        {
            break;
        }

        CellFromIndex(current, &cx, &cy);

        for (d = 0; d < 4; d++)
        {
            uint16_t ni;
            if (!NeighborAt(cx, cy, (Heading)d, &nx, &ny))
            {
                continue;
            }
            if (!CellIsPathPassable(nx, ny, known_only))
            {
                continue;
            }

            ni = CellIndex(nx, ny);
            if (parent[ni] != NAV_NO_PARENT)
            {
                continue;
            }

            parent[ni] = current;
            queue[tail++] = ni;
        }
    }

    if (parent[target_index] == NAV_NO_PARENT)
    {
        Navigation_InvalidatePath();
        return 0;
    }

    g_path_length = 0;
    i = target_index;
    while (i != start_index)
    {
        if (g_path_length >= MAP_CELL_COUNT)
        {
            Navigation_InvalidatePath();
            return 0;
        }
        g_path[g_path_length++] = i;
        i = parent[i];
    }
    g_path[g_path_length++] = start_index;

    for (i = 0; i < (uint16_t)(g_path_length / 2); i++)
    {
        uint16_t temp = g_path[i];
        g_path[i] = g_path[g_path_length - 1U - i];
        g_path[g_path_length - 1U - i] = temp;
    }

    g_path_index = 0;
    g_path_valid = 1;
    g_cached_target_x = target_x;
    g_cached_target_y = target_y;
    g_cached_known_only = known_only;
    return 1;
}

uint8_t Navigation_FindPathTo(uint8_t target_x, uint8_t target_y)
{
    return FindPathTo(target_x, target_y, 0);
}

static NavigationAction NextStepToward(uint8_t target_x, uint8_t target_y, uint8_t known_only)
{
    uint8_t next_x;
    uint8_t next_y;
    Heading desired;
    Pose pose = Odometry_GetPose();

    if ((!g_path_valid) ||
        (g_cached_target_x != target_x) ||
        (g_cached_target_y != target_y) ||
        (g_cached_known_only != known_only))
    {
        if (!FindPathTo(target_x, target_y, known_only))
        {
            return NAV_ACTION_WAIT;
        }
    }

    while ((g_path_index < g_path_length) && (g_path[g_path_index] == CellIndex(pose.x, pose.y)))
    {
        g_path_index++;
    }

    if (g_path_index >= g_path_length)
    {
        return NAV_ACTION_STOP;
    }

    CellFromIndex(g_path[g_path_index], &next_x, &next_y);
    desired = Odometry_HeadingToCell(pose.x, pose.y, next_x, next_y);
    return TurnToward(desired);
}

NavigationAction Navigation_NextStepToward(uint8_t target_x, uint8_t target_y)
{
    return NextStepToward(target_x, target_y, 0);
}

NavigationAction Navigation_ExploreStep(float sonar_distance_cm)
{
    Pose pose = Odometry_GetPose();
    uint8_t front_x;
    uint8_t front_y;

    if (Odometry_GetFrontCell(&front_x, &front_y) && Sonar_IsObstacleClose(sonar_distance_cm))
    {
        Map_MarkObstacle(front_x, front_y);
        Navigation_InvalidatePath();
    }

    if (DirectionIsPassable(pose.heading) && !Sonar_IsObstacleClose(sonar_distance_cm))
    {
        return NAV_ACTION_FORWARD;
    }
    if (DirectionIsPassable((Heading)((pose.heading + 3U) % 4U)))
    {
        return NAV_ACTION_TURN_LEFT;
    }
    if (DirectionIsPassable((Heading)((pose.heading + 1U) % 4U)))
    {
        return NAV_ACTION_TURN_RIGHT;
    }
    if (DirectionIsPassable((Heading)((pose.heading + 2U) % 4U)))
    {
        return NAV_ACTION_TURN_AROUND;
    }
    return NAV_ACTION_WAIT;
}

NavigationAction Navigation_SonarExploreStep(float sonar_distance_cm, uint8_t *exploration_complete)
{
    Pose pose = Odometry_GetPose();
    uint8_t front_x;
    uint8_t front_y;
    uint8_t frontier_x;
    uint8_t frontier_y;
    Heading frontier_heading;

    if (exploration_complete != 0)
    {
        *exploration_complete = 0;
    }

    if (Odometry_GetFrontCell(&front_x, &front_y))
    {
        if (Sonar_IsObstacleClose(sonar_distance_cm))
        {
            Map_MarkObstacle(front_x, front_y);
            Navigation_InvalidatePath();
        }
        else if (Map_GetCell(front_x, front_y) == MAP_CELL_UNKNOWN)
        {
            return NAV_ACTION_FORWARD;
        }
    }

    if (!FindNearestAccessibleFrontier(&frontier_x, &frontier_y, &frontier_heading))
    {
        if (exploration_complete != 0)
        {
            *exploration_complete = 1;
        }
        return NAV_ACTION_STOP;
    }

    if ((pose.x == frontier_x) && (pose.y == frontier_y))
    {
        return TurnToward(frontier_heading);
    }
    return NextStepToward(frontier_x, frontier_y, 1);
}

NavigationAction Navigation_ReturnToStartStep(float sonar_distance_cm)
{
    uint8_t start_x;
    uint8_t start_y;
    uint8_t front_x;
    uint8_t front_y;
    NavigationAction action;

    if (Odometry_GetFrontCell(&front_x, &front_y) && Sonar_IsObstacleClose(sonar_distance_cm))
    {
        Map_MarkObstacle(front_x, front_y);
        Navigation_InvalidatePath();
    }

    Map_GetStart(&start_x, &start_y);
    action = NextStepToward(start_x, start_y, 1);
    if ((action == NAV_ACTION_WAIT) || (action == NAV_ACTION_STOP))
    {
        return action;
    }
    if ((action == NAV_ACTION_FORWARD) && Sonar_IsObstacleClose(sonar_distance_cm))
    {
        return NAV_ACTION_TURN_LEFT;
    }
    return action;
}

const char *NavigationAction_ToString(NavigationAction action)
{
    switch (action)
    {
        case NAV_ACTION_FORWARD: return "FORWARD";
        case NAV_ACTION_TURN_LEFT: return "TURN_LEFT";
        case NAV_ACTION_TURN_RIGHT: return "TURN_RIGHT";
        case NAV_ACTION_TURN_AROUND: return "TURN_AROUND";
        case NAV_ACTION_WAIT: return "WAIT";
        case NAV_ACTION_STOP:
        default: return "STOP";
    }
}
