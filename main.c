/**
 * @file main.c
 * @brief Checkpoint PathFinder robot firmware scaffold.
 */

#include "msp.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "inc/BLE_UART.h"
#include "inc/Clock.h"
#include "inc/CortexM.h"
#include "inc/EUSCI_A0_UART.h"
#include "inc/Motor.h"
#include "inc/map.h"
#include "inc/navigation.h"
#include "inc/odometry.h"
#include "inc/robot_state.h"
#include "inc/sonar.h"

#define PATHFINDER_AUTOSTART 1
#define PATHFINDER_SONAR_ONLY_MODE 1
#define PATHFINDER_BUMPER_ONLY_MODE 0
#define PATHFINDER_TEST_SONAR 1
#define STARTUP_SONAR_DELAY_MS 15000U
#define SONAR_TEST_DURATION_MS 20000U
#define SONAR_TEST_INTERVAL_MS 3000U
#define BUMPER_SWITCH_PINS 0xED  /* RSLK bumpers: P4.7, P4.6, P4.5, P4.3, P4.2, P4.0 */
#define BUMPER_RIGHT_MASK 0x07
#define BUMPER_LEFT_MASK 0x38
#define BUMPER_HIT_NONE 0
#define BUMPER_HIT_LEFT 1
#define BUMPER_HIT_RIGHT 2
#define BUMPER_HIT_CENTER 3
#define BUMPER_DEBOUNCE_MS 25U
#define BUMPER_CLEAR_BACKUP_MS 500U
#define OBSTACLE_CLEAR_BACKUP_MS BUMPER_CLEAR_BACKUP_MS
#define BUMPER_CELL_DRIVE_MS MOVE_ONE_CELL_MS
#define BUMPER_DRIVE_SLICE_MS 25U
#define BUMPER_BYPASS_FORWARD_CELLS 2U
#define BUMPER_BACKTRACK_CELLS 1U
#define BUMPER_SETTLE_MS 50U
#define SONAR_FORWARD_STALL_DELTA_CM 2.0f
#define SONAR_FORWARD_STALL_TIME_MS 3000U
#define SONAR_FORWARD_SAMPLE_MS 100U
#define SONAR_STARTUP_SCAN_DIRECTIONS 4U
#define SONAR_STARTUP_SCAN_SETTLE_MS 100U
#define SONAR_EXPLORATION_MAX_MS 30000U
#define MOTOR_DRIVE_DUTY 3000
#define MOTOR_TURN_DUTY 2000
#define MOVE_ONE_CELL_MS 700
#define TURN_90_MS 1200
#define MAIN_LOOP_DELAY_MS 100
#define TELEMETRY_PERIOD_STEPS 15
#define BLE_COMMAND_BUFFER_SIZE 32
#define FINAL_MAP_BROADCAST_MS 15000U

static RobotState g_robot_state = ROBOT_IDLE;
static uint32_t g_step_counter = 0;
static char g_ble_command_buffer[BLE_COMMAND_BUFFER_SIZE];
static uint8_t g_ble_command_length = 0;
static float g_last_sonar_cm = 0.0f;
static volatile uint8_t g_bumper_collision_state = 0;
static uint8_t g_bumper_last_hit = BUMPER_HIT_NONE;
static uint8_t g_bumper_repeat_count = 0;
static uint8_t g_bumper_center_turn_right = 1;
static uint32_t g_bumper_forward_ms_accum = 0;
static uint32_t g_sonar_exploration_elapsed_ms = 0;
static uint32_t g_final_map_broadcast_elapsed_ms = FINAL_MAP_BROADCAST_MS;
static uint8_t g_reverse_before_obstacle_turn = 0;
static uint8_t g_sonar_forward_monitor_active = 0;
static float g_sonar_forward_reference_cm = 0.0f;
static uint32_t g_sonar_forward_stable_ms = 0;
static Pose g_sonar_forward_reference_pose;
static uint8_t g_sonar_forward_reference_pose_valid = 0;

static void RunSonarStartupScan(void);
static void SonarForwardMonitor_Reset(void);
static uint8_t SonarForwardMonitor_Update(uint32_t elapsed_ms);

static uint8_t SonarOnlyModeEnabled(void)
{
    return (PATHFINDER_SONAR_ONLY_MODE != 0);
}

static uint8_t BumperOnlyModeEnabled(void)
{
    return (PATHFINDER_BUMPER_ONLY_MODE != 0);
}

static RobotState MissionStartState(void)
{
    if (BumperOnlyModeEnabled())
    {
        return ROBOT_BUMPER_EXPLORING;
    }
    if (SonarOnlyModeEnabled())
    {
        return ROBOT_SONAR_EXPLORING;
    }
    return ROBOT_SONAR_EXPLORING;
}

static uint8_t BumperSwitches_Read(void)
{
    uint32_t bumper_state = ~P4->IN;

    return (uint8_t)(((bumper_state & 0xE0) >> 2) |
                     ((bumper_state & 0x0C) >> 1) |
                     (bumper_state & 0x01));
}

static void BumperSwitches_Init(void)
{
    P4->SEL0 &= ~BUMPER_SWITCH_PINS;
    P4->SEL1 &= ~BUMPER_SWITCH_PINS;
    P4->DIR &= ~BUMPER_SWITCH_PINS;
    P4->REN |= BUMPER_SWITCH_PINS;
    P4->OUT |= BUMPER_SWITCH_PINS;
    P4->IES |= BUMPER_SWITCH_PINS;
    P4->IFG &= ~BUMPER_SWITCH_PINS;
    P4->IE |= BUMPER_SWITCH_PINS;

    NVIC->IP[9] = (NVIC->IP[9] & 0xFF0FFFFF);
    NVIC->ISER[1] = 0x00000040;
}

void PORT4_IRQHandler(void)
{
    P4->IFG &= ~BUMPER_SWITCH_PINS;
    g_bumper_collision_state |= BumperSwitches_Read();
}

static void ResetSonarExplorationTimer(void)
{
    g_sonar_exploration_elapsed_ms = 0;
}

static uint8_t SonarExplorationTimeExpired(void)
{
    return g_sonar_exploration_elapsed_ms >= SONAR_EXPLORATION_MAX_MS;
}

static void BeginReturnHomeAfterSonarTimeout(void)
{
    Motor_Stop();
    SonarForwardMonitor_Reset();
    g_robot_state = ROBOT_RETURNING_HOME;
    Navigation_InvalidatePath();
    BLE_UART_OutString("SONAR exploration time limit reached; returning home\r\n");
}

static void ResetFinalMapBroadcastTimer(void)
{
    g_final_map_broadcast_elapsed_ms = FINAL_MAP_BROADCAST_MS;
}

static void BroadcastFinalMap(void)
{
    BLE_UART_OutString("FINAL_MAP snapshot\r\n");
    printf("FINAL_MAP snapshot\r\n");
    Map_LogOverBluetoothAndSerial();
}

static void BroadcastFinalMapIfDue(uint32_t elapsed_ms)
{
    if (g_final_map_broadcast_elapsed_ms < FINAL_MAP_BROADCAST_MS)
    {
        g_final_map_broadcast_elapsed_ms += elapsed_ms;
        if (g_final_map_broadcast_elapsed_ms < FINAL_MAP_BROADCAST_MS)
        {
            return;
        }
    }

    BroadcastFinalMap();
    g_final_map_broadcast_elapsed_ms = 0;
}

static void ResetMission(uint8_t start_immediately)
{
    Map_Init();
    Odometry_Init(MAP_START_X, MAP_START_Y, HEADING_NORTH);
    Navigation_Init();
    Motor_Stop();

    g_step_counter = 0;
    g_bumper_collision_state = 0;
    g_bumper_last_hit = BUMPER_HIT_NONE;
    g_bumper_repeat_count = 0;
    g_bumper_forward_ms_accum = 0;
    ResetSonarExplorationTimer();
    ResetFinalMapBroadcastTimer();
    g_reverse_before_obstacle_turn = 0;
    SonarForwardMonitor_Reset();
    g_robot_state = start_immediately ? MissionStartState() : ROBOT_IDLE;
    BLE_UART_OutString("Checkpoint PathFinder mission reset\r\n");
}

static void StartMissionAfterStartupDelay(void)
{
    RobotState start_state;

    Motor_Stop();
    BLE_UART_OutString("STARTUP_DELAY begin 15s before movement\r\n");
    Clock_Delay1ms(STARTUP_SONAR_DELAY_MS);
    Navigation_InvalidatePath();
    g_bumper_collision_state = 0;
    SonarForwardMonitor_Reset();
    start_state = MissionStartState();
    if (start_state == ROBOT_SONAR_EXPLORING)
    {
        RunSonarStartupScan();
        ResetSonarExplorationTimer();
    }
    g_robot_state = start_state;
    BLE_UART_OutString("STARTUP_DELAY complete\r\n");
}

static void LogStatus(void)
{
    BLE_UART_LogTelemetry(g_robot_state,
                          Odometry_GetPose(),
                          g_last_sonar_cm);
}

static void HandleBleCommand(const char *command)
{
    if (strcmp(command, "START") == 0)
    {
        if ((g_robot_state == ROBOT_DONE) || (g_robot_state == ROBOT_ERROR))
        {
            ResetMission(0);
            BLE_UART_OutString("START\r\n");
            StartMissionAfterStartupDelay();
        }
        else if (g_robot_state == ROBOT_IDLE)
        {
            BLE_UART_OutString("START\r\n");
            StartMissionAfterStartupDelay();
        }
        else
        {
            SonarForwardMonitor_Reset();
            g_reverse_before_obstacle_turn = 0;
            if (MissionStartState() == ROBOT_SONAR_EXPLORING)
            {
                ResetSonarExplorationTimer();
            }
            g_robot_state = MissionStartState();
            BLE_UART_OutString("START\r\n");
        }
    }
    else if (strcmp(command, "STOP") == 0)
    {
        Motor_Stop();
        SonarForwardMonitor_Reset();
        g_reverse_before_obstacle_turn = 0;
        g_robot_state = ROBOT_IDLE;
        BLE_UART_OutString("STOP\r\n");
    }
    else if (strcmp(command, "STATUS") == 0)
    {
        LogStatus();
    }
    else if (strcmp(command, "RESET_MAP") == 0)
    {
        ResetMission(0);
    }
    else if ((strcmp(command, "TRANSMIT_MAP") == 0) ||
             (strcmp(command, "SHOW_MAP") == 0))
    {
        Map_LogOverBluetoothAndSerial();
    }
    else
    {
        BLE_UART_OutString("ERR Unknown command\r\n");
    }
}

static void PollBleCommands(void)
{
    uint8_t data;

    while (BLE_UART_InCharNonBlocking(&data))
    {
        if ((data == '\r') || (data == '\n'))
        {
            if (g_ble_command_length > 0)
            {
                g_ble_command_buffer[g_ble_command_length] = '\0';
                HandleBleCommand(g_ble_command_buffer);
                g_ble_command_length = 0;
            }
        }
        else if (g_ble_command_length < (BLE_COMMAND_BUFFER_SIZE - 1U))
        {
            g_ble_command_buffer[g_ble_command_length++] = (char)data;
        }
        else
        {
            g_ble_command_length = 0;
            BLE_UART_OutString("ERR Command too long\r\n");
        }
    }
}

static void MarkObstacleInFront(void)
{
    uint8_t front_x;
    uint8_t front_y;

    if (Odometry_GetFrontCell(&front_x, &front_y))
    {
        Map_MarkObstacle(front_x, front_y);
        Navigation_InvalidatePath();
    }
}

static void ScheduleReverseBeforeObstacleTurn(void)
{
    g_reverse_before_obstacle_turn = 1;
}

static uint32_t ReverseBeforeObstacleTurnIfNeeded(void)
{
    if (!g_reverse_before_obstacle_turn)
    {
        return 0;
    }

    g_reverse_before_obstacle_turn = 0;
    SonarForwardMonitor_Reset();
    Motor_Backward(MOTOR_DRIVE_DUTY, MOTOR_DRIVE_DUTY);
    Clock_Delay1ms(OBSTACLE_CLEAR_BACKUP_MS);
    Motor_Stop();
    Clock_Delay1ms(BUMPER_SETTLE_MS);
    return OBSTACLE_CLEAR_BACKUP_MS + BUMPER_SETTLE_MS;
}

static uint8_t CellFromPoseAtDistance(Pose pose,
                                      Heading heading,
                                      uint8_t cell_distance,
                                      uint8_t *x,
                                      uint8_t *y)
{
    int16_t next_x = pose.x;
    int16_t next_y = pose.y;

    switch (heading)
    {
        case HEADING_NORTH: next_y -= cell_distance; break;
        case HEADING_EAST: next_x += cell_distance; break;
        case HEADING_SOUTH: next_y += cell_distance; break;
        case HEADING_WEST: next_x -= cell_distance; break;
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

static uint8_t SonarDistanceToMapCells(float distance_cm)
{
    float cell_size_cm = (float)MAP_CELL_SIZE_INCHES * 2.54f;
    uint8_t cells = (uint8_t)(distance_cm / cell_size_cm);

    if (cells == 0)
    {
        cells = 1;
    }
    if (((float)cells * cell_size_cm) < distance_cm)
    {
        cells++;
    }
    return cells;
}

static uint8_t MapSonarRay(Pose pose, float distance_cm)
{
    uint8_t obstacle_cell_distance;
    uint8_t cell_distance;
    uint8_t x;
    uint8_t y;
    uint8_t map_changed = 0;
    MapCellState before;

    if (distance_cm <= 0.0f)
    {
        return 0;
    }

    obstacle_cell_distance = Sonar_IsObstacleClose(distance_cm) ?
                             1U :
                             SonarDistanceToMapCells(distance_cm);

    for (cell_distance = 1U;
         cell_distance < obstacle_cell_distance;
         cell_distance++)
    {
        if (!CellFromPoseAtDistance(pose,
                                    pose.heading,
                                    cell_distance,
                                    &x,
                                    &y))
        {
            return map_changed;
        }
        before = Map_GetCell(x, y);
        Map_MarkFree(x, y);
        if (Map_GetCell(x, y) != before)
        {
            map_changed = 1;
        }
    }

    if (CellFromPoseAtDistance(pose,
                               pose.heading,
                               obstacle_cell_distance,
                               &x,
                               &y))
    {
        before = Map_GetCell(x, y);
        Map_MarkObstacle(x, y);
        if (Map_GetCell(x, y) != before)
        {
            map_changed = 1;
        }
    }
    return map_changed;
}

static void RunSonarStartupScan(void)
{
    uint8_t scan_index;
    char message[96];

    BLE_UART_OutString("SONAR_SCAN begin\r\n");
    Map_MarkFree(Odometry_GetPose().x, Odometry_GetPose().y);

    for (scan_index = 0;
         scan_index < SONAR_STARTUP_SCAN_DIRECTIONS;
         scan_index++)
    {
        Pose pose = Odometry_GetPose();
        uint16_t distance_cm_int;

        Clock_Delay1ms(SONAR_STARTUP_SCAN_SETTLE_MS);
        g_last_sonar_cm = Sonar_ReadDistanceCm();
        distance_cm_int = (uint16_t)g_last_sonar_cm;
        MapSonarRay(pose, g_last_sonar_cm);

        snprintf(message,
                 sizeof(message),
                 "SONAR_SCAN heading=%s distance=%ucm\r\n",
                 Heading_ToString(pose.heading),
                 distance_cm_int);
        BLE_UART_OutString(message);

        SonarForwardMonitor_Reset();
        Motor_Right(MOTOR_TURN_DUTY, MOTOR_TURN_DUTY);
        Clock_Delay1ms(TURN_90_MS);
        Motor_Stop();
        Odometry_UpdateAfterTurnRight();
        Clock_Delay1ms(BUMPER_SETTLE_MS);
    }

    Navigation_InvalidatePath();
    BLE_UART_OutString("SONAR_SCAN map snapshot\r\n");
    Map_LogOverBluetoothAndSerial();
    BLE_UART_OutString("SONAR_SCAN complete; exploring\r\n");
}

static float AbsFloat(float value)
{
    return (value < 0.0f) ? -value : value;
}

static void SonarForwardMonitor_Reset(void)
{
    g_sonar_forward_monitor_active = 0;
    g_sonar_forward_reference_cm = 0.0f;
    g_sonar_forward_stable_ms = 0;
    g_sonar_forward_reference_pose_valid = 0;
}

static uint8_t SonarForwardMonitor_Update(uint32_t elapsed_ms)
{
    float distance_cm = Sonar_ReadDistanceCm();
    float delta_cm;

    g_last_sonar_cm = distance_cm;

    if (distance_cm <= 0.0f)
    {
        SonarForwardMonitor_Reset();
        return 0;
    }

    if (!g_sonar_forward_monitor_active)
    {
        g_sonar_forward_monitor_active = 1;
        g_sonar_forward_reference_cm = distance_cm;
        g_sonar_forward_reference_pose = Odometry_GetPose();
        g_sonar_forward_reference_pose_valid = 1;
        g_sonar_forward_stable_ms = 0;
        return 0;
    }

    delta_cm = AbsFloat(distance_cm - g_sonar_forward_reference_cm);
    if (delta_cm <= SONAR_FORWARD_STALL_DELTA_CM)
    {
        if (g_sonar_forward_stable_ms < SONAR_FORWARD_STALL_TIME_MS)
        {
            g_sonar_forward_stable_ms += elapsed_ms;
        }
        return g_sonar_forward_stable_ms >= SONAR_FORWARD_STALL_TIME_MS;
    }

    g_sonar_forward_reference_cm = distance_cm;
    g_sonar_forward_reference_pose = Odometry_GetPose();
    g_sonar_forward_reference_pose_valid = 1;
    g_sonar_forward_stable_ms = 0;
    return 0;
}

static uint8_t SonarForwardDriveDelay(uint32_t total_ms)
{
    uint32_t elapsed_ms = 0;
    uint32_t delay_ms;

    (void)SonarForwardMonitor_Update(0);

    while (elapsed_ms < total_ms)
    {
        delay_ms = SONAR_FORWARD_SAMPLE_MS;
        if (delay_ms > (total_ms - elapsed_ms))
        {
            delay_ms = total_ms - elapsed_ms;
        }

        Clock_Delay1ms(delay_ms);
        elapsed_ms += delay_ms;

        if (SonarForwardMonitor_Update(delay_ms))
        {
            return 1;
        }
    }

    return 0;
}

static uint32_t TimedTurnLeft90(void)
{
    SonarForwardMonitor_Reset();
    Motor_Left(MOTOR_TURN_DUTY, MOTOR_TURN_DUTY);
    Clock_Delay1ms(TURN_90_MS);
    Motor_Stop();
    Odometry_UpdateAfterTurnLeft();
    return TURN_90_MS;
}

static uint32_t TimedTurnRight90(void)
{
    SonarForwardMonitor_Reset();
    Motor_Right(MOTOR_TURN_DUTY, MOTOR_TURN_DUTY);
    Clock_Delay1ms(TURN_90_MS);
    Motor_Stop();
    Odometry_UpdateAfterTurnRight();
    return TURN_90_MS;
}

static uint32_t TimedTurnAround(void)
{
    SonarForwardMonitor_Reset();
    Motor_Left(MOTOR_TURN_DUTY, MOTOR_TURN_DUTY);
    Clock_Delay1ms((uint32_t)TURN_90_MS * 2U);
    Motor_Stop();
    Odometry_UpdateAfterTurnAround();
    return (uint32_t)TURN_90_MS * 2U;
}

static uint8_t HeadingFacesKnownObstacle(Heading heading)
{
    uint8_t x;
    uint8_t y;
    Pose pose = Odometry_GetPose();

    if (!CellFromPoseAtDistance(pose, heading, 1U, &x, &y))
    {
        return 1;
    }
    return Map_GetCell(x, y) == MAP_CELL_OBSTACLE;
}

static uint8_t FrontFacesKnownObstacle(void)
{
    return HeadingFacesKnownObstacle(Odometry_GetPose().heading);
}

static uint32_t TurnAwayFromKnownFrontObstacle(NavigationAction preferred_turn)
{
    Pose pose;
    Heading preferred_heading;
    Heading opposite_heading;

    if (!FrontFacesKnownObstacle())
    {
        return 0;
    }

    pose = Odometry_GetPose();
    if (preferred_turn == NAV_ACTION_TURN_RIGHT)
    {
        preferred_heading = (Heading)((pose.heading + 1U) % 4U);
        opposite_heading = (Heading)((pose.heading + 3U) % 4U);
        if (!HeadingFacesKnownObstacle(preferred_heading))
        {
            return TimedTurnRight90();
        }
        if (!HeadingFacesKnownObstacle(opposite_heading))
        {
            return TimedTurnLeft90();
        }
    }
    else
    {
        preferred_heading = (Heading)((pose.heading + 3U) % 4U);
        opposite_heading = (Heading)((pose.heading + 1U) % 4U);
        if (!HeadingFacesKnownObstacle(preferred_heading))
        {
            return TimedTurnLeft90();
        }
        if (!HeadingFacesKnownObstacle(opposite_heading))
        {
            return TimedTurnRight90();
        }
    }

    if (!HeadingFacesKnownObstacle((Heading)((pose.heading + 2U) % 4U)))
    {
        return TimedTurnAround();
    }
    return 0;
}

static void HandleForwardSonarStall(void)
{
    Motor_Stop();
    if (g_sonar_forward_reference_pose_valid)
    {
        Odometry_SetPose(g_sonar_forward_reference_pose.x,
                         g_sonar_forward_reference_pose.y,
                         g_sonar_forward_reference_pose.heading);
    }
    MarkObstacleInFront();
    ScheduleReverseBeforeObstacleTurn();
    SonarForwardMonitor_Reset();
    BLE_UART_OutString("SONAR_STALL obstacle ahead\r\n");
}

static uint32_t ApplyNavigationAction(NavigationAction action)
{
    uint8_t obstacle_turn;
    uint32_t elapsed_ms = 0;

    /*
     * These timed motor moves are deliberate placeholders for hardware
     * calibration. Tune MOVE_ONE_CELL_MS and TURN_90_MS on the final robot.
     */
    switch (action)
    {
        case NAV_ACTION_FORWARD:
            if (Sonar_IsObstacleClose(g_last_sonar_cm))
            {
                MarkObstacleInFront();
                ScheduleReverseBeforeObstacleTurn();
                Motor_Stop();
                SonarForwardMonitor_Reset();
                return 0;
            }
            Motor_Forward(MOTOR_DRIVE_DUTY, MOTOR_DRIVE_DUTY);
            if (SonarForwardDriveDelay(MOVE_ONE_CELL_MS))
            {
                HandleForwardSonarStall();
                return MOVE_ONE_CELL_MS;
            }
            Motor_Stop();
            Odometry_UpdateAfterForward();
            Navigation_InvalidatePath();
            elapsed_ms = MOVE_ONE_CELL_MS;
            break;

        case NAV_ACTION_TURN_LEFT:
            elapsed_ms = ReverseBeforeObstacleTurnIfNeeded();
            obstacle_turn = elapsed_ms != 0U;
            elapsed_ms += TimedTurnLeft90();
            if (obstacle_turn)
            {
                elapsed_ms += TurnAwayFromKnownFrontObstacle(NAV_ACTION_TURN_LEFT);
            }
            break;

        case NAV_ACTION_TURN_RIGHT:
            elapsed_ms = ReverseBeforeObstacleTurnIfNeeded();
            obstacle_turn = elapsed_ms != 0U;
            elapsed_ms += TimedTurnRight90();
            if (obstacle_turn)
            {
                elapsed_ms += TurnAwayFromKnownFrontObstacle(NAV_ACTION_TURN_RIGHT);
            }
            break;

        case NAV_ACTION_TURN_AROUND:
            elapsed_ms = ReverseBeforeObstacleTurnIfNeeded();
            obstacle_turn = elapsed_ms != 0U;
            if (obstacle_turn)
            {
                elapsed_ms += TimedTurnLeft90();
                elapsed_ms += TurnAwayFromKnownFrontObstacle(NAV_ACTION_TURN_LEFT);
            }
            else
            {
                elapsed_ms += TimedTurnAround();
            }
            break;

        case NAV_ACTION_WAIT:
        case NAV_ACTION_STOP:
        default:
            Motor_Stop();
            SonarForwardMonitor_Reset();
            break;
    }
    return elapsed_ms;
}

static uint8_t BumperOnlyClassifyHit(uint8_t bumper_state)
{
    uint8_t left_hit = (bumper_state & BUMPER_LEFT_MASK) != 0;
    uint8_t right_hit = (bumper_state & BUMPER_RIGHT_MASK) != 0;

    if (left_hit && right_hit)
    {
        return BUMPER_HIT_CENTER;
    }
    if (left_hit)
    {
        return BUMPER_HIT_LEFT;
    }
    if (right_hit)
    {
        return BUMPER_HIT_RIGHT;
    }
    return BUMPER_HIT_NONE;
}

static uint8_t BumperOnlyTurnRightForHit(uint8_t hit_type)
{
    if (hit_type == BUMPER_HIT_LEFT)
    {
        return 1;
    }
    if (hit_type == BUMPER_HIT_RIGHT)
    {
        return 0;
    }

    g_bumper_center_turn_right ^= 1U;
    return g_bumper_center_turn_right;
}

static Heading BumperOnlyHeadingLeft(Heading heading)
{
    return (Heading)((heading + 3) % 4);
}

static Heading BumperOnlyHeadingRight(Heading heading)
{
    return (Heading)((heading + 1) % 4);
}

static Heading BumperOnlyHeadingBack(Heading heading)
{
    return (Heading)((heading + 2) % 4);
}

static uint8_t BumperOnlyCellFrom(uint8_t start_x,
                                  uint8_t start_y,
                                  Heading heading,
                                  uint8_t *x,
                                  uint8_t *y)
{
    int16_t next_x = start_x;
    int16_t next_y = start_y;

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

static uint8_t BumperOnlyMovePoseOneCell(Heading move_heading)
{
    Pose pose = Odometry_GetPose();
    uint8_t next_x;
    uint8_t next_y;

    if (!BumperOnlyCellFrom(pose.x, pose.y, move_heading, &next_x, &next_y))
    {
        return 0;
    }

    if (!Map_IsPassable(next_x, next_y))
    {
        return 0;
    }

    Odometry_SetPose(next_x, next_y, pose.heading);
    return 1;
}

static uint8_t BumperOnlyFrontIsMappedObstacle(void)
{
    uint8_t front_x;
    uint8_t front_y;

    if (!Odometry_GetFrontCell(&front_x, &front_y))
    {
        return 1;
    }
    return Map_GetCell(front_x, front_y) == MAP_CELL_OBSTACLE;
}

static void BumperOnlyAccumulateForwardMotion(uint32_t elapsed_ms)
{
    g_bumper_forward_ms_accum += elapsed_ms;

    while (g_bumper_forward_ms_accum >= BUMPER_CELL_DRIVE_MS)
    {
        Pose pose = Odometry_GetPose();

        if (!BumperOnlyMovePoseOneCell(pose.heading))
        {
            g_bumper_forward_ms_accum = 0;
            return;
        }

        g_bumper_forward_ms_accum -= BUMPER_CELL_DRIVE_MS;
    }
}

static void BumperOnlyTurn(uint8_t turn_right, uint32_t turn_time_ms)
{
    SonarForwardMonitor_Reset();
    if (turn_right)
    {
        Motor_Right(MOTOR_TURN_DUTY, MOTOR_TURN_DUTY);
    }
    else
    {
        Motor_Left(MOTOR_TURN_DUTY, MOTOR_TURN_DUTY);
    }
    Clock_Delay1ms(turn_time_ms);
}

static void BumperOnlyTurn90(uint8_t turn_right)
{
    BumperOnlyTurn(turn_right, TURN_90_MS);
    Motor_Stop();
    Clock_Delay1ms(BUMPER_SETTLE_MS);

    if (turn_right)
    {
        Odometry_UpdateAfterTurnRight();
    }
    else
    {
        Odometry_UpdateAfterTurnLeft();
    }
    g_bumper_forward_ms_accum = 0;
}

static void BumperOnlyTurnAround(void)
{
    uint8_t turn_right;

    g_bumper_center_turn_right ^= 1U;
    turn_right = g_bumper_center_turn_right;
    BumperOnlyTurn90(turn_right);
    BumperOnlyTurn90(turn_right);
}

static void BumperOnlyDriveBackwardPartial(uint32_t drive_ms)
{
    SonarForwardMonitor_Reset();
    g_reverse_before_obstacle_turn = 0;
    g_bumper_forward_ms_accum = 0;
    g_bumper_collision_state = 0;
    Motor_Backward(MOTOR_DRIVE_DUTY, MOTOR_DRIVE_DUTY);
    Clock_Delay1ms(drive_ms);
    Motor_Stop();
    Clock_Delay1ms(BUMPER_SETTLE_MS);
}

static void BumperOnlyDriveBackwardCells(uint8_t cells)
{
    uint8_t i;

    for (i = 0; i < cells; i++)
    {
        Pose pose = Odometry_GetPose();

        SonarForwardMonitor_Reset();
        Motor_Backward(MOTOR_DRIVE_DUTY, MOTOR_DRIVE_DUTY);
        Clock_Delay1ms(BUMPER_CELL_DRIVE_MS);
        Motor_Stop();
        Clock_Delay1ms(BUMPER_SETTLE_MS);

        (void)BumperOnlyMovePoseOneCell(BumperOnlyHeadingBack(pose.heading));
    }
}

static uint8_t BumperOnlyDriveForwardOneCell(void)
{
    uint32_t elapsed_ms = 0;
    uint8_t bumper_state;

    g_bumper_collision_state = 0;
    Motor_Forward(MOTOR_DRIVE_DUTY, MOTOR_DRIVE_DUTY);
    (void)SonarForwardMonitor_Update(0);

    while (elapsed_ms < BUMPER_CELL_DRIVE_MS)
    {
        Clock_Delay1ms(BUMPER_DRIVE_SLICE_MS);
        elapsed_ms += BUMPER_DRIVE_SLICE_MS;

        if (SonarForwardMonitor_Update(BUMPER_DRIVE_SLICE_MS))
        {
            HandleForwardSonarStall();
            g_bumper_last_hit = BUMPER_HIT_CENTER;
            g_bumper_forward_ms_accum = 0;
            g_bumper_collision_state = 0;
            return 0;
        }

        bumper_state = (uint8_t)(BumperSwitches_Read() | g_bumper_collision_state);
        if (bumper_state != 0)
        {
            Motor_Stop();
            SonarForwardMonitor_Reset();
            Clock_Delay1ms(BUMPER_DEBOUNCE_MS);
            bumper_state = (uint8_t)(BumperSwitches_Read() | g_bumper_collision_state);
            if (bumper_state != 0)
            {
                MarkObstacleInFront();
                g_bumper_last_hit = BumperOnlyClassifyHit(bumper_state);
                g_bumper_forward_ms_accum = 0;
                g_bumper_collision_state = 0;
                return 0;
            }

            g_bumper_collision_state = 0;
            Motor_Forward(MOTOR_DRIVE_DUTY, MOTOR_DRIVE_DUTY);
            (void)SonarForwardMonitor_Update(0);
        }
    }

    Motor_Stop();
    Clock_Delay1ms(BUMPER_SETTLE_MS);
    g_bumper_forward_ms_accum = 0;
    return BumperOnlyMovePoseOneCell(Odometry_GetPose().heading);
}

static uint8_t BumperOnlyDriveForwardCells(uint8_t cells)
{
    uint8_t i;

    for (i = 0; i < cells; i++)
    {
        if (!BumperOnlyDriveForwardOneCell())
        {
            return 0;
        }
    }
    return 1;
}

static uint8_t BumperOnlyStepIfPassable(uint8_t *x, uint8_t *y, Heading heading)
{
    uint8_t next_x;
    uint8_t next_y;

    if (!BumperOnlyCellFrom(*x, *y, heading, &next_x, &next_y))
    {
        return 0;
    }
    if (!Map_IsPassable(next_x, next_y))
    {
        return 0;
    }

    *x = next_x;
    *y = next_y;
    return 1;
}

static uint8_t BumperOnlyBypassPathIsPassable(uint8_t turn_right)
{
    Pose pose = Odometry_GetPose();
    Heading original_heading = pose.heading;
    Heading side_heading = turn_right ?
                           BumperOnlyHeadingRight(original_heading) :
                           BumperOnlyHeadingLeft(original_heading);
    Heading return_heading = BumperOnlyHeadingBack(side_heading);
    uint8_t x = pose.x;
    uint8_t y = pose.y;
    uint8_t i;

    if (!BumperOnlyStepIfPassable(&x, &y, side_heading))
    {
        return 0;
    }

    for (i = 0; i < BUMPER_BYPASS_FORWARD_CELLS; i++)
    {
        if (!BumperOnlyStepIfPassable(&x, &y, original_heading))
        {
            return 0;
        }
    }

    return BumperOnlyStepIfPassable(&x, &y, return_heading);
}

static uint8_t BumperOnlyChooseBypassRight(uint8_t hit_type, uint8_t *turn_right)
{
    uint8_t preferred_turn_right = BumperOnlyTurnRightForHit(hit_type);
    uint8_t alternate_turn_right = (uint8_t)!preferred_turn_right;

    if (BumperOnlyBypassPathIsPassable(preferred_turn_right))
    {
        *turn_right = preferred_turn_right;
        return 1;
    }
    if (BumperOnlyBypassPathIsPassable(alternate_turn_right))
    {
        *turn_right = alternate_turn_right;
        return 1;
    }
    return 0;
}

static uint8_t BumperOnlyExecuteBypass(uint8_t turn_right)
{
    BumperOnlyDriveBackwardPartial(BUMPER_CLEAR_BACKUP_MS);

    BumperOnlyTurn90(turn_right);
    if (!BumperOnlyDriveForwardCells(1U))
    {
        return 0;
    }

    BumperOnlyTurn90((uint8_t)!turn_right);
    if (!BumperOnlyDriveForwardCells(BUMPER_BYPASS_FORWARD_CELLS))
    {
        return 0;
    }

    BumperOnlyTurn90((uint8_t)!turn_right);
    if (!BumperOnlyDriveForwardCells(1U))
    {
        return 0;
    }

    BumperOnlyTurn90(turn_right);
    return 1;
}

static void BumperOnlyBacktrackFromTrap(void)
{
    BLE_UART_OutString("BUMPER bypass blocked; backtracking\r\n");
    BumperOnlyDriveBackwardPartial(BUMPER_CLEAR_BACKUP_MS);
    BumperOnlyDriveBackwardCells(BUMPER_BACKTRACK_CELLS);
    BumperOnlyTurnAround();
}

static void BumperOnlyAvoidObstacle(uint8_t hit_type, uint8_t mark_front_obstacle)
{
    uint8_t turn_right;

    if (mark_front_obstacle)
    {
        MarkObstacleInFront();
    }

    Motor_Stop();
    Clock_Delay1ms(BUMPER_SETTLE_MS);
    SonarForwardMonitor_Reset();
    g_reverse_before_obstacle_turn = 0;
    g_bumper_collision_state = 0;
    g_bumper_forward_ms_accum = 0;

    if (!BumperOnlyChooseBypassRight(hit_type, &turn_right))
    {
        BumperOnlyBacktrackFromTrap();
        return;
    }

    BLE_UART_OutString(turn_right ? "BUMPER bypass right\r\n" :
                                    "BUMPER bypass left\r\n");
    if (!BumperOnlyExecuteBypass(turn_right))
    {
        BumperOnlyBacktrackFromTrap();
    }
}

static void BumperOnlyContinueForward(void)
{
    Pose pose = Odometry_GetPose();

    Map_MarkFree(pose.x, pose.y);
    if (BumperOnlyFrontIsMappedObstacle())
    {
        BumperOnlyAvoidObstacle(BUMPER_HIT_CENTER, 0);
        return;
    }

    g_bumper_last_hit = BUMPER_HIT_NONE;
    g_bumper_repeat_count = 0;
    Motor_Forward(MOTOR_DRIVE_DUTY, MOTOR_DRIVE_DUTY);
    if (SonarForwardMonitor_Update(MAIN_LOOP_DELAY_MS))
    {
        g_bumper_last_hit = BUMPER_HIT_CENTER;
        g_bumper_forward_ms_accum = 0;
        HandleForwardSonarStall();
        BumperOnlyAvoidObstacle(BUMPER_HIT_CENTER, 0);
        return;
    }
    BumperOnlyAccumulateForwardMotion(MAIN_LOOP_DELAY_MS);
}

static void RunBumperOnlyExplorationStep(void)
{
    uint8_t bumper_state = (uint8_t)(BumperSwitches_Read() | g_bumper_collision_state);
    uint8_t hit_type;

    if (bumper_state == 0)
    {
        BumperOnlyContinueForward();
        return;
    }

    Clock_Delay1ms(BUMPER_DEBOUNCE_MS);
    bumper_state = BumperSwitches_Read();
    if (bumper_state == 0)
    {
        g_bumper_collision_state = 0;
        BumperOnlyContinueForward();
        return;
    }

    hit_type = BumperOnlyClassifyHit(bumper_state);
    if (hit_type == g_bumper_last_hit)
    {
        if (g_bumper_repeat_count < 3U)
        {
            g_bumper_repeat_count++;
        }
    }
    else
    {
        g_bumper_last_hit = hit_type;
        g_bumper_repeat_count = 0;
    }

    BumperOnlyAvoidObstacle(hit_type, 1);
    g_bumper_collision_state |= BumperSwitches_Read();
}

static void RunRobotStateMachineStep(void)
{
    Pose pose;
    uint8_t start_x;
    uint8_t start_y;
    uint8_t exploration_complete = 0;
    uint32_t action_elapsed_ms;
    NavigationAction action = NAV_ACTION_STOP;

    if ((g_robot_state == ROBOT_IDLE) ||
        (g_robot_state == ROBOT_ERROR))
    {
        Motor_Stop();
        SonarForwardMonitor_Reset();
        g_reverse_before_obstacle_turn = 0;
        return;
    }

    if (g_robot_state == ROBOT_DONE)
    {
        Motor_Stop();
        SonarForwardMonitor_Reset();
        g_reverse_before_obstacle_turn = 0;
        BroadcastFinalMapIfDue(MAIN_LOOP_DELAY_MS);
        return;
    }

    if (g_robot_state == ROBOT_BUMPER_EXPLORING)
    {
        RunBumperOnlyExplorationStep();
        g_step_counter++;
        if ((g_step_counter % TELEMETRY_PERIOD_STEPS) == 0)
        {
            LogStatus();
        }
        return;
    }

    g_last_sonar_cm = Sonar_ReadDistanceCm();
    pose = Odometry_GetPose();
    Map_MarkFree(pose.x, pose.y);
    if (MapSonarRay(pose, g_last_sonar_cm))
    {
        Navigation_InvalidatePath();
    }

    if (Sonar_IsObstacleClose(g_last_sonar_cm))
    {
        ScheduleReverseBeforeObstacleTurn();
    }

    switch (g_robot_state)
    {
        case ROBOT_IDLE:
            Motor_Stop();
            SonarForwardMonitor_Reset();
            break;

        case ROBOT_SONAR_EXPLORING:
            if (SonarExplorationTimeExpired())
            {
                BeginReturnHomeAfterSonarTimeout();
                break;
            }

            action = Navigation_SonarExploreStep(g_last_sonar_cm, &exploration_complete);
            if (exploration_complete)
            {
                Motor_Stop();
                SonarForwardMonitor_Reset();
                g_robot_state = ROBOT_RETURNING_HOME;
                Navigation_InvalidatePath();
                BLE_UART_OutString("SONAR map complete; returning home\r\n");
                break;
            }
            action_elapsed_ms = ApplyNavigationAction(action);
            g_sonar_exploration_elapsed_ms += action_elapsed_ms + MAIN_LOOP_DELAY_MS;
            if (SonarExplorationTimeExpired())
            {
                BeginReturnHomeAfterSonarTimeout();
            }
            break;

        case ROBOT_RETURNING_HOME:
            Map_GetStart(&start_x, &start_y);
            pose = Odometry_GetPose();
            if ((pose.x == start_x) && (pose.y == start_y))
            {
                Motor_Stop();
                SonarForwardMonitor_Reset();
                g_robot_state = ROBOT_DONE;
                BLE_UART_OutString("DONE home reached\r\n");
                BroadcastFinalMapIfDue(0);
                break;
            }

            action = Navigation_ReturnToStartStep(g_last_sonar_cm);
            (void)ApplyNavigationAction(action);
            break;

        case ROBOT_DONE:
            Motor_Stop();
            SonarForwardMonitor_Reset();
            break;

        case ROBOT_ERROR:
        default:
            Motor_Stop();
            SonarForwardMonitor_Reset();
            break;
    }

    g_step_counter++;
    if ((g_step_counter % TELEMETRY_PERIOD_STEPS) == 0)
    {
        LogStatus();
    }
}

static void RunStartupSonarTest(void)
{
    uint32_t elapsed_ms;
    char message[80];

    BLE_UART_OutString("SONAR_TEST begin 30s\r\n");
    printf("SONAR_TEST begin 30s\r\n");

    for (elapsed_ms = SONAR_TEST_INTERVAL_MS;
         elapsed_ms <= SONAR_TEST_DURATION_MS;
         elapsed_ms += SONAR_TEST_INTERVAL_MS)
    {
        float distance_cm;
        uint16_t distance_cm_int;
        uint16_t elapsed_seconds;

        Clock_Delay1ms(SONAR_TEST_INTERVAL_MS);
        distance_cm = Sonar_ReadDistanceCm();
        distance_cm_int = (uint16_t)distance_cm;
        elapsed_seconds = (uint16_t)(elapsed_ms / 1000U);

        snprintf(message,
                 sizeof(message),
                 "SONAR_TEST t=%us distance=%ucm\r\n",
                 elapsed_seconds,
                 distance_cm_int);
        BLE_UART_OutString(message);
        printf("%s", message);
    }

    BLE_UART_OutString("SONAR_TEST complete\r\n");
    printf("SONAR_TEST complete\r\n");
}

int main(void)
{
    const bool sonar_only_mode = (PATHFINDER_SONAR_ONLY_MODE != 0);
    const bool bumper_only_mode = (PATHFINDER_BUMPER_ONLY_MODE != 0);
    const bool testSonar = (PATHFINDER_TEST_SONAR != 0);

    DisableInterrupts();
    Clock_Init48MHz();
    EUSCI_A0_UART_Init_Printf();
    BLE_UART_Init();
    Motor_Init();
    if (sonar_only_mode || bumper_only_mode || testSonar)
    {
        Sonar_Init();
    }
    ResetMission(0);
    EnableInterrupts();

    Clock_Delay1ms(1000);
    BLE_UART_Reset();
    Clock_Delay1ms(1000);

    BLE_UART_OutString("Checkpoint PathFinder online\r\n");
    BLE_UART_OutString("Commands: START STOP STATUS RESET_MAP TRANSMIT_MAP SHOW MAP\r\n");
    if (bumper_only_mode)
    {
        BLE_UART_OutString("BUMPER_ONLY_MODE enabled\r\n");
        printf("BUMPER_ONLY_MODE enabled\r\n");
    }
    else if (sonar_only_mode)
    {
        BLE_UART_OutString("SONAR_ONLY_MODE enabled\r\n");
        printf("SONAR_ONLY_MODE enabled\r\n");
    }
    if (testSonar)
    {
        BLE_UART_OutString("TEST_SONAR enabled\r\n");
        printf("TEST_SONAR enabled\r\n");
        RunStartupSonarTest();
    }
    if (bumper_only_mode)
    {
        BumperSwitches_Init();
    }
    if (PATHFINDER_AUTOSTART)
    {
        BLE_UART_OutString("AUTOSTART enabled\r\n");
        StartMissionAfterStartupDelay();
    }

    printf("3\n");
    while (1)
    {
        PollBleCommands();
        RunRobotStateMachineStep();
        Clock_Delay1ms(MAIN_LOOP_DELAY_MS);
    }
}
