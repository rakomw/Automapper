/**
 * @file map.c
 * @brief Fixed grid map memory.
 */

#include "../inc/map.h"

#include <stdio.h>
#include "../inc/BLE_UART.h"

static MapCellState g_grid[MAP_HEIGHT][MAP_WIDTH];
static uint8_t g_current_x = MAP_START_X;
static uint8_t g_current_y = MAP_START_Y;

static char MapCellToChar(uint8_t x, uint8_t y)
{
    if ((x == g_current_x) && (y == g_current_y))
    {
        return 'R';
    }

    switch (g_grid[y][x])
    {
        case MAP_CELL_FREE: return '.';
        case MAP_CELL_OBSTACLE: return '#';
        case MAP_CELL_START: return 'S';
        case MAP_CELL_CURRENT_POSITION: return 'R';
        case MAP_CELL_UNKNOWN:
        default: return '?';
    }
}

void Map_Init(void)
{
    uint8_t x;
    uint8_t y;

    for (y = 0; y < MAP_HEIGHT; y++)
    {
        for (x = 0; x < MAP_WIDTH; x++)
        {
            g_grid[y][x] = MAP_CELL_UNKNOWN;
        }
    }

    g_current_x = MAP_START_X;
    g_current_y = MAP_START_Y;
    g_grid[MAP_START_Y][MAP_START_X] = MAP_CELL_START;
}

uint8_t Map_IsInBounds(int16_t x, int16_t y)
{
    return (x >= 0) && (x < MAP_WIDTH) && (y >= 0) && (y < MAP_HEIGHT);
}

uint8_t Map_IsPassable(uint8_t x, uint8_t y)
{
    if (!Map_IsInBounds(x, y))
    {
        return 0;
    }
    return g_grid[y][x] != MAP_CELL_OBSTACLE;
}

uint8_t Map_IsKnownPassable(uint8_t x, uint8_t y)
{
    if (!Map_IsInBounds(x, y))
    {
        return 0;
    }

    switch (g_grid[y][x])
    {
        case MAP_CELL_FREE:
        case MAP_CELL_START:
        case MAP_CELL_CURRENT_POSITION:
            return 1;

        case MAP_CELL_UNKNOWN:
        case MAP_CELL_OBSTACLE:
        default:
            return 0;
    }
}

MapCellState Map_GetCell(uint8_t x, uint8_t y)
{
    if (!Map_IsInBounds(x, y))
    {
        return MAP_CELL_OBSTACLE;
    }
    return g_grid[y][x];
}

void Map_MarkFree(uint8_t x, uint8_t y)
{
    if (!Map_IsInBounds(x, y))
    {
        return;
    }

    if (g_grid[y][x] != MAP_CELL_START)
    {
        g_grid[y][x] = MAP_CELL_FREE;
    }
}

void Map_MarkObstacle(uint8_t x, uint8_t y)
{
    if (!Map_IsInBounds(x, y))
    {
        return;
    }

    if (g_grid[y][x] != MAP_CELL_START)
    {
        g_grid[y][x] = MAP_CELL_OBSTACLE;
    }
}

void Map_SetCurrentPosition(uint8_t x, uint8_t y)
{
    if (!Map_IsInBounds(x, y))
    {
        return;
    }

    g_current_x = x;
    g_current_y = y;
    Map_MarkFree(x, y);
}

void Map_GetStart(uint8_t *x, uint8_t *y)
{
    if (x != 0)
    {
        *x = MAP_START_X;
    }
    if (y != 0)
    {
        *y = MAP_START_Y;
    }
}

void Map_LogOverBluetooth(void)
{
    char line[MAP_WIDTH + 4];
    uint8_t x;
    uint8_t y;

    BLE_UART_OutString("MAP BEGIN\r\n");
    for (y = 0; y < MAP_HEIGHT; y++)
    {
        for (x = 0; x < MAP_WIDTH; x++)
        {
            line[x] = MapCellToChar(x, y);
        }
        line[MAP_WIDTH] = '\r';
        line[MAP_WIDTH + 1] = '\n';
        line[MAP_WIDTH + 2] = '\0';
        BLE_UART_OutString(line);
    }
    BLE_UART_OutString("MAP END\r\n");
}

void Map_LogOverSerial(void)
{
    char line[MAP_WIDTH + 4];
    uint8_t x;
    uint8_t y;

    printf("MAP BEGIN\r\n");
    for (y = 0; y < MAP_HEIGHT; y++)
    {
        for (x = 0; x < MAP_WIDTH; x++)
        {
            line[x] = MapCellToChar(x, y);
        }
        line[MAP_WIDTH] = '\r';
        line[MAP_WIDTH + 1] = '\n';
        line[MAP_WIDTH + 2] = '\0';
        printf("%s", line);
    }
    printf("MAP END\r\n");
}

void Map_LogOverBluetoothAndSerial(void)
{
    char ble_line[MAP_WIDTH + 4];
    char serial_line[MAP_WIDTH + 4];
    uint8_t x;
    uint8_t y;

    BLE_UART_OutString("MAP BEGIN\r\n");
    printf("MAP BEGIN\r\n");
    for (y = 0; y < MAP_HEIGHT; y++)
    {
        for (x = 0; x < MAP_WIDTH; x++)
        {
            char cell = MapCellToChar(x, y);

            ble_line[x] = cell;
            serial_line[x] = cell;
        }
        ble_line[MAP_WIDTH] = '\r';
        ble_line[MAP_WIDTH + 1] = '\n';
        ble_line[MAP_WIDTH + 2] = '\0';
        serial_line[MAP_WIDTH] = '\r';
        serial_line[MAP_WIDTH + 1] = '\n';
        serial_line[MAP_WIDTH + 2] = '\0';
        BLE_UART_OutString(ble_line);
        printf("%s", serial_line);
    }
    BLE_UART_OutString("MAP END\r\n");
    printf("MAP END\r\n");
}
