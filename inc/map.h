/**
 * @file map.h
 * @brief Fixed-size SLAM-lite grid map for Checkpoint PathFinder.
 */

#ifndef INC_MAP_H_
#define INC_MAP_H_

#include <stdint.h>

#define MAP_WIDTH 40
#define MAP_HEIGHT 40
#define MAP_CELL_SIZE_INCHES 6
#define MAP_CELL_COUNT (MAP_WIDTH * MAP_HEIGHT)
#define MAP_START_X (MAP_WIDTH / 2)
#define MAP_START_Y (MAP_HEIGHT / 2)

typedef enum
{
    MAP_CELL_UNKNOWN = 0,
    MAP_CELL_FREE,
    MAP_CELL_OBSTACLE,
    MAP_CELL_START,
    MAP_CELL_CURRENT_POSITION
} MapCellState;

void Map_Init(void);
uint8_t Map_IsInBounds(int16_t x, int16_t y);
uint8_t Map_IsPassable(uint8_t x, uint8_t y);
uint8_t Map_IsKnownPassable(uint8_t x, uint8_t y);
MapCellState Map_GetCell(uint8_t x, uint8_t y);
void Map_MarkFree(uint8_t x, uint8_t y);
void Map_MarkObstacle(uint8_t x, uint8_t y);
void Map_SetCurrentPosition(uint8_t x, uint8_t y);
void Map_GetStart(uint8_t *x, uint8_t *y);
void Map_LogOverBluetooth(void);
void Map_LogOverSerial(void);
void Map_LogOverBluetoothAndSerial(void);

#endif /* INC_MAP_H_ */
