#ifndef GX_ROUTE_H
#define GX_ROUTE_H
#include "race_config.h"

#define MAX_POSTS 24U
#define MAX_WAYPOINTS 64U
typedef struct {
    uint8_t count;
    FieldPoint post[MAX_POSTS];  /* 黑柱圆心，含雷达报在格外的有效坐标 */
} ObstacleMap;

typedef struct {
    uint8_t count;
    FieldPoint end[MAX_WAYPOINTS]; /* 不含起点，每段只沿一个轴平移 */
} Route;

FieldPoint Route_Home(const RaceConfig *cfg);
bool Route_MapTurnClear(const RaceConfig *cfg, const ObstacleMap *map, FieldPoint center);
bool Route_MapPlaceTurn(const RaceConfig *cfg, const ObstacleMap *map, FieldPoint from,
                        Route *route, unsigned *before);
/* 空场专用。在已有路线中插入转身点，返回转身之前要走完的直线数。 */
bool Route_PlaceTurn(const RaceConfig *cfg, FieldPoint from, Route *route, unsigned *before);
bool Route_TurnClear(const RaceConfig *cfg, FieldPoint center);
/* 使用静态 BFS 工作区。仅由 mission 任务调用。 */
bool Route_AllReachable(const RaceConfig *cfg, const ObstacleMap *map);
bool Route_Plan(const RaceConfig *cfg, const ObstacleMap *map,
                FieldPoint from, FieldPoint to, Route *route);
#endif
