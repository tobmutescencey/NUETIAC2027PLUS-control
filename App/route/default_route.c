#include "default_route.h"

static const RouteStep demo[] = {
    ROUTE_GOTO(0, 800),       // 直线到 (0, 800)，保持锁定航向
    ROUTE_FACE(90),           // 原地朝向初始左方
    ROUTE_GOTO(500, 200),     // 沿世界 +X、−Y 斜移，车头仍朝 90°
    ROUTE_GOTO_POSE(0, 0, 0), // 回到原点，停稳后转回初始朝向
};
const RouteSegment default_route = ROUTE_SEGMENT(demo);
