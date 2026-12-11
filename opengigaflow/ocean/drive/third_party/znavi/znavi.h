// znavi: header-only lane-level navigation (route graph, online routing, lane feasibility, waypoints) and a
// P route-tracking controller. Include this, or the individual headers:
//   znavi_build.h    batch / graph builder (map polylines -> routing tables)
//   znavi_runtime.h  ZNavi map + tables, online goals, agent localisation, waypoints, feasibility
//   znavi_sidecar.h  .znavi cache files (PufferDrive ZNAV v2 compatible)
//   znavi_pctrl.h    P controller producing acceleration / steering / curvature commands
#ifndef ZNAVI_H
#define ZNAVI_H

#define ZNAVI_VERSION_MAJOR 0
#define ZNAVI_VERSION_MINOR 1
#define ZNAVI_VERSION_PATCH 0

#include "znavi_build.h"
#include "znavi_runtime.h"
#include "znavi_sidecar.h"
#include "znavi_pctrl.h"

#endif // ZNAVI_H
