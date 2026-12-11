// znavi runtime: lane-level route following on top of the znavi_build.h tables.
//
// A ZNavi holds, for one map:
//   - a copy of the map polylines and the navi lines (one per lane segment) with their samples (sub-lines),
//   - a lane lookup grid,
//   - goal tables: per goal and sample, the next route sample, the driven distance to the goal and the lane
//     feasibilities (how far the agent can keep driving in the left / current / right lane and still reach the goal),
//   - optionally the routing graph, so goals can be added online with znavi_route_to().
// A ZNaviAgent holds one agent's localization on the route (lane, route sample, projection, feasibility, distance).
//
// Threading: queries (znavi_agent_update, znavi_waypoints, ...) only read the ZNavi and are safe to run concurrently.
// znavi_route_to / znavi_release_goal / znavi_clear_goals mutate it (and may reallocate the goal tables): call them
// while no other thread uses the ZNavi, e.g. at reset or on a goal change in the (single-threaded) step.
//
// Goal lifetime: every successful znavi_route_to takes one reference on the returned goal; drop it with
// znavi_release_goal when the agent stops following that goal. Once rcfg.max_goals goals exist, znavi_route_to
// recycles the least recently requested goal without references before growing the tables (and fails only when
// all rcfg.max_goals goals are referenced).
// Goals from precomputed tables (batch, sidecar) are pinned with one reference.
//
// Ported from PufferDrive pufferlib/ocean/drive/zbin.h (ZNavigation runtime); behaviour is kept identical.

#ifndef ZNAVI_RUNTIME_H
#define ZNAVI_RUNTIME_H

#include "znavi_build.h"

#define ZNAVI_FEASIBILITY_LEFT 0
#define ZNAVI_FEASIBILITY_CENTER 1
#define ZNAVI_FEASIBILITY_RIGHT 2
#define ZNAVI_GRID_MAX_VISION_RANGE 64

typedef struct {
    float grid_cell_size;        // m, lane lookup grid cell
    int grid_vision_range;       // cells, side of the square of neighbour cells scanned per cell (<= 64)
    int grid_max_entries;        // unique (polyline, segment) entries scanned per cell before truncation
    int segment_max_cells;       // cells registered per polyline segment
    float max_lane_distance;     // m, lanes farther away are not localized to
    float max_nearby_lane_distance; // m, lanes considered for route-aware selection
    float lane_tie_distance;     // m, nearby lanes within this of the nearest one compete on route distance
    float heading_tolerance;     // rad, lanes misaligned by more than this get heading_penalty added
    float heading_penalty;       // m
    float max_lane_feasibility;  // m, feasibilities are clamped to this
    int max_walk_steps;          // route samples walked per waypoint query
    int max_goals;               // goal table capacity (batch + online goals)
} ZNaviRuntimeConfig;

static inline ZNaviRuntimeConfig znavi_default_runtime_config(void) {
    ZNaviRuntimeConfig c;
    c.grid_cell_size = 5.0f;
    c.grid_vision_range = 30;
    c.grid_max_entries = 750;
    c.segment_max_cells = 256;
    c.max_lane_distance = 10.0f;
    c.max_nearby_lane_distance = 4.0f;
    c.lane_tie_distance = 1.5f;
    c.heading_tolerance = (float)(M_PI / 3.0);
    c.heading_penalty = 1000.0f;
    c.max_lane_feasibility = 500.0f;
    c.max_walk_steps = 512;
    c.max_goals = 256;
    return c;
}

typedef struct {
    ZNaviRuntimeConfig rcfg;
    ZNaviBuildConfig bcfg;
    float unreachable_distance; // distance_to_goal of samples that cannot reach the goal

    // Map copy
    int num_polylines;
    int *point_offset; // [num_polylines + 1]
    float *px, *py;    // [point_offset[num_polylines]]
    unsigned char *polyline_is_lane;
    float *polyline_speed_limit; // m/s, bcfg.default_speed_limit where the input had none
    int *segment_line;           // [point_offset[num_polylines]] line of segment k of p at point_offset[p] + k, or -1

    // Navi lines: navi entity e = goal * num_lines + line; line points k = 0..num_points-1 are uniform on the segment
    int num_lines;
    int *line_polyline;      // [num_lines]
    int *line_segment;       // [num_lines]
    int *line_num_points;    // [num_lines] sub-lines + 1
    int *line_sample_offset; // [num_lines]
    float *line_x0, *line_y0, *line_x1, *line_y1;
    int samples_per_goal;

    // Goal tables, [goal * samples_per_goal + line_sample_offset[line] + point]
    int num_goals, goal_capacity;
    float *goal_x, *goal_y; // goal position snapped onto its lane
    int *next_entity, *next_point;
    float *feasibility_left, *feasibility_center, *feasibility_right, *distance_to_goal;

    // Online goals (NULL graph: read-only tables)
    ZNaviGraph *graph;
    ZNaviSolveScratch scratch;
    ZnbGoalSet *goal_sets; // [goal_capacity] members of each goal (n = 0: unknown, e.g. loaded tables)
    int *goal_refs;          // [goal_capacity] references taken by znavi_route_to (tables: pinned at 1)
    uint64_t *goal_last_use; // [goal_capacity] use_clock of the last znavi_route_to returning the goal
    uint64_t use_clock;
    int *solve_next;       // [samples_per_goal]
    uint64_t rng;          // feasibility bonus stream of online goals

    // Lane lookup grid: per cell the lane (polyline, segment) candidates in scan order
    float grid_min_x, grid_max_y, grid_max_x, grid_min_y;
    int grid_cols, grid_rows;
    int *cell_offset;    // [cells + 1]
    int *cell_candidate; // pairs (polyline, segment)
} ZNavi;

typedef struct {
    int goal;                                    // goal index, -1: none
    int has_mission_goal;                        // mission_goal_* is set (route end may be appended to waypoints)
    float mission_goal_x, mission_goal_y;        // requested goal position (may be off the lane graph)
    int lane_polyline, lane_segment;             // closest aligned lane, -1: none within max_lane_distance
    int last_lane_polyline;                      // last lane ever localized to, -1: never
    int navi_entity, navi_point;                 // route sample the agent is on, -1: none
    float proj_x, proj_y;                        // projection onto the route sample (agent position when none)
    float speed_limit;                           // m/s of the localized lane, 0 when none
    float feasibility_m[3];                      // left / center / right, m
    float distance_to_goal;                      // m along the route, unreachable_distance when off route
    float prev_distance_to_goal;                 // value before the last update that found a lane
    int off_route;                               // the localized lane cannot reach the goal
    int off_route_sticky;                        // off_route was set since the last reset
} ZNaviAgent;

// ------------------------------------------------------------------------------------------------------------------
// Geometry helpers (float, matching the PufferDrive runtime bit for bit)
// ------------------------------------------------------------------------------------------------------------------

#define ZNAVI_MIN(a, b) ((a) < (b) ? (a) : (b))
#define ZNAVI_MAX(a, b) ((a) > (b) ? (a) : (b))
#define ZNAVI_CLAMP(v, lo, hi) (ZNAVI_MIN(hi, ZNAVI_MAX(v, lo)))

static inline float znavi_projection_scalar(float px, float py, float x1, float y1, float x2, float y2, int clamp) {
    float dx = x2 - x1;
    float dy = y2 - y1;
    if (dx == 0 && dy == 0)
        return sqrtf((px - x1) * (px - x1) + (py - y1) * (py - y1));
    float t = ((px - x1) * dx + (py - y1) * dy) / (dx * dx + dy * dy);
    if (clamp)
        t = t < 0 ? 0 : (t > 1 ? 1 : t);
    return t;
}

static inline float znavi_point_segment_distance(float px, float py, float x1, float y1, float x2, float y2) {
    float dx = x2 - x1;
    float dy = y2 - y1;
    float hypot2 = dx * dx + dy * dy;
    if (hypot2 < 0.001F)
        return sqrtf((px - x1) * (px - x1) + (py - y1) * (py - y1));
    float t = ((px - x1) * dx + (py - y1) * dy) / hypot2;
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    float cx = x1 + t * dx;
    float cy = y1 + t * dy;
    return sqrtf((px - cx) * (px - cx) + (py - cy) * (py - cy));
}

// World (x, y) relative to a pose, in the pose frame (forward, left), divided by `norm`.
static inline void znavi_to_ego_frame(float ego_x, float ego_y, float ego_heading, float x, float y, float norm,
                                      float *forward, float *left) {
    float hx = cosf(ego_heading), hy = sinf(ego_heading);
    float dx = x - ego_x, dy = y - ego_y;
    *forward = (dx * hx + dy * hy) / norm;
    *left = (-dx * hy + dy * hx) / norm;
}

static inline int znavi_num_points(const ZNavi *zn, int entity) { return zn->line_num_points[entity % zn->num_lines]; }

static inline size_t znavi_sample_base(const ZNavi *zn, int entity) {
    int goal = entity / zn->num_lines;
    return (size_t)goal * zn->samples_per_goal + zn->line_sample_offset[entity - goal * zn->num_lines];
}

// Point k of a navi entity (uniform on the line's segment).
static inline void znavi_point(const ZNavi *zn, int entity, int point, float *out_x, float *out_y) {
    int line = entity % zn->num_lines;
    int denom = ZNAVI_MAX(zn->line_num_points[line] - 1, 1);
    *out_x = zn->line_x0[line] + (zn->line_x1[line] - zn->line_x0[line]) / (float)denom * point;
    *out_y = zn->line_y0[line] + (zn->line_y1[line] - zn->line_y0[line]) / (float)denom * point;
}

static inline int znavi_reachable(const ZNavi *zn, float distance) {
    return distance < zn->unreachable_distance - 0.01f;
}

// ------------------------------------------------------------------------------------------------------------------
// Construction
// ------------------------------------------------------------------------------------------------------------------

static inline int znavi_grid_index(const ZNavi *zn, float x, float y) {
    if (zn->grid_cols <= 0 || zn->grid_rows <= 0)
        return -1;
    int gx = (int)((x - zn->grid_min_x) / zn->rcfg.grid_cell_size);
    int gy = (int)((y - zn->grid_min_y) / zn->rcfg.grid_cell_size);
    if (gx < 0 || gx >= zn->grid_cols || gy < 0 || gy >= zn->grid_rows)
        return -1;
    return gy * zn->grid_cols + gx;
}

static inline int znavi_walk_segment_cells(const ZNavi *zn, float x0, float y0, float x1, float y1, int *out,
                                           int max_out) {
    float dx = x1 - x0, dy = y1 - y0;
    float step = zn->rcfg.grid_cell_size * 0.5f;
    int n_steps = ZNAVI_MAX(2, (int)(sqrtf(dx * dx + dy * dy) / step) + 1);
    int count = 0, prev = -1;
    for (int s = 0; s <= n_steps; s++) {
        float t = (float)s / (float)n_steps;
        int idx = znavi_grid_index(zn, x0 + t * dx, y0 + t * dy);
        if (idx == -1 || idx == prev)
            continue;
        prev = idx;
        int dup = 0;
        for (int k = 0; k < ZNAVI_MIN(count, max_out) && !dup; k++)
            dup = out[k] == idx;
        if (dup)
            continue;
        if (count < max_out)
            out[count] = idx;
        count++;
    }
    return count;
}

// Spiral cell offsets (x, y pairs) around a cell, nearest rings first.
static inline int znavi_spiral_offsets(int range, int *out) {
    static const int dx[] = {1, 0, -1, 0};
    static const int dy[] = {0, 1, 0, -1};
    int x = 0, y = 0, dir = 0, steps_to_take = 1, steps_taken = 0, segments = 0, total = 1;
    int max_offsets = range * range;
    out[0] = out[1] = 0;
    while (total < max_offsets) {
        x += dx[dir];
        y += dy[dir];
        if (abs(x) <= range / 2 && abs(y) <= range / 2) {
            out[total * 2] = x;
            out[total * 2 + 1] = y;
            total++;
        }
        if (++steps_taken != steps_to_take)
            continue;
        steps_taken = 0;
        dir = (dir + 1) % 4;
        if (++segments % 2 == 0)
            steps_to_take++;
    }
    return total;
}

// Lane lookup grid over all polylines. Each cell lists the lane segments among the first grid_max_entries unique
// (polyline, segment) entries met scanning the neighbour cells in spiral order, dropping segments that are too far
// from the cell to ever be localized to (this does not change any query result).
static inline void znavi_build_grid(ZNavi *zn) {
    const ZNaviRuntimeConfig *r = &zn->rcfg;
    const int P = zn->num_polylines;
    int first = 1;
    float min_x = 0, max_x = 0, min_y = 0, max_y = 0;
    for (int i = 0; i < zn->point_offset[P]; i++) {
        float x = zn->px[i], y = zn->py[i];
        if (!isfinite(x) || !isfinite(y))
            continue;
        if (first) {
            min_x = max_x = x;
            min_y = max_y = y;
            first = 0;
            continue;
        }
        min_x = x < min_x ? x : min_x;
        max_x = x > max_x ? x : max_x;
        max_y = y > max_y ? y : max_y;
        min_y = y < min_y ? y : min_y;
    }
    zn->grid_min_x = min_x;
    zn->grid_max_x = max_x;
    zn->grid_min_y = min_y;
    zn->grid_max_y = max_y;
    // floor + 1 (PufferDrive: ceil) so points on the max edge of the bounding box fall inside the grid.
    zn->grid_cols = (int)floorf((max_x - min_x) / r->grid_cell_size) + 1;
    zn->grid_rows = (int)floorf((max_y - min_y) / r->grid_cell_size) + 1;
    const int cells = zn->grid_cols * zn->grid_rows;

    // Segment -> cells CSR
    int *seg_cells = (int *)znb_alloc((size_t)r->segment_max_cells, sizeof(int));
    int *cell_count = (int *)znb_alloc((size_t)cells + 1, sizeof(int));
    for (int pass = 0; pass < 2; pass++) {
        for (int p = 0; p < P; p++)
            for (int k = zn->point_offset[p]; k + 1 < zn->point_offset[p + 1]; k++) {
                int n = znavi_walk_segment_cells(zn, zn->px[k], zn->py[k], zn->px[k + 1], zn->py[k + 1], seg_cells,
                                                 r->segment_max_cells);
                n = ZNAVI_MIN(n, r->segment_max_cells);
                for (int c = 0; c < n; c++) {
                    if (pass == 0)
                        cell_count[seg_cells[c] + 1]++;
                    else
                        zn->cell_candidate[cell_count[seg_cells[c]]++] = k; // global segment index
                }
            }
        if (pass == 0) {
            for (int c = 0; c < cells; c++)
                cell_count[c + 1] += cell_count[c];
            zn->cell_candidate = (int *)znb_alloc((size_t)cell_count[cells], sizeof(int));
            zn->cell_offset = (int *)znb_alloc((size_t)cells + 1, sizeof(int));
            memcpy(zn->cell_offset, cell_count, ((size_t)cells + 1) * sizeof(int));
        }
    }
    free(seg_cells);
    free(cell_count);
    int *entry_offset = zn->cell_offset, *entries = zn->cell_candidate; // per cell: segments touching it

    // Global segment -> polyline
    int *seg_poly = (int *)znb_alloc((size_t)zn->point_offset[P], sizeof(int));
    for (int p = 0; p < P; p++)
        for (int k = zn->point_offset[p]; k < zn->point_offset[p + 1]; k++)
            seg_poly[k] = p;

    int *spiral = (int *)znb_alloc((size_t)r->grid_vision_range * r->grid_vision_range * 2, sizeof(int));
    int num_offsets = znavi_spiral_offsets(r->grid_vision_range, spiral);
    int *stamp = (int *)znb_alloc((size_t)zn->point_offset[P], sizeof(int));
    int *found = (int *)znb_alloc((size_t)r->grid_max_entries, sizeof(int));
    ZnbIVec out = {0};
    int *out_offset = (int *)znb_alloc((size_t)cells + 1, sizeof(int));
    const float reach = r->max_lane_distance + r->grid_cell_size * 1.5f;
    for (int cell = 0; cell < cells; cell++) {
        int cx = cell % zn->grid_cols, cy = cell / zn->grid_cols;
        float x0 = zn->grid_min_x + cx * r->grid_cell_size, y0 = zn->grid_min_y + cy * r->grid_cell_size;
        float mx = x0 + 0.5f * r->grid_cell_size, my = y0 + 0.5f * r->grid_cell_size;
        int unique = 0;
        for (int j = 0; j < num_offsets && unique < r->grid_max_entries; j++) {
            int x = cx + spiral[j * 2], y = cy + spiral[j * 2 + 1];
            if (x < 0 || x >= zn->grid_cols || y < 0 || y >= zn->grid_rows)
                continue;
            int g = zn->grid_cols * y + x;
            for (int k = entry_offset[g]; k < entry_offset[g + 1] && unique < r->grid_max_entries; k++) {
                int seg = entries[k];
                if (stamp[seg] == cell + 1)
                    continue;
                stamp[seg] = cell + 1;
                found[unique++] = seg;
            }
        }
        for (int u = 0; u < unique; u++) {
            int seg = found[u], p = seg_poly[seg];
            if (!zn->polyline_is_lane[p])
                continue;
            float d = znavi_point_segment_distance(mx, my, zn->px[seg], zn->py[seg], zn->px[seg + 1], zn->py[seg + 1]);
            if (!(d <= reach))
                continue;
            znb_ipush(&out, p);
            znb_ipush(&out, seg - zn->point_offset[p]);
        }
        out_offset[cell + 1] = out.n / 2;
    }
    free(entry_offset);
    free(entries);
    free(seg_poly);
    free(spiral);
    free(stamp);
    free(found);
    zn->cell_offset = out_offset;
    zn->cell_candidate = out.a != NULL ? out.a : (int *)znb_alloc(1, sizeof(int));
}

// Copies the map and validates it. Returns NULL (with a message on stderr) on invalid input.
static inline ZNavi *znavi_alloc_map(const ZNaviMapInput *in, const ZNaviBuildConfig *bcfg,
                                     const ZNaviRuntimeConfig *rcfg) {
    ZNaviRuntimeConfig r = rcfg != NULL ? *rcfg : znavi_default_runtime_config();
    ZNaviBuildConfig b = bcfg != NULL ? *bcfg : znavi_default_config();
    if (in == NULL || in->num_polylines < 0 || (in->num_polylines > 0 && (in->point_offset == NULL || in->x == NULL ||
                                                                          in->y == NULL || in->type == NULL))) {
        fprintf(stderr, "znavi: invalid map input\n");
        return NULL;
    }
    if (!(r.grid_cell_size > 0) || r.grid_vision_range < 1 || r.grid_vision_range > ZNAVI_GRID_MAX_VISION_RANGE ||
        r.grid_max_entries < 1 || r.segment_max_cells < 1 || r.max_walk_steps < 1 || r.max_goals < 0) {
        fprintf(stderr, "znavi: invalid runtime config\n");
        return NULL;
    }
    ZNavi *zn = (ZNavi *)znb_alloc(1, sizeof(ZNavi));
    zn->rcfg = r;
    zn->bcfg = b;
    zn->unreachable_distance = (float)b.unreachable_distance;
    zn->rng = b.seed;
    const int P = in->num_polylines;
    zn->num_polylines = P;
    zn->point_offset = (int *)znb_alloc((size_t)P + 1, sizeof(int));
    if (P > 0)
        memcpy(zn->point_offset, in->point_offset, ((size_t)P + 1) * sizeof(int));
    const int np = zn->point_offset[P];
    zn->px = (float *)znb_alloc((size_t)np, sizeof(float));
    zn->py = (float *)znb_alloc((size_t)np, sizeof(float));
    if (np > 0) {
        memcpy(zn->px, in->x, (size_t)np * sizeof(float));
        memcpy(zn->py, in->y, (size_t)np * sizeof(float));
    }
    zn->polyline_is_lane = (unsigned char *)znb_alloc((size_t)P, 1);
    zn->polyline_speed_limit = (float *)znb_alloc((size_t)P, sizeof(float));
    zn->segment_line = (int *)znb_alloc((size_t)np, sizeof(int));
    for (int i = 0; i < np; i++)
        zn->segment_line[i] = -1;
    for (int p = 0; p < P; p++) {
        zn->polyline_is_lane[p] = znb_role(in, p) == ZNB_ROLE_LANE;
        float v = in->speed_limit != NULL ? in->speed_limit[p] : 0.0f;
        zn->polyline_speed_limit[p] = v > 0.0f ? v : (float)b.default_speed_limit;
    }
    return zn;
}

// Sets the navi lines (lane `line_polyline[l]`, segment `line_segment[l]`, `line_num_sub[l]` samples). Returns 0, or
// -1 when a line does not refer to a lane segment of the map.
static inline int znavi_set_lines(ZNavi *zn, int num_lines, const int *line_polyline, const int *line_segment,
                                  const int *line_num_sub) {
    zn->num_lines = num_lines;
    zn->line_polyline = (int *)znb_alloc((size_t)num_lines, sizeof(int));
    zn->line_segment = (int *)znb_alloc((size_t)num_lines, sizeof(int));
    zn->line_num_points = (int *)znb_alloc((size_t)num_lines, sizeof(int));
    zn->line_sample_offset = (int *)znb_alloc((size_t)num_lines, sizeof(int));
    zn->line_x0 = (float *)znb_alloc((size_t)num_lines, sizeof(float));
    zn->line_y0 = (float *)znb_alloc((size_t)num_lines, sizeof(float));
    zn->line_x1 = (float *)znb_alloc((size_t)num_lines, sizeof(float));
    zn->line_y1 = (float *)znb_alloc((size_t)num_lines, sizeof(float));
    int samples = 0;
    for (int l = 0; l < num_lines; l++) {
        int p = line_polyline[l], k = line_segment[l];
        if (p < 0 || p >= zn->num_polylines || !zn->polyline_is_lane[p] || k < 0 ||
            k > zn->point_offset[p + 1] - zn->point_offset[p] - 2 || line_num_sub[l] < 0)
            return -1;
        int o = zn->point_offset[p] + k;
        zn->line_polyline[l] = p;
        zn->line_segment[l] = k;
        zn->line_num_points[l] = line_num_sub[l] + 1;
        zn->line_sample_offset[l] = samples;
        zn->line_x0[l] = zn->px[o];
        zn->line_y0[l] = zn->py[o];
        zn->line_x1[l] = zn->px[o + 1];
        zn->line_y1[l] = zn->py[o + 1];
        zn->segment_line[o] = l;
        samples += line_num_sub[l];
    }
    zn->samples_per_goal = samples;
    return 0;
}

// Grows the goal tables to hold `capacity` goals. Returns 0, or -1 above rcfg.max_goals.
static inline int znavi_reserve_goals(ZNavi *zn, int capacity) {
    if (capacity <= zn->goal_capacity)
        return 0;
    if (capacity > zn->rcfg.max_goals)
        return -1;
    size_t S = (size_t)zn->samples_per_goal, old = (size_t)zn->goal_capacity, cap = (size_t)capacity;
    int **ints[2] = {&zn->next_entity, &zn->next_point};
    float **floats[4] = {&zn->feasibility_left, &zn->feasibility_center, &zn->feasibility_right,
                         &zn->distance_to_goal};
    for (int k = 0; k < 2; k++) {
        int *a = (int *)znb_alloc(cap * S, sizeof(int));
        if (old > 0)
            memcpy(a, *ints[k], old * S * sizeof(int));
        free(*ints[k]);
        *ints[k] = a;
    }
    for (int k = 0; k < 4; k++) {
        float *a = (float *)znb_alloc(cap * S, sizeof(float));
        if (old > 0)
            memcpy(a, *floats[k], old * S * sizeof(float));
        free(*floats[k]);
        *floats[k] = a;
    }
    float **xy[2] = {&zn->goal_x, &zn->goal_y};
    for (int k = 0; k < 2; k++) {
        float *a = (float *)znb_alloc(cap, sizeof(float));
        if (old > 0)
            memcpy(a, *xy[k], old * sizeof(float));
        free(*xy[k]);
        *xy[k] = a;
    }
    ZnbGoalSet *sets = (ZnbGoalSet *)znb_alloc(cap, sizeof(ZnbGoalSet));
    if (old > 0)
        memcpy(sets, zn->goal_sets, old * sizeof(ZnbGoalSet));
    free(zn->goal_sets);
    zn->goal_sets = sets;
    int *refs = (int *)znb_alloc(cap, sizeof(int));
    uint64_t *last_use = (uint64_t *)znb_alloc(cap, sizeof(uint64_t));
    if (old > 0) {
        memcpy(refs, zn->goal_refs, old * sizeof(int));
        memcpy(last_use, zn->goal_last_use, old * sizeof(uint64_t));
    }
    free(zn->goal_refs);
    free(zn->goal_last_use);
    zn->goal_refs = refs;
    zn->goal_last_use = last_use;
    zn->goal_capacity = capacity;
    return 0;
}

// Appends the goals of builder tables (same lines as zn). Returns the index of the first appended goal, or -1.
static inline int znavi_append_tables(ZNavi *zn, const ZNaviTables *t) {
    if (t->num_lines != zn->num_lines || t->num_samples != zn->samples_per_goal)
        return -1;
    int g0 = zn->num_goals, nl = zn->num_lines, S = zn->samples_per_goal;
    if (znavi_reserve_goals(zn, g0 + t->num_goals) != 0)
        return -1;
    float fmax = zn->rcfg.max_lane_feasibility;
    for (int g = 0; g < t->num_goals; g++) {
        zn->goal_x[g0 + g] = t->goal_x[g];
        zn->goal_y[g0 + g] = t->goal_y[g];
        zn->goal_refs[g0 + g] = 1;
        for (int s = 0; s < S; s++) {
            size_t i = (size_t)g * S + s, o = (size_t)(g0 + g) * S + s;
            int next = t->next_sample[i];
            zn->next_entity[o] = next < 0 ? -1 : (g0 + g) * nl + t->sample_line[next];
            zn->next_point[o] = next < 0 ? -1 : t->sample_index[next];
            zn->feasibility_left[o] = fminf(fmax, t->feasibility_left[i]);
            zn->feasibility_center[o] = fminf(fmax, t->feasibility_center[i]);
            zn->feasibility_right[o] = fminf(fmax, t->feasibility_right[i]);
            zn->distance_to_goal[o] = t->distance_to_goal[i];
        }
    }
    zn->num_goals = g0 + t->num_goals;
    return g0;
}

static inline void znavi_free(ZNavi *zn) {
    if (zn == NULL)
        return;
    void *ptrs[] = {zn->point_offset,       zn->px,           zn->py,          zn->polyline_is_lane,
                    zn->polyline_speed_limit, zn->segment_line, zn->line_polyline, zn->line_segment,
                    zn->line_num_points,    zn->line_sample_offset, zn->line_x0,  zn->line_y0,
                    zn->line_x1,            zn->line_y1,      zn->goal_x,      zn->goal_y,
                    zn->next_entity,        zn->next_point,   zn->feasibility_left, zn->feasibility_center,
                    zn->feasibility_right,  zn->distance_to_goal, zn->solve_next, zn->cell_offset,
                    zn->cell_candidate,     zn->goal_refs,    zn->goal_last_use};
    for (size_t k = 0; k < sizeof(ptrs) / sizeof(ptrs[0]); k++)
        free(ptrs[k]);
    if (zn->goal_sets != NULL)
        for (int g = 0; g < zn->num_goals; g++)
            znb_goalset_free(&zn->goal_sets[g]);
    free(zn->goal_sets);
    if (zn->graph != NULL) {
        znavi_graph_free(zn->graph);
        free(zn->graph);
        znavi_solve_scratch_free(&zn->scratch);
    }
    free(zn);
}

// Builds the routing graph so goals can be added with znavi_route_to (done by znavi_create; call it after
// znavi_create_from_tables / znavi_sidecar_read to add goals to precomputed tables). Returns 0, or -1 when the
// graph lines do not match the table lines (different map or build config).
static inline int znavi_enable_online(ZNavi *zn, const ZNaviMapInput *in) {
    if (zn->graph != NULL)
        return 0;
    ZNaviGraph *g = (ZNaviGraph *)znb_alloc(1, sizeof(ZNaviGraph));
    znavi_graph_build(g, in, &zn->bcfg, 1);
    int ok = g->num_lines == zn->num_lines && g->num_samples == zn->samples_per_goal;
    for (int l = 0; ok && l < zn->num_lines; l++)
        ok = g->line_polyline[l] == zn->line_polyline[l] && g->line_segment[l] == zn->line_segment[l] &&
             g->line_num_sub[l] == zn->line_num_points[l] - 1;
    if (!ok) {
        fprintf(stderr, "znavi: routing graph does not match the navigation tables\n");
        znavi_graph_free(g);
        free(g);
        return -1;
    }
    zn->graph = g;
    znavi_solve_scratch_init(&zn->scratch, g->num_samples);
    zn->solve_next = (int *)znb_alloc((size_t)g->num_samples, sizeof(int));
    // Recover the goal sets of loaded goals so znavi_route_to reuses them: a goal with a single sample at distance 0
    // is that sample's snapped goal (exact goal position from the graph); others keep n = 0 and are never matched.
    for (int k = 0; k < zn->num_goals; k++) {
        if (zn->goal_sets[k].n > 0)
            continue;
        const float *row = zn->distance_to_goal + (size_t)k * zn->samples_per_goal;
        int zeros = 0, member = -1;
        for (int s = 0; s < zn->samples_per_goal && zeros < 2; s++)
            if (row[s] == 0.0f) {
                zeros++;
                member = s;
            }
        if (zeros != 1)
            continue;
        ZnbGoalSet *set = &zn->goal_sets[k];
        set->members = (int *)znb_alloc(1, sizeof(int));
        set->members[0] = member;
        set->n = 1;
        zn->goal_x[k] = (float)g->c.cx[member];
        zn->goal_y[k] = (float)g->c.cy[member];
    }
    return 0;
}

// Map lines + routing graph + lookup grid, no goals yet: add them with znavi_route_to. `bcfg` / `rcfg` may be NULL
// (defaults). The map input is copied. Returns NULL on invalid input.
static inline ZNavi *znavi_create(const ZNaviMapInput *in, const ZNaviBuildConfig *bcfg,
                                  const ZNaviRuntimeConfig *rcfg) {
    ZNavi *zn = znavi_alloc_map(in, bcfg, rcfg);
    if (zn == NULL)
        return NULL;
    ZNaviGraph *g = (ZNaviGraph *)znb_alloc(1, sizeof(ZNaviGraph));
    znavi_graph_build(g, in, &zn->bcfg, 1);
    znavi_set_lines(zn, g->num_lines, g->line_polyline, g->line_segment, g->line_num_sub);
    zn->graph = g;
    znavi_solve_scratch_init(&zn->scratch, g->num_samples);
    zn->solve_next = (int *)znb_alloc((size_t)g->num_samples, sizeof(int));
    znavi_build_grid(zn);
    return zn;
}

// From precomputed builder tables (e.g. znavi_build output): no routing graph (see znavi_enable_online).
static inline ZNavi *znavi_create_from_tables(const ZNaviMapInput *in, const ZNaviBuildConfig *bcfg,
                                              const ZNaviRuntimeConfig *rcfg, const ZNaviTables *t) {
    ZNavi *zn = znavi_alloc_map(in, bcfg, rcfg);
    if (zn == NULL)
        return NULL;
    if (znavi_set_lines(zn, t->num_lines, t->line_polyline, t->line_segment, t->line_num_sub) != 0 ||
        znavi_append_tables(zn, t) < 0) {
        fprintf(stderr, "znavi: tables do not match the map or exceed max_goals\n");
        znavi_free(zn);
        return NULL;
    }
    znavi_build_grid(zn);
    return zn;
}

// Batch path (PufferDrive parity): builds goals for logged agents with znavi_build (specified + dead-end goals and
// goal assignment, see ZNaviBuildConfig) and writes each agent's goal index (or -1) to agent_goal_out
// [agents->num_agents]. No routing graph (see znavi_enable_online).
static inline ZNavi *znavi_create_batch(const ZNaviMapInput *in, const ZNaviAgentInput *agents,
                                        const ZNaviBuildConfig *bcfg, const ZNaviRuntimeConfig *rcfg,
                                        int *agent_goal_out) {
    ZNaviBuildConfig b = bcfg != NULL ? *bcfg : znavi_default_config();
    ZNaviRuntimeConfig r = rcfg != NULL ? *rcfg : znavi_default_runtime_config();
    if (r.max_goals < b.max_goals)
        r.max_goals = b.max_goals;
    ZNaviTables t;
    znavi_build(in, agents, &b, &t);
    ZNavi *zn = znavi_create_from_tables(in, &b, &r, &t);
    if (zn != NULL && agent_goal_out != NULL && agents != NULL)
        memcpy(agent_goal_out, t.agent_goal, (size_t)agents->num_agents * sizeof(int));
    znavi_tables_free(&t);
    return zn;
}

// ------------------------------------------------------------------------------------------------------------------
// Online goals
// ------------------------------------------------------------------------------------------------------------------

// Slot for a new goal: a free table row, else the least recently requested goal without references (its goal set
// is dropped), else a new row (growing the tables up to rcfg.max_goals). Memory thus follows the peak number of
// referenced goals, not the number of goals ever requested. -1 when every goal is referenced and the tables are full.
static inline int znavi_goal_slot(ZNavi *zn) {
    int g = zn->num_goals;
    if (g < zn->goal_capacity) {
        zn->num_goals = g + 1;
        return g;
    }
    int victim = -1;
    for (int k = 0; k < zn->num_goals; k++)
        if (zn->goal_refs[k] == 0 && (victim < 0 || zn->goal_last_use[k] < zn->goal_last_use[victim]))
            victim = k;
    if (victim >= 0) {
        znb_goalset_free(&zn->goal_sets[victim]);
        return victim;
    }
    if (g >= zn->rcfg.max_goals || znavi_reserve_goals(zn, ZNAVI_MIN(ZNAVI_MAX(4, 2 * g), zn->rcfg.max_goals)) != 0)
        return -1;
    zn->num_goals = g + 1;
    return g;
}

// Goal index routing to (goal_x, goal_y), with one reference taken (see the file comment): reuses an existing goal
// with the same lane goal set, else solves a new one (Dijkstra + distances + feasibilities over the whole map,
// O(samples log samples)). Returns -1 when there is no lane, no routing graph or every goal slot is referenced.
// Allocation-free once the tables have grown to their capacity (znavi_reserve_goals) except for the small goal set
// arrays. Not thread-safe (see the file comment).
static inline int znavi_route_to(ZNavi *zn, float goal_x, float goal_y) {
    if (zn->graph == NULL || zn->samples_per_goal == 0)
        return -1;
    ZnbGoalSet set;
    int primary;
    if (!znavi_graph_goal_set(zn->graph, goal_x, goal_y, &set, &primary))
        return -1;
    for (int g = 0; g < zn->num_goals; g++)
        if (zn->goal_sets[g].n > 0 && znb_cmp_goalset(&zn->goal_sets[g], &set) == 0) {
            znb_goalset_free(&set);
            zn->goal_refs[g]++;
            zn->goal_last_use[g] = ++zn->use_clock;
            return g;
        }
    int g = znavi_goal_slot(zn);
    if (g < 0) {
        znb_goalset_free(&set);
        return -1;
    }
    const int S = zn->samples_per_goal, nl = zn->num_lines;
    size_t base = (size_t)g * S;
    double bonus = znavi_feasibility_bonus(&zn->bcfg, &zn->rng);
    znavi_graph_solve_goal(zn->graph, &set, bonus, 0, &zn->scratch, zn->solve_next, zn->distance_to_goal + base,
                           zn->feasibility_left + base, zn->feasibility_center + base, zn->feasibility_right + base);
    float fmax = zn->rcfg.max_lane_feasibility;
    for (int s = 0; s < S; s++) {
        int next = zn->solve_next[s];
        zn->next_entity[base + s] = next < 0 ? -1 : g * nl + zn->graph->sample_line[next];
        zn->next_point[base + s] = next < 0 ? -1 : zn->graph->sample_index[next];
        zn->feasibility_left[base + s] = fminf(fmax, zn->feasibility_left[base + s]);
        zn->feasibility_center[base + s] = fminf(fmax, zn->feasibility_center[base + s]);
        zn->feasibility_right[base + s] = fminf(fmax, zn->feasibility_right[base + s]);
    }
    zn->goal_x[g] = (float)zn->graph->c.cx[primary];
    zn->goal_y[g] = (float)zn->graph->c.cy[primary];
    zn->goal_sets[g] = set;
    zn->goal_refs[g] = 1;
    zn->goal_last_use[g] = ++zn->use_clock;
    return g;
}

// Drops one reference taken by znavi_route_to (goal < 0 is ignored). The goal stays cached until recycled.
static inline void znavi_release_goal(ZNavi *zn, int goal) {
    if (goal >= 0 && goal < zn->num_goals && zn->goal_refs[goal] > 0)
        zn->goal_refs[goal]--;
}

// Drops all goals (tables keep their capacity); agents must be reset afterwards.
static inline void znavi_clear_goals(ZNavi *zn) {
    for (int g = 0; g < zn->num_goals; g++) {
        znb_goalset_free(&zn->goal_sets[g]);
        zn->goal_refs[g] = 0;
    }
    zn->num_goals = 0;
    zn->use_clock = 0;
    zn->rng = zn->bcfg.seed;
}

// ------------------------------------------------------------------------------------------------------------------
// Agent localization
// ------------------------------------------------------------------------------------------------------------------

// Starts following `goal` (-1: none). The mission goal (the requested, possibly off-lane goal position) is optional
// (NULL) and only used to append the route end to waypoints / the P controller's final leg.
static inline void znavi_agent_reset(const ZNavi *zn, ZNaviAgent *a, int goal, const float *mission_goal_xy, float x,
                                     float y) {
    memset(a, 0, sizeof(*a));
    a->goal = goal >= 0 && goal < zn->num_goals ? goal : -1;
    a->has_mission_goal = mission_goal_xy != NULL;
    if (mission_goal_xy != NULL) {
        a->mission_goal_x = mission_goal_xy[0];
        a->mission_goal_y = mission_goal_xy[1];
    }
    a->lane_polyline = a->lane_segment = a->last_lane_polyline = -1;
    a->navi_entity = a->navi_point = -1;
    a->proj_x = x;
    a->proj_y = y;
    a->distance_to_goal = a->prev_distance_to_goal = zn->unreachable_distance;
}

// Navi entity of lane segment (polyline, segment) for `goal`, -1 when none.
static inline int znavi_lane_entity(const ZNavi *zn, int polyline, int segment, int goal) {
    if (goal < 0 || goal >= zn->num_goals)
        return -1;
    int line = zn->segment_line[zn->point_offset[polyline] + segment];
    return line < 0 ? -1 : goal * zn->num_lines + line;
}

// Route point of the projection of (x, y) on lane segment (polyline, segment), -1 when none.
static inline int znavi_lane_point(const ZNavi *zn, float x, float y, int polyline, int segment, int goal,
                                   int *out_entity) {
    int entity = znavi_lane_entity(zn, polyline, segment, goal);
    if (entity < 0)
        return -1;
    int size = znavi_num_points(zn, entity) - 1;
    if (size <= 0)
        return -1;
    int o = zn->point_offset[polyline] + segment;
    float t = znavi_projection_scalar(x, y, zn->px[o], zn->py[o], zn->px[o + 1], zn->py[o + 1], 0);
    float scaled = t * size;
    int point = (scaled > -2.0e9f && scaled < 2.0e9f) ? (int)scaled : INT32_MIN;
    *out_entity = entity;
    return ZNAVI_CLAMP(point, 0, size - 1);
}

// Distance already driven past the start of route sample point - 1 when projecting (x, y) onto sub-segment `point`.
static inline float znavi_sample_progress(const ZNavi *zn, int entity, int point, float x, float y) {
    float xa, ya, xb, yb;
    znavi_point(zn, entity, point, &xa, &ya);
    znavi_point(zn, entity, point + 1, &xb, &yb);
    float s = znavi_projection_scalar(x, y, xa, ya, xb, yb, 1);
    float progress = s * hypotf(xb - xa, yb - ya);
    if (point > 0) {
        float xp, yp;
        znavi_point(zn, entity, point - 1, &xp, &yp);
        progress += hypotf(xa - xp, ya - yp);
    }
    return progress;
}

// Localizes (x, y, heading) on the lanes and the agent's route: the closest aligned lane, or among nearby lanes
// that reach the goal the one with the shortest remaining route. Fills lane / route / projection / speed limit /
// feasibility of `a`; returns the route distance to the goal (unreachable_distance when none).
static inline float znavi_localize(const ZNavi *zn, ZNaviAgent *a, float x, float y, float heading) {
    const ZNaviRuntimeConfig *r = &zn->rcfg;
    int goal = a->goal;
    float min_distance = r->max_lane_distance;
    float speed_limit = 0.0f;
    int lane_p = -1, lane_k = -1;
    float nearest_reachable = r->max_nearby_lane_distance;
    float best_route = zn->unreachable_distance;
    int best_p = -1, best_k = -1;

    int cell = znavi_grid_index(zn, x, y);
    int c0 = cell < 0 ? 0 : zn->cell_offset[cell], c1 = cell < 0 ? 0 : zn->cell_offset[cell + 1];
    // Two passes keep the result independent of candidate order like the reference (which stores the reachable
    // candidates and filters them by the final nearest reachable distance).
    for (int pass = 0; pass < 2; pass++) {
        for (int i = c0; i < c1; i++) {
            int p = zn->cell_candidate[2 * i], k = zn->cell_candidate[2 * i + 1];
            int o = zn->point_offset[p] + k;
            float sx = zn->px[o], sy = zn->py[o], ex = zn->px[o + 1], ey = zn->py[o + 1];
            float dist = znavi_point_segment_distance(x, y, sx, sy, ex, ey);
            float heading_diff = fabsf(atan2f(ey - sy, ex - sx) - heading);
            if (heading_diff > (float)M_PI)
                heading_diff = 2.0f * (float)M_PI - heading_diff;
            if (heading_diff > r->heading_tolerance)
                dist += r->heading_penalty;
            if (pass == 0 && dist < min_distance) {
                min_distance = dist;
                lane_p = p;
                lane_k = k;
                speed_limit = zn->polyline_speed_limit[p];
            }
            int entity;
            int point = dist < r->max_nearby_lane_distance ? znavi_lane_point(zn, x, y, p, k, goal, &entity) : -1;
            if (point < 0)
                continue;
            size_t sample = znavi_sample_base(zn, entity) + ZNAVI_MAX(point - 1, 0);
            float route = zn->distance_to_goal[sample];
            if (!znavi_reachable(zn, route))
                continue;
            if (pass == 0) {
                nearest_reachable = ZNAVI_MIN(nearest_reachable, dist);
                continue;
            }
            route -= znavi_sample_progress(zn, entity, point, x, y);
            if (dist - nearest_reachable <= r->lane_tie_distance && route < best_route) {
                best_route = route;
                best_p = p;
                best_k = k;
            }
        }
    }
    if (best_p >= 0) {
        lane_p = best_p;
        lane_k = best_k;
        speed_limit = zn->polyline_speed_limit[best_p];
    }

    a->navi_entity = a->navi_point = -1;
    a->proj_x = x;
    a->proj_y = y;
    if (lane_p >= 0) {
        int entity;
        int point = znavi_lane_point(zn, x, y, lane_p, lane_k, goal, &entity);
        if (point >= 0) {
            a->navi_entity = entity;
            a->navi_point = point;
            float xa, ya, xb, yb;
            znavi_point(zn, entity, point, &xa, &ya);
            znavi_point(zn, entity, point + 1, &xb, &yb);
            float s = znavi_projection_scalar(x, y, xa, ya, xb, yb, 1);
            a->proj_x = xa + s * (xb - xa);
            a->proj_y = ya + s * (yb - ya);
        }
    }
    float distance = zn->unreachable_distance;
    a->feasibility_m[0] = a->feasibility_m[1] = a->feasibility_m[2] = 0.0f;
    if (a->navi_entity != -1) {
        int idx = ZNAVI_MAX(a->navi_point - 1, 0);
        if (idx < znavi_num_points(zn, a->navi_entity) - 1) {
            size_t sample = znavi_sample_base(zn, a->navi_entity) + idx;
            a->feasibility_m[0] = zn->feasibility_left[sample];
            a->feasibility_m[1] = zn->feasibility_center[sample];
            a->feasibility_m[2] = zn->feasibility_right[sample];
            distance = zn->distance_to_goal[sample];
        }
    }
    a->lane_polyline = lane_p;
    a->lane_segment = lane_k;
    a->speed_limit = speed_limit;
    return distance;
}

// Per-step update after the agent moved. The lane / route / feasibility state follows the agent every step; the
// goal distance and off-route state keep their last value while no lane is within max_lane_distance.
static inline void znavi_agent_update(const ZNavi *zn, ZNaviAgent *a, float x, float y, float heading) {
    if (!isfinite(x) || !isfinite(y))
        return;
    float distance = znavi_localize(zn, a, x, y, heading);
    if (a->lane_polyline == -1)
        return;
    int previous_lane = a->last_lane_polyline;
    a->last_lane_polyline = a->lane_polyline;
    if (a->goal == -1)
        return;
    a->off_route = !znavi_reachable(zn, distance);
    if (a->off_route)
        a->off_route_sticky = 1;
    a->prev_distance_to_goal = previous_lane == -1 ? distance : a->distance_to_goal;
    a->distance_to_goal = distance;
}

// ------------------------------------------------------------------------------------------------------------------
// Route walking and waypoints
// ------------------------------------------------------------------------------------------------------------------

// Cursor over the route, one route sample per step.
typedef struct {
    int entity, point;
    float x, y, prev_x, prev_y;
    float edge_len, accum;
} ZNaviWalk;

static inline ZNaviWalk znavi_walk_init(int entity, int point, float start_x, float start_y) {
    ZNaviWalk w;
    memset(&w, 0, sizeof(w));
    w.entity = entity;
    w.point = point;
    w.x = w.prev_x = start_x;
    w.y = w.prev_y = start_y;
    return w;
}

static inline ZNaviWalk znavi_agent_walk(const ZNaviAgent *a) {
    return znavi_walk_init(a->navi_entity, a->navi_point, a->proj_x, a->proj_y);
}

static inline int znavi_walk_step(const ZNavi *zn, ZNaviWalk *w) {
    int total = zn->num_goals * zn->num_lines;
    if (w->entity < 0 || w->entity >= total || w->point < 0 || w->point >= znavi_num_points(zn, w->entity) - 1)
        return 0;
    size_t sample = znavi_sample_base(zn, w->entity) + w->point;
    int next_e = zn->next_entity[sample], next_p = zn->next_point[sample];
    if (next_e < 0 || next_e >= total)
        return 0;
    float nx, ny;
    znavi_point(zn, next_e, next_p, &nx, &ny);
    w->prev_x = w->x;
    w->prev_y = w->y;
    w->edge_len = sqrtf((nx - w->x) * (nx - w->x) + (ny - w->y) * (ny - w->y));
    w->accum += w->edge_len;
    w->x = nx;
    w->y = ny;
    w->entity = next_e;
    w->point = next_p;
    return 1;
}

static inline void znavi_walk_interpolate(const ZNaviWalk *w, float dist, float *out_x, float *out_y) {
    float t = (w->edge_len > 1e-6f) ? 1.0f - (w->accum - dist) / w->edge_len : 1.0f;
    *out_x = w->prev_x + t * (w->x - w->prev_x);
    *out_y = w->prev_y + t * (w->y - w->prev_y);
}

// The walk stopped at the route end (goal), not at a dead end / step limit.
static inline int znavi_walk_at_terminal(const ZNavi *zn, const ZNaviWalk *w) {
    if (w->entity < 0 || w->entity >= zn->num_goals * zn->num_lines || w->point < 0)
        return 0;
    int last = znavi_num_points(zn, w->entity) - 1;
    if (w->point >= last)
        return w->point == last;
    size_t sample = znavi_sample_base(zn, w->entity) + w->point;
    return zn->next_entity[sample] == -1 && znavi_reachable(zn, zn->distance_to_goal[sample]);
}

// Samples the route ahead of the walk at uniform arclength distance / n, n, 2n, ...; returns the number written.
static inline int znavi_sample_route(const ZNavi *zn, ZNaviWalk *w, int n, float distance, float *xs, float *ys) {
    float spacing = distance / (float)n;
    int count = 0;
    for (int step = 0; step < zn->rcfg.max_walk_steps && count < n && znavi_walk_step(zn, w); step++)
        while (count < n && w->accum >= (float)(count + 1) * spacing) {
            znavi_walk_interpolate(w, (float)(count + 1) * spacing, &xs[count], &ys[count]);
            count++;
        }
    return count;
}

static inline int znavi_can_append_mission_goal(const ZNavi *zn, const ZNaviAgent *a, const ZNaviWalk *w,
                                                float distance) {
    return a->goal >= 0 && a->has_mission_goal && a->lane_polyline >= 0 && !a->off_route && w->accum <= distance &&
           znavi_walk_at_terminal(zn, w);
}

// World-frame route waypoints at uniform arclength (distance / n apart) ahead of the agent; returns the number
// written (fewer near the route end / when not on the route). With include_mission_goal, the last one is replaced
// by the mission goal once the route end is within `distance`.
static inline int znavi_waypoints(const ZNavi *zn, const ZNaviAgent *a, int n, float distance, float *xs, float *ys,
                                  int include_mission_goal) {
    if (zn == NULL || n <= 0)
        return 0;
    ZNaviWalk w = znavi_agent_walk(a);
    int count = znavi_sample_route(zn, &w, n, distance, xs, ys);
    if (include_mission_goal && znavi_can_append_mission_goal(zn, a, &w, distance)) {
        float spacing = distance / (float)n;
        int slot = count;
        if (count == n || (count > 0 && fabsf(w.accum - count * spacing) <= 1e-4f))
            slot = count - 1; // replace a sample at the terminal instead of emitting two endpoints
        xs[slot] = a->mission_goal_x;
        ys[slot] = a->mission_goal_y;
        count = slot + 1;
    }
    return count;
}

// Lane feasibilities as time at the lane speed limit, divided by max_time_s and clamped to [0, 1] (0 when off lane).
static inline void znavi_feasibility_time(const ZNaviAgent *a, float max_time_s, float out[3]) {
    for (int k = 0; k < 3; k++) {
        out[k] = 0.0f;
        if (a->speed_limit > 0.0f)
            out[k] = ZNAVI_CLAMP(a->feasibility_m[k] / a->speed_limit / max_time_s, 0.0f, 1.0f);
    }
}

#endif // ZNAVI_RUNTIME_H
