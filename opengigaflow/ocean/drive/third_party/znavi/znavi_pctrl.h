// znavi P controller: proportional route tracking on top of the znavi runtime (formerly PufferDrive's navi PID).
//
// Each step: sample the route ahead of the agent, pick a desired speed (lane speed limit, stopping distance to the
// route end, upcoming speed limits, curvature), follow a lead vehicle on the route (gap + relative speed), and steer
// along the route (route curvature + lateral offset / heading feedback). The output is physical (acceleration m/s^2,
// steering angle rad, path curvature 1/m); mapping to a simulator's action space is left to the simulator (see
// docs/INTEGRATION.md).

#ifndef ZNAVI_PCTRL_H
#define ZNAVI_PCTRL_H

#include "znavi_runtime.h"

#define ZNAVI_PCTRL_MAX_ROUTE_POINTS 64

// How a steering angle turns into path curvature, used to invert the curvature command.
enum {
    ZNAVI_PCTRL_STEER_BICYCLE = 0,     // rear-axle kinematic bicycle: curvature = tan(steer) / wheelbase
    ZNAVI_PCTRL_STEER_CENTER_SLIP = 1, // centre-referenced bicycle with slip beta = atan(0.5 tan(steer)) approximated
                                       // as tanh: curvature = cos(beta) tan(steer) / length (PufferDrive CLASSIC)
};

enum {
    ZNAVI_PCTRL_DIAG_LATERAL_OFFSET, // signed distance to the route reference point (m), before clipping
    ZNAVI_PCTRL_DIAG_HEADING_ERROR,  // route heading - heading (rad)
    ZNAVI_PCTRL_DIAG_SPEED_ERROR,    // desired speed - signed speed (m/s)
    ZNAVI_PCTRL_DIAG_DESIRED_SPEED,  // m/s
    ZNAVI_PCTRL_DIAG_GAP_ERROR,      // bumper gap - desired gap to the lead (m), NaN without a lead
    ZNAVI_PCTRL_DIAG_LEAD_SPEED_GAP, // lead speed - speed (m/s), NaN without a lead
    ZNAVI_PCTRL_NUM_DIAGNOSTICS
};

typedef struct {
    // Gains
    float speed_gain;          // 1/s, acceleration per m/s of speed error
    float gap_position_gain;   // 1/s^2, acceleration per m of gap error to the lead
    float gap_velocity_gain;   // 1/s, acceleration per m/s of lead relative speed
    float lateral_offset_gain; // 1/m^2, curvature per m of lateral offset
    float heading_gain;        // 1/m, curvature per rad of heading error
    // Speed target
    float speed_limit_fraction;     // fraction of the lane speed limit to drive at
    float default_speed;            // m/s when the lane has no speed limit
    float speed_lookahead_distance; // m, upcoming speed limits and curvature looked at
    float max_speed;                // m/s
    float max_lateral_acceleration; // m/s^2, curvature speed limit and steering feedback limit
    // Limits
    float accel_min, accel_max; // m/s^2
    float steering_limit;       // rad
    float steering_tau;         // s, first-order steering filter time constant
    float max_route_curvature;  // 1/m, feed-forward curvature clip
    float max_lateral_offset;   // m, lateral offset clip
    // Route and lead
    int route_points;          // <= ZNAVI_PCTRL_MAX_ROUTE_POINTS
    float route_spacing;       // m
    float lead_lateral_cutoff; // m, others within this of the route / ego axis are leads
    float min_gap;             // m, desired bumper gap = max(speed * 1 s, lead speed * 1 s, min_gap)
    float lead_brake_decel;    // m/s^2, 0: off (PufferDrive behaviour). Else brake at the constant deceleration
                               // that reaches the lead's speed min_gap behind it once that deceleration exceeds
                               // this value: covers closing speeds the gap P law reacts to too late.
    int follow_mission_goal;   // drive the final leg from the route end to the agent's mission goal
    int stop_at_route_end;     // 1: brake to stop at the route end (final goal); 0: pass through (waypoint goal)
    int steering_model;        // ZNAVI_PCTRL_STEER_*
    int tangent_heading;       // 0: heading reference = chord to the next route point (PufferDrive), which leads
                               // the lane tangent in bends and settles ~heading_gain * curvature * route_spacing /
                               // (2 * lateral_offset_gain) inside them; 1: lane tangent at the projection
} ZNaviPCtrlConfig;

static inline ZNaviPCtrlConfig znavi_pctrl_default_config(void) {
    ZNaviPCtrlConfig c;
    c.speed_gain = 1.0f;
    c.gap_position_gain = 1.0f;
    c.gap_velocity_gain = 1.0f;
    c.lateral_offset_gain = 0.01f;
    c.heading_gain = 0.25f;
    c.speed_limit_fraction = 1.0f;
    c.default_speed = 9.0f;
    c.speed_lookahead_distance = 20.0f;
    c.max_speed = 100.0f;
    c.max_lateral_acceleration = 2.0f;
    c.accel_min = -4.0f;
    c.accel_max = 4.0f;
    c.steering_limit = 0.55f;
    c.steering_tau = 0.02f;
    c.max_route_curvature = 0.5f;
    c.max_lateral_offset = 5.0f;
    c.route_points = 40;
    c.route_spacing = 2.0f;
    c.lead_lateral_cutoff = 3.5f;
    c.min_gap = 5.0f;
    c.lead_brake_decel = 0.0f;
    c.follow_mission_goal = 0;
    c.stop_at_route_end = 1;
    c.steering_model = ZNAVI_PCTRL_STEER_BICYCLE;
    c.tangent_heading = 0;
    return c;
}

// Returns NULL when valid, else a description of the first invalid field.
static inline const char *znavi_pctrl_validate_config(const ZNaviPCtrlConfig *c) {
    if (!(c->speed_gain >= 0 && c->gap_position_gain >= 0 && c->gap_velocity_gain >= 0 &&
          c->lateral_offset_gain >= 0 && c->heading_gain >= 0))
        return "gains must be >= 0";
    if (!(c->speed_limit_fraction >= 0 && c->speed_limit_fraction <= 1))
        return "speed_limit_fraction must be in [0, 1]";
    if (!(c->default_speed > 0 && c->max_speed > 0 && c->max_lateral_acceleration > 0))
        return "default_speed, max_speed and max_lateral_acceleration must be > 0";
    if (!(c->speed_lookahead_distance >= 0 &&
          c->speed_lookahead_distance <= c->route_points * c->route_spacing))
        return "speed_lookahead_distance must be in [0, route_points * route_spacing]";
    if (!(c->accel_min < 0 && c->accel_max > 0))
        return "accel_min must be < 0 < accel_max";
    if (!(c->steering_limit > 0 && c->steering_tau >= 0 && c->max_route_curvature > 0 && c->max_lateral_offset > 0))
        return "steering_limit, max_route_curvature, max_lateral_offset must be > 0, steering_tau >= 0";
    if (c->route_points < 2 || c->route_points > ZNAVI_PCTRL_MAX_ROUTE_POINTS || !(c->route_spacing > 0))
        return "route_points must be in [2, ZNAVI_PCTRL_MAX_ROUTE_POINTS], route_spacing > 0";
    if (!(c->lead_lateral_cutoff > 0 && c->min_gap >= 0 && c->lead_brake_decel >= 0))
        return "lead_lateral_cutoff must be > 0, min_gap >= 0, lead_brake_decel >= 0";
    if (c->steering_model != ZNAVI_PCTRL_STEER_BICYCLE && c->steering_model != ZNAVI_PCTRL_STEER_CENTER_SLIP)
        return "unknown steering_model";
    if (c->tangent_heading != 0 && c->tangent_heading != 1)
        return "tangent_heading must be 0 or 1";
    return NULL;
}

// Per-agent controller memory; zero it (znavi_pctrl_reset) when the agent or its goal is reset.
typedef struct {
    float steering;        // last steering command (filter state)
    int on_goal_segment;   // tracking the final leg from route end to the mission goal
    float terminal_x, terminal_y;
} ZNaviPCtrlState;

static inline void znavi_pctrl_reset(ZNaviPCtrlState *s) { memset(s, 0, sizeof(*s)); }

typedef struct {
    float x, y, z, heading;
    float speed; // signed, along the heading (m/s)
    float length, height, wheelbase;
} ZNaviPCtrlVehicle;

// Another road user, for lead detection.
typedef struct {
    float x, y, z, heading;
    float vx, vy; // world-frame velocity (m/s)
    float length, height;
    int valid; // 0: ignored
} ZNaviPCtrlOther;

typedef struct {
    int found;
    float distance; // m, centre to centre along the route / ego axis
    float speed;    // m/s along the route / ego axis
    float length;   // m
} ZNaviPCtrlLead;

typedef struct {
    float x[ZNAVI_PCTRL_MAX_ROUTE_POINTS + 3];
    float y[ZNAVI_PCTRL_MAX_ROUTE_POINTS + 3];
    float remaining; // m to the route end, -1: route continues beyond the sampled points
    int count;
} ZNaviPCtrlRoute;

typedef struct {
    float accel;         // m/s^2, never commands reverse motion
    float steering;      // rad, front-wheel angle of a kinematic bicycle (filtered)
    float curvature;     // 1/m, path curvature command (before the steering filter)
    float desired_speed; // m/s
    ZNaviPCtrlLead lead;
    float diag[ZNAVI_PCTRL_NUM_DIAGNOSTICS];
} ZNaviPCtrlCommand;

static inline float znavi_pctrl_clip(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static inline float znavi_pctrl_wrap(float a) {
    while (a > (float)M_PI)
        a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI)
        a += 2.0f * (float)M_PI;
    return a;
}

static inline ZNaviPCtrlRoute znavi_pctrl_goal_segment(const ZNaviAgent *nav, const ZNaviPCtrlState *s, float x,
                                                       float y) {
    float dx = nav->mission_goal_x - s->terminal_x, dy = nav->mission_goal_y - s->terminal_y;
    float length = hypotf(dx, dy);
    float progress = znavi_pctrl_clip(((x - s->terminal_x) * dx + (y - s->terminal_y) * dy) / length, 0.0f, length);
    ZNaviPCtrlRoute r;
    memset(&r, 0, sizeof(r));
    r.remaining = length - progress;
    r.count = 1;
    r.x[0] = s->terminal_x + progress * (dx / length);
    r.y[0] = s->terminal_y + progress * (dy / length);
    if (r.remaining > 1e-4f) {
        r.x[1] = nav->mission_goal_x;
        r.y[1] = nav->mission_goal_y;
        r.count++;
    }
    return r;
}

// Route ahead of the agent: its projection, then route_points samples route_spacing apart (plus the route end and
// mission goal with follow_mission_goal). count 0 when the agent has no goal, no lane or is off route. May latch
// the final-leg mode in `s`.
static inline ZNaviPCtrlRoute znavi_pctrl_route(const ZNavi *zn, const ZNaviAgent *nav, const ZNaviPCtrlConfig *cfg,
                                                ZNaviPCtrlState *s, const ZNaviPCtrlVehicle *v, float dt) {
    ZNaviPCtrlRoute r;
    memset(&r, 0, sizeof(r));
    r.remaining = -1.0f;
    if (nav->goal < 0)
        return r;
    if (cfg->follow_mission_goal && s->on_goal_segment)
        return znavi_pctrl_goal_segment(nav, s, v->x, v->y);
    if (nav->lane_polyline < 0 || nav->off_route || nav->navi_entity < 0)
        return r;
    const float route_distance = cfg->route_points * cfg->route_spacing;
    r.x[0] = nav->proj_x;
    r.y[0] = nav->proj_y;
    ZNaviWalk walk = znavi_agent_walk(nav);
    int count = znavi_sample_route(zn, &walk, cfg->route_points, route_distance, r.x + 1, r.y + 1);
    if (cfg->follow_mission_goal && znavi_can_append_mission_goal(zn, nav, &walk, route_distance)) {
        float tx, ty;
        znavi_point(zn, walk.entity, walk.point, &tx, &ty);
        float extension = hypotf(nav->mission_goal_x - tx, nav->mission_goal_y - ty);
        float speed = fmaxf(0.0f, v->speed);
        float step_distance = (speed + 0.5f * cfg->accel_max * dt) * dt;
        if (extension > 1e-4f && walk.accum <= fmaxf(step_distance, 1e-4f)) {
            // Keep tracking the final leg after leaving the lane graph.
            s->on_goal_segment = 1;
            s->terminal_x = tx;
            s->terminal_y = ty;
            if (walk.accum <= 1e-4f)
                return znavi_pctrl_goal_segment(nav, s, v->x, v->y);
        }
        if (walk.accum - count * cfg->route_spacing > 1e-4f) {
            r.x[++count] = tx;
            r.y[count] = ty;
        }
        if (extension > 1e-4f) {
            r.x[++count] = nav->mission_goal_x;
            r.y[count] = nav->mission_goal_y;
        }
        r.remaining = walk.accum + extension;
    }
    r.count = count + 1;
    return r;
}

// Updates `lead` with `o` if it is ahead on the ego axis or on the route (closer than the current lead).
static inline void znavi_pctrl_consider_lead(const ZNaviPCtrlVehicle *ego, const ZNaviPCtrlOther *o,
                                             const ZNaviPCtrlRoute *route, float cutoff, ZNaviPCtrlLead *lead) {
    if (!o->valid || fabsf(o->z - ego->z) > 0.5f * (ego->height + o->height) + 1.0f)
        return;
    float hx = cosf(ego->heading), hy = sinf(ego->heading);
    float ohx = cosf(o->heading), ohy = sinf(o->heading);
    float dx = o->x - ego->x, dy = o->y - ego->y;
    float longitudinal = dx * hx + dy * hy;
    float lateral = -dx * hy + dy * hx;
    if (longitudinal > 0.0f && fabsf(lateral) < cutoff && ohx * hx + ohy * hy > 0.0f &&
        longitudinal < lead->distance) {
        lead->found = 1;
        lead->distance = longitudinal;
        lead->speed = o->vx * hx + o->vy * hy;
        lead->length = o->length;
    }
    float accumulated = 0.0f, prev_x = hx, prev_y = hy;
    for (int i = 1; i < route->count; i++) {
        float ex = route->x[i] - route->x[i - 1], ey = route->y[i] - route->y[i - 1];
        float length = sqrtf(ex * ex + ey * ey);
        if (length < 1e-4f)
            continue;
        float dir_x = ex / length, dir_y = ey / length;
        if (dir_x * prev_x + dir_y * prev_y < 0.5f || accumulated >= lead->distance)
            break;
        prev_x = dir_x;
        prev_y = dir_y;
        float ox = o->x - route->x[i - 1], oy = o->y - route->y[i - 1];
        float t = (ox * ex + oy * ey) / (length * length);
        float ct = znavi_pctrl_clip(t, 0.0f, 1.0f);
        float rx = ox - ct * ex, ry = oy - ct * ey;
        float distance = accumulated + ct * length;
        if ((i != 1 || t >= 0.0f) && rx * rx + ry * ry < cutoff * cutoff && ohx * dir_x + ohy * dir_y > 0.0f &&
            distance < lead->distance) {
            lead->found = 1;
            lead->distance = distance;
            lead->speed = o->vx * dir_x + o->vy * dir_y;
            lead->length = o->length;
        }
        accumulated += length;
    }
}

// Closest lead among `others` (skip_index: the ego's own index in `others`, or -1).
static inline ZNaviPCtrlLead znavi_pctrl_find_lead(const ZNaviPCtrlVehicle *ego, const ZNaviPCtrlRoute *route,
                                                   const ZNaviPCtrlOther *others, int num_others, int skip_index,
                                                   float cutoff) {
    ZNaviPCtrlLead lead;
    memset(&lead, 0, sizeof(lead));
    lead.distance = INFINITY;
    for (int i = 0; i < num_others; i++)
        if (i != skip_index)
            znavi_pctrl_consider_lead(ego, &others[i], route, cutoff, &lead);
    return lead;
}

// Signed curvature of the route at point i (from points i-1, i, i+2).
static inline float znavi_pctrl_curvature(const ZNaviPCtrlRoute *r, int i) {
    if (i + 2 >= r->count)
        return 0.0f;
    float ax = r->x[i] - r->x[i - 1], ay = r->y[i] - r->y[i - 1];
    float bx = r->x[i + 2] - r->x[i], by = r->y[i + 2] - r->y[i];
    float cx = ax + bx, cy = ay + by;
    float denominator = hypotf(ax, ay) * hypotf(bx, by) * hypotf(cx, cy);
    return denominator > 1e-4f ? 2.0f * (ax * by - ay * bx) / denominator : 0.0f;
}

// Lowest upcoming lane speed limit (times speed_limit_fraction) within `distance` along the route.
static inline float znavi_pctrl_preview_speed(const ZNavi *zn, const ZNaviAgent *nav, float distance, float fraction,
                                              float target) {
    if (distance <= 0.0f || nav->navi_entity < 0)
        return target;
    ZNaviWalk walk = znavi_agent_walk(nav);
    for (int step = 0; step < zn->rcfg.max_walk_steps; step++) {
        int previous_line = walk.entity % zn->num_lines;
        if (!znavi_walk_step(zn, &walk) || walk.accum > distance)
            break;
        int road = zn->line_polyline[walk.entity % zn->num_lines];
        if (road == zn->line_polyline[previous_line])
            continue;
        float limit = zn->polyline_speed_limit[road];
        if (limit > 0.0f && isfinite(limit))
            target = fminf(target, limit * fraction);
    }
    return target;
}

// Steering angle that produces path `curvature` under `model` (wheelbase for BICYCLE, length for CENTER_SLIP).
static inline float znavi_pctrl_steering_for_curvature(float curvature, int model, float wheelbase, float length) {
    if (model != ZNAVI_PCTRL_STEER_CENTER_SLIP)
        return atanf(curvature * wheelbase);
    float target = curvature * length, u = target;
    for (int i = 0; i < 4; i++) // fixed-point inversion of u * cos(tanh(u / 2)) = target
        u = target / cosf(tanhf(0.5f * u));
    return atanf(u);
}

// First-order steering filter step towards `target`.
static inline float znavi_pctrl_filter_steering(float previous, float target, float dt, float tau) {
    return previous + dt / (tau + dt) * (target - previous);
}

// One control step. `nav` must be updated (znavi_agent_update) for the vehicle's current pose. Lead: pass `lead`
// (precomputed by the caller, found = 0 for none) or NULL to search `others` (may be NULL) along the route.
// The steering filter starts from state->steering; overwrite it with the measured steering angle first if the
// simulator's steering does not follow the command exactly.
static inline ZNaviPCtrlCommand znavi_pctrl_step(const ZNavi *zn, const ZNaviAgent *nav, const ZNaviPCtrlConfig *cfg,
                                                 ZNaviPCtrlState *state, const ZNaviPCtrlVehicle *v,
                                                 const ZNaviPCtrlLead *lead, const ZNaviPCtrlOther *others,
                                                 int num_others, int skip_index, float dt) {
    ZNaviPCtrlCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    for (int i = 0; i < ZNAVI_PCTRL_NUM_DIAGNOSTICS; i++)
        cmd.diag[i] = NAN;
    ZNaviPCtrlRoute route = znavi_pctrl_route(zn, nav, cfg, state, v, dt);
    float speed = fmaxf(0.0f, v->speed);
    float desired = cfg->default_speed;
    if (nav->speed_limit > 0.0f && isfinite(nav->speed_limit))
        desired = nav->speed_limit * cfg->speed_limit_fraction;
    desired = fminf(desired, cfg->max_speed);
    if (route.count < 2) {
        desired = 0.0f;
    } else {
        if (cfg->stop_at_route_end && (route.remaining >= 0.0f || route.count <= cfg->route_points)) {
            float remaining = route.remaining >= 0.0f ? route.remaining : (route.count - 1) * cfg->route_spacing;
            desired = fminf(desired, sqrtf(2.0f * (-cfg->accel_min) * remaining));
        }
        if (!state->on_goal_segment)
            desired = znavi_pctrl_preview_speed(zn, nav, cfg->speed_lookahead_distance, cfg->speed_limit_fraction,
                                                desired);
    }
    float route_curvature = znavi_pctrl_curvature(&route, 1);
    float curvature_magnitude = fabsf(route_curvature);
    for (int i = 2; i + 2 < route.count && i * cfg->route_spacing <= cfg->speed_lookahead_distance; i++)
        curvature_magnitude = fmaxf(curvature_magnitude, fabsf(znavi_pctrl_curvature(&route, i)));
    if (curvature_magnitude > 1e-5f)
        desired = fminf(desired, sqrtf(cfg->max_lateral_acceleration / curvature_magnitude));

    if (lead != NULL)
        cmd.lead = *lead;
    else
        cmd.lead = znavi_pctrl_find_lead(v, &route, others, others != NULL ? num_others : 0, skip_index,
                                         cfg->lead_lateral_cutoff);
    float accel = cfg->speed_gain * (desired - v->speed);
    cmd.diag[ZNAVI_PCTRL_DIAG_SPEED_ERROR] = desired - v->speed;
    cmd.diag[ZNAVI_PCTRL_DIAG_DESIRED_SPEED] = desired;
    if (cmd.lead.found) {
        float desired_gap = fmaxf(fmaxf(speed, cmd.lead.speed), cfg->min_gap);
        float gap = cmd.lead.distance - 0.5f * (v->length + cmd.lead.length);
        cmd.diag[ZNAVI_PCTRL_DIAG_GAP_ERROR] = gap - desired_gap;
        cmd.diag[ZNAVI_PCTRL_DIAG_LEAD_SPEED_GAP] = cmd.lead.speed - speed;
        float gap_accel =
            cfg->gap_position_gain * (gap - desired_gap) + cfg->gap_velocity_gain * (cmd.lead.speed - speed);
        accel = fminf(accel, gap_accel);
        float lead_speed = fmaxf(cmd.lead.speed, 0.0f);
        if (cfg->lead_brake_decel > 0.0f && speed > lead_speed) {
            float room = gap - cfg->min_gap;
            float needed = room > 0.0f ? (speed * speed - lead_speed * lead_speed) / (2.0f * room) : -cfg->accel_min;
            if (needed >= cfg->lead_brake_decel)
                accel = fminf(accel, -needed);
        }
    }
    accel = znavi_pctrl_clip(accel, cfg->accel_min, cfg->accel_max);
    // Never command reverse motion: brake to a stop, and recover forward if already rolling backwards.
    float next_speed = znavi_pctrl_clip(v->speed + accel * dt, 0.0f, cfg->max_speed);
    cmd.accel = znavi_pctrl_clip((next_speed - v->speed) / dt, cfg->accel_min, cfg->accel_max);
    cmd.desired_speed = desired;

    float steering = 0.0f;
    if (route.count >= 2 && v->wheelbase > 0.0f) {
        float route_heading = atan2f(route.y[1] - route.y[0], route.x[1] - route.x[0]);
        if (cfg->tangent_heading) // the chord of an arc leads its start tangent by half the turned angle
            route_heading -= 0.5f * route_curvature * hypotf(route.x[1] - route.x[0], route.y[1] - route.y[0]);
        float offset =
            -sinf(route_heading) * (route.x[0] - v->x) + cosf(route_heading) * (route.y[0] - v->y);
        float heading_error = znavi_pctrl_wrap(route_heading - v->heading);
        cmd.diag[ZNAVI_PCTRL_DIAG_LATERAL_OFFSET] = offset;
        cmd.diag[ZNAVI_PCTRL_DIAG_HEADING_ERROR] = heading_error;
        float feedback = cfg->lateral_offset_gain *
                             znavi_pctrl_clip(offset, -cfg->max_lateral_offset, cfg->max_lateral_offset) +
                         cfg->heading_gain * heading_error;
        float feedback_limit = cfg->max_lateral_acceleration / fmaxf(speed * speed, 4.0f);
        cmd.curvature = znavi_pctrl_clip(route_curvature, -cfg->max_route_curvature, cfg->max_route_curvature) +
                        znavi_pctrl_clip(feedback, -feedback_limit, feedback_limit);
        float target =
            znavi_pctrl_steering_for_curvature(cmd.curvature, cfg->steering_model, v->wheelbase, v->length);
        steering = znavi_pctrl_filter_steering(state->steering, target, dt, cfg->steering_tau);
    }
    cmd.steering = znavi_pctrl_clip(steering, -cfg->steering_limit, cfg->steering_limit);
    state->steering = cmd.steering;
    return cmd;
}

#endif // ZNAVI_PCTRL_H
