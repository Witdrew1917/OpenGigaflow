// Lane-level navigation (znavi, vendored in third_party/znavi): routes to each agent's current goal, the optional
// navigation observations (route waypoints + lane feasibilities) and the P controller (CONTROLLER_PCTRL).
//
// One ZNavi per map, built at init from the road elements (or loaded from a valid <map>.znavi sidecar) and shared
// with the map geometry (SharedMapData) like the grid. Goals are routed online (znavi_route_to) whenever an agent's
// current goal changes; compute_observations keeps every active agent's route state up to date.

#ifndef OGF_NAVIGATION_H
#define OGF_NAVIGATION_H

#define NAVIGATION_ROAD_TYPE_COUNT (MISC_SPEED_BUMP + 1)
#define NAVIGATION_WAYPOINT_FEATURES 2    // ego-frame x, y
#define NAVIGATION_FEASIBILITY_FEATURES 3 // left / current / right lane, time at the lane speed limit
#define NAVIGATION_MAX_OBS_WAYPOINTS 32
#define PCTRL_MIN_REWARD_COEF 1e-3f // guards the jerk-action inversion against a zero throttle / steer coef

static void apply_jerk_actions(Drive *env, int agent_idx, const float *jerk_action);

// Road type -> znavi role: drivable-ish lane centres are graph nodes, lines separate lanes (broken ones may be
// crossed by lane changes), edges bound the road. Bike lanes, crosswalks and speed bumps are ignored.
static void navigation_type_tables(ZNaviRole *role, unsigned char *crossable) {
    for (int type = 0; type < NAVIGATION_ROAD_TYPE_COUNT; type++) {
        role[type] = ZNB_ROLE_IGNORE;
        crossable[type] = 0;
        if (is_road_lane(type) && type != LANE_BIKE_LANE) {
            role[type] = ZNB_ROLE_LANE;
        } else if (type >= ROAD_LINE_UNKNOWN && type <= ROAD_LINE_PASSING_DOUBLE_YELLOW) {
            role[type] = ZNB_ROLE_MARKER;
        } else if (is_road_edge(type)) {
            role[type] = ZNB_ROLE_EDGE;
        }
    }
    crossable[ROAD_LINE_BROKEN_SINGLE_WHITE] = 1;
    crossable[ROAD_LINE_BROKEN_SINGLE_YELLOW] = 1;
    crossable[ROAD_LINE_BROKEN_DOUBLE_YELLOW] = 1;
    crossable[ROAD_LINE_PASSING_DOUBLE_YELLOW] = 1;
}

// Road elements flattened into the znavi map input (CSR polylines); the arrays live until navigation_input_free.
typedef struct {
    ZNaviMapInput in;
    int *point_offset;
    float *x;
    float *y;
    int *type;
    float *speed_limit;
    ZNaviRole role[NAVIGATION_ROAD_TYPE_COUNT];
    unsigned char crossable[NAVIGATION_ROAD_TYPE_COUNT];
} NavigationInput;

static void navigation_input_free(NavigationInput *input) {
    free(input->point_offset);
    free(input->x);
    free(input->y);
    free(input->type);
    free(input->speed_limit);
}

static int navigation_input_init(NavigationInput *input, const RoadMapElement *roads, int num_roads) {
    memset(input, 0, sizeof(*input));
    int num_points = 0;
    for (int i = 0; i < num_roads; i++) {
        num_points += roads[i].segment_size;
    }
    input->point_offset = (int *) malloc((num_roads + 1) * sizeof(int));
    input->x = (float *) malloc((num_points > 0 ? num_points : 1) * sizeof(float));
    input->y = (float *) malloc((num_points > 0 ? num_points : 1) * sizeof(float));
    input->type = (int *) malloc((num_roads > 0 ? num_roads : 1) * sizeof(int));
    input->speed_limit = (float *) malloc((num_roads > 0 ? num_roads : 1) * sizeof(float));
    if (input->point_offset == NULL || input->x == NULL || input->y == NULL || input->type == NULL
        || input->speed_limit == NULL) {
        navigation_input_free(input);
        return -1;
    }
    int offset = 0;
    for (int i = 0; i < num_roads; i++) {
        input->point_offset[i] = offset;
        memcpy(&input->x[offset], roads[i].x, roads[i].segment_size * sizeof(float));
        memcpy(&input->y[offset], roads[i].y, roads[i].segment_size * sizeof(float));
        offset += roads[i].segment_size;
        input->type[i] = roads[i].type;
        input->speed_limit[i] = is_road_lane(roads[i].type) ? roads[i].speed_limit : 0.0f;
    }
    input->point_offset[num_roads] = offset;
    navigation_type_tables(input->role, input->crossable);
    input->in.num_polylines = num_roads;
    input->in.point_offset = input->point_offset;
    input->in.x = input->x;
    input->in.y = input->y;
    input->in.type = input->type;
    input->in.speed_limit = input->speed_limit;
    input->in.num_types = NAVIGATION_ROAD_TYPE_COUNT;
    input->in.type_role = input->role;
    input->in.type_crossable = input->crossable;
    return 0;
}

// Fixed feasibility bonus: online goals draw it from one stream shared by every env on the map, so a random bonus
// would make an agent's route depend on the order in which the envs request goals.
static ZNaviBuildConfig navigation_build_config(const Drive *env) {
    ZNaviBuildConfig build = znavi_default_config();
    build.feasibility_bonus_min = env->navigation_feasibility_bonus_m;
    build.feasibility_bonus_max = env->navigation_feasibility_bonus_m;
    build.default_speed_limit = UNKNOWN_LANE_SPEED_LIMIT_MPS;
    return build;
}

static ZNaviRuntimeConfig navigation_runtime_config(const Drive *env) {
    ZNaviRuntimeConfig runtime = znavi_default_runtime_config();
    runtime.max_goals = env->navigation_max_goals;
    return runtime;
}

// <map>.znavi when it exists and matches the map binary, else NULL (a stale sidecar is reported, not fatal).
static ZNavi *navigation_load_sidecar(const Drive *env, const NavigationInput *input) {
    char *path = znavi_sidecar_path(env->map_name);
    if (path == NULL) {
        return NULL;
    }
    struct stat sidecar_stat;
    ZNavi *navigation = NULL;
    uint32_t map_crc = 0;
    uint64_t map_size = 0;
    if (stat(path, &sidecar_stat) == 0 && znavi_file_crc32(env->map_name, &map_crc, &map_size) == 0) {
        ZNaviBuildConfig build = navigation_build_config(env);
        ZNaviRuntimeConfig runtime = navigation_runtime_config(env);
        const char *error = NULL;
        navigation = znavi_sidecar_read(path, &input->in, &build, &runtime, map_crc, map_size, -1, NULL, &error);
        if (navigation == NULL) {
            fprintf(stderr, "[WARNING] -> Ignoring navigation sidecar %s (%s), routing online\n", path, error);
        } else if (znavi_enable_online(navigation, &input->in) != 0) {
            fprintf(stderr, "[WARNING] -> Navigation sidecar %s does not match the map, routing online\n", path);
            znavi_free(navigation);
            navigation = NULL;
        }
    }
    free(path);
    return navigation;
}

// Navigation of the env's map (env->road_elements), NULL on failure (reason on stderr).
static ZNavi *navigation_build(const Drive *env, const RoadMapElement *roads, int num_roads) {
    NavigationInput input;
    if (navigation_input_init(&input, roads, num_roads) != 0) {
        fprintf(stderr, "[ERROR] -> Out of memory building the navigation of map %s\n", env->map_name);
        return NULL;
    }
    ZNavi *navigation = env->navigation_use_sidecar ? navigation_load_sidecar(env, &input) : NULL;
    if (navigation == NULL) {
        ZNaviBuildConfig build = navigation_build_config(env);
        ZNaviRuntimeConfig runtime = navigation_runtime_config(env);
        navigation = znavi_create(&input.in, &build, &runtime);
    }
    navigation_input_free(&input);
    if (navigation == NULL) {
        fprintf(stderr, "[ERROR] -> Failed to build the navigation of map %s\n", env->map_name);
    }
    return navigation;
}

// Batch goals for the map's logged agents (their ground-truth goals, plus znavi's dead-end goals) written to
// <map>.znavi; init loads it instead of solving those goals online. 0 on success, else -1 (reason on stderr).
static int navigation_write_sidecar(const Drive *env, const char *sidecar_path, int *num_goals_out) {
    NavigationInput input;
    if (navigation_input_init(&input, env->road_elements, env->num_road_elements) != 0) {
        return -1;
    }
    int num_agents = env->num_total_agents;
    int buffer_count = num_agents > 0 ? num_agents : 1;
    float *start_x = (float *) malloc(buffer_count * sizeof(float));
    float *start_y = (float *) malloc(buffer_count * sizeof(float));
    float *start_heading = (float *) malloc(buffer_count * sizeof(float));
    float *goal_x = (float *) malloc(buffer_count * sizeof(float));
    float *goal_y = (float *) malloc(buffer_count * sizeof(float));
    int *agent_goal = (int *) malloc(buffer_count * sizeof(int));
    int status = -1;
    if (start_x != NULL && start_y != NULL && start_heading != NULL && goal_x != NULL && goal_y != NULL
        && agent_goal != NULL) {
        for (int i = 0; i < num_agents; i++) {
            const Agent *agent = &env->agents[i];
            int first_valid = 0;
            while (first_valid < agent->trajectory_size && !agent->log_valid[first_valid]) {
                first_valid++;
            }
            int has_log = first_valid < agent->trajectory_size;
            start_x[i] = has_log ? agent->log_trajectory_x[first_valid] : NAN;
            start_y[i] = has_log ? agent->log_trajectory_y[first_valid] : NAN;
            start_heading[i] = has_log ? agent->log_heading[first_valid] : 0.0f;
            goal_x[i] = has_log ? agent->gt_goal_x : NAN;
            goal_y[i] = has_log ? agent->gt_goal_y : NAN;
        }
        ZNaviAgentInput agents = {0};
        agents.num_agents = num_agents;
        agents.x = start_x;
        agents.y = start_y;
        agents.heading = start_heading;
        agents.goal_x = goal_x;
        agents.goal_y = goal_y;
        ZNaviBuildConfig build = navigation_build_config(env);
        ZNaviRuntimeConfig runtime = navigation_runtime_config(env);
        ZNavi *navigation = znavi_create_batch(&input.in, &agents, &build, &runtime, agent_goal);
        uint32_t map_crc = 0;
        uint64_t map_size = 0;
        if (navigation != NULL && znavi_file_crc32(env->map_name, &map_crc, &map_size) == 0
            && znavi_sidecar_write(sidecar_path, map_crc, map_size, navigation, num_agents, agent_goal) == 0) {
            *num_goals_out = navigation->num_goals;
            status = 0;
        } else {
            fprintf(stderr, "[ERROR] -> Failed to write the navigation sidecar %s\n", sidecar_path);
        }
        znavi_free(navigation);
    }
    free(start_x);
    free(start_y);
    free(start_heading);
    free(goal_x);
    free(goal_y);
    free(agent_goal);
    navigation_input_free(&input);
    return status;
}

// Drops an agent's route (and its goal reference); the next navigation update routes it again.
static void navigation_release_agent(Drive *env, Agent *agent) {
    if (agent->nav_routed && env->navigation != NULL) {
        znavi_release_goal(env->navigation, agent->nav.goal);
    }
    agent->nav_routed = 0;
}

static void navigation_release_agents(Drive *env) {
    for (int i = 0; i < env->active_agent_count; i++) {
        navigation_release_agent(env, &env->agents[env->active_agent_indices[i]]);
    }
}

static inline int agent_has_current_goal(const Agent *agent) {
    return agent->goal_count > 0 && agent->current_goal_idx < agent->goal_count;
}

static void navigation_route_agent(Drive *env, Agent *agent) {
    navigation_release_agent(env, agent);
    int goal = -1;
    float mission_goal_xy[2] = {agent->current_goal_x, agent->current_goal_y};
    if (agent_has_current_goal(agent)) {
        goal = znavi_route_to(env->navigation, agent->current_goal_x, agent->current_goal_y);
    }
    znavi_agent_reset(
        env->navigation,
        &agent->nav,
        goal,
        goal >= 0 ? mission_goal_xy : NULL,
        agent->sim_x,
        agent->sim_y);
    znavi_pctrl_reset(&agent->pctrl);
    agent->nav_routed = 1;
    agent->nav_goal_x = agent->current_goal_x;
    agent->nav_goal_y = agent->current_goal_y;
    agent->nav_goal_count = agent->goal_count;
}

// Routes agents whose current goal changed and localizes every active agent on its route.
static void update_navigation(Drive *env) {
    for (int i = 0; i < env->active_agent_count; i++) {
        Agent *agent = &env->agents[env->active_agent_indices[i]];
        if (agent->removed || agent->sim_x == INVALID_POSITION) {
            navigation_release_agent(env, agent);
            continue;
        }
        int goal_changed = !agent->nav_routed || agent->nav_goal_x != agent->current_goal_x
            || agent->nav_goal_y != agent->current_goal_y || agent->nav_goal_count != agent->goal_count;
        if (goal_changed) {
            navigation_route_agent(env, agent);
        }
        znavi_agent_update(env->navigation, &agent->nav, agent->sim_x, agent->sim_y, agent->sim_heading);
    }
}

static inline int navigation_obs_size(const Drive *env) {
    if (env->navigation_obs_waypoints <= 0) {
        return 0;
    }
    return env->navigation_obs_waypoints * NAVIGATION_WAYPOINT_FEATURES + NAVIGATION_FEASIBILITY_FEATURES;
}

// Route waypoints ahead (ego frame, / navigation_obs_distance_m, missing ones 0) and the lane feasibilities
// (time at the lane speed limit / navigation_obs_feasibility_max_s, clamped to [0, 1]).
static int write_navigation_obs(Drive *env, Agent *ego, float *obs, int obs_idx) {
    int waypoint_count = env->navigation_obs_waypoints;
    if (waypoint_count <= 0) {
        return obs_idx;
    }
    float xs[NAVIGATION_MAX_OBS_WAYPOINTS];
    float ys[NAVIGATION_MAX_OBS_WAYPOINTS];
    int written
        = znavi_waypoints(env->navigation, &ego->nav, waypoint_count, env->navigation_obs_distance_m, xs, ys, 1);
    for (int k = 0; k < waypoint_count; k++) {
        if (k < written) {
            znavi_to_ego_frame(
                ego->sim_x,
                ego->sim_y,
                ego->sim_heading,
                xs[k],
                ys[k],
                env->navigation_obs_distance_m,
                &obs[obs_idx],
                &obs[obs_idx + 1]);
            // the ego can trail its route projection, so the farthest waypoint may lie just beyond the distance
            obs[obs_idx] = fminf(fmaxf(obs[obs_idx], -1.0f), 1.0f);
            obs[obs_idx + 1] = fminf(fmaxf(obs[obs_idx + 1], -1.0f), 1.0f);
        }
        obs_idx += NAVIGATION_WAYPOINT_FEATURES;
    }
    znavi_feasibility_time(&ego->nav, env->navigation_obs_feasibility_max_s, &obs[obs_idx]);
    return obs_idx + NAVIGATION_FEASIBILITY_FEATURES;
}

// Pose snapshot of every agent before any moves, for the P controller's lead search.
static void snapshot_pctrl_others(Drive *env) {
    for (int j = 0; j < env->num_agents; j++) {
        int agent_idx = (j < env->active_agent_count) ? env->active_agent_indices[j]
                                                      : env->static_agent_indices[j - env->active_agent_count];
        const Agent *agent = &env->agents[agent_idx];
        ZNaviPCtrlOther *other = &env->pctrl_others[j];
        other->x = agent->sim_x;
        other->y = agent->sim_y;
        other->z = agent->sim_z;
        other->heading = agent->sim_heading;
        other->vx = agent->sim_vx;
        other->vy = agent->sim_vy;
        other->length = agent->sim_length;
        other->height = agent->sim_height;
        other->valid = !agent->removed && agent->sim_x != INVALID_POSITION;
    }
}

// Normalized jerk actions that steer OpenGigaFlow's jerk dynamics (move_dynamics) towards a P controller command.
static void pctrl_command_to_jerk_actions(
    const Drive *env,
    const Agent *agent,
    const ZNaviPCtrlCommand *command,
    float *long_action,
    float *lat_action) {
    float c_throttle = fmaxf(agent->reward_coefs[REWARD_COEF_THROTTLE], PCTRL_MIN_REWARD_COEF);
    float c_steer = fmaxf(agent->reward_coefs[REWARD_COEF_STEER], PCTRL_MIN_REWARD_COEF);
    float jerk_long = (command->accel - agent->accel_long) / (c_throttle * env->dt);
    *long_action = clip(jerk_long / (jerk_long < 0.0f ? -JERK_LONG[0] : JERK_LONG[3]), -1.0f, 1.0f);

    float next_speed = agent->sim_speed_signed + command->accel * env->dt;
    float effective_speed = fmaxf(fabsf(next_speed), 1.0f);
    float target_lat_accel = tanf(command->steering) / agent->wheelbase * effective_speed * effective_speed;
    float jerk_lat = (target_lat_accel - agent->accel_lat) / (c_steer * env->dt);
    *lat_action = clip(jerk_lat / JERK_LAT[2], -1.0f, 1.0f);
}

// Route-following P controller driving the agent through the policy's jerk dynamics; the policy action is ignored.
static void move_pctrl(Drive *env, int action_idx, int agent_idx) {
    Agent *agent = &env->agents[agent_idx];
    if (agent->removed || agent->stopped || agent->sim_x == INVALID_POSITION) {
        const float coast[2] = {0.0f, 0.0f};
        apply_jerk_actions(env, agent_idx, coast);
        return;
    }
    ZNaviPCtrlConfig config = env->pctrl_config;
    config.follow_mission_goal = 1;
    // the last goal of the window is only consumed below goal_speed: stop on it, pass through the others
    config.stop_at_route_end = env->goal_reach_requires_speed && agent->current_goal_idx >= agent->goal_count - 1;
    config.max_speed = fminf(config.max_speed, env->base_max_speed_mps * agent->reward_coefs[REWARD_COEF_SPEED]);
    ZNaviAgent nav = agent->nav;
    if (nav.lane_polyline >= 0 && env->lane_speed_limit_mps[nav.lane_polyline] > 0.0f) {
        nav.speed_limit = env->lane_speed_limit_mps[nav.lane_polyline]; // this episode's (randomized) limit
    }
    ZNaviPCtrlVehicle vehicle
        = {agent->sim_x,
           agent->sim_y,
           agent->sim_z,
           agent->sim_heading,
           agent->sim_speed_signed,
           agent->sim_length,
           agent->sim_height,
           agent->wheelbase};
    agent->pctrl.steering = agent->steering_angle; // the dynamics rate-limit the steering
    ZNaviPCtrlCommand command = znavi_pctrl_step(
        env->navigation,
        &nav,
        &config,
        &agent->pctrl,
        &vehicle,
        NULL,
        env->pctrl_others,
        env->num_agents,
        action_idx,
        env->dt);
    float jerk_action[2];
    pctrl_command_to_jerk_actions(env, agent, &command, &jerk_action[0], &jerk_action[1]);
    apply_jerk_actions(env, agent_idx, jerk_action);
}

#endif
