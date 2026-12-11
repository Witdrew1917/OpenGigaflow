"""znavi navigation: online routing per map, the P controller (pctrl), navigation observations and sidecars."""

import glob
import os
import shutil

import numpy as np
import pytest

from data_utils.navigation_sidecar import sidecar_path, write_navigation_sidecar
from opengigaflow.ocean.drive import binding
from opengigaflow.ocean.drive.drive import Drive


REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CARLA_MAPS = sorted(glob.glob(os.path.join(REPO_ROOT, "opengigaflow", "resources", "carla", "*.bin")))
PCTRL_MAP = os.path.join(REPO_ROOT, "opengigaflow", "resources", "carla", "opendrive__Town01.bin")
NUM_AGENTS = 16
STEPS = 100
OBS_WAYPOINTS = 8


def _make_env(map_file, controller="pctrl", **overrides):
    kwargs = dict(
        num_agents=NUM_AGENTS,
        min_agents_per_env=NUM_AGENTS,
        max_agents_per_env=NUM_AGENTS,
        num_maps=1,
        map_dir=map_file,
        simulation_mode="gigaflow",
        goal_source="route",
        sdc_controller=controller,
        non_sdc_controller=controller,
        collision_behavior="stop",
        offroad_behavior="stop",
        traffic_lights_enabled=False,
        scenario_length=STEPS,
        resample_frequency=0,
        termination_mode=False,
        navigation_enabled=True,
    )
    kwargs.update(overrides)
    return Drive(**kwargs)


def _rollout(env, action_fn, steps):
    obs, _ = env.reset(seed=1)
    trajectory = [obs.copy()]
    info = None
    for _ in range(steps):
        obs, _, _, _, info = env.step(action_fn(env))
        trajectory.append(obs.copy())
        if info:
            break
    return trajectory, info


def _zero_actions(env):
    return np.zeros(env.actions.shape, env.actions.dtype)


def test_carla_maps_present():
    assert len(CARLA_MAPS) == 8


@pytest.mark.parametrize("map_file", CARLA_MAPS, ids=os.path.basename)
def test_navigation_builds_and_routes_every_carla_map(map_file):
    env = _make_env(map_file, controller="idm", navigation_obs_waypoints=OBS_WAYPOINTS)
    try:
        trajectory, _ = _rollout(env, _zero_actions, 5)
        offset = env.ego_features + env.num_reward_coefs + env.goal_dim
        nav = trajectory[-1][:, offset : offset + env.navigation_obs_dim]
        waypoints = nav[:, : 2 * OBS_WAYPOINTS]
        # Every agent got a route: its first waypoint lies ahead of it on the route
        assert np.all(np.any(waypoints != 0.0, axis=1))
    finally:
        env.close()


def test_pctrl_drives_ignores_actions_and_keeps_agents_alive():
    env = _make_env(PCTRL_MAP)
    try:
        zero_run, info = _rollout(env, _zero_actions, STEPS)
        rng = np.random.default_rng(0)
        random_run, _ = _rollout(env, lambda e: rng.integers(0, 3, size=e.actions.shape).astype(e.actions.dtype), STEPS)
    finally:
        env.close()
    assert len(zero_run) == len(random_run)
    for a, b in zip(zero_run, random_run):
        np.testing.assert_array_equal(a, b)
    assert info, "expected the episode log at scenario end"
    log = info[0]
    assert log["avg_speed_per_agent"] > 3.0
    assert log["num_goals_reached"] > 0.5
    assert log["collision_rate"] < 0.25
    assert log["offroad_rate"] < 0.25


def test_navigation_obs_layout_and_ranges():
    env = _make_env(PCTRL_MAP, navigation_obs_waypoints=OBS_WAYPOINTS)
    base = _make_env(PCTRL_MAP)
    try:
        assert env.navigation_obs_dim == 2 * OBS_WAYPOINTS + 3
        assert env.num_obs == base.num_obs + env.navigation_obs_dim
        trajectory, _ = _rollout(env, _zero_actions, 20)
    finally:
        env.close()
        base.close()
    offset = env.ego_features + env.num_reward_coefs + env.goal_dim
    for obs in trajectory:
        nav = obs[:, offset : offset + env.navigation_obs_dim]
        waypoints = nav[:, : 2 * OBS_WAYPOINTS].reshape(-1, OBS_WAYPOINTS, 2)
        feasibility = nav[:, 2 * OBS_WAYPOINTS :]
        assert np.all(np.abs(waypoints) <= 1.0 + 1e-5)
        assert np.all((feasibility >= 0.0) & (feasibility <= 1.0))
        # Agents follow their route forward: the first waypoint is ahead (ego-frame x > 0). Slots past the route
        # end stay zero, as do removed agents
        first = waypoints[:, 0, :]
        routed = np.any(first != 0.0, axis=1)
        assert np.mean(first[routed, 0] > 0.0) > 0.9


@pytest.mark.parametrize(
    "overrides",
    [
        dict(navigation_enabled=False),
        dict(navigation_enabled=False, controller="idm", navigation_obs_waypoints=4),
    ],
)
def test_navigation_consumers_require_navigation_enabled(overrides):
    controller = overrides.pop("controller", "pctrl")
    with pytest.raises(ValueError, match="navigation_enabled"):
        _make_env(PCTRL_MAP, controller=controller, **overrides)


def test_sidecar_round_trip_matches_online_routing(tmp_path, capfd):
    map_file = tmp_path / os.path.basename(PCTRL_MAP)
    shutil.copy(PCTRL_MAP, map_file)
    assert write_navigation_sidecar(map_file) >= 0
    assert sidecar_path(map_file).is_file()

    runs = []
    for use_sidecar in (True, False):
        env = _make_env(str(map_file), navigation_use_sidecar=use_sidecar, navigation_obs_waypoints=OBS_WAYPOINTS)
        try:
            runs.append(_rollout(env, _zero_actions, 30)[0])
        finally:
            env.close()
    assert "sidecar" not in capfd.readouterr().err
    for a, b in zip(*runs):
        np.testing.assert_array_equal(a, b)

    # A sidecar written for another map binary is rejected (CRC mismatch) and the map is routed online instead
    shutil.copy(CARLA_MAPS[-1], map_file)
    env = _make_env(str(map_file), navigation_obs_waypoints=OBS_WAYPOINTS)
    env.close()
    assert "routing online" in capfd.readouterr().err


def test_write_navigation_sidecar_rejects_missing_map(tmp_path):
    with pytest.raises(RuntimeError):
        binding.write_navigation_sidecar(
            map_file=str(tmp_path / "missing.bin"),
            navigation_enabled=True,
            navigation_max_goals=16,
            navigation_feasibility_bonus_m=300.0,
            navigation_use_sidecar=False,
        )


def test_policy_encodes_navigation_obs():
    import torch

    import opengigaflow.ocean.torch as ocean_torch
    import opengigaflow.rl as rl

    args = rl.load_config("opengigaflow", overrides=[])
    env = _make_env(PCTRL_MAP, controller="idm", navigation_obs_waypoints=OBS_WAYPOINTS)
    try:
        policy = ocean_torch.Drive(env, **args["policy"])
        obs, _ = env.reset(seed=1)
        logits, value = policy(torch.as_tensor(obs))
    finally:
        env.close()
    assert policy.actor_backbone.context_dim == env.num_reward_coefs + env.goal_dim + env.navigation_obs_dim
    assert torch.isfinite(logits).all() and torch.isfinite(value).all()
