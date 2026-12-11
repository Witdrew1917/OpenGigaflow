"""Write znavi navigation sidecars (<map>.znavi) next to OpenGigaFlow map .bin files.

A sidecar holds the lane graph, routing tables and per-goal distance / feasibility columns for the
goals of the map's logged agents. It is bound to the map binary by CRC32 + size: maps loaded with
navigation_enabled + navigation_use_sidecar use it when it matches and route online otherwise, so a
sidecar is only a load-time cache and never changes behaviour.

    python -m data_utils.navigation_sidecar opengigaflow/resources/carla [--max-goals 1024]
"""

import argparse
from pathlib import Path

DEFAULT_MAX_GOALS = 1024
DEFAULT_FEASIBILITY_BONUS_M = 300.0


def sidecar_path(map_path) -> Path:
    path = Path(map_path)
    return path.with_suffix(".znavi") if path.suffix == ".bin" else Path(f"{path}.znavi")


def write_navigation_sidecar(
    map_path,
    sidecar_file=None,
    max_goals=DEFAULT_MAX_GOALS,
    feasibility_bonus_m=DEFAULT_FEASIBILITY_BONUS_M,
) -> int:
    """Build the navigation of map_path and write it to sidecar_file (default <map>.znavi).

    Returns the number of goal columns written. Raises RuntimeError when the map cannot be loaded or
    the sidecar cannot be written. Rewrite the sidecar whenever the map binary changes."""
    from opengigaflow.ocean.drive import binding

    return binding.write_navigation_sidecar(
        map_file=str(map_path),
        sidecar_file=None if sidecar_file is None else str(sidecar_file),
        navigation_enabled=True,
        navigation_max_goals=int(max_goals),
        navigation_feasibility_bonus_m=float(feasibility_bonus_m),
        navigation_use_sidecar=False,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("paths", nargs="+", type=Path, help="map .bin files or directories of them")
    parser.add_argument("--max-goals", type=int, default=DEFAULT_MAX_GOALS)
    parser.add_argument("--feasibility-bonus-m", type=float, default=DEFAULT_FEASIBILITY_BONUS_M)
    args = parser.parse_args()

    maps = []
    for path in args.paths:
        maps.extend(sorted(path.glob("*.bin")) if path.is_dir() else [path])
    if not maps:
        parser.error("no map .bin files found")
    for map_path in maps:
        goals = write_navigation_sidecar(map_path, None, args.max_goals, args.feasibility_bonus_m)
        print(f"{sidecar_path(map_path)}: {goals} goals")


if __name__ == "__main__":
    main()
