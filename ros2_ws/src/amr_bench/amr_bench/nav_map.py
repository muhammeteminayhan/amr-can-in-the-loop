"""Build the ward map with slam_toolbox (M6): drive Nav2 through exploration waypoints in
SLAM mode, then save the map with map_saver_cli.

    python3 -m amr_bench.nav_map --out ros2_ws/src/amr_navigation/maps/ward

The robot starts at Gazebo's world origin, which becomes the map origin, so map and world
coordinates agree (up to SLAM error, reported from the ground truth at every waypoint).
Writes <out>.pgm, <out>.yaml and <out>.meta.json (command, commit, waypoint hash).
"""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
from pathlib import Path

from amr_bench import metadata
from amr_bench.nav_client import NavClient, load_goals
from amr_bench.run_m4 import Proc

HERE = Path(__file__).resolve().parent.parent


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--waypoints", type=Path, default=HERE / "config" / "nav_explore.yaml")
    ap.add_argument("--out", type=Path, required=True, help="map path without suffix")
    ap.add_argument("--log", type=Path, default=Path("results/raw/nav_map/launch.log"))
    ap.add_argument("--goal-timeout", type=float, default=120.0, help="s (wall)")
    ap.add_argument("--repo", type=Path, default=Path.cwd())
    args = ap.parse_args(argv)

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.parameter import Parameter

    goals = load_goals(args.waypoints)
    args.log.parent.mkdir(parents=True, exist_ok=True)
    launch = Proc(["ros2", "launch", "amr_navigation", "sim_nav.launch.py", "slam:=true"], args.log)
    rclpy.init()
    node = rclpy.create_node(
        "amr_nav_map", parameter_overrides=[Parameter("use_sim_time", value=True)]
    )
    truth: dict[str, Odometry] = {}  # the latest ground-truth message
    node.create_subscription(
        Odometry, "/ground_truth/odom", lambda m: truth.__setitem__("last", m), 10
    )
    log: list[dict] = []
    rc = 0
    try:
        nav = NavClient(node)
        missing = nav.wait_ready(180.0)
        if missing is not None:
            print(f"nav_map: Nav2 not ready: {missing} (see {args.log})", flush=True)
            return 1
        for g in goals:
            out = nav.go(g, args.goal_timeout)
            rclpy.spin_once(node, timeout_sec=0.2)
            err = None
            if "last" in truth:
                p = truth["last"].pose.pose.position
                err = math.hypot(p.x - g.x, p.y - g.y)
            log.append(
                {
                    "goal": g.name,
                    "status": out.status,
                    "sim_s": round(out.sim_s, 1),
                    "recoveries": out.recoveries,
                    "truth_dist_to_goal_m": err,
                }
            )
            where = "unknown" if err is None else f"{err:.2f} m"
            print(
                f"nav_map: {g.name}: {out.status} in {out.sim_s:.1f} s, {out.recoveries}"
                f" recoveries, ground truth {where} from the goal",
                flush=True,
            )
        failed = [leg["goal"] for leg in log if leg["status"] != "succeeded"]
        if failed:
            print(f"nav_map: legs not reached: {', '.join(failed)}", flush=True)
            rc = 1
        args.out.parent.mkdir(parents=True, exist_ok=True)
        saver = subprocess.run(
            [
                "ros2",
                "run",
                "nav2_map_server",
                "map_saver_cli",
                "-f",
                str(args.out),
                "--ros-args",
                "-p",
                "use_sim_time:=true",
                "-p",
                "save_map_timeout:=10.0",
            ],
            capture_output=True,
            text=True,
            timeout=60,
            check=False,
        )
        print(saver.stdout[-400:], saver.stderr[-400:], flush=True)
        if saver.returncode != 0 or not args.out.with_suffix(".pgm").exists():
            print("nav_map: map_saver_cli failed", flush=True)
            rc = 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        launch.stop()

    meta = metadata.collect(
        args.repo,
        ["python3", "-m", "amr_bench.nav_map", *(sys.argv[1:] if argv is None else argv)],
        configs=[args.waypoints],
        extra={"waypoints_sha256": metadata.file_sha256(args.waypoints), "legs": log},
    )
    metadata.write(meta, args.out.with_suffix(".meta.json"))
    return rc


if __name__ == "__main__":
    sys.exit(main())
