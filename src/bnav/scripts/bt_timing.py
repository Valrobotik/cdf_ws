#!/usr/bin/env python3
"""Measure time spent in BehaviorTree nodes.

Live mode (default) records Nav2 /behavior_tree_log transitions:
    ros2 run bnav bt_timing --output /tmp/bt_nodes.csv

Offline mode parses an existing launch log for the mission BT markers:
    ros2 run bnav bt_timing --log /tmp/run.log --output /tmp/mission_nodes.csv

The live CSV has one row per completed node activation.  The offline CSV has
one row per mission phase; it is intentionally coarse because the custom
mission nodes are not exposed on /behavior_tree_log.
"""
import argparse
import csv
import re
import sys
from collections import defaultdict
from pathlib import Path

try:
    from rclpy.executors import ExternalShutdownException
except ImportError:  # older rclpy
    class ExternalShutdownException(Exception):
        pass


def stamp_to_sec(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def write_summary(rows, summary_path):
    stats = defaultdict(list)
    for row in rows:
        stats[row["node"]].append(float(row["duration_s"]))
    with open(summary_path, "w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["node", "count", "total_s", "mean_s", "max_s"])
        for node, values in sorted(
                stats.items(), key=lambda item: sum(item[1]), reverse=True):
            writer.writerow([
                node, len(values), f"{sum(values):.3f}",
                f"{sum(values) / len(values):.3f}", f"{max(values):.3f}"])
    print(f"\nSummary -> {summary_path}")
    for node, values in sorted(
            stats.items(), key=lambda item: sum(item[1]), reverse=True):
        print(f"{node:28s} n={len(values):2d} total={sum(values):7.2f}s "
              f"mean={sum(values) / len(values):6.2f}s max={max(values):6.2f}s")


def run_live(args):
    import rclpy
    from nav2_msgs.msg import BehaviorTreeLog

    rclpy.init()
    node = rclpy.create_node("bt_timing")
    active = {}
    rows = []
    stream = open(args.output, "w", newline="")
    writer = csv.DictWriter(
        stream, fieldnames=["node", "uid", "start_s", "end_s",
                            "duration_s", "status"])
    writer.writeheader()

    def callback(msg):
        for event in msg.event_log:
            key = (event.uid, event.node_name)
            now = stamp_to_sec(event.timestamp)
            current = event.current_status
            previous = event.previous_status
            if current == "RUNNING":
                if key not in active:
                    active[key] = now
                return
            if previous == "RUNNING" and key in active:
                start = active.pop(key)
                duration = max(0.0, now - start)
                row = {
                    "node": event.node_name, "uid": event.uid,
                    "start_s": f"{start:.6f}", "end_s": f"{now:.6f}",
                    "duration_s": f"{duration:.6f}", "status": current,
                }
                rows.append(row)
                writer.writerow(row)
                stream.flush()
                if duration >= args.min_duration:
                    print(f"{event.node_name:28s} {duration:7.3f}s  {current}")

    node.create_subscription(BehaviorTreeLog, args.topic, callback, 10)
    print(f"Recording {args.topic}; Ctrl-C to stop")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stream.close()
        write_summary(rows, args.summary)
        node.destroy_node()
        rclpy.try_shutdown()


def run_log(args):
    """Coarse mission-BT phase timing from the standard launch log."""
    ts_re = re.compile(r"\[(\d+\.\d+)\]")
    starts = {}
    rows = []

    def add(name, start, end):
        if start is not None and end >= start:
            rows.append({
                "node": name, "uid": 0,
                "start_s": f"{start:.6f}", "end_s": f"{end:.6f}",
                "duration_s": f"{end - start:.6f}", "status": "SUCCESS",
            })

    with open(args.log, errors="ignore") as stream:
        for line in stream:
            match = ts_re.search(line)
            if not match:
                continue
            now = float(match.group(1))
            if "DriveToGoal start target" in line:
                starts["drive"] = now
            elif "DriveToGoal reached" in line or "DriveToGoal timeout" in line:
                add("DriveToGoal", starts.pop("drive", None), now)
                starts["center"] = now
            elif "CenterGrasp aligned" in line or "CenterGrasp timeout" in line:
                add("CenterGrasp", starts.pop("center", None), now)
            elif "Selected box at" in line:
                starts["select_box"] = now
            elif "Selected drop location" in line:
                if "select_box" in starts:
                    add("SelectBox+Approach+Grab", starts.pop("select_box"), now)
                starts["drop_nav"] = now
            elif "Deposit " in line and " completed" in line:
                add("DropNavigation+Release", starts.pop("drop_nav", None), now)

    with open(args.output, "w", newline="") as stream:
        writer = csv.DictWriter(
            stream, fieldnames=["node", "uid", "start_s", "end_s",
                                "duration_s", "status"])
        writer.writeheader()
        writer.writerows(rows)
    write_summary(rows, args.summary)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/behavior_tree_log")
    parser.add_argument("--output", default="/tmp/bt_timing.csv")
    parser.add_argument("--summary", default=None,
                        help="summary CSV; defaults to <output>.summary.csv")
    parser.add_argument("--min-duration", type=float, default=0.0,
                        help="only print live events at least this long")
    parser.add_argument("--log", help="parse an existing launch log instead")
    args = parser.parse_args()
    if args.summary is None:
        args.summary = str(Path(args.output).with_suffix(".summary.csv"))
    if args.log:
        run_log(args)
    else:
        run_live(args)


if __name__ == "__main__":
    main()
