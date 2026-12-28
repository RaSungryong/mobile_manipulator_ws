#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import csv
import os
import rospy
from collections import defaultdict
from typing import Dict, List, Optional


# ---------------------------------------------------------------------------
# CSV dialect helpers (2026-09-11)
#
# The RRT-planned scan CSVs interleave the collision-free path between work
# points with the work points themselves, and renumber `point_id` along the
# whole path. Two optional columns carry the difference; both default to the
# original behaviour when absent, so older CSVs load unchanged.
# ---------------------------------------------------------------------------
def _is_scan_row(row) -> bool:
    """Is this row a work point, or just a waypoint to drive through?

    `is_task_waypoint` 0 marks a transition/home pose: the arm must MOVE
    there (it is the planned collision-free route) but must not settle,
    run the Keyence standoff loop or capture — none of which mean anything
    away from the surface. Absent column = every row is a work point.
    """
    v = str(row.get("is_task_waypoint", "")).strip()
    return True if v == "" else v not in ("0", "0.0", "False", "false")


def _as_int(value, default=0) -> int:
    """Integer from a CSV cell, tolerating float spelling.

    The planner's pose files write integer columns in scientific
    notation ('0.000000000000000000e+00'), which plain int() rejects. Going
    through float() accepts both dialects; an empty or unparsable cell falls
    back to `default` rather than killing the whole task load.
    """
    try:
        return int(float(str(value).strip()))
    except (TypeError, ValueError):
        return int(default)


def _work_point_id(row) -> int:
    """The work-point index a row belongs to.

    `source_point_id` when present (RRT dialect), else `point_id`. This is
    the key that pairs a joint CSV with its pose CSV; using `point_id` on an
    RRT file pairs only ~77 % of the rows, silently dropping the rest.
    """
    v = str(row.get("source_point_id", "")).strip()
    if v:
        return _as_int(v)
    return _as_int(row.get("point_id", 0))


class TaskManager:
    """
    TaskManager (Explicit + System Tasks)
    ====================================
    Responsibilities:
    - Discover the path-data CSVs in the task directory and register one
      task per file (pose_* -> pose, joint_* -> joint)
    - Load explicitly-defined CSV tasks (TASK_DEFS, normally empty)
    - Register system tasks (no CSV)
    - Build dynamic runtime tasks (GOTO)
    - NEVER guess task type or scan mode

    Task step format:
        {
            "tag": int,
            "scan": bool
        }

    Scan point format:
        pose:
            {
              "mode": "pose",
              x,y,z, rx,ry,rz, speed
            }
        joint:
            {
              "mode": "joint",
              joints[6], speed
            }
    """

    # ==================================================
    # USER CONFIG
    # ==================================================

    # Home node (the dock) that `go_home` drives to. Class default; an
    # instance takes robot.yaml `task_flow.home_tag` when that key is set
    # (2026-12-24: in the new tag layout the dock is the stop-pose node 590
    # on tag 500, and tag 500 itself is the zone B entry tag).
    START_TAG = 500

    # --------------------------------------------------------------
    # Tasks come from the FILES in the task directory (2026-09-14, user
    # rule: "task 디렉토리에 있는 경로데이터 기반으로 동작"). The planner
    # exports two kinds of path data per run, told apart by filename prefix;
    # the remainder of the name is the run key that pairs them. Since
    # 2026-10-06 (user: "rrt_final_path 제거") the prefixes are the user's
    # own naming rule, <kind>_<product>_<mold>_<plate>_<offset>.csv:
    #
    #   pose_<key>.csv                  end-effector POSES — x y z (world, m)
    #                                   + rx ry rz (rad); one row per work
    #                                   point.            -> task scan_pose_<key>
    #   joint_<key>.csv                 JOINT-ANGLE path — q1..q6 (rad) along
    #                                   the planned route, work points AND
    #                                   transition/home waypoints
    #                                   (`is_task_waypoint`, see helpers
    #                                   above).           -> task scan_joint_<key>
    #
    # e.g. joint_HOOD-OTR_LWR-DIE_plate1_offset0mm.csv -> scan_joint_hoodouter_
    # lower_plate1_offset0mm. The planner exports assigned_workpoints_<x>.csv
    # / rrt_final_path_<x>.csv (joint_path_<x>.csv since 10-06): rename them
    # to the rule before dropping them in — the old prefixes are NOT aliases.
    #
    # Each registers on its own; when both exist for a key they are paired
    # (the joint file seeds pose-mode IK, the pose file gives the joint
    # task's world x y z for the Ra map). Drop a new pair into task/csv and
    # `RELOAD_TASKS` (or a task_executor restart) registers it — nothing
    # here names a file.
    #
    # Result CSVs are named <task>_ra_map_<timestamp>.csv, which matches
    # neither prefix, so they are never mistaken for path data; stems that
    # look like results (`_result`, `_ra_map`) are skipped anyway.
    #
    # ⚠️ A joint task replays the planned trajectory from wherever the base
    # actually stopped: MoveJ has no reach or collision check, so it is only
    # collision-free if the base is at the stop pose the planner assumed for
    # each group's tag. The 2026-09-11 check of the assignment is in
    # CLAUDE.md ("The group -> tag assignment does not survive checking");
    # a pose task solves IK per point and fails loudly instead.
    # --------------------------------------------------------------
    POSE_FILE_PREFIX = "pose_"
    JOINT_FILE_PREFIX = "joint_"
    POSE_TASK_PREFIX = "scan_pose_"
    JOINT_TASK_PREFIX = "scan_joint_"
    RESULT_SUFFIX = "_ra_map.csv"
    _RESULT_STEM_MARKERS = ("_result", "_ra_map")

    # Explicit extras / overrides, merged OVER the discovered set (same name
    # wins here). Normally empty. Keys: file / files, type ("scan"|"move"),
    # scan_mode ("pose"|"joint"), optional joint_file(s) / pose_file(s),
    # groups (run only these group_ids), result_name. Example — one group of
    # a discovered pair, for an end-to-end bring-up without copying the CSV:
    #
    #   "scan_g105_10mm": {
    #       "file": "pose_10mm.csv",                     # discovered as scan_pose_10mm
    #       "joint_file": "joint_10mm.csv",              # discovered as scan_joint_10mm
    #       "groups": [105],
    #       "type": "scan",
    #       "scan_mode": "pose",
    #   },
    TASK_DEFS = {}

    @classmethod
    def discover_task_defs(cls, task_dir: str) -> Dict[str, dict]:
        """Build task definitions from the path-data files in `task_dir`.

        Returns {task_name: cfg} in name order. Pure — no ROS, no file
        contents are read here; the loader validates the rows.
        """
        defs: Dict[str, dict] = {}
        if not os.path.isdir(task_dir):
            return defs
        names = sorted(os.listdir(task_dir))
        pose_keys, joint_keys = {}, {}
        for fname in names:
            stem, ext = os.path.splitext(fname)
            if ext.lower() != ".csv":
                continue
            if any(m in stem for m in cls._RESULT_STEM_MARKERS):
                continue          # a result written next to the inputs
            if stem.startswith(cls.POSE_FILE_PREFIX):
                key = stem[len(cls.POSE_FILE_PREFIX):]
                if key:
                    pose_keys[key] = fname
            elif stem.startswith(cls.JOINT_FILE_PREFIX):
                key = stem[len(cls.JOINT_FILE_PREFIX):]
                if key:
                    joint_keys[key] = fname

        for key, fname in pose_keys.items():
            name = cls.POSE_TASK_PREFIX + key
            cfg = {"file": fname, "type": "scan", "scan_mode": "pose",
                   "result_name": name + cls.RESULT_SUFFIX,
                   "source": "discovered"}
            if key in joint_keys:
                cfg["joint_file"] = joint_keys[key]     # IK seed (q0)
            defs[name] = cfg

        for key, fname in joint_keys.items():
            name = cls.JOINT_TASK_PREFIX + key
            cfg = {"file": fname, "type": "scan", "scan_mode": "joint",
                   "result_name": name + cls.RESULT_SUFFIX,
                   "source": "discovered"}
            if key in pose_keys:
                cfg["pose_file"] = pose_keys[key]       # world x y z for the map
            defs[name] = cfg

        return dict(sorted(defs.items()))

    # ==================================================
    # INIT
    # ==================================================
    def __init__(self, task_dir: str, result_dir: str = None):
        # result_dir: where <task>_ra_map_<ts>.csv is written. None keeps the
        # old behaviour (next to the input CSVs); task_executor passes
        # paths.RA_MAP_DIR (<ws>/log/apriltag_nav/ra_maps, 2026-09-15) so
        # results never sit in the directory the task discovery scans.
        self.result_dir = result_dir or task_dir

        try:
            from apriltag_nav.paths import load_yaml_block
            home = load_yaml_block('task_flow').get('home_tag')
            if home is not None:
                self.START_TAG = int(home)
        except Exception as e:
            rospy.logwarn(f"[TaskManager] task_flow.home_tag not read ({e}); "
                          f"home stays {self.START_TAG}")

        self.task_dir = task_dir

        # task_name -> [{tag, scan}]
        self.tasks: Dict[str, List[dict]] = {}

        # task_name -> tag_id -> [scan points]
        self.scan_points: Dict[str, Dict[int, List[dict]]] = defaultdict(dict)

        # task_name -> lift height [mm], or None when the CSV has no
        # lift_height column. See _extract_lift_height.
        self.lift_heights: Dict[str, Optional[float]] = {}
        # task_name -> {group_id: mm} when the file names a lift height (2026-10-07:
        # groups may differ, rows of ONE group may not)
        self.lift_heights_by_group: Dict[str, Dict[int, float]] = {}

        # task_name -> JSON-safe summary (mode, tags, point counts, files,
        # lift height). What task_executor publishes on /task_list so a UI
        # never has to hard-code a task name again.
        self.task_info: Dict[str, dict] = {}

        rospy.loginfo(f"[TaskManager] Loading tasks from: {task_dir}")

        self._load_csv_tasks()
        self._register_system_tasks()

    # ==================================================
    # LOAD CSV TASKS
    # ==================================================
    def _load_csv_tasks(self):

        if not os.path.isdir(self.task_dir):
            rospy.logerr(f"[TaskManager] Task dir not found: {self.task_dir}")
            return

        defs = self.discover_task_defs(self.task_dir)
        rospy.loginfo(
            f"[TaskManager] Discovered {len(defs)} task(s) from "
            f"{self.POSE_FILE_PREFIX}* / {self.JOINT_FILE_PREFIX}* in "
            f"{self.task_dir}: {sorted(defs)}")
        for name in self.TASK_DEFS:
            if name in defs:
                rospy.logwarn(
                    f"[TaskManager] Explicit TASK_DEFS['{name}'] overrides "
                    "the discovered task of the same name")
        defs.update(self.TASK_DEFS)

        for task_name, cfg in defs.items():

            # Input CSVs: accept `files` (list) or `file` (single), concat in order
            input_files = cfg.get("files") or (
                [cfg["file"]] if cfg.get("file") else []
            )
            if not input_files:
                rospy.logerr(f"[TaskManager] Task '{task_name}' has no input file(s)")
                continue

            all_rows = []
            missing = False
            for fname in input_files:
                fpath = os.path.join(self.task_dir, fname)
                if not os.path.isfile(fpath):
                    rospy.logerr(f"[TaskManager] CSV not found: {fpath}")
                    missing = True
                    break
                all_rows.extend(self._read_csv(fpath))
            if missing or not all_rows:
                if not all_rows:
                    rospy.logwarn(f"[TaskManager] Empty input for '{task_name}'")
                continue

            # Optional `groups` filter: run only these group_ids from the
            # CSV. Lets one known-good group be exercised end to end without
            # copying the file — a derived CSV is a second source of truth
            # that drifts the moment the original is regenerated.
            want = cfg.get("groups")
            if want:
                want = {int(g) for g in want}
                kept = [r for r in all_rows if _as_int(r.get("group_id")) in want]
                if not kept:
                    rospy.logerr(
                        f"[TaskManager] Task '{task_name}': groups {sorted(want)} "
                        f"match no row. Refusing to register.")
                    continue
                rospy.loginfo(
                    f"[TaskManager] Task '{task_name}': groups filter "
                    f"{sorted(want)} kept {len(kept)} of {len(all_rows)} rows")
                all_rows = kept

            # Lift height for the whole task. A disagreement is fatal for the
            # task, so resolve it before anything gets registered.
            lift_ok, lift_mm, lift_by_group = self._extract_lift_height(task_name, all_rows)
            if not lift_ok:
                continue

            # Output path: explicit `result_name` or `{first_input_stem}_result.csv`
            result_name = cfg.get("result_name")
            if result_name:
                result_csv_path = os.path.join(self.result_dir, result_name)
            else:
                base, ext = os.path.splitext(input_files[0])
                result_csv_path = os.path.join(self.result_dir, f"{base}_result{ext}")

            task_type = cfg["type"]

            if task_type == "scan":
                scan_mode = cfg["scan_mode"]

                # Paired joint CSV(s) for IK seed (pose mode)
                joint_rows = None
                if scan_mode == "pose":
                    joint_files = cfg.get("joint_files") or (
                        [cfg["joint_file"]] if cfg.get("joint_file") else []
                    )
                    if joint_files:
                        joint_rows = []
                        for jf in joint_files:
                            jpath = os.path.join(self.task_dir, jf)
                            if os.path.isfile(jpath):
                                joint_rows.extend(self._read_csv(jpath))
                        rospy.loginfo(
                            f"[TaskManager] Loaded IK seeds from {len(joint_files)} "
                            f"file(s) ({len(joint_rows)} rows)"
                        )

                # Paired pose CSV(s) for (x, y, z) in joint mode Ra map
                pose_lookup = None
                if scan_mode == "joint":
                    pose_files = cfg.get("pose_files") or (
                        [cfg["pose_file"]] if cfg.get("pose_file") else []
                    )
                    if pose_files:
                        pose_lookup = {}
                        for pf in pose_files:
                            ppath = os.path.join(self.task_dir, pf)
                            if os.path.isfile(ppath):
                                for r in self._read_csv(ppath):
                                    key = (_as_int(r["group_id"]),
                                           _work_point_id(r))
                                    pose_lookup[key] = (
                                        float(r["x"]), float(r["y"]), float(r["z"])
                                    )
                        rospy.loginfo(
                            f"[TaskManager] Loaded world coords from {len(pose_files)} "
                            f"pose file(s) ({len(pose_lookup)} keys)"
                        )

                self._build_scan_task(
                    task_name,
                    all_rows,
                    scan_mode=scan_mode,
                    joint_rows=joint_rows,
                    csv_path=result_csv_path,
                    pose_lookup=pose_lookup,
                )

            elif task_type == "move":
                self._build_move_only_task(task_name, all_rows)

            else:
                rospy.logerr(
                    f"[TaskManager] Unknown task type '{task_type}' "
                    f"for task '{task_name}'"
                )

            self.lift_heights[task_name] = lift_mm
            self.lift_heights_by_group[task_name] = lift_by_group

            if task_name in self.tasks:
                self._record_task_info(task_name, cfg, input_files, want)

            rospy.loginfo(
                f"[TaskManager] Task '{task_name}' loaded "
                f"(steps={len(self.tasks.get(task_name, []))}, "
                f"lift_height={'none' if lift_mm is None else f'{lift_mm} mm'})"
            )

    def _record_task_info(self, task_name, cfg, input_files, groups_filter):
        """Summarise a registered task for /task_list (JSON-safe values only)."""
        steps = self.tasks.get(task_name, [])
        by_tag = self.scan_points.get(task_name, {})
        by_group = self.lift_heights_by_group.get(task_name, {})
        n_scan = sum(1 for pts in by_tag.values() for p in pts
                     if p.get("scan", True))
        n_traverse = sum(1 for pts in by_tag.values() for p in pts
                         if not p.get("scan", True))
        n_seeded = sum(1 for pts in by_tag.values() for p in pts
                       if p.get("mode") == "pose" and "q0" in p)
        n_xyz = sum(1 for pts in by_tag.values() for p in pts
                    if p.get("mode") == "joint" and p.get("scan", True)
                    and "x" in p)
        paired = (cfg.get("joint_file") or cfg.get("pose_file")
                  or (cfg.get("joint_files") or cfg.get("pose_files") or [None])[0])
        scan_mode = cfg.get("scan_mode") if cfg.get("type") == "scan" else None
        info = {
            "name": task_name,
            "kind": cfg.get("type", "scan"),
            "scan_mode": scan_mode,
            "source": cfg.get("source", "explicit"),
            "tags": [int(st["tag"]) for st in steps],
            "points": int(n_scan),
            "traverse_points": int(n_traverse),
            "lift_height_mm": self.lift_heights.get(task_name),
            # only when the groups differ (2026-10-07): {"119": 0.0, ...}
            "lift_by_group_mm": ({str(g): v for g, v in sorted(by_group.items())}
                                 if len(set(by_group.values())) > 1 else None),
            "files": list(input_files),
            "paired_file": paired,
            "result_name": cfg.get("result_name"),
            "groups_filter": sorted(groups_filter) if groups_filter else None,
        }
        if scan_mode == "pose":
            info["ik_seeded_points"] = int(n_seeded)
        elif scan_mode == "joint":
            info["points_with_world_xyz"] = int(n_xyz)
            rospy.logwarn(
                f"[TaskManager] '{task_name}' is a JOINT path replay: MoveJ "
                "checks neither reach nor collision, so it is only safe if "
                "the base is at the planned stop of every group tag "
                f"{info['tags']}. Verify the group -> tag assignment first "
                "(CLAUDE.md, scan-CSV section).")
        self.task_info[task_name] = info

    # ==================================================
    # LIFT HEIGHT
    # ==================================================
    def _extract_lift_height(self, task_name, rows):
        """Read the optional `lift_height` column [mm]. Returns
        (ok, value, by_group).

        The lift is set per GROUP and held through that group's scan (2026-10-07;
        one value per task until then): the joint angles of a group were
        solved at one base height, so every row of ONE group must name the
        same height — a group that disagrees with itself is rejected outright
        rather than resolved by picking a winner — while different groups may
        name different heights (task_executor re-sets the lift when the next
        group's value differs). `value` is the task's height for /task_list
        and the end-of-task origin homing: the single value when all groups
        agree, else the highest; `by_group` maps group_id -> mm.

        (ok=False) means the task must not be registered at all. A CSV with no
        such column returns (True, None, {}) — the lift is simply not
        commanded, which is how every pre-existing task keeps working.
        """
        # `lift_mm` is the RRT dialect's spelling of the same column. Without
        # this alias such a CSV loads as "no lift column" and the lift is
        # silently never commanded — harmless at 0 mm, wrong at any other.
        for r in rows:
            if 'lift_height' not in r and 'lift_mm' in r:
                r['lift_height'] = r['lift_mm']

        present = [r for r in rows if str(r.get('lift_height', '')).strip()]
        if not present:
            if any('lift_height' in r for r in rows):
                rospy.logerr(
                    f"[TaskManager] Task '{task_name}': lift_height column is "
                    "present but every cell is empty — refusing to load. "
                    "Remove the column or fill it in."
                )
                return False, None, {}
            return True, None, {}

        if len(present) != len(rows):
            rospy.logerr(
                f"[TaskManager] Task '{task_name}': lift_height is set on "
                f"{len(present)} of {len(rows)} rows. Refusing to load — a "
                "blank cell is not the same as 0 mm and guessing which is "
                "meant is not safe."
            )
            return False, None, {}

        by_group: Dict[int, set] = {}
        try:
            for r in present:
                gid = _as_int(r.get('group_id'))
                by_group.setdefault(gid, set()).add(float(r['lift_height']))
        except ValueError as e:
            rospy.logerr(
                f"[TaskManager] Task '{task_name}': lift_height is not "
                f"numeric ({e}). Refusing to load."
            )
            return False, None, {}

        bad = {g: sorted(v) for g, v in by_group.items() if len(v) > 1}
        if bad:
            rospy.logerr(
                f"[TaskManager] Task '{task_name}': lift_height disagrees "
                f"across the rows of one group ({bad}). The lift is set once "
                "per group and held, so a group must name a single height. "
                "Refusing to load."
            )
            return False, None, {}

        heights = {g: v.pop() for g, v in by_group.items()}
        values = set(heights.values())
        if len(values) > 1:
            rospy.logwarn(
                f"[TaskManager] Task '{task_name}': lift_height differs between "
                f"groups ({ {g: heights[g] for g in sorted(heights)} }) — the "
                "lift is re-set at every group whose height differs from the "
                "previous one (descents go through origin homing)."
            )
        return True, max(values), heights

    # ==================================================
    # SYSTEM TASKS (NO CSV)
    # ==================================================
    def _register_system_tasks(self):
        """
        Built-in tasks that do not rely on CSV
        """

        # ---- go home ----
        self.tasks["go_home"] = [
            {"tag": self.START_TAG, "scan": False}
        ]
        self.scan_points["go_home"] = {}
        self.lift_heights["go_home"] = None
        self.lift_heights_by_group["go_home"] = {}
        self.task_info["go_home"] = {
            "name": "go_home", "kind": "system", "scan_mode": None,
            "source": "system", "tags": [self.START_TAG], "points": 0,
            "traverse_points": 0, "lift_height_mm": None, "files": [],
            "paired_file": None, "result_name": None, "groups_filter": None,
        }

        rospy.loginfo(
            f"[TaskManager] System task registered: go_home → tag {self.START_TAG}"
        )

    # ==================================================
    # DYNAMIC TASKS (RUNTIME)
    # ==================================================
    def build_goto_task(self, tag_id: int) -> List[dict]:
        """
        Build a move-only task at runtime:
            GOTO <tag_id>
        """
        rospy.loginfo(f"[TaskManager] Build dynamic GOTO task → tag {tag_id}")
        return [
            {"tag": int(tag_id), "scan": False}
        ]

    # ==================================================
    # BUILD TASKS
    # ==================================================
    def _build_scan_task(self, task_name, rows, scan_mode, joint_rows=None,
                         csv_path="", pose_lookup=None):
        """Turn CSV rows into task steps + per-tag scan points.

        Two CSV dialects are accepted, distinguished only by which optional
        columns are present (see `_is_scan_row` / `_work_point_id`):

        * the original one — every row is a work point, identified by
          `point_id`;
        * the RRT-planned one (2026-09-11) — rows are path waypoints,
          `is_task_waypoint` says which are work points and
          `source_point_id` carries the work-point index.
        """

        task_steps = []
        scan_points_by_tag = defaultdict(list)

        # sort for deterministic execution
        rows.sort(
            key=lambda r: (
                _as_int(r.get("order", 0)),
                _as_int(r.get("group_id", 0)),
                _as_int(r.get("point_id", 0)),
            )
        )

        # Build joint lookup: (group_id, work-point id) -> [q1..q6]
        #
        # ⚠️ The key is `source_point_id` when the CSV has it. An RRT-planned
        # path renumbers `point_id` along the whole path — transitions
        # included — and keeps the original work-point index in
        # `source_point_id`. Pairing on `point_id` instead matched only 77 %
        # of the 2026-09-11 files (797 of 1035); on `source_point_id` it is
        # 1035/1035. Files without the column are unaffected.
        joint_lookup = {}
        if joint_rows:
            for jr in joint_rows:
                if not _is_scan_row(jr):
                    continue          # transitions have no work-point identity
                joint_lookup[(_as_int(jr["group_id"]), _work_point_id(jr))] = [
                    float(jr["q1"]), float(jr["q2"]), float(jr["q3"]),
                    float(jr["q4"]), float(jr["q5"]), float(jr["q6"]),
                ]

        prev_gid = None

        for r in rows:
            gid = _as_int(r["group_id"])

            # ---- task step ----
            if gid != prev_gid:
                task_steps.append({
                    "tag": gid,
                    "scan": True
                })
                prev_gid = gid

            speed = float(r.get("speed", 80))

            # ---- metadata from CSV ----
            pid = _as_int(r.get("point_id", 0))
            is_disc = _as_int(r.get("is_discontinuous", 0))

            # ---- scan point ----
            if scan_mode == "joint":
                is_scan = _is_scan_row(r)
                point = {
                    "mode": "joint",
                    "joints": [
                        float(r["q1"]), float(r["q2"]), float(r["q3"]),
                        float(r["q4"]), float(r["q5"]), float(r["q6"]),
                    ],
                    "speed": speed,
                    # point_id = the row's PATH index, exactly the joint
                    # file's own `point_id` column (user, 2026-10-06 night:
                    # the results keep the path data's two numbers apart —
                    # a renumbering to the work-point id was built and
                    # backed out the same night). The work-point id rides
                    # along as `source_point_id` (None on a transition / home
                    # row) for anything that wants the pose file's number.
                    "point_id": pid,
                    "source_point_id": _work_point_id(r) if is_scan else None,
                    "group_id": gid,
                    "csv_path": csv_path,
                    "is_discontinuous": is_disc,
                    # False = drive through it, do not scan (see _is_scan_row)
                    "scan": is_scan,
                }
                # Attach world (x, y, z) from paired pose CSV — used for Ra map
                # output. Keyed on the WORK-POINT id, same reason as the joint
                # lookup above. Scan rows only: a transition has no
                # source_point_id, so the key would fall back to its path
                # `point_id` and collide with an unrelated work point.
                if pose_lookup is not None and point["scan"]:
                    xyz = pose_lookup.get((gid, _work_point_id(r)))
                    if xyz is not None:
                        point["x"], point["y"], point["z"] = xyz
                scan_points_by_tag[gid].append(point)

            elif scan_mode == "pose":
                point = {
                    "mode": "pose",
                    "x": float(r["x"]),
                    "y": float(r["y"]),
                    "z": float(r["z"]),
                    "rx": float(r["rx"]),   # rad
                    "ry": float(r["ry"]),
                    "rz": float(r["rz"]),
                    "speed": speed,
                    "point_id": pid,
                    # a pose file's point_id IS the work-point number; carried
                    # under the same name as the joint file's column so every
                    # result (frame name, Ra map, collect CSV) gets it
                    "source_point_id": pid,
                    "group_id": gid,
                    "csv_path": csv_path,
                    "is_discontinuous": is_disc,
                }
                # Attach IK seed from paired joint CSV
                q0 = joint_lookup.get((gid, pid))
                if q0 is not None:
                    point["q0"] = q0
                scan_points_by_tag[gid].append(point)

        self.tasks[task_name] = task_steps
        self.scan_points[task_name] = scan_points_by_tag

    def _build_move_only_task(self, task_name, rows):

        task_steps = []

        for r in rows:
            gid = int(r["group_id"])
            task_steps.append({
                "tag": gid,
                "scan": False
            })

        self.tasks[task_name] = task_steps
        self.scan_points[task_name] = {}

    # ==================================================
    # CSV READ
    # ==================================================
    def _read_csv(self, csv_path: str) -> List[dict]:

        rows = []
        try:
            with open(csv_path, newline='', encoding="utf-8-sig") as f:
                reader = csv.DictReader(f)
                for r in reader:
                    rows.append(r)
        except Exception as e:
            rospy.logerr(f"[TaskManager] Failed to read {csv_path}: {e}")
        return rows

    # ==================================================
    # PUBLIC API
    # ==================================================
    def get_task(self, task_name: str) -> List[dict]:
        return self.tasks.get(task_name, [])

    def get_scan_points(self, task_name: str, tag_id: int) -> List[dict]:
        return self.scan_points.get(task_name, {}).get(tag_id, [])

    def get_lift_height(self, task_name: str) -> Optional[float]:
        """Lift height [mm] the task runs at (the highest of its groups when
        they differ), or None to leave the lift alone."""
        return self.lift_heights.get(task_name)

    def get_group_lift_height(self, task_name: str, group_id) -> Optional[float]:
        """Lift height [mm] of ONE group (its tag stop), falling back to the
        task's value; None when the task does not command the lift."""
        by_group = self.lift_heights_by_group.get(task_name) or {}
        try:
            gid = int(group_id)
        except (TypeError, ValueError):
            gid = group_id
        return by_group.get(gid, self.lift_heights.get(task_name))

    def get_all_task_names(self) -> List[str]:
        return list(self.tasks.keys())

    def describe_tasks(self) -> List[dict]:
        """JSON-safe summaries of every registered task, in registration
        order (discovered, explicit, then system). This is the /task_list
        payload; keep every value a plain str / int / float / None / list."""
        return [dict(self.task_info[n]) for n in self.tasks if n in self.task_info]
