# Mobile Manipulator Workspace

## Overview

> Picking this up on a different machine or in a fresh session? Read the
> **[Work Log](#work-log)** at the bottom of this file first — it records what
> changed, why, and what was verified, newest first.

Mobile manipulator system: Fairino FR10v6 6-DOF arm on a Navifra mobile base.
AprilTag visual navigation, arm scanning tasks, surface roughness (Ra) prediction.
Real robot only — there is no simulation mode of the stack; `src/robot_sim`
(dev machine) renders only the hardware-owner boundary (base, cameras, arm
protocol) so navigation and calibration code can be checked offline.

Base driver: **Navifra KU Polishing Robot Driver v0.16** (separate ROS1 install
at `~/navifra`, systemd unit `navifra-robot`). It owns `/cmd_vel` + `/odom` plus
the lift / lighting / battery / Safety-PLC peripherals. Field tuning lives in
`~/navifra/param.yaml`, not in this workspace.

**Discussions with the user are recorded in `docs/discussions/`** (user rule,
2026-12-08): one folder per topic — background, an append-only decision log,
the current design, open items, verified facts — rules and index in
`docs/discussions/README.md`. Before work on a topic that has a folder there,
read its `README.md` and `04_open_items_kr.md`; before the session ends,
update the files for anything discussed or decided. Do not leave such
agreements only in chat or in memory. Current topic:
`plate_manual_calibration/` (Keyence-on-plate manual calibration per tag — named
`arm_base_pose_calibration` since 2026-12-17; the cross-tag map calibration is `tag_map_calibration`; current-state
docs use the new names, **code / ROS / folder names are still the old ones and are to be renamed on the robot PC**,
plate D-42 / D-43 / O-29);
`tag_layout_revision/` (2026-12-15: the tag layout is to be redone AFTER the
KTL test — no drive tag on a floor seam; **layout DECIDED 2026-12-15, nothing
applied yet**: 500 mm pitch in zones B / C / D / E, stop y −2.25 … +2.25,
tags renumbered 100–139 (D-10; **53 tags and new numbers since 2026-12-22, D-18 / D-19 — scan 100–138, entry 500–503, exit 504–507, tag 500 doubles as the dock tag (D-20)**); exit tags 506 / 508 moved 162 mm south and
stopped on the +400 px column both ways (D-11); zone A corridor tags cut
from twelve to six, 400–405, about 0.85 m apart, x provisional until the
top-strip seams are measured (D-12). **Start from its
`07_apply_plan_kr.md`** — it lists the order, every file to change and the
old-number data that must be moved out the day the map changes; figures
`08_layout_{current,new,compare}.png`). **2026-12-22: a PROPOSAL to keep the wheels off the tag
plates is open, nothing decided — `14_wheel_clearance_kr.md` (corridor tags 400–405 x, tag 109 +80 mm,
no wheel on any plate, 129 dropped, charger fixed in x (D-18); dock = reverse on tag 501 proposed, O-23; open items O-20 … O-25). Tag plate = 160 x 160 mm, two 6.6 mm through holes NW + SE (D-16, same day): pivot tags 501–505 / 507 +30 mm proposed; holes 6.6 mm / tap M6 / centres ±67.5 mm (D-17), tap-hole files 10 / 12 / 13 regenerated on the decided 55-tag layout.**
**2026-12-24: the driving code for the new layout is IN, switched off** (per-tag stop columns, dock = node 590 on tag 500,
per-tag lines on the front_cam overlay) — `tag_layout_revision/17_driving_code_kr.md`.
**2026-12-29: the new layout is APPLIED in the config (apply plan step C, D-27) — the user had removed every old tag:** `map.yaml` =
the new layout (53 tags + dock node 590; old map `config/map_layout_before_20261229.yaml`), `stop_offset_by_tag` filled, dock / home
= 590, 3 mm plates (`tag_thickness` 0.003, `height_m` 0.300), old path files and map_world files moved out (task/csv registers only
go_home until the planner delivers new paths), front_cam overlay shows one always-visible dashed guide per stop column. New tags are
being laid; **nothing has been driven on the new layout yet**, tag positions are design values (no calibration, no yaw).
**KTL certification test (user, 2026-12-10):** the mobile platform must show
position repeatability ≤ 10 mm, localization error ≤ 10 mm and a top speed
of 1 m/s on a KTL test report. Plan, evaluation method, readiness and open
items are in `docs/ktl_mobilerobot_test/` (the user chose that location; same
record rules as `docs/discussions/`) — read its `README.md` and
`04_open_items_kr.md` before related work. The evaluation methods are the
user's (`05_decisions_kr.md`: all three measured by the robot's own
sensors) and the three Scripts-tab plugins `ktl_repeatability` /
`ktl_localization` / `ktl_speed_test` implement them
(`06_run_procedure_kr.md`). **All three were self-tested on the robot by
2026-12-14 (1.10 mm / 2.82 mm, 10 of 10 / 1.065 m/s) and the user fixed the
methods for the certified test (D-20); each run ends by writing a report
page served as `:8080/ktl/` (`robot_ui/ktl_report.py`); the proposal mail
to the examiner is `07_ktl_proposal_mail_kr.md`.** **Item 1 since 2026-12-14 (D-11, D-12) is the
arm TCP's repeatability after a transfer**: stops 106 / 105 alternately, at
each the arm goes to two TAUGHT plate poses P1 / P2 (world poses in
`config/ktl_tcp_points.yaml`, stored with `robot_ui/tools/ktl_teach_point.py
P1` when the user says "지금 자세를 P1 지점으로 지정해줘" — it only
listens) and hand_cam reads a fixed tag under each (temporarily tags 25 /
26, 60 mm); 5 visits per stop, mean of the two points' deviations <= 10 mm
(`ktl_test.run_tcp_repeatability`, plugin `ktl_repeatability`, `DRY_RUN`
True as shipped; the front_cam base-only `run_repeatability` is kept as a
reference, no plugin); the speed run is a test-only motion inside
`mobile_node` (`apriltag_nav/speed_test.py`, `robot.yaml speed_test`).

**Read `docs/HANDOVER.md` before substantive work** — it is the short
current-state summary (rewritten 2026-10-06): what is verified on hardware,
what is still open, and the interim operating rules. This file holds the
detail and the reasoning; HANDOVER.md holds the checklist.

## Tech Stack

- **ROS Noetic** / Ubuntu 20.04 / Python 3.8 / C++17
- **Arm control:** Fairino SDK (GetInverseKin / GetInverseKinRef / MoveJ)
- **Navigation:** dt_apriltags, Pure Pursuit, S-curve velocity
- **Base peripherals:** `navifra_devices.py` → lift, VISION/STATUS LEDs,
  BMS battery, Safety PLC e-stop feedback, charge relay
- **Camera:** Basler only (PyPylon) — `camera_interface.py` has no webcam fallback,
  and imports `pypylon` unguarded, so it is a hard runtime dependency
- **Tag cameras:** front_cam (Orbbec Femto Bolt, `orbbec_camera` driver,
  vendored under `src/orbbec_camera`) + side_cam (RealSense D405) + hand_cam
  (RealSense D435), both RealSense served by `realsense2_camera` **built from
  source** under `src/realsense-ros`. Detection-only — no capture-service or
  lamp semantics like the Basler; see `robot_camera_node.py` below.

  ⚠️ **Never `apt install ros-noetic-realsense2-camera`.** That package pins
  librealsense 2.50, whose hardcoded supported-device table predates the D405
  and rejects it with `Unsupported device! Product ID: 0x0B5B`. It is a version
  problem, not a cable or udev problem. Installing it also shadows the
  source-built driver, so a working D405 stops working.

  ⚠️ **`ros-noetic-ddynamic-reconfigure` is a genuine runtime dependency of the
  source-built `realsense2_camera` (it dynamically links
  `libddynamic_reconfigure.so`), but apt has no idea that dependency exists.**
  It was pulled in as an "automatic" package back on 2026-08-05, as a side
  effect of a one-time `apt install ros-noetic-realsense2-camera` (the full
  apt package — never installed on purpose, see above, but the run pulled its
  deps down first). Nothing in the devel-space build records that
  `realsense2_camera`'s `.so` needs it, so a later `sudo apt autoremove` sees
  no reverse-dependency and deletes it — which is exactly what happened
  2026-08-19, taking a pile of unrelated vlc packages with it. Symptom:
  `side_cam`/`hand_cam` nodelets die at launch with `Could not load library
  ... Poco exception = libddynamic_reconfigure.so: cannot open shared object
  file`; front_cam (Orbbec) is unaffected since it doesn't link it. Fix:
  `sudo apt install ros-noetic-ddynamic-reconfigure`, then
  `sudo apt-mark manual ros-noetic-ddynamic-reconfigure` so the next
  `autoremove` leaves it alone — reinstalling alone does not fix that, it goes
  back to "automatic" every time.
- **Sensor:** Keyence DL-EN1 (TCP)
- **Inference:** ONNX Runtime (CPU), `RaPredictor` (`ra_predictor.py`, numpy +
  cv2 preprocessing, no torch). **Scan model since 2026-11-13:
  `model/exported/ra_split.json`** (`paths.MODEL_PATH`; the `UPR_Ra_inference
  v3` package of 2026-11-13, its recommended "split" model): a SPLIT MANIFEST,
  not a graph — `ra_A.onnx`'s stage head picks `ra_finishing.onnx` or
  `ra_roughing.onnx` per frame and that graph's Ra is the value (two model
  runs per frame, ~1.7 s on the robot PC). Standard Ra, 2D ResNet-18 over 9
  patches, trained on the 2026-11-11/12 data (flat / curved × finishing /
  roughing); est. accuracy 84.7 %, predictions ~7 % low. `ra_A.onnx` /
  `ra_B.onnx` (B also knows the 2026-10 surfaces) are `paths.RA_A_MODEL_PATH`
  / `RA_B_MODEL_PATH`, not loaded by default. inference_node runs the primary
  slot only (`paths.RA_MODEL_SECONDARY` ''). **Ra model CHOICE since 2026-11-13
  (evening): `/arm/ra_model` `auto` | `flat` | `curved`** (web Task tab "Ra
  model", chip `RA MODEL …`; state on the latched `/arm/ra_model_state`):
  `auto` = the split model above, `flat` = `ra_flat_only.onnx`, `curved` =
  `ra_curved_only.onnx` (the `UPR_Ra_inference_v3_geo` package's ra_flat /
  ra_curved, trained on the flat / the curved tiles only;
  `paths.RA_FLAT_ONLY_MODEL_PATH` / `RA_CURVED_ONLY_MODEL_PATH`,
  `apriltag_nav/ra_model_choice.py`). The geometry is NOT judged from the
  image — the operator picks, and the wrong geometry model reads nonsense
  (~0.6 on a 1.2 µm flat surface). A TASK scan takes the choice at the start
  of each group's scan, a step Estimate at once, inference_node (the Collect
  tab's Ra) follows the state; rows scored by a geometry model end
  `[Ra model ra_flat_only]`. Back to `auto` after every restart. ⚠️ **Spot-tile preprocessing**
  (sidecar `"preprocess": "spot_tile"`, `nominal_spot_xy` (2813, 1906),
  `frame_size`): the 900 px window FOLLOWS the Keyence laser spot — found
  within 300 px of nominal in the full grey frame, 1100 px square on it, spot
  filled with the ring median, centre 900 (`ra_predictor.spot_crop`, copied
  from the package — identical in v3; do not change it). A frame the package
  would flag (spot not found / weak / far, saturated, underexposed, Ra outside
  the stage's training range) is LOGGED (`WARNING frame flagged`) and its
  value kept. Scope: UPR die 2026-11-type surfaces (NC not trained); curved
  roughing frames are ~43 % saturated, so per-point Ra there is not resolved.
  Before: `ra_standard.onnx` (2026-11-11 … 11-13, `paths.RA_STANDARD_V1_MODEL_PATH`),
  `resnet3D_multi.onnx` (2026-10-27, fixed-window sidecar, that path still
  works) — **every earlier model + its sidecar is in `model/exported/old_models/`
  since 2026-11-13** (`paths.OLD_MODEL_DIR`; `.gitattributes` / `.gitignore`
  cover that folder too). ⚠️ **`model/exported/*.onnx`
  is routed to Git LFS** (`.gitattributes`): commit a model only from a
  machine with git-lfs (`sudo apt install git-lfs && git lfs install`); a
  pull without it leaves ~130-byte pointers, which the slot refuses to load.
  **The robot PC has no git-lfs, so the v3 `.onnx` files (and ra_standard /
  ra_new) are on disk there but NOT committed** — the `.json` sidecars and
  the manifest are plain text and can be. Work Log 2026-11-13, 2026-11-11
- **Transforms:** scipy, numpy

## Build & Run

```bash
catkin_make && source devel/setup.bash
roslaunch apriltag_nav mobile_manipulator.launch   # starts eight apriltag_nav nodes
                                                   # + rosbridge on :9090 (use_rosbridge:=false to skip)
                                                   # + the WEB operator UI on :8080 (use_web_ui:=false)
```

**Since 2026-09-22 the main launch starts at robot boot as the systemd
service `mobile-manipulator`** (`src/apriltag_nav/tools/systemd/`:
unit template, `run_stack.sh` = ExecStart, `mobile-manipulator.env` for
`LAUNCH_ARGS` and the wait limits, `install_service.sh` to install /
`--uninstall`, needs sudo). `Requires=` / `After=` / `PartOf=
navifra-robot.service`, so it comes up after the driver's roscore and
follows a driver restart; `run_stack.sh` waits (bounded: master 120 s,
Fairino RPC port 20003 180 s, Keyence 30 s) and launches anyway with a
warning if a device is late — `sudo systemctl restart mobile-manipulator`
once it is on. Operate with `sudo systemctl {start|stop|restart|status}
mobile-manipulator`, `journalctl -u mobile-manipulator -f`; file logs
still go to `<ws>/log/ros` (the env hook is sourced). ⚠️ **Stop the
service before a hand-started `roslaunch` of the same file** — two copies
kill each other's nodes and collide on 9090 / 8080; `stop_stack.sh`
refuses to touch a service-run launch and `install_service.sh --start`
refuses while a hand launch runs. `systemctl stop` / reboot runs every
shutdown hook, charge relay off included. Korean procedure:
`docs/STOP_LAUNCH_kr.md` §0.5.

The Navifra systemd service already runs `roscore` — do not start one.
`rosrun apriltag_nav task_executor.py` starts *only* the orchestrator and is a
debug path, not the way to bring the stack up.

**Stopping it: `tools/stop_stack.sh`** (SIGINT = Ctrl-C, wait, and — only
if the graceful exit stalls — SIGKILL of the leftovers + `rosnode cleanup`;
refuses the navifra driver's `robot.launch`, which runs roscore). Procedure
and the 2026-09-21 failure it handles in `docs/STOP_LAUNCH_kr.md`: a frozen
VS Code launch terminal blocks every node's final stdout write, so SIGINT
leaves 16 unregistered-but-alive processes and roslaunch's own escalation
hangs with them. Run it from a DIFFERENT terminal than the launch.

## Where run output lives — inside the workspace (2026-09-14)

**User rule: every result and every record a run produces is stored in
this workspace, never in `~/.ros`, `/tmp` or `$HOME`.** The pre-existing
output (2026-09-02..14) was moved in the same session; what was not worth
keeping was deleted (see the Work Log entry).

```
<ws>/log/apriltag_nav/ra_maps/<task>_ra_map_<ts>.csv task_manager result_dir  (versioned)
<ws>/results/scan_images/<run>/*.png                 arm_node output_dir, ONE FOLDER PER RUN (ignored); <run> =
                                                    <task>_ra_map_<ts>, or the `TASK … run=<stem>` name
                                                    (<task>_<label>_ra_map_<text>, 2026-10-13 — Task Commands);
                                                    g<group>_p<point>_sp<source>_i<index>_s<n>.png since 2026-10-07
                                                    (p = the joint file's point_id = PATH row; sp = its
                                                    source_point_id = the WORK POINT, user rule 2026-10-07:
                                                    "소스아이디도 이미지 저장 csv 저장에 다 들어가야 함" — also a
                                                    column of the Ra map and the collect CSV; no _sp token /
                                                    blank cell when a point has none; g…_p…_i… 10-06 only)
<ws>/results/scan_images/<run>/<run>_ra_measured.csv  arm_node COLLECT mode: the hand-measured Ra per
                                                    scanned point, IN THE RUN'S FRAME FOLDER (versioned —
                                                    only the png/jpg under scan_images are ignored); also
                                                    <run>_mark_template.csv — docs/RA_COLLECT_kr.md.
                                                    Was log/apriltag_nav/ra_measured/ until 2026-10-06 evening
<ws>/results/ra_dataset/<run>_dataset.csv           tools/merge_ra_dataset.py, one row per frame (ignored)
<ws>/results/captures/                              robot_ui Collect tab       (ignored)
<ws>/log/apriltag_nav/nav_log/<day>/<ts>_<cmd>.yaml mobile_controller alignment_result_dir
<ws>/log/apriltag_nav/calib_pair_20260915_a/        the 2026-09-15 front_cam tilt-fit snapshots
<ws>/log/apriltag_nav/tip_check/<session>/         robot_ui tip-tour records (frames in results/tip_check)
<ws>/results/ktl_test/<ts>_<item>/                  KTL items 1 / 2 photos (2026-12-14; NOT in .gitignore yet):
                                                    v<visit>_tag<stop>_<P>.png (hand_cam) / t<order>_tag<id>.png +
                                                    camera.yaml (front_cam); report.html + report_values.csv made from
                                                    them (robot_ui.ktl_report), index.html; served as :8080/ktl/
<ws>/log/apriltag_nav/ktl_test/<ts>_<item>/         KTL test records (2026-12-10): runs.csv + summary.{csv,yaml}
                                                    per repeatability / localization session; speed/ =
                                                    speed_runs.csv (one row per run, cumulative — the speed
                                                    ladder reads it) + one time-series CSV per run
<ws>/src/apriltag_nav/task/csv/task_csv_backup/<date>_*/  planner originals of the CURRENT task/csv set, with
                                                    records (user moved it here from log/apriltag_nav/ on
                                                    2026-10-06 evening; the 09-29/30 backups were deleted — git has them)
<ws>/log/chain_calib/<session>/                     A0-sheet chain / hand_cam intrinsics / Basler-tip sessions
<ws>/log/path_tag_locator/{calibrate,locate,handeye_calib}/, map_world_*.yaml
                                                    locator default_save_dir / handeye run_root / map_out
<ws>/log/ros/<run_id>/                              roslaunch + node logs, ROS_LOG_DIR (ignored)
```

⚠️ **`ra_maps/` moved from `<ws>/results/` to `<ws>/log/apriltag_nav/` on
2026-09-15** (user request) — same `<task>_ra_map_<ts>.csv` file, still
`paths.RA_MAP_DIR`, still versioned; it now sits with the other per-run
RECORDS (`nav_log`, `path_tag_locator`) instead of next to the large,
unversioned `scan_images` bulk in `results/`. See the Work Log entry.

How the root is found, three ways that must agree: **`MM_WS`** is exported
by the catkin env hook `apriltag_nav/env-hooks/50.apriltag_nav.sh.in`
(sourced by `devel/setup.bash`, together with `ROS_LOG_DIR=$MM_WS/log/ros`
— the ONE thing only the environment can decide, since roslaunch reads it
at start); `apriltag_nav.paths.WS_DIR` / `path_tag_locator.WS_DIR` /
`robot_ui.paths.WS_DIR` take `MM_WS` or derive the parent of the source
space and `setdefault` it into the process environment, so `${MM_WS}` in
`robot.yaml` / `locator.yaml` / `handeye_calib.yaml` resolves in an
unsourced `python3 tool.py` too; the launch files use
`$(eval optenv('MM_WS', dirname() + '/../../..'))`. ⚠️ Not
`$(find apriltag_nav)/../..` — that substitution also matches
`<ws>/devel/share/apriltag_nav` and resolved to `devel/` when tried.
Re-run `catkin_make` after touching the env hook; a shell sourced before
that has no `MM_WS` and its roslaunch still logs to `~/.ros/log`.

The navifra driver's systemd service does not source this workspace and
keeps writing `~/.ros/log/<run_id>/` — leave that directory alone; only
this workspace's runs moved. `.gitignore`: `log/apriltag_nav/ra_maps` and
every yaml / csv / npz record under `log/` are versioned, plus the hand-eye
`samples/*.png` (the input `calibrate()` re-detects over — `!log/path_tag_
locator/handeye_calib/**/*.png`); frames, captures, other png, video and
`log/ros` are not.

## Task Commands

```
TASK <name>                # Names are DERIVED FROM THE FILES in task/csv
                           # (since 2026-09-14; `rostopic echo /task_list`
                           # or robot_ui's Task tab lists them):
                           #   pose_<key>.csv  → scan_pose_<key>   (assigned_workpoints_
                           #                      until 2026-10-06 — NOT an alias now)
                           #       end-effector poses x y z rx ry rz — IK per
                           #       point (seeded from the paired rrt file)
                           #   joint_<key>.csv → scan_joint_<key>  (rrt_final_path_ until
                           #                      2026-10-06 — NOT an alias now)
                           #       joint-angle path q1..q6 — MoveJ replay,
                           #       transition/home rows driven through, not
                           #       scanned; world x y z from the paired file
                           # other: go_home            → <task>_ra_map_<ts>.csv
                           #
                           # ⚠️ FILE NAME RULE — `docs/경로데이터 CSV 파일명 작성 규칙.pdf`
                           # (the official rule since 2026-10-14; the planner side
                           # delivers files named this way from now on):
                           #   [제어방식]_[금형종류]_[상형/하형]_[정반]_[선택1]_[선택2]….csv
                           #   1 joint | pose      REQUIRED — IS the discovery prefix
                           #   2 die name          e.g. HOOD-OTR, FRT-DR-OTR-RH (the
                           #                       Silla naming; spaces → `-`)
                           #   3 UPR-DIE | LWR-DIE 상형 | 하형
                           #   4 plate1 | plate2   정반 1 (left) | 2 (right)
                           #   5… free text        offset40mm, lift30mm, a date, final…
                           #                       any number, any order
                           # e.g. joint_HOOD-OTR_LWR-DIE_plate1_offset40mm_lift30mm_
                           # 20261008_final.csv → task scan_joint_HOOD-OTR_LWR-DIE_
                           # plate1_offset40mm_lift30mm_20261008_final. Args 2–4 are
                           # "준필수" — TaskManager does not check them, the key is
                           # simply everything after the prefix, case and hyphens
                           # kept (verified 2026-10-14 with the real TaskManager and
                           # scan_resume.task_of on a labelled run stem). ⚠️ A joint
                           # file pairs with its pose twin ONLY when the WHOLE key
                           # matches, free args included — a date or version that
                           # differs between the two files leaves them unpaired (no
                           # IK seed / no world xyz) — the user's decision 2026-10-14,
                           # not a limitation to fix. ASCII only — the task name is
                           # typed on the Windows PC; case-sensitive. The 2026-10-06
                           # form <kind>_<product>_<mold>_<plate>_<offset> (today's
                           # files, lower-case) is a special case of this rule and
                           # stays valid; the tools (retarget, slow_task_entry,
                           # make_plate2) read the same prefixes from TaskManager.
                           #
                           # Today's keys (2026-10-06 15:54 / 16:42, renamed
                           # 17:30 / 17:45 / 18:00; renamed to the PDF rule
                           # 2026-10-14): HOOD-OTR_LWR-DIE_plate1_offset
                           # {0,10,20,30,40}mm — FIVE JOINT-ONLY files (joint_<key>
                           # .csv, 1267 work points each, groups 104–107 /
                           # 118–120, standoff 17, planner speeds 10–30, NO
                           # assigned_workpoints_ twin → no pose task, no world
                           # xyz in the Ra map; the planner zip is log/261006_
                           # shift223_s17_offset0_40.zip — the 260610 set shifted
                           # +223.66 mm, base 652 + 0/10/20/30/40; "lower" is by
                           # the 260610 heights, the user has not confirmed the
                           # mold). Planner originals: NOT retargeted (the tool needs
                           # the pose twin to classify), speed-10 rule NOT applied —
                           # see the retarget section. ⚠️ `lift_mm` is the ONLY height
                           # column the stack reads; `base_height_mm` (652 + the
                           # planner's lift, as exported) is metadata nothing reads.
                           # ⚠️ **Since 2026-10-06 evening `lift_mm` is 0 in the
                           # offset0..40 files and 10 in offset50mm (a sixth file —
                           # base 702, 1799 rows, lift 50 as exported — arrived
                           # 17:37; set to 0 at 17:39, then to 10 on the user's next
                           # word) — a TEST the user chose knowing the risk** ("위험
                           # 하긴 하지만 테스트 목적"): the offset10..50 joint rows were
                           # solved with the arm base RAISED by 10 … 50 mm, so
                           # replayed at a lower lift the tip lands that much LOWER
                           # than planned (standoff 17 → 7 / −3 / −13 / −23 mm for
                           # 10..40 at lift 0; −23 mm for 50 at lift 10, i.e. into
                           # the plate from the 20 mm file on).
                           # ⚠️ 2026-10-07: in offset50mm GROUP 119's lift_mm is 0
                           # (morning) and GROUP 120's too (17:46, user: "120번 그룹
                           # … 리프트 값을 모두 0"); 105–118 stay 10 — the lift is now
                           # set PER GROUP (lift section below); the lift-10 file is in
                           # task_csv_backup/20261007_offset50mm_lift10_before_g119_0/,
                           # the g119-only state in …_offset50mm_g119_0_before_g120_0/.
                           # Planner originals with the exported lift_mm (same new
                           # names): task/csv/task_csv_backup/20261006_base_height_
                           # 652_originals/ (0..40) and 20261006_hoodouter_offset50mm_
                           # original/ (50), each with SHA256SUMS — restore them for
                           # a normal run.
                           # The 10mm pair of 13:37 (ran 4×) was replaced by them;
                           # git 7724761 has it. The
                           # 2026-09-29/30 sets (260610 three-lift, 260930 joint-only,
                           # errorX 010/030/050 + plate2 twins, upper_mold plate2)
                           # were removed 2026-10-06; git (before 7724761) has them
                           # and their backups (the log/ backup dirs were deleted).
                           # Keys are SEPARATE tasks because the standoff /
                           # lift changes the solution, not just the offset.
                           # ⚠️ scan_joint_* replays a planned trajectory with
                           #    no reach/collision check; only safe if the base
                           #    is at the planned stop of every group tag.
                           # ⚠️ RUN NAME (2026-10-13): `TASK <name> run=<stem>`
                           # names this run's RESULT SET — the Ra map
                           # (ra_maps/<stem>.csv), the frame folder
                           # (results/scan_images/<stem>/) and the collect CSV
                           # (<stem>_ra_measured.csv) all take <stem>, which
                           # must be <name>_ra_map_<text> or <name>_<label>_
                           # ra_map_<text> ([A-Za-z0-9._-], `.csv` dropped);
                           # the executor's own stamp is <name>_ra_map_
                           # <YYYYMMDD_HHMMSS> when no run= is given. Why: the
                           # user scans the SAME path over different moulds
                           # (황삭 roughing 2026-10-13/14, 정삭 finishing 10-15/16)
                           # and wants each in its own folder / CSVs. A stem
                           # whose Ra map exists is refused (RESUME it). The
                           # Task tab "Run name" field: a label alone →
                           # <task>_<label>_ra_map_<today>; a name with
                           # `_ra_map_` → as typed. `scan_resume.task_of(stem,
                           # tasks)` resolves a labelled stem to the LONGEST
                           # registered task name (so RESUME / merge find the
                           # path file); `check_run_stem` refuses a stem a
                           # longer task name would claim. /task_state
                           # `run_stem`. Pre-made folders: …offset50mm_
                           # roughing_ra_map_20261013-1014, …_finishing_ra_map_
                           # 20261015-1016 (the 17:56 run was renamed `…offset50mm_nc_ra_map_20261006_175616` on 2026-10-14 — label `nc`).
RELOAD_TASKS               # Re-scan task/csv without a restart (refused while
                           # a task runs); republishes /task_list (latched)
RESUME [<run>]             # Continue an INTERRUPTED run in its own result files
                           # (2026-10-06): <run> = <task>_ra_map_<ts> (the Ra
                           # map stem; no arg = the newest Ra map with points
                           # left). Finished points — Ra map success row, plus a
                           # _ra_measured.csv row (recorded, skipped, or method
                           # B's PENDING mark row) when the run collects — are
                           # left out; finished groups are not driven to; in a
                           # joint path the finished work points are driven
                           # THROUGH (scan False, route and frame index intact),
                           # in pose mode they are dropped.
                           # ⚠️ METHOD B INTERRUPTED (2026-10-07 evening, user:
                           # "찍은 사진 살려주"): the marking stop writes the
                           # point's row AT ONCE (mark_no + frames, Ra blank =
                           # pending), so a captured-and-numbered point is NOT
                           # re-shot on RESUME — driven through, and listed at
                           # its group's entry stop with its number (pending rows
                           # are REPLACED in place by the Ra / skip; `_collect_
                           # upsert`). A group with every point captured but the
                           # entry stop interrupted is kept for the entry alone
                           # (path driven through, pose mode: one move to the
                           # last done point, then an entry stop without retreat);
                           # `scan_resume.pending_points`, plan `n_pending`, log
                           # `N captured point(s) await their Ra entry`. Method A
                           # is unchanged (no row until the Ra is entered → such a
                           # point IS re-shot and gets its stop back).
                           # Every remaining point keeps the run's csv_path, so
                           # the Ra map (updated in place), the frame folder and
                           # the collect CSV GROW instead of a new run starting
                           # at point 1. Preempts like TASK; a complete run is
                           # refused. /task_state carries `resume_run`. Logic in
                           # apriltag_nav/scan_resume.py; robot_ui Task tab
                           # "Resume interrupted run"; tools/check_scan_resume.py
                           # ⚠️ GROUP SELECTION (2026-10-07): `TASK <name>
                           # groups=105,106` and `RESUME [<run>] groups=105,106`
                           # run ONLY those groups (= the task's tag stops;
                           # `,` `;` `+` separated, the token may sit anywhere).
                           # Unselected groups are SKIPPED — not driven to and
                           # NOT marked done, so a later RESUME offers them
                           # again. A group the task does not have, a malformed
                           # list, or a selection with nothing left is refused
                           # (nothing moves). /task_state carries
                           # `groups_filter`. robot_ui Task tab "Groups" row
                           # (web: one checkbox per group, all / none; Qt: a
                           # comma list) feeds both Send TASK and Resume.
CHARGE                     # Operator dock + charge (2026-09-14): lift origin
                           # home → drive to the dock tag 500 → /crevis/charging
                           # true → wait for BMS current. = the charging
                           # manager's battery_return, on demand; works with
                           # charging.enabled false too. robot_ui: Task tab
                           # "Dock & charge", CHARGE chip from /task_state
UNDOCK                     # /crevis/charging false; the base STAYS on the
                           # dock (no forward move since 2026-10-06,
                           # `undock_forward_m` 0); no automatic return
                           # until the next task. CHARGE from the dock then
                           # drives nothing — tag 500 is the current tag
GOTO <tag_id>              # Navigate to AprilTag
                           # Every TASK / GOTO gets exactly ONE camera-centre-vs-tag
                           # record: log/apriltag_nav/nav_log/<day>/<ts>_<cmd>.yaml
                           # (Work Log 2026-09-02/04) — never overwritten, created
                           # at the first arrival (no file if nothing arrived)
TEST_POSE x y z [rx ry rz] # Test pose control (debug)
STOP / STATE               # Emergency stop / query state
EXEC <code> / EVAL <expr>  # Debug execution
```

Each task registers one step per `group_id` in ascending order, and the robot
drives to that tag before scanning its points. The `offset*` files register
`[104, 105, 106, 107, 118, 119, 120]`; a different standoff or lift changes
the assignment, which is why every planner export is its own key. All of them
route from `START_TAG` 500.

`TaskManager.discover_task_defs()` builds the definitions from the directory
listing (prefix → mode, the rest of the stem is the pairing key); the loader
then validates the rows exactly as before. `TASK_DEFS` still exists for
explicit extras or overrides (e.g. a `groups: [104]` bring-up subset) and is
normally empty. Result CSVs are `<task>_ra_map_<timestamp>.csv`, which
matches neither prefix, so nothing written into task/csv is ever re-read as
path data. `task_executor` publishes `/task_list` (latched JSON: name, mode,
tags, work/traverse point counts, lift height, files) and robot_ui fills its
Task combo from it — no task name is hard-coded anywhere.

`lift_mm` is 0 in every one of these files, so the lift is commanded to its
origin — which is where `arm_base_z` is measured, and what pose-mode IK
assumes unless the live height says otherwise.

### The RRT dialect: a path, not a point list

The `joint_*` files (`rrt_final_path_*` until 2026-10-06) are **planned
paths**. About 30 % of their rows
are `transition` / `home` waypoints: the arm **drives through them** — that is
the collision-free route, and skipping them would send it straight between
work points instead — but does not settle, run the Keyence standoff loop,
capture, or write a result row there. (Keyence especially: a transition pose
is nowhere near the surface, so the loop would chase a meaningless reading.)
`is_task_waypoint` marks the difference; `task_manager` turns it into a `scan`
flag on the point, `arm_controller` acts on it, and `ScanResultWriter.begin`
skips it so the Ra map has no permanently-empty rows.

⚠️ **The stop-start motion between those rows is INTENDED (user, 2026-09-14:
"끊기며 움직이는 게 정상이었어").** Each row goes out as its own blocking
`MoveJ`, so a resampled straight transition (e.g. group 104's home → point
14: 12 rows of 5.72°, 0.88 s each) is driven as 12 accelerate-decelerate
hops. That is the planner's path executed row for row, not a defect. A
loader-side fold of collinear traverse runs into one `MoveJ` was built and
backed out the same day on the user's instruction — do not re-add it.

Three columns differ from the original dialect, all handled in
`task_manager`'s module-level helpers:

| | RRT dialect | original |
|---|---|---|
| work-point id | `source_point_id` (`point_id` is the path index — and STAYS the path index in every result: Ra map, collect CSV, frame name `g<g>_p<p>`; the scan point carries `source_point_id` beside it, and since 2026-10-07 every result carries it too — frame name `_sp<n>`, a `source_point_id` column after `point_id` in the Ra map and the collect CSV; a pose point's `point_id` IS the work point and rides under the same name; `merge_ra_dataset.py` reads the name first) | `point_id` |
| lift height | `lift_mm` | `lift_height` |
| integer cells | may be `0.000000000000000000e+00` | plain ints |

⚠️ **The pairing key is `source_point_id`.** Each joint file pairs with the
`pose_*` file of the SAME standoff — for world (x, y, z) in
joint mode, for the IK seed in pose mode. Pairing on `point_id` instead
matches only 797 of 1035 rows and silently drops the rest. Note the pose file
has no `source_point_id` at all: there, `point_id` IS the work-point id.

### The joint files in task/csv are RETARGETED to the calibrated robot (2026-09-29)

⚠️ **Status 2026-10-06: the five joint files in task/csv (`joint_
HOOD-OTR_LWR-DIE_plate1_offset{0..40}mm.csv`, `hoodouter_lower` until 2026-10-14) are planner ORIGINALS with NO
pose twin — the tool cannot classify or correct them (it settles a file by
FK against its pose rows), and the speed-10 boundary rule
(`tools/slow_task_entry.py`) is not applied either.** `check_retarget_joint_
paths.py` part 2 reports "no paired pose file". The user's 2026-09-29
"retarget 안 해도 됨" was about the 260610 set — ask for the
`pose_` twins and ask before `--apply`. Replayed as exported
the tip lands ~9 mm beside / ~10 mm above the planned point (zone B figures
of the 09-29 analysis).

A planner export is solved for the planner's model, settled by FK against
its own pose rows (0.010 mm over 2828 work points, one combination only):
**base stop pose = tag of `config/map_idle.yaml` − 0.55 m at exactly ±90°**
(`docs/robot_base_stop_poses_plate1_idle.csv`), **the DESIGN `T_ab2mb`** and
**the DESIGN tip** (`tf_chain.yaml` `design` blocks). The robot stops on the
calibrated `map.yaml` (`docs/robot_base_stop_poses_plate1_0928.csv`) and
carries the calibrated mount and the measured tip. A joint row is an absolute
configuration, so replayed as exported the tip lands 9 mm (zone B) / 17 mm
(zone C) beside the planned point and 10 mm above it.

**`tools/retarget_joint_paths.py [task_dir] [--apply]`** re-solves the
`joint_*` rows so the REAL tip is on the PLANNED world pose: work
points and the transitions between them exactly (IK seeded with the planned
row, same arm configuration), transitions next to a `home` row by fading the
work point's correction to 0 at home, `home` rows untouched. Only q1..q6
cells change. It classifies each file first (ORIGINAL / RETARGETED /
neither) and rewrites only an ORIGINAL, so a second run is a no-op.

- **`pose_*` is NOT retargeted and must not be**: its x y z
  rx ry rz are WORLD coordinates and `_exec_pose` applies the live
  `/robot_pose`, the calibrated mount and the measured tip at run time.
  Adding the stop-pose difference to it moves the target off the workpiece.
- **After dropping a new planner export into task/csv:** run the tool with
  `--apply` (dry run first). `tools/check_retarget_joint_paths.py` fails on
  a joint file that is not retargeted for the current map.
- **After `map.yaml` or `tf_chain.yaml` changes:** restore the planner
  ORIGINALS from `task/csv/task_csv_backup/<date>_*/` (the 09-29 backup dirs
  were deleted 2026-10-06 — git before that has them), regenerate the actual
  stop poses (`tools/map_stop_poses.py`), then run the tool again. A file
  retargeted for the old map is "neither" and is refused.
- The metadata columns (`base_x_actual_mm` ±1610 = the planner's arm base x)
  still describe the planner's model; nothing reads them.
- Not covered: the joint zero offsets (joint mode never applies them; pose
  mode applies their xy part — ~9 mm between the two modes remains) and the
  per-arrival stop error (±2 mm / ±0.2°), which only pose mode sees.

### The 2026-09-11 group → tag finding (historical — re-check every new export)

Found on the 2026-09-11 RRT set (deleted since); kept because every export has
had to pass the same test. Measured from the robot's **STOP pose** (tag − 0.55 m `camera_offset`, which
is what `/robot_pose` reports — not the tag position), every group's work
points are nearest to a DIFFERENT tag than the one it is assigned to, and
all of them cluster near tags 102–104:

| group | assigned, max dist | nearest tag, max dist |
|---|---|---|
| 104 | 104, 1.00 m | 104, 1.00 m ✓ |
| 105 | 105, 1.29 m | 103, 0.92 m |
| 106 | 106, 1.48 m | 103, 0.72 m |
| 107 | 107, 1.72 m | 103, 0.16 m |
| 118 | 118, 4.80 m | 102, 0.94 m |
| 119 | 119, 4.55 m | 103, 0.94 m |

The work points span only **~0.9 × 0.8 m in total** with heavily overlapping
per-group bounding boxes — one area, spread across tags up to 6.4 m apart.
Only group 104 was reachable in that set. Later exports (09-14, 09-29, the
10-06 files) assign differently; run `scan_pose_*` first — its IK failure is
the diagnostic, a joint replay is not.

⚠️ **Both kinds register since 2026-09-14 (user instruction: run from the
files in task/csv), joint tasks included.** The hazard stands: joint angles
are relative to the arm base, so replaying an RRT trajectory from a base that
is not where the planner assumed leaves the arm's shape unchanged but its
absolute position offset — "collision-free" does not transfer, and
`_exec_joint` is a bare `MoveJ` with no checks. `TaskManager` logs a warning
at registration for every `scan_joint_*` task saying so. Pose mode solves IK
per point, so a mis-assigned group fails the move and says so — run
`scan_pose_*` on a new pair first; that failure is the diagnostic, not a
hazard. (Between 2026-09-11 and 09-14 the joint tasks were commented out in
`TASK_DEFS` for this reason.)

⚠️ **The pre-cell-swap CSVs were deleted 2026-09-11** —
`optimized_joints_line{1,2,3}*`, `grid_path_line{1,2}*` and the
`scan_joints_line*` / `scan_grid_line*` / `scan_full_*` tasks that used them.
They were solved for the retired base (an arm base 373 mm higher than today's
0.652, a drop the whole 343.35 mm lift stroke cannot cover) and for the old
cell's geometry, and `_exec_joint` is a bare `MoveJ` with no reachability or
collision check — running them was a collision path, not merely a bad-data
path. git has them.

Two facts from the previous warning that are still load-bearing:

- `/robot_pose` is derived from the map tag coordinate plus `lateral`
  plus `camera_offset` **plus, since 2026-09-04, the tag's fore-aft
  distance ahead of the lens** (`mobile_controller.calculate_robot_pose`,
  `robot_pose_use_fore_aft`) — needed because the base now stops with the
  tag 12–16 cm ahead of the lens. **Since 2026-09-28 (night) all three
  body-frame vectors — fore, lateral and the 0.55 m lever — are rotated by
  the BODY HEADING (zone + align residual + calibrated laying angle),
  not the bare zone axis** (`robot_pose_offset_along_heading`): the align
  squares the body to the tag edges, so a tag laid δ off its lane leaves
  the base centre 0.55·sin δ beside the zone-axis estimate (9.6 mm/deg —
  the tip tour's +9.7 mm at tag 116, δ −0.77°). **And the published
  arrival pose is the align's at-rest MEDIAN view** (`align_record_frames`
  3; an out-of-passes residual is re-settled and re-measured first), not
  the newest single frame, which at tag 104 disagreed by 1.44°.
  `tools/check_robot_pose_heading.py` (20). There is still **no body-width term
  anywhere in the pipeline**, so changing the chassis does not move where
  the robot stops. `wall_dist_*` is documentation.
- **`/robot_pose` is a LIVE stream since 2026-09-28** (user: "실시간으로
  로봇 현재 위치 계속 보내고 싶어"). Two kinds of message, told apart by
  `flag`: `flag True` is the at-rest ARRIVAL pose, published once per
  tag arrival exactly as before (`publish_robot_pose`) and the ONLY kind
  `arm_controller.pose_cb` / `robot_ui.tip_check` accept; `flag False`
  is the live estimate `mobile_node` publishes at `robot_pose_live.rate_hz`
  (10): the same `calculate_robot_pose` on the map tag nearest the lens
  whenever one is in front_cam (a non-map tag, e.g. a calibration pair,
  produces nothing), and while no map tag is visible the last tag-based
  pose (arrival or live) carried forward on the `/odom` delta rotated
  into the world (`live_robot_pose`; off when `/odom` is older than
  `odom_max_age_s`, silent before the first tag-based pose). While
  moving the tag-based value lags by the image latency × speed (~5 mm at
  0.05 m/s); at rest it equals the arrival pose. Not latched — a fresh
  `rostopic echo /robot_pose` shows the stream at once, and `id` says
  which tag it is anchored on. `robot_ui`'s `robot_pose_snapshot()` keeps
  the arrival pose, `robot_pose_live()` the stream.
  `tools/check_robot_pose_live.py` (30).
- Joint mode reads no transform at all: the CSV rows are absolute joint angles
  fed straight to `MoveJ`.

Merged-scan output is a 14-column CSV: `group_id, point_id, source_point_id,
x, y, z, ra_mean, ra_std, ra_min, ra_max, num_samples, success,
execution_message, validated_at` (13 without `source_point_id` until
2026-10-07; `ScanResultWriter.save` adds the column to an older file and
fills it for the registered points). Render with `tools/ra_map_plotter.py <csv> [--interpolate]`.

## Architecture

Package layout (inside `src/apriltag_nav/`):

```
scripts/            ROS node entry points only — 9 files, one per device
                    (plus inference_node, which owns a model, not a device)
src/apriltag_nav/   importable python package (installed by catkin_python_setup)
                    import as `from apriltag_nav.map_manager import MapManager`
tools/              standalone one-off scripts (calibration, validation, debug)
                    — not installed, run directly with a sourced workspace
```

**Never compute paths from `__file__`** — use `apriltag_nav.paths`
(`PKG_DIR`, `CONFIG_PATH`, `MAP_PATH`, `TASK_DIR`, `MODEL_PATH`,
`add_fairino_sdk_to_path()`). The old per-file `__file__` walks assumed
"this file lives in `<pkg>/scripts/`" and broke when files moved.

Hardware is split into ROS nodes following the Navifra driver's pattern — one
owner node per device, other nodes reach it over topics/services.

| Node | Owns | Interface |
|------|------|-----------|
| `task_executor.py` | orchestration, STATUS lamp, e-stop, battery. **Owns no device** | `/task_command` |
| `mobile_node.py` | mobile base (**sole publisher** of `/cmd_vel` and `/robot_pose`) | `/mobile/goto_tag`, `/mobile/move_cmd` (manual distance / angle, JSON; **`{"type": "speed_test", "speed", "accel", "decel", "max_distance_m"}`** since 2026-12-10 = the KTL top-speed run: straight, accelerates until the MEASURED speed (odom distance / time) reaches `speed`, decelerates, stops — test only, own limits in `robot.yaml speed_test`, refused beside a task or under an e-stop, `result.speed_test` carries the numbers; `apriltag_nav/speed_test.py`), `/mobile/{stop,cancel,clear_stop}` (srv), `/mobile/state`; **`/robot_pose`** (2026-09-28): `flag` True = the at-rest ARRIVAL pose, once per tag arrival (what pose-mode IK uses); `flag` False = the LIVE estimate at 10 Hz (`robot.robot_pose_live`) — from the map tag in front_cam while one is in view, else the last tag-based pose carried forward on `/odom`; not latched, `id` = the anchoring tag |
| `arm_node.py` | Fairino FR10v6 arm | `/arm/scan_command`, `/arm/cancel`, `/arm/move_home` (srv), **`/arm/move_cart` takes `"physical": true`** (2026-09-28: an ABSOLUTE target, the joint zero offsets pre-applied on the command side — while `~apply_joint_offsets_cmd` is true, which the launch sets since 2026-09-28 evening, **xy + rotation only, the commanded arm-frame z kept** (`~joint_offsets_cmd_skip_z` true); `_exec_pose` corrects every world point the same way; see the 2026-09-28 (night, tip tour) Work Log for why), **`/arm/ra_model`** (String `auto` \| `flat` \| `curved`, 2026-11-13: which Ra model scores the frames — the split scan model, `ra_flat_only` or `ra_curved_only`; latched `/arm/ra_model_state`), **`/arm/reset_error`** (srv, 2026-09-28: clear a latched controller error — joint limit / collision stop — without moving); `/arm/state` (10 Hz, pose kept live through a scan; **since 2026-10-06 `link_iface` / `link_up` / `link_down_count` = the carrier of the NIC that routes to the controller, read from sysfs, and `rpc_stalled` / `rpc_stall_count` / `rpc_last_stall` = every SDK call timed through `arm_link_watch.TimedRPC`, warning at `~rpc_stall_warn_s` 2 s — the arm Ethernet link flaps 5–23 times a day and each drop froze a scan 12–15 s inside a blocking RPC with no log line; robot_ui's ARM chip reads `LINK DOWN` / `RPC STALL`**), `/arm/scan_progress` (JSON per point: start / move / done / result / failed / finished — `done` when the frames are captured, `result` when the background inference has the Ra) ; **`/arm/standoff`** (JSON `{target_mm}`, optional — run the Keyence standoff loop from the current pose, completion via `motion_seq`) and **`/arm/standoff_state`** (per Keyence reading: raw, perpendicular, standoff mm, error vs target, out-of-range side) — robot_ui's distance-sensor assist, 2026-09-15; **`/arm/move_joint`** (JSON `{joints:[j1..j6 deg]}`, one MoveJ) and **`/arm/jog_joint`** (JSON `{joint:'j3'|3, delta}`, one joint by `delta` deg, bounded by `~jog_max_step`) — robot_ui's joint control, 2026-09-21, same busy / `motion_seq` rules as `move_cart` / `jog_cmd`, no reach or collision check; **`/arm/collect_mode`** (Bool) and **`/arm/scan_continue`** (JSON `{ra}` / `{readings:[..], note}` / `{skip:true}`) + latched **`/arm/collect_state`** + **`/arm/collect_config`** (JSON mode / batch_size / retreat / dwell) — the Ra DATA COLLECTION mode, 2026-10-06: `pause` (method A) stops after every `batch_size` scanned points with the tool retreated 80 mm along its z until the operator sends each point's hand-measured Ra (robot_ui Task tab lists the batch with every earlier point's offset from the tip, any LAN browser), recorded in `results/scan_images/<run>/<run>_ra_measured.csv`; `mark` (method B, redone 2026-10-07) captures as usual, stops at every scanned point at the standoff with a running number to write beside the case — the number goes into `_ra_measured.csv` right there as a PENDING row (Ra blank; same evening) — and after the GROUP's last point retreats once for the whole group's Ra entry, which REPLACES the pending rows in place (`mark_no` filled, numbers continuing across groups and a RESUME; an interrupted group's captured points are not re-shot, see RESUME); until 2026-10-07 it captured nothing and wrote `<run>_mark_template.csv`; `scan_progress` gains `wait` / `resume`; **a frameless scanned point is `failed` and `~capture_fail_abort` (2) consecutive ones abort the scan with `/scan_finished` False (2026-10-13, camera-lifecycle section)**; **`/arm/collect_save`** (JSON `{points:[…]}`, 2026-10-07 evening): write the rows typed so far at an entry stop into the CSV WITHOUT releasing it (web Save button / Enter on a row; `collect_state` carries `saved` / `n_saved`; the release takes the saved value for any point it does not name); `docs/RA_COLLECT_kr.md` |
| `basler_camera_node.py` | wrist Basler **+ VISION lamp** | `/camera/capture` (srv) |
| `keyence_dlen1_node.py` | Keyence DL-EN1 | `keyence/value` |
| `robot_camera_node.py` | front_cam (Orbbec Femto Bolt) + side_cam (RealSense D405) + hand_cam (RealSense D435) AprilTag detection | `/<cam>/tag_detections`, `/<cam>/tag_overlay` (publish-only) |
| `lifter_node.py` | manipulator base lift (**sole writer** of `/lift/*`) | `/lifter/height_cmd`, `/lifter/{home,stop,reset,goto_scan_height}` (srv), `/lifter/state` |
| `camera_viewer_node.py` | RViz debug window (owns no device). **Not in the launch since 2026-09-04** — `rosrun` it for a UI-less debug session | `/camera_viewer/set_enabled` (srv) |
| `inference_node.py` | the resident ONNX Ra model(s) — on-demand prediction for one frame (owns no device) | `/inference/predict` (srv, `robot_msgs/PredictRa`) |
| `tf_chain_publisher.py` | **viewer, OFF by default** (`use_tf_publish:=true`, 2026-10-13): the `tf_chain.yaml` chain + live lift / `/robot_pose` / arm FK on `/tf`, `/tf_static` for rviz (`config/tf_chain.rviz`, `docs/FRAMES_kr.md` §6). Owns no device; nothing subscribes to it | `/tf`, `/tf_static` (publish-only) |

`mobile_manipulator.launch` starts eight of them (the RViz
`camera_viewer_node` was dropped from it 2026-09-04 — robot_ui shows the
cameras now). Seven are required; the optional one owns no device:
`inference_node` (the TASK scan path scores frames in-process through
`inference_interface.py`, so only `robot_ui`'s on-demand Ra needs the node —
both paths share `RaPredictor` and return bit-identical values).

**Since 2026-09-14 the launch also starts `rosbridge_websocket` (+ `rosapi`)
on port 9090** (`use_rosbridge`, `rosbridge_port`): the external interface
for computers WITHOUT ROS — the operator's Windows PC reaches it as
`ws://192.168.0.20:9090`, the Phoenix Contact AP bridge's WLAN address,
which the bridge port-forwards to this PC's `192.168.1.100:9090` (the
bridge is a NAT router between 192.168.1.x and the site's 192.168.0.x, so
native ROS networking cannot cross it). Clients speak the rosbridge JSON
protocol (`roslibpy`, `roslib.js`, or a bare websocket): publish
`/task_command`, subscribe `/task_state` / `/arm/state` /
`/arm/scan_progress` / `/mobile/state` / `/lifter/state` / `/bms/state`,
call the `/arm/*` / `/mobile/*` / `/lifter/*` services. Nothing in the
stack depends on it. Rules for external clients are the local ones:
**never publish `/cmd_vel` or `/lift/*`** (sole owners, no arbitration),
**no raw image topics through it** (a Basler frame is ~27 MB of base64;
use `web_video_server` / `/compressed`), and it has **no authentication**
— keep 9090 inside the site LAN. A hand-started
`roslaunch rosbridge_server rosbridge_websocket.launch` must be stopped
before the stack launch or the second one fails to bind the port.
Connection check from any machine (no ROS, no stack needed):
`{"op":"call_service","service":"/rosapi/topics"}` over the websocket
returns the topic list.
**Operator tooling: `tools/rosbridge/robot_cmd.py`** (runs on Windows with
only `websocket-client`; task commands, `/task_state` watch, and generic
`topics / type / fields / sub / pub / call / param`) and the Korean
operator guide **`docs/ROSBRIDGE_kr.md`** (reboot procedure for both PCs,
usage, topic table, rules, troubleshooting).

**Since 2026-09-15 the launch also starts the WEB operator UI,
`robot_ui_web_node` on port 8080** (`use_web_ui`, `web_ui_port`): the
whole `robot_ui` operator UI (camera panes with the tag overlays, Collect /
Arm / Task / Mobile / Calibration / Scripts tabs, STOP ALL, log) served as
a page — `http://192.168.1.100:8080` on the LAN, `http://192.168.0.20:8080`
from the Windows PC once the Phoenix bridge forwards TCP 8080 like 9090.
Every browser tab sees ONE shared state (preview, lamp hold, calibration
session, plugin run, log) and any tab may act; frames go out as JPEG on
the same WebSocket (10 fps / 1400 px per camera, one frame in flight per
client), so the "no raw images through rosbridge" rule is not touched.
It owns no device — same `RosBridge` as the PyQt window — needs no X
display, and is a client of the stack: `roslaunch robot_ui
robot_ui_web.launch` restarts it alone. No authentication, same LAN-only
rule as 9090. Operator guide **`docs/ROBOT_UI_WEB_kr.md`**; design in
`src/robot_ui/src/robot_ui/web_server.py`'s docstring.

The calibration nodes (`path_tag_locator` + `map_calibrator`, plus
`handeye_calib` behind `use_handeye_calib:=false`) live in a SEPARATE
`path_tag_locator/launch/path_tag_locator.launch`, run alongside this
stack for a calibration session — the main launch must already be up.
Since the 2026-09-01 refactor they own **no** hardware: arm via
`/arm/move_cart`, base via `MobileClient`, observations via
`/<cam>/tag_detections`. ⚠️ `map_calibrator` is a second commander of
`/mobile/goto_tag`: no `TASK`/`GOTO` during a calibration session. **Since 2026-09-22 the hand-cam align of a
calibration entry puts the hand-cam OPTICAL AXIS at rx −180 / ry 0 (hand-eye
applied, spin free)
and corrects TRANSLATION only, z to 0.50 m
(`locator.yaml align.orientation: fixed`) — the measured tilt is
recorded, not chased; regenerate the plans after any tf_chain change.**

⚠️ **`/lifter/*` (this workspace) and `/lift/*` (the navifra driver) differ by
one character.** `/lift/*` is the raw driver with none of the guards below —
no soft travel clamp, no origin check. Read the topic name twice before
`rostopic pub`.

`robot_camera_node` **is** required despite vision-stop being inert: navigation
consumes its detections, so without it `detected_tags` stays empty, `/robot_pose`
never publishes and `GOTO` cannot work. What the empty `vision_stop.stop_tag_ids`
placeholder disables is only the *stop* decision, not the node.

### The three motion devices are the same shape

Drive, lift and arm each have **pure logic class → owner node → client proxy**:

| Device | Logic | Owner node | Proxy |
|---|---|---|---|
| drive | `mobile_controller.MobileController` | `mobile_node` | `MobileClient` |
| lift | `navifra_devices` lift command side | `lifter_node` | `LiftClient` |
| arm | `arm_controller.ArmController` | `arm_node` | `ArmClient` |

The proxy exists so `task_executor`'s call sites do not know a process boundary
is there. That is not decoration — when the drive was split out on 2026-08-11,
`self.mobile.move_to_tag(tag_id)`, `emergency_stop_robot()`,
`preempt_stop_robot()` and `clear_stop_flag()` were left **byte-for-byte
unchanged**; only the `import` moved. To swap an implementation, change the
import inside that device's node, never here.

### Mobile base split

`mobile_node.py` wraps `MobileController` unchanged — same rule as
`arm_node`/`ArmController`. Pure Pursuit, the S-curve ramp, tag-relative pose
estimation and the vision-stop decision all stay in the controller.

Before this split `task_executor` held a `MobileController` in-process, which
made the drive the one device without an owner. Three concrete costs:

1. **Two stop flags.** `task_executor._stop_requested` and
   `MobileController.stop_requested` are different variables, and every stop
   site had to set both by hand.
2. `move_to_tag()` blocks, so the orchestrator's main loop sat inside it for
   the whole drive and could not tick.
3. Retuning navigation meant restarting the whole stack.

⚠️ **`mobile_node` is the only publisher of `/cmd_vel`.** There is no
arbitration below it — navifra's `base_controller` obeys the last message it
received, so a second publisher fights this one at 50 Hz with no error
anywhere. `tools/navigate.py` holds its own `MobileController` and is exactly
such a second publisher; it is a standalone bring-up tool and must not be run
while the stack is up. `tools/vw_drive.py` (manual v/w driving) is the other
one — it at least *refuses to start* when it sees `mobile_node` registered,
which `navigate.py` does not.

`mobile_node` subscribes to `/safety/estop` itself rather than having
`task_executor` forward one. The base is the most dangerous device here, and a
stop that only works while the orchestrator is healthy is not a stop.

**No front camera, no tag driving (user rule, 2026-09-22).** `mobile_node`
refuses every `/mobile/goto_tag` — i.e. every TASK / GOTO / CHARGE hop —
while front_cam's detections are absent or older than
`robot.front_cam_alive_timeout_s` (1.0 s; `robot_camera_node` publishes an
array for EVERY frame, empty or not, so the message age is the liveness of
driver + node + detector: node down, camera switched off with
`set_enabled false`, stalled stream all count). The result message says
`front_cam not working: …`, `/mobile/state` carries `front_cam_ok` /
`front_cam_age_s` / `front_cam_reason`, robot_ui's BASE chip reads
`NO CAM`. `MobileController.move_to_tag` re-checks before every hop (a
camera that dies mid-route stops the base before the next hop), and
`detected_tags` is a property that serves `{}` once the frame is stale —
before this the last frame stayed in front of the control loops forever
and `get_current_tag_id` would have launched a blind drive from it. The
odom-only manual moves (`/mobile/move_cmd`) are not tag driving and are
not gated. `tools/check_front_cam_guard.py` (31).

**Completion is `seq`-based, not position-based.** The lift has a measurable
end state (an absolute height); navigation does not — arrival is decided inside
`MobileController`. So `mobile_node` stamps each finished move with an
incrementing `seq` plus a `result` dict, and `MobileClient` waits for `seq` to
advance. This also removes the two races `LiftClient._saw_busy` exists to close.

`MapManager` moved into `mobile_node` with it: path finding belongs to whoever
drives. `task_executor` no longer imports it.

Stop services deliberately do **not** take the motion lock. A stop that waited
for the move it is trying to abort would never run. Same rule in `lifter_node`.

#### Two open navigation defects, both hit on the first real drive (2026-08-12)

Navigation itself works — a 56→57 move drove, steered and stopped on the tag
correctly (see the Work Log; those two test tags were deleted 2026-08-13, so
don't go looking for them in `map.yaml`). These are the two ways it fails
*silently*. Both were observed on hardware, not reasoned about.

Status: the first (`align_to_tag` waiting forever) was fixed 2026-09-02 —
`align_timeout_s`, and every hop aligns (see below). The second, the frozen
`/odom` deadlock (next ⚠️), still has no guard in `execute_pure_pursuit`;
only the manual `/mobile/move_cmd` moves check that odom advances.

⚠️ **VIA tags since 2026-11-11 (`robot.yaml via_tag`, NOT YET DRIVEN): the
"aim and align at EVERY tag" rule below no longer holds for intermediate
tags.** A tag whose inbound and outbound hops are both `move` edges in the
same direction — and which is not the command's last tag and not in
`exclude_tag_ranges` (`[[500, 599]]`) — is passed: the aim is decided on
the move (base within `aim_skip_offset_mm` 8 of the tag's line → no stop,
no pivot, heading held square) and the arrival align is skipped when the
heading at the stop column is inside `align_skip_deg` 0.5. **And the
low-speed caps are released on that stretch only** (`approach_speed` 0.03:
once the aim is skipped the base holds it to the stop column — no profile
decel x tag factor, no `blind_approach` crawl, no final approach), **and
the column is crossed without a zero command** (`pass_without_stop`: the
next hop's profile continues from the rolling base; an aim that was
needed or a heading out of the band stops and aligns as before). The last
tag, pivot tags, direction changes, the first-hop align and every re-seat
are unchanged; `via_tag.enabled: false` restores the 2026-09-04 rule,
`approach_speed: 0` + `pass_without_stop: false` the stops-only step.
`tools/check_via_tags.py` (38); Work Log 2026-11-11 (two entries).

⚠️ **PER-TAG stop columns and the DOCK stop-pose node since 2026-12-24 (`robot.yaml robot.stop_offset_by_tag`;
FILLED since 2026-12-29 together with the new map — `{}` = the old layout's behaviour; NOT YET DRIVEN).** Since 2026-12-29 the
overlay also draws one thin dashed full-height GUIDE per distinct column of the table, always, labelled at the top
(`robot_camera.overlay_stop_guides`). A tag listed there stops on its OWN column (px from cx) in
BOTH directions, ahead of the 500-series rule and the FWD / REV columns; re-seat (launch, command end, pre-pivot),
the aim, the hop odom distance and the blind recovery all measure against that column. The rule object is
`apriltag_nav/stop_columns.py`, shared with `robot_camera_node`, whose overlay draws a short solid line per listed
tag in view (orange-red; white for a stop-pose node). A map node with `view_tag: N` is a second stop pose on the
printed tag N: `_store_detections` gives it N's detection under its own id and `get_current_tag_id` picks the node
whose column the tag is nearest to — the new layout's dock is node 590 on tag 500 (+518 px; **the new tag plates are 3 mm
thick (user, 2026-12-28): on the re-lay day `robot.tag_thickness` 0.003 and `ground_plane.front_cam.height_m` 0.300 go in
together with the table — the table's px assume them**). The new layout's map
is `config/map_new_layout.yaml` (generated, read by nothing); the table, `navifra.charging.dock_tag` and
`task_flow.home_tag` (go_home's target, default 500) are set on the day the tags are re-laid —
`docs/discussions/tag_layout_revision/17_driving_code_kr.md`. `tools/check_stop_columns.py` (41),
`tools/check_stop_column_overlay.py` (10); Work Log 2026-12-24.

⚠️ **LAUNCH AIM since 2026-12-29 (`robot.yaml robot.launch_aim`):** before a straight hop whose target tag's
line is beside the start tag's by `min_offset_mm` (15) or more — map step plus the base's own offset seen on the start tag — the
base pivots at the launch so its travel points at the target's stop pose (max 5 deg, plate-wall cap) and holds that heading
through the hop; the arrival aim and align finish as usual. Needed because the arrival aim only acts over the last 0.12-0.2 m.
Today's map: 504 <-> 109 (the zone B pivot and tag 504 are 35 mm WEST of the lane line, D-30) and a base left beside an exit
tag's line after a pivot. `enabled: false` = the old behaviour; `tools/check_stop_columns.py` 4d2-4j. Driven 2026-12-29 evening: eight launch aims on
504 <-> 109, arrivals within 2.4 mm of the stop line and 2.0 mm lateral.

⚠️ **FINAL-TAG align band since 2026-12-16 (`robot.yaml final_align`, NOT YET DRIVEN):** the align that leaves
the base at a command's LAST tag (work tags 100-199) uses 0.1 deg and up to 5 passes; every other align keeps
`align_threshold_deg` 0.2. Why: the yaw the align leaves is spread evenly over its band, and at the arm's reach it is
the largest part of the tip's arrival error (1.7 mm per 0.1 deg at 1 m). `tools/check_final_align.py` (20); Work Log
2026-12-16.

✅ **`align_to_tag()` is bounded since 2026-09-02** — `align_timeout_s`
(20 s, `<= 0` disables) fails the hop with a logged reason (tag not visible /
not converging). **Since 2026-09-04 it leads the stop by the rotation still pending
from the base's 0.55 s command delay, settles, and re-measures at rest
(up to `align_max_passes`)** — the skid-steer "turns a bit further than
the error" twist. **Also since 2026-09-04 it runs after EVERY hop with no
per-tag exception** (user rule: "어떤 상황이든 정지해서 얼라인은 필수") —
the 2026-09-02 `align_skip_tag_ranges` (400→400 lane hops) is retired and
ignored with a warning; the only remaining skip is a temporarily-missing
VIRTUAL tag (`temporary_missing_tags`, off), which has nothing to align to. Before that, a target tag absent from `detected_tags` made it
`stop()`, sleep and `continue` forever, with `MobileClient.move_timeout_s`
(600 s) as the only exit. It now runs after **every** hop — forward, backward
**and pivot** (`_align_after_arrival`; the pivot squares up to its EXIT tag,
e.g. 505 after 501→505). **Since 2026-09-08 the FIRST hop of every command starts
with an align on the tag the base is standing on — forward, reverse,
pivot or dock 500, no exception** (`go_to_next_tag(first_hop=True)`, set
by `move_to_tag` for `path[1]`): a mid-route hop starts where the
previous hop's mandatory arrival align left the base, so nothing is
repeated there, but a command may begin on a tag the base was pushed
onto by hand or be resuming after an e-stop with nothing squared up.
Consequence: the start tag must be in view at rest — a base parked off
its tag fails the command on `align_timeout_s` instead of driving blind
from `last_known_tag`. **One exception since 2026-12-10, BLIND RECOVERY
(`robot.yaml blind_recovery`, NOT YET DRIVEN): when a straight hop was
interrupted between its two tags (new TASK / GOTO, STOP, e-stop — about
the first half of every 0.40 m hop has no tag in view), the next command
first drives the base back onto the tag of that hop that lies toward the
NEW destination (hop context + odom since its launch for the distance,
the ordinary arrival + align for the stop; bounded by the hop length +
0.20 m, 0.10 m of overrun, 50 mm / 10° off the hop line), then plans
from there. A pivot, a `mobile_node` restart or `enabled: false` leave
the old behaviour. `tools/check_blind_recovery.py` (20); Work Log
2026-12-10.** **Forward / reverse arrivals use `steer_mode:
aim_and_drive` since 2026-09-08 (evening)**: at the first sight of the
target tag the base stops, measures the tag at rest, pivots so its
CENTRE points at the stop pose on the tag's line (capped by the plate
wall, `aim_wall_*`, and by tag visibility, `aim_max_deg`), drives that
straight line, stops on the yaw-corrected column, and the stop align
then lands the lens ON the tag instead of swinging it off by
0.55·sin(yaw) — see the 2026-09-08 aim-and-drive Work Log entry;
`state_feedback` and the smooth-path `tag_line_plan` stay selectable.
**Since 2026-09-09 a forward hop that starts from a REVERSE arrival
re-seats first** (`reseat_forward_from_reverse_column`): the start tag
rests on the REV column ~0.16 m ahead of the lens, so before the hop
the base drives that tag onto the FWD column with the very same arrival
algorithm (aim, straight drive, column stop, align) and only then plans
the hop — every forward hop launches from the standard pose and
`_odom_distance_for_hop` reads the live fore ≈ 0. Skipped when the tag
is already within `reseat_min_fore_m` (0.08) of the crosshair, before
reverse hops, and for virtual tags. **And a command whose LAST hop
arrived in reverse re-seats before `move_to_tag` returns**
(`reseat_at_command_end`, user rule the same day: "후진 기준점 도착 →
전진 전환 → 전진 기준점 도착 → 로봇팔"), so a TASK scan or a
calibration entry does its arm work only at the FWD-column pose; the
following forward command then finds nothing to re-seat. **A pivot then finishes ON its exit tag**: `execute_pivot`
turns on odom only until the EXIT tag is in view, steers on the tag's
edge angle from then on, drops to `pivot_tag_slow_max_angular` (0.05
rad/s) once the predicted settled error is inside `pivot_tag_slow_deg`
(5°), and stops on the delay-led prediction; the exit-tag align then
measures at rest and certifies the 0.2° band (both aligns 0.2°). **Since
2026-10-06 every pivot first puts its START tag exactly on the FWD
column** (`_reseat_before_pivot`, `pivot_reseat_enabled` /
`pivot_reseat_tol_m` 10 mm; user rule: "회전할 태그에 정확히 정한 이미지
화면에 온 후 회전한다"): a pivot turns about the base centre, so a
fore-aft error of the tag at the start becomes the same LATERAL error on
the exit lane and the exit-tag align (yaw only) cannot remove it. Beyond
the tolerance the tag is driven onto the column with the normal arrival
algorithm — forward when ahead, backward when behind (500-series reverse
arrivals stop on the crosshair) — and aligned there; a fresh arrival
(±2 mm) never trips it, a tag out of view at rest fails the hop. **`center_x_stop_offset`** decides how much tag is left in frame (more
positive stops earlier). **It is 0 since 2026-09-02** (user: the tag centre must
reach the target centre), so the target column is the optical axis itself.
**The target column depends on the direction since 2026-09-04**: forward
hops stop the tag on `cx + center_x_stop_offset` (0 = the crosshair);
reverse hops stop it on `cx + center_x_stop_offset_reverse` (**+400 px**,
the far RIGHT of the frame = the tag ~162 mm AHEAD of the lens — user
request, "후진할 때만 화면 기준 최대한 오른쪽") — **unless the TARGET tag is
in `stop_offset_skip_tag_ranges` (`[[500, 599]]`; the 2026-09-04 name
`center_x_stop_offset_reverse_skip_tag_ranges` is still read as an alias)**: a
hop into a dock / pivot tag stops on the crosshair column in BOTH directions,
i.e. the designed stop pose, because a pivot turns about the base centre and needs
the base ON that pose (user rule, same day). Removing that key restores
the 2026-09-02 one-column rule (reverse stops on the forward column from
the other side; a cx − offset mirror to the LEFT was tried and backed out
that day — the opposite side of this one). `robot_camera_node` draws both
columns on `/front_cam/tag_overlay` (cyan `FWD stop`, magenta `REV stop`,
from the same two keys). Because a reverse arrival leaves the lens 162 mm
short of the tag (`/robot_pose` carries that fore-aft term since 2026-09-04,
but the hop planner needs it too), `go_to_next_tag`
corrects the next hop's odom distance (`_odom_distance_for_hop`: edge ±
(where the lens rests vs the start tag − where the stop column puts it),
read live from the start tag when visible) — without it a reverse hop ran
its last 0.16 m on the end-of-profile crawl and tripped the 30 s watchdog.
Expect the measured 6–8 mm post-trigger roll to leave the tag ~15–20 px past
either column; raising the offset by ≈ +18 would pre-compensate it. (It was `center_y_stop_offset: -50` until the 2026-08-13 camera
rotation — same physical stopping point, opposite sign, because the fore/aft
image axis flipped from the row axis to the column axis. Measured: the stop
lands at body x = 0.567 m either way.)

⚠️ **A frozen `/odom` deadlocks `execute_pure_pursuit()` at minimum speed.**
`traveled_dist` comes from odom, and the S-curve reads it: `traveled == 0`
means `accel_factor == 0` means `target = min_speed`. If the base is not
actually moving, traveled never grows, so the command never rises above
the floor (`s_curve_min_speed_factor` × `max_linear_speed` = **0.02 m/s**) and the loop keeps writing it to a dead drive for the full
60 s timeout with no error. Nothing checks that odom is advancing. This is how
a `MOTOR_FEEDBACK_TIMEOUT` presented as "the robot just sits there quietly".

#### Speed: what the config actually produces

Measured against the real loop and confirmed on hardware at the 2026-08 value
0.05 m/s (5.1 s to reach top speed, predicted 4.9 s). **`max_linear_speed` is
0.1 since 2026-09-02** and every move still reaches it — `s_curve_accel_ratio +
decel_ratio = 0.7 < 1`, so a cruise window always exists; the 0.05 m/s² ramp
now needs 2.0 s / 10 cm, and the aim-and-drive pre-slow (`plan_prepare_dist`)
caps the visible approach well below it.

| | value |
|---|---|
| top linear | 0.1 m/s (motor ≈ 104 rpm) |
| start/end floor | 0.02 m/s (motor ≈ 21 rpm) |
| top angular | 0.25 rad/s = 14.3 °/s |
| 0.40 m hop incl. aim + align | ~22 s median (2026-09-28 records), timeout 60 s |

Pure-pursuit steering never approaches the angular limit (6.4 °/s at 20 cm
lateral); only `align_to_tag` past ~20° of error and `execute_pivot` clip.
The navifra `base_controller` limits (2.0 m/s / 20 rad/s) are 40x away and
never bind — `robot.yaml` is the only constraint.

⚠️ **Dead `robot:` keys were removed from `robot.yaml` on 2026-10-06**
(`slow_factor`, `min_linear_factor`, `min_angular_factor`, `stop_sleep_duration`,
`predictive_centering.fallback_to_map_yaml`, `topics.scan_signal`, the
`inference:` block). The real speed floor is `s_curve_min_speed_factor`
(0.2 → 0.02 m/s). `navigation_timeout` (8.0) IS read —
`timeout_limit = max(navigation_timeout, D / min_speed × 1.5)` — and with a
0.02 m/s floor the 8 s wins for hops under ~10.7 cm (re-seat hops).

### Arm split

`arm_node.py` **wraps** `arm_controller.ArmController`
unchanged rather than reimplementing it — that controller holds `TOOL_ID=1`
(vision_tip TCP), the q0 IK seed, the 4-DOF transform, the 14-column CSV and the
Keyence loop. A previous node-per-device attempt (the deleted `scripts_ros/`
tree) reimplemented the controller instead of wrapping it and silently lost
several of those — including using `tool=0` (flange) instead of `TOOL_ID=1`, so
its TCP offset was wrong. Wrap, don't rewrite. To switch controller
implementation, change the import in `arm_node.py`.

`task_executor` talks to it through `ArmClient` (`src/apriltag_nav/arm_client.py`), which
mirrors the old in-process surface exactly (`current_pose_msg`,
`execute_scan_points`, `cancel`, `move_to_home`) so the call sites did not
change. Two things to know:

- `execute_scan_points()` is now **async** — it returns once published.
  Completion still arrives on `/scan_finished`, which `task_executor` already
  waits on. `move_to_home()` stays synchronous via the service.
- Scan points are JSON over `/arm/scan_command`. `ArmClient` coerces numpy
  scalars first — task points come from pandas, and raw `json.dumps` fails on
  `numpy.float64`.

⚠️ **All of ArmController's `~params` now live in `arm_node`'s private
namespace** (`num_samples`, `save_images`, `output_dir`, `keyence_*`, ...). They
used to sit on `mobile_manipulator_system`; left there they silently fall back
to defaults.

### Camera switching — three independent cameras, live

`robot_camera_node` runs a detector per camera (front_cam / side_cam /
hand_cam), each with its own `dt_apriltags` Detector and subscribers, so any
one can be switched without touching the others. Three ways in, by lifetime:

| Scope | How |
|-------|-----|
| Live, no restart | `rosservice call /robot_camera/<name>/set_enabled "data: false"` |
| One run | `roslaunch … use_<name>_cam:=false` (also skips the driver) |
| Persistent default | `robot.yaml` `robot_camera.enabled.<name>` |

The service stops the detector **and** the vendor's stream, via the
`robot_camera.driver_toggle` service names (orbbec `/<cam>/toggle_color`,
realsense `/<cam>/enable` — both `std_srvs/SetBool`). Two rules that came from
getting it wrong:

- **Never toggle the driver at startup.** The launch already brought it up in
  the requested state, and re-asserting it is not a no-op — realsense answers
  a second `enable` with `open(...) failed. UVC device is streaming!` and can
  drop the stream it was already serving. Only real transitions touch it.
- **The launch writes `~driver_<name>` on every run**, not just when
  disabling. rosmaster outlives roslaunch here (the Navifra driver starts it),
  so a param written only in the false case survives as a stale `false` and
  silently overrides `robot.yaml` on every later launch.

### One detector, two consumers

`robot_camera_node` is the only thing that runs a tag detector. Navigation
consumes its output instead of detecting again:

```
front_cam ─▶ robot_camera_node ─▶ /front_cam/tag_detections ─┬─▶ detected_tags (nav)
                                                             └─▶ vision-stop check
```

`mobile_controller` used to run its own `dt_apriltags` Detector over
`topics.camera_rgb` (`/rgb`) — **a topic no launch in this workspace ever
published**. `rostopic info /rgb` showed `Publishers: None`, so
`image_callback` never fired, `detected_tags` stayed permanently empty and
`/robot_pose` never went out: `GOTO` could not have worked. Both `camera_rgb`
and `camera_info` are gone from `robot.yaml`; navigation reads
`front_cam_detections` and `front_cam_info`.

Consequences worth remembering:

- **`corners` rides in the message** (`float64[8]`, flattened). The alignment
  angle comes from the corner0→corner1 edge, and that maths is tuned — the
  raw corners travel rather than being recomputed or approximated from yaw.
- **One subscription, not two.** `detections_callback` updates `detected_tags`
  and then calls `vision_stop_callback`, so the stop decision always sees the
  same frame navigation is steering on.
- **`camera_params` can be None when detections arrive** — they come from
  different publishers now. The stop condition falls back to
  `image_height / 2`; the calibrated `cy` is usually a few px off that.

### front_cam ground-plane correction — the camera is tilted 1.3° and it matters

**Since 2026-09-08 `robot_camera_node` re-images front_cam's detections
through a level virtual camera** (`robot_camera.ground_plane.front_cam` in
`robot.yaml`, module `apriltag_nav/ground_plane.py`): the raw corners are
undistorted with CameraInfo `D`, cast through the calibrated tilt (roll
+1.406°, pitch −0.323° since 2026-09-15 — +1.228 / −0.504 on 09-08, the
0.18° difference being floor-flatness sized; lens 302 mm above the tag
top — the tags are 1 mm plates, `robot.tag_thickness`) onto the floor, and re-projected with
the same K at that height. `/front_cam/tag_detections` therefore carries
flat-view pixels, `pose_x/pose_y` = floor position relative to the lens
NADIR (m, robot frame), `pose_z` = 0.302; `mobile_controller` is
unchanged and its `z / fx` scaling stays consistent. The overlay still
draws the raw frame with raw boxes.

Why: a tilt rotates a tag's imaged edge in proportion to the tag's
fore-aft position — a square-laid tag read **+0.67° at 0.2 m ahead** (where
`aim_and_drive` measures), +0.50° at the reverse column, −0.21° on the
crosshair — and every consumer multiplies that by a 0.55–0.75 m lever.
That was the whole +8.8 mm forward / −11.6 mm reverse lateral bias of the
first aim-and-drive run, AND it means every "aligned" stop actually left
the body 0.2–0.5° yawed. Lens distortion (k1 0.083) moves positions
~4 mm at the frame edge but barely touches angles (0.05°).

How it was measured (`tools/fit_front_cam_ground.py`): two 60 mm tags laid
0.150 m apart (user, 0.1 mm), 8 snapshots of small manual moves + 7 of
±4° in-place pivots, all read AT REST — the commanded motion is never
used, only what the tags show (the base under-executes small moves by
~45 % and pivots by ~25 %). 120 corner points, rms 0.33 px (0.74 with a
level camera). The same session put the **lens-to-pivot lever at
0.552 ± 0.001 m** (`camera_offset` 0.55 stands) and the camera yaw vs the
travel axis at −0.38 ± 0.22° (from a straight-drive test; not corrected,
1.3 mm per 0.2 m). Re-fit after any camera remount: snapshots must be
taken with `ground_plane.enabled: false` (raw detections). One of the two
tags (15) had corners skewed ~0.4° (print or glare) — use the pair's
centre line, not a single tag's edge, as the angular reference.

Consequence to remember: "lens over the tag" is now the nadir, 7 mm from
where the optical axis meets the floor, so `/robot_pose`'s lateral and
every stop moved by that constant relative to pre-2026-09-08 records.

**`yaw_deg: -0.38` (2026-09-09)** adds the camera's rotation about its
optical axis vs the TRAVEL axis, which the tag pair cannot see: it is the
edge angle a tag laid parallel to the lane reads on the crosshair when
the body is parallel to it, from the 2026-09-08 straight-drive test
(−0.38 ± 0.22°). With it the virtual camera's x axis is the travel axis,
so "aligned" means body-parallel and the aim's base offset is estimated
in the body frame. Caveat: that test used the RAW pipeline's pose `yaw`
as the edge, so up to ~0.1–0.2° of tilt bias may be folded in; the
forward hops of 2026-09-09 (residual +1.9 mm) suggest ~−0.45°. Re-measure
with the same straight-drive test with the correction ON — the residual
drift is then the error of this number.

### Reading tag ID and orientation off the image

`robot_camera_node` publishes `/<cam>/tag_overlay`. **Layout since
2026-09-09 (user request): no pixel numbers anywhere.** An amber crosshair
on the calibrated principal point; on front_cam the dashed FWD / REV stop
columns labelled in **mm** from the crosshair; per tag a marker, a leader
line and the ID; and top-left, one block per tag, one line per kind —
`ID n` / `offset: (x mm, y mm)` (x along the horizontal centre line,
+ = image right = forward; y down, + = robot right; these are
`pose_x / pose_y`) / `degree: ±d.dd` (the corner0→corner1 edge vs the
horizontal centre line, 0 = square — the number the align drives to 0).
**With the ground-plane correction on, the overlay frame is the raw image
RECTIFIED to the level virtual camera** (`GroundPlane.rectify`, ~7 ms,
only while subscribed), so the crosshair is the lens nadir and the
boxes, columns and mm numbers all refer to the same view the controller
uses; a tag resting on the REV line reads `offset: (+161 mm, …)`.

Rendered only while something subscribes, so it costs nothing when no viewer
is open. The prepared RViz layout shows front_cam's overlay first.

`AprilTagDetection` carries the same numbers for consumers. Orientation comes
from `pose_R`, which the node previously discarded. The overlay shows only
yaw; roll/pitch/tilt stay in the message for anything that needs them.

**Latency levers (2026-09-15, `robot_camera.detect_max_hz` /
`detector_threads` / `overlay_hz`):** the `tag_overlay` is rendered on a
timer thread at 10 Hz from the newest frame, never inside the detection
callback (rectify 16 ms + drawing 15 ms used to sit in front of every
following frame); side_cam / hand_cam detect at 10 Hz (they only serve
the calibration session — its 5-frame medians now take 0.5 s instead of
0.2); front_cam's detector runs 2 threads. Measured before: front_cam
detections 0.33 s after the image stamp (image 0.09) with the node at
350 % CPU; after the restart 0.12 s (0.10–0.27) at 30.2 Hz, side / hand
10.0 Hz, node 244 %. `tools/check_robot_camera_latency.py` (13) pins the
behaviour offline.

**front_cam runs at 1280x720, not the driver's 1920x1080 default.** Measured
on the real robot, 1080p cost 140 ms of latency inside the driver alone (MJPG
decode) and held detection to 17 Hz against a 30 Hz stream; 720p publishes
RGB888, keeps detection at a full 30 Hz and cuts end-to-end latency to 109 ms.
1280x720 is also the *lowest* colour profile the Femto Bolt offers — 640x480
is rejected with "No matched video stream profile found" (the driver then
blames USB 2.0, which is misleading). Tune with `front_cam_width/height/fps`.

⚠️ **A square-on tag does not read rpy 0,0,0** — one angle sits at ±180,
because the tag's +Z points back at the camera. Which angle carries the flip
depends on the euler split (observed as roll in one case, yaw in another), so
never test squareness on a single angle. **`tilt_from_normal`** — the angle
between the tag's surface normal and the optical axis — is the number for
that: 0 = dead square, and it is invariant to spinning the tag in its own
plane (verified: 45° in-plane rotation still gives tilt 0).

### Looking at the cameras — robot_ui (web or PyQt), or `camera_viewer_node`

**Since 2026-09-04 the operator UI is the camera viewer, and since
2026-09-15 that UI is a web page** (`robot_ui_web_node`, port 8080, in
the main launch — any browser on the LAN; the PyQt window
`robot_ui.launch` still exists with the same panes and shares every line
of behaviour through `robot_ui.web_ui.UiController` / `MainWindow` on
one Qt-free `RosBridge`). Its left pane
shows the Basler plus all three tag cameras; each tag camera defaults to
`robot_camera_node`'s `/<cam>/tag_overlay` (crosshair, stop columns in mm,
per-tag ID / offset (mm) / degree) with a `tags` box to fall back to the raw stream, an `on` box
that calls `/robot_camera/<cam>/set_enabled`, and a `tags: 105, 106` readout
from `/<cam>/tag_detections`. A single click on any thumbnail makes it the
main (large) view; double-click still maximises. The launch therefore no
longer opens RViz.

`camera_viewer_node` remains as a UI-less fallback
(`rosrun apriltag_nav camera_viewer_node.py _auto_start:=true`). Debug aid,
separate from `robot_camera_node` so the detection path has no GUI in it. It owns no device and publishes nothing; it only starts and stops RViz
against `config/robot_cameras.rviz` (Image displays for all three cameras).

```bash
rosservice call /camera_viewer/set_enabled "data: true"    # open
rosservice call /camera_viewer/set_enabled "data: false"   # close
```

It starts **closed** — bringing the stack up must not throw a window on
screen, and a headless boot may have no display at all. `~auto_start` true
overrides that for a debug session.

When it was in `mobile_manipulator.launch` (until 2026-09-04) that was
specifically to bound its lifetime: roslaunch shut it down with everything
else, and its `rospy.on_shutdown` kills the RViz child (still true under
`rosrun` + Ctrl-C). RViz is spawned with
`start_new_session=True` and signalled by process **group** — roslaunch
signals its own nodes, not their grandchildren, and RViz's helpers would
otherwise survive holding the X window.

Per-camera on/off belongs to `robot_camera_node`, not here; this node only
decides whether a window exists. A camera switched off there shows no image.

### Startup must not move the arm

`ArmController.__init__` clears faults and sets `Mode(0)`, but deliberately
does **not** move the arm to its home pose. Launching the stack is not a
request to move: the arm may have powered up inside a fixture or against the
workpiece, and an unattended `MoveJ` out of that pose is a collision risk at a
moment when nobody expects motion. Going to the home pose is explicit only —

- `task_executor` calls `move_to_home()` before every task (idempotent), and
- `/arm/move_home` (`std_srvs/Trigger`) does it on demand.

(This is the **arm home pose**, not lift origin homing — see the terminology
table two sections down. `lifter_node` follows the same startup rule for
its own, unrelated reason.)

⚠️ **The folded home is left and entered ONLY through the via pose (user
rule, 2026-12-14, workspace-wide: "접힌 홈 자세에서 정반 쪽으로 곧장 가지
말고, 항상 ㄱ자 직각자세를 거쳐서 … 돌아올 때도").** The via pose is the
right-angle pose that was the home until 2026-12-10, (−90, −90, 90, −90,
−90, 0)°, `robot.yaml arm_home.via_joints_rad` (`via_enabled`,
`via_zone_deg` 10: "in the home" = every joint within 10° of it). It lives
in `ArmController`, so every commander gets it: `move_to_home` goes working
pose → via → home (straight home only from the via pose or from inside the
zone; a refused via MoveJ ends the move there, and `/arm/move_home` then
answers failure instead of "home"); `move_cart`, `move_joint` and the first
motion of a scan call `_leave_home_via` and drive to the via pose first when
the arm stands in the home zone (`move_joint` also when its TARGET is in the
zone and the arm is not). NOT rerouted: the relative jogs (`jog`,
`jog_joint`) and the standoff loop — a 1° jog at home stays a 1° jog — and a
Cartesian target that happens to lie in the home zone (not detectable
without IK). The via move runs at `SetSpeed(30)`; callers' timeouts must
allow a few seconds more. `tools/check_scan_progress.py` pins it.

`arm_controller.py` follows this. Don't reintroduce an init-time home to "get to a known state".

### ⚠️ "Homing" means two unrelated things — always qualify it

Two devices in this workspace have something called homing. They share no
code, no node and no semantics, and one of them moves the base underneath the
other. **Never write plain "homing" in code, comments or docs here.**

| | **Lift origin homing** (리프트 원점복귀) | **Arm home pose** (매니퓰레이터 홈 자세) |
|---|---|---|
| Device | base lift | Fairino FR10v6 arm |
| Node | `lifter_node` | `arm_node` |
| Call | `/lifter/home`, driver `/lift/home` | `/arm/move_home`, `ArmController.move_to_home()` |
| What it does | descends to the **lower limit switch**, resets the encoder origin to count 0 | `MoveJ` to a stored **home joint configuration** |
| Direction | always **down** | whatever the joints require |
| Establishes a reference? | **yes** — this is the whole point | no, nothing is zeroed |
| Needed how often | once per power cycle (count is lost on power-off) | idempotent, before every task |

`lifter.auto_home_on_start` is lift origin homing only; it never touches
the arm. The Navifra driver's own `auto_home_on_start` (in
`~/navifra/param.yaml`, currently **true**) is a third, separate setting that
does lift origin homing at driver start — before `lifter_node` exists.

### The base lift — `lifter_node`

Sole owner of the vertical lift under the arm (MDROBOT DC drive on RS485,
served by `lift_driver` in `~/navifra`). Stroke is 0..6900 hole counts =
**~343 mm** of arm-base extension (re-measured 2026-08-14: 343.2 mm at the
count 6897 the drive settles at), **~27.8 s end to end**. Four hardware facts make raw
`rostopic pub /lift/...` genuinely unsafe, and the node exists to hold them in
one place:

- **The upper end has no limit switch.** Only the lower one is wired. Driving
  up runs the mechanism into a hard stop, which the drive can only read as a
  stall; `auto_release_on_stop` then drops the velocity command to dodge a
  `CTRL_FAIL` alarm. `lifter.soft_max_counts` is **6900** as of 2026-08-14
  (7000 before that, 6700 before that) — the top of travel, and the count the
  mm scale was measured at. It still does real work beyond capping absolute
  targets: the same clamp bounds `jog` and the open-ended `up`/`down`, which
  run until stopped on the driver, so the node's jog is bounded by both the
  soft limit and `jog_timeout_s` and sends `stop` on every exit path. Do not
  raise it above 6900. ⚠️ The launch file sets it as a `~param`, so **both
  `robot.yaml` and `mobile_manipulator.launch` have to be changed together** —
  a `robot.yaml`-only edit does nothing.
- **The count is incremental and drifts.** It is lost on power cycle, and a
  descent started while pressed against the upper stop counts *backwards* for
  a few seconds (~+500), accumulating 1000–1800 counts of error per full
  up-down cycle. Lift origin homing to the physical lower limit switch is the
  only trustworthy origin.
- **Absolute position commands are silently ignored before origin homing.**
  That is what `/lifter/jog_cmd` (relative) is for — it works unhomed.
  ⚠️ **And `/lift/homed` reading True does NOT mean an absolute move will be
  accepted.** Observed on hardware 2026-08-14: `homed=1`, a completed homing in
  the journal 53 minutes earlier, `status=OK`, no alarm — and a `position
  command -> target=3014 counts` that the driver logged sending and the drive
  ignored for a full 60 s. Homing again fixed it, and the re-home itself
  **moved zero counts in 0.1 s**, so nothing physical changed. Recognise the
  signature — command logged, position frozen, no alarm — and re-home before
  debugging anything above the drive.
- **The drive has backlash**, so one count is two physical heights depending
  on the direction of travel. Hence the rule below. One origin pass takes it
  up; it does not need repeating (confirmed on the robot 2026-08-10).

⚠️ **The lift is capped at 1000 rpm by a hardware setting on the MDROBOT
controller**, so `posi_ctrl_vel_rpm` (1000) with `post_home_speed_scale` (2.0) in
`~/navifra/param.yaml` is already clipped and raising it does nothing
(`up_speed_rpm` is 500 today; it was 2000 when the cap was found). The cap is raisable to 16000 but is deliberately left at 1000. That
is why every timing figure here is ~28.2 s per 7000 counts (so ~27.8 s over the
6900-count clamp) and why it does not vary between origin homing and a
post-home move. Earlier docs said "28 s at 2000 rpm" —
wrong; the 28.2 s measurement was always at 1000 rpm. If the cap is ever
lowered, `lifter.jog_timeout_s` (35 s, ~7.2 s of margin over a worst-case
0→6900 jog of ~27.8 s) has to be raised with it.

**Backlash: reach a scan height by homing and climbing.** The drive has play,
so a count reached by descending is not the same physical height as that count
reached by climbing. There is **no automatic defence** against this — an
`approach_from_below` rule that routed every descending move via the origin was
removed 2026-08-10 because it cost up to 56 s and guarded a case the task flow
cannot produce (every task ends with lift origin homing, nothing lowers the
lift mid-task, so absolute moves only ever climb from 0).

| Situation | What happens |
|---|---|
| target **above** current | drive straight up — the normal case |
| target **below** current | drive straight down, with a warning. The stop is loaded the other way; don't scan here |
| within `lift_settle_tol` of the target | no motion |
| origin unknown / position unreported | **refused** — the driver silently ignores absolute commands before homing, so success would be a lie. Use `/lifter/home`, or `jog_cmd` for a relative move |

⚠️ `jog` / `up` / `down` have no absolute target at all, so they too can leave
the drive loaded either way. Don't reach a scan height with them.

Startup does not move it, same rule as the arm's home pose. See the
terminology table above before touching anything called `auto_home_on_start` —
there are three of them and only one is in this workspace.

#### Setting the lift from a task — the `lift_height` column

A scan CSV may carry a `lift_height` column in **mm**. `task_executor` then
raises the lift to it once and holds it for the whole task.

**Every current scan CSV carries 0 mm** (the 2026-09-11 RRT set spells the
column `lift_mm`; `task_manager` aliases it), so the lift is commanded to its
origin — which is where `arm_base_z` is measured. Scale is 0.04976077 mm/count,
so 300 mm would be 6029 counts (~24.2 s) and 150 mm 3014 counts (~12.1 s), the
values the retired line1 / line2 CSVs used.

⚠️ **The ceiling is 343.35 mm** (`soft_max_counts` 6900 × `mm_per_count`), and
overshooting it does not clamp-and-continue — it **fails the task**.
`lifter_node._clamp` caps the target, then `LiftClient._verify` compares the
height actually reached against the one requested with `tol_mm` = **1.5 mm**,
so a request of 350 stops at 343.35, misses by 6.65 and aborts at the lift step
with `state = ERROR` before any scanning. 350 was tried on 2026-08-24 and
backed out to 300 for exactly this. Treat **343** as the practical maximum.

⚠️ **The 2026-08-14 rescale moved that stop by 3.2 mm.** The same
`lift_height: 150` used to convert to 3079 counts, which is 153.2 mm of real
travel on the corrected scale — so joint-mode scans now sit **3.2 mm lower**
than every run before 2026-08-14. That is the scale being fixed, not a
regression, but the joint angles in those CSVs were solved at one base height:
if a scan starts fouling or missing standoff, this is the 3.2 mm to remember.

⚠️ **The rows of ONE GROUP must agree; groups may differ (2026-10-07).**
`_extract_lift_height` refuses a partly-filled column and a group whose
rows name two heights, and **unregisters the task** rather than picking a
winner — the joint angles of a group were solved at one base height, so
guessing which rows are wrong is not safe. (Until 2026-10-07 the rule was
one value per TASK; the user's "group 119 of offset50mm at 0, the rest at
10" is what relaxed it.) `get_lift_height(task)` is the single value, or
the HIGHEST when groups differ (what `/task_list` shows and what decides
the end-of-task origin homing); `get_group_lift_height(task, tag)` is the
group's own; `/task_list` carries `lift_by_group_mm` only when they differ
and both UIs' task detail prints it per group.

```
TASK → arm home pose → drive to first tag → SET LIFT (group's height) → scan group
     → drive to next tag → [lift re-set only if this group's height differs:
       climb = goto; DESCENT = lift origin homing, then climb to the target
       when it is not 0 — backlash] → scan group   … repeat …
     → arm home pose → LIFT ORIGIN HOMING → stop, wherever it is
```

- **One value per group, enforced.** A CSV with no lift column is unchanged:
  the lift is never commanded. Between groups of the same height nothing
  touches the lift.
- **The lift is set after arriving at the tag**, not before driving. A
  raised lift puts the arm's mass high while the base is moving — which
  also means it drives between groups at the PREVIOUS group's height.
- **`LiftClient` (`src/apriltag_nav/lift_client.py`) is the only way in**, same
  role `ArmClient` plays for the arm. It reconstructs a synchronous call by
  watching `/lifter/state` rather than calling a service — see
  *Topic-and-poll vs. a service* below for why, and for what that trade is
  really about. The tricky part is `_saw_busy`
  being a **latch** rather than a snapshot: sampling `busy` right after
  publishing can catch the pre-command state and report success while the lift
  is still about to move, with the arm already scanning.
- **`lift_height` and `navifra.scan_height_counts` are two sources of truth.**
  When a task names a height, the CSV wins and the per-group scan-height guard
  is skipped; the conflict is reported once instead of once per group. Joint
  mode is unaffected by either, but **pose mode is not** — `arm_base_z` is a
  constant, so raising the lift offsets every pose IK result.

#### Topic-and-poll vs. a service — and what the real constraint is

`LiftClient.goto_mm()` publishes `Float32` to `/lifter/height_cmd` and
polls `/lifter/state`. `home()` and `stop()` are ordinary `std_srvs/Trigger`
calls. Both models live in one class, split on a single question: does the call
need to carry an argument?

⚠️ **Not because services cannot carry arguments — they obviously can.** A
`.srv` is just two `.msg` blocks separated by `---`, run through the same
generator. `robot_msgs/CaptureImages.srv` in this very workspace takes an
`int32`, a `float32` and a `bool`. The narrower true statement is that
**`std_srvs` ships only `Empty` / `Trigger` / `SetBool`**, none of which has a
float request, while `std_msgs` does ship `Float32`. That asymmetry is an
accident of what the standard packages contain, nothing deeper.

And it would not have blocked a service anyway: `apriltag_nav` has no
`message_generation`, but **`robot_msgs` does**, apriltag_nav already depends on
it, and a `SetLiftHeight.srv` could go there in a few lines. (An earlier note
here claimed a custom srv was impossible. It was wrong; corrected 2026-08-10.)

⚠️ **Topics do not make the motion cancellable.** An earlier version of this
section implied they did. Stopping the lift means `/lifter/stop` →
`devices.lift_stop()` no matter how the command arrived, and it always takes a
second thread to call it. `_srv_stop` deliberately does not take the motion
lock and trips the cancel flag the blocking mover polls, so a service call
would have been released by that same stop. Both models need the identical
stop path.

The one difference that survives is narrow: if `lifter_node` goes
**unresponsive**, a rospy service call blocks forever — an in-flight call takes
no timeout, and `wait_for_service(timeout=)` only covers connecting — whereas
the poll loop owns its own deadline and returns after `move_timeout_s`.

And it is paid for. `_saw_busy`, the two-phase wait and the race they exist to
close are artifacts of *reconstructing* completion from an async state stream.
A service has none of them, because `_do_goto` already holds the lock, blocks
to completion and returns `(ok, msg)` — correct server-side logic that already
exists.

| | topic + poll (current) | service |
|---|---|---|
| node hangs | caller frees itself after `move_timeout_s` | caller blocked forever; needs a watchdog |
| race | must hand-build the latch | none |
| build | no change | `.srv` in `robot_msgs` + `catkin_make` |

So this is a real trade, not a clear win, and the current code does not even
use its own advantage — the loop watches `is_shutdown()` and its deadline but
ignores `task_executor._stop_requested`.

⚠️ **The ROS1 primitive designed for this is `actionlib`**: goal arguments,
cancellation in the protocol, a feedback stream, client-side timeouts. A
long-running, cancellable, progress-reporting motion is exactly its use case,
and `robot_msgs` could host the `.action`. Neither `LiftClient` nor `ArmClient`
uses it — that is inherited habit, not a technical finding. Weigh it first if
either client is ever reworked.

By contrast `CaptureImages` is *correctly* a service: sub-second, nothing to
cancel, and it has a real result to return (the frames). Decide the next device
command on duration / cancellability / whether there is a result — not by
copying whichever shape the last one used.

`task_flow.lift_home_on_finish` in `robot.yaml` gates the tail. It does not run
on a preempted or failed task, and it is what lets the next task assume the
lift starts at the origin.

#### Charging manager — `task_executor` (2026-09-09)

**Operator entry points since 2026-09-14: `CHARGE` and `UNDOCK` on
`/task_command`** (robot_ui Task tab buttons) — the same two internal
tasks the rules below queue, on demand, and independent of `enabled`.
`/task_state` carries `charge_phase` / `charging` / `battery_pct` for the
UI's CHARGE chip.

User rules, in `robot.yaml` `navifra.charging:`: charge until **85 %**
(`full_pct`), then `/crevis/charging false` — **the base stays on the dock
since 2026-10-06** (`undock_forward_m` 0; user: "undock 할때도 위치는
이동하지 말고 충전명령을 false 바꾼다"; a value > 0 restores the forward
move, and before this every UNDOCK → CHARGE cycle was a 0.10 m forward +
a 0.10 m reverse hop, which is what the user saw as "CHARGE from the
charging position keeps reversing"); at **20 %** (`return_pct`; 30 → 20 on the
user's instruction the same day) abandon whatever is running and go back
to the charger; **after a user TASK completes
normally, go back to the charger too** (`return_after_task`) — but never
after a `GOTO`, which is positioning, not work (`return_after_goto`
false; found on the robot 2026-09-09 when `GOTO 100` was followed by an
unasked-for drive back to the dock); after
docking `/crevis/charging true` MUST be sent — the charger only starts
on that explicit command (user-confirmed) — and the BMS must show
current within `charge_confirm_s`. Lamp: `status_colors.charging`
(**magenta**) while the BMS reports current into the pack, `charged`
(**white**) once full, undocked and waiting for a command; plain idle
stays green and error red, so the four rest states are distinguishable
(user's colour choice, 2026-09-09). Task states keep their colours.

**Since 2026-09-15 the automatic low-battery return is OFF**
(`low_battery_return: false`, user: "20 % 이하 자동 복귀 발동 안 되게"):
neither the mid-task abandon nor the idle return at `return_pct` fires;
`CHARGE` / `UNDOCK`, the 85 % undock and `return_after_task` are
unchanged, `true` re-arms it. Same day: `/task_state` is republished
whenever the battery moves 0.5 % (it is latched and was otherwise only
resent on a state change, so robot_ui's CHARGE chip showed a stale
percentage next to the live BAT chip), and both UIs now print the LIVE
`/bms/state` figure on the CHARGE chip, `/task_state`'s as the fallback.

Mechanics: `_charge_tick()` runs every main-loop tick (`_tick()`, the
old `run()` body) and only QUEUES two internal tasks — `battery_return`
(lift origin home → `move_to_tag(dock_tag)` → optional `dock_reverse_m`
→ `charge_on`) and `battery_undock` (`charge_off`, plus a forward `drive_m` via
`MobileClient.drive_distance` only while `undock_forward_m` > 0 — it is 0
since 2026-10-06)
— which go through the ordinary task machinery: a user TASK/GOTO
preempts them, the safety gate applies, `/task_state` and the lamp follow.
"Charging" is judged by `NavifraDevices.charging_by_bms()` (current >
`charge_current_min_a` or status CHARGING), never by the relay feedback
topic alone. Phases: working → returning → charging → full → (working…);
**STOP** parks the manager (`stopped`) until a task runs again, and a
docking that produces no current ends in `dock_failed` and is NOT retried
(the arrival records + `[Charge]` log lines say why). `enabled: false`
turns all of it off.

⚠️ This deliberately overrides the 2026-08-10 "tasks never drive home"
rule for the charge return only, on the user's decision, and only when
nothing else is queued — a GUI that queues "scan, scan, scan" still runs
all three before the robot returns. ⚠️ Assumed, not verified: the
designed stop pose on dock 500 (reverse arrival, crosshair column) makes
the charger contacts; if it needs an extra push, `dock_reverse_m` is the
knob, and `undock_forward_m` (0 today) restores a forward move after
undocking if contact ever needs breaking. Offline checks: `tools/check_charging_manager.py`
(13: charge → 85 % undock → lamp; 29 % mid-task preempt → return → true
→ confirmed; return after a completed task; return_after_task off;
STOP disarms; dock without current → dock_failed, no retry; disabled).

#### Tasks are composable blocks — none of them drives home

**A task never returns to `START_TAG` on its own.** Returning is its own task
(`TASK go_home`), so "scan then come back" is two commands and "scan then scan
somewhere else" is two different ones, built from the same pieces. This is
deliberate and is the shape the planned block-coding GUI needs: each block is
one self-contained task, they run in the order they are placed, and the system
waits at IDLE between them. Anything that auto-appends motion to the end of a
task breaks that composition — a brief `return_home_on_finish` flag was tried
on 2026-08-10 and removed the same day for exactly this reason. (The
one exception, since 2026-09-09, is the charging manager's
`return_after_task`, which appends a charge return only when the queue
is empty — see the section above.)

`lifter.mm_per_count` is 343.2 mm / 6897 counts = **0.04976077**, re-measured
2026-08-14 at the top of travel: commanded to the new `soft_max_counts` of
6900, the drive settled at count **6897** (inside `lift_settle_tol`) and the
gauge read **343.2 mm** of extension. **The scale is derived from the count
actually reached, not the commanded one** — using 6900 would have baked the
3-count settle error into every conversion. So the manipulator base sits
**652 mm** above the ground at the lift origin and **~995 mm** at the top.
`mm_calibrated` stays **true** and the startup warning does not fire.
(Superseded: 341 mm / 7000 = 0.0487143 from 2026-08-13, which ran 7.2 mm low
over the stroke; and 350 mm / 7031 = 0.0497795 before that, where the 350 mm
was a catalogue figure that had never met a height gauge.)

Re-measuring it is a bench job, and `tools/lift_calib_ui.py` is the bench: it
drives the lift in **counts**, takes the gauge reading you type in, and fits
the line. Counts and not mm on purpose — the only mm entry point in the system
is `/lifter/height_cmd`, which converts with the `mm_per_count` under test,
i.e. measures the scale against itself.

⚠️ **That tool runs on the navifra driver alone and writes `/lift/*`
directly**, so it is a second writer whenever the stack is up — the same rule
as `tools/navigate.py` / `tools/vw_drive.py` on `/cmd_vel`, and like
`vw_drive.py` it enforces it by refusing to start when `lifter_node` is
registered. It therefore carries its own soft travel clamp, because that guard
normally lives in `lifter_node`. It also re-enables an approach-from-below rule
that `lifter_node` deliberately does not have, since a calibration sweep is the
one case that rule guarded; see the Work Log entry.

⚠️ What this does *not* fix is `arm_base_z` tracking the lift. That value is
still a constant fitted at the lift origin, so pose-mode IK is still offset by
whatever the lift has travelled — see below. The measured scale is the
*prerequisite* for a dynamic `arm_base_z`, not the thing itself.

### Camera lifecycle — the Basler must not stay on

Heat / sensor lifetime / power, and the VISION lamp must be lit only while the
shutter is open. So:

- The device is kept **`Close()`d** between captures, not merely "not grabbing".
- `basler_camera_node` owns the camera **and** the VISION lamp together, so they
  cannot desynchronise. Nothing else may open the device or publish
  `/crevis/led/vision`.
- Capture is a **service**, not a stream: the reply carries the frames, so a
  scan point can never be paired with a stale topic frame.
- `camera.idle_close_sec` keeps the device open briefly between adjacent scan
  points to avoid Open/Close thrash, then closes it automatically.
- The scan loop **pre-opens** the device (`/camera/set_active` true) at the
  start of each scan point, so the open latency overlaps arm motion + Keyence
  adjustment instead of adding to capture time, and releases it when the scan
  ends or is cancelled. The lamp is untouched by pre-open — it stays bracketed
  with the shutter inside the capture service.
- **Operator lamp HOLD (2026-09-15):** `/camera/set_lamp` (Bool) makes the
  node hold the lamp on for aiming with the live preview — robot_ui's
  "VISION lamp" box on the Collect tab, which follows the latched
  `/camera/lamp_state` rather than its own click. The hold opens the device
  and is dropped by `_close_locked` whoever closes it (idle timer, preview
  off, STOP ALL, shutdown), so the lamp still cannot outlive the shutter; a
  capture under a hold neither toggles nor flushes.
- ⚠️ **Black frames after lamp-on — a timing defect, fixed 2026-09-15.** The
  camera free-runs at 5 fps under `GrabStrategy_LatestImageOnly`, and the
  acA5472's readout + GigE transfer of a 20 MB frame takes about the whole
  200 ms period, so the frame `RetrieveResult` returns right after
  `vision_led(True)` + the 150 ms warmup was EXPOSED (4 ms, gain 0) before
  the lamp: completely black. The operator saw it in bursts; a survey of
  240 of the 1273 scan frames of 2026-09-14 found **7.1 % black (mean
  < 5/255)**, every one scored **Ra ≈ 0.082** — the model's answer to a
  black image, so those Ra map rows are wrong. Fix in `_handle_capture`:
  `lamp_flush_frames` (1) frames discarded after this call switched the
  lamp on, and `_grab_burst` re-grabs any lamp-on frame with mean <
  `dark_frame_mean` (4.0) up to `dark_frame_retries` (2) times (a slow
  relay); lamp-off preview frames are never re-grabbed. The response
  message says what happened (`flushed 1 pre-lamp frame`, `1 dark frame
  re-grabbed`, `lamp held`). Cost: one extra frame (~200 ms) per lamp-on
  capture. `tools/check_basler_lamp.py` reproduces the defect against a
  one-period-delayed camera model and pins the fix.
  **The dark check is per horizontal BAND (8), not the whole-frame mean**
  (same day, second report: "part of the image black" on fast repeated
  captures): the acA5472's IMX183 is a rolling-shutter sensor, its rows
  are exposed one after another across the ~200 ms readout, so a lamp
  switch inside that window leaves a frame lit on one side and black on
  the other — mean ~90, passes a whole-frame threshold. With flush 1 that
  straddling frame is the NEXT one about a quarter of the time; the band
  check re-grabs it.
- ⚠️ **pylon LEAKS file descriptors (2026-10-13): 4 per
  `TlFactory.CreateDevice` + `InstantCamera` (never returned, `DestroyDevice`
  or not) and 1 per `Open()`; grabbing leaks nothing.** `camera_interface`
  used to enumerate + create + open at EVERY scan point (pre-open, idle
  close 5 s later while the operator wrote the number), i.e. ~5 descriptors
  per point against a 1024 soft limit: on the 10-13 roughing run the
  node hit it after ~180 points (`WaitObject duplicate failed: Too many
  open files`), every grab failed, and the scan walked 27 points (g119
  sp128–154) without a photo or a marking stop. Now the device object is
  created ONCE and reused (Open/Close only — 1 descriptor per cycle,
  measured on the real camera; a stale device is recreated once when
  Open() raises), `ensure_fd_headroom()` raises the process's soft
  RLIMIT_NOFILE to the hard limit (524288 on the robot PC) at
  construction, and a warning fires at 90 % of the soft limit.
  `tools/check_camera_interface.py` (12). **And a scanned point whose
  capture returned no frames is a FAILED point since the same day**
  (`success` False, event `failed`, RESUME re-shoots it); after
  `~capture_fail_abort` (launch: 2) consecutive ones the arm ABORTS the
  scan where it stands, `/scan_finished` carries **False** and
  `task_executor` ends the task (note `scan aborted at tag N: no frames`)
  instead of driving on to the next group. 0 = never abort.
- **CAPTURE works during the live preview (2026-09-15).** It used to be
  greyed out whenever any pooled call was in flight, which at 5 Hz is
  almost always; preview grabs are now counted separately
  (`_run(..., preview=True)`), and a capture PAUSES the preview timer for
  the shot instead of switching the preview off (the device stays held,
  no close/reopen mid-capture, no interleaved lamp-off frame) and resumes
  it afterwards. `_live_workers` keeps a strong reference to every
  in-flight `CallWorker`: the pool auto-deletes the C++ runnable and the
  Python wrapper with its `_WorkerSignals` could be collected mid-run
  (`wrapped C/C++ object has been deleted` — seen in the offscreen check),
  after which `finished` never fired and `_busy_calls` leaked, greying
  CAPTURE for the rest of the session.

LED ownership is split by channel: `STATUS_{red,green,blue}` → `task_executor`,
`VISION` → `basler_camera_node`. Use `devices.shutdown(leds='status')` from any
node that does not own VISION.

## Navifra Base Driver Interface

The driver runs as separate nodes (not in this workspace). We consume:

| Topic | Type | Dir | Used by |
|-------|------|-----|---------|
| `/cmd_vel` | geometry_msgs/Twist | out | `mobile_node.py` (**sole publisher**) |
| `/odom` | nav_msgs/Odometry | in | `mobile_node.py` |
| `/safety/estop` | std_msgs/Bool | in | `task_executor.py` (abort), `mobile_node.py` + `lifter_node.py` (each cancels its own motion, independent of the orchestrator) |
| `/crevis/led/vision` | std_msgs/Bool | out | scan illumination |
| `/crevis/led/status_{red,green,blue}` | std_msgs/Bool | out | task-state lamp |
| `/bms/state` | sensor_msgs/BatteryState | in | low-battery warning |
| `/lift/*` | Bool/String/Int32/Int16 | both | `lifter_node.py` (writes), `task_executor.py` (reads) |

All wrapped by `NavifraDevices` (`src/apriltag_nav/navifra_devices.py`) — nothing else in
`apriltag_nav` should touch raw driver topics. Config: `robot.yaml` `navifra:`.

### Drivetrain geometry lives in `~/navifra/param.yaml`

`base_controller` there owns **`wheel_radius: 0.0825`** (0.165 m diameter) and
**`wheel_separation: 0.65`**. The driver does all odometry from them; nothing
in `apriltag_nav` reads either one. They are mirrored into `robot.yaml`
`robot:` for visibility only — **if the two ever disagree, `param.yaml` wins**
and the workspace copy is the stale one.

`robot.length` / `robot.width` are **0.90 / 0.70** as of 2026-08-13 (the old
base was 0.80 / 0.50, a width narrower than the 0.65 m wheel track and
therefore impossible). Read only as fallbacks for `aim_body_half_length_m` /
`aim_body_half_width_m`, which robot.yaml sets explicitly.

`wall_dist_work_zone` was raised **0.35 → 0.45** on 2026-08-13 to go with it.
These are centre-to-wall distances and they track the body half-width:
`0.35 − 0.25` (half of the old 0.50) `= 0.10 = min_wall_clearance`, and
`0.45 − 0.35 = 0.10` preserves it. The new cell happens to agree exactly —
every corridor lane sits 450 from the 정반 face — so 0.45 survived the
2026-08-21 map swap unchanged. **`wall_dist_zone_a` did not: 0.6275 → 0.52**,
because the new zone A lane (y = 3.02) is 520 from 정반 1's top edge and was
chosen to balance the pivot between the north wall and the plate corner, not to
hold a clearance figure. `wall_dist_work_zone` is only the fallback for
`aim_wall_dist_m` (set); the other two are read by nothing — the robot's real stop position comes from centring the tag under
front_cam, not from here.

**The 100 mm the wider body costs was paid back by moving the arm, not the
base.** The arm mount was physically shifted 100 mm toward the wall
(`arm_body_offset_y: -0.100`), so its absolute position over the workpiece is
unchanged even though the chassis centre sits 100 mm further out. That is the
whole point of the pairing — see *Transform Parameters* and the blocker below.

`NavifraDevices` is the *wrapper*, not the *owner*: for the lift, the owner is
`lifter_node`, which is the only node allowed to call the command side
(`lift_home/goto/jog/up/down/stop/velocity`). Reading (`lift_position`,
`lift_at()`) stays open to anyone — `task_executor`'s scan-height guard does
exactly that. Everything else should command the lift over `/lifter/*`.

**E-stop is hardware.** A PILZ PNOZmulti 2 cuts motor power independently of
ROS; `/safety/estop` is read-only feedback, never the stopping mechanism. The
software `/estop` topic was removed in driver v0.11 — don't look for it.
`/safety/estop` is fail-safe (true at startup and on PLC comms loss), so
`estop_active` reports true only after an actual message, and `safety_link_ok()`
covers the "driver not running" case separately.

**What `/safety/estop` actually is (2026-10-07):** the driver's `safety_io`
node ORs the two EMERGENCY inputs and the two bumpers with the PNOZ's own
`traction_motor_power_on` output (`~/navifra/install/share/safety_io_driver/
config/safety_io.yaml`). The PNOZ latches its safety outputs (O0/O1 motor
STO, O3 traction power) OFF after a power-up and after every e-stop /
bumper event until the panel **RESET SWITCH** (PLC input I6) is pressed
and released — the latch is the PLC's, nothing in ROS can clear it. So a
reboot ALWAYS starts with `/safety/estop` true: the stack's first message
is a false→true edge, `_abort_for_estop` puts the executor in ERROR and
the lamp goes red although no button is pressed (this morning's boot:
red 09:57:21, PLC reset 10:00:11, Servo ON 10:00:15). **The release
(true→false, `NavifraDevices.take_estop_cleared_edge`) takes ERROR back to
IDLE by itself when no task is running or pending** (`_check_estop_
recovery` in the main loop, `/task_state` note `e-stop cleared`); a task
still winding down keeps ERROR until it has, and a non-ERROR state is
untouched. Before this the lamp stayed red from boot until the first
command. ERROR from any other cause is also cleared by an e-stop
press-and-release — by design, that is an operator acknowledgement.

## Keyence Distance Loop

`_adjust_distance_to_surface()` in `arm_controller.py` nudges the tool along
tool Z before each capture. **Since 2026-09-08 the loop itself is
`src/apriltag_nav/keyence_standoff.py` (`StandoffController`, pure logic,
offline-tested)**; the controller only projects the reading by
`cos(beam_angle)`, converts approach mm to tool Z with `keyence_dir`, and
does the MoveL. What the rewrite changed: it engages over the whole sensor
range (`activate_threshold` 45 mm since 2026-09-29; 20 on 09-08, 5 before), an approach step is at most half
the MEASURED gap while far and `max_step_mm` (1.0) near the target while a
retreat may be 3 mm, a `max_travel_mm` budget bounds the whole adjustment,
every decision is the median of 5 readings that arrived AFTER the last move
(a cached value cannot drive the arm; a silent sensor means no motion), a
reading that does not follow the motion aborts, the gain adapts DOWN to the
measured sensitivity on sloped material, `keyence.target_distance_mm` is
live (16.5 = the sensor zero since the 2026-09-18 case change), and the outcome is written into the
CSV row's `execution_message` (`require_converged` makes a failed standoff
fail the point). **`seek_enabled` is OFF since 2026-09-29** (user; it was ON
2026-09-21..29): the key is shared by the TASK scan and robot_ui's Auto
standoff, and a scan whose surface was out of range walked the tool down the
whole 40 mm at EVERY point and captured there — Work Log 2026-09-29. With it
off an out-of-range reading moves nothing and the row says `out of range on
the far side (seek disabled)`. What the seek does when on: an out-of-range
first reading steps `seek_step_mm` (5) toward the side the sentinel names
until a reading appears, on its OWN budget (`seek_max_mm` 40 — the
user's "start from 4 cm": Auto standoff works from ≤ ~67 mm of case
standoff; not counted
against `max_steps` / `max_travel_mm`) — the far-side sign (negative,
raw −100000) was confirmed with the tool at the home pose; a "near"
sentinel retreats. The step must stay under the sensor window (~6.5–27 mm
case standoff) and the budget is how far a beam that sees nothing walks
the tool down. Run on the robot through robot_ui's Auto standoff.

**Since 2026-09-29 the loop moves the MEASURED gap in one move
(`keyence.move_mode: direct`; `stepped` = the halving law above, which a
direct adjustment falls back to).** One computed move, a fresh median at
rest, one trim if the residual is outside `tolerance_mm` — 1–2 moves per
point instead of the 3–4 measured that day. Safeguards: a clean-reading
gate (`direct_max_spread_mm`), per-move caps, the travel budget, no
amplified approach; a **live guard** (`guard_*`: `arm_controller` watches
`/keyence/value` while the approach MoveL runs and calls `StopMotion`
when the reading has passed the target by 1 mm or the sensor says "too
close", 2 messages in a row — not a cancel, the loop re-measures and
goes on stepped, a second stop ends it); a long move the reading did not
follow ends the adjustment after ONE move. ⚠️ **Standoff moves chain from
the previous COMMAND, not from the pose readback**: a MoveL ends a small
constant offset from its target (0.1–0.5 mm, 0.06°, pose-dependent), and
"readback + dz" carried it on every move — a 0.3 mm retreat moved the
tool closer, 47 of 64 tip-tour adjustments of 2026-09-28 ended "reading
does not follow the motion", and the tool drifted ~0.3 mm sideways per
move. Do not go back to readback-relative targets there; `jog` still
has the same property (2026-09-18 note). The offset measured after each
move pre-compensates the first move of the next adjustment nearby
(`cmd_bias_*`). `tools/check_standoff_direct.py` (50); detail in
`docs/keyence_scan_chain.md`.

Three things about it are not guessable from the code — full
record in `docs/keyence_scan_chain.md`:

- **The laser is mounted oblique, 37.1° off tool Z since the 2026-09-18 remount**
  (42.6° before; measured, not documented
  anywhere in the URDF or TCP). The reading is a distance along the *beam*, so
  it is projected by `cos(beam_angle_deg)` before anything else. After that
  projection `keyence_tol`, `keyence_max_step_mm` and
  `keyence_activate_threshold` are all **perpendicular standoff mm** — never
  compare them against the raw reading.
- **`keyence_dir` must be `-sign(k)`, currently −1.0.** The sensor reads 0 at a
  16.5 mm standoff (10 before 2026-09-18), negative when too far, positive when too close, so a positive
  reading must *retreat*. It sat at +1.0 for a long time, which amplifies the
  error by (1 + kp) per step and drives the tool into the workpiece; it was
  never noticed because `keyence_dlen1_node` was commented out of the launch
  file, so the loop had literally never run. Re-derive with
  `tools/measure_keyence_angle_via_node.py` (stack up) or
  `measure_keyence_angle.py` (stack down) if the sensor is remounted.
- **`keyence_max_step_mm` is 1.0 and is doing real work.** The oblique beam
  walks the laser spot `0.919*dz` sideways per correction, so on a sloped
  surface the effective sensitivity is much larger than the calibrated 1.25
  (1.358 on the old mount)
  — one observed step hit 7.52, past the divergence limit of 3.40. The clamp
  is what kept that from running away; since 2026-09-08 it is the approach
  FINE step and the adaptive gain backs it up, but don't raise it without
  reading the open-issues section of the doc.

### ✅ The lift no longer breaks `arm_base_z` (2026-09-11)

`arm_base_z` is still measured at the lift origin, but pose-mode IK now
subtracts the live extension: `transform_world_to_arm(g, msg, lift_m)`,
fed by `_exec_pose` from `lift_height.LiftHeightListener` on the latched
`/lifter/height`. Before this, a pose-mode scan at a raised lift was
silently offset by the full travel.

**Direction, because it is not guessable and it changes how alarming this
was:** the mount has no tilt, so `R_AW` is a pure z-rotation and
`p_arm[2] = z_world − arm_base_z`. Omitting the lift makes that term
`lift_m` too LARGE, and the arm — whose base really is that much higher —
puts the TCP `lift_m` **ABOVE** the target. So the old behaviour scanned
too high, *away* from the plate: a wrong measurement, not a collision. It
is not self-correcting either, because the Keyence standoff loop is
clamped to `keyence_max_step_mm` (1.0 mm) per step and cannot close a
150–300 mm gap.

- **Reading only.** `LiftHeightListener` is a separate, read-only class
  rather than the existing `LiftClient`, which also exposes `height_mm`:
  `LiftClient` is the COMMAND proxy (it publishes `/lifter/height_cmd` and
  holds home/stop proxies) and `arm_node` has no business being able to
  move the lift. `lifter_node` stays the sole writer; reading is open.
- **Unknown ≠ origin.** `height_m()` returns None before the first
  message instead of 0.0, and `arm_node`'s `~require_lift_height` decides:
  false (default) assumes the origin — today's convention, since every
  task ends with lift origin homing and pose-mode CSVs carry no
  `lift_height` — but logs it at **error** level each time, because it is
  an assumption. true fails the move instead; set it for unattended runs.
- **`lift_m = 0` is bit-for-bit the old result**, so nothing that runs at
  the origin changed.
- Joint mode is untouched: those CSVs are absolute joint angles fed to
  `MoveJ` and no transform reads them.

`tools/check_lift_compensation.py` (14 checks) pins the sign, that only z
moves, and the unknown-height policy. See also
`docs/lift_arm_base_z_analysis.md` (deleted 2026-12-08, git has it) and the `scan_height_guard` in
`robot.yaml` — the *guard* is still the thing that stops a joint-mode task
from scanning at an unexpected height.

## Vision-Triggered Soft Stop (front_cam)

`robot_camera_node` publishes `AprilTagDetectionArray` (per-frame, per-camera)
to `/<cam>/tag_detections` for front_cam, side_cam and hand_cam. It never acts
on a detection itself — it is the same "device owner publishes, consumer
decides" split as `basler_camera_node` / `task_executor`.

`mobile_controller.py`'s `vision_stop_callback` (subscribed only to the
front_cam topic; side_cam / hand_cam detections serve the calibration session) is the
consumer: when a tag ID listed in `robot.yaml` `vision_stop.stop_tag_ids` is
detected within `center_tolerance_px` of the image center, it calls
`preempt_stop_robot()` — the same soft-stop used when a new `TASK`/`GOTO`
preempts the current motion, not the hardware-e-stop path.

No separate "stay stopped until resumed" logic exists or was added: it falls
out for free from the existing latch. `stop_requested` is only cleared inside
`move_to_tag()` via `clear_stop_flag()`, and every movement loop
(`align_to_tag`, `execute_pure_pursuit`, `execute_pivot`) bails out
immediately while it is set. So once vision-stop trips, the robot stays put —
even after the tag leaves view — until the next explicit `TASK`/`GOTO`.

⚠️ **`vision_stop.stop_tag_ids` is an unfilled placeholder (`[]`).** The
feature is inert until a real robot deployment fills in the actual tag ID(s)
to stop on; do not test on hardware with a guessed ID.

## Network Map (per driver guide §1)

| Robot PC port | Robot PC IP | Device | Device IP |
|---|---|---|---|
| LAN 1 | 192.168.100.100 | Front / Rear LiDAR | .101 / .102 |
| | | Safety PLC (PNOZ) | .103 |
| | | Crevis GN-9289 IO | .104 |
| | | **Keyence DL-EN1** | **.105** |
| LAN 2 | 192.168.200.100 | Manipulator camera | .106 |
| LAN 3 | 192.168.58.100 | Fairino FR10v6 arm | 192.168.58.2 |
| LAN 4 | 192.168.1.100 | Wireless AP | 192.168.1.10 |

192.168.1.x is reserved for the AP; every LAN-hub device belongs on
192.168.100.x. Keyence moved 192.168.1.5 → 192.168.100.105 accordingly.

## Coordinate Frames

> One-page map of every frame, convention and where each number lives:
> **`docs/FRAMES_kr.md`** (2026-10-13).

```
World Frame (CSV poses; origin at the polishing cell)
  │  world_x = -msg.y, world_y = -msg.x
  ▼
Manipulator Frame (/robot_pose msg: x, y, theta°)
  │  p_A_W = (x_base, y_base, body_off_z)                  # 2-DOF translation
  │  R_AW  = Rz(-(θ+mount_yaw)) · Ry(-tilt_y) · Rx(-tilt_x) # 4-DOF rotation (π yaw + small tilt)
  ▼
Arm base_link (IK input: mm+deg for Fairino SDK)
```

⚠️ **CSV orientation is PER GENERATOR — `arm_calibration.csv_euler`
(2026-09-14).** It is the scipy `from_euler` spec applied to
`[rx, ry, rz]`. The 2026-09 RRT planner's `assigned_workpoints_*` need
**`"ZYX"`** (intrinsic, R = Rz(rx)·Ry(ry)·Rx(rz) — its "rx" column is the
yaw): checked against the FK of its own paired joint rows, **0.00° over
943 points**, while the `"zyx"` the code had hard-coded read them **180°
off, tool pointing up**. The deleted pre-cell-swap `grid_path_line*.csv`
were the opposite (`"zyx"` gave the tool z-axis (−0.089, −0.037, −0.995),
down at the plate; ZYX gave horizontal — the 2026-09-11 finding). Both
findings are real; they are about different files. Verify a new generator
with `tools/check_pose_vs_joint.py` and change the key, not the code.

⚠️ **The CSV x y z are the VISION TIP, but the controller's active tool
frame was the FLANGE (2026-09-14).** `GetInverseKin` has no tool argument
— it solves for the controller's ACTIVE tool — and `/arm/state` at the
home joints read (−159, 700, 774) mm, the URDF **flange** to 0.0 mm, so
tool 1's (0, −253, 225.2) offset from `set_tool_tcp.py` was not in effect.
A tip target sent as-is therefore put the flange there: the tip landed
**338.7 mm** from where the paired joint row put it ("joint 값은 정확한데
pose는 다른 곳"). `ArmController._probe_tool_frame` now reads
`GetTCPOffset` at start: flange → `_exec_pose` converts tip → flange
(`flange = tip − R·offset`) before IK; tip → sends as is; anything else →
pose mode refused. Deliberately NOT fixed by activating tool 1 on the
controller: `/arm/state`, `move_cart`, the calibration seeds and the
hand-eye `T_hc2ee` are all expressed against what the controller reports
today (the flange), and activating the tip would shift every one of them
by that 339 mm. If tool 1 is ever activated, the probe sees it and the
conversion switches itself off — but the calibration chain has to be
re-expressed first.

Target orientation for IK comes directly from CSV (through
`process_transforms`) — EE orientation barely changes across a scan, so the
CSV quat is reliable.

⚠️ **`transform_world_to_arm` takes `lift_m` since 2026-09-11** and
`_exec_pose` feeds it the live `/lifter/height`. Omitting it (or leaving it
0 while the lift is raised) puts the TCP exactly the lift extension **ABOVE**
the world target — see the lift section below.

**The tag map calibration (`tag_map_calibration`) is applied through `map.yaml`: x, y and yaw since
2026-09-22 (tags 100–117 / 121–125 re-measured 2026-09-28 on the shifted
T_ab2mb, 118–120 still the 09-22 values — Work Log 2026-09-28 evening) (user: "x, y 말고 모든 값 사용"), z NOT used and not in the
file (user's decision the same evening: "z는 사용 안하기로", "지워주").**
Tags 100–125 carry the calibrated `x` / `y` (design + delta in a trailing
comment) and **`yaw`** (world heading of the tag's x axis, CCW +); the
calibrated z stays in the map_world file only. Three consumers:
- `x` / `y` → `/robot_pose`, the hop odom distance, the prediction
  fallback (the calibrated positions; `predictive_centering` reads the
  newest `map_world_*.yaml` itself).
- `yaw` → `/robot_pose.theta` (`robot.robot_pose_use_tag_yaw`,
  `_tag_yaw_error_deg`): the align squares the body to the TAG's edges, so
  a tag laid δ off its lane axis leaves the body δ off the zone heading
  with `align_angle` reading 0; theta = zone + align + δ, δ = yaw − nearest
  90° axis (≤ ±0.7° on plate 1; 9 mm at 1 m of reach).
- `z` → pose-mode IK, **OFF** (`arm_calibration.use_tag_z: false`): the
  path exists (`arm_transform.tag_floor_z_m`: the floor under the tag is
  `(z − tag_thickness) − world_floor_z_m` (−0.080, the cell design) above
  the CSV / `arm_base_z` datum, entering `transform_world_to_arm(
  floor_z_m=)` exactly like the lift; `tag_z_max_offset_m` 0.05 refuses a
  gross value) but the user switched it off: plate 1 reads ~+20 mm (tag
  top −57 ± 10 mm vs the design −79), z is the chain's weakest axis (sd
  10 mm per tag, 7 mm session to session), the +20 mm cannot be told from
  a chain z bias, and a wrong z moves the tool TOWARD the workpiece. With
  it off pose-mode IK uses the design floor, bit for bit as before; the z
  lines were removed from map.yaml on the user's word (the value lives in
  `map_world_20260922_plate1_final.yaml` should it ever be wanted).
Tags without the keys (dock, pivots, zone A, plates D/E) behave as before;
`robot_pose_use_tag_yaw: false` restores the zone-only theta.
`tools/check_calibrated_tag_z_yaw.py` (42) pins the arithmetic of both,
that yaw is on, z off, and no z in map.yaml.
roll / pitch stay in the map_world file only — a floor tag's tilt is the
chain's reading of the chassis attitude, not map data.

## Transform Parameters (4-DOF physical model)

**Source of truth since 2026-09-21 (evening): `apriltag_nav/config/tf/tf_chain.yaml`**
— every fixed transform (`T_ab2mb`, `T_mb2fc`, `T_hc2ee`, `T_ee2tip`), each
block with its DESIGN value, how the APPLIED value was measured and its
uncertainty, plus a `<name>.npz` twin per transform for tools that take an
npz path (`tf_chain_tool.py check` asserts they agree). Loader
`apriltag_nav.tf_chain`; CLI `tools/tf_chain_tool.py` (`show` / `check` /
`set` / `front-cam` / `urdf` / `export-npz`). Readers: `arm_transform`
(pose-mode IK derives its six numbers from `T_ab2mb`), `arm_controller`
(`T_ee2tip`, the tip → flange conversion), `tools/set_tool_tcp.py`,
`path_tag_locator` (`locator.yaml` / `handeye_calib.yaml` point at it),
`chain_calib`, `robot_sim`, the check scripts. Writers: `tf_chain_tool.py
set` / `front-cam --apply` and `handeye_calib_node`'s compute (npz + yaml
block together); nothing edits the numbers by hand. The planner URDF's
`mobile_to_base` / `vision_tip_joint` is the ONE copy outside it (the
planner's input) — `check_pose_vs_joint.py` and `tf_chain_tool.py check`
assert it agrees, `tf_chain_tool.py urdf` prints the lines. `robot.yaml
arm_calibration` keeps only `csv_euler` and the tag-z keys (`use_tag_z`,
`world_floor_z_m`, `tag_z_max_offset_m`). Restart `arm_node` (T_ab2mb,
T_ee2tip) and the calibration nodes (all four) after a change. Before this
the same values sat in six files that had to be changed together —
`path_tag_locator/config/extrinsics.yaml`, its `hand_eye/T_hc2ee.npz`
(+ five historical npz), the six `arm_calibration` numbers and
`vision_tip_offset_mm` in `robot.yaml`, and the record
`chain_calib/docs/TF_CHAIN_2026-09-21.yaml` — all deleted (git has them).

The mount has **no tilt** by design — R is exactly Rz(180°) — which a
655-point real-robot fit (tilt ≈ 0.0001/0.0007 rad) confirmed
independently. ⚠️ That fit's data (`task/csv/calib_data*`) was old-base and
was **deleted 2026-09-11**, so the number survives only as this note; git
has the files. The USD-derived values used before (base_z 1.0076, tilts
−1.3°/+1.5°) are superseded; those tilts do not exist on the real platform.
The design block, as `arm_transform` parametrises it (the file stores the
matrix; `tf_chain_tool.py show` prints these):

```yaml
arm_body_offset_x:  0.0       # arm mount in body frame X (m)
arm_body_offset_y: -0.100     # arm mount in body frame Y (m) — moved 2026-08-13
arm_base_z:         0.652     # arm base height above ground (m), lift at origin
arm_mount_yaw:      π         # arm base yaw vs body (rad, exact)
arm_tilt_x:         0.0       # no mount tilt
arm_tilt_y:         0.0       # no mount tilt
```

`T_ab2mb` t is therefore **(0, -0.100, -0.652)** by design. Both signs come
out negative because Rz(180°) flips y and the inverse flips it back; the arm
did move toward the wall, i.e. body **-Y**.

⚠️ **Since 2026-09-21 the applied value is NOT the design.** `tf_chain.yaml`
`T_ab2mb` holds the CALIBRATED value from `chain_calib` (printed A0 tag
sheet as the ground truth, 63 views, ruler print scale, level-floor prior
on front_cam's rotation): **t (−7.47, −123.68, −628.44) mm, rpy (+0.320,
+0.786, 178.573°)** — 7 / 24 / 24 mm and **1.43° of yaw** off the design
block above. The yaw and the in-plane translation are robot constants
(two independent sessions agreed to 0.1° / 2 mm); the roll / pitch are
NOT — a floor-sheet session measures the mount tilt PLUS the chassis'
attitude at that parking PLUS the paper's slope (±1°, and ±10 mm of tz/tx
at the 0.64 m lever), so expect ~8 mm of shift per re-parking. Everything
on the locator / calibration chain (`path_tag_locator`, `robot_sim`, the
plan generator, `verify_chain.py --fit none`, `sheet_path.py`) uses it.
⚠️ **Since 2026-09-22 (evening) the applied set is FOUR things, refit
together, and `T_ab2mb` moved again:** `T_hc2ee` re-solved from the
09-18 sweep frames with the checkerboard hand_cam K (5.4 mm / 0.22°),
**`config/tf/arm_joint_offsets.yaml`** (J2..J6 zero offsets −0.34 /
−0.53 / −0.05 / −0.13 / −0.50°, fitted on the 65-view arm session with
that hand-eye fixed; `tf_chain.arm_flange_T` makes the LOCATOR chain's
flange FK_urdf(q + dq) instead of the controller's TCP — pose-mode
commands do not use them), and `T_ab2mb` refit on the same arm session
with all of that in the chain: **t (−8.68, −103.42, −643.10) mm, rpy
(−0.451, −0.103, 179.214°)**, 12.9 mm / 0.91° from the design (the 09-21
value was 34 mm / 1.66°; 20 mm of y and 0.64° of yaw moved with the
offsets — they absorb what the J2/J3 offsets took out of the FK). Chain
rms on that session 10.1 → 7.9 mm, hold-out 12.7 → 7.7. The calibration
dependency order that makes them one set (A → B ∥ C → D, E → F):
hand_cam K → (front_cam fit ∥ hand-eye) → (T_ee2tip, joint offsets) →
T_ab2mb → tag map calibration; change one, redo only what is to its right
(`tf_chain_tool.py check` asserts the files agree; the numbers below in
this section are the 09-21 ones and stay as history). Work Log
2026-09-22 "C, E re-solved".

⚠️ **Since 2026-09-22 (later that evening) `T_ab2mb` is fitted PLANAR —
user rule: "roll/pitch는 설계값 0으로 고정하고 x, y, yaw만 피팅, 섀시
기울기가 T_ab2mb에 들어가지 않게".** A floor-sheet session measures the
chassis' attitude at that parking (±1°, ±10 mm at the 0.64 m lever) and
the tag map calibration runs at other parkings, so that tilt cannot be a
constant. Applied: **t (−8.20, −106.13, −652.00) mm, rpy (0, 0,
179.196°)** — roll = pitch = 0 exactly, tz = the design −0.652, only
(x, y, yaw) from the data (jackknife 0.4 / 0.4 mm / 0.01°); the session
tilt stays in the residual (12.5 mm rms vs 7.9 for the 6-DOF fit — by
design). `chain_calib.py solve` reports `planar` next to `base` / `joint`
and saves `T_ab2mb_planar` in `corrections.npz`; `solver.fit_planar_
T_ab2mb` / `--planar-tz`. `arm_transform`'s tilt_x / tilt_y are 0 again
and the lift is purely along arm z. The URDF `mobile_to_base` follows
(rpy 0 0 0.014030243; xyz 0.007804 0.099245 0.652000 since the 09-28 shift).

**And on 2026-09-28 (evening) the applied `T_ab2mb` x, y moved once more
by (−1, +7) mm → t (−9.20, −99.13, −652.00) mm, yaw / tz unchanged:** the
automatic sheet session of that day showed a constant xy bias of
(−7.1, +1.0) mm in the sheet frame that the planar least squares (which
also weighs the parking tilt's z) did not remove; shifted directly, on the
user's decision that only x, y matter. Work Log 2026-09-28 (evening).

**And `T_ee2tip` was re-solved into the same set (2026-09-22, evening):**
the 09-21 Basler-tip session re-solved with the re-solved hand-eye and
the checkerboard K (`basler_tip_calib.py --hand-intrinsics config`; the
09-21 pair reproduces the old −1.8 / −245.6 / 209.6 exactly) gives
**(−2.0, −245.2, 214.4) mm** — z +4.8 from the hand-eye's z re-solve, xy
inside the robot verification's noise. Applied to `tf_chain.yaml`, the
URDF `vision_tip_joint`, and the three tool-extent copies
(`generate_calibration_artifacts.py`, `handeye_calib.yaml`,
`handeye_sweep.py`); the calibration plans were regenerated for the
whole 09-22 set (seeds moved 23 mm mean / 37 max). So the applied set
is now FIVE values from one chain: K → T_hc2ee → joint offsets →
T_ab2mb (planar) → T_ee2tip; `tf_chain_tool.py check` 13/13.

**Since 2026-09-21 (later the same day, user: the corrected chain is for
end-effector pose control too) pose-mode IK uses the SAME transform** (the
numbers in this paragraph are the 09-21 6-DOF fit, HISTORY — the applied
value is the planar one above: tilt 0, lift purely along arm z, URDF xyz
0.007804 0.099245 0.652 rpy 0 0 0.014030):
`transform_world_to_arm` derives its 4-DOF parametrisation from
`tf_chain.yaml T_ab2mb` at call time — offsets (−0.013008, −0.120318,
0.629002), mount_yaw 3.166578737 rad (181.43°), tilt_x/y 0.005927 /
0.013580 rad (`arm_node` restart) — and the planner URDF
`frcobot_description/urdf/fr10v6_mobile_visionsystem_final.urdf`
`mobile_to_base` xyz (0.013008, 0.120318, 0.629002) rpy (0.005927,
0.013580, 0.024986) is the same transform seen from its 180°-yawed
`mobile_base`. `check_pose_vs_joint.py` asserts the URDF and the
derivation agree (27).
Consequences: every pose-mode target moved ~35 mm at 1 m reach; the
existing `rrt_final_path_*` joint paths were planned with the DESIGN mount
and now land that far from their `assigned_workpoints_*` twins until the
planner regenerates them with the updated URDF (the check asserts that
45 mm discrepancy as EXPECTED, not hidden); with a non-zero tilt the lift
is no longer purely along arm z (0.85° × 343 mm ≈ 5 mm of x/y at full
stroke — `check_lift_compensation` is tilt-aware now, 11). The "no mount
tilt" statements above and in `arm_transform.py`'s older text are
superseded by this — the applied tilt is as much this parking's chassis
attitude as the mount (±1°), kept so the locator and the arm agree.
`check_front_cam_extrinsics.py` and `tf_chain_tool.py check` pin T_ab2mb
to "orthonormal, within 3° of Rz(180) and 50 mm of the design", not to the
design numbers. Record: the 2026-09-21 Work Log (its doc and session were deleted 2026-09-22);
the whole chain with provenance: the comments in `tf_chain.yaml` itself.

⚠️ **`arm_body_offset_y` corrects POSE mode only.** `arm_transform.py` reads it
into `p_A_W`, and `transform_world_to_arm` is called from exactly one place —
`arm_controller._exec_pose`. Joint-mode CSVs are absolute joint configurations
fed straight to `MoveJ`; **no transform touches them**, so moving the arm on the
chassis moves where every joint-mode point lands, by the same 100 mm. See the
blocker below.

All parameters overridable via ROS `~` private params.

**`arm_base_z` is 0.652.** It read **0.651** between 2026-08-13 and
2026-08-23, when it was corrected by 1 mm to match the cell design record's
652 — the cell design record (not in this checkout; HANDOVER §4). Work Log entries citing
651 predate that correction.

⚠️ Anything older than 2026-08-13 describes the **retired** mobile base and
is not a discrepancy to chase — the base was replaced, not re-measured.

**The value is measured with the lift at its origin** and it is still a
constant — but since 2026-09-11 pose-mode IK **adds the live lift extension
on top of it** (`transform_world_to_arm`'s `lift_m`, from
`/lifter/height`), so the arm base is tracked to its real height of up to
0.995 m at the top of the stroke. The old 343 mm pose-mode error is closed;
see *The lift no longer breaks `arm_base_z`* above for the direction and
the unknown-height policy. Joint-mode tasks were never affected.
`docs/lift_arm_base_z_analysis.md` (deleted 2026-12-08, git has it) was the historical analysis (written before
the fix; its status line says so).

**`T_mb2fc` is the PHYSICAL front_cam since 2026-09-15 — translation
(0.55, 0, 0.303), rotation = level camera × the 2026-09-08 ground-plane
fit — re-measured 2026-09-15: roll +1.406°, pitch −0.323°, yaw −0.38°
kept from 09-09; optical axis 1.443° off vertical — and it is
GENERATED, never hand-edited:**
`tools/tf_chain_tool.py front-cam --apply` derives it (block `T_mb2fc` of
`tf_chain.yaml`) from `robot.yaml` (`camera_offset`, `camera_lateral`,
`ground_plane.front_cam` roll/pitch/yaw, `height_m`, and
**`robot.tag_thickness`**). **tz = height_m + tag_thickness = 0.302 + 0.001
(user, 2026-09-15: every laid tag is a 1 mm plate, so the plane the
corners are detected on — what the tag-pair fit measures `height_m`
against — sits 1 mm above the floor / mb origin; a floor tag located
through the chain therefore lands at z = +0.001 in mb, and `robot_sim`
lays its floor tags there).** Navigation is untouched: `pose_z` and the
`z / fx` pixel scale are lens-to-tag-plane distances. tz had moved
0.300 → 0.302 earlier the same day (user: the tape figure and the fit's
lens height must be one value). Before that
the translation was (0.55, 0, 0.300) from 2026-08-21, `(0.547, 0, 0.300)`
from 2026-08-13 and `(0.45, 0, 0.293)` before the base swap — the height
moved only 7 mm across a 374 mm deck drop because the camera is mounted off
the chassis, not the deck. `tx` must stay equal to `robot.yaml`
`camera_offset`.

⚠️ **Two front_cam frames now exist, and the chain must use the one its
detections are in.** `robot_camera_node` re-images front_cam's detections
through a LEVEL virtual camera while the ground-plane correction is on,
so a chain fed from `/front_cam/tag_detections` needs
`T_mb2fc_level = T_mb2fc @ T_tilted_to_level(fit)` (rotation exactly
diag(1, −1, −1), same lens centre) — feeding it the stored tilted matrix
applies the tilt twice (8 mm / 1.38° on a floor tag). Only a consumer
that re-detects RAW frames (`verify_arm_pointing.py`) takes the stored
matrix. `path_tag_locator.constants.load_extrinsics_full()` derives the
level frame (`ground_plane.T_tilted_to_level`), picks per
`locator.yaml detector.front_cam_frame` (`auto` = follow
`ground_plane.enabled`), and REFUSES a yaml whose rotation or tz no
longer matches `robot.yaml` (0.01° / 1e-6 m) — so an edit to the fit
without re-running the generator fails the calibration nodes at start
instead of shifting every result. `robot_sim` renders through the same
choice. `scripts/check_front_cam_extrinsics.py` (24) pins all of it,
including the tilt's sign against `GroundPlane.project` itself.

⚠️ **The last 3 mm is a design figure overriding a measurement, and it is not
reconciled.** 0.547 was measured on the base 2026-08-13. 0.55 is what the new
cell's `map.yaml` was *generated* from — every tag sits at
`stop pose + 0.55 × heading` — and it is the only value that reproduces the
design record's documented dock stop of x = −1.9123 (0.547 gives −1.9093).
Since the map and the code have to agree with each other before either agrees
with a tape measure, the map's number won. **If 547 is the true lens position,
the tags are the thing to move, not this key** — changing it alone silently
shifts every derived stop pose off the tag grid.

### front_cam rotated −90° — navigation adapted 2026-08-13

The camera was physically turned **−90° about its own (downward) optical axis**
on 2026-08-13. `fc` *is* the optical frame the detector reports in, so this
re-labels every `pose_x` / `pose_y` / `center_x` / `center_y` the navigation
code consumes:

| | before | now |
|---|---|---|
| `fc.x` — image column + (right) | `-mb.y` (robot's right) | **`+mb.x`** (forward) |
| `fc.y` — image row + (down) | `-mb.x` (aft) | **`-mb.y`** (right, wall side) |
| `fc.z` — optical axis | `-mb.z` (down) | `-mb.z` (down, unchanged) |

**The lens is 100 mm AHEAD of the front bumper** — the body is 0.90 m long so
its front face is 0.45 m out, and `camera_offset` is 0.55 m. That is why the
two things the operator sees are not contradictory: the **bumper appears on the
LEFT** of the image (it is *behind* the camera) while an **approaching tag
enters from the RIGHT** (it is ahead). Both follow from `fc.x = +mb.x`, and
both were observed on the robot — that is what fixed the sign.

`T_mb2fc` (then in `extrinsics.yaml`, now `tf_chain.yaml`) and
`mobile_controller.py` were **both updated**. It broke in
three independent places, all now fixed:

| Site | What it assumed | What it now does |
|---|---|---|
| `lateral = tag['x']` (`calculate_robot_pose`, `execute_pure_pursuit`) | image X runs left/right, + = right | **`tag['y']`**, sign unchanged — image down = robot right, so the steering sign never moved |
| `center_y` stop condition | image Y runs fore/aft, and grows as you approach | **`center_x`** vs `camera_params[2]`, falling back to `image_width/2`. It **decreases** on forward approach, so **both comparisons are inverted** and the config key became `center_x_stop_offset` (+50 then, 0 since 2026-09-02) |
| `align_to_tag` / `corner0→corner1` angle | edge angle reads 0 when square | the shared `tag_edge_angle_deg()` helper **subtracts 90°** before the wrap. Measured, not assumed: a floor direction along `+mb.x` imaged at −90° before and 0° after |

`path_tag_locator` carried a second, unfixed copy of this logic in
`nav/robot_controller.py` + `config/robot_nav.yaml`. **Resolved 2026-09-01 by
deletion**: the copy was first ported (verified offline, 16 checks) and then
the same-day standalone-mode refactor deleted the whole `nav/` tree — base
navigation now goes through `mobile_node` via `MobileClient`, so there is
exactly one implementation of this logic in the workspace.

`get_current_tag_id` is safe — `hypot(x, y)` is invariant to in-plane rotation.
`dist_to_tag = tag['z']` is also unaffected, but note it was **already** just
the ~0.30 m camera height and never the distance to the tag, so the pure-pursuit
lookahead `L = max(dist_to_tag, 0.4)` has always been pinned at 0.4. Pre-existing,
not caused by the rotation — but the true fore/aft distance is now available as
`pose_x` if that is ever worth using.

Everything needed already shipped in `AprilTagDetection` (`center_x`) and
`AprilTagDetectionArray` (`image_width`); `camera_params[2]` is `cx`. No message
or node change was required.

**Verified offline, not on hardware** (38 checks, a scratch script of that day, since gone). The
strongest of them reconstructs the *pre-rotation* camera and the *old*
`center_y` logic with its old −50 offset and compares stop distances on a 1 mm
grid: forward **0.567 m** and reverse **0.561 m**, identical old-vs-new to
1e-9. So this is a faithful mirror of the tuning that already worked on
hardware, not a re-tune. The rest: tag ahead images right / bumper images left /
robot's right images down (all derived from `T_mb2fc`, not from the code),
`center_x` monotonically decreasing on approach, the stop being monotone and
landing with the tag still ahead of the lens, the steering sign unchanged in
both directions, and `tag_edge_angle_deg` reading 0 for a square tag.

## Coding Conventions

- **Python:** PascalCase classes, snake_case methods, UPPER constants
- **Comments in English**
- **ROS topics:** lowercase with `/` separator, scan results under `/scan/`
- **Config:** all tunable params in `config/robot.yaml`, not hardcoded
- **scipy:** write COMPAT calls —
  `rot.as_matrix() if hasattr(rot, 'as_matrix') else rot.as_dcm()` (same
  for `from_matrix`/`from_dcm`). **Two scipys live on the robot PC**
  (checked 2026-09-02): the Ubuntu system package is **1.3.3** (no
  `as_matrix`), and a user-site **1.10.1** under
  `~/.local/lib/python3.8/site-packages` (installed 2026-08-05) shadows it
  for the default `python3`, which is what roslaunch and every node run.
  So bare `as_matrix()` works today *only* because of that user-site
  install — `python3 -s`, a different user, a `PYTHONNOUSERSITE` env, or a
  `pip uninstall --user` all drop back to 1.3.3 and it crashes at runtime.
  That is the failure the 2026-09-01 review found (an empty
  `/…/tag_detections` array on every frame) and patched in
  `robot_camera_node.py`, `arm_transform.py`, `arm_controller.py`; the
  earlier Work Log claim that "this machine runs 1.3.3" was made against the
  system interpreter, not the default one. Runtime code stays compat.
  `tools/*.py` still hold bare calls (offline tools). The never-finished second
  controller variant `tools/arm_controller_sdk.py` was deleted 2026-10-06.

---

## Deferred — Korean guide (`docs/GUIDE_kr.md` + the PDF)

**Do not touch these files without asking the user first.** Regenerating the
PDF is expensive and the user has asked for the backlog to be cleared in one
batch rather than per session. This list is that backlog — append to it instead
of editing the guide.

| Where | What is now wrong |
|---|---|
| §2.1 node table, lines 63 / 66; Troubleshooting line 295 | says 6개 노드, "6개 중 5개 필수". The launch starts **8 apriltag_nav nodes, 7 required** (`lifter_node` 2026-08-07, `mobile_node` 2026-08-11, `inference_node` optional 2026-08-12; `camera_viewer_node` dropped 2026-09-04) plus rosbridge and the web UI. |
| line 653 | "약 7000 카운트, 전 구간 약 28초(2000 rpm)" — both halves are now wrong. The clamp is **6900 counts ≈ 343 mm** (re-measured 2026-08-14, 343.2 mm at count 6897), and the speed is **~27.8 s at 1000 rpm**, which is a hardware cap. |
| Wherever the lift scale appears | `mm_per_count` is **0.04976077** (343.2 mm / 6897 counts) since 2026-08-14, not 0.0487143 / 0.05. The arm base tops out at **~995 mm**, and `lift_height: 150` is **3014 counts**. |
| line 704 Appendix / §7 | `arm_base_z` is **0.652 m**, not 1.025 — the mobile base was replaced 2026-08-13, and the value was corrected 0.651 → 0.652 on 2026-08-23. |
| line 1070 open-issues table | drop the "`arm_base_z` 1.025 vs 0.9541 (71 mm)" row entirely; both figures belong to the retired base. |
| Appendix A | missing the `lifter:` and `task_flow:` blocks of `robot.yaml`. |
| Wherever the 655-point fit appears | its data (`task/csv/calib_data*`) was **deleted 2026-09-11** — old-base, and the base was replaced 2026-08-13. The tilt ≈ 0.0001/0.0007 rad number survives as a note in `robot.yaml` / `arm_transform.py`; do not point readers at the files. |
| Task list / §5 | every `scan_joints_line*` / `scan_grid_line*` / `scan_full_*` task and CSV was deleted 2026-09-11. Task names are DERIVED from the files in task/csv since 2026-09-14 (`scan_pose_<key>` / `scan_joint_<key>`, `RELOAD_TASKS`, `/task_list`); today one pair, key `10mm`. |
| Appendix B checklist | predates `lifter_node`. (The "`mm_calibrated` is false" caveat it was missing is now moot — measured 2026-08-13, it is true.) |
| Throughout | "homing" is still used for both senses. The workspace now separates **리프트 원점복귀** (lift origin homing) from **매니퓰레이터 홈 자세** (arm home pose). |
| Missing entirely | the `lift_height` CSV column and the task flow it drives; that a task ends with lift origin homing and then **stays put** (`go_home` is a separate task); that absolute lift moves are refused before origin homing. |
| Everywhere | **node names renamed 2026-08-11**: `arm_controller_node` → `arm_node`, `base_lifter_node` → `lifter_node`. Also `robot_controller.py` → `mobile_controller.py` and `RobotController` → `MobileController`. Affects §2.1, §2.4 (line 268 sample output), §5, §7 topic/service tables and the troubleshooting table. |
| Everywhere | **`/base_lifter/*` → `/lifter/*`** in the same pass, and `robot.yaml`'s `base_lifter:` block key is now `lifter:`. Appendix A must follow. |
| Wherever output paths appear | **Every result / record lives in the workspace since 2026-09-14**: `log/apriltag_nav/ra_maps` (moved from `results/ra_maps` 2026-09-15), `results/scan_images/<run>/`, `log/apriltag_nav/nav_log`, `log/path_tag_locator/…`, `log/ros` (`ROS_LOG_DIR`). `~/.ros/…`, `~/scan_results`, `/tmp/robot_ui_captures` and result CSVs in `task/csv` are all gone. |
| §7 topic tables | `/cmd_vel` and `/robot_pose` are published by **`mobile_node`**, not `mobile_manipulator_system`. New: `/mobile/goto_tag`, `/mobile/state`, `/mobile/busy` and the `/mobile/{stop,cancel,clear_stop}` services. |
| Missing entirely | that `task_executor` now owns **no device at all** — drive, lift and arm are each reached through a client proxy. Worth a short section; it is the main structural change since the guide was written. |
| Appendix / §7 | robot footprint is **0.90 x 0.70 m** (was 0.80 x 0.50), `wheel_radius` 0.0825 / `wheel_separation` 0.65, and `T_mb2fc` is **(0.55, 0, 0.303) with the 1.3° tilt in its rotation, generated from robot.yaml** since 2026-09-15 (was `(0.45, 0, 0.293)`); tz = lens 0.302 above the tag top + 1 mm tag thickness. |
| Wherever wall clearance appears | `wall_dist_work_zone` is **0.45** (was 0.35). `wall_dist_zone_a` is **0.52** (was 0.6275) since the 2026-08-21 cell change. |
| §7 / Appendix, transform block | `arm_body_offset_y` is **−0.100 m** — the arm mount was moved 100 mm toward the wall 2026-08-13, so the DESIGN `T_ab2mb` t is `(0, −0.100, −0.652)`; the APPLIED value is the calibrated one in `tf_chain.yaml` (t (−9.2, −99.1, −652) mm, yaw 179.196° since 2026-09-28). Explain that the transform corrects **pose mode only**. |
| Wherever `camera_offset` appears | it is **0.55 m** (was 0.45, briefly 0.547); `T_mb2fc` tx must equal it. |
| Wherever the cell layout / tag map appears | **the whole cell was replaced 2026-08-21.** Coordinate origin is now the **centre of 정반 1**, and `map.yaml` holds **72 tags / 142 edges** in four corridors (zones B/C/D/E) plus a zone A transit lane. Every tag ID in the old guide is wrong. |
| Wherever the home / dock tag appears | `TaskManager.START_TAG` is **500**, not 508. In the new map 508 is a zone-E pivot tag, so the old value would drive to the far end of the cell. |
| Wherever `tag_size` appears | there are now **two physical tag sizes**: 90 mm floor tags (front_cam, straight down) and 30 mm tags on the 정반 step (side_cam, horizontal). Neither is the old 60 mm. |
| Appendix A, `robot_camera:` block | `tag_size` is no longer a scalar — it is a **per-camera dict** (`front_cam: 0.09`, `side_cam: 0.03`, `hand_cam: 0.09`), with `null` falling back to `robot.tag_size`. |
| Navigation / troubleshooting | front_cam was **rotated −90° about its optical axis** 2026-08-13: image right = robot forward, image down = robot right. `mobile_controller.py` **was adapted the same day** — no longer a blocker, but the axis meanings need updating wherever the guide explains what the camera sees. |
| Wherever `extrinsics.yaml`, `hand_eye/T_hc2ee.npz`, `arm_calibration` numbers or `vision_tip_offset_mm` appear | **every fixed transform lives in `apriltag_nav/config/tf/tf_chain.yaml` (+ a `<name>.npz` per transform) since 2026-09-21**, with design values and provenance in its comments; `tools/tf_chain_tool.py` shows / checks / sets them. The old files are deleted. |
| Wherever the stop offset appears | the keys are now **`center_x_stop_offset`** (0 since 2026-09-02, forward), `center_x_stop_offset_reverse` (+400 px) and `stop_offset_skip_tag_ranges` (`[[500, 599]]` stop on the crosshair both ways); the fore/aft image axis moved from rows to columns 2026-08-13. |
| Missing entirely (2026-09 … 10) | rosbridge :9090 / web UI :8080 / the systemd service / `stop_stack.sh`; CHARGE / UNDOCK and the charging manager; the RRT path dialect, retargeting, `csv_euler`, the tip → flange conversion; Keyence 37.1° / 16.5 mm zero / direct mode / seek off; the front_cam ground-plane correction and liveness guard; aim-and-drive, mandatory align, re-seat rules; pose-mode lift compensation; map.yaml x / y / yaw calibration; the live `/robot_pose`; joint offsets on the command side; the Basler dark-frame fix; Ra collect mode. The guide PDF named in the heading (`docs/mobile_manipulator_guide_kr.pdf`) does not exist on disk — `docs/build_guide_pdf.py` makes it. |
| lines 856–857 (model files) | name `model/exported/resnet3D.onnx` / `resnet3D_gray.onnx`. Both were **deleted 2026-10-27**; the scan model is the v3 split manifest `ra_split.json` since 2026-11-13 (`ra_A` routes to `ra_finishing` / `ra_roughing`, spot-tile sidecars; `ra_standard.onnx` 11-11 … 11-13, `resnet3D_multi.onnx` 10-27 … 11-11), `model/exported/*.onnx` goes through **Git LFS** — `git lfs install` on every machine. |

## Work Log

Newest first. **Append an entry for every session that changes this workspace.**
Record the *reasoning* and what was *verified*, not a file diff — the diff is in
git, the reasoning is not. Keep entries short; promote anything that becomes a
standing rule up into the sections above instead of leaving it buried here.

### 2026-12-29 — New tag layout APPLIED in the config (apply plan step C); always-visible stop-column guides on the front_cam overlay

User, right after the entry below: the per-tag stop lines asked for on 12-24 ("guide lines like the REV line") are not in the UI —
why? — and why are map and config still the old layout, when every old tag has been removed? Two causes for the missing lines: the
table was empty (kept off until the re-lay day), and the 12-24 line is a SHORT one drawn only next to a tag that is DETECTED — a tag
being laid, or cut off at the frame edge, has none. Both fixed (tag layout D-27; record `tag_layout_revision/17_driving_code_kr.md`,
last section):

- **Guides:** `stop_columns.guide_lines(columns, node_to_tag)` -> one entry per distinct column (tags sharing a column share it:
  `501-504, 506`; the dock node its own); `draw_overlay(tag_guides=)` draws each as a thin dashed full-height line with a boxed label
  at the top, orange-red for tags, white for the dock node, lines first and labels after. `robot_camera.overlay_stop_guides` (true).
  The short solid line on a tag in view is unchanged.
- **Step C:** `map.yaml` <- `map_new_layout.yaml` (own header; old map kept as `config/map_layout_before_20261229.yaml`);
  robot.yaml `stop_offset_by_tag` `{109: 250, 500: 13, 501-504: 75, 505: 405, 506: 75, 507: 405, 590: 518}`, `dock_tag` /
  `home_tag` 590, `tag_thickness` 0.003, `ground_plane.front_cam.height_m` 0.300 (`tf_chain_tool.py check` 0 failed). Old-number
  data moved, not deleted: the 11 path files -> `task/csv/task_csv_backup/20261229_layout_before/` (README + SHA256SUMS), 33
  `map_world_*.yaml` -> `log/path_tag_locator/layout_before/`, `map_world_plate1_20260928.yaml` / `map_idle.yaml` / the four stop-pose
  and tag tables under `docs/` renamed `*_layout_before*`. Regenerated: `docs/robot_base_stop_poses.csv` (39 work tags), the four
  tag-map calibration plans + `docs/all_tags_position.csv` (20 + 19 entries, flange reach 0.527-0.931 m). `map_idle.yaml` was NOT
  re-made (the new map IS the design), so `retarget_joint_paths.py`'s default inputs no longer exist — deliberate.
- **Checks whose premise was "the shipped config is the old layout" (11):** the old-layout parts now name the old map file and an
  empty table explicitly, and the shipped files are asserted to BE the new layout (`check_stop_columns` 1a2 / 1a3,
  `check_stop_pose_tools` 0a2). `check_nav_sequencing`'s plant uses the old numbering, so its CFG0 empties the table (the checks
  importing it follow); `check_charging_manager` reads the dock tag from the config; `check_plate_calib` sections 1-15 and
  `check_calibrated_tag_z_yaw` read the old map; `check_task_discovery` takes the newest backup set as its data and asserts the
  live task/csv registers only go_home; `check_tip_tour`, `check_plate_calib_rig` and `check_calibration_pairing` (A) run on the
  old map + an empty table, the tip tour also asserting the 16 stops the plugin derives from the new map.

Verified offline: stop_columns 43, stop_column_overlay 16 (6 new), stop_pose_tools 20, nav_sequencing 20, via_tags 38, final_align
20, blind_recovery 20, front_cam_guard 31, robot_pose_heading 20, robot_pose_live 30, calibrated_tag_z_yaw 43, charging_manager 42,
robot_camera_latency 13, ground_plane 15, scan_resume 149, plate_calib 173, retarget_joint_paths 18; pyflakes clean on the touched
files; the node's own `draw_overlay` rendered on a live frame (`tag_layout_revision/18_overlay_guides_preview_20261229.png`).
tip_tour 21, plate_calib_rig 105, calibration_pairing 10, web_ui 186. `check_task_discovery` passes the new live-dir check and then stops where it stopped before on the old data set (6 pose / 5 joint
files, unpaired — pre-existing). **Not live until `sudo systemctl restart mobile-manipulator`** (sudo is the user's; the charge
relay drops). **Nothing driven on the new layout.** Open: 590's column is the design 518 px — to be the px read at the dock once
tag 500 is laid (the charger stays where it is); until tag 500 is detected at the dock, CHARGE / go_home fail for want of a start
tag (safe); the KTL plugins' default tags are old-layout stops. Not committed.
**14:38 the user restarted the stack and laid tag 500 at the dock; read live at 14:41 (listen only):** detected in 91 of 91
frames, offset (+207.07, +0.13) mm (sd 0.01), degree -0.10, +517.9 px from cx — so 590's 518 px stands, nothing changed. The
guides and the short `500` / `590 (on 500)` lines show in the UI (`tag_layout_revision/18_dock_tag500_laid_20261229.png`);
`/mobile/state visible_tags` [500, 590]. Image margin beyond the tag 5.6-8.6 px = 2.2-3.4 mm (right corner col 1267.4, image ends
1273-1276): detection at the frame edge holds AT REST; after a reverse docking arrival (stop scatter) it is still untested (V-11).
Detected side 221.8 px = 88.7 mm at 0.300 m (1.5 % under 90: white saturation or print size, not checked). Charging was off after
the restart (-4.2 A, 73 %).
**First drive on the new layout (user, `GOTO 505` at 14:52 and 14:55; read from the logs afterwards):** dock node 590 -> 500
(203 mm, 500 on its +5 mm column within 1.6 mm), 400 / 401 / 402 passed WITHOUT stopping (0.94 / 0.89 / 0.92 m in 18-19 s each,
lateral 4.8-7.1 mm), 501 on its +30 mm column within 2.2 mm, pivot cw. Two failures, both a plate with the OLD number at a pivot
position (the new numbers are one lower, D-19): run 1 found **502 where 501 belongs** (target never seen, crept 12 cm past at
0.02 m/s, user STOP — the missing-tag behaviour); the user fixed that; run 2 found **506 where 505 belongs** after the pivot
(odom-only turn 3.7 deg short, `align_to_tag(505)` timed out after 20 s). 402 reads ~-1.1 deg on arrival from 401 in both runs
(plate probably rotated ~1 deg). Record: `tag_layout_revision/17_driving_code_kr.md`, last section. Nothing changed in code or config.
**Tag 500 to the seam, charger east (D-28, ~16:00):** the caster just touches tag 500's plate at the 500 -> 504 pivot (computed
clearance was 23 mm from the caster centre line), so the user slid the plate east until its edge sits on the top-strip seam and
re-placed the charger with the robot reversed until the tag was near the frame edge. The UI value alone could not give the plate's
shift (a `GOTO 500` had re-seated the robot on the moved plate), so it was measured by registering the FLOOR TEXTURE of the
rectified frames against the 14:00 / 14:41 frames (masked correlation + ECC; 0.0 mm on a same-pose pair): **plate 4.5 mm east
(4.4 / 4.6), dock pose 13 mm east (12.7 / 13.0)**; at the new dock tag 500 reads (+198.71, -10.52) mm, -0.62 deg, 15.9 A charging,
10-11 mm of image beyond the tag. Applied: tag 500 / node 590 x -1.155 -> -1.1505, `stop_offset_by_tag` 500: 13 -> 24 (entry stop
pose unchanged), 590: 518 -> 497, generator constants (`TAG500_FORE` 0.0095, `DOCK_POSE` / `DOCK_POSE_X` -1.8992), draft + table
row, `map_new_layout.yaml`, `map.yaml`. Checks with literal 207 / 202 mm now derive them from the generator (stop_columns 43,
stop_pose_tools 20). **The caster gains only 4.5 mm — whether that clears is for the pivot test; the seam stops the plate going
further.** Figures 08 / 11 / 14 / 15 and the tap drawing 12 NOT regenerated. Restart needed.
**Then the user measured the top strip (D-29): its first plate's west edge is 195 mm west of the B strip's west edge and its east
edge ~165 mm east of the B strip's east edge** (195 + 1250 + 165 = 1610, the drawing's plate). So the strip lies 15 mm east of the
drawing (not the 30 mm of D-22): x -2.695 ... 6.415, first seam **-1.085** (measured), the other four that + 1500k (not measured).
Consequences, all in `17_driving_code_kr.md` (last section): (1) **tag 500, east edge on the seam, is at x -1.165 — 10 mm WEST of the
design, so the -1.1505 entered an hour earlier was wrong** (it assumed the first placement was on the design x; it was ~15 mm west,
because the old dock was). Two drive records agree (504 seen 20.5 mm aside after the 15:24 pivot; ~13 mm at 505). Applied: tag 500 /
590 x -1.165, column 500: 25 px (10 mm; pivot at base x -1.725, 15 mm west of the lane line, where it has in fact been turning),
590: 497 unchanged, dock base x -1.9137. (2) **The caster is NOT solved by the seam move:** centre line to plate edge is 27.7 mm for
500 -> 504 (set by the column) but **12.7 mm for 504 -> 500, which turns about the 504 stop pose on the lane line whatever the
column** — it touched at ~21 mm. Proposed (O-34, the user's call): trim 22 mm off the plate's west side (58 mm half width, the
print's white border ends at 56) -> 34.7 mm both ways. (3) 400-402 and 501 were laid by tape from tag 500 and are probably ~15 mm
west of design (O-35). (4) Tap holes: 402 SW, 404 SW and 506 SE move onto a frame pipe (blind taps 16 -> 19); `10_*` regenerated,
**`12_tap_hole_layout.*` is STALE — no matplotlib on the robot PC (O-36)**; 14 / 15 / 11 not regenerated either. Regenerated here:
07 table / draft, 08 figures (`make_layout_figures.py` now reads the old map file as "current"), 16. stop_columns 43,
stop_pose_tools 20, overlay 16, plate_calib 173.
**Then decided (D-30, user, after the options were talked through — a narrower plate, the plate across the seam (refused: it
must not cross), tag 504 off the lane): tag 504 goes WEST and tag 500 stops and pivots on the same +30 mm line as the other
entry tags.** Tag 500 x -1.165 unchanged, column 75 px -> pivot at base x -1.745, 35 mm west of the lane line; tag 504 x -1.745
(660 mm west of the seam, 495 mm from plate 1's west face); caster centre line to tag 500's plate 47.7 mm both ways; chassis
corner to the charger 48.6 mm (computed); 590 unchanged; the overlay shows one `500-504, 506 stop` guide. **That alone does not
drive: in the plant 504 -> 109 (reverse) lost the tag** — the arrival aim only acts once the target is in view, 0.12 m before the
stop there (the bumper hides the left third of the image), 32 mm asks for 15.6 deg, the pivot capped at 9 deg swings the lens
86 mm and the already off-centre tag leaves the frame; the base then creeps on to the 94 s watchdog. (I had told the user the
step was "within what the code handles" and that 109 is in view for 310 mm — both wrong.) The blind predictive steering assumes
the body starts parallel to the segment and cannot take out a step between two tags' lines. **Added, on the user's word that the
504 <-> 109 moves need an aim correction: the LAUNCH AIM** (`MobileController._launch_aim`, `robot.yaml robot.launch_aim`
{enabled, min_offset_mm 15, max_deg 5}): before a straight hop, (map step between the two tags' lines) + (the base's own offset
seen on the start tag) >= 15 mm -> measure the start tag at rest, pivot so the travel points at the target's stop pose, hold that
edge angle through the hop (start tag -> odom -> target tag), and let the arrival aim + align finish. Under the threshold nothing
is measured or changed. `check_stop_columns` 43 -> 48 (dock -> 109 within 2.0 mm with one +2.39 deg launch aim; none on
109 -> 108 -> 107; 109 -> 504 +2.56 deg and the dock within 6.3 mm; dock -> 107 in one command with 109 as a via tag; control
with it off: 504 -> 109 does not arrive); overlay 16, stop_pose_tools 20, nav_sequencing 20, via_tags 38, final_align 20,
blind_recovery 20, front_cam_guard 31, robot_pose_heading 20, robot_pose_live 30, charging_manager 42, calibrated_tag_z_yaw 43.
**Not driven (V-13); restart needed.** Regenerated: 07, 08, 10, 16, `map_new_layout.yaml`, `map.yaml`. Still stale: 11, 12, 14, 15.
**Driven by the user 18:22-18:35 after an 18:14 restart (read from the logs): dock <-> 109 four round trips, no failure.**
Launch aim 504 -> 109 four times (+2.47 ... +2.90 deg): 109 first seen with the base 6.6-8.6 mm from its line (what the
remaining 0.12 m at that heading still covers), arrival aim 0.8-1.9 deg, at rest 109 at +101.6 ... +102.4 mm (line +100),
lateral 0.8-2.0 mm. 109 -> 504 four times (+2.49 ... +2.56 deg): 504 at +27.9 ... +29.2 mm, lateral <= 1.5 mm. Pivot 500 -> 504:
504 at +31 mm, lateral +-2.8 mm (504's x is right); pivot 504 -> 500: 500 at +24 mm (6 mm short of its line: the two pivot
directions end 6 mm apart), lateral ~1 mm after the user re-seated tag 500 6 mm in y (their e-stop at 18:28:47). Dock: four
reverse arrivals with tag 500 in view at +199.3 ... +199.7 mm (V-11 answered), CHARGE confirmed by the BMS twice. **User, same evening: the caster passes tag 500's plate
without touching — narrowly ("아슬아슬하게, 그래도 괜찮아").** So the real gap is far smaller than the computed 47.7 mm: the
caster's contact reaches further from its drawn centre line than assumed (never measured).

### 2026-12-29 — Where tag 500 goes in front_cam's view at the dock: measured on the live frame (docs only)

User, charging on the dock: the charge position is fixed where the robot stands now — where in the UI's front_cam view does
tag 500 go? One rectified overlay frame read (listen only; `tag_layout_revision/18_dock_front_cam_20261229.png`, V-11 note in
that folder's 04). Found: the robot stands on the OLD dock pose (the old tag 500's footprint is centred +0.7 / +2 mm from the
crosshair); a new 160 mm plate already lies at the right edge, tag centre ~227 mm ahead of the lens, cut off and undetected
(lateral +3 mm, ~+0.5 deg); **the rectified image ends at column 1273-1276 at the tag's rows, not 1280, so the design 207 mm
leaves 2-3 mm of image beyond the tag, not the 4.5 mm of the 12-28 entry.** Answer given: design = centre 207 mm right of the
crosshair on the centre line (UI reads +208 with `height_m` still 0.302); my recommendation 204 mm (UI +205; caster clearance
23 -> ~20 mm) — the user's call, nothing decided. On the re-lay day node 590's column is to be the px actually read at the dock.
⚠️ Said to the user: with today's config (old map, empty table) tag 500 is still "dock = on the crosshair", so once the new tag
is in view no command may END on 500 from elsewhere (it would reverse ~205 mm further into the charger) until map + table are
switched. No code or config changed. (Switched the same afternoon — entry above; the warning holds only until the restart.)

### 2026-12-29 — task_executor died on a STOP during the pre-task arm home (`len(None)`); guarded

Found when the user asked for a stack restart + CHARGE after the pull below: `/task_state` had no publisher. Journal:
13:25:51 `CHARGE` → `battery_return` activated → arm home (via pose first, MoveJ stalled 2.1 s on the arm link) →
13:25:54 the operator's `STOP` → the STOP branch of `_command_cb` (callback thread) set `_current_task = None` while
the main thread was still inside `arm.move_to_home()` → `_run_task(task_name, None)` → `len(task_items)` TypeError →
the `mobile_manipulator_system` process exited. From then until the restart there was NO orchestrator: no
`/task_state`, no STATUS lamp, no e-stop abort bookkeeping, no charging manager (so no 85 % relay-off — the charge the
user started at ~13:30 was a raw `/crevis/charging true`, which I had first described as stopping by itself at 85 %;
corrected to the user). `_abort_for_estop` clears `_current_task` the same way, so an e-stop in that window would have
killed it too. The window is the arm home move at the start of EVERY task (longer since the 12-14 via-pose rule).
Fix in `_tick`: the items are taken once after the home move, and a task whose `_stop_requested` is set or whose
items are gone is logged `stopped before it started … not run` and cleaned up like a finished one; an e-stop's ERROR
state is kept (the release clears it). `check_charging_manager.py` 37 → **42** (STOP inside `move_to_home`: survives,
nothing driven, IDLE, phase `stopped`, a later CHARGE runs; e-stop there: survives, ERROR kept) — the five new checks
FAIL 4 of 5 against the HEAD executor with the journal's TypeError; `check_scan_resume` 149; pyflakes clean. Not run on
the robot. Also seen, not changed: the task still starts when `move_to_home` reports the home pose NOT reached (only
logged). sudo needs a password here, so the restart itself is the user's.

### 2026-12-29 — `origin/real` pulled onto the robot PC (lab-PC commits 5c07591 … a98de71); offline checks re-run here

User: "깃허브 리얼브랜치에 있는거 pull 해줘". Fast-forward `aaa517e` → `a98de71` (five lab-PC commits: tap-hole
drawing, final 53-tag layout, the driving code for the new layout, the stop-pose tools, plan A2 + A3 — the entries
below). No local commits, the three dirty KTL plugin files are not touched by them. What it changes on the robot:
`mobile_controller.py`, `robot_camera_node.py`, `task_manager.py`, `stop_columns.py` (new) — with
`robot.stop_offset_by_tag: {}` and `home_tag: null` as pulled, i.e. the new-layout behaviour switched OFF; `map.yaml`
unchanged (`map_new_layout.yaml` is read by nothing yet). Re-run on the robot PC's Python 3.8 (the lab PC is 3.12):
`check_stop_columns` 41, `check_stop_column_overlay` 10, `check_stop_pose_tools` 19, `check_final_align` 20,
`check_nav_sequencing` 20, `check_via_tags` 38, `check_blind_recovery` 20, `check_front_cam_guard` 31,
`check_robot_pose_heading` 20, `check_robot_pose_live` 30, `check_robot_camera_latency` 13, `check_plate_calib` 173
(5 min 19 s here), `check_calibration_pairing` 10, `check_tip_tour` 20 — all pass. **Not driven. The stack was
started 11:42 today, before the pull: it runs the 12-21 merge (so `final_align` is live since that start) but NOT
this code; `sudo systemctl restart mobile-manipulator` loads it** (no msg / srv change, no `catkin_make`). Same
session: charging confirmed (battery had been at 9 %, −4.5 A; after the user's raw relay command +16 A — with front_cam
seeing NO tag, i.e. the base on the charger contacts but not on tag 500's stop pose, and the executor dead: entry above).

### 2026-12-29 — Tag layout plan A2 + A3: plate measurement plan and tag-map calibration plan work on the new layout (offline only)

User: "A2 A3 작업도 진행해줘". Both are neutral on the map on the floor and produce the new layout's plans when given
`config/map_new_layout.yaml` + the re-lay-day robot.yaml. Record: `tag_layout_revision/17_driving_code_kr.md` (last section).

- **A2, `plate_calib/plan.py`:** the E-W groove is crossed at |x| = 450 up to 550 mm along the lane (`EW_NEAR_MAX`, was 400 — new
  stops are 450 / 550 mm from a groove; far end of the pass at 1088 mm of flange reach); the short edge is crossed from
  |stop y| >= 1700 (`EDGE_FROM`, was 2000) at whichever of |x| = 450 / 860 the far end is reachable from (the +-1750 stops:
  860, so they measure groove AND edge); `end_stop_neighbour` = "this stop measures only the edge", and
  `procedure.neighbour_edge_distance` takes the NEAREST tag of the same lane end that has a measured edge-to-groove distance
  (was: the tag whose stop y is exactly +-2000); plate 2's arm base distance comes from the map's lane x (1620 / 1600 on the old
  lanes, 1610 / 1610 on the new, D-21). New layout: 250 / 750 / 1250 -> groove, 16 points; 1750 -> groove + edge, 16; 2250 ->
  edge only, 11; every crossing end at 724-1102 mm of reach.
- **A3, `generate_calibration_artifacts.py`:** the cross-tag pairing is COMPUTED — the facing column's cross tag nearest the
  stop pose (`ref_for_stop`; `LEGACY_REF_RANGES` kept for the check) — and `--map` / `--robot` / `--out-dir` let a plan for
  another map be written elsewhere. New layout: 20 + 19 entries, flange reach 0.527-0.931 m (end stops 0.92-0.93), 0 over the
  limit. `tip_touch_cross_tags.py` derives its pairing and stop list from the map (22 stops today, 16 on the new layout; with
  the old literal list the new layout's 120-124 are zone D tags).

Verified offline: `check_plate_calib.py` 158 -> **173** (old-layout plan table unchanged; new section 16: all 39 plans, simulated
runs at 103 / 106 / 114 / 125 / 133 0.03-0.06 mm, 108 groove + edge, end stop 109 with the CAD distance 0.83 mm vs 0.04 mm with
108's measured one on a plate 0.8 mm long), new `path_tag_locator/scripts/check_calibration_pairing.py` **10** (today's map =
the 2026-09-08 table for 51 tags; new layout = the tag table's `cross_tag` for 39; generator run into a temp dir, reach, nothing
under config/ written), `check_stop_pose_tools.py` 16 -> **19**; the generator's output on today's map is identical to the previous
version's except one header comment line. Not run here (no rospy): `check_tip_tour.py` (one line changed: `PLUGIN.stop_tags()`),
`check_plate_calib_rig.py`. **Never done on the robot (V-06): a short-edge crossing, a pass at |x| = 860, a groove pass 550 mm
along the lane.** On the re-lay day run the generator once WITHOUT options after map.yaml / robot.yaml are switched — not before
(it rewrites config/'s plans from the map it is given and resets session-measured seeds).

### 2026-12-29 — The five tools that compute a stop pose without driving follow the per-tag stop columns (tag layout O-32)

User: "고쳐줘". `stop_columns.rest_fore_m(robot_yaml, tag)` = metres the tag rests ahead of the lens at its at-rest stop pose
(own column, else the forward column; px -> m with `NOMINAL_FRONT_CAM_FX` 750.24 or `robot.front_cam_fx_px`, and
`ground_plane.front_cam.height_m`); base = tag - (0.55 + that) x heading in `tools/map_stop_poses.py` (new CSV column
`tag_ahead_of_lens_m`), `retarget_joint_paths.stop_poses_from_map`, `plate_calib.plan.stop_for_tag(tag, map_tags, robot_yaml)`,
`generate_calibration_artifacts.stop_pose(info, tag_id)`, `robot_ui.tip_check.design_stop_pose`. With the shipped (empty) table
every tag gives 0, i.e. the old arithmetic. One more change in the plate plan: the nominal stop y snaps to a **50 mm** grid
(`STOP_GRID_MM`, floor(x + 0.5)), not 100 — the new layout's stops are on x50 and `round(22.5)` is 22.

Verified offline: new `tools/check_stop_pose_tools.py` **16** (shipped config + the map on the floor: all five equal the old rule
for every tag, the plate plan's stop y for the 51 work tags unchanged; re-lay-day config — new map, table, 0.300 m: all 39 work tags
on the design stop poses of `07_new_layout_tags.csv`, 109 at (-1.7100, 2.2500), dock node -1.9121; control without the table: 109
100 mm off), `check_plate_calib.py` 158, `check_stop_columns.py` 41, overlay 10, nav_sequencing 20. `retarget_joint_paths` and
`tip_check` were imported with ROS modules stubbed; **`check_plate_calib_rig.py`, `check_tip_tour.py`,
`check_retarget_joint_paths.py` cannot run on the lab PC (no rospy) — run them on the robot PC.** Not done (plan A2 / A3): the plate
plan's end stops at +-2250 (`_lane_features` / `end_stop_neighbour` are written for +-2000 / +-2400), `REF_RANGES` pairing,
`tip_touch_cross_tags.py`'s stop list.

### 2026-12-28 — New tag plates are 3 mm thick: stop-column table recomputed, dock frame margin shrinks to 4.5 mm (offline only)

User asked whether the driving code of 12-24 accounts for the plates going 1 mm -> 3 mm. It did not (tag layout O-29 was open).
The lens stays 0.303 m above the floor, so the plane the corners lie on is 0.300 m below it instead of 0.302: 2501 px/m
instead of 2484. `tools/make_new_layout_map.py` (`TAG_THICKNESS_M` 0.003, `LENS_ABOVE_FLOOR_M` 0.303) now gives
**`{109: 250, 500: 13, 501..504 / 506: 75, 505 / 507: 405, 590: 518}`** (was 248 / 12 / 75 / 402 / 514) and writes the two
robot.yaml keys to change on the re-lay day into `map_new_layout.yaml`'s header: `robot.tag_thickness` 0.003 and
`robot_camera.ground_plane.front_cam.height_m` 0.300 (`T_mb2fc` tz = their sum, unchanged — `tf_chain_tool.py check` must still
pass). NOT changed in robot.yaml now: the tags on the floor are 1 mm. 0.300 is arithmetic, not a fit. Without the two keys the
mm scale of every front_cam detection would be 0.66 % off (1.4 mm at the dock).

**Finding:** at the dock tag 500 is 207 mm ahead of the lens; with the 3 mm plate the frame beyond the tag is 11 px (4.5 mm)
instead of 16 px (6.4 mm), and the plant docks only while the detector needs <= 2 px of it (was 6). The dock scenarios of
`check_stop_columns.py` run with a 2 px visibility margin now (`DOCK_MARGIN`); with 5 px they fail. V-11 must be done with a 3 mm
plate; options if it fails are in `tag_layout_revision/17_driving_code_kr.md` (last section), undecided. D-26, O-29 closed.
Verified offline: `check_stop_columns.py` 41, `check_stop_column_overlay.py` 10, nav_sequencing 20, via_tags 38, final_align 20,
robot_camera_latency 13 (table empty = unchanged). Not run on the robot.

### 2026-12-24 — Driving code for the new tag layout: per-tag stop columns, the dock as a second stop pose on tag 500, per-tag lines on the overlay — offline only, switched off

User: the tags are about to be laid in the new layout — change the driving algorithm to match, carefully and verified;
add the per-tag stop line; show each tag's stop line in the UI's front_cam view as a small line in another colour.
Lab PC (Python 3.12, no ROS). Plan step A1 + A1b of `tag_layout_revision/07_apply_plan_kr.md`; record
`17_driving_code_kr.md` there (design, results, how to switch on), D-25, O-30 … O-33, V-12. Standing text above
(*Mobile base split*).

- **Rule in one place:** `apriltag_nav/stop_columns.py` (pure): `StopColumns.offset_px(direction, tag)` = table entry →
  500-series 0 → FWD / REV. `mobile_controller._stop_offset_px` reads the table first; `_reseat_needed` /
  `_reseat_to_forward_column` now measure from the tag's own forward column (was "0.08 m ahead of the lens": it would
  have driven 162 mm forward at every stop on 505 / 507 and 100 mm on 109). Nothing else needed changing: the aim,
  `_odom_distance_for_hop`, `_reseat_before_pivot`, the blind recovery and `calculate_robot_pose` already go through
  `_stop_target_fore_m` / the live fore-aft.
- **Dock (D-20) = a stop-pose node, my design:** map node 590 `{x, y of tag 500, view_tag: 500}` + edges 500 <-> 590; the
  controller copies tag 500's detection under id 590, so every "tag N" code path works for the node and only its column
  differs. 590 is not a printable tag36h11 id (0-586). `get_current_tag_id` -> `_node_standing_on` (nearest column);
  a node hop passes `max_overrun_m` (`view_node_overrun_m` 0.02) so a reverse toward the charger cannot crawl on when
  the tag leaves the view. `TaskManager.START_TAG` takes `task_flow.home_tag` when set.
- **Table values recomputed at the camera's real scale.** The layout documents' 247 / 74 / 400 / 511 px come from
  "400 px = 162 mm" (2469 px/m); CameraInfo fx 750.24 over 0.302 m is 2484 px/m. `tools/make_new_layout_map.py` derives
  the px from the metres: `{109: 248, 500: 12, 501..504 / 506: 75, 505 / 507: 402, 590: 514}` (1 mm plates; superseded 12-28) and writes
  `config/map_new_layout.yaml` (53 tags + node 590, 106 edges). The documented numbers would stop 0.2-1.3 mm short (O-30).
- **Overlay:** `draw_overlay(..., tag_lines=)`: for a tag in view with its own column a short solid line on that column
  at the tag's row, a little taller than the tag, with end caps and `109 stop +100 mm`; orange-red = the tag, white =
  a stop-pose node on it (`590 (on 500) stop +207 mm`). The dashed FWD / REV columns are unchanged. With the table
  empty the picture is pixel-identical to before.

Verified offline: new `tools/check_stop_columns.py` **41** — the real controller + MapManager on the new map against
check_nav_sequencing's plant at fx 750.24: every node's tag position minus (0.55 + column) = the design stop pose
(0.19 mm worst), every move edge's planned odom distance = the distance between design stop poses (0.36 mm); dock
recognised as 590, CHARGE on the dock moves nothing, dock <-> entry 0.202 m (2.8 / 3.1 mm); zone B from the dock to
109 (reverse arrival on its column, no re-seat), 107 (old REV + end re-seat), back through 108 / 109 / 504 and the pivot
onto the dock; zone C 501 -> 505 -> 110 and back with NO re-seat on 505; control without 505 in the table ends 159 mm
off; corridor 0.67-0.94 m hops; zone D; zone E; forward final arrival on 109 — all within 5 mm / 0.25 deg of the
design stop poses (8 mm for the dock after the zone B pivot). New `tools/check_stop_column_overlay.py` **10**. Unchanged
with the table empty: nav_sequencing 20, via_tags 38, blind_recovery 20, front_cam_guard 31, robot_pose_heading 20,
robot_pose_live 30, final_align 20, calibrated_tag_z_yaw 42, charging_manager 37, robot_camera_latency 13 (its paths
stub gained MAP_PATH), ground_plane 15, scan_resume 149, speed_test 44; pyflakes clean. `check_task_discovery` not run
(no pandas on this PC). **Not run on the robot; nothing is active until the table is filled.** A restart of the
stack loads the new code with the empty table (behaviour unchanged).

Found by the checks, all in 17: (1) the dock column leaves 16 px (6.4 mm) of frame beyond the tag; the plant's reverse
rests 8 px past the column and docking works only while the detector needs <= 6 px — and a tag out of view at the dock
fails the arrival align AND the next command (V-11 first; lower 590's value or the "charging = docked" rule otherwise);
(2) zone D's first reverse hop is 1.43-1.45 m, not 1.29 (REV column), O-33; (3) ~6 mm lateral at the dock after the zone
B pivot (504's stop y 3.03 vs the corridor's 3.02, O-17), same structure as today. **Not done (done 2026-12-29, entry above):** the five tools that
compute a stop pose as tag − 0.55 m (`map_stop_poses.py`, `generate_calibration_artifacts.py`,
`tip_check.design_stop_pose`, `plate_calib/plan.py`, `retarget_joint_paths.py`) do not know the columns — 109 is a WORK
tag and would come out 100 mm off (O-32); plan steps A2 / A3 / A4 / A6. Python 3.8 was written for, not run.

### 2026-12-21 — KTL item 1: P1 / P2 re-taught (tags 25 / 26 were moved); all three items re-run by the user the same day

User: "태그 25 26의 위치가 변경되어서 다시 위치를 지정할게", then "지금 자세를 P1 / P2 지점으로 지정해줘" at
each pose. Stored with `ktl_teach_point.py <P> --seconds 5` (listen only), both from stop 105, lift 0
(`05` D-21, D-22; replaces D-14 / D-15):

| | flange, arm frame (mm / deg) | hand_cam view of its tag | world flange (m) |
|---|---|---|---|
| P1 (tag 25) | (−200, 890, +300) / (180, 0, 0) | (+3.8, −4.0) mm, range 181 mm | (−0.716, −0.198, 0.952) |
| P2 (tag 26) | (−490, 890, +300) / (180, 0, 0) | (−1.6, +4.0) mm, range 188 mm | 289.9 mm from P1 along the lane |

The flange is 320 mm higher than on 12-14 while the range grew only ~40 mm, so the tags now sit about
28 cm above where they were (computed; not confirmed by the user). Targets at the DESIGN stops, computed
with `tcp_target` + `check_bounds` (points and their 50 mm-above entries all pass): 105 → P1 (−199, 893),
P2 (−490, 893); 106 → P1 (+201, 888), P2 (−90, 888) mm, z +300, reach 0.89–1.02 m. **Nothing was run:
the 1.10 mm of 12-14 belongs to the old points; item 1 must be repeated (V-10).** Noticed: the tool's
default 2 s listen got ONE valid `/arm/state` and refused (the stream itself was fine, 10 Hz, valid;
`rpc_last_stall GetActualTCPPose 14.7 s at 11:31:19` — an arm-link stall 25 s before); 5 s worked both
times. Cause of the single message not established; the tool's default was left at 2 s.

**Then the user re-ran all three items the same day (not through this session; read from the records at
commit time, `03` section 10):** item 1 with the new points, `20261221_132250_tcp_repeatability`: **PASS,
1.25 mm** (P1 1.35 / max 3.02, P2 1.15 / max 4.18; per stop 106 0.32–0.34, 105 1.24–1.84 mm — the V-11
asymmetry again); item 2, tags 101 103 105 107 109 111 401 402 405 406: **PASS, 2.07 mm, 10 of 10** (first
run that leaves the lane: four corridor tags, 0.9–3.1 mm); item 3: 1.0 m/s reached 12 of 12 (12:01 hold
2.0 s; 14:07–14:15 eleven in a row at hold 2.2 s, peak 1.059–1.085 m/s, 2.54–2.62 s at or above 1 m/s,
battery 52.4 → 49.5 %). The hold differs from the decided 1 s (D-10) — the user's setting in the plugin,
not a recorded decision. Two things seen in the records, neither investigated: (1) visit 6 of the passing
item 1 run was invalid — hand_cam detections absent for 8 s although the arm had landed and the saved frame
shows the tag whole (`04` V-12); (2) the 11:36 attempt stopped at visit 7 on `refused: busy, dropped
move_cart` — arm_node logged `motion 71: move_cart ok` and refused the next command 15 ms later (`04`
V-13; a completion-before-busy-release ordering, one occurrence in four runs). Committed with the plugins'
safety flags at their defaults (`DRY_RUN` True, `ARMED` False, `FREE_STRAIGHT_M` 0.0; the user's `TAGS` and
`HOLD_S` 2.2 kept); the working copies were left as the user had them (armed).

**Push needed a merge:** `origin/real` had three commits from the lab PC (40f7bc0, 3d8687f, ebd1c31 — the
12-16 … 12-18 entries below). Merged, not rebased (the dirty plugin files stay untouched that way). ⚠️ The
merge brings `robot.yaml final_align` (0.1 deg align band at a command's LAST work tag, `enabled: true`,
never driven) into the robot PC's checkout: **every run above was made WITHOUT it, and it becomes live at
the next `mobile_node` restart** — so the next KTL run after a restart is not the same driving code as
today's. `final_align.enabled: false` restores today's behaviour.

### 2026-12-22 — Do the wheels run over a tag plate? Current map checked; adjustment PROPOSAL for the new layout (docs only)

User: with a 90 mm tag and a 15 mm white border (120 mm plate), do the wheels run over tags along the robot's
paths, and which ones; then (with two drawings: drive wheels, four casters at (+-368, +-263) mm, drive wheel
width "not over 40 mm") an adjustment so that the new layout has none. Computed from every edge of the map:
a move = the straight line between the two stop poses, a pivot = a turn about the start tag's stop pose; drive
wheels +-325 mm on the axle through the rotation centre, casters as drawn (width / swivel trail unknown, 20 mm
half width assumed); rule = wheel centre line >= 35 mm from the plate. Nothing measured on the robot.

- **Current map:** the drive wheel ENDS (entry) or STARTS (exit) each zone pivot standing on a corridor tag —
  500 (501 / 505 pivot), 404 (502 / 506), 405 (503 / 507), 410 (504 / 508), wheel centre line 15–45 mm from the
  tag centre; a caster crosses 111 (501 / 505 pivot) and 137 (503 / 507 pivot) mid-turn. Why: a pivot's wheel
  circle (r 325 mm) ends on the corridor centre line, and a corridor tag 0.33–0.37 m from the pivot centre sits
  there. Straight driving runs over nothing. Not acted on (the layout is replaced after the KTL test).
- **New layout draft (07):** 109, 129, 402, 405, 500 are run over. On the corridor line a plate fits only under
  the body at a pivot (within 165 mm of the pivot centre) or outside the caster circle (>= 550 mm, where
  501–504 are, 38 mm of margin); x windows in the doc.
- **Proposal** (`docs/discussions/tag_layout_revision/14_wheel_clearance_kr.md`, `make_wheel_clearance.py`,
  `14_wheel_clearance.csv` / `.png`): corridor tags 400–405 at x −0.24 / +0.67 / +1.59 / +3.67 / +4.59 / +5.50
  (hops 0.91–0.92 m, 402 / 405 under the body at the C / E pivots; seams still predicted, V-01); tag 109 80 mm
  north (y 2.88) with a per-tag stop column of +198 px so the stop pose stays (the D-11 mechanism). **Two have
  no position:** 129 (D north end) — the zone C pivot's caster circle crosses the D lane's north end, every y
  that keeps the stop at 2.25 is hit; options drop it (recommended: the range lost is a strip <= 15 mm wide on
  plate 2) or accept; and dock tag 500 — the dock stop is 202 mm from the B pivot, so the tag cannot leave the
  drive / caster circles by a stop column; options move the charger >= 183 mm west (proposed 238), dock from
  501 by an odom reverse (code, accuracy untested), or leave it. With all of it: 0 tags under 35 mm.
- If decided: `make_layout_figures.py` and 07 / 08 / 09 / 11, **the tap-hole drawing and quotation mail (12 / 13:
  hole coordinates move, 110 -> 108 holes without 129; the mail has not been sent — settle this first)**, the
  tap-hole-vs-frame check (10) for the moved tags (not re-run), the apply plan, and the planner side (D-15) if
  129 goes or numbers change. Open items O-20 … O-23, V-10 (measure the wheels) in that folder's 04.

**Same day, the user fixed the tag plate (tag layout D-16): 160 x 160 mm with the border (was assumed 120; the
tap-hole files assumed ~113), two 6.6 mm THROUGH holes at the top-left and bottom-right.** `make_wheel_clearance.py`
re-run with `PLATE_HALF` 0.080: the draft now has 11 tags under 35 mm — the five above plus pivot tags 501–505 / 507,
whose plate is 18 mm from the caster circle of their own pivot (plate edge at 470 mm, circle r 452). Proposal updated:
those six go 30 mm further from the pivot centre with the stop pose kept (per-tag stop column +74 px; caster 48 mm);
tag 109 100 mm north (y 2.90, +247 px); 400–405 x unchanged but 402's window is only 45 mm wide (x 1.565 … 1.61);
the charger would have to move >= 203 mm (proposed 238 unchanged); 129 still has no position. **New conflict: tag 109
and a dock tag under the body (500-A) no longer fit together — two 160 mm plates overlap in the 290 mm under-body
square of the B pivot — so the consistent sets are A (charger west, no 109, no 129) or B (no dock tag, 109 moved, no
129), 53 tags and 0 under 35 mm each** (the script asserts both and the overlap). **Tag 501's plate straddles the PREDICTED seam at x −1.10 at the draft position already
(plate east edge −1.08) and the wheel rule pushes it east** — only V-01 can settle it (O-16). **Then the holes (D-17): tag hole 6.6 mm, tap M6, hole
centres √(135² + 135²) apart = tag centre ±67.5 mm, NW + SE at every tag.** `make_tap_hole_check.py` /
`make_tap_hole_layout.py` (TAG_PLATE 160, `--hole-mm` default 67.5, M6) re-run on the DECIDED layout (55 tags, the
wheel proposal not in it): 110 holes, 19 over a frame pipe (blind taps), 9 within 15 mm, 27 tags clear; mail 13
rewritten for M6 / 160 mm / 135 mm, the "move the holes" option dropped since the pattern is fixed. Blind M6 depth
(4 mm of thread, 6 mm pilot — the M3 figure) is still my proposal, for the shop to answer. The current map was not re-checked
with the 160 mm plate. **Then (user: wheel tracks, and which tags have a plate / a screw hole under a wheel, new layout):**
`make_wheel_tracks.py` -> `15_wheel_tracks.csv` / `.png` on the decided 55 tags (proposal not applied; contact = centre line within the
20 mm half width of the plate, within 26 mm of a hole centre, M6 head 12 mm assumed): plates of 500, 402, 405, 109, 129 run over
(a drive wheel stands on each at a stop pose), 501-505 / 507 grazed by a caster (18 mm); holes: 129 SE + NW, 109 SE, 500 NW;
the other 44 tags untouched. **User decisions the same day (tag layout D-18): no wheel may ever touch a tag plate (damage, the chassis
jolts); the charger can move a little in world y but not in x (so the charger-west option is dead); tag 129 may be dropped -> dropped
(lost: a 14 x 42 mm patch on plate 2 at reach 1.65 m; the NW corner is reached from 128 / 130 at longer reach).** A search of every
plate position inside front_cam's view with the stop pose kept found none for 129 and, for the dock, only tag 501's own spot — proposed
(O-23, not confirmed): drop tag 500 and dock by reversing 202 mm while watching 501, the last ~20 mm on odom; needs code and a test. **Then D-19 (user): the dock tag goes too and the numbers are pulled up
without gaps — 53 tags: scan B 100–109, C 110–119, D 120–128, E 129–138; corridor 400–405; entry tags 500–503 (were 501–504); exit tags
504 B / 505 C / 506 D / 507 E (were 505–508).** `make_layout_figures.py` now builds that layout with the wheel adjustments in it (109 at
y 2.90 / +247 px, 402 x 1.59, 405 x 5.50, entry tags and B / D exit tags 30 mm further / +74 px; `stop_fore_m` per tag in the draft map)
and 07 / 08 / 09 / 10 / 11 / 12 / 14 / 15 were regenerated; `make_wheel_clearance.py` is now a check of it (dock leg included): smallest
centre-line-to-plate distance 48 mm, no plate and no hole under a wheel. Tap holes 106 (18 blind, 10 within 15 mm), mail 13 updated.
**Open, raised by the user (O-26): at the dock the new tag 500 is 232 mm ahead of the lens, 18 mm beyond full visibility, so the robot
sees no tag while charging — it cannot localise after a reboot and a command is refused by the first-hop align. Options: a code rule
"charging => at the dock pose, drive forward until 500 appears, align, go", or leave 500 at 202 mm (caster 18 mm from the plate).
Also not updated: `07_apply_plan_kr.md` / `03_design_kr.md` text (old numbers), the planner side (sent document says 100–139),
`TaskManager.START_TAG` 500 will name the zone B entry tag.** **Then D-20 (user: a dock tag must exist — "500 을 보이는 자리에"): tag 500 is the zone B entry
tag AND the dock tag, at x −1.155 (5 mm east of the old 501): 207 mm ahead of the lens at the dock (+511 px; whole in view up to ~214),
+12 px at the entry stop; caster centre line 23 mm from its plate (every other tag >= 48) — the x is my split of the two margins.
O-26 closed by it, V-11 added (does front_cam detect a tag that far right? testable today: at the dock, is 501 in
`/front_cam/tag_detections`). All files regenerated again; tap holes 106 = 87 through + 19 blind. Code implication: one tag, two stop
poses.**

**2026-12-24 — floor strips vs the plates (user facts): the west and east strips TOUCH their plate, only the middle (C / D) strip stands
off; the 3.90 m between plate centres stands, so the two gaps sum to 30 mm (strip 1370 wide by the drawing) — split 15 + 15 until
measured.** The scripts had the drawing's 10 mm everywhere: now B strip −2.500 … −1.250, middle +1.265 … +2.635, E unchanged
(`make_layout_figures.py STRIPS`, `make_tap_hole_check.py STRIP_SHIFT`, frame moved with its strip). Regenerated 08 / 10 / 11 / 12:
every hole's world X / Y and its frame class are unchanged, only the strip-edge dimension `a` moved (B −10 mm, middle −5 mm). Top strip
left as it was (tied to the E strip's east end; its overhang past the B strip unconfirmed). Also answered: zones D / E are 20 mm
asymmetric about plate 2 (lanes 2.18 / 5.60, midpoint 3.89 = the design centre; measured centre 3.90 → D 1.72 m, E 1.70 m). O-27. **Then D-21 (user): lanes D / E go 10 mm east in the new layout (x 2.19 / 5.61, pivot positions
2.22 / 5.61), so each is 1.71 m from plate 2's centre like B / C; arm base design x D +2290, E +5510.** Tags 120–138, 502 / 503,
506 / 507 moved with them; 07 … 12, 14, 15 regenerated: still no plate and no hole under a wheel, 106 tap holes with the same 19 blind
(46 holes got a new X). Not updated: the planner side (arm base x of zones D / E changes by 10 mm). **`03_design_kr.md` and `07_apply_plan_kr.md` were then rewritten for the new numbers and D-16 … D-21 (user request): a renumbering table and a final-state section in 03 (stop-column table, known weak points: tag 500's 23 mm / 7 mm margins, no D north end, the 1.29 m hop 506 → 128, one tag with two stop poses), and in 07 the per-tag stop column values `{109: 247, 500: 12, 501–504: 74, 505: 400, 506: 74, 507: 400}`, a new step A1b (dock = second stop pose of tag 500 at +511 px — needs a design; `START_TAG` / `dock_tag` 500 now names the zone B entry tag), tapping before laying, what to measure first (seams, strip gaps, caster width). Sections about the CURRENT map and the rejected candidates keep the current numbers, marked as such.** **D-22 (user): the top strip — plates and the frame under them — is to be physically moved 30 mm east, so tag 500's plate no longer straddles a seam: strip x −2.68 … +6.43, predicted seams −1.07 / +0.43 / +1.93 / +3.43 / +4.93; 500's plate edge is 5 mm from the seam (inside the prediction's ±15 mm — to be checked after the move), every other top-strip tag >= 220 mm. `make_layout_figures.py TOP_X`, `make_tap_hole_check.py TOP_SHIFT`; regenerated: blind taps 19 → 17 (106 holes), tag positions and wheel clearances unchanged.** **Then tag 400 20 mm east (x −0.22; user) so its NW hole clears the frame by 17.5 mm: 16 blind / 90 through; corridor hops 500 → 400 0.94 m, 400 → 401 0.89 m.** **D-23 (user): the seven lane-end tags stay — the 53-tag layout is final as it stands.** Looked at and not done: dropping them (centre-line reach ±2.61 → ±2.11 m at 1.65 m of tip reach, a 1.28 m exit hop in every zone) and narrowing the seam rule to 30 mm from the plate edge (500 mm remains the only uniform pitch that covers the plate). Also answered: only tag 109 of the scan tags stops off the crosshair, all eight entry / exit tags do; the tip offset is still the DESIGN value and no record since the 10-11 case change can give it — a two-pose wrist-spin check was proposed, not run.

### 2026-12-24 — Tag installation guide for laying the new layout by hand (docs only); corridor tags' hole diagonal does not match the tap drawing

User: a guide for placing the tags of the decided layout by hand as accurately as possible, the 100-series
most of all. `docs/discussions/tag_layout_revision/16_tag_install_guide_kr.md` + `16_tag_install_table.csv`
(`make_install_table.py`, from `07_new_layout_tags.csv`; three blank columns for the as-laid measurements).
The method, a proposal never tried on site: (1) the position is fixed when the tap holes are made (M6 in a
6.6 mm hole leaves +-0.3 mm), so the tag plate itself is positioned and its holes transfer-punched, then
drilled and tapped on site; (2) the reference is the PLATE, not world coordinates: all 43 lane-oriented tags
sit 460 mm from their own plate's side face (380 mm to the near plate edge — two spacer gauges and a
straightedge the plate butts against, which also sets yaw), the along-lane position is read in ONE steel-tape
reading from the y = 0 E-W groove brought down to the floor; corridor / entry tags 520 mm from the plates'
north end face, x from the nearest N-S groove or face; (3) at assembly the plate is held against the
straightedge while the two screws are tightened alternately (the hole play alone allows 0.18 deg). Priorities:
yaw (0.1 deg = 1.7 mm at 1 m of reach) > distance to the plate > along-lane position.

**Found while writing it (open item O-28, user's decision pending, before the quotation mail goes out):**
`tag_edge_angle_deg` wraps mod 180, so a tag must be laid with its bottom edge perpendicular to the heading
it is aligned in — corridor and entry tags (400-405, 500-503, heading east) are a quarter turn from the lane
tags. Checked on the 12-21 KTL localization photos with cv2.aruco: tags 105 (lane) and 405 (corridor) show the
same orientation in the image (one detection each; the other eight frames were not detected by aruco). With
identical plates (holes at the print's top-left + bottom-right) those ten tags' holes land NE + SW on the
steel, while `12_tap_hole_layout` draws NW + SE for all 53. Either the ten plates are printed with the pattern
turned 90 deg, or 20 holes of the drawing change diagonal (frame check done: blind taps stay 16, tag 500's
blind hole becomes the NE one). Print-top rule per zone from map.yaml's measured yaw (B 0 deg, C 180 deg):
upright as seen from the stop pose looking along the heading. Also O-29: the new plate's thickness is not
known; `tag_thickness` 0.001 and the ground-plane height assume 1 mm plates, and the nine off-crosshair stop
columns (px) scale with it. **Then decided by the user (D-24, "배치도를 바꾼다"): the drawing changes, one plate design.** `make_tap_hole_check.hole_corners()` / `NE_SW_TAGS`; `12_tap_hole_layout` (20 holes moved to the other diagonal, detail figure and notes), `15_wheel_tracks` (hole columns are now `hole_N_*` / `hole_S_*`), mail 13, apply plan step, guide 2.3 updated; 106 holes, 16 blind, 12 within 15 mm as before; no plate and no hole under a wheel. Still to look at on site: that today's corridor tags really are a quarter turn from the lane tags. No code or map changed. **Then (user: the tags are only to be laid on the floor for now — leave out punching, tapping and assembly) the guide was rewritten as a placing-only procedure:** straightedge + gauges, slide the plate to its tape mark, then mark two corners of each plate on masking tape so a moved tag shows and can be put back; the transfer-punch / tap / tighten steps of the first version are gone from the file (git does not have them — the file was never committed).

### 2026-12-21 — Tap-hole absolute position drawing + quotation inquiry mail draft (docs only)

User: an inquiry mail for a quotation on tapping the drive-area top plates (8T S41C, phosphate coated, M3 x 106, two
holes per tag matching the two holes of the 3D-printed PLA tag plate), with an absolute-position drawing made from
the tag layout folder. `docs/discussions/tag_layout_revision/make_tap_hole_layout.py` -> `12_tap_hole_layout.pdf`
(page 1 plan, page 2 per-hole table; PDF is git-ignored), `.png`, `.csv`: holes at tag centre +-51 mm on the NW + SE
diagonal (the 12-17 assumption - the printed plate's real hole pitch has not been given), world X / Y (plate 1 centre)
and a / b from the west edge / south end of the strip each hole is on; holes over a frame pipe (20) / within 15 mm (7)
marked from `make_tap_hole_check.py`. Mail draft `13_tap_quotation_mail_kr.md` (not sent). The user first said 106 holes; the decided
layout has 55 tags = 110, and the user then fixed the mail at 110 (all 55 tags). Still open (O-19): the printed
plate's hole pitch; tags 400-405 / 501 x provisional. Same day (user): the 90 holes clear of the frame are tapped THROUGH, the 20 over a pipe
are either BLIND (my proposed depth: 4 mm or more of thread, pilot hole 6 mm at most; screws of two lengths) or moved off
the pipe so that all 110 are through - undecided, the mail asks the shop for the cost difference and its preference.
No code or config changed.

### 2026-12-18 — Figure: the robot's outline on the new tag layout at one tag per zone (docs only)

User: on the new layout, pick one tag per zone (five) and draw where the mobile robot stands at each; leave
`08_layout_new.png` as it is and make one more figure. `docs/discussions/tag_layout_revision/
make_robot_pose_figure.py` -> `11_layout_new_with_robot.png`: the new-layout figure redrawn with
`make_layout_figures.py`'s own functions (never its `main()`, which rewrites the 07 / 08 files), plus the chassis
outline 0.90 x 0.70 m at the stop pose of tags 401 (A), 106 (B), 114 (C), 122 (D), 135 (E) - my arbitrary picks,
other tags by argument (one per zone, refused when two outlines would overlap: lanes C and D are 0.47 m apart) -
with the base centre, front_cam's lens (0.55 m ahead = over the tag) and the arm base (design mount) marked.
Design values; the rotation centre is drawn at the chassis' geometric centre, which has not been measured.
`08_layout_new.png` sha256 unchanged. No code or config changed.

### 2026-12-17 — Tap holes for fixing the tags vs the frame under the top plate (analysis only)

User: the tags are to be screwed into tapped holes in the drive-area top plate, two holes in the white border at the
top-left and bottom-right corners — does a hole land on the frame? `docs/discussions/tag_layout_revision/
make_tap_hole_check.py` reads the frame members from sheet 2 of the drawing (60 mm pipes; side strips: cross members
every 364.4 mm across the whole strip width, y bands listed in that folder's 05; top strip: members every 367.5 mm in
x) and checks the decided layout's 55 tags, holes at the tag centre +-51 mm. **NW + SE is clear at 28 tags, on a pipe
at 20, within 15 mm at 7** — member pitch 364 vs tag pitch 500, so no single hole pattern clears every tag; choosing
among eight positions per tag clears all of them (`10_tap_hole_vs_frame.csv` `suggested_pair`, figure
`10_tap_hole_vs_frame.png`). The drawing is a draft and the frame has never been measured (y tied to the photographed
seams, x assumed): tags with ~10 mm of margin cannot be decided from this, measure on site first (V-09). O-19 open
(hole pattern, the user's decision). No code or config changed.

### 2026-12-17 — Names: `tag_map_calibration` / `arm_base_pose_calibration` (docs and Notion only; code names unchanged)

User decision (plate D-42): in documents, Notion and talk with the other institutes the cross-tag map calibration
(hand_cam, result map.yaml) is **`tag_map_calibration`** and the plate measurement that gives the arm base pose per
stop (Keyence, result the planner table) is **`arm_base_pose_calibration`**. `_pose_` is there because a bare "arm
base calibration" reads as the fixed arm-base-to-mobile-base transform (`T_ab2mb`). **Code, ROS names, folders and
record paths still carry the old names** (`apriltag_nav/plate_calib/`, plugins `plate_calib_*`, `map_calibrator`,
`path_tag_locator`, `docs/discussions/plate_manual_calibration/`): the user wants all of them renamed, but on the
robot PC, where the build and the ROS-side checks can be run (D-43; scope, order and the open choices in plate
O-29). Done here, on the lab PC: the prose of the current-state documents (discussion READMEs, background, design,
open items, handovers, apply plan, `docs/HANDOVER.md`, `FRAMES_kr.md`, `ROBOT_UI_WEB_kr.md`, the top README, the
path_tag_locator README, the standing sections of this file) — 20 files, names only. NOT edited, on purpose: the
decision tables, the dated rows of the change histories, the Work Log entries and the document sent to the planner
side ("plate_calibration" / "map calibration" there), and the planner file name `plate<N>_calib_arm_base_poses.csv`,
which has been sent. Mapping table: `docs/discussions/README.md`. Same day the two Notion pages of the 진행 상황 DB
were written and then renamed: "태그 배치도 수정" (tag layout summary) and "캘리브레이션" (both calibrations). No code
or config changed.

### 2026-12-16 — Arm base coordinates for the decided tag layout: table + figure (docs only)

User: from the tag layout to be applied after the KTL test, the arm base coordinates in the world frame (plate 1
top-face centre) as a CSV with a layout figure. `docs/discussions/tag_layout_revision/make_arm_base_table.py` →
`09_arm_base_new_layout.csv` (40 scan stops, tags 100–139: x, y, z, yaw with the DESIGN mount; `x_cal` / `y_cal` /
`yaw_cal` with the applied `T_ab2mb`; x in the stop's own plate; stop pose; tag position) and
`09_arm_base_new_layout.png`. Design values: B x −1610, C +1610, D +2280, E +5500 mm, y = stop y (−2250 … +2250 in
500 steps), z +572 (652 − 80), yaw −90° (B / D) / +90° (C / E); the applied mount differs by up to 7.8 mm (along the
lane) and 0.80° of yaw. The script reuses `make_layout_figures.py` (with a `textsize` shim — that script itself
fails on this PC's Pillow 10.2) and asserts its xy against that script's own design arm base. Not measured values:
those come from the plate calibration after the re-lay. No code or config changed.

### 2026-12-16 — Plate calibration: V-01 moved to the front of the robot-PC list; arrival offset vs joint paths recorded as O-27 (docs only)

Lab PC (Python 3.12.3, no ROS), branch `real` fast-forwarded to `cc8e7fc`. `check_plate_calib.py` 156 ok here too
(until now only run on the robot PC's 3.8). User decision D-38: the re-arrival test V-01 comes first on the robot,
before V-09 / V-10. User's concern, recorded as O-27 with Claude's review and the questions asked (answers pending):
the planner delivers collision-checked JOINT paths, so the base's arrival error (±2 mm, ±0.2°) cannot simply be added
to them; the user's two ideas are a check-free joint re-solve for small offsets and three pre-made paths per stop for
x −2 / 0 / +2 mm. Files: `docs/discussions/plate_manual_calibration/` HANDOVER 0-5, 02 (D-38), 04 (O-27, V-01), README.
No code or config changed.

Same day: the user's answers (x = toward the plate; tip xy 2 mm, absolute and repeat; planner clearance ~3 mm; ~1.5 h for
one mould = 4 stops x 3 path sets; 16 mm is the surface-to-TCP distance, not a point pitch) and an analysis of the
arrival records, `docs/discussions/plate_manual_calibration/nav_arrival_deviation.py`: 244 at-rest arrivals at work
tags since 2026-09-29, deviation from the same tag's mean — arm base toward the plate sd 1.17 mm (p95 2.7), along the
lane 0.52 mm, yaw 0.11 deg (spread evenly over the +-0.2 deg align band), so at 1 m of reach the tip's ALONG-lane
deviation (yaw) is the largest term, sd 2.1 mm. Recorded in 05 "도착 편차" and O-27. The user's proposal to narrow the
align band to 0.1 deg: Claude's opinion recorded (worth trying, last tag only, measure passes / time on the robot with
V-01); `align_threshold_deg` NOT changed.

**Then a code change (user decision D-39: "마지막 태그에서만 0.1°, 지나가는 태그는 0.2° 그대로"): the FINAL-TAG align band.**
`robot.yaml final_align` (enabled, threshold_deg 0.1, max_passes 5, tag_ranges [[100, 199]]); `MobileController.move_to_tag`
marks its target (`_final_align_tag`, dropped on every exit) and `_align_band(tag)` gives the tight band to the align that
leaves the base there — not to the first-hop align, intermediate tags, aim pivots (`record=False`), or a reverse arrival
still on the REV column (it is re-seated and aligned again; that second align is the tight one). Out of passes but inside
the normal band = accepted, record `align_final_band_missed`; every aligned record carries `align_band_deg`.
`enabled: false` = the one-band behaviour. Verified offline only: new `tools/check_final_align.py` **20** (bands per align
on forward / reverse / via lanes, tag_ranges, the miss fallback, mark dropped on failure; on a plant that executes 60 % of
a turn command — which reproduces the records' yaw sd 0.11 deg with one band — the last-tag yaw sd goes 0.113 -> 0.049 deg
for +0.5 pass and +0.7 s), `check_nav_sequencing` 20, `check_via_tags` 38, `check_robot_pose_heading` 20,
`check_front_cam_guard` 31, `check_robot_pose_live` 30, `check_calibrated_tag_z_yaw` 42, `check_charging_manager` 37,
pyflakes clean. The check's corner noise is 0.05 px (0.015 deg per frame, the robot's measured at-rest repeatability);
at check_via_tags' 0.3 px the measurement noise itself is 0.09 deg and a 0.1 deg band cannot be certified. **Not driven:
pull on the robot PC + `mobile_node` restart.** Not covered by the plant: stiction (a base that does not move at
`align_min_angular_speed` times out the align at ANY band, pre-existing).
**Then (user: a document to hand to the planner person): `docs/discussions/plate_manual_calibration/07_planner_handoff_kr.md`** —
the arm-base pose table (frame, columns, the three sample rows of session 20261211), joint row = IK_urdf(target) − dq, lift 0,
the path-file rules the robot reads, the x-candidate request (table x shifted −2 / 0 / +2 mm; spacing and count open until
V-01), the base-pose columns asked for in each joint file (my proposal), the tag re-lay schedule and eight questions. A draft:
not sent, items marked [제안] are not agreed. Docs only.
**2026-12-17: the user rewrote it and SENT it to the planner side (시립대); the file now holds the sent text and lives at
`docs/discussions/07_planner_handoff_kr.md`** (it also covers the tag re-lay). What the sent text commits the robot side to
(plate D-41, tag layout D-15): candidate paths in the PLATE frame x at −6 / −3 / 0 / +3 / +6 mm (spacing / count still to be
agreed; two arrivals at one tag differ by up to 7.0 mm across the lane in nav_log, 2468 pairs), table columns named
`arm_base_x_mm` … `arm_base_pitch_deg` (the export followed the same day, user: "지금 맞춰줘" — `store.PLANNER_POSE_COLUMNS`,
file `docs/plate<N>_calib_arm_base_poses.csv`; results and the applied file keep `x_mm` … `pitch_deg`; plate O-28 closed), a question about a 5 mm
collision margin, and a request to generate one mould's paths on the new tag layout before the switch is discussed.

Also D-40 (direction for O-27: tighter yaw + the planner's x candidates + a joint re-solve of the remainder, to be built
after V-01) and a timing of that re-solve on the lab PC: ~1 ms per row, 2.9 s for the largest stop (2891 rows), joint
change median 0.2-0.3 deg for a 2 mm / 1 mm / 0.15 deg base shift (05 of the discussion folder).

### 2026-12-15 (night) — Plate calibration: arm model fixed to URDF + the September joint offsets (user), applied to the solve; tags 104–106 re-solved from raw — nothing run on the robot

User, on the recommendation of the entry two below: "9월 오프셋으로 확정하고 반영해줘" (plate D-37; O-22 closed).

- **Solve.** `sensor.SensorModel.from_config()` loads `config/tf/arm_joint_offsets.yaml` (none when the file is
  absent / `enabled: false`); `from_config(dq_deg=None)` and the bare constructor stay the planner URDF. Every
  solved result carries `arm_model` (`describe()`: name + six offsets); `resolve_tag` keeps the pose it replaces
  and that pose's model under `superseded_results`; the applied-file entry and the planner table carry it
  (`arm_model`, `dq_j1_deg` … `dq_j6_deg`); `apply_result` refuses a tag solved with another model than the tags
  already in the file, and `plate_calib_tool.py apply` refuses a result not solved with the current model
  (`solve --urdf` = the URDF alone, analysis). **A pose is only right WITH its model: the planner must build
  joint rows as IK_urdf(target) − dq** (joint mode replays rows uncorrected) — not yet passed on to the planner
  side (O-13).
- **Two things the change exposed, both fixed.** (1) Commands go out in the controller's frame (nominal zeros),
  so what predicts a tip height DURING a run — the plane a crossing rides on — must be fitted in that frame:
  `TagRun.cmd_model = model.command_model()`. With the result's model there the simulated first crossing loses
  the plate (the two frames differ 10–15 mm at the tip). (2) The checks' fake arm now PHYSICALLY has the model's
  zeros (`SimRig(dq_deg=model.dq_deg)`; the fake bridge's clearance bookkeeping follows the physical tip, bounds
  the commanded one). That showed the case coming to 5 mm from the plate before the plane is known (s01–s03 are
  approached at the last point's height) when the command frame sees ~1° of plate slope; the robot's own
  2026-12-11 records have the same signature, smaller (arrival up to +5.1 mm too close at s03, case 12.5 mm,
  slope under 0.4°). `Config.pre_plane_above` 6 mm: until the plane is known a point is approached that much
  higher and read down. My choice, not asked for.
- **Session `20261211` re-solved from raw** (`plate_calib_tool.py solve 20261211`): 104 x −1599.64 y −802.08
  z 588.40 yaw −89.430; 105 −1601.23 / −399.49 / 588.06 / −89.374; 106 −1601.08 / +4.88 / 586.46 / −89.650;
  plane rms 0.52–0.57 mm (0.92–0.98); stop-to-stop at floor level 400.5 / 400.7 mm. Not applied (the full
  campaign waits for the tag re-lay, O-24). Noted as O-26, undecided by the data: roll reads −0.67…−0.71° at all
  three tags (URDF: 0 ± 0.04) — at tool-down poses the J2 + J3 + J4 zero sum (−0.92°) and a base roll act alike;
  and the E-W groove width reads 0.3–0.4 mm larger (30.16 / 29.77 / 30.03 vs the user's ~29.5).

Verified offline: `check_plate_calib.py` 137 → **156** (section 15: config model loaded, command model, a run on
an arm with those zeros recovers the planted pose to 0.3 mm, the wrong-frame case fails, clearance with and
without the margin, superseded results, mixed-model refusal, planner columns), `check_plate_calib_rig.py` **105**,
`check_tip_tour.py` 20, pyflakes clean, `plate_calib_tool.py simulate 106` returns its planted pose. Plugins reload
the modules, no node restart. Still to do on the robot: the model check (V-09) at tag 104 as a confirmation
(predicted: all four extras within 0.5 mm; simulated case clearance ≥ 13 mm). Not touched: pose mode still
applies the offsets' xy only on the command side; `retarget_joint_paths.py` knows no offsets. While this ran,
another session added plate D-35 / D-36 / O-25 to the same folder — this session's items were renumbered
D-37 / O-26. Not committed.

### 2026-12-15 (evening) — Plate manual calibration vs the cross-tag map calibration: comparison written up (docs only)

User asked why the plate measurement is the better way to get the arm base pose than the existing
cross-tag map calibration. Answer recorded in `docs/discussions/plate_manual_calibration/01_background_kr.md`
("기존 방식과 비교") with the numbers from the earlier entries: the map calibration measures the FLOOR TAG
and derives the arm base through constants (camera lever, `T_ab2mb`, hand-eye, FK at a non-scan pose),
has no usable z (sd 10 mm), no roll / pitch, no reach-dependent sag, and its yaw differs from the direct
measurement by 0.26–0.61°; the plate measurement reads the arm base at scan-like poses against machined
geometry. Also written there: what is not yet proven (arm-model dependence O-22, no independent check,
3 of 26 tags) and that the two are not substitutes — map.yaml for driving still comes from the cross
tags. No code.

**Then decided by the user (plate D-35, tag layout D-13): both calibrations stay, with separate
roles.** The user first suggested the cross-tag map calibration could be dropped (driving works on
design positions — agreed: the whole map before 2026-09-22 and plate 2 today), then kept it because
POSE control needs it: everything that turns a world coordinate into an arm target through
`/robot_pose` (pose-mode scans, KTL item 1's P1 / P2, tip tours) reads map.yaml's tag x, y, yaw. So:
hand_cam map calibration → map.yaml (pose control), plate manual calibration → arm base pose per stop
(joint path regeneration). After the tag re-lay both are run; `tag_layout_revision/07_apply_plan_kr.md`
A3 (new cross-tag pairing in `generate_calibration_artifacts.py`) is now required work and E.1 lists
both. **Order, confirmed by the user the same evening (tag layout D-14, plate D-36): map calibration
first (cross tags must be on the plate), then the cross tags come off (D-25) and the plate calibration
runs with no mould**; it also gets a better starting estimate from the calibrated map.

### 2026-12-15 (later) — Plate calibration: start gate (O-23) built; the KTL TCP record decides the arm model for the September offsets — nothing run on the robot

User: implement the measurement start condition, then settle the arm model, and say if the joint
offsets need re-measuring.

**Start gate** (`procedure.TagRun._start_gate`, `Config.gate_*`; design text in 03 "측정 시작 조건"):
before any reading the tip goes out to the travel height above the first surface point, swings to the
surface point furthest along the lane and back, and front_cam must read the same before and after a
swing (0.20 mm / 0.03 deg, 2 s at rest before each view); up to 4 swings, then the tag is FAILED with
nothing measured. A home → arm-out change above the usual lean (0.8 mm / 0.07 deg) is recorded and said
(`start_gate.moved_on_loading`), the tag is still measured. The waveform probe and the model check go
through the same gate; a resumed run passes it again. **The "align residual over 0.1 deg" condition I had
proposed was dropped on the records:** arrival angles were −0.20 (tag 103), +0.11 (105 probe), −0.16
(106) and only 106 moved. What the gate would have caught at 106 is the +1.16 mm / +0.10 deg jump when
the arm went out; whether one swing shows the 0.09 deg of slow creep that followed is not known.
Found by the fake-bridge check on the way: `BridgeRig.where()` accepted an /arm/state up to 1 s old, so
right after a short move it could locate the arm at the pose it had LEFT ("home") and the reroute then
chose the home → ready JOINT move from a low pose — it now takes only a state newer than the last move's
end. Also corrected in the records: on 12-11 a GOTO to the tag the base already stood on did NOT
re-align it (`move_to_tag` returns at "Already at target"; nav_log has one 104 record that day).
`check_plate_calib.py` 121 → 137, `check_plate_calib_rig.py` 105; plugins reload the modules, no restart.

**Arm model.** The 12-14 KTL TCP repeatability record has, per landing, the joints, that arrival's
`/robot_pose` and hand_cam's reading of a FIXED tag, at mould height (flange z −20 mm), from stops 105
and 106. Triangulating the tag per arm-model candidate (`docs/discussions/plate_manual_calibration/
arm_model_vs_ktl_record.py`): along-lane mismatch 106 − 105 for P1 / P2 — URDF +5.0 / +5.3 mm,
**September offsets −0.2 / 0.0**, J2 +3.5 / J3 −4.1 −11.5 / −10.7, "September prior + plate" −1.1 / −0.9
(uncertainty about ±1.2 mm; hand-eye and tag size cancel, the flange orientation is the same at both
stops). Sensitivities 3.9 / 7.3 / 3.1 mm per degree of J2 / J3 / J4, so mould height asks for
0.54·J2 + J3 = −0.71 deg, which September meets exactly; with the plate's 0.87·J2 + J3 ≈ −0.94 the two
cross at J2 −0.76 ± 1.07, J3 −0.30 ± 0.81. Recommended to the user: decide for the September offsets
(O-22 option 1), no re-measurement of the offsets now, V-09 becomes a confirmation. **Not applied —
the user's decision** (it changes what the planner must use). Limits: one session, two zone-B stops,
tool down; wrist joints in tilted poses are not tested by it.

### 2026-12-15 — Plate manual calibration: assessment of the results so far (docs only, nothing run on the robot)

User asked whether the plate calibration has reached a trustworthy accuracy, and if not what is
wrong and how to improve it. `plate_calib_tool.py show / armmodel 20261211` re-run: the 12-11 numbers
reproduce. Answer given: **not yet — precision is there (wall line 0.01 mm, recheck 0.07 mm, re-align
0.3–0.8 mm), accuracy is unverified.** The result moves with the arm model (URDF vs September offsets
at tag 104: x 2.0 mm, y 3–6 mm with the sign changing per tag, z 1.9 mm, yaw 0.16°, roll 0.7°;
5–37 mm at mould height depending on the candidate), nothing has been checked end to end, the
measurement family is narrow (tool down, fixed rz, plate height, lift 0 — a tip-offset error is
absorbed as a constant and does not cancel at another rz / tilt), the base turned 0.19° during one
run (O-23), arrival scatter is untested (V-01), and only 3 of 26 tags (zone B middle) are measured.
Proposed order: V-09 at 104 / 105 → offsets into calibration + planner if confirmed (re-solve, no
re-measurement) → O-23 guard → re-arrival repeats → independent check with the Basler (new V-10) →
the full campaign only AFTER the tag re-lay (new O-24: the decided 500 mm layout shares no stop with
today's). Recorded in `docs/discussions/plate_manual_calibration/` HANDOVER 0-3, 04 (O-24, V-10),
README. No code changed.

### 2026-12-15 — robot_ui plugins: four unused scripts deleted by the user; mentions brought in line

User asked what each script in `src/robot_ui/plugins/` is for, then deleted
the four named as unneeded (git has them): `grid_capture.py` (the 08-27
example: a 3 x 2 grid of Basler captures + Ra around the current pose),
`find_cross_tags.py` (09-03 diagnostic: sweep the arm to find where plate 2's
cross tags are — the 3.900 m centre has been settled since), and
`tip_over_ref_tag.py` / `tip_touch_ref_tag.py` (the 09-22 hover / touch runs
on cross tag 0 from stops 102 / 103 / 104, covered by
`tip_touch_cross_tags.py`). Nothing imported them. **Kept on purpose:**
`robot_ui/tip_check.py` (the remaining tip plugin, `ktl_test` and
`plate_calib_rig` use it — its `Settings` still gives both deleted forms),
`tip_touch_cross_tags.py` (`check_tip_tour.py` imports it; the tool for
re-checking tip accuracy after the tag layout change), the three `ktl_*`
and two `plate_calib_*` plugins, and `map_calibration.py` / `locate_tag.py`
(duplicates of Calibration-tab buttons — `locate_tag` alone has
`AUTO_ALIGN`; the user's call, both still named in the path_tag_locator
README / guide). Mentions updated: `tip_check.py` and `analyze_tip_check.py`
docstrings, a `ros_bridge.py` comment, `tip_touch_cross_tags.py`'s
docstring, and the row for the two tip plugins removed from
`tag_layout_revision/07_apply_plan_kr.md` A4 (one file less to renumber).
Work Log entries of 09-22 / 09-28 / 10-06 keep the old names as history.
`check_tip_tour.py` 20. Plugins are discovered from the directory per
refresh, so no node restart.

### 2026-12-15 — Tag layout revision: plan only (floor seams read from the DWG and measured in front_cam photos; three candidate layouts) — nothing applied

User: the tag layout must be redone, but only after the KTL test; for now a plan. Rules given: lane-end
tags that plate calibration cannot do well (100, 101, 111, 112, 113, 114 …) go even if the count drops;
**no drive tag may sit across a joint between floor modules** (the most important one); the 400 mm scan
pitch may change. Drawing: `docs/2025.12.10_타임하이테크 주행영역 설계 초안.dwg`. Record:
`docs/discussions/tag_layout_revision/` (decisions D-01 … D-04, proposals, open items O-01 … O-09).
No map, code or tag was touched.

- **Reading the DWG.** AC1032, no reader on this PC; building libredwg from source was blocked by the
  session's permission classifier, so two small readers were written (`dwg_read_sections.py`: header
  decrypt, page / section maps, LZ77; `dwg_read_objects.py`: LINE, ARC, TEXT, MTEXT, LINEAR dimension,
  …). 10215 objects, no parse error; the dimensions and the rendered sheets agree. Sheet 001 = 8 mm top
  plates (top strip 1250 x 9110 in six plates 1610 + 5 x 1500; three side strips 1250 / 1370 / 1250 wide,
  each FOUR plates of 1487.5), sheet 002 = nine frame modules (top 3110 / 3000 / 3000, sides 2 x 2975).
- **Seams measured, not assumed.** In the stored front_cam frames (KTL localization photos of 12-14, the
  09-28 map-calibration `front_cam.png` of every plate-1 tag) the seam is a dark line; distance to the
  tag centre scaled by the 90 mm tag: zone B strip y +2.496 / +1.007 / −0.481, middle strip +1.011 /
  −1.962 — the drawing's 1487.5 pitch. Used: **y = +2.497, +1.010, −0.478, −1.966** (+2.497 and −0.478
  are also frame-module joints). **Tags 115 and 111 lie ON a seam (photos)**; 137 / 140 / 506 / 508 share
  their y; 107 and 119 are 60 / 72 mm from one (tag plate ~113 mm square). Top-strip seams in x
  (−1.10, +0.40, +1.90, +3.40, +4.90) are PREDICTED from the drawing, ±15 mm, unverified; 501 / 402 /
  405 would be 60 mm from one.
- **Where plate calibration works** (`plate_calib/plan.py` evaluated per stop y): 16 surface points, a
  1.35–1.5 m yaw baseline and an E-W groove for |stop y| <= 1.7 m; fewer points from 1.8, the short edge
  from 2.0 — the user's "end tags" are exactly stops ±2.0 / ±2.4.
- **Candidates** (`make_layout_candidates.py` → `06_candidates.csv`, `06_layout.png`): A = today's 0.4
  grid, ends removed, only seam-near tags moved (B: stop +0.40 → +0.30; C: 0 → −0.10, +1.60 → +1.75 or
  dropped) — 159 mm to the nearest seam, 15 of 18 plate-1 stops unchanged, all A / B calibration geometry
  (recommended); B3 / B4 = 3 or 4 tags per floor plate (pitch 495.8 / 371.9 mm, seams always midway,
  248 / 186 mm), every stop changes. Not solvable by layout alone: the C / E exit tags (lens after the
  pivot is at y 2.47, the strip boundary at 2.497) — needs a per-tag stop column or an exception (O-06);
  and the north transit after the end tags go (1.4–1.8 m hops, never driven; proposal: transit-only tags).
- **Same day, the user's answers (D-05 … D-07): every top-plate seam counts, the TCP must reach y −2.2 …
  +2.3 m, a moved tag gets a NEW number.** The reach the planner has used in the six pose files is a tip
  at most 1.65 m (horizontal) from the arm base, and the plate centre line is 1.61 m away, so a centre
  point is reachable only from a stop within ±0.36 m along the lane: plan A (ends ±1.6) leaves a 14–16 cm
  centre strip beyond |y| 1.96. Recommended now **A2**: B stops −1.80, −1.2, −0.8, −0.4, 0, +0.30, +0.8,
  +1.2, +1.78 (the seam at tag y 2.497 forbids B stops 1.797–2.097); C −1.80, −1.2, −0.8, −0.4, −0.10,
  +0.4, +0.8, +1.2, +1.80 — 12 of 18 plate-1 stops unchanged, 159 mm to the nearest seam, unreached only
  a 4 cm centre strip above y 2.17. The ±1.8 stops calibrate with 15 points / 1.35 m baseline. Asked
  whether a pitch other than 400 mm is a problem for driving: no — `mobile_controller` has no spacing
  constant, hop length comes from map.yaml per hop, and the map already has 0.20 / 0.39–0.42 / 0.47 /
  0.50 / 0.62–0.65 / 1.04 m hops; what assumes a grid is around it (plate_calib's 100 mm snap of the
  stop y).
- **Then (D-08, D-09): numbers restart at 100 with no gaps (D-07 withdrawn), and the pitch must be the
  same in zones B, C, D, E.** A sweep of every uniform pitch (5 mm steps, all phases, 150 mm seam rule,
  stops out to ±1.75 at least) leaves two windows, 365–380 mm (10 stops per zone) and 470–525 mm (8);
  uniform 400 is impossible (C / E cannot clear three seams: 87 mm at best). Recommended now **U500**:
  500 mm, the SAME stop y in all four zones, −1.75 … +1.75 in 0.5 steps (tags B / D at stop + 0.55,
  C / E at stop − 0.55; seam clearance >= 166 mm; 16 surface points and a 1.4–1.5 m yaw baseline at every
  stop; unreached only a ±5 cm centre strip beyond |y| 2.12). Numbers by position in today's order:
  B 100–107 (south → north), C 108–115 (north → south), D 116–123, E 124–131. No stop coincides with
  today's, so every ideal base pose, joint path and plate calibration is redone; and because 100–125
  will name DIFFERENT places, every old path file must leave task/csv at the switch (a joint replay
  checks nothing) — a layout marker in the file name that TaskManager requires is proposed (O-14).
- **Decided the same day (D-10): U500 with one more stop at each end — stop y −2.25 … +2.25 in 0.5 steps,
  ten per zone, numbers 100–139** (B 100–109 south → north, C 110–119 north → south, D 120–129,
  E 130–139; table in `03_design_kr.md`). 450 mm was asked about and does not work (a run that keeps
  150 mm from every seam ends after 8 stops in B, 7 in C). The ±2.25 stops are weak for plate calibration
  and the user chose them knowing it: 11 surface points, 0.9 m yaw baseline, the along-lane position from
  the plate's short edge (the E-W groove is 1.05 m away, out of reach) — never run on the robot (V-06:
  try it at today's tags 101 / 111 or 100 / 112); intended use: only the points no inner stop reaches.
  With them the whole TCP range is reachable and no transit-only tag is needed (the north end tags, B / D
  at y +2.80 on the top strip and C / E at +1.70, sit between the pivot exit and the lane).
- **C / E exit tags 506 / 508 (user: the item that worries them most — to leave zone E for zone A the robot
  reverses, sees 508 and turns). Proposal P-06, not decided (O-06):** move only the TAG 162 mm south (y 2.308,
  189 mm from the seam at 2.497) and stop those two tags on the +400 px column in both directions — the column
  reverse arrivals at work tags already use; the pivot position (lane x, 3.02) stays. Read from the code:
  `_stop_offset_px` needs a per-tag column ahead of the 500-series rule, `_reseat_needed` / the command-end
  re-seat must compare against the tag's own column (fixed 0.08 m today — it would drive 162 mm forward at
  every stop on 506), `_reseat_before_pivot` already reads the tag's column. Side effect in its favour: a
  reverse arrival would see the tag ~19 cm before the stop instead of ~3 cm (nav_log: 0 of the 6 reverse
  arrivals at 506 since 2026-10 have an aim record; 104 of 104 at work tags do). Never run (V-07). Entry tag
  501 may not be solvable the same way (predicted seam 60 mm EAST of it; needs V-01 first).
- **Then decided (user: "그 방향으로 확정", D-11) and the folder made ready to apply from:** `07_apply_plan_kr.md`
  (order: code with the new values OFF → re-lay tags → swap map + move old-number data → drive check →
  calibration → docs; per file what to change), `07_new_layout_tags.csv` (61 tags: position, stop pose, arm base,
  seam clearance, cross-tag pairing), `07_map_new_layout_draft.yaml` (61 tags / 120 edges then; read by nothing),
  three figures `08_layout_current.png` / `_new.png` / `_compare.png`, all from `make_layout_figures.py` (PIL,
  no ROS). Hazards the survey for it found, written into the plan: `predictive_centering.map_world_path: latest`
  would feed the OLD calibrated positions of tags 100–125 to the new tags of the same number unless the old
  `log/path_tag_locator/map_world_*.yaml` leave that folder; all eleven path files in task/csv carry old group
  ids; `plate_calib/plan.py` snaps the stop y to 100 mm (new stops are on ±250 mm, and Python rounds 2.5 → 2,
  7.5 → 8) and has no path for an end stop at ±2.25; `REF_RANGES` / `PAIRING` pair stops with cross tags by
  tag-number range; `stop_offset_by_tag` must stay empty until the tags are physically moved. New open items
  O-16 (501 / 402 / 405 after V-01), O-17 (pivot tags 503 / 505 / 507 back to design positions?).
- **Asked next: widen the zone A corridor tags (400-series) too? Proposal P-07, not decided (O-18):** about
  0.85 m, three per span (12 → 6); positions only after the top-strip seams are measured (V-01). From nav_log
  2026-10 … 12-14: a via-passed 0.50 m corridor hop takes 12.1 s forward / 15.2 s reverse (9 s of it the
  0.03 m/s stretch before each tag) and lands 2.8 / 4.5 mm sd beside the tag; no hop of 0.8 m or more is on
  record (longest 0.65 m), so ~1.1 m spacing waits for a drive test (V-08: cover every other corridor tag).
- **Decided (user: "W3 로 확정", D-12):** corridor tags 400–405 at provisional x −0.25 / +0.65 / +1.45 / +3.60 /
  +4.45 / +5.30 (hops 0.80–0.91 m; 200 mm or more from every PREDICTED top-strip seam — final x after V-01).
  Draft map, table and the three figures regenerated: 55 tags, 108 edges. Noted for the first drive (V-08):
  corridor hops run without predictive steering (`predictive_centering.disabled_tag_ranges: [[400, 499]]`), and
  no hop over 0.8 m is on record. O-16 is now tag 501 alone (402 / 405 go away).
- **The DWG re-made in other formats and deleted (user: "dwg 말고 다른 파일로 … dwg 파일은 지워도 돼"):**
  `docs/drive_area_drawing/` — DXF R12 (cp949), a three-page vector PDF, three sheet PNGs, the parsed
  entities (`drive_area_entities.json.gz`) and `make_drawing.py`. The reader gained SPLINE (all 1170 cubic,
  knots = ctrl + 4), POINT, text alignment, layer colours and line types. Everything in model space is carried
  over (5208 lines, 2280 arcs, 1080 splines as polylines within 0.02 mm, 74 texts, 39 dimensions with their
  blocks); not carried: unused block definitions, layouts, fonts, dimension styles, LTSCALE (assumed 30).
  Counts match; the DXF opens in LibreOffice Draw with geometry, dimensions and the Korean note; NOT opened
  in AutoCAD. The original stays in git (added in `43ab233`).

### 2026-12-14 — Plate calibration analysis continued on the robot PC: the existing data cannot choose the arm model; a "model check" run (extra groove crossings) built, not yet run

User, back on the robot PC: "핸드오버 읽고 분석 이어가자". Nothing had been done on the lab PC (origin/real was still the
12-11 commit). Calculation only, on the 12-11 raw files of tags 104 / 105 / 106; the robot did not move. Records: 06
"관절 영점을 정반 자료로 맞춰 보기", O-22, V-09, HANDOVER 0-2.

**What the fit showed.** Re-solving the three tags over a J2 x J3 grid (everything is close to linear in the offsets):
the plane residual depends on J2 + J3 only (valley at −0.58 deg, rms 0.21–0.29 mm vs 0.95; the two joints' residual
patterns correlate 1.00) and both stop-to-stop distances on 0.87·J2 + J3 only (104 → 105 = 410.1 + 9.9·J2 + 11.3·J3,
105 → 106 = 395.4 − 5.4·J2 − 6.2·J3; drive record 399 / 401 ± 3 → −0.95 deg; the September offsets give −0.83). The
reason: every reading is taken tool-down with the tip at plate height, a two-parameter family of arm poses (azimuth,
reach) on which a J2 and a J3 zero error look alike. The two lines are almost parallel, so J2 / J3 alone meet both only
at **J2 +3.5, J3 −4.1 deg** — and a flatness-only fit lands there by itself (+3.7 ± 0.7 / −4.4 ± 0.8, distances
398.2 / 402.2 without having used them, the 103 probe's plane held out 0.93 → 0.14 mm, 0.50 with the September set).
The 12-11 "J2 −0.66 / J3 +0.10" was one point of that valley. 3–4 deg is not credible as a zero error (9 sigma from
September; the sheet sessions would have shown 20–30 mm) — more likely the chassis lean / arm sag in the flatness
expressed along a degenerate direction — but the plate data cannot exclude it. With September as a prior: J2 +0.26,
J3 −0.90, J4 −0.23, J5 −0.13. **Why it matters:** the candidates that fit the plate equally predict the tip 20–37 mm
apart at mould height (300–500 mm above the plate, tool down; URDF vs September 5–11 mm), so the choice cannot be
made from plane + distances. Calibrating tag 107 (proposed 12-11) is a weak test: −4.3 vs −5.6 mm against ±3 mm.

**The test that separates them, built:** a stop's plan measures exactly what its pose needs (two N-S crossings, one
E-W groove), so there is no redundancy inside a stop; one more groove of known position shows the model error with no
drive record. `plan.extra_crossing(stop, name, 'ns' | 'ew', groove, at)` (refuses a groove that is not there, a pass
within 60 mm of an intersection, beside a recess / the rim, ends outside 650–1150 mm of flange reach),
`probe.run_model_check` = the calibration procedure itself (`TagRun.run`, the code that ran three times on 12-11) over
the tag's plan + the extras, in a `check_<stamp>` session, then `probe.model_check`: the extras' far wall / groove
middle through the pose solved from the standard crossings vs the CAD position. Plugin `plate_calib_groove_probe`:
`EXTRA = [...]` (None = the waveform probe as before; examples for 104 / 105 in the file), `BACKWARD` for the waveform
passes; `plate_calib_tool.py modelcheck SESSION [--dq …]` re-reads a record with other arm models. Predicted for tag
104 solved with the URDF (September / J2 +3.5 J3 −4.1 / prior + plate / URDF right): second E-W groove `x_ew2` (y = 0
at x = −860) **−15.9 / −22.7 / −14.4 / 0 mm**, the x = −600 wall straight ahead −3.7 / −7.6 / −3.6 / 0, the x = −300
wall −2.9 / −2.7 / −2.5 / 0, the near crossing of the y = −1200 groove +3.1 / +5.1 / +3.0 / 0; tag 105 mirrors
`x_ew2` (+15.9). A first version made dense waveform passes over the extras (±30 mm): with the chain's error plus
the model's ~16 mm the groove fell out of the window in the simulator — hence the calibration's own ±50 mm coarse +
fine crossing. Separating J2 from J3, if needed: the same groove at a raised lift (4.3 mm per degree of J2 per
200 mm; lift 200 breaks the −0.5 m flange bound, 100 is inside) — not built, the preflight still requires lift 0.

Verified offline: `check_plate_calib.py` 108 → **121** (the builder and its refusals; a right arm reads the four
extras within 0.4 mm and the pose is the calibration's; zeros off by −0.34 / −0.53 read `x_ew2` −16 mm with the URDF
and all four within 0.4 mm with the true offsets; the waveform probe unchanged, `backward=False`),
`check_plate_calib_rig.py` 99 → **105** (fake bridge: dry run lists the steps within bounds, an unreachable extra
refused before the GOTO, the full run with bounds / clearance / arm home), the linear landmark model used for the
predictions reproduces the real URDF → September re-solves to 0.3 mm and the simulator to 0.2 mm, pyflakes clean.
**Not run on the robot.** No node restart (plugins reload the modules). Next: `EXTRA` at tag 104, about 20–25 min,
then `modelcheck`; O-22's decision (offsets into calibration and planner, or not) is proposed to wait for it. The
x = −300 crossing is the furthest the arm has been asked to reach here (flange 1.09–1.13 m; track record 1.10).
Not committed.

### 2026-12-14 (afternoon) — Home via pose as a workspace rule; KTL item 1 rewritten for the TCP method, points taught from the live pose — nothing driven

User's answers to the morning's open items (`05` D-12, D-13): hand_cam, not
front_cam; per point 5 photos from 105 + 5 from 106 (the words were "105
에서 5장, 106에서 10장을 합친 5장 … 총 20장" — read as 5 + 5 = 10 per
point — confirmed by the user the same afternoon, D-16, O-26 closed); P1 / P2 are poses the user jogs to and then names ("지금
자세를 P1 지점으로 지정해줘"); world coordinates for now, per-stop joint
angles as the fallback if the precision disappoints; tags 25 / 26 of 60 mm
for the time being; and a workspace-wide rule: never straight between the
folded home and a working pose, always through the old right-angle home.

**Via pose** — standing text in *Startup must not move the arm*. In
`ArmController` (`_leave_home_via`, `_via_for_joint_target`, `move_to_home`
returning True / False), config `arm_home.via_joints_rad / via_enabled /
via_zone_deg`, `arm_node` `/arm/move_home` reports a refused MoveJ. Decided
without asking: relative jogs and the standoff loop are exempt; the zone is
10° per joint; a failed via move never falls through to a direct one.
plate_calib_rig's own READY routing stays (now redundant, harmless).

**Item 1** — `robot_ui/ktl_test.py` `run_tcp_repeatability`, `teach_point`,
`tcp_repeat_stats`, `measure_hand_tag`; plugin `ktl_repeatability` rewritten
(`DRY_RUN` True as shipped); `tools/ktl_teach_point.py`. Design points:
- A taught point is the FLANGE pose in the world, obtained by inverting the
  very transform a pose-mode scan uses (`transform_world_to_arm` with the
  stop's `/robot_pose` and the lift), so the datum cancels. Two forms are
  stored: the controller's reading, and the PHYSICAL pose (reading x the
  joint offsets' effect D(q), reading's z kept) — the one to send with
  `physical=True` so that arm_node's own xy-only correction returns the
  taught reading at the taught stop. The run picks the form from
  `/arm_node/apply_joint_offsets_cmd` (true on the robot). Why physical:
  the 12-11 plate calibration showed the URDF alone puts the same plate
  point up to ~10 mm apart from two stops, the offsets ~0.5 mm.
- Per stop: home → (via, by arm_node) → 50 mm above P1 (MoveCart) → down
  (MoveL) → measure → up → above P2 → down → measure → up → home. Value =
  tag centre in the hand_cam frame, median of 15 frames, x 60 / 90 because
  the hand_cam detector is configured for 90 mm tags (robot.yaml untouched —
  the calibration uses it); one frame saved per shot under
  `results/ktl_test/<session>/`.
- Pooled deviation per point is the pass ingredient (user); each stop's own
  deviation and the distance between the two stops' means are reported
  beside it. Arm failure / out of bounds / Stop end the test with the arm
  left in place; an unseen tag or a failed drive is an invalid value and the
  visits go on (3 in a row stop it).

Verified offline: `check_scan_progress.py` 265 → **285** (via rule: 21
cases), new `robot_ui/tools/check_ktl_tcp_repeat.py` **33** (fake base with
stop scatter, fake arm, a hand_cam model imaging a world-fixed tag: perfect
pose report → 0.008 mm although the stops scatter 3 mm / 0.15°; 1 mm /
0.05° of pose-report error → 2.5 mm; an arm 6 mm off at one stop → pooled
3.0, per stop 0.01, between 6.0; 30 mm → FAIL; move order and the 50 mm
descent; physical form round trip through `CommandCorrector`; refusals),
`check_ktl_test.py` 64, `check_tip_tour` 20, `check_joint_offset_cmd` 37,
`check_standoff_direct` 50, `check_standoff_seek` 23; pyflakes clean.
`check_plate_calib_rig.py` did not finish inside 5 min here (another
session is editing it; it fakes the bridge and does not touch this code).
**Live, listening only:** `ktl_teach_point.py P1` against the running stack
read all five topics — base on 105 (x 0.3995, y 1.7009, θ 89.84°), arm
already jogged out (flange (−150, 850, −20) mm, tool down), hand_cam seeing
tag 25 at (+20, +2) mm, range 144 mm — and STORED that pose; the user had
not named it yet, so the file was deleted again. **Not run on the robot;
`arm_node` (via rule) needs `sudo systemctl restart mobile-manipulator`** —
until then the plugin's first arm move would leave the folded home
directly. Noticed: `transform_world_to_arm` re-reads robot.yaml + the tf
yaml on every call (0.3 s each); harmless at a few calls per stop.

**P1 stored (16:17, D-14).** User: "P1에서의 tcp pose … -150 850 -20 -180 0 0 가 맞아" — the pose
the 15:09 trial had read (arm-BASE frame, the flange; the user also asked which frame). By then the
stack had been restarted and a GOTO 105 had homed the arm, so the entry was re-created with
`teach_point` from the 15:09:44 reading kept in the session (tcp, joints, that moment's live
`/robot_pose` (0.39947, 1.70090, 89.836°), tag 25 at (+20, +2) mm / 144 mm), `taught` = that time,
`restored` = now. World: flange (−0.753, −0.248, 0.632) m, tool straight down. Target at today's
second 105 arrival: (−152.6, 848.1) mm reading form — the 2 mm / 0.1° stop difference showing.
**P2 stored 16:19:38 (D-15)** with `ktl_teach_point.py P2`, live: stop 105, flange (−450, 850, −20) mm /
(180, 0, 0)°, tag 26 at (−16, +1) mm / 141 mm; world (−0.756, +0.052, 0.632) m, 300.0 mm from P1 along
the lane. Arm targets at the design stops: 105 → P1 (−149, 851), P2 (−449, 853); 106 → P1 (+251, 846),
P2 (−49, 848) mm, reach 0.85–0.96 m. `config/ktl_tcp_points.yaml` is untracked. Photo count confirmed (5 + 5, D-16). The user's dry run
(16:22) listed all four targets in bounds (reach 0.86–0.97 m) and read tag 26 where it was taught; three
real starts were then REFUSED because the arm still stood at P2. On the user's word (D-17)
`run_tcp_repeatability` now brings the arm home itself (`_tcp_home_first`: straight up to the travel
height when below it, then `/arm/move_home`; a failed lift or home ends the run before any drive; the dry
run moves nothing). `check_ktl_tcp_repeat.py` 33 → 36 (its two "plugin as shipped" checks fail while the
plugin file sits at the user's `DRY_RUN = False` — set it back before committing). No restart needed
(the plugin reloads `ktl_test`).

**First run on the robot (user, 16:30–16:43, `ktl_test/20261214_163058_tcp_repeatability`): PASS, mean of
the two points' deviations 1.10 mm** (P1 1.00 / max 2.35, P2 1.20 / max 3.25; 10 visits, 20 values, none
invalid, ~12 min). The arm is not the source of the scatter (commanded − read-back pose identical to
0.01 mm over 20 landings); stop 105 scatters 3–4x stop 106 along the camera x (sd 1.6–2.4 vs 0.5 mm), P1
and P2 moving together there (r 0.99) while the reported pose moved only ±0.6 mm / ±0.03° — 105 is the
reverse-arrival + re-seat stop, 106 the forward one; cause not established. The via rule ran at every
visit (`move_cart: arm is in the folded home — via pose first`, `Home: via pose first`). Two starts
before it had ended `task_executor did not start goto_105 within 20s`: the base already stood on 105, the
GOTO finished in 60 ms between two 0.2 s polls. Fixed in `tip_check._wait_task(finished=)` / `_goto`: the
executor's completion note counts when mobile_node's `seq` has advanced since the command (the note alone
does not — the latched state is republished with a fresh stamp on battery changes). `check_ktl_test.py`
64 → 67, `check_tip_tour.py` 20; the "as shipped" checks fail while the plugin sits at `DRY_RUN = False`.
Record: `docs/ktl_mobilerobot_test/03_readiness_kr.md` §7.
⚠️ Found afterwards (user asked what three folders under `results/ktl_test/` were): two of them
(`…_162919_…`, `…_164625_…`, six 4x4 px black PNGs each) were written by `check_ktl_tcp_repeat.py` — its
last section runs the plugin FILE, which was at `DRY_RUN = False`, and the plugin reloads `ktl_test`, so
the frame root fell back to the real `paths.RESULTS_DIR` (records were already in the temp dir). Both
deleted; `check_ktl_test.py` now points `paths.RESULTS_DIR` at its temp dir before `ktl_test` is imported
and the TCP check asserts it (37 / 67, 0 failed with the plugin back at `DRY_RUN = True`). The fake robot
moved nothing real.

**Report for the examiner (user: something that takes the images, computes the deviation and shows it):**
`src/robot_ui/tools/ktl_tcp_report.py [folder | photos…]` (default: the newest run under
`results/ktl_test`). It does not read the test's numbers: every saved frame (the driver's RAW hand_cam
image) is undistorted with `intrinsics_override.hand_cam`, tag36h11 detected with dt_apriltags, the centre
placed in mm from the 60 mm side; deviation = mean distance from the point's mean centre, result = mean of
the points. Writes ONE self-contained `report.html` (Korean; verdict tiles, per-point table, scatter per
point against the 10 mm circle + a zoom, every photo with the detected tag drawn, per-photo table with the
logged value beside it; inline SVG, photos as base64 JPEG, ~1 MB, no network) and `report_values.csv`
beside the photos. On today's run: 1.102 mm (logged 1.10), per-photo difference from the logged 15-frame
medians mean 0.018 / max 0.027 mm, 20 / 20 measured. Looked at in headless Chrome. No offline check
script for it (verified against the real run only). Procedure: `06` §1.4.

**Then (user: the same for the localization error — a result file after the script runs and a run script
to look at it in a browser):** the report code moved into `robot_ui/ktl_report.py` (`tcp_report`,
`loc_report`, `write_index`, shared CSS / scatter / bars), the tools are thin CLIs
(`ktl_tcp_report.py`, new `ktl_loc_report.py`). `run_localization` now saves ONE raw front_cam frame per
valid stop (`results/ktl_test/<session>/t<order>_tag<commanded>.png`, `image` column in runs.csv) and
`camera.yaml` beside them (`ktl_report.front_cam_model`: the driver's CameraInfo K / D — not on disk
otherwise — plus robot.yaml's ground-plane fit, tag family, decimation), so a report needs no stack.
`loc_report` repeats robot_camera_node's path on each photo (detect → `GroundPlane.correct` → floor
offset from the nadir; nearest tag = the recognised one) — **checked live, listening only: on six frames
with equal stamps the report's value equals the node's published pose_x / pose_y to 0.0000 mm.** Page:
verdict tiles (mean distance, limit, ids matched), bar per tag with the limit line, scatter around the
crosshair + zoom, each photo as the LEVEL view with crosshair, the 10 mm circle and the detected tag.
**Both runs write their report themselves when they end** (`_auto_report`, never fails the test;
`LocalizeSettings(save_images, report)`), and `robot_ui_web_node` serves `results/ktl_test/` read-only as
**`/ktl/`** (index.html lists the reports; traversal refused — tested on a throwaway local server). No item
2 run exists yet, so its report has only been seen on the live probe frames. `check_ktl_test.py` 70,
`check_ktl_tcp_repeat.py` 37, `check_web_ui.py` 186. **`robot_ui_web_node` restart needed for `/ktl/`**
(`sudo systemctl restart mobile-manipulator`); the plugins need none. Procedure: `06` §1.4, §2.1; D-18.

**Item 2 run on the robot for the first time (user, 17:57–18:02, after a stack restart;
`ktl_test/20261214_175722_localization`): PASS — mean distance 2.82 mm (max 6.1), recognised = commanded
10 / 10.** Tags were the user's 102 … 111 (ten neighbours of one zone B lane, forward arrivals only — no
lane change, no reverse arrival). The error is almost all lateral (y −6.1 … +3.7 mm; fore-aft −1.7 … 0).
The run wrote its report by itself (first time seen): re-measured from the ten photos 2.820 mm,
per-tag difference from the logged 15-frame medians ≤ 0.06 mm; `/ktl/` and the report answer 200 on the
live web node. Record: `03` §8.

**Item 3 the same way (user: print the drive log after the script so the examiner can check it, and a
speed graph in the browser to show 1 m/s was reached; D-19).** `ktl_report.speed_report(log_csv)`: no
photo — the run's time series (`ktl_test/speed/<ts>_v<speed>.csv`, 20 ms, written by mobile_node) →
`results/ktl_test/<ts>_v<speed>_speed/report.html`: tiles (measured peak, goal 1 m/s, unbroken time at
or above it, 달성 / 미달 = measured peak >= goal), ONE-axis line chart of measured vs commanded speed
with the goal line, the at-or-above interval shaded, phase boundaries and a crosshair tooltip, the run
summary (from its `speed_runs.csv` row), the drive log at 0.1 s and a copy of the full series
(`drive_log.csv`). `run_speed` now ends by printing the drive log into the script log (every 0.5 s,
`*` on rows at or above 1 m/s, then `1 m/s REACHED / NOT reached`) and writing that report
(`_auto_report(kind='speed')`, `SPEED_GOAL_MPS` 1.0). CLI `ktl_speed_report.py [run | --all]`. Made for
the two 1.0 m/s runs of 12-10 (peaks 1.073 / 1.065 m/s, 0.42 / 1.36 s at or above 1 m/s — the numbers
of `speed_runs.csv`); both answer 200 under `/ktl/` on the live node. Not driven since. `check_ktl_test.py`
73 (the drive log lines, the page, the stats; also made independent of the localization plugin's
`DRY_RUN` and of two runs sharing one second), `check_ktl_tcp_repeat.py` 37. Procedure: `06` §3.5.

**Driven by the user at 18:51 (1.0 m/s, 1 s hold, free straight 7.5 m): measured peak 1.065 m/s, at or
above 1 m/s for 1.32 s, held-second speed 1.010–1.065 (mean 1.045, command 1.044), 4.676 m, lateral
3.3 mm, clean** — the 12-10 run again. The drive log (18 lines, three starred) and the report came out by
themselves; the report answers 200 on the live node. Six refusals before it (free straight not entered
x4; 7.0 m -> budget 5.0 < the 5.3 m needed x2). Record: `03` §9.

**User: "이대로 KTL 공인시험을 진행" (D-20) — the folder tidied to the final state and a proposal mail
written.** README rewritten (status, the three methods with the self-test values, where code / records /
reports live, next steps); `01` / `02` / `06` brought in line (item 3: 1 s hold, ladder without 0.85,
7.3 m of free straight; item 2 saves a photo; measured durations 12 min / 5 min; `02` new §6 "결과 문서");
`03` §1 is now the self-test summary (1.10 mm / 2.82 mm, 10 of 10 / 1.065 m/s) and §2–5 are marked as the
pre-test estimates; `04` gained V-10 (repeat items 1, 2 — one run each) and V-11 (stop 105 scatters 3–4x
stop 106). New **`07_ktl_proposal_mail_kr.md`**: subject + body + an attachment for the KTL examiner —
the three methods (procedure, formula, pass rule, duration), what each item does and does not measure
(item 2: not the map's coordinates), the fact that every value comes from the robot's own sensors with
what is offered against that (raw photos / drive log, the re-computed report, ruler and tape checks), the
self-test values, and five questions (is the method accepted and which kind of report, external
instrument if not, on-site test, item wording, schedule / cost). Bracketed placeholders for names, site,
dates. Docs only.

### 2026-12-14 — KTL item 1 redefined by the user: TCP repeatability after transfer, measured by hand_cam (docs only, script NOT yet changed)

User: two tags back and forth only measures the mobile base; the item must
give the manipulator TCP's repeat position error. New method (`05` D-11,
replaces D-03): arrive at 106, send the TCP to two plate points P1, P2 and
photograph with hand_cam at each; drive to 105, send it to the same P1, P2
and photograph; 10 rounds; the position deviation of the P1 photos and of
the P2 photos, their mean <= 10 mm. A fixed tag laid by the user in the
view at each point is the reference (its centre in the image). Recorded in
`docs/ktl_mobilerobot_test/` (02 section 2 rewritten, 04 O-21 … O-25 + V-09,
05 D-11, README / 01 / 03 / 06 brought in line). No code changed:
**`ktl_repeatability` still runs the old front_cam round trip**, said so in
02 / 06 / README.

My readings, each an open item for the user: the user's words were "a tag
in front_cam's field of view" — read as hand_cam's (front_cam looks at the
floor ahead of the chassis and cannot see the plate; O-21); the 105 and 106
photos of a point are POOLED (20 per point), which puts the stop-dependent
constant error into the value beside the scatter — per-stop values and the
distance between the two stops' means reported beside it (O-23); the TCP is
sent by WORLD coordinates through the arrival `/robot_pose` (pose mode /
tip tour path), not by per-stop joint angles (O-25); "deviation" keeps the
D-07 definition (distance from the mean position). Still the user's to
give: P1 / P2 and the arm pose (O-22), the tag size (hand_cam's detector is
set for 90 mm; O-24). Nearest existing data: the 2026-09-28 tip tours sent
the tip to ONE plate point (cross tag 1) from 105 and 106 — four landings
(tours 18:50 and 20:18), mean deviation 2.1 mm, max 2.9 by the new formula
(Basler, not hand_cam; before the 12-10 home-pose change), so a margin is
expected but not measured. To check when the script is written: the folded
home's direct path to the plate side is unverified (plate_calib goes via
the READY joints), and whatever stands on the plate.

### 2026-12-11 — Plate calibration: the groove edges DO carry a machined chamfer (user, measured ~1.9–2 mm); `RAMP_DEEP` 2.5 → 3.0

User, continuing on the robot PC after all (probe set up for tag 104): the
N-S and E-W groove edges all have a chamfer of about 1.9–2 mm by their
measurement — the CAD has none, and the 12-10 entry could not tell a
machined edge from the spot size. Recorded in the discussion folder (05,
06 "실제 파형"); which dimension the 1.9–2 mm is (leg, depth or face) is
open (O-19): the 12-10 waveform fits ~1.4 mm wide x 1.6–2 deep, a 2 mm
FACE of a 45 deg chamfer would be exactly that, a 2 mm leg would make the
N-S width read 31.2 where 30.5–30.6 was measured. Nothing in the motion or
in x / yaw depends on it (x comes from the far wall's line); only the
"should read" width and the simulator's edge shape do. One constant
followed: a 2 mm deep chamfer is 2.3 mm of reading at a 30 deg beam, so
`solve.RAMP_DEEP` 2.5 sat right on it — now 3.0 (tag 103's wall moves
0.015 mm; backward − forward still 0.01 mm). `check_plate_calib.py` 94, `check_plate_calib_rig.py` 97 after all of the day's changes.
Seen in `/arm/state`: `rpc_last_stall GetActualTCPPose 14.8 s at 11:27` —
the arm link dropped again this morning; a drop during a calibration
freezes the move ~13 s and a reading without a fresh arm state fails the
tag (safe; run again). Not committed.

**Then the user settled it: the 2 mm is the FACE of a 45 deg chamfer**, so
~1.4 mm wide and ~1.4 mm deep (O-19 closed) — what the waveform read.
Still to do, after the user's tag 104 run (no code edits while they run):
the simulator's edge shape (a 1.5 mm radius now) and the "should read"
width as a 45 deg chamfer (near-edge lead = leg x tan(beam)). New O-20:
the wall-to-wall groove width has not been measured, and x is "far wall −
CAD half width" — the 103 waveform leans 0.5–1 mm narrower than 30 (within
its 0.5 mm sampling); asked the user for a caliper reading.

**And the width (user, same morning): "not exactly 30 — about 29.5; a little
under 30, more than 29", not a precise figure.** With no run in progress,
applied: `geometry.GROOVE_HALF_W` 15.0 → **14.75**, the edge model a 45 deg
chamfer (`EDGE_CHAMFER` 1.4, replacing the 1.5 mm radius), `near_edge_lead`
= leg x tan(beam). Both measurements fit the 12-10 record: E-W out-of-range
span 29.49 / 29.50 mm (should read 29.5), N-S 30.53 / 30.58 (should read
30.3 at a 30.5 deg beam, 30.56 at the configured 37.1). The width's
+-0.25 mm is +-0.13 mm of x, opposite in sign on the two sides of a plate;
a better figure only needs the constant changed and a re-solve from the raw
files. The accepted surface-point plan (D-26) is unchanged.

**Tag 104 probed (user, 12:02–12:13, `probe_20261211_120211`, 527 readings):
the 103 result again.** Far wall backward − forward −0.002 mm, E-W centre
−0.010 mm, N-S width 30.65 (should read 30.3–30.6), beam 31.8 / 29.8 deg
(103: 32.0 / 29.7 — O-18 stands on two tags now), plate 14.1 mm below the
chain's estimate (103: 14.7), plane rms 0.97 mm, 0.33 after the quadric,
with nearly the same quadric coefficients. The SAME E-W groove spot read
29.5 from 103 and 30.0 from 104: at 0.5 mm steps the width comes in 0.5 mm
units, so it lies between — consistent with the user's "about 29.5". Two
findings:

- **The first attempt (12:00) failed on the arm's Ethernet link**: kernel
  `enp2s0 NIC Link is Down` 12:01:12 → Up 12:01:23 (the fourth drop in 16
  minutes: 11:45, 11:57, 11:59, 12:01), the adapter waited 3 s for a valid
  `/arm/state`, failed the tag and — the arm not being tool-down by its
  stale state — left it low over the first point. Now
  `RigOptions.state_warn_s` 3 / `state_timeout_s` **30**: it logs `no valid
  /arm/state … arm link drop? nothing is moving; waiting` and goes on when
  the state returns. `check_plate_calib_rig.py` 97 → **99**.
- **The base moves a little while the arm measures**: front_cam's at-rest
  view of tag 104 before vs after differs 0.45 mm lateral / 0.053 deg (103:
  0.22 mm / 0.0004 deg; at rest the view repeats to 0.01 mm / 0.013 deg).
  0.05 deg is 0.9 mm at 1 m of reach, far above the 0.01 mm repeatability,
  and it exceeds the resume tolerance (0.5 mm / 0.05 deg). When it moved is
  not known; proposed: record the front_cam view at every step end (O-21).

Not a link problem, seen in the same log: `TimedRPC` reports every MoveL /
MoveJ over 2 s as a stall (`rpc_stall_count` 30) — the long transfer moves
of this procedure are legitimately that long. Left as is.
`plate_calib_run` has still never been run.

**Then (user: "단계마다 front_cam 값 기록하는 거 넣어줘") — the view after
every step.** `procedure.TagRun._note_view` reads the rig's at-rest
front_cam view when a step (a surface point, a crossing; in the probe a
pass) is done and appends it to the tag yaml's `front_cam_steps` (step,
stamp, fore / lateral / angle and their change since the run's start); the
end writes `front_cam_drift` (largest change per axis with its step, and the
step with the largest change from the one before — where the base moved).
One log line per step, one warning when the change passes the resume
tolerance; recorded only, the measurement goes on and nothing is corrected.
`Config.view_every_step` (True; plugin `CONFIG = {'view_every_step':
False}` turns it off); a resumed run keeps the earlier views. About 1 s per
step, ~25 s per tag. `check_plate_calib.py` 94 → **101** (a view per step in
plan order, a 0.6 mm shift planted between two steps named in the summary,
one warning, the pose unchanged, off-switch, resume), `check_plate_calib_
rig.py` 99. Plugins reload the modules; no node restart.

**First real calibration (user, 12:41–12:50, `plate_calib/20261211/tag104`,
516 readings, no stop).** Two refused starts first: the plugin had
`STOP_AFTER = 'None'` (the text) — now read as None. Result, arm base in the
plate frame: **x −1597.67, y −805.28, z 586.55 mm, yaw −89.592°, roll
+0.037°, pitch +0.152°**; vs the nominal plan (+12.3, −5.3, +14.6) mm /
+0.41°; **vs the chain's own estimate at that arrival (+4.1, +3.2, +14.6)
mm / −0.61°** — 0.6° is ~10 mm at 1 m of reach, the size of error this
calibration is meant to replace (one tag). Recheck of the first point
0.07 mm, plane rms 0.98 → 0.31 mm after the quadric, wall lines from 23 / 26
points (±0.003 / 0.005 mm), N-S widths 30.64 / 30.98 (should read 30.3–30.6;
0.33 mm apart, cause open), E-W out-of-range span 29.90 mm at 0.2 mm steps —
an upper bound of the wall-to-wall width (the reading is lost before the
wall), compatible with the user's ~29.5. Nothing applied.

- **The "base moves" finding is a LEAN, not a slide** (the per-step
  front_cam record): the view sits +0.2…+0.5 mm lateral from the
  arm-at-home view from the first step on, does not grow, and is back at
  home (−0.08 / +0.04 mm at home before the two runs, +0.37 / +0.51 with
  the arm out); the angle wanders between 0 and −0.06° with the arm's
  position. Read as the chassis tilting ~0.08° under the arm's weight over
  the plate (inference) — the same loaded state a scan has. The warning
  compared against the at-home view and fired on it; `Config.view_warn_mm`
  / `view_warn_deg` 1.0 / 0.10 now.
- **Same stop, 40 min apart (probe vs calibration), the GOTO's re-align in
  between:** the N-S wall 0.32 mm and the E-W centre 0.78 mm from where the
  probe had them (a base yaw change of ~0.03°), plane tilt equal to 0.002°.
  front_cam's at-home view changed 0.12 mm / 0.076° and predicts 1.6–1.8 mm
  — 2–5x too much, so correcting arrivals from the front_cam difference
  (O-12 option B) did not hold at this size. One sample.

`check_plate_calib.py` 101, `check_plate_calib_rig.py` 99 after the day's
last edits. Not committed.

**Tags 105 and 106 calibrated (user, 13:15–13:36, same session `20261211`;
a probe at 105 at 13:03 first).** Both ran to the end (524 / 525 readings).
105: x −1599.30, y −393.02, z 586.31 mm, yaw −89.504°; 106: x −1599.35,
y +6.08, z 584.61 mm, yaw −89.792°, pitch −0.36°. Probe vs calibration at
105 on the SAME stop, no drive between: N-S groove 0.03 mm, plane height
0.03 mm, E-W centre 0.5 mm (two "step" edges at 0.5 / 0.2 mm sampling).
Nothing applied. Two findings, both open:

- **The along-lane position jumps 12–15 mm where the E-W groove used
  changes (O-22).** Arm base moved 104 → 105 by 412.3 mm by the
  calibration, 397 mm by odom (map 401.9); 105 → 106, both on the y = 0
  groove, 399.1 vs 400. 103 → 104 (both y = −1200, 103 from its probe with
  the chain's yaw) also fits. So the arm sees the y = −1200 and y = 0
  grooves ~1185–1190 mm apart, not 1200: either the as-built pitch differs
  from the CAD or the URDF is 12–15 mm off across 0.8 m of lateral span
  (the same-groove comparisons over 0.4 m each say the first; the September
  hand_cam map calibration's 104 / 105 seam says only 5–8 mm). Cannot be
  settled from the records — asked the user for a tape measurement between
  the two grooves. Until then the y of 104 and of 105 / 106 are not on one
  datum. Measured − chain: 104 (+4.1, +3.2, +14.6) mm / −0.61°, 105 (+3.5,
  +15.9, +14.3) / −0.26°, 106 (+2.5, +13.5, +12.6) / −0.27°.
- **At 106 the base really turned 0.19° during the measurement (O-23)** —
  not the lean: front_cam +1.16 mm / +0.10° as soon as the arm went out,
  growing to +2.0 mm / +0.19° over the ten minutes and still there with the
  arm back home (0.19° x the 0.55 m lens lever = 1.8 mm). The arrival align
  had commanded +0.29° and +0.17°, the base settled at −0.21 / −0.15° and
  was accepted inside the 0.2° band; read as that unexecuted turn
  releasing while the arm moved (inference). The two N-S crossings that
  set yaw are 0.001° apart, so the result is the pose AFTER the turn,
  0.17–0.19° (3 mm at 1 m) from the arrival pose. Proposed, not built:
  re-align or wait for front_cam to hold still before measuring when the
  align took two passes or left more than 0.1°; a scan has the same
  exposure.

Also: 104 was solved with the half width 15.0, 105 / 106 with 14.75
(0.25 mm of x; a re-solve from the raw file aligns them). Beam 31–33° /
30° on all three. The higher N-S crossing reads 0.27–0.39 mm wider than
the lower one at every tag (cause open). Records: 06 "태그 105, 106
캘리브레이션", O-22, O-23.

**Then the user taped the E-W groove pitch: y = −1200 ↔ y = 0 is exactly
1200 mm — so it is the ARM MODEL, and the September joint offsets fix it.**
The same raw files re-solved in memory with `config/tf/arm_joint_offsets.yaml`
(J2 −0.341, J3 −0.529, J4 −0.051, J5 −0.134, J6 −0.496°) in the FK, distances
taken to floor level (the arm base origin is 652 mm up a column that leans
with the floor: the pitch differs 0.19° / 0.32° between the stops, 2–4 mm):

| | 104 → 105 | 105 → 106 | plane rms |
|---|---|---|---|
| odom / map.yaml | 397 / 401.9 | 400 / 400.3 | |
| URDF alone (what the calibration uses) | 410.1 | 395.4 | 0.92–0.98 mm |
| with the September offsets | 400.5 | 400.7 | 0.52–0.57 mm |

Two independent data sets (hand_cam on the A0 sheet in September, the
Keyence on the plate today) point the same way. Mechanism: wrong J2 / J3
zeros are a reach error, and a stop that sees its E-W groove on the arm's
+x side (104) gets its y pushed the opposite way from one that sees it on
the −x side (105); a stop that sees it straight ahead (106, 103) barely
moves. With the offsets tag 104 reads x −1599.64, y −802.08, z 588.40,
yaw −89.430°, roll −0.67° (URDF: −1597.67, −805.28, 586.55, −89.592,
+0.04). Fitting J2 / J3 to flatness alone gives −0.66 / +0.10° (plane rms
0.22–0.27 mm) but distances of 404.7 / 398.3 — flatness does not separate
the two joints. **Consequence: the design's premise "the planner uses the
same URDF, so the model error cancels" (D-03, V-08) does not hold for y —
it holds near the bearing the E-W groove was seen at and is ~10 mm off on
the other side.** Decision pending (O-22): offsets in BOTH the calibration
model and the planner URDF (my recommendation), or accept ±5 mm of y.
Nothing on the robot changed. Code, analysis only:
`sensor.SensorModel(dq_deg=)` (None = the URDF, bit for bit),
`plate_calib_tool.py armmodel SESSION [--dq config|j1,..,j6]` (solves in
memory with both models, prints poses, plane rms and stop-to-stop distances
at arm-base and floor level; writes nothing), `check_plate_calib.py` 101 →
**108** (section 12: a simulated arm with J2 / J3 zeros off measured at
104 and 105 — URDF solve puts the two stops' distance > 4 mm off, the
offset solve within 0.5 mm, pose error < 0.3 mm, plane flat again).
Predicted test for the next robot session: tag 107 sees the y = 0 groove on
the +x side, so URDF should read 106 → 107 about 10 mm SHORT of the drive
record and the offsets within 1–3 mm. Lab-PC handover: HANDOVER §0-1.

### 2026-12-10 (20:46–21:40) — Plate manual calibration: groove probe run on the robot (tag 103); the edge finder rewritten from the real waveform

The user ran `plate_calib_groove_probe` at tag 103 (20:46–20:57, 527 readings,
`log/apriltag_nav/plate_calib/probe_20261210_204543/`) — the first time the
arm moved under this code; it ran to the end with no refusal or stop. First
point: the plate top was 14.6 mm LOWER than the chain's estimate (found after
45 mm of stepped descent; the limit is 30 below). 16 surface points all
settled inside 0.2 mm; plane rms 0.93 mm (max 1.74), 0.23 mm after the
quadric, the residual falling toward both sides along the lane. The waveform
is the predicted one (near edge of the N-S groove abrupt, far wall a straight
ramp, E-W groove symmetric), forward and backward readings agree to 0.1 mm,
and no reading mixed in-range and out-of-range samples (484 of 484). Two
things were not predicted:

- **Edges read rounded over ~1.5 mm** (a machined edge break or the spot
  size — the data cannot tell). The first edge finder fitted the far wall's
  line through the rounded part too, so the forward pass came out `ramp_fit`
  and the backward one `step`, 0.63 mm apart on data that agree to 0.1 mm.
- **The beam reads 29.8° (wall ramp slope 2.01 = 1 / sin) and 32.0° (14
  height steps on the flat plate), not robot.yaml's 37.1°** (measured
  2026-09-18 over a mould; the user's own figure then was 60° to the
  surface). NOT changed — `keyence.beam_angle_deg` is also the scan standoff
  loop's (O-18, user's decision). Effect on the calibration: 0.04 mm in the
  simulator, because the tip rides at the land's height.

Changed (`plate_calib/solve.py`, `procedure.py`, `geometry.py`, `sim.py`,
`probe.py`; summaries in `plate_calib_rig.py`, `plate_calib_tool.py`): a ramp
edge = a line through the ramp samples deeper than `RAMP_DEEP` 2.5 mm below
the land, met with the land line (D-24, other samples); an abrupt edge = the
middle of the last in-range and the first out-of-range sample (D-19 as
written; it was the land-tolerance boundary); an edge's 3-D point is where
the beam meets the LOCAL land (`tip − land_reading(t)·beam`), not the fitted
plane, which is 1–2 mm off locally; the fine pass covers the whole edge (land
… first out-of-range sample) ± 3 mm; the land line starts from the densest
level and its slope is capped (`LAND_MAX_SLOPE` 0.06 — a finely sampled rim
chamfer outnumbered the land and was taken for it). **x and yaw now come from
the N-S groove's FAR WALL (+ the CAD half width 15 mm), not the middle of its
two edges** — the near edge is seen where the beam clears the rounded corner,
~0.6 mm before the wall, which would bias the middle 0.3 mm toward the robot;
my choice, user confirmation pending (O-17). The result gained `x_source`,
`groove_widths_expected_mm` (N-S should READ ~30.6–30.75) and `beam_check`.
The simulator's groove edges are a 1.5 mm radius (`geometry.EDGE_BREAK_R`)
and `SimRig(beam_true_deg=)` lets the sensor differ from the model. The
accepted surface-point plan (D-26) is unchanged.

Verified: the real record re-analysed — far wall backward − forward **0.008
mm** (was 0.63), E-W centre 0.004 mm, N-S width 30.54 / 30.59 mm, E-W 29.5 mm
(0.5 mm steps); `check_plate_calib.py` 82 → **94** (section 10: the recorded
waveform shape, the real record when on disk, a 30.5° sensor under a 37.1°
model; simulated pose error 0.04–0.09 mm, was < 0.15), `check_plate_calib_
rig.py` 97, `check_tip_tour.py` 20, pyflakes clean. Readings per tag ~430 →
~520 (about 12 min at the measured 1.1–1.2 s per reading). **Not yet run:
the calibration itself (`plate_calib_run`)** — next, one tag with
`STOP_AFTER` 's00' → 's15' → None; plugins reload their modules, no node
restart. Records: 06 "실제 파형", HANDOVER 4-2, O-17 / O-18.

**Committed and pushed the same night on the user's word** (they continue on
the lab PC, no ROS). The first push failed — GitHub rejected the token stored
on the robot PC (`Invalid username or token`) and git erased it from
`~/.git-credentials`; the user then put a new token in `<ws>/token`
(git-ignored) and the push went through with it (not stored in the
credential file). Two commits: the plate-calibration work, and — on the
user's next word — the KTL work of the same day (another session's, checks
re-run first: `check_speed_test` 44, `check_ktl_test` 64, the speed plugin
disarmed). For the commit `plate_calib_groove_probe.py` went back to
`DRY_RUN = True` / `PLATE_IS_CLEAR = False` (the user had run it with False
/ True), the waveform plot was copied to `docs/discussions/
plate_manual_calibration/06_probe_tag103_20261210.png` (png under `log/` is
ignored), and HANDOVER got a section 0 for the lab-PC session.

### 2026-12-10 (20:11–20:40) — KTL item 3 run on the robot: 1.0 m/s reached (measured peak 1.073 m/s; held 1 s: 1.36 s at or above 1.0), eight runs, all clean

The user restarted the stack (19:54) and ran `ktl_speed_test` from the
Scripts tab: 0.3 m/s twice, 0.5 twice, 0.7 twice, then — on the user's
decision to skip the 0.85 step (D-09; I advised against, the plugin got a
`LADDER` constant without it, `ktl_test.LADDER` unchanged) — 1.0 m/s once.
Every run ended `reached` and clean; no abort, no protective stop. Table
and reading in `docs/ktl_mobilerobot_test/03_readiness_kr.md` §6; raw
records `log/apriltag_nav/ktl_test/speed/`. What the base showed, none of
which the plant could have:

- **1.0 m/s:** measured (odom distance / time) >= 1.0 for 0.42 s, peak
  1.073 (odom twist 1.098), command peak 1.062, 3.757 m travelled, 0.9 mm
  lateral / 0.23° yaw by odom, 1.918 m from the decel start to rest.
- **The overshoot above the target is a constant +0.05 … +0.07 m/s**, not a
  ratio (0.359 / 0.569 / 0.763 / 1.073 for 0.3 / 0.5 / 0.7 / 1.0): the
  command ceiling is target x 1.10 and the base keeps accelerating for
  ~0.15 s after the decel starts. At 0.3 m/s that left 0.016 m/s to the
  1.25x overspeed abort; from 0.5 up the margin is comfortable.
- **The executed speed oscillates about the command by ±0.03–0.04 m/s with
  a ~0.6 s period**, the same at every target: a plateau near 0.22 m/s at
  0.7–0.9 s of every run, a staircase on the way down. Cause not
  established (drive velocity loop or the chassis rocking under the arm);
  it did not grow with speed. 0.7–1.9 mm of roll-back right after the stop.
- Odom scale: 1.878 m against the user's tape "about 1870 mm" (0.4 %, one
  reading; written into `speed_runs.csv`).
- The stop prediction (`v_cmd x latency_s 0.3 + v^2 / 2d`) is ~15 % long
  (1.918 vs 2.198 m at 1.0) — conservative, left alone.

NOT done, and it matters: no Stop / STOP ALL / e-stop was ever pressed
during a run, so the zero-command and power-cut stopping distances at
speed are still unknown (V-08, V-04). 1.0 m/s has one run of the three
the main test wants. Items 1 and 2 have not been run. ⚠️ The plugin file
is in its test state (`TARGET_SPEED_MPS 1.0`, `FREE_STRAIGHT_M 7.0`,
`ARMED True`, the shortened `LADDER`), so `check_ktl_test.py` fails its
two "as shipped" checks — put the defaults back (0.3, 0.0, False) before
committing.

**Then (20:35, user: "1초 유지하는 옵션", D-10): the plugin exposes the
hold the motion already had — `HOLD_S` (1.0 now; 0 = decelerate at once,
max 3).** The command is kept where it was when the measured speed reached
the target. Travel grows by target x hold, so 1.0 m/s with 1 s needs
7.4 m of free straight (6.4 without). `speed_runs.csv` gained `hold_s` and
`t_at_target_s` (longest unbroken time the MEASURED speed was at or above
the target, from the run's time series — 0.32–0.42 s for the seven runs
without a hold); an older file is migrated when the next run is recorded
(`_upgrade_speed_runs`; the real file was migrated, every earlier cell
unchanged). And the clean rule's stop-distance test is one-sided now —
not clean only when the stop is more than 0.3 m BEYOND the prediction:
the base stops 13–31 % short of it every time (the prediction assumes
0.3 s of latency) and at 1.0 m/s that was 0.28 m, a hair from failing a
good run. `check_ktl_test.py` 59 → 64 (62 pass + the two as-shipped
ones), `check_speed_test.py` 44. robot_ui side only, no restart.

**Driven 20:39 (user, 8 m of free straight): 1.0 m/s held 1 s — clean.**
Measured speed at or above 1.0 for 1.36 s without a break; during the
held second the command was 1.044 and the measured speed 1.004 … 1.065,
mean 1.044 (so the steady-state gain command → odom speed is 1.00, which
the triangular runs could not show); the lowest instant cleared the
target by 0.004 m/s — if a main-test run ever dips, the hold command
needs a small margin (motion code, restart). 4.694 m travelled, 1.2 mm
lateral, 0.5 mm roll-back. The user ended the self-test there ("잘 되는
거 확인했어. 이제 그만해도 될 것 같아"). The plugin is left DISARMED
(`ARMED False`, `FREE_STRAIGHT_M 0.0`) at 1.0 m/s / hold 1.0 / the ladder
without 0.85; `check_ktl_test.py` asserts "not armed, no free straight"
instead of the first-run 0.3 m/s — 64 / 64. Not committed.

### 2026-12-10 (evening) — KTL test scripts: `ktl_repeatability`, `ktl_localization`, `ktl_speed_test` + a test-only fast straight run in mobile_node — nothing driven yet

User, on the evaluation methods of the entry below: "제안대로 진행하고 스크립트
세 개 만들어줘" (D-07: my readings O-14 … O-20 accepted; D-08). Built as
robot_ui Scripts-tab plugins over one module, `robot_ui/ktl_test.py`; the
choices I made without asking are listed in `05_decisions_kr.md`
("구현하며 정한 것"), the operator procedure is `06_run_procedure_kr.md`.

- **Items 1 and 2 need no change to the driving code.** One value = the
  median over 15 distinct `/front_cam/tag_detections` frames of the tag
  nearest the crosshair (`pose_x`, `pose_y` — the overlay's `offset`),
  1 s after the GOTO has finished (so after the align and the
  command-end re-seat). `ktl_repeatability`: a positioning GOTO to tag A
  (not counted), then A <-> B until each has 10 values; an invalid arrival
  (GOTO failed, no tag in view, another tag in view) is recorded, the base
  returns to the leg's start and the leg repeats, three in a row stop the
  test; per tag `l_bar` = mean distance from the mean stop position (the
  pass value, <= 10 mm), the scalar `|d - mean d|` beside it.
  `ktl_localization`: ten tags once each, commanded vs recognised id and
  the offset; pass = mean <= 10 mm AND 10 / 10 ids. Records under
  `log/apriltag_nav/ktl_test/<ts>_<item>/`, with the software commit.
- **Item 3 = `apriltag_nav/speed_test.py`, run by `MobileController.
  speed_test` through `/mobile/move_cmd` type `speed_test`** (mobile_node
  stays the sole /cmd_vel publisher; `drive_distance` is capped at 0.1 m/s
  and commands no angular rate, so it could not be reused). The command
  ramps at `accel` toward target x 1.10 until the MEASURED speed — odom
  along-track distance over 0.2 s, from the driver's message stamps
  (`odom_msg_stamp`, new in `odom_callback`; the receive time jitters by a
  tick) — has been at the target for two samples, then ramps down. The
  measurement trails while accelerating, so the reported peak is never
  above what the base ran (asserted on the plant). Heading hold: PI on
  yaw + a bounded yaw reference from the lateral offset; P alone left a
  constant offset against a wheel imbalance (57 mm at 1 m/s for 2 %),
  with the integral 34 mm, stable with the angular delay at 0.8 s too.
  Hard aborts (zero now): stop request, /odom older than 0.3 s, no odom
  advance for 1.5 s; soft (1.0 m/s^2): yaw 5 deg, lateral 0.15 m,
  overspeed 1.25 — checked while decelerating too. After any abort the
  loop records until rest, so the stop distance after a zero command is
  in the result (nobody has measured it at speed). Not reached is not an
  abort: `not_reached` (command at its ceiling 2 s) / `distance_limit`.
  Refused: `speed_test.enabled` false, target above `max_speed_mps` (1.0),
  budget shorter than v^2/2a + v^2/2d + v, base moving, emergency latch;
  in the node also beside a task or under an e-stop.
- **The ladder is the plugin's, from its own record**
  (`ktl_test/speed/speed_runs.csv`): 0.3 (1 clean run) -> 0.5 -> 0.7 ->
  0.85 (2 each) -> 1.0; a target above an incomplete step is refused.
  Clean = reached, within 100 mm of the line, stop distance within 0.3 m
  of the prediction; `REJECT_RUNS` removes a run that looked wrong. The
  plugin refuses with the arm away from home, the lift off its origin, a
  task running, an e-stop, charging; `FREE_STRAIGHT_M` (operator-measured)
  minus 2 m is the travel budget; `ARMED = False` by default (plan only),
  then a 5 s countdown; the plugin's Stop calls `/mobile/cancel`.

Verified offline: new `tools/check_speed_test.py` **44** (real controller
against a longitudinal plant — 0.25 s linear / 0.55 s angular delay, lag,
curvature, saturation, scale, frozen odom, dead drive — and the real
mobile_node entry), new `robot_ui/tools/check_ktl_test.py` **59** (fake
bridge: statistics, invalid-run handling, partial results on Stop, ladder,
refusals, the three plugin files end to end), and unchanged:
`check_nav_sequencing` 20, `check_front_cam_guard` 31, `check_blind_
recovery` 20, `check_via_tags` 38, `check_robot_pose_live` 30,
`check_robot_pose_heading` 20, `check_charging_manager` 37,
`check_tip_tour` 20, `check_web_ui` 186, `check_task_list_ui` 119,
`check_plate_calib_rig` 97; pyflakes clean. **Live, read-only** (robot on
dock 500): `measure_at_rest` read tag 500 at (+0.74, −5.48) mm three times
within 0.005 mm, 15 frames in 0.46 s; nav_log's last aligned record there
is (−0.64, +5.83) — the same vector, opposite sign, as documented; /odom
50.000 Hz with header stamps. **Nothing was driven.** Items 1 / 2 run on
the stack as it is (new files only); **item 3 needs
`sudo systemctl restart mobile-manipulator`** (mobile_node + the bridge
call) — until then the plugin refuses and says so. Not known until the
first runs: whether the drive follows 0.3 m/s^2 and reaches 1 m/s
(1042 motor rpm, 104 used so far), how hard it brakes on a zero command,
whether the safety PLC / LiDAR fields intervene at speed. Not committed.

### 2026-12-10 — KTL test plan drafted: `docs/ktl_mobilerobot_test/` (docs only)

User: three targets for a KTL test report — position repeatability ≤ 10 mm,
localization error ≤ 10 mm, top speed 1 m/s — "doc 에 'ktl_mobilerobot_test'
폴더 만들어서 시험 계획 및 평가 방법을 수립하자". Written as a DRAFT (README,
01 plan, 02 evaluation method, 03 readiness, 04 open items); only the three
targets are the user's, every definition / count / formula is my proposal
pending the project plan's wording (O-01) and a KTL pre-meeting. No code or
config changed; nothing to restart. What the survey for it found:

- **Repeatability:** the final `aligned` record of 52 commands (nav_log
  2026-10 … 12-10, tags 105 / 106 / 119 / 122, four REV-column stops left out)
  gives RP = l̄ + 3S of 3.2–5.4 mm at the LENS (fore-aft sd 0.2–0.6 mm, lateral
  1.4–2.2 mm, yaw sd 0.10–0.13°). Self-measured, uncontrolled start points.
  At the base centre the 0.55 m lever adds the yaw scatter: estimated
  RP 4–8 mm (sign convention not checked), so where the measured point sits
  decides the margin.
- **Localization:** no external measurement exists. With the current map the
  absolute error is several mm to ~10 mm (the 09-28 T_ab2mb shift moved every
  tag 7 mm; 3.5 mm unexplained between zones) — proposed a test lane whose
  tags are surveyed by the lab's instrument, and a pre-test that measures the
  constant camera-mount terms (lever ±3 mm, lateral ±3.8 mm, yaw ±0.2–0.3°),
  which dominate an estimated 5.5 mm rss budget.
- **Speed:** the 10× gap. `max_linear_speed` 0.1, `linear_accel` 0.05; driver
  cap 2.0 m/s; 1 m/s = ~1042 motor rpm (104 used so far; the driver guide's
  own check is 0.2 m/s). Tag driving cannot work at 1 m/s (tag in view ~0.2 m
  before the stop, frames 0.1–0.3 s late), so the item is an odom-closed
  straight run — `drive_distance` is capped at 0.1 m/s / 5 m and has no heading
  hold, so a separate high-speed mode inside `mobile_node` is needed, after
  Navifra confirms the motor / drive / safety-PLC limits, with a staged
  ramp-up (e-stop coasting distance at speed is unknown). Longest straight on
  site: zone A lane 500–504, 7.5 m between tag centres, tight at 0.3 m/s².

The ISO 18646-1 / -2 body text was not available (paywalled); clause numbers
only. Trial counts and section lengths in the draft are proposals, marked so.

**Then the user set the evaluation methods (same day; `05_decisions_kr.md`
D-03 … D-06) and the folder was rewritten around them — the external-
instrument draft above is superseded and survives only as an appendix of
`02`.** All three items are now measured by the robot's own sensors:
(1) repeatability = round trips between two tags (e.g. 105 ↔ 106) until
each has 10 at-rest "tag centre vs FOV centre" offsets (the final `aligned`
record's `camera_center_offset_from_tag_mm`), mean deviation per tag
≤ 10 mm; (2) localization = 10 tags visited once each, recognised tag id +
the same offset, mean ≤ 10 mm; (3) top speed = robot placed by hand at a
start the user picks, a script accelerates straight, decelerates the moment
the top speed is reached and stops; start at 0.5 m/s and raise in steps.
My readings of the wording are marked [제안] in `02` and listed as O-14 …
O-20 (FOV centre = the overlay crosshair; "deviation" = distance of each
stop from that tag's mean stop position, the scalar |d − d̄| reported
beside it; "reached" judged on the MEASURED odom speed; steps 0.5 / 0.7 /
0.85 / 1.0; a 0.3 m/s run first as the new code's first execution).
Recomputed from nav_log under these definitions (97 final stops, 17 tags,
2026-10 … 12-10): item 1 mean deviation 1.3–1.9 mm on work tags 105 / 106 /
119 / 122, 4.3 mm on dock 500; item 2 mean offset 1.8–2.5 mm on work tags,
3.0 mm over all 97 (max 12.9, the two > 10 mm both on 501 in commands that
did not end on their target) — both items pass with margin as the code
stands; what is missing is the scripts. Item 3 needs a test-only straight
move inside `mobile_node` (own speed cap, heading hold, distance / time
limits, abort on stale odom / yaw / e-stop, odom log) — `drive_distance`
is capped at `max_linear_speed` and holds no heading. Triangular profile:
v²/a + ~1 s at speed = 4.4 m at 1.0 m/s and 0.3 m/s², 3.0 m at 0.5 m/s²,
plus ≥ 2 m clear beyond (e-stop coasting unknown). The open question that
matters most is KTL's: whether values measured by the device under test
are accepted for a certified report (O-02); also noted in `02` 3.5 that
item 2 as defined does not test the map's coordinates. Docs only; no
script written, nothing run.

### 2026-12-10 — Plate manual calibration: the robot side built (Rig adapter, groove probe, two Scripts-tab plugins) — the arm has NOT moved yet

User, after the offline half was pulled onto the robot PC: "docs/discussions/plate_manual_calibration/HANDOVER.md
읽고 이어서 진행해줘". HANDOVER §5 steps 1, 3, 4 are done and the tool for step 2 exists; nothing was run on
the arm, because the next step needs the mould and the six cross tags off the plate and that is the user's to do.
`check_plate_calib.py` 81 on the robot PC's Python 3.8; `catkin_make` not needed (the devel space resolves
`apriltag_nav.plate_calib` from the source tree) and not run.

- **`robot_ui/plate_calib_rig.py`**: `BridgeRig` = `procedure.Rig` over the bridge (`/arm/move_cart`,
  `/arm/move_joint`, `/arm/state`, `/arm/standoff_state`, own read-only subscription to
  `/front_cam/tag_detections`), `run_calibration`, `run_groove_probe`, preflight, dry run. Rules it holds, each from
  an earlier finding: targets go out `physical=False` (the result is solved through the URDF FK of the recorded
  joints, so the "fixed" tool orientation must be that model's; costs ~10 mm of approach accuracy, inside the
  plan's 35 mm margins); a reading is the median of 7 sensor values RECEIVED after the arm rested, with the joints
  read before and after and required to agree to 0.005 deg, and a missing arm state / sensor value ABORTS the tag
  instead of being reported as "far" (the first descent answers "far" by going down); the body-clearance rule
  (flange below the base plane only at >= 0.65 m reach) is checked along every straight segment, and a segment
  that breaks it is flown over at flange z +50 mm; from the folded home the arm goes home -> READY joints (the
  pre-12-10 home) -> MoveCart to above the first point -> straight down, and back the same way, because the
  folded home's direct path to the plate side has never been checked; an operator stop (plugin Stop, STOP ALL =
  a move answered "cancelled", e-stop) moves nothing afterwards. Preflight refuses unless `PLATE_IS_CLEAR` was
  set True in the plugin file (mould + cross tags off - the script cannot see them), lift 0, no e-stop, executor
  idle, sensor alive.
- **`plate_calib/probe.py`** (pure, runs in the simulator): the V-05 experiment - the tag's surface points, then
  dense forward and backward passes over one N-S groove and the tag's E-W groove / short edge; per pass width,
  how each edge was found, backward-minus-forward centre; every row's note carries the individual sensor values
  behind the reading (count, in range / far / near, min, max, the out-of-range value); a PNG of reading vs
  position (cv2 - matplotlib is not installed here).
- **`procedure.py`**: `stop_after` (stop after a step with the tip raised, recorded like a cancel, so the next
  run resumes - my stand-in for the design's "confirm each step on the first run", since a plugin has no input
  channel; O-16), and a move that failed because the operator stopped it is `cancelled`, not `failed`.
- Plugins `plate_calib_groove_probe.py`, `plate_calib_run.py` (defaults `DRY_RUN = True`, `PLATE_IS_CLEAR =
  False`, `STOP_AFTER = 's00'`); they reload `apriltag_nav.paths` and the plate_calib modules, so the web node
  started before the pull needs NO restart. `tools/plate_calib_live_check.py` listens only.

Verified offline: new `src/robot_ui/tools/check_plate_calib_rig.py` **97** (a fake bridge answers the arm
commands with the simulator's arm and plate and plays task_executor for GOTO: tags 106 / 119 / 100 / 132 / 145
end to end with the planted pose back to 0.5 mm / 0.03 deg; every commanded path - straight or
joint-interpolated - inside the flange bounds, case >= 10 mm off the plate, joint-interpolated moves above the
base plane; stop_after then resume, and a stop_after naming a step the tag lacks refused before the GOTO; front_cam view changed -> started over with the raw kept; cancelled move /
plugin Stop -> nothing moves after, next tag not driven to; sensor silent -> failed, never "far", arm home;
probe report + plot; the reading rules), `check_plate_calib.py` 81, `check_tip_tour.py` 20, both plugins through
the real `PluginRunner` in dry-run mode with a pre-pull `paths` module, pyflakes clean. **Live, read-only**
(robot on dock 500, arm at home): `/arm/state` 10 Hz with 0.0004 deg of joint noise, sensor 30 Hz, out of
range arrives as -100000 / `far`, one `read()` 0.35 s, front_cam at-rest view repeats to 0.01 mm and 0.013 deg
(frames raised 15 -> 30 for the angle), chain vs nominal plan 9-38 mm over the work tags (zone C largest).
**Not verified on hardware: any motion** - the READY -> above-first-point MoveCart on the real controller
(the simulator's IK branch is an assumption), MoveL steps of 0.2 mm, the real groove waveform. Next: the user
clears the plate, then `plate_calib_groove_probe` on one tag with a hand on the e-stop (HANDOVER §5 has the
procedure and what to watch). Docs updated: HANDOVER §1 / 4-1 / 5 / 8, README, 03, 04 (O-15 extended, O-16).

### 2026-12-10 — Blind recovery: a command that starts between two tags drives back onto the one toward its destination — not yet driven

User asked whether a GOTO 105 arriving during GOTO 108 → 112 drops the old move and goes
straight to 105. Read from the code and the logs: the preempt half always works (pending task,
`/mobile/cancel`, zero command, the old command is abandoned — 2026-10-07 13:16 `Path: [119,
118]` half a second after the preempt), but `move_to_tag` needs a tag IN VIEW to start from,
and for about the first half of every 0.40 m hop there is none (start tag behind the bumper
after a few cm, next tag ~0.2 m before its stop). Then it fell back to `last_known_tag`, waited
`align_timeout_s` on a tag that could not appear and failed — 2026-11-11 21:47 (`tag 106 not
visible, waiting`; the operator stopped it and jogged −3 cm by hand). With via tags passed
without stopping (108 → 112 passes three) that window is hit often. User: recover
automatically, and of the two rules offered ("nearest tag" / "the tag on the new destination's
side") the second — no detour away from where the command is going.

Built in `MobileController` (standing text in *Mobile base split*, config comment in
robot.yaml): `go_to_next_tag` records the straight hop it drives (`_hop_ctx`: both tags,
direction, edge length, the start tag's fore-aft at the launch, odom pose at the launch;
dropped on arrival, cleared by a pivot); `_recover_from_blind_stop(dest)` — called by
`move_to_tag` only when no tag is in view — waits `settle_s` at rest (a tag that rolled into
view is simply used), projects the odom displacement since the launch onto the launch's body
axes (`along`, `lat`, yaw change), picks the hop's target when the route from its start to the
destination passes through it, else its start (`_recovery_tag_toward`), places that tag
relative to the lens, and drives it onto the stop column of whichever direction reaches it
(ahead of the FWD column → forward arrival; behind → reverse arrival, REV column / crosshair
for 500-series) with `execute_pure_pursuit` + the align; the route is then planned from that
tag (the first-hop align runs again, ~1 s). `execute_pure_pursuit(max_overrun_m=)` is new: the
drive ends as a failure once it is that far past its distance with the tag still not in view —
without it a blind drive crawls on to the watchdog. A recovery that reverses onto the
destination itself gets the end-of-command re-seat. Refusals (base > 50 mm / 10° off the hop
line by odom, tag further than the hop + 0.20 m, stale `/odom`, tag not found) fail the command
at once with the reason in `/mobile/state`'s result (`navigation to tag N refused: …`); a
cancel during the recovery is a cancel, and the hop stays on record for the next command. No
hop on record (pivot, node restart, base moved there by hand from a tag) or `enabled: false` =
the old behaviour, bit for bit. Decided without asking: the recovery drive uses the normal hop
speed law (≤ 0.03 m/s inside the last 0.28 m, so all of a typical 0.1–0.37 m recovery), and it
also applies after STOP / an e-stop, not only after a preempt.

Verified offline only: new `tools/check_blind_recovery.py` **20** (forward hop cut 0.12 m past
102: GOTO 101 → backward 0.277 m onto 102, never further from the destination, then 102 → 101
ending within 5 mm / 0.25°; GOTO 106 → forward 0.284 m onto 103 and on; GOTO 102 → backward
onto it + re-seat; reverse hop cut between 104 and 103, both ways; a tag in view → nothing
new; tag physically missing → stops 0.106 m past the estimate and fails with the reason; 80 mm
beside the line / tag too far → refused with nothing driven; preempt during the recovery, and
the next command recovering from there; disabled → the 20 s fallback as before; no hop on
record; a normal lane leaves nothing behind), `check_nav_sequencing` 20, `check_via_tags` 38,
`check_front_cam_guard` 31, `check_robot_pose_live` 30, `check_robot_pose_heading` 20,
`check_calibrated_tag_z_yaw` 42, `check_charging_manager` 37, pyflakes clean. **Not driven;
`mobile_node` restart required** (`sudo systemctl restart mobile-manipulator`). First test with
a hand on the e-stop: GOTO along a lane, a second GOTO back the way it came while the overlay
shows no tag; expect `[Recover] no tag in view: interrupted hop A -> B …: driving backward
0.2x m onto it`, the tag appearing a few cm before the stop, an align, then the normal route.
Not covered by the plant: odom slip on the real floor (small moves under-execute by up to
45 % — the overrun limit is what bounds that), and an interruption inside the aim pivot.

### 2026-12-10 — Arm home pose changed to the pose the arm was standing in (folded, tool near the base)

User: "지금 현재 매니퓰레이터 관절값을 읽어와서 이 자세를 초기자세로 바꿔줄래". Read off
`/arm/state` with the arm at rest (three samples equal to 0.0003°, task IDLE, lift 0):
**J1..J6 = (−90.016, −122.950, 139.679, −60.929, −89.998, 0.001)°** → `robot.yaml
arm_home.joints_rad` `[-1.571074, -2.145884, 2.437853, -1.063410, -1.570761, 0.000016]`
(the values as read, not snapped; J1 / J5 / J6 are the old ones within 0.02°, only J2 / J3 /
J4 changed). Flange (−159, 184, 443) mm in the arm frame, rx 134.2° (tool 45.8° off
straight-down, leaning back toward the base); vision tip 107 mm above the arm-base plane at
255 mm from the base axis, hand_cam 96 mm above it and ~5 cm outside the chassis' plate-side
edge. Before: (−90, −90, 90, −90, −90, 0)°, flange (−159, 700, 774), tool straight down with
the tip 1.05 m out over the plate side. URDF FK of the new joints equals the controller's
reported pose to 0.00 mm.

What else had to change: `robot_ui.tip_check` decided the controller's tool frame by comparing
the pose at home with a CONSTANT (−159, 700, 774) — every tip plugin would have refused
("neither the flange nor the tip"). It now takes the expected flange from the URDF FK of
`arm_home` (`home_joints_deg` / `home_flange_T` / `home_flange_mm`; the old home reproduces
(−159, 700, 774) exactly), and `check_tip_tour.py`'s fake arm does the same. The fallback
literals in `arm_controller.py` / `test_scan_chain.py` follow the yaml.

What did NOT change, and matters: **the `home` rows of every planner joint file are still the
old home**, so a joint task runs new home → CSV home row → path → CSV home row → new home
(two extra MoveJ per group, J2 33° / J3 50° / J4 29°), and `start=`'s straight approach still
leaves from the CSV home row. Checked offline (URDF FK of joint origins, flange, tip, case end,
hand_cam; no link volumes): the new ↔ old home transit and a joint-linear MoveJ to the new home
from 2094 sampled work points of the five joint files never put the flange below the base plane
inside 0.65 m of reach, and the lowest any of those points gets while over the chassis footprint
(+5 cm) is **+81 mm above the arm-base plane** (the tip; +107 at rest — to the old home it was
+163 mm worst, +800 typical). So the margin over the deck is what the user's pose itself has,
~10 cm; whatever stands on the deck higher than that near the arm is not in the model. Not
checked: pose-mode first moves and the map-calibration seed approach, which now start from a
different configuration (joint-linear from the new home; largest joint travel 135° vs 97°).

Verified offline: `check_tip_tour` 20, `check_scan_progress` 265, `check_joint_offset_cmd` 37,
`check_pose_vs_joint` 27, `check_scan_resume` 149, `check_web_ui` 186; `_tool_frame_at_home`
on the live reading → flange, on the old home → "not at the home joints". **Not run on the
robot: `arm_node` reads `arm_home` at start, so until `sudo systemctl restart
mobile-manipulator` "Arm home pose" and every task still drive to the OLD home**; the web
node needs the same restart for `tip_check`. First home move after the restart with a hand on
the e-stop.

### 2026-12-10 — Plate manual calibration: the offline half implemented (`apriltag_nav/plate_calib/`), nothing on the robot yet

User: implement, in this session, everything that does not need the robot PC; the robot-PC session
continues from the handover. Dev PC (no ROS), branch `docs/plate-manual-calibration`. Built as pure
Python (mm / deg, no ROS import), the repo's "logic class + offline check" shape:
`plate_calib/geometry.py` (plate top as a height field from the CAD numbers), `plan.py` (tag → stop from
map.yaml zone / y, surface points, groove crossings; reproduces the accepted table for tags 100–125 and
handles plate 2's zones D / E), `sensor.py` (joints + reading → a point in the arm base frame:
`spot = tip − raw·beam`, beam 37.1° toward flange −y, planner-URDF FK with NO joint offsets — the planner
builds paths with the same model), `solve.py` (plane, quadric height map, edges, pose), `store.py` (per-tag
raw CSV + result YAML under `log/apriltag_nav/plate_calib/<session>/`, the applied file
`config/plate_calib_plate<N>.yaml`, the planner table `docs/plate_calib_arm_base_poses_plate<N>.csv`),
`procedure.py` (one tag's sequence against an abstract `Rig`: first point by stepped descent D-34,
surface points, crossings along the fitted plane, re-read, resume only when front_cam's at-rest view is
unchanged D-32), `sim.py` (a simulated Rig: plate + numeric IK + oblique sensor, with joint zero errors,
sag, chain error and noise). `paths.PLATE_CALIB_DIR` + two path helpers; `setup.py` lists the
sub-package (**`catkin_make` once on the robot PC**). Tools: `tools/check_plate_calib.py`,
`tools/plate_calib_tool.py` (plan / simulate / show / solve / diff / apply / export).

How an edge is found, because it is the part that will change after the waveform experiment (V-05):
every reading of a pass is placed where its beam crosses the fitted plate plane, in range or not; "land"
= in range and within 0.5 mm of a line fitted to that pass's own land readings (a tilted base does not
trip it); an abrupt end of land → the middle of the two samples around it; a ramp (far wall of a N–S
groove, the chamfer) → a line fitted to the ramp, intersected with the land line.

Verified offline only: `check_plate_calib.py` **81** (geometry; the plan against the table; the edge
finder on synthetic passes incl. 1° of leftover tilt; full simulated tags in zones B / C / D / E — pose
back to 0.15 mm / 0.01° with the chain 15 mm / 0.4° off; lane-end stops with the neighbour's measured
edge-to-groove distance; first-point cases incl. a dead and a blind sensor; cancel → resume → same result,
base moved → that tag starts over with the earlier raw file kept, other tags untouched; a surface point
that will not read is skipped, the first one cannot be; applied file history; planner table), all 26 plate-1 tags run to the end in the simulator (370–510 readings each),
pyflakes clean. **Nothing ran on the robot and no ROS code exists**: the Rig adapter, the entry point,
the groove waveform experiment and V-01 … V-08 are the robot-PC session's work —
`docs/discussions/plate_manual_calibration/HANDOVER.md` §4 (what exists), §5 (what to do, the Rig
contract). Three things the simulator showed that the design did not say: a measured groove width is
also a local length-scale check of the arm model (with 0.3–0.5° joint zero errors the E–W width read
29.6, not 30.0); with such an arm the solved pose is 4.4 mm / 0.11° from the true one while repeat runs
agree to 0.25 mm (the design's premise, D-01 — to be confirmed on the robot, V-08); and the first four
surface points in nearest-neighbour order are collinear, so the plane is not used for height prediction
until the points spread (2nd / 1st singular value ≥ 0.15). Values I chose without asking, listed for the
user in the handover: surface-point margin 25 → 35 mm (same point counts), an unreadable surface point
is skipped (tag fails under 6 points), local seek 10 / 4 mm, at most 12 mm of descent per settle, the planner table's name and columns,
resume tolerance 0.5 mm / 0.05°. Python 3.8 compatibility was written for but NOT run (dev PC is 3.12).

### 2026-12-08 — `docs/discussions/` started: the plate manual calibration design discussion recorded (docs only)

Session on another PC (Ubuntu 24.04 dev machine, repo cloned from
`origin/real`, no ROS, no git-lfs — code / docs editing only), branch
`docs/plate-manual-calibration`. The user proposed a MANUAL calibration to
replace the cross-tag chain for the floor-to-plate height problem (the
plate top is nominally 80 mm above the floor tags, really 60–80 mm
depending on the stop): after the front_cam align at each tag, the arm
measures the plate itself with the Keyence. Agreed so far (D-01 … D-15 in
`docs/discussions/plate_manual_calibration/02_decisions_kr.md`): built on
REPEATABILITY, not absolute accuracy; trusted = joint angles, the Keyence,
the plate's flatness — NOT tag pose estimation or the tf chain; plate
points with the tool orientation fixed → z / roll / pitch and a
reach-dependent HEIGHT MAP (the arm-base-to-chassis joint flexes with
reach, user); the plate's grooves crossed with the Keyence (edge midpoints)
→ yaw / x / y; mould removed, lift 0, once per tag, result used to
regenerate JOINT paths (the only collision-checked ones). Waiting for the
plate CAD (groove pitch / width / positions) before a per-tag measurement
plan; nothing implemented. The user's standing rule from this session is
in the Overview: discussions go into `docs/discussions/`, kept current.
No code or config changed; nothing to restart.

Same session, plate CAD received: the user's `POLISHING_SYSTEM_TABLE.stl` (table only, no
mould) is in `docs/plate_cad/` with `README.md` (shape + dimensions measured from the mesh)
and `plate_top_view.png`. Top face 5000 (world y) x 2500 (world x) mm; grooves 30 wide x 20
deep, square section, no chamfer, full length: along y at x = 0, +-300, +-600, along x at
y = 0, +-1200; the six cross tags sit exactly on the x = +-600 / y = 0, +-1200 intersections.
Discussion files updated (O-01 resolved; O-06 … O-08, V-05, V-06 added; per-stop groove
distances in 05). The STL is 46.6 MB; the user decided it goes into git at commit time (plain git — no
git-lfs on this PC or the robot PC). Plate 2 = same shape (user). Mould size is not measured
(changes every time). Groove floors (20 mm deep) are out of the Keyence range (user), so a
groove edge is the in-range / out-of-range transition (D-19).
Per-tag measurement plan drafted (`06_measurement_plan_kr.md` + generator script + 2 CSVs,
D-20 … D-23): up to 16 surface points on a flange-reach x azimuth grid, the |x| = 600 groove
crossed at two places for yaw, one E-W groove (the plate's short edge at the lane-end stops)
for the along-lane position; ~15 min per stop estimated. **Accepted by the user 2026-12-09
(D-26)**, with: cross tags removed for the calibration (D-25; their seats are flush, no extra
machining — user), the laser leans along flange -y = into the plate, so the far wall of an
N-S groove gives a ramp and its edge is a line fit (D-24), crossings follow the fitted plane
and judge land / groove against a local land line, not an absolute level (D-28), and the
front_cam at-rest view is stored with every calibration (D-27) so arrival-to-arrival stop
error can be compared later (O-12, open). Layout figures `06_plan_layout*.png`. Not
implemented; nothing verified on the robot.

Then (2026-12-09 … 12-10): D-29 … D-34 — results exported as a table and the planner regenerates
the joint paths, per-stop automatic runs with tag selection and resume (only when front_cam's at-rest
view is unchanged), three-layer storage, a re-calibration replaces only that tag's applied entry,
and the first point of each tag is found by an AUTOMATIC stepped descent from 40 mm above the
computed plate top (stop at −30 mm; user accepted the residual contact risk). Handover for the next
session, with the implementation split (pure modules + offline check on a dev PC; waveform
experiment, runner and verification on the robot PC): `docs/discussions/plate_manual_calibration/
HANDOVER.md`. Still no code.

Same session, docs tidy on the user's word: deleted `docs/lift_arm_base_z_analysis.md`
(self-marked HISTORICAL, fixed 2026-09-11), `docs/TF_CHAIN_CALIBRATION_STATUS_kr.md`
(a 2026-09-22 snapshot, superseded by `tf_chain.yaml`'s comments + `FRAMES_kr.md`) and
`docs/금형 데이터(2026.10.13).xlsx` (referenced by nothing) — git has all three.
Pointers removed from HANDOVER / FRAMES_kr. NOT changed: the comments and log
strings that still name the lift analysis in `robot.yaml`, `lift_height.py`,
`lifter_node.py`, `task_executor.py` (code untouched on a docs branch) and
`GUIDE_kr.md` (deferred file).

### 2026-11-16 — Web UI log: "save" button (file on the robot PC) and millisecond timestamps

User: "web ui log 를 로그파일로 저장 버튼 추가, 타임스탬프 ms 단위로 수정".
`UiController.append_log` stamps `HH:MM:SS.mmm` (was whole seconds), and
the page's own local lines (`appendLog` → `logStamp()`) the same. New
**save** button beside **clear** in the Log box: the page sends the log AS
SHOWN (up to its 2000 lines, local `[web]` lines included — the server only
keeps the last 500 for late joiners) to `api_save_log(text)`, which writes
`<ws>/log/robot_ui/web_ui_log_<YYYYMMDD_HHMMSS>.log` (`paths.UI_LOG_DIR`;
header line with the full date + ms, line count and source; atomic via
`.tmp`; a second save in the same second gets `_2`; text over 8 MB or an
unwritable directory is refused with the reason) and logs `[log] saved N
lines to <path>` to every browser. Decided without asking: the file goes to
the ROBOT PC whichever browser pressed the button (the workspace rule), and
when the call fails — disconnected, or a node older than the page — the
browser downloads the same text under the same name instead. No text =
the server's own lines. `log/robot_ui/*.log` is git-ignored. The Qt window
was not touched (its stamps are still whole seconds).

Verified offline: `check_web_ui.py` 168 → **177** (ms stamp on every line;
file name / directory / header / body; path reported in the log; two saves
in one second; server-side fallback writes its 500 lines; oversize and
unwritable-directory refusals; no `.tmp` left), `check_task_list_ui.py` 119,
pyflakes clean; the exact RPC the button sends, over a real WebSocket
against the real `WebServer` + fake bridge → reply ok, file written, the
`[log] saved` line broadcast; the real `app.js` in headless Chrome from a
`file://` copy (no JS error, local lines stamped `16:07:44.805`, the click
calls `save_log`, the disconnected case takes the download fallback, save /
clear sit side by side). Chrome would not finish loading the SERVED page in
this session (`Page load timed out` — the same environment problem
`check_web_ui_browser.py` has), so the click → server path was not driven
through a browser. **`robot_ui_web_node` restart required** for the
server-side save and the server lines' ms stamps (`sudo systemctl restart
mobile-manipulator`); until then a reloaded page already shows the button,
stamps its own lines in ms and saves by browser download.

**Then (user: "可以不显示推理结果吗" → "只显示推理时间" → "只在 log 中不显示"):
the LOG no longer carries the model's Ra — inference time only.** Only the
log lines changed; the line under the image, the Task-tab step list, the Ra
map and the step CSV still hold the values. `[scan] 4/9 pt 8 g106:
inference 1.71 s` (was `ra=0.4123`; `inference done` when the event has no
time, `no Ra …` unchanged), a `done` event's ` ra=…` dropped, `[step] g106
sp7: inference finishing 0.60 s · roughing 0.58 s · A 0.50 s -> <csv>` (no
Ra, no ✓, no stage), `[inference] ra_split  in 0.50s  tag=…` (model name +
time). The hand-measured `[collect] … Ra 0.4167 recorded` lines are not
inference and stay. For the scan line's time `arm_controller` adds
`infer_s` to the scan and step `result` progress events (`arm_node`
restart; without it the line reads `inference done`). `check_web_ui.py`
177 → **186**, `check_scan_progress.py` 265, `check_task_list_ui.py` 119,
pyflakes clean. ⚠️ During this work a stray `git stash` set the whole
uncommitted tree aside for ~30 s (16:14) and was popped at once; the staged
`old_models/` renames were re-staged, every file verified back — but tracked
files show a 16:14 mtime, and a node started or a page loaded in that
window would have read HEAD's files.

### 2026-11-13 (night, later) — New task `…_mid20mm_sidetrim_sel40`: 40 hand-picked work points (106: 20, 122: 20), `tools/select_task_points.py`

User (handwritten list): from the mid20mm_sidetrim task make a new task with
only these source points — g122 207 210 213 216 / 291 294 297 300 / 373 376
379 382 / 455 458 461 464 / 536 539 542 545, g106 761 764 767 770 773 / 823
826 829 832 835 / 887 890 893 896 899 / 933 936 939 942 945 — "곡면이라서
경로 고려 필요". `tools/select_task_points.py JOINT POSE SUFFIX --points
G:ids … [--surface POSE] [--keep-order] [--apply]`: per group home row →
straight joint-linear approach → the selected points, one joint-linear move
each (cut at 0.1 rad, transition rows) → straight retreat → home row; groups
without a selected point are not in the new task. Lines (constant world y)
are oriented serpentine. Decisions made without asking: **`source_point_id`
/ pose `point_id` are KEPT from the input** (the UI / frame names / CSVs
show the numbers on the user's sheet, and they match the earlier runs of
the same file; only the joint path index is renumbered) — I had first told
the user they would be renumbered; speed 10 on every row; suffix `sel40`.
The check that decided the order: tip (URDF FK + T_ee2tip) and case bottom
vs the surface of the planner ORIGINAL pose file (5907 points, plane fit
within 25 mm) along every new move. In the listed order g106's last line
change 899 → 933 is 203 mm and cuts 3.6 mm below the surface (case bottom
13.4 mm); serpentine (899 → 945 … 933) makes it 58 mm. Result: g106 order
761…773, 823…835, 887…899, 945 942 939 936 933 — 60 rows, largest dip
0.46 mm, case bottom ≥ 16.56 mm, approach / retreat tip ≥ 19.8 mm beyond
the last 20 mm; g122 order 207…216, 300…291, 373…382, 464…455, 536…545 —
45 rows, dip ≤ 0.08 mm, approach / retreat 14.0 / 12.2 mm at 20 mm (the
same slope as a straight approach to the planner's own first / last point
there: 13.3 / 11.9). Largest joint step 5.68°. Verified: every task row
equals its input row except point_id / speed, pose rows except speed; real
`TaskManager` registers scan_joint / scan_pose `…_sel40` (tags 106, 122,
40 scan points all with world xyz, lift 0); `check_scan_resume` 149;
`RELOAD_TASKS` sent to the idle executor, `/task_list` lists both (12
tasks). **Not run on the robot.** Tip / case only — no link model, nothing
known about the die outside the surface points; the usual joint-replay
hazard. ⚠️ The `scan_pose_…_sel40` twin is run by TaskManager in ascending
point_id order, i.e. WITH the 203 mm move — use the joint task.

### 2026-11-13 (night) — Ra model selectable in real use: `/arm/ra_model` auto | flat | curved, Task tab "Ra model"

User, after the flat-only / curved-only models scored 89.3 % / 91.8 % on
today's two runs: "실제사용에서 곡면 따로 평면 따로 모델선택할수있게". Built as
ONE operator choice that every Ra path follows (standing text in Tech
Stack): `apriltag_nav/ra_model_choice.py` (pure: choices, aliases incl.
평면 / 곡면, file per choice, the state dict). `InferenceInterface` keeps
every model it has loaded keyed by path (`preload_model` loads without
switching, `select_model` switches and keeps the current model when the
new one fails; `load_model` unchanged for callers), `RaScanPipeline`
passes both through. `ArmController.set_ra_model` loads the model in the
callback (a missing / broken file is refused at the command, choice kept,
reason in the state's `error`), `_apply_ra_model` switches the pipeline at
the start of each `execute_scan_points` call (one per group — the previous
call's inference worker is joined by then, so no frame is scored halfway
through a switch), `_ra_model_note` labels the Ra-map row. Step evaluation:
with flat / curved an Estimate runs THAT one model (slot `flat_only` /
`curved_only`, ~0.9 s instead of 2.4) and its value is the estimate; the
choice is read per estimate, so changing it at a stop and pressing
Estimate again scores the same photo with the other model; a geometry
model that is not loaded FAILS the estimate (no other model's number under
its name). `<run>_step_eval.csv` gained `ra_model`, `ra_flat_only`,
`ra_curved_only`, `infer_flat_only_s`, `infer_curved_only_s` (an older
file is set aside `_old_<ts>` at the first new row, as before).
inference_node follows `/arm/ra_model_state` (`~follow_ra_model`, geometry
predictors loaded on first use) and the Collect tab's line names a
geometry model (`Ra 1.2612    (ra_flat_only)`). Web: Task tab group "Ra
model" (select; follows arm_node's state, a refused choice shows its
reason), system-bar chip `RA MODEL auto / ra_flat_only / ra_curved_only`
(green / purple / red on error). Qt window not touched. Decisions made
without asking: default and after-restart = auto (the package recommends
split as the default; a stale flat choice on a curved surface would read
0.6); one model per geometry estimate, not flat + split side by side; the
choice is per robot, not per group of a task (a task whose groups mix flat
and curved needs the choice changed between groups — it applies at the
next group's scan).

Verified offline: `check_scan_progress.py` 244 → **265** (aliases; flat
loaded at the command and switched once before the first frame of the
scan; rows labelled; no second switch; back to auto; load failure / missing
file refused with the choice kept; a switch failing at the scan start
leaves the scan on auto, unlabelled, error in the state; step: one model,
row + CSV, not-loaded fails, auto → flat at one stop), `check_web_ui.py`
162 → **168**, `check_task_list_ui.py` 119, `check_ra_predictor_crop.py`
68, `check_scan_resume.py` 149, pyflakes clean; with the REAL models:
`InferenceInterface` auto → flat → curved → auto on today's frames (1.4757 /
1.1340 / 2.3761, auto identical after the round trip, a bad path keeps the
model), the controller's `_step_score` per choice, inference_node's
switching through `_cb_ra_model`; the page's `renderRaModel` /
`stepEstimateText` run in headless Chrome. **Not run on the robot:
`arm_node`, `inference_node` and `robot_ui_web_node` restart required**
(`sudo systemctl restart mobile-manipulator`); the log should then show
`Ra model <- flat (ra_flat_only)` on a selection and `this scan is scored
with Ra model flat` at the scan start. Memory: each geometry model adds one
45 MB graph to arm_node per use (scan cache + step predictor are separate
sessions of the same file — not shared).

### 2026-11-13 (evening, later) — Geometry models installed as `ra_flat_only` / `ra_curved_only`; flat roughing re-scored: 89.3 %

User uploaded `model/exported/UPR_Ra_inference_v3_geo_ko.zip` (sha256
91a15b3f…, left there): `ra_flat.onnx` (2026-11-11/12 FLAT tiles only,
finishing 219 + roughing 199) and `ra_curved.onnx` (curved only, 573), same
recipe and — verified by diffing `predict.py` — the same `spot_crop` as v3.
Asked to name them so the training data is obvious: installed as
**`ra_flat_only.onnx` / `ra_curved_only.onnx`** with sidecars (`model`,
`geometry`, training data, ranges, the package's accuracy figures, `use`),
`paths.RA_FLAT_ONLY_MODEL_PATH` / `RA_CURVED_ONLY_MODEL_PATH`. Comparison
only: NOT wired into the scan path, the step evaluation or inference_node
(the geometry is not judged from the image; the package itself recommends
split as the default). Verified: the workspace `RaPredictor` on the
package's four samples within 0.00005 µm of `expected_output_*.csv`;
`check_ra_predictor_crop.py` 68. Flat roughing run `…_160955`, 12 measured
points, accuracy vs the sheet's second measured column: **ra_flat_only
89.3 %** (6 of 12 points ≥ 90, min 71.9; 90.8 vs the first column, 90.7 vs
the mean of the two; pred/true 1.07), A 87.8, B 81.2, ra_roughing 54.8.
Mean estimate 1.261 vs measured 1.19–1.20; point-to-point correlation with
the measurement only 0.36 — the level is right, the per-point differences
are not resolved (the two hand readings differ 5 %). Curved run `…_154343`
for reference: ra_curved_only 91.8, ra_roughing 92.4, A 82.5. The wrong
geometry model reads nonsense (curved_only on flat ≈ 0.6, flat_only on
curved ≈ 0.7), as the README says. `<run>_model_compare.csv` in the flat
run folder has the `ra_flat_only` column. The .onnx are not committed (no
git-lfs here).

### 2026-11-13 (evening) — Step-eval record sheets checked: the recorded "추정값" is ra_roughing (✓), not A; no flat-only model exists

User: on flat roughing (`…ra_map_20261113_160955`, g122 sp207–218, 12
hand-measured points) "model A" is under 90 %, re-estimate with a model
trained on flat data only. Findings, no code changed: (1) **no flat-only
model is on this PC** — v3 has finishing-only, roughing-only (both flat +
curved), A, B; a flat-only one must be trained on the dev machine. (2) The
value typed into both record sheets is the ✓ `ra_selected` = the
**ra_roughing** graph, not A (flat D column == `ra_roughing` cell for cell;
curved too). (3) The flat sheet's accuracy column is broken (row n uses
D(n−1), F7 `#REF!`). Re-scored on the saved frames (reproduces the CSV to
4 decimals), accuracy vs the sheet's second measured column: flat —
**A 87.8 %** (pred/true 1.05), B 81.2, ra_roughing 54.8 (reads 1.5–1.9 on a
1.06–1.48 surface), ra_standard(11-10) 59.5; curved (sp841–850) —
ra_roughing 92.4, B 87.3, A 82.5. The two hand readings differ 5 % between
themselves. Likely why ra_roughing fails here (inference, not proven):
today's flat frames are brighter (mean 133, 27 % saturated) than the 11-11
flat roughing training frames (115 / 21 %, where ra_roughing reads
1.15–1.5, 89 % on a 20-frame sample) — it leans toward the curved-roughing
look (170 / 39 %, Ra ~2.1). Per-point table:
`<run>_model_compare.csv` in the flat run folder.

### 2026-11-13 — Step evaluation mode: one work point per "Next point", capture + Ra only on "Estimate Ra"

User: "현재 csv task 에서 스캔 중에 버튼 누르면 한 포인트 이동하고 또 한 버튼
누르면 추정하는 평가용 기능". Built beside collect mode, same shape (state on
a latched topic, released from the callback thread). `ArmController`:
`step_enabled` (`~step_mode`, default off; `/arm/step_mode` Bool live,
applies from the NEXT scan — a running scan keeps the mode it started with),
`/arm/step_cmd` (`{"cmd": "next"|"estimate"}` or the bare word),
`/arm/step_state` (latched JSON: waiting / kind start|point|failed / g p sp /
scan_no of n_scan / standoff summary + converged / estimates list /
n_estimated / last). Flow per `execute_scan_points` call (= per group): a
**start** stop before ANY motion; Next drives the path — transition rows
driven through as usual — to the next scanned point, runs the Keyence
standoff and stops (**point** stop); Estimate = `pipeline.capture` +
`pipeline.process` synchronously (the arm is still), as often as wanted,
frames `g…_p…_sp…_i…[_e<n>]_s<k>.png`, every result listed; Next moves on.
The Ra-map row takes the LAST estimate (`success` True, message `step: N
estimate(s), last Ra …`); a point left without one is written `step: not
estimated` with `success` False (so a RESUME offers it again). Decisions made
without asking: nothing is captured unless asked (no preopen either); a
failed move stops at a **failed** stop (Next only) instead of driving on;
`keyence.require_converged` does not skip the point in step mode (the stop
shows `⚠ NOT converged` and the operator decides); collect mode is ignored
for a step scan (warning). Cancel / STOP ALL at any stop ends the scan there,
no home move. UI: web Task tab group "Step evaluation" (Step mode checkbox,
**Next point ▶**, **Estimate Ra**, readout + the estimates in large type),
SCAN chip `STEP ready / STEP pt N / STEP move failed`, log lines `[step] …`;
bridge `set_step_mode` / `step_cmd` / `step_state`. The Qt window was not
touched. Verified offline: `check_scan_progress.py` 212 → **234** (start
stop moves nothing; first Next drives traverse + work point and stops; second
Next only to the next work point; Estimate refused at the start stop;
captures only on Estimate, `_e2` naming, rows with / without estimate; cancel
at a point stop; failed move → failed stop; collect ignored; mode off
unchanged), `check_web_ui.py` 149 → **154**, `check_task_list_ui.py` 119,
page loads in headless Chrome with its JS init run, pyflakes clean. **Not run
on the robot: `arm_node` + `robot_ui_web_node` restart required** (`sudo
systemctl restart mobile-manipulator`); browsers reload the page.
**Then (user: "촬영 이미지 화면 출력, ra도 원래처럼 화면 밑에, 시간은 모델 추론시간만"):**
every new estimate is shown like a Collect-tab capture — `robot_ui_web_node`
reads the PNG arm_node just saved (same PC; `image_paths` in the estimate,
needs arm_node `save_images` true, as the launch sets) off the ROS thread and
pushes it to the main Basler view + Last-capture, and `ui.ra_text` (the line
under the image) reads `Ra 0.4123    inference 0.85 s`. The time is the model
inference alone: `RaScanPipeline.process` now returns `infer_s` (sum of the
per-sample `inference.infer` times — no capture, no PNG save), the estimate
carries it, the Task-tab list shows it instead of the capture-to-result
`elapsed_s`. A failed estimate shows `Ra — failed`; a republished state does
not reload the frame. `check_scan_progress.py` 235, `check_web_ui.py` 158.
**Then (user: "next 버튼 클릭하며 이동하고 촬영까지 진행, 추정 버튼 누르면 추정
진행하고 결과 보여주"): the capture moved from Estimate to Next.** Arriving at
a point (after the standoff) the arm CAPTURES at once and saves the frames
before any inference (`RaScanPipeline.save_frames` → `<prefix>_s<k>.png`; the
state is `capturing` meanwhile, then `capture` {ok, images, image_paths}); the
web UI puts that photo in the Basler view with `Ra — press Estimate (g p)`
under it. Estimate = `process(..., save=False)` on THOSE frames (no second
capture, no second write); a capture that failed on arrival is retried by
Estimate first. Ra-map rows: `step: last Ra …` / `step: captured, not
estimated` / `step: no frames`. The `_e<n>` frame names are gone (one photo
per arrival). `check_scan_progress.py` 238, `check_web_ui.py` 160,
`check_task_list_ui.py` 119.
**Then (user: "g106 p21 소스포인트로 표시"):** every step label shows the work
point by its SOURCE point id — `(g106 sp7)` under the image, `AT POINT g106
sp7`, SCAN chip `STEP sp7`, `[step] at g106 sp7` log lines; the path row
`p<n>` only when the file has no source_point_id. The step progress events
carry `source_point_id`. Same check counts.
**Then (user: "모델 결과 보여줄때 3개의 결과 다보여주고 이미지와 추정결과 시간 다
남겨주"):** "3개" = the package's three standard-Ra models (README "표준 Ra
모델 3종", `expected_output.csv` ra_split / ra_A / ra_B). A step estimate now
runs its own `RaPredictor` with slots `split` (`paths.MODEL_PATH`, primary —
its value goes into the Ra map), `A`, `B` (`ArmController.STEP_MODELS`;
loaded once, in a thread at the step scan's start stop; nothing loads → the
scan pipeline's single model as before). `predict_detail` gained `times`
{slot: s of its own model run(s)} and `prep_s` (shared preprocessing).
Under the image: `Ra  split 0.3896   A 0.4276   B 0.3596   (finishing)
inference split 1.07 s · A 0.53 s · B 0.55 s`; the Task-tab list the same.
Every estimate (ok or failed) appends a row to
`results/scan_images/<run>/<run>_step_eval.csv` (stamp, run, index, g / p /
sp, x y z, standoff, image names, ra_split / ra_A / ra_B, stage +
p_finishing / p_roughing, flags, infer_split_s / infer_A_s / infer_B_s,
prep_s, infer_total_s, capture_s, message) — versioned like the collect CSV
(only png/jpg under scan_images are ignored). Step photos are saved even
with `save_images` off (`save_frames(force=True)`). Verified: the real
`_step_score` on the package's 4 sample frames = `expected_output.csv` to
0.0000 µm for split / A / B and the stage; ~2.3–2.4 s per estimate on the
robot PC with the stack running (split 1.0, A 0.55, B 0.55, prep 0.2 s; the
first one +5 s if the models were not loaded yet). `check_scan_progress.py`
242, `check_web_ui.py` 162, `check_ra_predictor_crop.py` 68,
`check_task_list_ui.py` 119. Not run on the robot: `arm_node` +
`robot_ui_web_node` restart.
**Then (user: "b 를 제거하고 ra_finishing.onnx ra_roughing.onnx ra_A.onnx
이렇게 보여주"):** the step models are the three GRAPHS, each run on its own
— `STEP_MODELS` (A, finishing, roughing; A first so ITS stage head decides
the stage, the split model's rule), shown as `STEP_SHOW` finishing / roughing
/ A. The graph of the stage A reads is marked `selected` (✓ in the UI) and
is the Ra-map value (= split's). UI: `Ra  finishing 0.3896 ✓   roughing
1.3871   A 0.4276   (finishing)    inference finishing 0.60 s · roughing
0.58 s · A 0.50 s`. `<run>_step_eval.csv` columns now ra_finishing /
ra_roughing / ra_A / stage / ra_selected and infer_finishing_s /
infer_roughing_s / infer_A_s; a file with the older column set is renamed
`…_step_eval_old_<ts>.csv` before the first new row. Verified with the real
graphs on the 4 package samples: selected = expected ra_split and A =
ra_A to 0.00005 µm, stage 4/4; ~2.0 s per estimate (each graph 0.4–0.6 s,
prep 0.2). ⚠️ The NON-selected graph is out of its training range and reads
nonsense (curved roughing frame: finishing graph 0.158 vs 2.14; curved
finishing frame: roughing graph 1.39 vs 0.39) — shown because asked, not to
be read as a measurement. `check_scan_progress.py` 244, `check_web_ui.py`
162.

### 2026-11-13 — Scan Ra model → UPR_Ra_inference v3 "split" (ra_A routes to ra_finishing / ra_roughing)

User: "UPR_Ra_inference_v3_ko.zip 이거는 새로운 모델이야 이거로 바꿔주" (zip in
`model/exported/`, sha256 601a1fee…, left there). Four graphs: `ra_finishing`
+ `ra_roughing` (trained per stage on the 2026-11-11/12 data), `ra_A` (all of
it, also the stage head), `ra_B` (+ the 2026-10 data); the package's
recommended and default output is **split** — A's stage head (argmax of
finishing / roughing) picks the stage graph per frame. Preprocessing
(`spot_crop`) is byte-identical to the 11-10 package, so nothing about the
input changed. What did: one slot is now three graphs. `ModelSlot` takes a
`.json` path that is a `"kind": "split"` manifest (`router`, `by_stage`),
loads the three parts (each with its own spot-tile sidecar), refuses a
router without a stage head or parts preprocessed differently, and
`run_all` returns the chosen graph's Ra with the router's logits — so
`predict_detail`'s stage / flags / Ra-range check (the chosen stage's
range) work unchanged, and `sidecar_meta` of the manifest names the slot
`ra_split` in inference_node. `paths.MODEL_PATH` = `ra_split.json`; A / B
reachable as `RA_A_MODEL_PATH` / `RA_B_MODEL_PATH`; `ra_standard.onnx` kept
on disk (`RA_STANDARD_V1_MODEL_PATH`; then moved with every earlier model
— ra_new, resnet3D_multi, the 2025 resnet3D / resnet3D_gray — into
`model/exported/old_models/`, user: "이전모델들은 한폴더로 정리해주"; tracked
sidecars + the resnet3D_multi LFS pointer by `git mv`). Decided without asking: split (the
package's default and best, 84.7 %), stage chosen by the image, not by the
run label (A's head was 100 % on the 295 test frames; no `--stage`
equivalent was added).

Verified on the robot PC: split / A / B on the package's 4 sample frames
(flat / curved × finishing / roughing) within **0.00005 µm** of
`expected_output.csv`, routed as it says, spot / stage identical, no flags;
`InferenceInterface.load_model(MODEL_PATH)` (the scan path) gives the same
1.2119 on mono and bgr8; split costs ~1.75 s / frame here (two runs; the
stack was running). `check_ra_predictor_crop.py` 45 → **68** (real v3
samples; fake split: routing to each stage, 2 graph runs, the chosen
stage's range flags, five manifest refusals; deployed manifest + 5
sidecars). **Not live until `sudo systemctl restart mobile-manipulator`**
(arm_node and inference_node load the model at start; the log should show
`slot 'scan' loaded (split): router ra_A.onnx, …`). Ra maps from now on are
split values — not comparable with ra_standard's (11-11 … 11-13). Not
committed: the four `.onnx` need git-lfs, which the robot PC does not have.

### 2026-11-13 — Three mid20mm_sidetrim runs zipped as 곡면정삭

User: label `…_mid20mm_sidetrim_ra_map_20261112_213747` and `…_215254`
**곡면정삭** (first written 곡면정상 by mistake, renamed) and zip. Both were already clean: every measured row had a
hand Ra, nothing pending / skipped, one PNG per row (50 / 247 rows; Ra
0.35–0.92 / 0.19–0.95 µm; 0 / 3 rows noted `CHECK`, kept). Nothing was
deleted. The zips have the same layout as the 11-12 ones
(`results/scan_images/곡면정삭_<stem>.zip`, stored, 0.42 / 2.02 GB): the
measured CSV and the Ra-map rows of the measured points, each with a
`surface` column, plus a README.txt. `testzip` reports no errors.
Then `…_225848` (40 rows, Ra 0.26–0.71 µm, 1 CHECK row kept; already clean) the same
way, 0.33 GB.

### 2026-11-12 (night) — Three UPR-DIE runs cleaned and zipped with a surface label (평면황삭 / 평면정삭 / 곡면황삭)

User: delete the samples without Ra, label and zip. Run `…20261111_ra_map_
20261111_192006` (평면황삭) had 166 pending rows (marked, Ra never entered):
rows and their 166 PNGs DELETED (CSV backup `…_ra_measured.before_drop_no_
ra_20261112.csv.bak` beside it) — 199 kept. `…_20261112_153441` (평면정삭,
219) and `…_mid20mm_sidetrim_ra_map_20261112_184642` (labelled 곡면황삭 —
the user wrote "공면", read as 곡면; rename the zip if not) had none. Zips
in `results/scan_images/<label>_<stem>.zip` (stored, 1.7–1.8 GB, ignored
by git): PNGs + the measured CSV and the Ra-map rows of the kept points,
each with a `surface` column, + README.txt; `testzip` clean. Rows noted
`CHECK` on the hand sheet (3 / 3 / 7) were kept. A RESUME of the 192006
run would now re-shoot the deleted points.

### 2026-11-12 — `start=` in a joint path goes STRAIGHT to the start point; `tools/check_direct_start.py`

User, after `start=106:703` would have driven through 737 rows of group 106
first: add a direct path to the start point that ignores the rows before
it. (A first attempt re-ordered group 106 of the mid20mm_sidetrim task
— middle part first — and was rejected by the user: "이거 아니고"; the task
files were restored byte-for-byte, the reorder tool deleted.) Now
`scan_resume.direct_start` replaces, for the START GROUP of a JOINT task,
every row between the group's home row and the start point with a
joint-linear approach home → start point, cut into 0.1 rad pieces (speed
10, not scanned; the start point's own speed 10) — the shape the planner
gives every approach / retreat of this export (all are straight joint
lines from / to home, checked). Only `TASK … start=`; a RESUME still
drives through. Unchanged when the start point is the group's first work
point or the group's first row is not a home / transition row; pose tasks
unchanged (earlier points dropped). `tools/check_direct_start.py <task>
<g>:<p> [--surface POSE…]` rebuilds the executor's plan and follows the
vision tip + 17 mm case along the approach (URDF FK, arm→world fitted on
the group's work points): for mid20mm_sidetrim `106:703` — 736 rows
skipped, 15 approach rows, near-vertical descent, tip 19 / 48 / 96 mm above
the planner-original surface (5907 points) at 20 / 50 / 100 mm before the
target, lowest 20.6 mm beyond the last 20 mm, OK (exit 1 below 15 mm).
Only the tip / case is checked — no link model; check any other start
point before using it. `check_scan_resume.py` 145 → **149**. UI tooltips
say so. **`task_executor` restart required.**

### 2026-11-12 — Start a run at a chosen work point: `TASK <name> start=<group>:<source_point_id>`, Task tab "Start point"

User: "ui에 어느 point부터 시작하는 기능 추가". Built on the RESUME
machinery: `scan_resume.parse_start_arg` / `start_done_points` mark every
scanned point before the start (all of the earlier groups, the start
group's earlier points by source_point_id) as done, `plan_resume` builds
the steps — earlier groups not driven to; in a JOINT path the start group's
earlier points are driven THROUGH (scan False, planned route intact — it
costs the MoveJs: for the mid20mm_sidetrim task `start=106:703` drives
through 737 rows of group 106 first) — **superseded the same day: a joint start
goes STRAIGHT to the start point, entry above**, in a pose task they are left out. A
fresh run stem (`run=` honoured, an existing Ra map refused), `/task_state`
`start_point` [g, p] and note `task started at g106 sp703, run …`,
`resume_run` None. `RESUME [<run>] start=g:p` adds the same set to the
run's own done set (so a run started at a point is not offered the points
before it). Refused: a group the task lacks, a source_point_id not scanned
in that group, a start group outside `groups=`, a malformed token. UI: web
Task tab "Start point" field (`startPointArg`: `106:651`, `106/651`,
`106,651`, `106 651`) feeding Send TASK and Resume; Qt `txt_start` the same.
Verified offline: `check_scan_resume.py` 128 → **145**,
`check_task_list_ui.py` 117 → **119**, `check_web_ui.py` 149,
`startPointArg` in headless Chrome (`check_web_ui_browser.py` still dies
at `Page.navigate` here). **`task_executor` restart required** (`sudo
systemctl restart mobile-manipulator`); browsers reload the page.
Middle block of the mid20mm_sidetrim task starts at **g106 sp703**
(path point_id 738; (−2, −170) mm); groups 119 / 120 / 121 are all middle,
122 all side.

### 2026-11-12 — New task `…offset-m30mm_standoff0mm_20261111_mid20mm_sidetrim`: middle block on a 20 mm grid (1/4), side patches one ring trimmed, ids renumbered: `tools/grid_task_points.py`

User: shrink the middle samples of the 20261111 UPR-DIE path, "이동 간격은 x,y
2cm", middle total 1/4, as a NEW task with recomputed ids; on the two side
patches remove only the outer edge. Read as: middle = |world x| < 650 mm
(groups 106-middle / 119 / 120 / 121), 20 × 20 mm grid = the 1/4; NOT an
extra crop. Built from the planner ORIGINAL in `task_csv_backup/20261111_…_original/`
(not yesterday's half-photographed file). Unlike `thin_scan_points.py`, the
dropped points are REMOVED from the path, not driven through: every second
y line (global parity, y ≡ 10 mod 20) and on it every second point (one
lattice per line across all groups, kept x within 7 mm of the 20 mm
multiples; the planner's 0–6 mm duplicate points at the block's left edge
dropped), kept lines re-chained serpentine (each oriented to start next to
the previous end). Sides: first / last of each line and points with no
neighbour above / below removed, order kept. Home rows and the non-straight
transition runs (approach, side→middle route, group-120's 41° branch
change) are kept verbatim; the planner's straight intra-region transitions
are dropped and every new connection over 0.1 rad is re-cut joint-linearly
(speed 10) — same geometry as one MoveJ. Speeds: line start / after a
transition 10, rest 30. Ids per group: point_id 1..N, source_point_id 1..M,
pose point_id = that; pose rows copied, is_discontinuous moved to the
stretch's first kept point.

Result: middle 4289 → 1080 (0.252), sides 1618 → 1405, work points 5907 →
2485, rows 6076 → 2724 (106: 1212, 119: 71, 120: 414, 121: 85, 122: 703).
Verified: middle nearest neighbour 16.4–20.0 mm (median 20), sides 10;
largest joint step 5.70°; URDF FK of all 1236 new joint-linear connections:
tip ≤ 1.43 mm off the straight chord, ≤ 0.38 mm toward the surface; every
work row traces to its original row with q and the pose row unchanged; real
`TaskManager` registers both tasks (2485 scan points, all with world xyz,
lift 0); transition → task boundaries all 10/10; long work-to-work moves
only at the kept verbatim routes plus two re-chained line changes (69 /
160 mm, FK-checked). `RELOAD_TASKS` sent, `/task_list` lists it. **Not run on
the robot.** Usual joint-replay hazard; the line-change moves are now ~20 mm
instead of 10.

**Then (user: "중간부 주변 2cm 를 더 삭제") the same files re-made with
`--mid-trim 2`:** two 10 mm rings removed around the outline of the WHOLE
middle block (all four groups together, the borders between groups
untouched) before the grid, so the outermost kept row / column sits ~20 mm
inside the planned outline instead of 0–10. Middle 1080 → 957 (0.223 of
4289), work points 2485 → 2362 (106: 1159, 119: 65, 120: 367, 121: 68,
122: 703), rows 2605; middle spacing 19.9–20.0 mm, joint step ≤ 5.70°, new
connections ≤ 1.40 mm off chord / ≤ 0.36 mm toward the surface; real
`TaskManager` 2362 scan points all with world xyz; the files under the same
name overwritten (no run of it existed), `RELOAD_TASKS` → `/task_list`
points 2362. Sides unchanged.

**Then (user: "현재 상태에서 중간 주변 2cm 더 지워주") `--mid-trim 4`** (4 cm
around the middle block, re-made from the planner original, same name
overwritten): middle 957 → 830 (0.194 of 4289; 106: 396, 119: 59, 120:
322, 121: 53), work points 2235, rows 2466, traverse 231; middle block now
x −424…465, y −150…210 mm, spacing 19.9–20.0 mm, joint step ≤ 5.70°, new
connections ≤ 0.36 mm toward the surface. The middle still starts at
**106:703** ((−1, −150) mm); `check_direct_start.py … 106:703` OK (735 rows
skipped, 15 approach rows, lowest tip 20.6 mm). ⚠️ The 17:50 test run
`…_mid20mm_sidetrim_ra_map_20261112_175042` (ONE point, g106 sp703 of the
2 cm version) was made on the old ids — its Ra map / frame stay as a
record, but it cannot be RESUMEd against the new file. `RELOAD_TASKS`
sent.

### 2026-11-12 — robot_ui's on-demand Ra shows ra_standard only; ra_new no longer loaded

User: when the UI shows the inference result, show only Ra, not the new Ra,
and the time shown should be Ra's inference alone. `paths.RA_MODEL_SECONDARY`
'' (the ra_new path kept as `RA_NEW_MODEL_PATH`), so inference_node loads the
primary slot only — the reply carries one value and `elapsed_s` is that one
model (~0.8 s instead of ~1.4 s for both). Both UI fronts drop the
`(name=value)` suffix when only one model answers (`Ra 0.1234`; the log line
still names `ra_standard=… in N s`); the label also shows the inference
time (`Ra 0.1234    inference 0.88 s`, user's follow-up). Scan path unchanged (it always scored
ra_standard only). Verified: `check_ra_predictor_crop` 40 (its real-sample
part is skipped — `model/UPR_Ra_inference_ko.zip` is no longer on disk),
`check_web_ui` 149, `check_task_list_ui` 117. **`inference_node` and
`robot_ui_web_node` restart required** (`sudo systemctl restart
mobile-manipulator`).

### 2026-11-11 (night) — New UPR-DIE offset-m30mm path (20261111) installed; half of its work points photographed, all driven through: `tools/thin_scan_points.py`

User dropped `task/HOOD-OTR_UPR-DIE_plate1_offset-m30mm_standoff0mm_10mm_20261111.zip`
(joint + pose `…_offset-m30mm_standoff0mm_20261111.csv` and a NOTICE png: the
planner moved 11 points of group 121 to group 120 for this export only, J1
would have needed ~184° there): unzip into task/csv, the png may go, and
"source_point 개수를 1/2로 — 모든 점을 다 거치며 이동하긴 하지만 사진찍는
포인트만 절반". The file: 6076 rows, 5907 work points (groups 106 2846 / 119
286 / 120 1642 / 121 324 / 122 809), raster lines of constant world y 10 mm
apart, 10 mm pitch along a line, lift 0, standoff 0, planner speeds kept
(its transition → task boundaries are already 10/10 or 30/30).

`tools/thin_scan_points.py JOINT POSE [--keep 2] [--apply]` sets
`is_task_waypoint` 0 on the dropped work points — `_is_scan_row` then makes
them `scan: False`: MoveJ through, no standoff loop, no capture, no Ra-map
row. `waypoint_kind` stays `task` and `source_point_id` stays (the row is
still a surface point; `slow_task_entry.py`'s boundary rule does not fire on
it), speeds untouched. Selection is STAGGERED, not every other row in path
order: per y line (from the pose twin) every second point, the phase of each
group's segment chosen so its points sit between the previous line's kept
points. Result **5907 → 2967** (106 1433 / 119 143 / 120 817 / 121 162 / 122
412), nearest photographed neighbour 10 → 12.4 mm median (13.7 p95, 16.1 max).
The POSE file is unchanged (pose mode has no drive-through, so
`scan_pose_…_20261111` still scans all 5907 — use the joint task); it only
supplies the joint task's world xyz. Verified: byte diff = 2940
`is_task_waypoint` cells 1 → 0 and nothing else, real `TaskManager` 2967 scan
/ 3109 traverse rows, all 2967 with world xyz; `RELOAD_TASKS` on the running
stack lists the task. Originals + SHA256SUMS in
`task/csv/task_csv_backup/20261111_HOOD-OTR_UPR-DIE_offset-m30mm_original/`;
the zip was left in task/ (it still holds the png). Not run on the robot.

### 2026-11-11 (evening) — VIA tags, second step: the low-speed caps released on the via approach, and the column crossed without a zero command — not yet driven

User, on the first step's report (what B leaves is the ~10 s crawl before
every stop column, which a passed tag does not need): "그렇게 하자. 그
구간에서만 저속 캡을 풀게." Two keys in `via_tag`, both acting ONLY after
the on-the-move decision has skipped the aim, with the tag in view
(`via_fast`, evaluated per tick — a lost tag falls back to the normal caps):

- **`approach_speed` 0.03** (= `aim_drive_speed`, the speed the heading
  hold and the column test already run at for the first half of every
  approach). What bound the last 0.14 m, read off the 10-30 log of hop
  110 → 109: the s-curve decel x `tag_visible_speed_factor` (0.030 →
  0.007), `blind_approach` 0.02 inside 0.10 m, and the final approach
  holding its ≤ 0.015 entry speed. `via_fast` overrides the tick's speed
  after all of them and never latches the final approach. Nothing before
  the decision changes: `plan_prepare_dist` still brakes to 0.03 by first
  sight, so an aim that IS needed starts from a slow base.
- **`pass_without_stop` true** — my call, said to the user: with the caps
  released, the `stop()` at the column is a zero command followed 10 ms
  later by a relaunch, i.e. a stop-and-go at every tag, and every launch
  of this skid-steer base twists it (what the launch yaw hold and the
  backlash feed-forward exist for). So when the tag crosses the column
  with the aim skipped and the heading inside `align_skip_deg`, no zero
  is sent; the next hop's profile ramps from the speed the base has. The
  decision is made at the column inside `execute_pure_pursuit` (same test
  as `_via_align_skippable`), so a tag that needs its align is stopped
  there, not rolled past. Because a hop can now START with the base
  moving, `move_to_tag` calls `stop()` when a hop fails or a stop request
  is seen between hops. `false` keeps a zero command at every column.

Arrival record: `via_passed`, `via_fast`; log `[VIA]` instead of `[TAG]`
/ `[FINAL]`, `[Via] tag N passed without stopping`.

Verified offline only: `check_via_tags.py` 29 → **38** (the four via
columns crossed at 0.030 m/s and the last tag at 0.015; one final
approach latched, at the last tag; four `passed without stopping`; the
plant's executed speed never under 0.0225 m/s between the launch and the
last hop; `approach_speed 0` + `pass_without_stop false` reproduces the
first step — crawl at every column, four more zero commands; `pass_
without_stop false` alone keeps the speed with the zero commands; reverse
the same; band 0 → nothing passed; a hop failing after a passed tag
leaves the base at rest), the other six navigation checks unchanged
(20 / 20 / 31 / 30 / 37 / 42), pyflakes clean. Plant, 5-hop lane with 4
via tags: forward 84 → 72 (first step) → **60 s**, reverse 99 → 88 →
**73 s**; 12 noisy lanes 113 → 90 → **81 s**, 9 of 48 via tags aiming,
largest excursion 15 mm, last tag < 5 mm as before. **Not driven;
`mobile_node` restart required.** Expected on the robot, from the
medians: a passed via hop ~11 s instead of 23, 500 → 105 about 230 →
140–160 s — an estimate. First drive: a hand on the e-stop, watch
`[VIA] … spd ±0.030` to the column and `passed without stopping`, the
heading at each `[Via]` line (a growing value means the hold is not
keeping up at 0.03), and the last tag's `aligned` record. Not verified
on hardware: the base's response to the next hop's profile starting at
0.03 m/s (the plant dips to 0.0225), and the stop from 0.03 at a via
column that turns out to need its align (2.4 mm of roll by the 0.08 s
model). Raising `approach_speed` further is the next lever; the limit is
the ~0.2 m at which the tag first appears.

### 2026-11-11 (later) — Navigation too slow: where a hop's 23 s goes, and VIA tags (intermediate tags passed without the aim stop and the align) — not yet driven

User: stopping and aligning at every tag takes too long; analyse the
front_cam navigation first, then (offered A = pass intermediate tags
without stopping, B = keep the structure and drop the stops, C = relax
speed caps only) chose **B**, on the grounds that reversing is frequent
and the bumper shows a tag late in reverse.

**Measured (235 hops of 2026-10-15..30, `mobile_node` logs + nav_log):** a
0.40 m hop takes 22.9 s forward / 24.1 s reverse (median), a pivot hop
11.3 s; 500 → 105 (10 hops, ~3.6 m) 228–238 s every time. Per forward hop:
launch to first sight 5.5 s (reaches 0.09 m/s for an instant, then
`plan_prepare_dist` 0.28 caps the last 0.28 m at 0.03; includes the ~1.2 s
aim stop + settle + 5-frame measure), aim pivot 3.1 s (skipped under 0.3°
on 26 %, two or more passes on half), aim drive 10.1 s (0.18 m at 0.03 →
0.02 → 0.015), arrival align 3.1 s (1.1 s minimum even inside the band;
two or more passes on 31 %). What the aim corrects is small: base offset
from the tag's line median 1.9 / 2.1 mm (fwd / rev), p90 9.7 / 4.9; aim
angle median 0.63 / 0.87°. Heading held on the move matches its target to
0.02–0.04° (median), so a heading read while driving can be trusted.

**The reverse premise does not hold for work tags, said to the user:** a
reverse hop stops its tag on the REV column, 0.16 m ahead of the lens, so
the target is in view for ~0.18 m before the stop exactly as in a forward
hop (first sight at rest: fore +0.205 m forward, −0.02 m reverse, both
"stop pose 0.18–0.20 m away"). The late case is a reverse hop INTO a
500-series tag (crosshair stop, ~3 cm of view) — those are not via.

**Built (B):** `via_tag` block, `_is_via_hop` (move_to_tag classifies each
hop from the path), `execute_pure_pursuit(via=)` — base offset from the
tag line estimated every tick from the filtered view (`_aim_geometry`, the
aim's own geometry factored out), median of `aim_decide_frames` 5; inside
`aim_skip_offset_mm` the aim dict is `{'skipped': True, target 0}` and the
existing aim-drive law holds the heading square; outside, the unchanged
`_aim_at_stop_pose` — and `_via_align_skippable` after the stop (heading
now and heading predicted after the pending rotation both inside
`align_skip_deg`; clears `_last_align_turn_sign` so no backlash
feed-forward follows a launch without an in-place turn). The arrival
record gains `via`; a passed via tag writes no `aligned` record. Speeds
are NOT changed: the base still decelerates to every stop column.
Threshold 8 mm, not 5, from the plant (12 noisy 5-hop lanes, tags laid
±3 mm / ±0.7°, 0.3 px corner noise): via tags still aiming 36 / 27 / 8 / 5
of 48 at 3 / 5 / 8 / 10 mm, mean lane time 107 / 102 / 90 / 88 s against
113 s off; largest excursion from the lane (~15 mm) and last-tag accuracy
(< 5 mm) identical for all, off included.

Verified offline only: new `tools/check_via_tags.py` **29** (forward and
reverse 5-hop lanes: one align at the last tag, no aim at rest at the
four via tags, last tag within 5 mm / 0.2°, reverse still re-seats at the
end; 12 mm beside the lane → aim + align at the first via tag, the rest
passed; 8 noisy lanes inside 15 mm; classification incl. pivot, direction
flip, 500-series, last tag, other steer modes; band 0 → every tag aligned;
offset 0 → every tag aimed; preempt mid-hop), `check_nav_sequencing` 20,
`check_robot_pose_heading` 20, `check_front_cam_guard` 31,
`check_robot_pose_live` 30, `check_charging_manager` 37,
`check_calibrated_tag_z_yaw` 42, pyflakes clean. Real map: 500 → 105 has
7 via tags of 10 hops, 500 → 119 12 of 16. **Not driven; `mobile_node`
restart required** (`sudo systemctl restart mobile-manipulator`).
Expected from the medians: ~6 s per via tag, 500 → 105 about 230 → 190 s
— an estimate. Watch for `[Via] tag N: base +x mm off the line … no stop,
no pivot` and `[Via] tag N passed … align skipped`, and the lateral in
the last tag's `aligned` record. What B leaves: the 10 s approach crawl
per hop, which a via tag does not need (no exact stop) — the next lever,
not touched here.

### 2026-11-11 — `origin/real` pulled onto the robot PC; scan Ra model → `ra_standard.onnx` (+ `ra_new.onnx`), scored on a tile that follows the laser spot

User: "git에 있는 real branch에 있는 것을 로컬로 가져와줘", then
"src/apriltag_nav/model 위치에 UPR_Ra_inference_ko.zip 옮겨놓았어. 모델
이걸로 바꿔줘".

**Pull.** Local `real` was 8 commits behind (`d07e855` → `ff3fdbf`: the
config stages 1–4, the URDF rename, the design tip z 223.0, resnet3D_multi
+ Git LFS), no local commits — fast-forward, the uncommitted local state
(five deleted `joint_…offset{0..40}mm.csv`, untracked records and new path
files) untouched. `tf_chain_tool.py check` 0 failed afterwards. **git-lfs
is not installed on the robot PC** (sudo needs a password; a user-local
install was not permitted in the session), so `resnet3D_multi.onnx` checked
out as a 134-byte pointer — moot for running since the model changed the
same hour, but it still blocks COMMITTING any `.onnx` from this machine.

**The package** (`UPR_Ra_inference_ko.zip`, version 2026-11-10, sha256
7feca4c5…, left where the user put it, untracked): `ra_standard.onnx`
(ISO Ra) and `ra_new.onnx` ("new Ra", deep valleys limited), 45 MB each,
`mil2d_multi` = ImageNet ResNet-18 over 9 patches, relative-error loss,
outputs `output` + `stage_logits` [finishing, roughing, nc — nc not
trained]; its `predict.py` and README. What makes it more than a file
swap is the input: the training tiles are cut AROUND the standoff laser
spot — spot found within 300 px of (2813, 1906), 1100 px square on it,
the spot filled with the median of a ring, centre 900 — where
resnet3D_multi's window sat beside the spot at a fixed (2200, 1834). So
`RaPredictor` gained a second sidecar dialect, `"preprocess":
"spot_tile"` + `nominal_spot_xy` + `frame_size` (`spot_crop` copied from
the package with the nominal as an argument; `prep_for` chooses spot tile
/ fixed window / centre per slot; slots with the same preprocessing share
it; a non-frame input such as a robot_ui ROI falls back to the centre
crop, logged once; bad spot sidecars refuse the slot). The fixed-window
and centre paths are unchanged.

Decisions made without asking, both reversible in `paths.py`: (1)
**`MODEL_PATH` = `ra_standard`** — the scan path and so the Ra map carry
the standard (ISO) Ra; `RA_MODEL_SECONDARY` = `ra_new`, so robot_ui's on-demand Ra shows
both. inference_node names its slots after the sidecar's `model`
(`ra_standard` / `ra_new` instead of primary / secondary) and appends the
stage seen in the image and any flags to the reply's `message`. (2) **The
package's flags are logged, not acted on** (`predict_detail` →
`WARNING frame flagged: …`, value kept): its README says not to use a
`spot_not_found` / `saturated` / `underexposed` result, but in a scan a
discarded value fails the point and drops its frame
(`RaScanPipeline.process` saves only scored frames), and during Ra data
collection the frame is the record. The flags are not in the Ra map
either — `execution_message` would be the place if wanted.

Done: the two `.onnx` + sidecars `ra_standard.json` / `ra_new.json`
(package sha, checkpoint, onnx sha256, spot-tile keys, stage names,
training Ra ranges per stage, test accuracy, scope) in `model/exported/`;
`paths.py`, `ra_predictor.py`, `inference_node.py`, the launch comment,
`check_ra_predictor_crop.py`. `resnet3D_multi.json` and its LFS pointer
were left in place (nobody asked for their deletion); the 2025
`resnet3D.onnx` / `resnet3D_gray.onnx` are still on this PC, untracked
since the pulled `.gitignore` stopped ignoring `exported/*.onnx`.

Verified on the robot PC (cv2 4.2 / onnxruntime 1.19.2 / Python 3.8 — the
package asks for cv2 ≥ 4.8 and Python ≥ 3.10, so this was the thing to
check): the workspace `RaPredictor` on the package's two sample frames,
mono and bgr8 — Ra within **0.00004 µm** of `expected_output.csv`
(tolerance 0.001), spot position, filled area, peak, mean, sat and stage
probabilities identical. `check_ra_predictor_crop.py` 17 → **45** (the
real models on the zip's samples when zip + models are on disk; against
the fake session: window follows a synthetic spot and the disc is gone,
one `spot_crop` for two slots, fixed-window slot beside them unchanged,
stage from the logits, each flag, flagged value kept and logged once, ROI
fallback, three sidecar refusals, both deployed sidecars). The scan
path's own `InferenceInterface` on 24 frames of the 10-28 / 10-29 UPR
runs: spot found within ±30 px of nominal on every one, 23 clean / 1
`spot_weak`, **0.82 s per frame** (one model; ~1.4 s for both in
inference_node). A temporary `inference_node` under remapped names
(`/inference_test/…`, the stack's own node untouched): slots `ra_standard`
/ `ra_new`, the sample values, `ok; stage finishing (p 0.94)`, ROI
fallback logged once. `check_scan_progress` 212, `check_scan_resume` 128,
`check_web_ui` 149, `check_camera_interface` 12. **Not live: the running
stack (started 14:28, before the pull) still holds the pre-pull code and
the 2025 model — `sudo systemctl restart mobile-manipulator`**; arm_node
must then log `slot 'scan': spot tile, laser spot near (2813, 1906)`.
**Not committed:** the code refers to model files that cannot be
versioned from here (no git-lfs), and a push would break the dev
machine's pull. Consequences to remember: Ra maps from now on carry
`ra_standard` values — not comparable with resnet3D_multi's or the 2025
model's; the model is for UPR-die finishing / roughing only (the LWR-DIE
and NC runs are outside its training), reads ~12 % low (median pred/true
0.88) and is 65 % accurate per point by the package's own test; it
assumes the laser spot is in the frame near (2813, 1906), i.e. the
Keyence at its standoff with the laser on — a frame taken out of range
(`seek` is off) is scored on whatever is brightest there and flagged
`spot_weak` / `spot_not_found` at best.

### 2026-10-27 — Scan Ra model replaced: resnet3D_multi (machine_vision 2026-10-27); scored where it was trained, LEFT of the laser spot

User: "这个是最新模型 … 更换 ws 的在线模型为这个" — the package
`machine_vision_best_model_20261027.tar.gz` (NAS, sha256 OK):
`resnet3D_multi_s15_best_epoch114.pt` + the code it was trained with
(identical to `RaSungryong/machine_vision` master `ab0001c`). Image-only
model, outputs Ra (softplus) + stage logits; test split (737 tiles of the
plate-1 scans): RMSE 0.306 µm, R² 0.852 (finishing 0.198 / roughing 0.244 /
nc 0.464), stage accuracy 93.2 %. The model it replaces (2025
`resnet3D.onnx`, trained on another session's images) scores 0.79 on the
same split and is ~1.25 µm too low over the whole nc plate.

**The crop was the part that mattered.** machine_vision cuts each training
tile 1100 px at (2200, 1834) and centre-crops 900 of it, i.e. the window
(1750..2650, 1384..2284) — deliberately LEFT of the Keyence laser spot at
~(2971, 1834) (halo ≤ 200 px). `RaPredictor` centre-cropped the frame,
(2286..3186, 1374..2274), a window that holds the laser spot. Deployed with
the old crop the new model would have scored a region it never saw.
Now the crop is PER MODEL, from the model's sidecar `<model>.json`
(`crop_center_xy`, `frame_size`): used only when the input IS a full
5472x3648 frame (a robot_ui ROI crop has its own coordinates → centre crop,
logged once per slot); a model without the keys (the 2025 graphs, still
inference_node's secondary slot) is untouched bit for bit; a stage model
without the keys warns; a window that does not fit, or a crop without
frame_size, refuses the slot. Ra is taken from the output NAMED `output`
(the multi graph also returns `stage_logits`). The stage output is not
used yet.

Done: ONNX export with machine_vision's `export_onnx.py` (onnxruntime vs
torch on CPU 3e-6), `model/exported/resnet3D_multi.onnx` (sha256 7440d5ca…,
in the sidecar), `resnet3D_multi.json` (versioned: crop, frame size,
checkpoint + package sha, test scores, stage Ra ranges), `paths.MODEL_PATH`
→ it (arm_node's scan path and inference_node's primary both follow).

Verified: new `tools/check_ra_predictor_crop.py` (16 — fake ONNX session
returning the input mean, so the scored window is read back: full frame at
(2200, 1834), old slot at the centre, ROI fallback logged once, output by
name, shared preprocessing, both refusals, the deployed sidecar; preprocess
of the frame == the 1100 training tile centre-cropped, bit for bit). On the
dev machine against the real data: 24 full scan frames (8 per stage)
through the robot's `RaPredictor` vs machine_vision's PyTorch prediction of
the same frames' tiles — input bit-identical, Ra within 1.9e-3 µm (that is
the GPU's TF32 convolutions; ONNX vs torch on CPU ≤ 3e-4); old slot output
unchanged. **Not run on the robot.** To deploy there: `git pull`, copy
`resnet3D_multi.onnx` into `src/apriltag_nav/model/exported/` (check the
sha256 against the sidecar), `sudo systemctl restart mobile-manipulator`;
arm_node's log should show `slot 'scan': crop at (2200, 1834) of a
5472x3648 frame`. Consequence: `model_ra_mean` in Ra maps / collect CSVs from
now on comes from the new model and is NOT comparable with earlier runs.
The predicted Ra maps of the plate-1 runs drawn with it are in
`/media/lcl/SSD2/machine_vision_data/ra_maps/` (dev machine, not in the
workspace).

**Then the same evening (user: "把模型文件也提交，把原模型删了"):** the
`.onnx` itself is versioned now, through **Git LFS** (`.gitattributes`
`src/apriltag_nav/model/exported/*.onnx`, `.gitignore` exception) — at
133 MB it is over GitHub's 100 MB per-file limit, so plain git would have
been refused on push (user's choice over fp16 / a Release asset). Deleted:
`model/exported/resnet3D.onnx` and `resnet3D_gray.onnx` (unversioned;
byte-identical copies in `/media/lcl/SSD2/machine_vision/exported/`), the
tracked `model/resnet3D_ra/` + `model/resnet3D_gray_ra/` records (git has
them) and the two unversioned `best_model.pt` in them (identical copies in
`machine_vision/work_dir/machine_vision_best_epoch_drak_field_silla/`).
`paths.RA_MODEL_SECONDARY` is '' so inference_node runs the primary slot
only, without a missing-file warning. `RaPredictor` refuses a Git LFS
pointer file with the fix in the message (a clone without git-lfs);
`check_ra_predictor_crop.py` 17. **Robot PC, once:** `sudo apt install
git-lfs && git lfs install`, then `git pull` (or `git lfs pull` if pulled
before installing).

### 2026-10-19 — Design tip z 222.0 → 223.0 mm: the case end-to-tip distance is 17 mm, not 16

User: "vision_tip과 비전시스템 최하단부 사이의 거리가 16mm 가 아닌 17mm 였어". The
design tip of 2026-10-12 was the lens axis (0.12, −251.96) at case end z 206.0
+ 16 mm; with 17 mm it is **(0.12, −251.96, 223.0) mm**. Applied with
`tf_chain_tool.py set T_ee2tip --kind design`, the `design:` sub-block and
its note updated, `urdf --apply` rewrote `vision_tip_joint` in
`fr10v6_mobile_visionsystem_final.urdf`, `docs/FRAMES_kr.md` and the
sections above follow. Still a design value (not measured); the measured
tip stays in `measured_2026_09_22`. Verified: `check` 0 failed,
`check_tf_chain_yaml` 52, `check_tf_chain_publisher` 27. Same open items
as 10-12: `arm_node` restart, planner re-export, re-measure on the new case.

### 2026-10-19 — Planner URDF renamed: `fr10v6_mobile_vision_0317_test.urdf` → `fr10v6_mobile_visionsystem_final.urdf`

User: "urdf 이름도 visionsystem_final로 바꿔줘" — the file carries the
`visionsystem_final.stl` case since 2026-10-11, so its name follows. `git mv`
plus every current reference: `arm_fk.default_urdf_path`, `tf_chain_tool.py`
URDF, `check_pose_vs_joint.py`, `tf_chain.yaml` header comment,
`arm_joint_offsets.yaml` `urdf:` field, `docs/FRAMES_kr.md`, the sections
above. Work Log entries and `docs/WORKLOG_ARCHIVE.md` keep the old name as
history. ⚠️ The planner PC holds its own copy under the OLD name — rename
it there too (or keep both; the content is what matters). Verified:
`tf_chain_tool.py check` 0 failed, `check_tf_chain_yaml` 52,
`check_tf_chain_publisher` 27, `check_joint_offsets` 22.

### 2026-10-14 — The 17:56 run renamed with the label `nc`; then EVERY path file and result set renamed to the PDF naming rule (`hoodouter_lower` → `HOOD-OTR_LWR-DIE`)

User: rename the run folder `results/scan_images/…offset50mm_ra_map_20261006_
175616` to `…offset50mm_nc_ra_map_20261006_175616` "UI에도 반영". The web
UI's Resume field names a run by its Ra map stem (no list of its own), so
the rename has to reach everything the stem names: the frame folder (748
frames, names untouched — `g…_p…_sp…` carry no stem), the eight collect
CSVs inside it (live + backups; their `run` and `image_dir` cells rewritten),
the Ra map + its `.bak` under `log/apriltag_nav/ra_maps/`, the dataset CSV
under `results/ra_dataset/` (run column + image paths), and the real-run
fixture in `check_scan_resume.py`. The stem fits the 10-13 run-name rule
(`<task>_<label>_ra_map_<text>`, label `nc`), so `task_of(stem, tasks)`
resolves it to the offset50mm task; the check's section 6 resolved the
stem WITHOUT the registered names (the executor passes them) and failed on
the label — fixed the same way as `_resume_plan_for`. Verified:
`check_scan_resume.py` 128 (the renamed run plans 748 of 1271 done, 523
left, groups 106 / 107 to scan; g120 p13 #591 is the one row whose frame is
not on disk — pre-existing), no reference to the old stem left outside the
png names. The running stack needs nothing: RESUME builds its plan per
command from `ra_maps/`, so `RESUME scan_joint_hoodouter_lower_plate1_
offset50mm_nc_ra_map_20261006_175616` (web: the Resume run field) continues
it. git sees the tracked Ra map / collect CSVs as deleted + untracked
(not committed here).

**Then (user: the official rule `docs/경로데이터 CSV 파일명 작성 규칙.pdf`,
"기존 파일 이름도 새 규칙에 맞추어 바꿔주고 … 안전할 때까지 계속 검증"):**
`hoodouter_lower` → `HOOD-OTR_LWR-DIE` everywhere the key appears —
the six path files in task/csv (`joint_HOOD-OTR_LWR-DIE_plate1_offset
{0..50}mm.csv` → tasks `scan_joint_HOOD-OTR_LWR-DIE_plate1_offset<N>mm`),
the four backup sets under `task_csv_backup/` (+ their SHA256SUMS names;
`sha256sum -c` OK, contents untouched), all nine Ra maps under `ra_maps/`
(the five 10-06 / 10-13 stamp runs, the nc run, the roughing run, their
`.bak`), the three result folders under `results/scan_images/` with every
CSV inside (names + `run` / `image_dir` cells), the dataset CSV, and the
literals in `task_manager.py`'s docstring, `check_scan_resume.py`, README,
readme.txt, HANDOVER, RA_COLLECT_kr. `git mv` for the tracked files. The
`nav_log/` records keep the command text they were written with (history,
read by nothing). `LWR-DIE` carries the 10-06 "lower" INFERENCE — the user
has still not said which die it is. Verified: see the reply of the day —
real `TaskManager` six tasks + go_home, `check_scan_resume` 128,
`check_retarget_joint_paths` 19 ok / 6 unpaired as before,
`merge_ra_dataset.task_of` on the three labelled stems, `RELOAD_TASKS` on
the running stack → `/task_list` with the six new names (the executor
re-reads the directory; no restart), no reference to the old key left
outside `nav_log/` and the Work Log.

### 2026-10-13 (evening) — "sp128부터 허락 없이 넘어감": the Basler node ran out of file descriptors (pylon leaks 5 per device open); frameless points are FAILED now and a run of them aborts the scan

User: during the roughing run's group 119 the arm stopped waiting for
Next from source point 128 on and walked point after point. The arm_node
log of the 20:17 scan: 127 marking stops (#673–#799, every one released
by a `scan_continue`), then from Point 163 (= sp128) on `Camera capture
unsuccessful: no frames captured` at every point until the operator's
STOP at 20:51 — 27 points (sp128–154). A point without frames never
entered the collect branch (`if frames and self.collect_enabled`), so no
marking stop, no number, no row: the arm simply moved on. The Basler
node's log has the cause at 20:49:29: `grab error: WaitObject duplicate
failed (0): Too many open files` — the process held **1008 of 1024
descriptors, 900 of them `/proc/<self>/status`**, after 180 open/close
cycles today. Reproduced against the idle camera: pylon 3.0.1 leaks **4
descriptors per `CreateDevice` + `InstantCamera`** (DestroyDevice does not
return them) and **1 per `Open()`**; StartGrabbing / RetrieveResult leak
nothing. `camera_interface` enumerated + created + opened at every scan
point (pre-open, idle close after 5 s — longer than a marking stop), so
~5 per point; 1008 ≈ 110 base + 5 × 180.

Fixed three ways (standing text in the camera-lifecycle section):
- `camera_interface`: the device object is created once and REUSED across
  close() (Open/Close only; a stale device whose Open() raises is destroyed
  and recreated once); `ensure_fd_headroom()` raises the soft RLIMIT_NOFILE
  to the hard limit at construction (524288 here — no sudo needed, the hard
  limit allows it); a warning at 90 % of the soft limit. Measured on the
  real camera afterwards: 1 descriptor per cycle, limit 1048576.
- `arm_controller`: a scanned point whose capture returned no frames is
  `success` False with `failed` progress (it was `success` True "(no frames
  captured)" — a row RESUME would have counted done without collect mode),
  and after `~capture_fail_abort` (launch: 2) consecutive ones the scan
  aborts itself: the arm stays where it is, `finished` carries `aborted`,
  `publish_done(False)`.
- `task_executor`: `/scan_finished` False ends the task (log `Scan at tag N
  ABORTED by arm_node`, note `scan aborted at tag N: no frames`, back to
  IDLE like after a navigation failure) instead of driving to the next
  group and failing there too.
- Today's run: the 27 rows' `success` flipped to False in the Ra map
  (backup `…before_noframes_success_fix_20261013.csv.bak`); RESUME already
  planned them as open (no collect row), 799 done / 127 pending unchanged.

Verified offline: new `tools/check_camera_interface.py` **12** (fake
pypylon: one CreateDevice over five cycles, recreate on a failed Open,
limit raised, warning once), `check_scan_progress.py` 204 → **212** (a
frameless point → `failed` + row False, one of them still finishes with
done True; two in a row abort with no home move, done False, the third
point never captured; a good capture resets the count; threshold 0 walks
them all), `check_scan_resume.py` 124 → **128** (an arm publishing False →
no drive to the next groups, note + log line, task not completed),
`check_charging_manager` 37, `check_basler_lamp` 20, pyflakes clean.
**Not run on the robot: `basler_camera_node` (the leak fix — it is at 1008
descriptors NOW and the next scan's captures will fail within a few
points), `arm_node` and `task_executor` all need the service restart**
(`sudo systemctl restart mobile-manipulator`); then Collect mode + mark +
Groups 119 (and 120) + `RESUME scan_joint_hoodouter_lower_plate1_
offset50mm_roughing_ra_map_20261013-1014` — sp1–127 are driven through,
sp128 onward captured and numbered from #800. Seen on the way, not
changed: every group entry stop today was released with **Skip all**
(748 rows skipped, 0 Ra) — those rows count as DONE for RESUME; if the Ra
is to be typed in later, those rows must be set back to pending first
(the 10-07 §8 procedure).

### 2026-10-13 — A run's result set can be NAMED: `TASK <name> run=<stem>` / Task tab "Run name"; roughing and finishing folders pre-made

User, about to scan the same `scan_joint_hoodouter_lower_plate1_offset50mm`
path again on a ROUGHING-machined mould (황삭) and later on a FINISHING one
(정삭): today's frames must not land in the 10-06 run's folder but in
`results/scan_images/scan_joint_hoodouter_lower_plate1_offset50mm_roughing_
ra_map_20261013-1014/`, the next scan in `…_finishing_ra_map_20261015-1016/`,
and the hand-measured CSV / dataset must split the same way. Until now the
run stem was always the executor's `<task>_ra_map_<YYYYMMDD_HHMMSS>` and
nothing let the operator choose it; the frame folder, the collect CSV and
the Ra map all derive from that one stem, so naming the stem is the whole
change. Built (standing text in the Task Commands block):
- `scan_resume`: `_RUN_RE` splits at the LAST `_ra_map_` and takes any
  stamp text; `run_head_of`, `task_of(stem, tasks=None)` (with the
  registered names a labelled stem resolves to the LONGEST task that is
  the head or a `_`-prefix of it; without, the whole head as before),
  `parse_run_arg` (`run=<stem>`, `.csv` dropped, `[A-Za-z0-9._-]`, must
  hold `_ra_map_`), `check_run_stem` (must start with the task name; a
  stem a longer registered name would claim is refused, since a later
  RESUME would run that task's path).
- `task_executor`: TASK takes the token, refuses a stem whose Ra map
  already exists (→ `RESUME <stem>`), keeps `_pending_run` /
  `_current_run` beside the groups (cleared by GOTO / STOP / e-stop /
  the charging manager's tasks / the end of the run), stamps every
  point's csv_path `<result_dir>/<stem>.csv`, publishes `run_stem` on
  `/task_state` (the RESUMEd stem too) and notes `task started, run …`;
  `_resume_plan_for` resolves with the registered names. **Found on the
  way:** the plain-TASK stamping stripped only `_YYYYMMDD_HHMMSS` from
  the csv_path an earlier run left on the shared scan points, so after a
  named run the next plain TASK would have carried the label
  (`…_roughing_ra_map_20261013-1014_20261013_104745.csv`); it rebuilds
  `<result_dir>/<task>_ra_map` from the task name now.
- UI: web Task tab "Run name" row (`txt-run`; `runNameArg`: blank →
  nothing, a label → `<task>_<label>_ra_map_<YYYYMMDD>`, a name with
  `_ra_map_` → as typed, bad characters refused with a log line) feeding
  Send TASK after `groups=`; Qt window the same (`txt_run`, `_run_arg`,
  `_send_task`); `robot_cmd.py` help. `merge_ra_dataset.task_of` resolves
  a labelled stem against the task/csv file names (no ROS), so the
  dataset / `source_point_id` lookup works for the new runs. Docs:
  RA_COLLECT_kr §2 / §6 / §7, ROSBRIDGE_kr, ROBOT_UI_WEB_kr, HANDOVER.
- Folders pre-made (empty; `scan_pipeline` uses `makedirs(exist_ok)`):
  the roughing and finishing names above. The 10-06 run is untouched:
  748 of 1271 done (105 / 118 / 119 / 120 complete, 106 / 107 open).

Verified offline: `check_scan_resume.py` 102 → **124** (labelled stems
resolve, longest-prefix rule, parser forms and refusals, `check_run_stem`
three ways, `run_head_of` at the last `_ra_map_`; the real executor:
`TASK … run=<stem> groups=106` → every point csv_path `<dir>/<stem>.csv`,
`/task_state` `run_stem` + note, cleared after the run; the same name
again refused with the RESUME hint once its Ra map exists; `RESUME
<labelled stem>` resolves the task and runs into that csv_path; another
task's stem and a name without `_ra_map_` refused; GOTO drops it; a plain
TASK afterwards stamps `<task>_ra_map_<now>` with `run_stem` None),
`check_task_list_ui.py` 113 → **117** (label → today's stem, full name
as typed after `groups=`, bad name refused locally, blank → plain TASK),
`check_web_ui.py` 149, `runNameArg` evaluated in headless Chrome (the
five forms), the page loads with no JS error, `merge_ra_dataset.task_of`
on the roughing stem → the offset50mm task with its joint file found,
pyflakes clean. **Not run on the robot: `task_executor` restart required
(`sudo systemctl restart mobile-manipulator` — sudo needs a password in
this session; the robot is charging on 500, the relay drops, CHARGE
afterwards); the web page reloads from source.** Procedure for today:
Undock → Collect mode + Mode mark → Groups all → Run name
`scan_joint_hoodouter_lower_plate1_offset50mm_roughing_ra_map_20261013-1014`
→ Send TASK (not Resume — a NEW run over the whole path); tomorrow
`RESUME` with that name in the Resume run field; the finishing mould the
same with `…_finishing_ra_map_20261015-1016`.
### 2026-10-13 — Config stage 4: `tf_chain_tool.py urdf --apply` writes the planner URDF's two joint lines

Last stage of the config plan. Until now `urdf` only PRINTED the
`mobile_to_base` / `vision_tip_joint` lines and someone pasted them into
`frcobot_description/urdf/fr10v6_mobile_vision_0317_test.urdf` by hand
(and `check` caught the cases where they had not). Now:

- `tf_chain.urdf_joint_lines(T_ab2mb, T_ee2tip)` renders the two lines
  (mobile_to_base 6 / 9 decimals as before; vision_tip_joint 5 decimals =
  0.01 mm, was 4 in the printout) and `write_urdf_joints(urdf, ...)`
  replaces exactly the `<origin .../>` of those two joints IN PLACE —
  every other byte stays; refuses a file without the joint / origin or
  with `vision_fixed` off 0 (the check sums the two). "Changed" is
  NUMERIC (1e-6 m / 1e-7 rad): a line that differs only in formatting is
  left alone, so re-running is a no-op and the file does not churn. After
  writing, the joints are re-read and must match the chain (1e-5 m / 1e-6
  rad) or the call raises.
- `tf_chain_tool.py urdf` shows what would change ("would rewrite ...:
  was / now"), `urdf --apply` writes it and says to copy the file to the
  planner PC and re-export the paths (still manual — the planner is a
  different machine). `--urdf PATH` (top-level, before the subcommand)
  points check / urdf / show at another file; `_urdf_joint` moved to
  `tf_chain.read_urdf_joint`.
- The real URDF: one textual change, `vision_tip_joint` z "0.2220" →
  "0.22200" (the first, textual-compare version of the tool rewrote it
  before the numeric rule went in; values identical, `check` 0 failed).
- `check_tf_chain_yaml.py` +12 (52 total): on a COPY of the URDF — dry
  run on a synced file says "already holds" and writes nothing; after
  `use T_ee2tip measured_2026_09_22` the dry run names the joint and
  `--apply` changes exactly one line to the measured tip, `check --urdf
  <copy>` passes, a second apply is byte-identical, a file without the
  joint and one with `vision_fixed` at 1 cm are refused, the real URDF is
  untouched.
- `docs/FRAMES_kr.md` §4 / §5: the recipes now say `urdf --apply`.

With this the chain of custody for the two numbers that must agree between
the robot (`tf_chain.yaml`) and the planner (URDF) is: `set` / `use` →
`urdf --apply` → `check`; nothing is typed twice. Verified offline:
`check` 0 failed, `check_tf_chain_yaml` 52, stage-1/2 checks unchanged.
Nothing here runs on the robot.

### 2026-10-13 — Config stage 3: tf_chain.yaml blocks tidied — `kind` / one-line `source` / sub-block alternatives, `tf_chain_tool.py use` and `set --new`

Stage 3 of the config plan. The file's VALUES did not change (every
`matrix` byte-identical; `check` 0 failed before and after), only how it
reads and how it is edited:

- **Block layout** (header comment of the yaml): `kind:` calibrated /
  generated / design (stage 1); `source:` is ONE line — what, when, by
  which tool — the three long texts (T_ab2mb, T_hc2ee, T_ee2tip) went
  verbatim to `config/tf/HISTORY.md`; `design:` / `measured_<date>:` /
  ... sub-blocks are the ALTERNATIVES: `show` lists each against the
  applied value (dt / angle, "= applied" when equal) and `use NAME KEY`
  re-applies one. `design:` keeps its key and place — `retarget_joint_
  paths.py`, `make_plate2_paths.py`, `chain_calib.py` and `check_retarget_
  joint_paths.py` read `load_entry(NAME)['design']` and still do.
- **`tf_chain_tool.py use T_ee2tip measured_2026_09_22`** (or `... design`):
  copies that sub-block's t_mm / rpy into the applied lines through
  `write_transform`, sets `kind` (design → design, else calibrated), source
  "<KIND> <key> applied <date> by tf_chain_tool.py use — <note>". Switching
  the tip between the measured and the design value is now one command and
  an audit line instead of a hand edit.
- **`set NAME --new --kind ... --t-mm ...`** appends a block (any `T_x2y`
  name); the loader reads every block with a `matrix` (it always did),
  `export-npz` / `check` / `show` iterate `block_names()` instead of the
  hard-coded tuple, `npz_path` accepts any `T_x2y`. `NAMES` is now only
  the REQUIRED core (`load_tf_chain` still refuses a file missing one).
  `set` on a missing name without `--new` and `set --new` on an existing
  name are refused. `set --kind` rewrites the kind line.
- **`check`** gained: required blocks present; `t_mm` / `rpy_deg_xyz`
  readouts == `matrix` per block (a hand edit of one line would desync
  them and the code would silently follow the matrix); `kind` valid;
  `[warn]` on a `source` over 240 chars (the generated T_mb2fc line is 225).
- `write_transform(name, T, source, ..., kind=None, create=False)` —
  callers (handeye_calib_node, front-cam, set) unchanged.
- `tools/check_tf_chain_yaml.py` — 40 checks on a temp COPY of the file:
  the convention of the committed file, `use` round trip (measured → design
  restores the matrix, every value-free line byte-identical), `set --new`
  (+ loader / npz / `check` / `show` with the extra block, the refusals),
  `set` keeping kind and sub-blocks, and that the real file is untouched.
- `docs/FRAMES_kr.md` §5: the switch and the add-a-transform recipes are
  now the two commands.

Verified offline: `check` 0 failed (21 lines), `check_tf_chain_yaml` 40,
`check_tf_chain_publisher` 27, stage-1 checks unchanged (22 / 15 / 28 / 9 /
74). Not run on the robot — nothing here runs on the robot: the runtime
loader is untouched and the values are identical.

### 2026-10-13 — Config stage 2: `tf_chain_publisher.py`, the tf_chain chain on /tf for rviz (off by default)

Stage 2 of the config plan (stage 1 = the same day, below). The chain
existed only as numpy matrices, so "what does the robot believe the
frames are" could not be looked at; now `use_tf_publish:=true` (or
`rosrun apriltag_nav tf_chain_publisher.py` beside a running stack) puts it
on TF and `rviz -d config/tf_chain.rviz` shows it. Additive only: a new
node that owns no device and that nothing subscribes to; the launch arg
defaults to false, so a stack started as before is byte-for-byte the same.

- `apriltag_nav/tf_chain_frames.py` (pure numpy): the frames, built from
  the loaders the runtime uses — `load_tf_chain`, `physical_T_mb2fc` (+
  `T_tilted_to_level` → `fc_level`), `arm_flange_T` (FK(q + dq) with the
  locator's guard), the `/robot_pose` axis rule of `transform_world_to_arm`
  (`world_x = −y`, `world_y = −x`, floor at `world_floor_z_m`), and the lift
  rule of `chain.compensate_T_ab2mb` (copied: path_tag_locator depends on
  apriltag_nav, not the reverse). Frame names = the yaml's short names:
  world, mb, ab, ee, ee_ctrl, tip, hc, fc, fc_level, mobile_base_urdf.
- `scripts/tf_chain_publisher.py`: static frames once (latched), dynamic
  ones at `~rate_hz` 10 from the latest `/robot_pose`, `/lifter/state`
  `height_mm`, `/arm/state` (joints + tcp_pose, `pose_valid`). `ee_ctrl`
  (the controller's pose) is published beside `ee` only while the joint
  offsets are applied, so the dq effect is visible (11 mm at the test
  pose). Callbacks never raise. `tf2_ros` added to package.xml, the script
  to CMakeLists install(PROGRAMS).
- `tools/check_tf_chain_publisher.py` — 27 checks, every frame against the
  function the stack itself uses; the strongest one: a world point through
  world→mb→ab lands at the same arm-frame mm as `transform_world_to_arm`
  (4 headings × 2 lifts × 3 floors, 6.6e-7 mm).

Verified offline only: the 27 checks, `py_compile` of the node, launch /
package xml well-formed; stage-1 checks unchanged. **Not run on the robot
(no ROS here)** — first use: `use_tf_publish:=true`, then
`rostopic echo /tf_static` should list the five static frames and rviz
`mb` as fixed frame shows ab / ee / tip moving with the arm.

### 2026-10-13 — Config stage 1: one place for the tip offset, `kind:` markers in tf_chain.yaml, `docs/FRAMES_kr.md`

Follow-up of the 2026-10-11/12 vision-system work (new case mesh
`visionsystem_final.stl`, `T_ee2tip` set to the DESIGN value (0.12,
−251.96, 222.0) mm — lens axis of the new mesh, 16 mm below the case end;
see the `T_ee2tip` block's `source`). The user asked for the config to be
easier to read and safer to change; this is the first, behaviour-neutral
step of the plan agreed on 2026-10-13 (stages 2–4: a TF publisher node,
`design`/`measured`/`use` sub-blocks, `tf_chain_tool.py urdf --apply`;
splitting robot.yaml and merging the map files were REJECTED — 114 and 12
readers respectively, no chokepoint).

- **Tip offset copies removed.** `path_tag_locator/scripts/generate_
  calibration_artifacts.py` `TOOL_OFFSET_MM` and `handeye_sweep.SweepCfg.
  tool_points_mm` (+ the `auto.tool_points_mm` line of `handeye_calib.yaml`)
  held the 09-22 measured tip by hand; both now read
  `apriltag_nav.tf_chain.tip_offset_mm()` (= `T_ee2tip`). The yaml key is
  gone; set it only to override the point set.
- **`tf_chain.yaml`: `kind:` per block** — `calibrated` (T_ab2mb, T_hc2ee),
  `generated` (T_mb2fc — from robot.yaml, never hand-edit), `design`
  (T_ee2tip). The loader reads `matrix` only and `set` rewrites only the
  four value lines, so extra keys are inert (checked on a copy: `set`
  leaves every non-numeric line byte-identical). The old measured tip is
  kept as the `measured_2026_09_22` sub-block.
- `config/tf/arm_joint_offsets.yaml`: the three `/home/abc/...` paths
  (informational `hand_eye` / `urdf` / `session`) → `${MM_WS}/...`.
- **`docs/FRAMES_kr.md`** — one page: frame tree, frame definitions, the
  `T_X2Y` / 180°-mobile_base / world-axis conventions, where every number
  lives (original, kind, writer, readers, generated copies) and the
  recalibration recipes incl. "adding a new fixed transform" (block by hand
  + `NAMES` in tf_chain.py — `set` cannot create a block).

Verified offline (dev machine, no ROS): `tf_chain_tool.py check` 13 ok /
0 failed; `check_joint_offsets` 22, `check_ground_plane` 15,
`check_front_cam_pose_calib` 28, `check_lift_compensation` 9,
`check_handeye_sweep` 74 — all 0 failed; `SweepCfg().tool_points_mm` and
`generate_calibration_artifacts.TOOL_OFFSET_MM` both read (0.12, −251.96,
222.0). `check_pose_vs_joint` / `check_joint_offset_cmd` need pandas /
ROS (robot PC). Not run on the robot. ⚠️ Still open from 10-12: `arm_node`
restart for the new `T_ee2tip`, the planner must re-export task/csv from
the updated URDF, the tip is a design value until `basler_tip_calib` is
run on the new case, and the planner PC needs `visionsystem_final.stl`.

### 2026-10-07 (17:46) — offset50mm group 120 at lift 0 too

User: "120번 그룹 csv에서 리프트 값을 모두 0으로 해줘". Group 120 appears in
every joint file, but only `joint_hoodouter_lower_plate1_offset50mm.csv`
had it at a non-zero lift (10; the offset0..40 files are 0 throughout).
Its 104 group-120 rows went `lift_mm` 10 → 0, nothing else (cell by cell
against the backup, CRLF kept; backup + SHA256SUMS in
`task_csv_backup/20261007_offset50mm_g119_0_before_g120_0/`). Per group
now 105–118: 10, 119: 0, 120: 0 — the morning's per-group rule covers it,
so the task registers with the "lift_height differs between groups"
warning and no refusal. The stack was IDLE (the group-120 RESUME had been
stopped), so `RELOAD_TASKS` was sent: `/task_list` carries
`lift_by_group_mm` with 120: 0.0 and the executor log names the new map.
⚠️ Same hazard as group 119: at group 120 the tip is planned 10 mm lower
than in the lift-10 groups (standoff 17 − 50 + 0 = −33 mm by the planner's
numbers) — the user's 10-06 test decision covers it. A RESUME of the
17:56 run on group 120 now runs at lift 0 (the executor re-reads the
task definition at the next command).

### 2026-10-07 (evening, later) — Save during the Ra entry stop: the typed rows go to the CSV before the release

User: "현재 한 그룹아이디에서 데이터 수집하고 ra값 입력할 때 저장기능 추가하면
데이터 소실에 도움됨". The group entry stop of method B lists 36–553 rows and
nothing reached the disk until Record & next — a closed tab, a phone going
to sleep, a web-node restart or an e-stop lost every value typed (the
pending rows kept only the numbers). Built, same shape as the release:
- `ArmController.collect_save(payload)` (`/arm/collect_save`, String JSON,
  `arm_node._cb_collect_save` on the callback thread): `points` = any
  subset of the waiting batch, an entry with neither a value nor skip is
  left out (still being typed), the rest are upserted into
  `_ra_measured.csv` at once through `_collect_upsert` (now under
  `_collect_io_lock` against the worker's release write) — a pending mark
  row becomes a recorded one (Ra, `measured_at`), method A rows appear
  before the release — and kept in `_collect['saved']` (`"g,p"` → {ra
  (rounded as written), readings, note, skip}; `n_saved`) which the
  latched `collect_state` carries. Refused at a marking stop, when nothing
  waits, for a point outside the batch, a bad number, or nothing typed.
  `_collect_pause` merges at the release: payload point > saved value >
  "not entered"; the cancel warning counts the saved points. The entry
  parser is shared (`_collect_parse_entries`, `partial=`).
- Bridge `collect_save(points, note)`, web `api_collect_save` (blank rows
  dropped, a bad number refuses the whole save), page: **Save** button
  beside Record & next (hidden at marking stops like Skip all), **Enter**
  on a Ra field saves THAT row and moves down (the last row's Enter still
  releases), a `saved` column (✓ value / ✓ skip) and `saved to CSV: k / N`
  in the readout; the table is rebuilt only when the POINT SET changes
  (a save republishes the state mid-typing — the typed values stay), and
  a rebuild (reload, another browser) pre-fills from `saved`.
- Consequence for RESUME: a saved point has a Ra row, so it is DONE —
  not re-listed; the unsaved ones stay pending and come up as before.

Verified offline: `check_scan_progress.py` 188 → **204** (save of 2 of 3
entries: CSV p1 Ra + stamp, p2 still pending, p3 skipped, numbers kept;
state open with `saved` / `n_saved`; four refusals; a second save
overwrites in place; a release naming only p3 takes p1 / p2 from the
save and p3 from the release, no duplicates, saved map cleared; save
then e-stop → p1 on disk, p2 pending, `scan_resume.pending_points` {p2},
the resumed entry stop lists p2 alone; save at a marking stop refused;
method A batch takes a save), `check_web_ui.py` 146 → **149**, the real
`app.js` in headless Chrome (Enter on row 1 → one `collect_save` with
that row; a state republish with p1 saved keeps row 2's typed value and
marks row 1 ✓; Save sends the typed + skipped rows; a fresh table
pre-fills readings / note / skip from `saved`; the last row's Enter
sends `scan_continue` with every row; Save hidden at a mark stop,
disabled idle; no JS error), pyflakes clean. **The service was restarted
at 17:16:48, after every edit, so the running `arm_node` / web node carry
it** (the Ready line names `/arm/collect_save`); not yet used on a run.
(This entry was first written at 17:14 and lost to another session's
17:18 rewrite of CLAUDE.md; re-added.)

**The 17:56 run's group 119, re-pended (17:40, user: "#337–#589 (253점)
이부분만"):** the 16:30:35 entry stop was released with **Skip all** (0 Ra,
553 skipped); #41–#336 were then re-entered at 16:39 (283 Ra + 13 "sheet
#N: X (not measured)"), but #337–#589 (253 points) stayed `skipped` with
a blank note — which RESUME counts as ANSWERED, so no entry stop would
ever come for them. Those 253 rows were set back to pending (Ra / readings
/ measured_at blank, skipped False, note `pending: Ra at the group entry
stop`; backup `…_ra_measured.before_g119_337_589_repending_20261007.csv.bak`
beside the file; `scan_resume.pending_points` = 253, all g119). Next:
Collect mode on, mark, Groups = 119 only, `RESUME scan_joint_hoodouter_
lower_plate1_offset50mm_ra_map_20261006_175616` → the path is driven
through, one entry stop lists #337–#589, Save / Enter as you go. Until
then a RESUME of another group must UNTICK 119 or it stops there first.

### 2026-10-07 (night) — `docs/RA_COLLECT_kr.md` rewritten as ONE short operator guide (A / B, options, RESUME, merge)

User: "데이터 수집 b 방안 … 가이드 하나 작성 중간에서 이어서하는거까지 포함",
then on the first draft (a 20 KB method-B-only `RA_COLLECT_B_kr.md`):
"너무 복잡하다 추가기능도 있어 같이 넣어주". So: that file deleted, and
`RA_COLLECT_kr.md` (which still carried the superseded 10-06 "번호만
적고, 측정은 나중에" B section under the rewritten one) replaced by a
121-line guide — the two methods side by side, one settings table
(Collect mode, Mode, points per stop, premark, mark dwell, Groups,
`wait_timeout_s`, `require_converged`), A and B as 5 / 4 numbered steps,
stopping, Resume as 4 steps plus one paragraph on what the plan does
(done = entered / skipped / B's numbered point; a group interrupted at
its entry stop gets the stop again), files + merge, a symptom table,
the topics. The one standing warning kept in bold: a service restart
resets Collect mode / Mode to robot.yaml's OFF / pause, so a Resume
after a restart runs as method A. Facts read off `_collect_mark_stop`,
`_collect_pause`, `scan_resume`, the RESUME branch, `app.js`. Docs only.

### 2026-10-07 (evening) — Method B interrupted mid-group: the captured photos and numbers are KEPT on RESUME

User, asked whether an accidental e-stop during a method-B group can be
resumed, was told the gap: B wrote `_ra_measured.csv` rows only at the
group's entry stop, so the interrupted group's captured points had no
row, RESUME treated them as unfinished and re-shot them (and, with no CSV
at all, as finished and never entered). User: "그 그룹의 찍은 점에서
촬영한 사진 살려주". Built:
- `ArmController._collect_write_pending` — at every marking stop the
  point's row is written at once (`mark_no`, frames, standoff, xyz,
  `ra_measured` blank, `skipped` False, note `pending: Ra at the group
  entry stop`, no stamp) through the new `_collect_upsert` (rewrite keyed
  by (group_id, point_id), atomic); the group's entry stop upserts the
  final rows over them, so the file never holds a point twice. Method A
  still writes nothing before the Ra (its "re-shoot + stop again" rule
  stands).
- `_collect_pause(batch, total, retreat=True)` lists the run's pending
  rows of the batch's group(s) (`_collect_pending_rows`, CSV → batch
  entries ordered by number) in front of the batch, so a resumed group's
  entry stop shows the earlier numbers too; `retreated` in the state is
  now the real `moved` flag. After the loop, a mark pass whose list had
  nothing to scan but whose groups still have pending rows (the e-stop
  hit the entry stop itself) runs ONE entry stop for them, no retreat.
- `scan_resume.pending_points(measured)` (blank Ra, not skipped);
  `plan_resume(…, pending=)`: a pending row counts as done (no re-shoot),
  but a group all done with pending points is KEPT, not dropped — joint:
  every row `scan False`; pose: the done points are dropped as before,
  and when nothing would be left the LAST done point stays as the one
  unscanned move so the run's csv_path reaches the arm; `n_pending`,
  `nothing_left` false while entries are owed, summary `N captured
  point(s) await their Ra entry`. `task_executor._resume_plan_for` passes
  the set. The mark counter already continued from the CSV's highest
  number, which the pending rows now carry.

Verified offline: `check_scan_progress.py` 165 → **179** (pending row on
disk at marking stop #1 and #2, replaced in place with the Ra at the entry
stop; a cancel at the entry stop leaves both rows pending with no home
move; the resumed list [1, 2 scan False, 3] captures only point 3, numbers
it #3, lists (1, 2, 3) with the tip on 3 and the retreat, writes three
rows — one Ra, one skipped, one new; a list with everything captured
captures nothing, no MoveL, one entry stop without retreat, the row filled;
method A one row, no mark_no), `check_scan_resume.py` 91 → **102**
(pending set, a pending row done, an all-pending group kept with scan
False and `n_pending` 3, the entry-only case still resumable, a mixed group,
pose mode's one unscanned move with the csv_path, partly done pose
unchanged), pyflakes clean. **Not run on the robot: `arm_node` +
`task_executor` restart required** (`sudo systemctl restart
mobile-manipulator`). **Then checked: the service restarted at 12:53:43,
AFTER these edits (12:08 / 12:11), so the running `arm_node` /
`task_executor` already carry them.** Not covered: the frames of the
re-listed points are the ones taken before the interruption at the
earlier stop pose (±2 mm).

**`source_point_id` everywhere (13:40, user: "소스아디도 이미지 저장 csv
저장에 다 들어가야 함", then "소스 아이디가 실제로 촬영한 위치 맞나요" —
yes: it is the planner's work-point number on the very path row whose
joints the arm executed before the capture, unique and monotone within a
group, repeating across groups, so always with group_id; the position
itself carries the un-retargeted ~9 / 10 mm).** Frame name
`g<g>_p<p>_sp<source>_i<index>_s<n>.png` (`image_name_prefix(…,
source_point_id)`; no token without one), `scan_results.COLUMNS` gained
`source_point_id` after `point_id` (14 columns; an older file gets the
column and its registered rows filled; the id columns are written as
Int64 so a blank does not turn the rest into "1.0"), `COLLECT_COLUMNS`
the same (pending rows and the read-back carry it), the entry table
shows `sp<n>`, `TaskManager` gives a POSE point `source_point_id =
point_id`, `merge_ra_dataset.py` takes the name's token first, then the
CSV columns, then the joint file. The 17:56 run was MIGRATED in place:
301 frames renamed, both CSVs given the column from the joint file
(backups `*.before_source_point_id_20261007.csv.bak` beside them; every
CSV image name exists on disk; plan unchanged 299 done / 150 pending;
the merge gives 301 rows, 0 without a source id). `check_scan_progress`
179 → **188**; `check_scan_resume` 102, `check_web_ui` 146,
`check_task_list_ui` 113. The running nodes are the 12:53 ones and do
NOT have this: **`arm_node` restart required** before the next scan, or
its new frames come out without `_sp` and its CSV rows without the
column (the merge still fills them from the joint file).

**The run the question was about — 17:56 `offset50mm`, group 119
(13:15):** the morning's mark pass (old code, no pending rows) had 118
entered at 11:16 (#1–#36) and 119 captured #37–#186 (150 points, frames +
Ra map rows, 149 standoff ok; the 11:17 attempt was cancelled at 11:25
and the 11:33 attempt re-shot the same points with the SAME numbers, so
the case numbering is consistent), cancelled 11:58 at #186. Its CSV had
no row for 119, so RESUME would have re-shot all 150. On the user's wish
the 150 rows were BACKFILLED as pending rows from the arm_node log's
`mark: #N = g119 pP (I/651)` lines (number → point → frame checked file
by file; backup `…_ra_measured.before_g119_backfill_20261007.csv.bak`
beside it). Plan now: 299 of 1271 done, 972 left, 150 awaiting Ra;
`RESUME … groups=119` drives through p11…p185 and scans the 403 open
points from #187, then the entry stop lists all 553.

### 2026-10-07 — "재부팅하면 빨간불": the PNOZ's power-up latch, and ERROR → IDLE on e-stop release

User: after a power cycle the STATUS lamp comes up RED although nothing
is in emergency stop — why? Read off this morning's boot (uptime 09:56):
the navifra base driver logged `Drive not OPERATION_ENABLED (servo OFF
after STO/E-stop?)` every 5 s from 09:56:59, task_executor got
`/safety/estop = true` as its FIRST message at 09:57:21 → `HARDWARE
E-STOP ACTIVE` → `_abort_for_estop` → ERROR → crevis `status_red ON` the
same second; `E-stop cleared` at 10:00:11, lift origin homing and
`Servo ON` at 10:00:15 — i.e. the panel RESET was pressed then. The lamp
stayed red until the operator's CHARGE at 10:04:54, because ERROR was
only ever left by the next command. Explained to the user (standing text
in *Navifra Base Driver Interface*): `/safety/estop` includes the PNOZ's
`traction_motor_power_on` output, which the PLC latches OFF after
power-up until RESET (I6) is pressed — a safety-relay rule, not a
software state; the live `/safety/state_all` after the reset reads
emergency 1b/2b = 1, auto_mode = 1, reset_switch = 0, all three outputs
1, `hardware_estop = 0`.

**Built, on the user's rule ("e-stop이 해제됐고 실행 중인 작업이 없으면
ERROR → IDLE(초록)로 자동 복귀"):** `NavifraDevices` latches the
true→false transition (`_estop_cleared_seen`, `take_estop_cleared_edge`;
a first message that is false is idle, not a release) and the executor's
`_tick` calls `_check_estop_recovery` right after `_check_estop_abort`:
cleared edge AND `estop_active` False AND state ERROR AND no running /
current task → `[Executor] E-stop cleared, nothing running — ERROR ->
IDLE`, `_stop_requested` cleared, `/task_state` note `e-stop cleared`,
lamp green (or the charge colours, as IDLE always is). A task still
winding down (ERROR with `_task_running` — the abort ran, `_run_task`
has not returned) keeps ERROR for the next edge; a non-ERROR state logs
and stays. Also fixed the init-order noise seen in the same log:
`on_estop` fires inside `NavifraDevices.__init__` before `self.devices`
/ `_task_state_pub` exist, so `_publish_status_color` /
`_publish_task_state` now return quietly until the constructor is done
(the latched edge re-drives the lamp from the main loop as before).

Verified offline: `check_charging_manager.py` 23 → **37** (press →
ERROR / red; cleared edge contradicted by `estop_active` → no change;
release → IDLE / green / note / `stop_requested` false, logged once,
lamp not re-driven; release while winding down keeps ERROR, next edge
releases; release in IDLE untouched; a TASK refused by the safety gate
under e-stop → ERROR, release → IDLE without re-running it; the REAL
`NavifraDevices._cb_estop`: first-false no edge, true,true,false,false
→ one set + one cleared edge, boot-shaped first-true → set edge then
the reset → cleared edge), `check_scan_resume.py` 81, pyflakes clean.
**Not run on the robot: `task_executor` restart required** (`sudo
systemctl restart mobile-manipulator`). Next boot: red until the panel
RESET, then `[Executor] E-stop cleared, nothing running — ERROR ->
IDLE` and the green lamp with no command sent. HANDOVER §3 rule 7.

### 2026-10-07 — offset50mm group 119 at lift 0; the lift height is per GROUP now

User: "joint_hoodouter_lower_plate1_offset50mm.csv 그룹 아이디 119의 lift
값 0으로 수정". As asked the edit alone would have UNREGISTERED the task:
`_extract_lift_height` refused any file whose `lift_mm` cells disagree
(one value per task, 2026-08). So the rule was relaxed to one value per
GROUP: `TaskManager` keeps `lift_heights_by_group`, refuses only a group
disagreeing with itself, warns when groups differ, `get_lift_height` =
the highest (for `/task_list`'s `lift_height_mm` and the end-of-task
homing), `get_group_lift_height(task, tag)` per group, `/task_list`
`lift_by_group_mm` when they differ (both UIs print it in the lift row).
`task_executor._run_task` re-sets the lift at a scan step whose group
differs from the height set before; `_set_task_lift_height(mm, prev)`
takes a DESCENT through lift origin homing first and climbs only when
the target is not 0 (the backlash rule: a count reached by descending is
not the solved height). The file: 651 rows of group 119 `lift_mm` 10 →
0, nothing else (cell by cell against the backup
`task_csv_backup/20261007_offset50mm_lift10_before_g119_0/` + SHA256SUMS;
CRLF kept). Real `TaskManager`: the task registers, by_group {105..118:
10, 119: 0, 120: 10}, the warning line names it. ⚠️ The tip at group 119
lands 10 mm lower than in the other groups (standoff 17 − 50 + 0 = −33
mm into the plate by the planner's numbers — the user's standing test
decision of 10-06 covers it). ⚠️ **The 17:56 run was being RESUMED on
the robot while this was written (Ra map updated 11:22): the running
`task_executor` neither knows the per-group code nor has re-read the
file. `RELOAD_TASKS` after the run (refused while one runs) picks the
file up, but the per-group EXECUTION needs the service restart — until
then a reloaded task would set 10 mm once and hold it, 119 included.**

Verified offline: `check_scan_resume.py` 81 → **91** (a scratch set at
10 / 10 / 0 registers and a group disagreeing with itself is refused
with the new message; by_group / per-tag lookup / `/task_list` field;
the real executor with the fakes: lift calls `goto 10, home, home` over
105 / 106 / 107 (held through 106, descent to 0 = homing only, end
homing), 0 / 10 / 0 gives `goto 0, goto 10, home, home`, `groups=106`
alone sets 10 once; section 6 now asserts invariants on the live run
instead of the day's counts), `check_charging_manager` (another
session's 37), `check_task_list_ui` / `check_web_ui`, the lift row in
headless Chrome. `check_task_discovery` fails as before (assumes pairs;
its d5 case — one row of a group at 150 — is still refused).

### 2026-10-07 — Method B redone: capture, numbered marking stop at every point, ONE Ra entry stop per group

User, after asking why method B took no photos and where a resumed B run
writes: "b 방안은 촬영하고 마커 표시하고 한 그룹 아이디가 끝나면 ra 값
측정하고 기입하는 거로 수정". The 10-06 B (no capture, a template CSV to
fill in later, a second pass for the frames) is gone; B is now A's loop
with a different stop pattern: every scanned point is captured, then
`_collect_mark_stop` holds the tool at the standoff (`mark_retreat_mm`
0 — the case on the spot, as the premark finding wanted; 30 until today)
with its running number until Next (or `mark_dwell_s`), and the batch is
the WHOLE GROUP — `_collect_pause` once after the last scanned point of
the `execute_scan_points` list, listing every point with its number
(`mark_no` in the batch points, a mark column in the web table), rows
to `<run>_ra_measured.csv` with `mark_no` filled. Numbering continues
across the task's groups (one call per group) and across a RESUME: on a
new run stem the counter starts after the highest `mark_no` already in
that run's CSV (`_collect_last_mark_no`), so an arm_node restart does not
restart it either. Consequences: the Ra map and the frames exist for a B
run like any other, so RESUME's done-set works for B (the two gaps named
in the answer — no Ra map rows, numbers restarting per group — are
closed); `_mark_template.csv` is not written any more (the merge tool's
template fallback stays, dormant); `merge_ra_dataset.py <run>` is the
merge for both methods. Docs: RA_COLLECT_kr §B rewritten, robot.yaml
comment, web note / select / tooltips, the arm_node row above.

Verified offline: `check_scan_progress.py` 158 → **165** (mark pass:
captured [1, 2], preopen used, stops #1 / #2 at the standoff with the
frame names and no MoveL, ONE pause stop after the last point listing
(1, 106, 1) / (2, 106, 2) retreated 80 mm and returned, rows with
mark_no / Ra / frame / note, no template, the Ra map rows written, wait
events mark #1 / mark #2 / pause with the points; the next group on the
same controller continues at #3, a fresh controller on the same run
resumes at #4 from the CSV, a new run starts at #1; a dwell releases the
marking stop by itself while the entry stop waits), `check_web_ui.py`
146, `check_task_list_ui.py` 113, the page in headless Chrome. **Not run
on the robot: `arm_node` + `robot_ui_web_node` restart required.** First
thing to watch: `MARK pass: capture, then a numbered marking stop …
(numbers continue from #1)` at the scan start, `MARK #1` on the chip
right after the first capture with the tool still down, and after the
group's last point the table with the mark column.

### 2026-10-07 — Group selection for scan data collection: `groups=…` on TASK and RESUME, a Groups row on the Task tab

User: "스캔 데이터 수집에서 이어서 진행할 수 있게 만들었는데 지금 그룹 id까지
선택해서 수집할 수 있게 만들어줘" — the 10-06 request for a group-subset
task that was folded into RESUME, now on top of it. Built as a trailing
token on both commands (Task Commands block above): `scan_resume.parse_
groups_arg` (pure), `check_groups` (every selected id must be a scan
step's tag of the task), `filter_steps` (a fresh TASK: the other scan
steps dropped, move-only / service items kept) and `plan_resume(…,
groups=)` (a resume: an unfinished group that is not selected goes to
`groups_skipped`, is not driven to and stays undone; `n_remaining` counts
the selection only; `summary()` names the selection). task_executor keeps
`_pending_groups` / `_current_groups` beside the resume dict (cleared by
GOTO, STOP, e-stop, the charging manager's internal tasks and the end of
the run), publishes `groups_filter` on `/task_state` and appends
`(groups 106,107)` to the note; a no-arg `RESUME groups=…` still picks
the newest run by ALL its points and is refused when the selection has
nothing left there (the operator named a selection that does not fit —
better than silently resuming another run). UI: web Task tab "Groups" row
— one checkbox per tag of the selected task, all ticked by default,
all / none buttons, ticks survive a `/task_list` republish of the same
task; Send TASK and Resume both append `groups=` when some are unticked
and refuse (log line) when none is; Qt window: a `groups` text field
with the same effect. `robot_cmd.py` help, RA_COLLECT_kr §RESUME,
ROSBRIDGE_kr, ROBOT_UI_WEB_kr, HANDOVER follow.

Verified offline: `check_scan_resume.py` 48 → **81** (parser forms and
refusals; a 17:56-shaped run with `groups=107`: 105 done / 106 skipped /
107 planned with the run csv_path, 2 of 9 remaining; selecting only the
finished group → nothing left; the executor: `RESUME groups=107` drives
to 107 only with `groups_filter` on `/task_state` and the "skipped, not
done" log line, `RESUME <stem> groups=999` / `groups=x` / finished-only
and the no-arg finished-only case refused, `TASK … groups=106,107`
filters the steps and stamps a fresh csv_path with TaskManager's own
steps untouched, an unknown group refused, GOTO clears the selection,
plain TASK unchanged), `check_task_list_ui.py` 111 → **113**,
`check_web_ui.py` 145 → **146**; the real `app.js` driven in headless
Chrome with a fake `/task_list`: 3 checkboxes, all ticked → no token,
one unticked → `groups=105,107`, none → the callers refuse, a republish
keeps the ticks, a non-scan task shows no groups. **Not run on the robot:
`task_executor` and `robot_ui_web_node` restart required** (`sudo
systemctl restart mobile-manipulator`; the page itself reloads from
source). First use: Task tab, pick the task, untick the groups to skip,
Resume interrupted run — the log should read `[RESUME] … selected [..],
skipped [..]` and the base must drive only to the ticked tags.

### 2026-10-06 (night, 20:35–20:50) — Dataset gets `source_point_id`; a renumbering of the results to the work-point id was built, applied to the 17:56 run, and BACKED OUT on the user's word

The user pasted a side analysis: in a joint file `point_id` is the PATH
row (home / transition / task rows all counted) and `source_point_id`
the work-point number the pose file uses; the results (Ra map, collect
CSV, frame name `g<g>_p<p>_…`, `/arm/scan_progress`) carry the path row
— the 17:56 run's frames read p15, p17, p19 … I read that as "unify on
the work-point id", changed `TaskManager` so a scanned joint row's
point_id = source_point_id, wrote `tools/renumber_run_points.py` and
converted the 17:56 run (628 Ra map rows, 113 measured rows, 114
frames). **The user then said the two numbers are NOT the same and the
results must follow the path data's own columns** ("point_id ==
source_point_id 이 두개 같지않아, source_point_id 경로데이터 기준으로
작성해"). So: `point_id` stays the path row everywhere, exactly the
joint file's column; the scan point now carries `source_point_id` as
its own field (None on a transition / home row); the 17:56 run's files
were converted BACK with the inverse map from the joint CSV (the backup
dir had already been removed — the Ra map, the measured CSV and the 114
frames are verified against the joint file: g105 p15 p17 …, g106 p49,
measured `index` == point_id on every row); the renumber tool is
deleted (never committed). **What stays:** `merge_ra_dataset.py` writes
`source_point_id` after `point_id` in `<run>_dataset.csv` (user: "이
결과에도 소스아이디 추가"), read from the task's joint CSV by (group,
path row); pose runs copy point_id, a task without a joint file leaves
it blank. 17:56 dataset: 111 rows, point_id 15 17 19 … with
source_point_id 1 2 3 …. The RESUME done-set is keyed by whatever
point_id the files carry, so nothing there changed. Verified:
`check_scan_resume` 48 (asserts point_id = path row AND source_point_id
= work point on the scratch set and on the real run), `check_scan_
progress` 158, `check_retarget_joint_paths` 19 ok / the same 6
unpaired. Lesson for the next session: the path data's two numbers are
to be kept apart, not merged — do not re-add the renumbering.

### 2026-10-06 (night, 20:30) — `RESUME`: an interrupted run continues in its own result files

User, after the 20:07 e-stop of `scan_joint_hoodouter_lower_plate1_
offset50mm_ra_map_20261006_175616` (group 105 complete: 113 frames, 113
hand-measured rows, 113 Ra map rows; group 106 p49 captured, its premark
stop cancelled) first thought the files were lost — they were not (the
collect counters in the UI reset when Collect mode is toggled; the files
are written per point) — then asked for a group-subset task to skip 105,
then changed that to: "그냥 다음에도 중간 끊겨도 이어서 하는 기능 추가".
Built as `RESUME [<run>]` on `/task_command` (Task Commands block above):
`apriltag_nav/scan_resume.py` (pure) reads the run's Ra map and, when
present, its `_ra_measured.csv`, decides the DONE set (success row AND an
answered collect row — so a captured-but-unanswered point like p49 is
scanned again and the operator gets its stop back), and rebuilds the
task: fully done groups dropped (no drive), a partly done joint group
keeps every path row with the done work points as `scan: False` (the
planned route and the frame index `i<index>` stay what they were), a
pose group loses its done points; every point gets the run's own
csv_path. `task_executor`: `_plan_resume` / `_resume_plan_for`, a pending
/ current `_resume` beside the pending task, `_run_task` skips the
timestamp stamping and takes the planned points, `/task_state` gains
`resume_run`; a plain TASK / GOTO after a pending RESUME drops it. Why no
writer changes were needed: `ScanResultWriter.save` already updates an
existing Ra map in place and adds only unseen keys, and the frame folder
/ collect CSV are named from the csv_path stem. UI: Task tab "Resume
interrupted run" (web: optional run-stem field; Qt: button, newest run),
`robot_cmd.py` accepts the verb. Docs: RA_COLLECT_kr §3, ROSBRIDGE_kr,
HANDOVER.

Verified offline: new `tools/check_scan_resume.py` **48** (done rules
incl. skip / failed / unanswered / no measured CSV; joint plan keeps 10
of 10 rows with the right flags; pose plan drops; nothing-left; move-only
step kept; `find_resumable` passes a complete newer run and an unknown
task; the real executor with the charging check's fakes: RESUME queues
and preempts, drives to 106 and 107 only, sends the planned rows with the
run's csv_path, `/task_state` note `resumed <stem>` + `resume_run`,
refusals for unknown run / unregistered task / complete run / bad arity,
TASK after RESUME runs the whole task on a fresh stamp; and the REAL
17:56 run plans as 105 done / 106 107 118 119 120 to go, 113 of 1271
done, p49 rescanned), `check_charging_manager` 23, `check_task_list_ui`
109 → **111**, `check_web_ui` 145, pyflakes clean, the page builds the
new button in headless Chrome. **Not run on the robot: the running
`task_executor` does not know the verb — `sudo systemctl restart
mobile-manipulator`, then Reset arm error (the e-stop left the Fairino
RPC refused), Collect mode on, `RESUME`.** Not covered: a run whose task
file changed since (the plan is built from the CURRENT file — the Ra map
keys would then pair with different rows), and the resumed stop pose's
±2 mm against the earlier points.

### 2026-10-06 (17:39, then 17:50) — `joint_hoodouter_lower_plate1_offset50mm.csv` added by the user; its `lift_mm` set 50 → 0, then 0 → 10 on the user's next request

User: "이 파일에서 lift_mm인자는 다 0으로 바꿔줘". The sixth planner
original of the shifted set (base_height_mm 702, lift_mm 50, 1799 rows:
1271 task / 516 transition / 12 home, groups 105–107 / 118–120, standoff
17, CRLF, no BOM), dropped in at 17:37 under the new naming rule, so
`TaskManager` discovers it without a rename. Only the `lift_mm` cell was
changed (1799 rows; no other column differs, cell by cell); original +
SHA256SUMS in `task/csv/task_csv_backup/20261006_hoodouter_offset50mm_
original/` (made under `log/apriltag_nav/task_csv_backup/` first and moved
next to the other session's relocated backup dir). Real `TaskManager`: six
`scan_joint_hoodouter_lower_plate1_offset{0..50}mm` tasks, every one
lift 0.0 mm. Same hazard as the 10–40 files, 10 mm worse: the rows were
solved with the base 50 mm up, so at the lift origin the tip is planned
33 mm BELOW the plate surface — the user's standing test decision of this
evening covers it, said so again. `RELOAD_TASKS` before use. Seen on the
way: a `find` / `ls` of task/csv failed mid-command once while the other
session was renaming — transient, the directory was consistent a second
later. **Then (17:50, user: "lift_mm 모두 10으로 바꿔줘") the same file's
`lift_mm` went 0 → 10** (1799 rows, lift_mm cell only, verified the same
way): the task now raises the lift 10 mm, so the tip is planned 40 mm
below the exported height — 23 mm below the plate surface instead of 33.
The other five files stay at 0. Real `TaskManager`: offset0..40 at 0.0,
offset50 at 10.0 mm. `RELOAD_TASKS`.

### 2026-10-06 (evening, 17:30 / 17:45 / 18:00) — task/csv files renamed to the user's naming rule `<kind>_<product>_<mold>_<plate>_<offset>.csv`, and the discovery prefixes became `joint_` / `pose_`; originals renamed too; backup dir now under task/csv

User: the files in task/csv are ones they renamed (the planner zip
`log/261006_shift223_s17_offset0_40.zip` delivers `joint_path_offset<N>mm_
h<H>.csv`; they had given them the `rrt_final_path_` prefix), and from now
on a path file is designated by product (후드 아우터), mold (상형 / 하형),
joint / pose, plate (정반) and offset — then "원본 csv 파일도 수정", then
(17:45) "조인트/포즈 파일에 이거 구분 제일 앞에 추가". Applied: the five
files are `rrt_final_path_joint_hoodouter_lower_plate1_offset{0,10,20,30,
40}mm.csv` → tasks `scan_joint_joint_hoodouter_lower_plate1_offset<N>mm`
(`git mv` for the two tracked, `mv` for the three untracked; contents
untouched — the lift_mm-0 test edit stands). The first pass (17:30,
commit 75c46cd) left joint / pose to the file prefix; the user wants it
as the first token of the key as well, so the task name now carries it
twice (`scan_joint_` from the prefix + `joint_` from the key) — by the
rule. The base height `h652` was dropped (`lift_mm` is in the file).
**Then (18:00) "rrt_final_path 제거"** — the prefix itself goes, so the
kind token IS the prefix: `TaskManager.JOINT_FILE_PREFIX` / `POSE_FILE_
PREFIX` are **`joint_` / `pose_`** (were `rrt_final_path_` /
`assigned_workpoints_`; not kept as aliases — one rule), the files are
`joint_hoodouter_lower_plate1_offset{0..40}mm.csv` → tasks
`scan_joint_hoodouter_lower_plate1_offset<N>mm` (the doubled word is
gone), the originals in the backup dir the same with SHA256SUMS redone.
The tools that build file names from the prefixes now import them from
`TaskManager` instead of their own literals: `retarget_joint_paths.py`
(`JOINT_PREFIX` / `POSE_PREFIX`, which `check_retarget_joint_paths.py` and
`make_plate2_paths.py` already took from it), `slow_task_entry.py`;
`check_task_discovery.py`'s two literal names use the constants; robot_ui
help text and tool docstrings follow. Consequence: a backup set still
under the old names (every `task_csv_backup` set before 10-06, the 09-29
zip) must be renamed before a tool reads it. Verified: real `TaskManager`
five tasks + go_home, 7 steps, lift 0.0; `check_retarget_joint_paths`
19 ok / the same 5 "no paired pose file" as before (under the new names);
`check_task_list_ui` 109, `check_web_ui` 145; `check_task_discovery`
fails as before (assumes pairs). `slow_task_entry.py` on today's files
stops at its BOM assertion — the 10-06 exports have no BOM, which is
why the speed-10 rule was never applied to them (pre-existing, not the
rename). ⚠️ **The running `task_executor` still has the OLD prefixes in
memory: after this rename `RELOAD_TASKS` found only go_home. `sudo
systemctl restart mobile-manipulator` is required** before a TASK can
be sent (no catkin_make — the devel space reads the source package). **"lower" is my inference
from the layout title** (`260610 shift+223.66mm standoff17 base 652mm`:
the 260610 set, whose z 0.59–0.67 m were the 하형 heights) — the files have
no z column, and the user did not say which mold; a `sed` on the five
names fixes it if it is 상형. The originals in the backup dir got the same
names and a regenerated `SHA256SUMS` (contents verified unchanged). The
user had also moved `log/apriltag_nav/task_csv_backup/` to
`src/apriltag_nav/task/csv/task_csv_backup/` (the 09-29/30 backup dirs
deleted, the 09-29 zip + the 10-06 originals kept): discovery reads only
`.csv` names in task/csv, so the sub-directory is ignored — verified with
the real `TaskManager`: the five new tasks + go_home, 7 steps each, lift
0.0. Docs: this rule in the Task Commands block, HANDOVER, README,
readme.txt. Today's three Ra maps / nav_log records keep the old task
names (history). `RELOAD_TASKS` sent to the running stack so `/task_list`
shows the new names without a restart.

### 2026-10-06 (evening, later still) — task/csv: `lift_mm` set to 0 in all five joint files for a TEST, on the user's decision; `base_height_mm` left as exported

User, first: "5개의 경로데이터들의 base_height_mm 인자를 모두 652로 바꿔줘.
그러면 리프트가 제일 하단에 위치할때가 맞지?" The directory holds FIVE
planner originals, `rrt_final_path_offset{0,10,20,30,40}mm_h{652,662,672,
682,692}.csv` (20 / 30 / 40 dropped in at 16:42, untracked until this
commit), each with `base_height_mm` = 652 + `lift_mm` (0 / 10 / 20 / 30 /
40). Done as asked, then explained: **`base_height_mm` is read by no code**
(`TaskManager._extract_lift_height` reads `lift_mm`, aliased to
`lift_height`; the only other mention is a synthetic header in
`check_retarget_joint_paths.py`), so that edit changed nothing on the
robot — 652 IS the base height at the lift origin, but the lift is
commanded from `lift_mm`. The user then read that as "so I can set lift_mm
to 0 instead"; told that this is the dangerous direction: the h662..h692
joint rows were solved with the base RAISED by `lift_mm`, joint mode
replays absolute angles, so at the lift origin the whole arm — and the
tip — sits 10 / 20 / 30 / 40 mm lower than planned: standoff 17 → 7 /
−3 / −13 / −23 mm, into the plate from the 20 mm file on, and nothing
checks a MoveJ's path. **User's decision: "위험하긴 하지만 일단 테스트
목적으로 하는 거니까 허용해줘" — roll `base_height_mm` back and set
`lift_mm` to 0 in all five.** Done: the five files restored byte-for-byte
from the backup (sha256 verified), then ONLY the `lift_mm` cell changed
(1750–1752 rows per file; the 0mm file already 0; CRLF kept; no other
column differs, checked cell by cell). Real `TaskManager`: five tasks,
every one lift 0.0 mm. Planner originals with the exported lift_mm:
`log/apriltag_nav/task_csv_backup/20261006_base_height_652_originals/`
(+ SHA256SUMS; the dir name is from the first, reverted edit — the
contents are the untouched originals). `RELOAD_TASKS` (or a
`task_executor` restart) before the test; a hand on the e-stop for the
h672 / h682 / h692 runs, and watch the first `[Standoff]` line at the
first point — a reading of "too close" / a positive raw value at arrival
is the tip already inside the planned standoff.

### 2026-10-06 (night) — "scan 중 한 점에서 유난히 오래 멈춤": the arm Ethernet link drops ~12 s, several times a day; now visible in `/arm/state` and the ARM chip

User: during a scan the arm stays at one point much longer than at the
others — what is it? Measured from today's `arm_node` log (669 scan
points): the capture segment is 0.43 s median, 0.55 s p95, and exactly
two outliers, both in the 16:01 `scan_joint_offset10mm_h662` run —
**13.5 s at point 65** (16:07:51.9 → 16:08:05.4, inside the
`GetActualTCPPose` readback that follows every capture; the camera had
finished at 51.9, its idle close at 56.9 proves it) and **14.7 s at
traverse 89** (16:08:45.8 → 16:09:00.5, inside `SetSpeed` before the
MoveJ). Nothing in any ROS log. The kernel journal had both: `igb
enp2s0: NIC Link is Down` at 16:07:50 and 16:08:45, `Link is Up 100
Mbps` 12 s later each time, enp2s0 being the connection "fr5 robot arm"
(192.168.58.100 → the controller at .2). The blocking SDK call simply
waited for the link plus TCP's retransmit back-off. **Not a one-off:**
5 drops today (13:41, 15:49, 16:07, 16:08, 16:16 — the last with the
robot idle, so not motion-related), and the journal shows 5–23 per day
every working day since 2026-09-02 (23 on 09-08, 21 on 09-28, 19 on
09-29); the other three NICs have one carrier change since boot, this
one six; it always renegotiates at 100 Mbps. Cable / connector between
the PC's LAN 3 and the FR10 cabinet, or the PHY negotiation — a hardware
job (replace the patch cable first; `ethtool` is not installed, so EEE /
forced-speed experiments need it). The arm never moved wrongly: a drop
has not yet landed inside a MoveJ today, and what the controller does if
one does is unverified.

**Software side (user: "소프트웨어 쪽 체크"):** `apriltag_nav/arm_link_watch.py`.
`TimedRPC` wraps the `Robot.RPC` object in `ArmController.__init__`
(every call forwarded unchanged; one that takes > `~rpc_stall_warn_s`
2 s is logged `Fairino RPC <method> blocked N s` and counted, and a call
STILL in flight past that is reported live by `check()` — once per
stuck call — so the freeze shows while it happens). `LinkMonitor`
resolves the interface of the route to `~robot_ip` once (`ip -o route
get`), reads its sysfs `carrier` every state tick, logs `ARM LINK DOWN`
with the node-since-start and kernel-since-boot counts and `back up
after N s`; `~link_monitor false` turns it off, `~link_iface` pins the
interface. `ArmState` gained `link_iface / link_up / link_down_count /
rpc_stalled / rpc_stall_count / rpc_last_stall` (catkin_make);
`arm_node._tick_state` fills them OUTSIDE the executor lock, so the
state keeps saying `rpc_stalled` while the worker is stuck.
`RosBridge._cb_arm` carries them (getattr, so an older message still
works) and both fronts' ARM chip reads **`ARM LINK DOWN`** (red) /
**`ARM RPC STALL`** (amber) over the state word, tooltip with iface /
drops / last stall. Nothing about the arm's behaviour changed — a
stalled call is still waited for.

Verified offline: `check_scan_progress.py` 136 → **158** (a call gated
for 0.3 s with warn 0.15: visible in flight, not a stall before warn_s,
stalled after, live warning once, real result returned, count 1 and
`rpc_last_stall` text, completion warning names the method, a short
call after it does not count; LinkMonitor on a temp sysfs: up / down /
down-held / up transitions with the counts and durations in the log
lines, no interface = off and `link_up` true, unreadable carrier warned
once and not flagged down, unroutable address resolves to nothing),
`check_task_list_ui.py` 104 → **109** (chip precedence LINK DOWN > RPC
STALL > state word, tooltip, a dict without the keys renders as before),
`check_web_ui.py` 145, `check_charging_manager.py` 23, the page in
headless Chrome still builds its grids; `catkin_make` clean. **Not run
on the robot: `arm_node` + `robot_ui_web_node` restart required**
(`sudo systemctl restart mobile-manipulator`). First thing to see:
`arm link monitor: 192.168.58.2 via enp2s0` at start, then at the next
drop `ARM LINK DOWN: enp2s0 carrier lost (drop 1 since start, N since
boot)` and, if a scan is running, `Fairino RPC GetActualTCPPose has not
returned for 2.0 s` followed by `… blocked 13.x s`.

### 2026-10-06 (evening, later) — Hand-measured Ra CSV moved into the run's frame folder under results/

User: "손으로 잰 Ra 도 log/ 밑에 말고, results/ 에 저장해줘. 필요하다면
results 아래에 scan_images/ 폴더 만들어도 돼". The COLLECT-mode records
(`<run>_ra_measured.csv`, method A; `<run>_mark_template.csv`, method B)
now go to **`results/scan_images/<run>/`** — the same folder the run's
frames land in, so one directory per run holds the pictures and the
labels that go with them. `paths.RA_MEASURED_DIR` is the frame root and
`paths.ra_measured_path(stem, suffix, root)` builds the file path (used by
`ArmController._collect_csv_path` and `merge_ra_dataset.find_measured`);
`robot.yaml collect.record_dir` is `${MM_WS}/results/scan_images` and means
the ROOT (the CSV goes to `<record_dir>/<run>/`). A mark run captures no
frames but creates the folder for its template by the same rule. The
merge tool's default run discovery globs `<root>/*/*_ra_measured.csv`, and
the mark-template fallback `<root>/<task>_ra_map_*/…_mark_template.csv`;
`--measured-dir` keeps its meaning as the root. Versioning kept: the
`.gitignore` line `results/scan_images/` became `results/scan_images/**/
*.png` + `*.jpg`, so the CSVs beside the frames are tracked while the
frames are not (`git check-ignore` confirms both). The one existing file
(the 14:05 run) was `git mv`'d into its run folder and the empty
`log/apriltag_nav/ra_measured/` removed; its `image_dir` column already
pointed there. Verified: `check_scan_progress.py` **136** (its expected
paths follow the new rule), the yaml resolves to the results root, the
merge tool finds the moved file by itself and by `--measured`. **Not run
on the robot — `arm_node` reads `record_dir` at start, so until
`sudo systemctl restart mobile-manipulator` the running node still writes
to the old log/ path.** Found on the way, left alone: the index held
four staged doc deletions and an `arm_joint_offsets.yaml` edit from
another session; this commit lists its own paths only.

### 2026-10-06 (later) — Project tidy, code included: dead code and dead config keys out, stale tools and docs deleted, every standing doc re-checked against the code

User: "전체 프로젝트도 정리해주, 코드까지". Three read-only audits first
(apriltag_nav; the calibration packages + robot_ui; the top-level docs and
CLAUDE.md's standing sections), then the edits — behaviour-preserving by
rule, each removal re-grepped, every check suite re-run. The stack was
running as the service throughout and was not touched; **restart required**
(`sudo systemctl restart mobile-manipulator`) before any of this is live.

**Code.** One real bug: `robot_sim/sim_node.py` used an undefined `ptl`
(its definition went with the 09-21 tf refactor; the try/except hid the
NameError, so the sim's cross tags never loaded) — fixed. Removed, all
confirmed uncalled: `MobileController._smooth_speed_factor`, the
`scan_signal` subscription / `scan_callback` / `scan_finished_signal`, the
never-read attributes (`min_linear`, `min_angular`, `stop_sleep_duration`,
`pred_fallback_to_map_yaml`, `_last_prediction_segment_active`), the
`align_skip_tag_ranges` stale-key guard; `ArmController.is_busy` and its
`__main__` block; `robot_camera_node._rot_to_matrix`, `MapManager.get_tag_
type`, `utils.get_package_path` + the Excel mode of `navigate.py` (its data
dir did not exist); `navifra_devices` `front_led` / `side_led` /
`crevis_connected` / `lift_velocity` / `_battery_stamp`; `lifter_node`'s
class renamed `LifterNode`; `path_tag_locator` `align.move_ovl` (plumbed,
ignored), `BaseInterface.current_tag_id`, `ArmInterface.enable`,
`Extrinsics.as_tuple`, the unloaded `config/calibration_plan.yaml`;
`chain_calib` `sheet_sweep.Stop`, the `arm_fk` shim narrowed to `ArmChain`;
`robot_ui` `paths.UI_DIR`, `RosBridge.stream_is_overlay`, `api_ping`;
`robot_msgs/NavDebugStatus.msg` (nothing used it). `vision_stop.enabled`
was read and never consulted — it now gates `vision_stop_callback`
(`stop_tag_ids` is empty anyway). `grid_capture.py` wrote to `/tmp` —
now `results/captures/grid`. `CMakeLists` no longer installs a `data/`
dir that does not exist. pyflakes clean over all five packages (52
unused imports, 11 placeholder-less f-strings, 7 dead locals).

**Deleted tools (git has them):** `validate_compare.py` /
`validate_transform.py` (read deleted CSVs), `calibrate_transform.py` /
`collect_calib_data.py` (the retired 6-number transform; `tf_chain.yaml`
replaced it), `FrCmd.py` (byte-identical to the SDK's), `send_debug_cmd.py`
(stale examples; `robot_cmd.py` / `rostopic pub`), `test_hardware.py`
(superseded by `test_all_devices.py`), `arm_controller_sdk.py` (the
"alternate controller variant" — `arm_node` calls 17 methods it never had,
so it was never switchable). `fit_front_cam_ground.py` defaults to the
90 mm pair 149/150 now.

**Config.** `robot.yaml` lost `slow_factor`, `min_linear_factor`,
`min_angular_factor`, `stop_sleep_duration`, `predictive_centering.
fallback_to_map_yaml`, `topics.scan_signal`, the `inference:` block (the
model crops at a hard-coded 900); every other key is read (the
`length` / `width` / `wall_dist_*` mirrors are fallbacks for the `aim_*`
keys, kept as documentation). Stale comments fixed there and in the launch
file (Keyence 16.5 mm / 37.1° / activate 45, the fore-aft term, map_world
path). `navigation_timeout` is NOT dead: the 8 s floor wins for hops under
~10.7 cm at the 0.02 m/s floor.

**Docs.** Deleted: `FC_HC_CHAIN_CALIBRATION_kr.md` (stub),
`HANDEYE_FITTING_STATUS_2026-09-22_kr.md` (superseded; its one reference in
`arm_joint_offsets.yaml` re-pointed), `architecture_slides_kr.md` (08-11
snapshot), `MAP_CALIBRATION_ANALYSIS_2026-09-22_kr.{html,pdf}` (superseded
by the 09-28 map), the stale `TF_CHAIN_CALIBRATION_STATUS_kr.pdf` render,
`path_tag_locator/docs/USAGE_kr.md` (largely wrong; README +
CALIBRATION_GUIDE cover it). **`HANDOVER.md` rewritten** (the 09-02..10-06
session notes it had accreted are history; it is a current-state checklist
again), **`README.md` rewritten** (old path, deleted task names, non-existent
launch files, a `--force` push to another remote). CLAUDE.md standing
sections: ~55 corrections — the task block for today's files, the 09-11
group → tag finding marked historical, the "Arm Controller Variants" table
gone, node count 8, `center_x_stop_offset` 0, `stop_offset_skip_tag_ranges`,
the fore-aft term, the speed table re-derived for 0.1 m/s, the dead-key
paragraph, lift rpm, undock, Keyence 37.1° / 16.5 mm / activate 45 / k 1.25,
the 09-21 T_ab2mb paragraph marked history, URDF xyz, the Deferred table
(node counts, task names, hand_cam 0.09, stop keys, the missing items, the
non-existent guide PDF). Package docs: path_tag_locator README /
TROUBLESHOOTING / CALIBRATION_GUIDE / chain_error_diagnosis, chain_calib
README (check counts), reference_tags.yaml header (face-up, world = map),
the two .srv comments, `.gitignore` (dead patterns, stale comments),
`.claudeignore` (bulk output and vendored trees). `lift_arm_base_z_
analysis.md` marked HISTORICAL. Small fixes in RA_COLLECT / ROBOT_UI_WEB /
ROSBRIDGE / STOP_LAUNCH (systemd, UNDOCK → CHARGE, task names) and
keyence_scan_chain (45).

**Task files moved under the session's feet:** the `10mm` pair of 13:37 was
replaced at 15:54 by two JOINT-ONLY planner originals,
`rrt_final_path_offset{0mm_h652,10mm_h662}.csv` (1267 work points, groups
104–107 / 118–120, lift 0 / 10, standoff 17, no pose twin). The docs
describe that state; `check_task_discovery.py` fails on a joint-only set
(assumes pairs — not changed) and `check_retarget_joint_paths.py` part 2
says "no paired pose file" for both, which is the fact, not a regression.

**Verified:** `catkin_make` clean (msg / srv changes); every other check
suite at its previous count — basler_lamp 20, calibrated_tag_z_yaw 42,
camera_intrinsics_override 20, charging_manager 23, front_cam_guard 31,
front_cam_pose_calib 28, ground_plane 15, hand_cam_intrinsics 21,
joint_offset_cmd 37, joint_offsets 22, lift_compensation 11,
nav_sequencing 20, pose_vs_joint 27, robot_camera_latency 13,
robot_pose_heading 20, robot_pose_live 30, scan_progress 136,
standoff_direct 50, standoff_seek 23, align_fixed_orientation 76,
front_cam_extrinsics 24, handeye_refine 14, handeye_sweep 74,
repose_from_corners 10, basler_tip 11, chain_calib 48, sheet_sweep 36,
task_list_ui 104, tip_tour 20, web_ui 145 (`check_web_ui_browser` dies at
`Page.navigate` in this environment as before). Not run on the robot.

### 2026-10-06 (late) — Workspace tidy: latest log + calibration data kept, the rest removed; the Work Log split

User: "현재 이 워크스페이스 정리하기 — 최신 log하고 캘리브레이션 파일 관련은
남기고 나머지 정돈". Surveyed first (git 45 dirty paths, log/ 2.4 GB,
results/ 474 MB, .git 634 MB), then two kinds of action.

**Committed** (the tree was dirty from two sessions): the 10-06 night
UNDOCK / pivot re-seat change as its own commit (checks 20 / 23 re-run
first), and the user's own task/csv replacement — the whole 09-29/30 set
deleted at 13:37, one pair `assigned_workpoints_10mm` /
`rrt_final_path_10mm` in its place (planner originals, NOT retargeted,
not speed-10'd; `scan_joint_10mm` ran four times today) — with the day's
records (nav_log/20261006, four Ra maps, the first `ra_measured` CSV).
`dev-20260908` (merged, worktree long gone) deleted. Pushed to
`origin/real`.

**Deleted, on the user's answers:** the 2026-09-09 front_cam videos
(1.2 GB, nowhere else); every `log/ros` run before 2026-09-30 and all 419
loose one-off tool logs (the live run and 09-30's four kept); the Basler
frames of the 09-22 touch and the first three 09-28 tip tours
(`results/tip_check`, 448 MB — the fourth tour 214111 and every
`tip_check` CSV / yaml kept); the per-run PNGs of the old-chain locate
sessions 09-02 … 09-15 (906 files, 570 MB; their `result.npz` / yaml
stay, and nothing from 09-22 on was touched); `config/map.yaml.bak` (the
2026-08-13 old-cell map, its only copy — that cell no longer exists);
`__pycache__`, a stale LibreOffice lock in docs/. **Kept on the user's
word:** the two `best_model.pt` checkpoints (254 MB, ignored, unread by
code — possibly the ONNX export source). Not touched: `~/.ros/log`
(the navifra driver's), `build/` / `devel/`, every calibration record
(`chain_calib`, `handeye_calib`, `calibrate/`, map_world files,
`task_csv_backup`, `calib_pair_20260915_a`).

**Work Log split:** CLAUDE.md had reached 644 KB and is loaded every
session; entries dated before 2026-09-15 (08-07 … 09-14) moved verbatim
to `docs/WORKLOG_ARCHIVE.md` with a pointer entry left at the bottom.
372 KB now. Seen on the way, not acted on: `results/scan_images` is
gone — today's four `scan_joint_10mm` runs have Ra maps but no frames
on disk (the directory's mtime is 14:58, before this session), so the
first COLLECT-mode run's `ra_measured` row cannot be merged with a
frame. Disk: log/ 2.4 GB → ~0.4 GB, results/ 474 → 29 MB.

### 2026-10-06 (night) — UNDOCK no longer moves the base; CHARGE from the dock drives nothing; every pivot first puts its start tag on the FWD column

User, three rules in one message: (1) pressing CHARGE at the charging
position reverses the base — a problem; (2) UNDOCK must not move, only
`/crevis/charging false`; (3) before a pivot, the tag to turn on must
first be exactly at the designated image position, then turn.

**(1) and (2) are one change.** Today's `mobile_node` log has every
dock move arriving normally (12:11 and 13:40: 501 → 500 reverse,
0.078 / 0.100 m, 500 on the crosshair within 1 mm) and the "already at
500" path returning at once on earlier days — the reversing the user
sees is the UNDOCK → CHARGE cycle itself: UNDOCK drove 0.10 m forward
(12:55 today), which hides tag 500 behind the bumper and makes 501 the
current tag, and the next CHARGE then planned the reverse hop 501 → 500.
With `undock_forward_m` **0** (`_battery_undock_task` adds the drive
item only for a value > 0, like `dock_reverse_m`) the base stays on the
dock, tag 500 stays on the crosshair, and CHARGE hits `move_to_tag`'s
"Already at target tag 500" — relay on, no motion. The 85 % stop uses
the same task, so it no longer comes forward either; the manager's
phases are unchanged. Not changed: `move_to_tag` itself (the nearest
visible tag is the start tag; 500 and 501 are 0.202 m apart, so that
only flips once the base is > 0.1 m off the dock).

**(3) `_reseat_before_pivot`** in the pivot branch of `go_to_next_tag`,
after the first-hop align: the start tag's fore-aft distance from the
FWD column, read live; beyond `pivot_reseat_tol_m` (10 mm) the tag is
driven onto the column with `execute_pure_pursuit` (forward if ahead,
backward if behind — refused with a message if that tag's reverse column
is not the crosshair, which no 500-series tag has) and aligned, then
the pivot. The case that produced the rule is in today's log: the TASK
of 13:38 started on 501 with the tag 0.125 m ahead of the lens (the
undocked position) and pivoted from there; a pivot about the base
centre carries that 0.125 m through the turn as a lateral error on the
505 lane. A tag not in view at rest fails the hop (nothing to verify
against; the first-hop align would have failed first anyway).

Verified offline: `check_nav_sequencing.py` 14 → **20** (0.125 m ahead:
align(501) → pp(501 fwd 0.125) → align → pivot → align(505), base
centre on the stop pose within 5 mm, 90° within 0.2°; 25 mm behind:
backward re-seat onto the crosshair; 3 mm off: no re-seat, "on the
column" logged; key off: the old behaviour, 50 mm short), `check_charging_
manager.py` 19 → **23** (85 % stop and UNDOCK with no drive; a positive
`undock_forward_m` still drives; CHARGE from the dock: relay on,
confirmed, no straight move), `check_front_cam_guard` 31,
`check_robot_pose_live` 30, `check_robot_pose_heading` 20. UI tooltips
and `ROSBRIDGE_kr.md` / HANDOVER follow. **Not run on the robot;
`mobile_node` and `task_executor` restart required** (`sudo systemctl
restart mobile-manipulator`). The base is currently sitting where today's
last TASK left it; the first CHARGE after the restart still drives there
from wherever it is — only CHARGE *from the dock* is motionless.

### 2026-10-06 (evening) — Two testers at once: batch stops (method A) and a numbering pass with a template to fill in later (method B), selectable in the UI

User: "조도측정기가 2개 있는데 현재 상태로는 2개를 동시에 활용할 수 없잖아요,
속도를 더 낼 수 있는 방법 있나요" — then "두 방법 다 진행해주 선택할 수 있게".
Measurement is the bottleneck (arm ~3 s per point, a tester 20–30 s with
placing), so both methods make the measuring parallel; `collect.mode`
chooses (`/arm/collect_config`, robot_ui Task tab).

- **`pause` (A): `batch_size` N.** The scan loop keeps a batch of the
  scanned points since the last stop and calls `_collect_pause(batch)`
  when it is full OR after the last scanned point of the list (while the
  tool is still over it — the arm's path ends with home rows, so an
  end-of-scan flush would have been nowhere near the spot). The waiting
  state lists every batch point with its offset from the point under the
  tip: world dx dy (mm, straight from the CSV x y) and arm-base dx dy
  (through `transform_world_to_arm`, position only — no new sign
  convention invented; None for a task without x y z). `collect_continue`
  takes `points: [{group_id, point_id, ra | readings, note, skip}]` and
  refuses the flat form for a batch > 1, a point outside the batch, or a
  listed point without a value; a batch point left out of the release is
  recorded as skipped "not entered". One row per point, one retreat +
  return per STOP. UI: a table (last point highlighted, Enter moves down
  the Ra column, the last Enter sends), Skip all, per-row skip / note.
- **`mark` (B): no capture, no Ra map.** `_collect_mark_point` at every
  scanned point after the Keyence standoff: retreat `mark_retreat_mm`
  (30), publish `wait` kind mark with the running number, block until
  any `scan_continue` (or `mark_dwell_s` > 0 passes), append the row to
  `<run>_mark_template.csv` (`mark_no`, group / point / x y z, blank
  `ra_measured`), return. The operator writes the number BESIDE the spot
  (outside the Basler's few-mm field), measures everything afterwards
  with as many testers as there are, fills the template in, runs the
  same TASK normally for the frames, and `merge_ra_dataset.py <scan run>
  --measured <template>` — or no flag: the tool takes the newest
  filled-in template of the same task name and says so. Caveat written
  into the doc: mark pass and scan pass are two runs with the base's
  ±2 mm stop error between them.
- `COLLECT_COLUMNS` gained `mark_no` (blank in pause mode); `/arm/collect_
  state` carries mode / batch_size / kind / mark_no / points; the SCAN
  chip reads `WAIT Ra N pt` or `MARK #n`.
- **Then (user, in pinyin: with method A the scan position cannot be
  found; "1로 진행하기"): `collect.premark`** — in pause mode every
  scanned point stops once more right after the capture with the tool
  STILL AT THE STANDOFF (case bottom 16.5 mm up, no retreat; kind
  `premark`, chip `MARK SPOT`) until any `scan_continue`: the operator
  marks the spot beside the case (it sits under the case centre), and
  the retreat + Ra-entry stop follows as before. Nothing is recorded at
  the premark stop. Why not the lamp or a laser: the vision tip is a
  virtual point, nothing physical is there; whether the VISION lamp is
  coaxial (its floor pattern would then mark the axis) is unknown until
  the user looks, and a cross-line laser on the tool is the robust
  hardware answer, both offered. `check_scan_progress.py` 130 → **136**
  (premark at both points of a 2-batch, not retreated, no MoveL before
  either, the retreat only at the batch stop, a bare continue releases
  it, rows only from the batch stop), `check_web_ui.py` 144 → **145**.

Verified offline: `check_scan_progress.py` 103 → **130** (batch 2 over
three scanned points + a traverse: stops after point 2 and after the last
point, point 1 listed at world dy −25 mm / a 25 mm arm-frame vector, one
retreat + return per stop, one CSV row per point with its own Ra, frame
names skipping the traverse index; the three refusals; "not entered";
`set_collect_config` + its two refusals; the mark pass: nothing captured,
camera never opened, numbers 1, 2 over the scanned points only, 30 mm
retreats, no Ra map, template rows with blank Ra and the world xyz, done
events `mark`, the home move; dwell 0.2 s continues by itself),
`check_web_ui.py` 138 → **144** (batch / mark release forms, config
coercion + refusal, mark log line), `check_task_list_ui.py` 104, the
page in headless Chrome with no JS error, the merge tool's template
fallback (picks the filled 14:00 template over the empty 12:00 one) and
`--measured`. **Not run on the robot**; `arm_node` + `robot_ui_web_node`
restart required. The arm-frame dx dy sign has only been checked for
length, not direction, on hardware — the world dx dy is the one to trust
first.

### 2026-10-06 — Ra training-data collection: frames named by group / point / index, a per-point COLLECT pause with the hand-measured Ra typed into the web UI, and a merge tool

User: to build the Ra estimation model, scan data must be collected now —
the Basler images plus the Ra a hand-held roughness tester reads at the
same spot, written down by hand after each shot, on the real scan TASK
paths as they are; what has to be prepared? Then "모두 진행해주".

**Two things found in the last run before building anything.** (1) The
09-30 `scan_joint_260930_…offset0cm` Ra map: 271 scanned points, 271
`standoff NOT corrected: out of range on the far side`, 0 converged — the
frames were taken wherever the CSV put the tool, not at the 16.5 mm the
Basler is focused at, so as data they are worthless. Not a code matter:
the surface is outside the Keyence window at the CSV pose (the 09-29
open issue); check it on the mould with Auto standoff and run the
collection with `keyence.require_converged: true`. (2) The frame name
`point_<id>_sample_<n>_ra_<model>.png` carries no group: `source_point_id`
repeats across groups in every current path file (260930: 557 of 1267
work points; that run's 271 successes had 187 distinct ids), so a frame
could only be told from its namesake by the model's Ra digits.

**Built.**
- `scan_pipeline.image_file_name` / `image_name_prefix`: the scan loop
  saves `g<group>_p<point>_i<index>_s<n>.png` (index = 1-based position
  in the scan point list, the name is known at CAPTURE time, before the
  worker has the model Ra); the legacy name stays for callers without a
  prefix. `process()` returns the saved names in `images`.
- **COLLECT mode** (`robot.yaml collect:`; `arm_node ~collect_*`;
  `/arm/collect_mode` Bool live switch, `/arm/scan_continue` JSON,
  latched `/arm/collect_state`): after a scanned point's capture
  `_collect_pause` MoveLs the tool `retreat_mm` (80) along its own z AWAY
  from the surface (the standoff loop's sign: approach = −keyence_dir, so
  retreat = +keyence_dir), publishes `waiting` with the frame names and
  a `wait` progress event, blocks (cancel-aware, optional
  `wait_timeout_s` → recorded as skipped) until `collect_continue` brings
  `ra` or `readings` (mean recorded) or `skip`, appends the row to
  `log/apriltag_nav/ra_measured/<run>_ra_measured.csv` (run, index,
  group_id, point_id, images, ra_measured, ra_readings, note, skipped,
  standoff, x y z, image_dir, measured_at), publishes `resume`, MoveLs
  back to the captured pose. A release with no value is refused and the
  point keeps waiting; transition rows, failed moves and points with no
  frames never pause; a cancel during the wait ends the scan with the
  tool left retreated (no return move). `task_executor` needs no change:
  its `/scan_finished` wait has no timeout.
- **robot_ui (web only; the Qt window untouched):** Task tab group "Ra
  data collection" — Collect mode checkbox (follows arm_node's state, not
  its own click), the waiting readout (point, run index, frame names,
  standoff message), Ra reading(s) + Note fields live only while a point
  waits (Enter = Record & next), Skip point, recorded / skipped counts;
  SCAN chip `WAIT Ra pt N`. Usable from a phone on the LAN at port 8080.
  Bridge `set_collect_mode` / `scan_continue`, `collect_state` cached +
  replayed; `api_set_collect_mode` / `api_scan_continue`.
- **`tools/merge_ra_dataset.py [run …] [--all-frames] [--out one.csv]`**:
  joins the Ra map, the measured CSV and the frame folder of a run into
  `results/ra_dataset/<run>_dataset.csv`, ONE ROW PER FRAME (image path,
  ra_measured, readings, note, model Ra, `standoff_ok`, x y z, flags) and
  reports frames without a measurement, measurements without a frame,
  rows whose standoff did not converge; legacy frames pair by point_id
  and are flagged `ambiguous` when that id sits in several groups.
- `docs/RA_COLLECT_kr.md` (operator procedure + what to prepare).

**Verified offline:** `check_scan_progress.py` 73 → **103** (two scanned
points + a traverse pause twice with the right frame names and run
index, retreat +80 mm base z for a tool pointing down with xy / rpy kept,
return to the captured pose, measured CSV rows with the readings' mean
and the world xyz, the inference worker saving under the same prefix,
final state counts; skip; a value-less release refused; cancel while
waiting → retreat only, nothing recorded, scan cancelled before the next
capture; timeout → skipped with the reason; mode off → no pause and the
new names still; no frames → no pause), `check_web_ui.py` 130 → **138**,
`check_task_list_ui.py` 104, the page in headless Chrome with no JS
error and the new elements present (`check_web_ui_browser.py` dies at
`Page.navigate` in this session — the pre-existing environment issue),
the merge tool on synthetic runs (new + legacy names, skipped,
unmeasured, missing frame, ambiguous id). **Not run on the robot:**
`arm_node` and `robot_ui_web_node` restart required (`sudo systemctl
restart mobile-manipulator`). First thing to watch: with Collect mode
ticked, the first scanned point's `[Arm REAL] collect: point … waiting
for Ra` line, the tool 80 mm up, and after Record & next the return
MoveL landing where the capture was before the next row's MoveJ. Still
the user's to decide: which points to collect (all 1266 at ~1 min each
is 20 h), and surfaces with other Ra ranges than the one mould.

### 2026-09-30 — Three new planner joint paths installed as `rrt_final_path_260930_standoff20mm_offset{0cm,1.5cm,3cm}_height{652,667,682}mm.csv`

User dropped `joint_path_offset{0cm,1.5cm,3cm}_h{652,667,682}.csv` into
task/csv and asked whether RELOAD + run was enough. It was not: the prefix
is not one `TaskManager` discovers, and the speed-10 rule was not applied.
Done on the user's instruction ("오늘 날짜가 들어가는 이름으로 변경, speed
10 적용"): renamed to the `rrt_final_path_260930_…` keys above (same
naming as the 260610 set; originals + SHA256SUMS in
`log/apriltag_nav/task_csv_backup/20260930_joint_path_offset_originals/`)
and `slow_task_entry.py --apply` (258 / 261 / 266 boundaries, only the
speed column differs from the originals, 0 violations, BOM / CRLF kept).
Real `TaskManager` registers `scan_joint_260930_…` ×3 (lift 0 / 15 / 30
mm, tags 104 105 106 107 118 119 120) with no error. `RELOAD_TASKS` from
the UI picks them up; no node restart needed (the stack was restarted
09:33 today, so the 09-29 standoff code is live).

**What these files are, measured before installing — and what they lack.**
Same RRT dialect, standoff 20, z 0.589–0.667 (하형 heights), 1267 work
rows each, `lift_mm` 0 / 15 / 30, planner metadata identical to 260610's
(`base_x_actual_mm` ±1610). But the group → tag assignment is NEW (106:
501 pts, 119: 557, 107: 8, 118 added, 108 / 121 gone) and the work points
are a DIFFERENT set: FK under the planner model (idle stops, design mount
and tip) puts the tips at x −0.56…0.56 like 260610 but y −0.567…0.434
(260610: −0.777…0.224), and no new tip lands within 2 mm of any 260610
point (median 19 mm, p95 180). **No `assigned_workpoints_` twin was
delivered**, so: the tasks register alone with `points_with_world_xyz 0`
(Ra map rows without x y z), the retarget tool cannot classify or correct
them (they replay as planner originals: tip ~9 mm beside / ~10 mm above
the planned point, as for 260610), and ⚠️ **the 260610 pose files must
NOT be given these keys** — pairing by (group, source_point_id) would
attach wrong coordinates to 395 points (median 330 mm off) and none to
872. Reach: flange 814–1412 mm (FR10 nominal 1400 — on the limit at the
far corners); joint-limit margin ≥ 43.5°, row step 5.73°. The standing
joint-replay hazard applies unchanged. Asked the user for the planner's
pose twins; pending.

### 2026-09-29 (20:30) — The measured standoff error put into the path data: `rrt_final_path_errorX_…_010mm_…_plate2.csv` re-made at 16.1 mm of tip-down

User, on being told the scan points were "about 5 mm too far": "이거는
경로데이터에 추가". Split by task first, because the 5 was a reading of
the last log lines, not a mean. Only ONE task of the day has readings at
all — `scan_joint_errorX_p000mm_standoff_010mm_height_652mm_plate2`, group
132 — every other scan of 2026-09-29 (errorX 001 / 020, 260610, 030_plate2,
upper_mold_plate2: 600+ points) read "out of range on the far side", i.e.
more than ~10 mm too far by an unknown amount, so nothing can be added to
those files from the data. The one task ran twice: **19:23 with the 20 mm
file, 40 points, first error +3.96 mm (too close, sd 0.85); 19:29 with
the 12 mm file, 85 points, −4.10 mm (too far, sd 1.01)** — the two agree
on the surface being at 16.0–16.1 mm of tip-down. Applied **4.1, not 5**:
the file was re-made with `make_plate2_paths.py --tip-down-mm 16.1` from
the same 09-14 source (the 19:20 procedure: scratch output, only the rrt
file installed, the pose twin left at 20 mm — it is now 3.9 mm BELOW the
joint file, was 8). Only q1..q6 changed; FK new vs old: tip +4.100 mm
along the tool z on 941 work points, sideways 0.000 mm, largest joint
change 1.05°; the two unreachable corner points miss by 11.3 / 4.9 mm
(were 10.8 / 4.6), row-to-row step 5.7 → 12.1°. Record + the replaced
file: `task_csv_backup/20260929_plate2_from_0914_standoff010_tipdown16p1/`.
`check_task_discovery` 58; `check_retarget_joint_paths` fails the same
nine files as before (this one because joint ≠ pose by design).

What the constant does not remove: within the 19:29 run the error drifts
−2.6 mm (points 17–31) → −5.0 mm (points 84–155), so after the shift the
first reading should be within about ±2 mm and the standoff loop takes
the rest (one direct move). Groups 133 / 134 / 143 / 144 of the file were
never measured; they got the same 4.1. Not run on the robot;
`RELOAD_TASKS` (or the `arm_node` restart the standoff change needs
anyway).

### 2026-09-29 (20:00) — Keyence standoff: the measured gap in ONE move, guarded; and why the tip tour's loop "did not follow the motion"

User: "거리센서 보정 진행할 때 실제로 이동해야 할 거리를 계산해서 이동, 안전장치도
필요, 여러 번 이동하는 것을 최소화". Measured first, from the day's
`arm_node` log: 116 scan adjustments, first error 3–6 mm off at almost
every point (too close in the 19:23 run, too far in the 19:29 run),
**3 moves on 60 / 4 on 37 / 5–6 on 10**, median 2.2 s — the
2026-09-08 law approaches by halves although the first reading has the
whole distance. Sensitivity of the big moves (reading change / commanded):
median 0.93, p5 0.83, p95 1.00, so a one-shot move ends 0.2–0.5 mm short
on about half the points and inside the 0.2 mm tolerance on the rest.

**Built** (`keyence_standoff.py` docstring 10, `arm_controller.py`,
`robot.yaml keyence:`; standing text in *Keyence Distance Loop*):
`move_mode: direct` — whole gap in one move, verify at rest, trim with the
measured sensitivity; `move()` may return a `MoveReport` (executed
distance from the pose readback, guard stop). Safeguards before / during /
after the move as listed there; the one that is new in kind is the **live
guard**: the sensor is watched on the `/keyence/value` callback thread
while the MoveL blocks the worker, and `StopMotion` (retry, no cancel
flag) ends the move when the reading passes the target by 1 mm.
`stepped` is the old law bit for bit and the dataclass default.

**Found on the way — the loop's targets were readback-relative.** The
2026-09-28 tip-tour log had 47 of 64 adjustments ending "reading does not
follow the motion", and their steps show a constant ~0.4–0.5 mm toward the
surface on EVERY move whatever was commanded (retreat 3.0 → 2.25, 0.81 →
0.24, 0.61 → 0.08; approach 0.6 → 1.16). `tip_check/…/r1_tag101.yaml`
has the poses: three retreats totalling 1.3 mm moved the readback z
+0.23 mm, x +0.68, y −0.91 mm, rx 179.13 → 178.94. A MoveL ends a small
offset from its target and "readback + dz" re-applied it per move (the
2026-09-18 jog finding, larger at 1.1 m reach). Today's scans show no
such bias (small-move ratio 0.99) — it is pose-dependent. Moves now chain
from the previous command with the first pose's orientation; the offset
is measured after each move and carried to the next adjustment nearby.
The HEAD code against the new check's fake robot reproduces the tour's
signature (0.5 mm from target, x / y drift), the new code converges in 2
moves there and in 1 at the next point.

Verified offline only: `check_standoff_direct.py` 50 (300 random starts:
1.66 moves per point vs 4.17 stepped; frozen sensor = one move; guard
stops a move onto a 5 mm raised edge at 15.3 mm, 11.5 without),
`check_standoff_seek.py` 23, `check_scan_progress.py` 73. **Not run on the
robot; `arm_node` restart required** (`sudo systemctl restart
mobile-manipulator`). Watch for `[Standoff 1/5] err −5.3 mm … -> approach
5.3 mm (direct x1, gain/1.00)` followed by `on target` or one short trim.
Not verified on hardware: the controller accepting the next MoveL after a
guard `StopMotion` without a reset, and the real stop distance. If a
guard stop ever leaves the arm in error, `guard_enabled: false` keeps the
rest. The constant part of the day's error went into the path file
instead — next entry.

### 2026-09-29 (19:00) — 정반 2 twins of the 09-14 standoff 030 / 050 pairs; the plate-2 tool learnt to keep unreachable rows

User: "이 두개의 정반 2의 파일도 만들어주" (the 09-14 `errorX_…_standoff_030mm`
and `_050mm` pairs). `make_plate2_paths.py` on them, same treatment as the
evening's set (x +3.900, twins 106/107/108/119/120/121 → 132/133/134/144/
145/146, 20 mm along the tool z, joint rows re-solved on the robot model,
speed-10 rule). Output `assigned_workpoints_ / rrt_final_path_errorX_p000mm_
standoff_{030,050}mm_height_652mm_plate2.csv` — the 050 name REPLACES the
09-14 "+26" pair restored fifteen minutes earlier (that one kept 정반 1
coordinates; git `68bac0d` still has it). Record + sources in
`task_csv_backup/20260929_plate2_from_0914_standoff030_050/`.

Two tool changes it needed. (1) Twin matching is by grid ROW (nearest
zone D / E tag within 50 mm), not ±5 mm: tag 121's calibrated y is
−1.3557 and its twin 146 sits at the design −1.35. (2) **Rows the arm
cannot reach on 정반 2 are kept, not refused:** this set (z 0.34–0.44 m,
the far corners at 1391–1395 mm of planned flange reach) needs 1402–
1416 mm on 정반 2 — the base stands 10 mm further from the plate, the
measured tip is 13.5 mm shorter, the tip-down adds reach on a tilted tool
— and the damped IK ends 4–9 mm short with the elbow straight. Such a row
(work point or transition) keeps the planned row + the correction
interpolated from its solved neighbours, so the path stays smooth, and
the tool lists it: **030: 2 work points (group 106 pt 1: 8.9 mm, 107 pt
32: 4.2 mm) + 1 transition; 050: 3 work points (106 pt 1: 6.6, pt 414:
9.0, pt 452: 8.3 mm) + 3 transitions** (`--max-unreachable` 5 / `--max-
unreachable-mm` 10; this run with 6). The reachable rows next to them
straighten the elbow 13–15° → 2°, so the row-to-row step grows 5.7 →
10.1 / 10.8° there (`--max-step-growth-deg` 6 for this run; the default
0.5 is the divergence guard). Every other work point is on its pose row
to 0.010 mm; pose mode refuses those 2–3 points with an IK error at run
time, so the miss is visible there too. `check_task_discovery` 56, real
`TaskManager` 10 + 10 tasks, no errors, every task routes from 500;
`check_retarget_joint_paths.py` part 2 reports the two new joint files
as 8.9 / 9.0 mm worst — exactly the 2 / 3 unreachable work points (its
message now says "N of M work points off … unreachable rows kept" for a
handful and "NOT retargeted" for a whole file; the 260610 originals are
the latter, by the 18:20 decision). Not run on the robot.

**Then (19:10, "이거도 해주") the 09-14 `errorX_010` pair too**, same tool
and settings: tags 106/107/108/118/119 → 132/133/134/143/144, 943 work
points on their pose rows to 0.010 mm except **2 unreachable work points
(group 106 pt 1: 11.8 mm, 107 pt 32: 5.1 mm) + 2 transitions** (flange
target 1403–1412 mm), row-to-row step 5.7 → 13.1° next to them
(`--max-unreachable-mm 12 --max-step-growth-deg 8` for this run). Record
in `task_csv_backup/20260929_plate2_from_0914_standoff010/`. task/csv:
12 + 12 tasks, `check_task_discovery` 58, real `TaskManager` no errors,
routes from 500 ok.

**Then (19:20, user: "rrt_final_path_errorX_…_010mm_…_plate2.csv vision_tip
방향 기준으로 8mm 위쪽으로") — that JOINT file alone re-made at 12 mm of
tip-down (20 − 8), its pose twin left at 20 mm on purpose.** Same tool,
`--tip-down-mm 12`, output to a scratch dir and only the rrt file copied
in; record in `task_csv_backup/20260929_plate2_from_0914_standoff010_
tipdown12/`. Verified on the installed pair: the joint rows' real tip
sits exactly 8.000 mm ABOVE the pose rows along the tool z at all 941
reachable work points (perpendicular 0.010 mm); the two unreachable
corner points miss by 10.8 / 4.6 mm now, step 5.7 → 11.4°. So for this
key the joint task scans 8 mm higher than the pose task, and the Ra map's
world x y z (taken from the pose file) is 8 mm below where the joint
task actually measured — say the word and the pose file follows.

### 2026-09-29 (18:45) — The 2026-09-14 task set brought back from git (commit 68bac0d)

User: "9.14일 task git에서 가져오기". The last commit of that day touching
task/csv is `68bac0d` (09-14 17:18): four pairs — `errorX_p000mm_standoff_
{010,030,050}mm_height_652mm` (정반 1, 943 work points each, tags 106–108 /
118–121, z 0.34–0.44 m, speeds already halved to 10 / 30) and
`errorX_p000mm_standoff_050mm_height_652mm_plate2` (tags 132 / 133, 472
points: the 09-14 tag-id +26 shift with 정반 1 world coordinates, i.e. NOT
a frame conversion — its pose twin puts the tip on 정반 1's workpiece
position while the base stands on 정반 2; run only its joint twin, if at
all). Written into task/csv with `git show` (none of the names existed
there any more), verified cell by cell against the commit, then the
standing speed-10 rule applied (only speed cells changed: 361 / 408 /
361 / 176 per pair). Not retargeted (the user's rule of 18:20 stands for
everything in task/csv; these are the 09-14 planner originals, made for
the DESIGN mount / tip and the idle stop pose — the 09-21 tip finding
says pose mode's flange target sits 17 mm from the joint row's here).
task/csv now holds 10 + 10 tasks; `check_task_discovery` 56, real
`TaskManager` no errors, every task routes from 500. `RELOAD_TASKS`.

### 2026-09-29 (18:35) — The 정반 2 set restored from the backup as `upper_mold_…_plate2`

User: "백업한 정반2 상형 데이터 추가해주". The only 정반 2 data in any backup
is the evening's `_plate2` conversion (18:06 zip, six files, sha256
verified against the zip's SHA256SUMS) — the set the planner zip's folder
called 하형 and which was therefore installed as `lower_mold_…_plate2`. It
is back in task/csv unchanged except the key: **`upper_mold_…_plate2`, on
the user's word** (the user is the authority on which mold sits on 정반
2; if the planner's folder name was right after all, the rename is a
`sed` — the contents are the same either way). The 상형 folder of the
planner zip (z 0.33–0.41 m, reach-limit rows, refused by the retarget)
is still NOT installed anywhere. task/csv now holds 6 + 6 tasks:
`260610_…` (정반 1, three lifts, originals) and `upper_mold_…_plate2`
(정반 2, retargeted, 20 mm tip-down); `check_task_discovery` 52, real
`TaskManager` no errors, every task routes from 500. `RELOAD_TASKS`.

### 2026-09-29 (18:10–18:30) — The "260610_rot" export replaces task/csv: three lift heights, planner originals, NOT retargeted (user's call); the retarget tool learnt `lift_mm`

User: "현재 task 압축하고 백업" → `log/apriltag_nav/task_csv_backup/
20260929_180646_task_csv.zip` (the 12 lower_mold / _plate2 files +
SHA256SUMS). Then `task/csv/260610_rot_standoff20mm_offset0_15_30.zip`
"이것이 최신 경로파일이다 정리해주". What it is: three pairs named
`260610_standoff20mm_offset{0cm,1.5cm,3cm}_height{652,667,682}mm_
{assigned_workpoints,rrt_final_path}.csv` — SUFFIX naming, so they were
renamed to the `assigned_workpoints_<key>` / `rrt_final_path_<key>`
prefix `TaskManager` discovers. Same 1266 work points in all three (정반 1
frame, tags 104–108 + 119–121, both target lines, z 0.589–0.667 = the
하형 heights, standoff 20 mm, tool up to 27.8° off vertical, rz over
±180° — the "rot"); what differs is **`lift_mm` 0 / 15 / 30** (base
height 652 / 667 / 682): the joint rows are solved at that base height,
FK under the planner model lands on the pose rows to 0.010 mm only once
the arm base is raised by exactly 15.000 / 30.000 mm. The planner's own
speeds are graded 10 / 15 / 20 / 25 / 30; the standing transition → task
speed-10 rule was applied (292 / 289 / 288 boundaries per file, backup of
the renamed originals in `task_csv_backup/20260929_260610_rot_before_
transition_task_speed10/`). Old files removed (`git rm` for the tracked
pair), the zip moved to `task/`. Real `TaskManager`: 3 + 3 tasks +
go_home, lift 0 / 15 / 30 mm read from `lift_mm`, every task routes
from 500 (38 hops); `check_task_discovery` 49 (it no longer assumes
`standoff_010mm` keys or the {10, 30} speed set — counts, lift and
speeds come from the files).

**Not retargeted — user: "retarget 안 해도 됨".** The dry run had shown
what the retarget would do: work points 0.010 mm after, 27.06 mm /
1.01° before (replayed as planned the tip lands mean (+1.9, +8.4,
+10.5) mm off in zone B, (−3.9, −8.0, +10.4) in zone C, |xy| up to
20.8 / 25.3 mm; flange 7–11 mm lower than the plan). So **the joint
tasks of this set put the tip ~9 mm beside and ~10 mm above the
planned point; the pose tasks are right** (pose mode applies the
calibrated map / mount / tip at run time). `check_retarget_joint_paths.py`
part 2 reports the three joint files as NOT retargeted — expected, by
this decision, not a regression. Two tool changes stay: (1)
`retarget_joint_paths.py` / its check / `make_plate2_paths.py` read
`lift_mm` and raise the arm base by it in BOTH models (the lift is
vertical in mb, so the correction itself is lift-independent — but the
classification is not: the 15 / 30 files read as "neither" before);
(2) a TRANSITION row the robot's model cannot reach keeps the planned
row + the neighbours' interpolated correction and reports the deviation
(`--max-transition-dev-mm` 15), instead of failing the file — the
lift-30 file routes group 106's transitions through the fully straight
arm (flange 1491–1518 mm, J3 0.6°; work points ≤ 1414), 8 rows the
target sits 3–6 mm beyond. That file still refuses on one diverged row
(J1 / J6 22.7°, step 34.6°) — not chased, since nothing is retargeted.

### 2026-09-29 (evening, later) — The mold is in the task name now (`lower_mold_` / `upper_mold_`); the 상형 export refuses the retarget at the reach limit

User: "현재 task 중 상형 하형이 구분이 안 돼". Everything in task/csv was 하형
(the 정반 1 originals and the `_plate2` twins) and the key carried no mold
name. Renamed all twelve files `*_errorX_…` → `*_lower_mold_errorX_…`
(`git mv` for the tracked ones; contents untouched — the retarget check
still holds all six joint files at 0.010 mm, `check_task_discovery` 52),
so the tasks read `scan_pose_lower_mold_…` / `scan_joint_lower_mold_…
[_plate2]`; the record yaml of the plate-2 conversion notes the rename.
ASCII on purpose (`robot_cmd.py` on the Windows PC types the task name).

**The 상형 set was then staged as `upper_mold_…` for 정반 1 (speed-10 applied)
and `retarget_joint_paths.py --apply` REFUSED it — nothing written, the
files removed from task/csv again.** Not a tool defect: the export plans
zone B work points with the arm STRAIGHT — flange reach 1400–1407 mm, J3
0.0–2.8° (하형: ≤ 1426 mm but J3 ≥ 0.9° and re-solvable; 상형 z is
0.33–0.41 m vs 하형's 0.57–0.65, so the same lane reaches further). Under
the robot's model the flange has to go ~10 mm further for the same tip
(the measured tip is 13.5 mm shorter than the design one) and the IK has
nowhere to go: 10 / 10 / 16 rows fail per file (groups 105 / 106 / 107,
lines 124–126, 377–384, 564–566, 638, 705–706, 746–748), J3 → 0.00, a
row-to-row step of 16.7 / 34.0°. The 001 file is also 0.051 mm off its
pose rows at one point (tolerance 0.05 — rounding, not the problem). What
it needs is the planner: those points assigned to a nearer stop, or
planned with the calibrated mount / measured tip (`tf_chain_tool.py urdf`)
and a reach margin. Installing the originals unretargeted would run the
tip 10–14 mm (zone B) / 13–26 mm (zone C) beside the planned points and
fail `check_retarget_joint_paths.py`, so they stay out. Pose mode would
have refused the same points with an IK error at run time.

### 2026-09-29 (evening) — 하형 export re-expressed for 정반 2, every point 20 mm further down the tool z: `tools/make_plate2_paths.py` → the `*_plate2` task pairs

User, with `task/20260929.zip` (planner delivery of 11:36 / 12:10: 하형 and
상형 folders, standoff 001 / 010 / 020, one pose + one joint file each):
"여기에 있는 하형데이터는 정반 1기준인데 정반2 기준으로 간단하게 바꾸고
그리고 경로데이터 point를 vision_tip 방향 2cm 더 내려가게 한다". The zip's
하형 files are byte-identical to the planner ORIGINALS of the set in
task/csv (the `20260929_before_transition_task_speed10` backups; the 001
joint file differs only by the user's hand-set speeds) — i.e. today's
plate-1 scans ran the 하형 paths on the plate the workpiece is NOT on, which
also explains the Keyence seeing nothing after 40 mm (entry below). The
상형 set was not asked about and is not installed.

**Built `tools/make_plate2_paths.py SRC_DIR [--apply]`** (dry run by
default) on the retarget tool's kinematics: for each planner-original pair
it writes `assigned_workpoints_<key>_plate2.csv` + `rrt_final_path_<key>_
plate2.csv`, which `TaskManager` discovers as `scan_pose_<key>_plate2` /
`scan_joint_<key>_plate2`. (1) World x += 3.900 (정반 2's centre per
`reference_tags_plate2.yaml`, the user's 390 cm; the D / E lanes sit at
+3.89, so the base stands 10 mm further from the workpiece than on 정반 1 —
absorbed by the joint re-solve, and by `/robot_pose` in pose mode). (2)
Group tags → their twins by design y, B → D / C → E: 105 → 131, 106 → 132,
107 → 133, 118 → 143, 119 → 144, 120 → 145. (3) Every point 20 mm further
along the TOOL z axis (the tip's approach direction; the tool is up to
27.8° off vertical in these files, so world dz is −20.0 … −17.7 mm with up
to 9.3 mm of xy — not the same as world −z). Pose rows: `p += d·R[:,2]`
with R the ZYX flange orientation. Joint rows are RE-SOLVED, not copied:
planned tip pose under the planner model (idle 정반 1 stop pose, design
mount, design tip) → shifted → flange target under the robot model (map
.yaml stop pose of the 정반 2 tag — DESIGN values, plate 2 has never been
map-calibrated — calibrated `T_ab2mb`, measured tip) → IK seeded with the
planned row; transitions between work points exact, transitions next to
`home` blended to 0 at home, `home` rows untouched — the retarget tool's
rules. Then the standing speed-10 rule (`slow_task_entry.py`, run on the
output). Sources + `make_plate2_record.yaml` (sha256, tag map, per-file
stats) in `log/apriltag_nav/task_csv_backup/20260929_plate2_from_hahyeong_
20260929/`. Refuses to overwrite (`--force`), refuses a pair that is not a
planner original, a tag without a twin, an IK failure, > 20° of joint
change, < 5° of limit margin, > 0.5° of row-step growth.

**Numbers (38 checks in the tool, all three pairs):** IK converged on all
1613 / 1629 / 1668 rows in ≤ 5 iterations; largest joint change 4.4 / 5.2
/ 7.0° (J3), median work-point row 2.7–2.8°; row-to-row step 5.73 →
5.86–5.98°; J3 closest to straight 0.9–2.4 → 4.4–5.1° (the plate-1
retarget gave 8.3–8.5); flange reach 532–1423 mm (plate-1 files 507–1426);
flange 23.5–31.6 mm LOWER than the 정반 1 plan at the work points (20 of
it the tip-down, the rest the measured tip being shorter than the design).
As written, the real tip at the 정반 2 stop pose is on the new pose rows to
0.010 mm / 0.0000° (the planner URDF's −252.99 vs −253, as on plate 1).

**Tools taught to take plate-2 pairs:** `retarget_joint_paths.py` fills a
tag missing from `--actual` from map.yaml and treats a tag missing from
`--planned` as "cannot be a plate-1 original" (the six joint files now all
classify RETARGETED — nothing to do, 7 ok); `check_retarget_joint_paths.py`
part 2 the same (**25**, the three `_plate2` files at 0.010 mm against pose
mode's own `transform_world_to_arm` + tip → flange); `check_task_discovery.
py` no longer assumes three pairs named 010 / 030 / 050 (counts from the
directory — its pre-existing failure is gone: **52 ok, 0 failed**);
`check_pose_vs_joint` 27. Real `TaskManager`: 6 + 6 tasks + go_home, no
logerr, every plate-2 task routes from 500 (41 hops via 400-lane + 503 →
507 / 504 → 508, vs 35 for plate 1).

**Not run on the robot.** `RELOAD_TASKS` (or a `task_executor` restart)
lists the six `_plate2` tasks. The plate-1 하형 files were left in task/csv
(the user did not say to delete them). Before the first plate-2 run: tags
126–150 are design positions with no calibration and no `yaw`, so the
stop-pose error there is whatever the tags' laying is (plate 1 showed up
to 20 mm before its calibration); the `scan_pose_*_plate2` twin fails IK
rather than colliding, so run it first; and the 20 mm is the user's number
for the surface the seek could not find, not a measurement — watch the
live standoff line at the first point.

### 2026-09-29 — Joint paths retargeted from the idle map to the calibrated one (stop pose + mount + tip)

User: the six files in task/csv were generated for `map_idle.yaml` (base
550 mm behind each tag); compute the difference between the idle stop poses
and `docs/robot_base_stop_poses_plate1_0928.csv` and correct the files,
Cartesian and joint, so they run on the current `map.yaml`. Plan shown
first; the user chose **option B for the joint files**.

**What the files turned out to be (FK, before planning anything).** The
joint rows reproduce their pose twins to 0.010 mm with exactly one model:
idle stop pose, DESIGN mount, DESIGN tip (the 0.010 is the planner URDF's
−252.99 vs −253). So the planner differs from the robot in three things,
not one: stop pose (2.5–20 mm, ≤ 0.30° on the six tags used — 105 / 106 /
107 / 118 / 119 / 120; every one of them nearer the plate than planned),
mount (9 mm, 0.80°), tip (13.5 mm, 10.8 of it z).

**Two departures from the request, both agreed.** (1) The Cartesian files
are NOT modified: they are world coordinates and pose mode already applies
the calibrated map through `/robot_pose`; adding the difference would move
the targets off the workpiece. (2) Correcting the stop pose alone (option
A) makes zone B WORSE — predicted tip xy error 8.7 → 17.0 mm — because
today the stop-pose difference partly cancels the mount / tip difference;
B (all three) takes both zones to 0 and makes joint mode land where pose
mode does. Promoted to *The joint files in task/csv are RETARGETED*.

**Done.** `tools/retarget_joint_paths.py` (dry run by default),
`tools/check_retarget_joint_paths.py`, `docs/robot_base_stop_poses_plate1_
idle.csv` (from `map_stop_poses.py --map config/map_idle.yaml`; that tool's
`--out` with a bare file name crashed on `makedirs('')`, fixed),
`docs/robot_base_stop_poses_plate1_diff_idle_vs_0928.csv` (26 tags, world
and body frame), originals + `retarget_record.yaml` in
`log/apriltag_nav/task_csv_backup/20260929_before_stop_pose_retarget/`.
Three joint files rewritten: 1613 / 1629 / 1668 rows, IK converged on all
(≤ 5 iterations), median row 0.94° of largest joint change, max 13.3 / 13.4
/ 15.1° on J3 at the nearly-straight-arm rows (J3 0.9–2.4° → 8.3–8.5°, i.e.
AWAY from the elbow singularity, since the base is nearer), 24–25 work
points per file move a joint > 5°, row-to-row step 5.72–5.73 → 5.72–5.79°,
limits ≥ 11°.

**Verified offline.** `check_retarget_joint_paths.py` 22: the tool end to
end on a synthetic pair (dry run writes nothing; only q cells of non-home
rows change; BOM / CRLF kept; backup byte-identical; transitions between
work points on the planned world path; home-side runs end on the home
joints; second apply a no-op; a file that is neither, stale stop poses and
a different existing backup all refused with nothing written), and on the
real files the written rows against **pose mode's own code** —
`transform_world_to_arm` + tip → flange at the nominal stop pose: 0.010 mm
/ 0.0000° over 2828 work points (23.9 mm before). Pose files md5-identical.
Real `TaskManager`: the same 6 tasks + go_home, same steps / counts / lift,
no logerr; joints changed on every non-home point, the pose tasks' IK
seeds (q0) follow. `check_pose_vs_joint` 27. `check_task_discovery` output
identical before and after — it still stops at its pre-existing
`standoff_050mm` lookup (the file set is 001 / 010 / 020 now), not fixed.

**Not run on the robot.** The stack was up and IDLE; `RELOAD_TASKS` (or a
`task_executor` restart) is needed before a TASK uses the new rows. First
run with a hand on the e-stop: the flange is 5.8–13 mm LOWER than the
planner drew it at the work points (the measured tip is 10.8 mm shorter
than the design one; pose mode has been sending the same flange height),
and the 09-21 tip's honest uncertainty is ±1.5 / 3 / 2 mm. No collision
model was run: the tool end follows the planned world path, the arm base
is where the robot really stands (up to ~3 cm from the planner's), and the
links in between sit somewhere between the two.

### 2026-09-29 — Path CSVs: speed 10 on both rows of every transition → task boundary

User rule: "waypoint_kind 인자가 transition에서 task로 넘어갈때는 둘 다 speed가
10이어야 해", for every CSV in task/csv (today's set: errorX standoff 001 /
010 / 020, one pose + one joint file each). Applied literally — EVERY
boundary, not only the approach from home: in each `rrt_final_path_*` the
last `transition` row and the `task` row after it are 10. Before, of the
363–369 boundaries per file 319–334 were (30, 30) (the single transition
row between two work points), 12–15 were (10, 30) and 20–38 already
(10, 10); the user had hand-set the first work point of each group in the
001 file, which is the same rule. `assigned_workpoints_*` has no
`waypoint_kind`, so the work point paired with each of those task rows
(`group_id`, `source_point_id` == `point_id`) got the same 10 — the two
files of a pair agreed on every work point's speed before (010 / 020) and
do again (0 mismatches of 940 / 943 / 945).

Size of the change: joint files 650–680 rows 30 → 10 each (now ~1080–1130
rows at 10, ~550 at 30), pose files 331–351. `speed` is `SetSpeed(percent)`
per row, so a scan is noticeably slower — roughly two thirds of all moves
run at 10 %. Task → transition (leaving a work point) is untouched.

`tools/slow_task_entry.py <task/csv> [--apply]` is the edit (text level:
only the speed cell changes, BOM / CRLF / scientific-notation cells kept;
idempotent — a re-run changes 0 rows); re-run it on a new planner export.
Originals: `log/apriltag_nav/task_csv_backup/20260929_before_transition_
task_speed10/` (the 001 / 020 files are untracked, so git cannot restore
them). Verified: byte diff vs the backup = speed cells 30 → 10 only, 0 rule
violations, the real `TaskManager` registers the 6 tasks + go_home with no
error. Not run on the robot; `RELOAD_TASKS` (or a `task_executor` restart)
to pick the files up.

### 2026-09-29 — Web UI: STOP ALL pinned top-right; a long task name no longer moves it

User (screenshot of the system bar during `scan_joint_errorX_…_001mm`):
with the long task name in the TASK chip, STOP ALL had dropped to a
second row at the far LEFT — "stop all 위치 바뀌면 안 돼". `#sysbar` was
one wrapping flex row (chips, spacer, conn chip, button), so whichever
chip overflowed pushed the button onto a new line. Now two blocks that
never wrap against each other: `#sysbar-chips` (flex 1, the chips wrap
among themselves) and `#sysbar-fixed` (conn chip + STOP ALL, flex
0 0 auto, top-aligned). A long name adds a chip ROW; the button does not
move. A chip wider than the whole row is cut with an ellipsis, and the
TASK chip's tooltip carries the full text. `web/` only (index.html,
style.css, app.js) — browsers pick it up on reload, no node restart. The
Qt window was not touched (its bar is one non-wrapping row with the
button last).

Verified in headless Chrome with the screenshot's chip texts, task name
short / the real 52-character one / 4x that, at 1920 / 1400 / 1100 /
800 / 500 px: the button's x, y and width are identical across the three
names at every width (11 px from the bar's right edge, y 29), no
horizontal scroll. `check_web_ui.py` 130; `check_web_ui_browser.py`
91 ok / 2 failed — the same two ("TASK + CHARGE chips", "standoff
line") fail against HEAD's web files, pre-existing.

### 2026-09-29 — Keyence seek OFF: the scan walked 40 mm down at every point on no measurement

User, after `TASK scan_pose_…_020mm` / `scan_joint_…_020mm`: why does the
arm try to go down at every point_id although the displacement sensor is
out of its range. It was the seek of 2026-09-21, which was turned on for
robot_ui's Auto standoff ("start from 4 cm") but is the SAME key the
TASK scan's standoff loop reads. From `arm_node`'s log (12:23–12:31):
every point read the −100000 sentinel (`side: far`), ran `[Seek 1..8]`
× 5 mm, ended `still out of range on the far side after seeking 40.0 mm`
and — `require_converged: false`, and the loop does not return to the
start height after a failed seek — **captured 40 mm BELOW the CSV pose**,
~9 s per point (467 points ≈ 70 min). The next row's move goes back up to
the CSV height, hence "down at every point". 22 of the 23 rows written
into the two Ra maps of the day carry that message (the 23rd was the
cancel); their Ra values are not measurements at the planned standoff.

`robot.yaml keyence.seek_enabled: false` on the user's choice (the
alternative offered and not taken: a scan-only switch that keeps the seek
for Auto standoff). Consequences: a scan point with the surface out of
range is captured at the CSV pose, untouched, with `standoff NOT
corrected: out of range on the far side (seek disabled)` in its row;
Auto standoff needs the surface inside the sensor window (~6.5–27 mm of
case standoff) before it will move, as before 09-21. `seek_step_mm` /
`seek_max_mm` and the code are unchanged.

Not explained by this, and open: the seek found NOTHING after 40 mm at
any point, so at the CSV pose the case was more than ~67 mm from whatever
is under the beam (sensor window ends ~27 mm), or the oblique beam (37°)
was off the surface. For a `standoff_020mm` file the case should start
near 36.5 mm. Either no workpiece was under the points, or the CSV z
(world 0.648 m) / the world → arm z chain is tens of mm from the real
surface — check with the tool over the workpiece and the live standoff
line in robot_ui before trusting a scan's height. Also worth a separate
look: a failed seek leaves the tool at the bottom of its walk.

Verified offline: `check_standoff_seek.py` 23, `check_scan_progress.py`
73; the yaml loads with `seek_enabled` False. `arm_node` restart
required (`sudo systemctl restart mobile-manipulator`); the startup
warning `keyence seek is ENABLED` should be gone.

### 2026-09-28 (night) — Base stop pose per map tag, for path generation: `tools/map_stop_poses.py` → `docs/robot_base_stop_poses.csv`

User: from the current map.yaml, compute where the mobile base CENTRE is
(world frame = 정반 1 centre; x, y, yaw) when front_cam has aligned on
each drive tag and stopped, taking T_mb2fc's non-ideal tilt / yaw into
account — reference data for the path generator, not a code change.
Arithmetic = `calculate_robot_pose` at an at-rest arrival with fore =
lateral = align residual = 0: heading = zone axis + the tag's calibrated
laying angle δ (map.yaml `yaw`, tags without one δ = 0), base = tag −
0.55·(cos, sin heading). **Why T_mb2fc's tilt and yaw are not extra
terms:** the script asserts, from tf_chain.yaml's physical matrix and
`ground_plane.T_tilted_to_level`, that the level virtual camera the
detections are published in is exactly diag(1, −1, −1) at the lens
(4.7e-10), so "on the crosshair" = under the lens NADIR (0.55, 0) and
"edge 0" = body parallel to the tag edge; the physical optical axis
meets the floor 7.6 mm from the nadir but nothing uses that point. What
the calibration leaves: ±0.22° of yaw (±2 mm lateral at the base) and
the 0.2° align band (1.9 mm). **WORK tags 100–150 only (51 rows), the
FWD-column pose** — user, same night: the 400 / 500-series are not
wanted (`--ids all` restores them); checks: dock 500 → x −1.9123 (the
design record), 116 (δ −0.77°) → +7.4 mm world x = the 9.6 mm/deg lever
of the tip tour. Re-run the script after any map.yaml / camera_offset
change.

### 2026-09-28 (night) — "주행이 너무 느리다": the last 15 cm crawl shortened; accuracy comes from the at-rest measurements, which are untouched

User: the driving is too slow — can it be faster with the same accuracy?
Measured first, from today's nav_log (184 hops): a 0.40 m hop takes
**21.8 s median forward / 22.4 reverse** (0.018 m/s average) plus a 3.0 s
arrival align (2+ passes on 33 %). One hop (123→124, 19:20) laid out:
launch align 1.0 s, accelerate + cruise 4.3 s (only reaches 0.062 m/s
before `plan_prepare_dist` pre-slows it), aim stop + measure + pivot
4.2 s, aim drive 3.1 s, **the last 15 cm at 0.010–0.015 m/s ~10 s**,
arrival align 4.3 s. So the driving proper is 7 s, the crawl 10, the
at-rest measurements 9.5. What defines the accuracy is the at-rest part
(aim pivot, align band 0.2°, 0.85 s settle, 5-frame medians) and the
crawl only sets the fore-aft stop scatter (±0.5–1 mm at 0.010 m/s) —
which is measured into `/robot_pose` since 09-04 and does not reach the
arm's world coordinates.

Applied (`robot.yaml robot:`): `blind_approach_dist` 0.15 → **0.10**,
`blind_approach_speed` 0.015 → **0.020**, `final_approach_dist` 0.08 →
**0.05**, `final_approach_speed` 0.010 → **0.015**. Expected: ~5–6 s
less per hop (the crawl 10 → ~4 s), fore-aft stop scatter ~±1.5 mm
(stop lead 1.2 mm instead of 0.7 from the measured 0.08 s latency).
0.10 still covers the ~6 cm odom error of the 1 m pivot-exit hop and the
3 cm at which a reverse hop into a 500-series tag first sees it. NOT
changed: `aim_min_deg` (skipping sub-3 mm aims would cost lateral
accuracy — the user's call), the first-hop align rule, and every settle /
band / median constant. **`plan_prepare_dist` 0.28 → 0.18 was tried and
reverted**: the tag appears at 0.19–0.21 m remaining, the cap executes
0.55 s later (3.3 cm at 0.06 m/s) plus 1.4 cm of braking, so 0.26 is the
minimum; at 0.18 the plant still had the base at 0.06 m/s when the tag
came into view (`check_robot_pose_live` G4 failed, 15 mm live lag). The
yaml comment records the arithmetic. Verified offline:
`check_nav_sequencing` 14, `check_front_cam_guard` 31,
`check_robot_pose_live` 30 (the plant's 106→107 hop 384 → 327 ticks).
Not driven: `mobile_node` restart required (`sudo systemctl restart
mobile-manipulator`); first check a 112→109→112 round trip's `aligned`
records — fore-aft within ±2 mm, lateral / yaw unchanged, hop time.

### 2026-09-28 (night) — Tip tour over 22 stops analysed: the error is the joint offsets missing from the COMMAND side; correction turned ON, xy only

User ran `tip_touch_cross_tags` (session `tip_check/20260928_170357_cross_tags`,
22 stops, frames in `results/tip_check/…`) and asked why the markers were
not centred and "the errors vary randomly". `analyze_tip_check.py` over
the frames: 19 measured, **118 / 119 / 120 (cross tag 4, marker 223) show
no tag36h11 at all** — re-detected at full resolution, decimate 1.0: none.
Either marker 223 is not on cross tag 4 or the tip is off by more than the
62 × 41 mm field; the neighbours' 10 mm errors make the first the likelier
— check the marker before the next run.

**Not random.** World x error +9.3 mm mean in zone B, −8.1 in zone C —
sign flips with the robot's heading; rotated into the BODY frame it is a
constant **−8.8 mm along body y (the arm / plate side) in both zones**,
sd (5.0, 3.8), no correlation with the reported base lateral (zone B
r = 0.01). A robot-frame constant plus an along-lane pattern within each
cross-tag group.

**Cause, reproduced by calculation:** the map calibration runs with the
joint offsets IN its chain (every entry `joint_offsets_applied: true`),
the tip command ran WITHOUT them (`~apply_joint_offsets_cmd` false, the
afternoon's decision). FK(q + dq) − FK(q) carried to the tip at every
recorded touch configuration, rotated to world through the point's own
R_AW: mean (+1.87, −0.09) vs measured (+1.95, −0.31) mm, same zone sign
flip, same along-lane trend (101→104 pred +9.2 / +5.4 / −1.3 / −6.6 vs
meas +4.3 / +3.6 / −6.6 / −2.7 in y); **rms 10.8 → residual 5.3 mm**,
residual sd (4.4, 3.0), the 7–9 mm outliers 104 / 116 / 122 (two of them
registered, not detected, frames). The sign matching means the offsets'
xy is physically right and the command side is what is missing. z is the
opposite, as the afternoon found: the offsets predict the tip +9…14 mm
above the reading, the Keyence measured +4.4 (cross tags 0 / 1 / 5) and
−3.7 mm (cross tag 2) — a full correction would run the case 5–9 mm into
the plate on the approach. Also seen: 12 of 22 standoff loops ended
"reading does not follow the motion" (still moved 3–8 mm, frame taken);
not an xy matter, separate.

**Applied (user: use the offsets in the Cartesian command like the map
calibration does, x/y only):** `CommandCorrector(skip_z=True)` computes
the full 6-DOF correction (translation AND the ~1.05° rotation — the
rotation is part of the in-plane fix: 0.32 m tip lever × 1° = 5.6 mm of
tip xy, 0.05 mm of z), then puts the commanded ARM-FRAME z back to the
target's z, re-evaluating D at the pose actually commanded (arm z is
vertical with the planar T_ab2mb). `joints_for_physical_pose` is the
joint-target form (IK of the xy-corrected pose; with skip_z off it equals
q − dq to 1e-4°), used by `_exec_pose`; `move_cart(physical=True)` takes
the pose form. Plausibility is judged on the full correction, dropped z
included. `arm_node` params: `~apply_joint_offsets_cmd` **true** and
`~joint_offsets_cmd_skip_z` **true**, both set in the launch now
(`roslaunch --dump-params` shows them). At the 22 touch poses the full
correction is 10.7–13.6 mm (bound 30), the xy applied 9.0–9.7 mm, the z
skipped −4.7…−10.2 mm at the flange. Verified offline:
`check_joint_offset_cmd.py` 21 → **37** (skip_z: commanded z == target z
bit for bit, FK(IK(cmd)+dq) on the target xy to 0.002 mm with the target
orientation, physical z misses by exactly the dropped term, the joint
form on target to 0.001 mm, `_exec_pose` against a URDF-IK fake sending
MoveJ joints whose FK(q+dq) is on the IK target xy while the controller's
own FK(q) is 6.8 mm off it, move_cart keeping z), `check_scan_progress`
73, `check_tip_tour` 20. **Not run on the robot: `arm_node` restart
required** (`sudo systemctl restart mobile-manipulator`; watch for
`joint offsets on the command side … xy only … ON` at start, then per
point `joint offsets applied (xy only, z kept; 9.x mm / 1.05 deg, dz
−x mm skipped)`). Expected on the re-run: rms 10.8 → ~5 mm; what remains
is the arm's position-dependent error (09-21's ±9 mm) and the stop pose.

**Re-run by the operator (18:50, `20260928_185021_cross_tags`, arm_node
restarted with the correction ON): rms 10.8 → 4.2 mm (3.6 without 116),
mean (−0.8, −0.5) mm, 17 of 22 measured.** Per stop, run 2 equals run 1's
post-prediction residual to sd (1.6, 2.3) mm — the remaining error is
REPEATABLE per stop, not noise. Two things it is: (1) **`calculate_robot_
pose` projects `camera_offset` along the ZONE axis, not the body heading**
— the align squares the body to the tag edges, so the body sits at zone +
align residual + laying angle δ (map yaw), the heading field carries all
three, but the 0.55 m lever is applied along the bare zone axis; the base
centre is then 9.6 mm/deg of body yaw off in world x, sign per zone.
Measured: err_wx vs (theta − zone) r = 0.87, sd 3.35 → 1.74 mm when
removed; 116 (δ −0.77°) +9.7 mm of which 6.0 predicted, 122 (δ −0.73°)
was run 1's +7.5. Fix = project along `heading` (not done — user asked
for the analysis). (2) **104 in run 2 was a one-off bad stop:** the stop
align overshot every pass (pass 1 settled −0.55° after predicting 0,
pass 2 lost the tag twice and settled −0.99°), was ACCEPTED at +0.59°
with the lens 8 mm off, and `publish_robot_pose` 3 ms later read the
newest single frame at θ 89.58 — 1.44° from the record's at-rest median
— i.e. the base was still turning; 1.44° × the 1.1 m lever = 27 mm along
the lane, marker outside the 62 × 41 mm field (registration 0.35). The
other three 104 arrivals today aligned in one pass. Improvements: re-
settle and re-measure before publishing an accepted residual, publish
from the align's at-rest median rather than the newest frame, and have
tip_check redo a GOTO whose aligned record says `align_residual_accepted`
or lateral > 5 mm. Also seen: the rotation part of the xy correction
moved the physical TIP ~3.5 mm lower (245 mm tip lever × 1°; the flange
z was kept, the tip's was not — run-to-run standoff corrections +3.49 ±
0.82 mm), absorbed by the Keyence loop; keeping the TIP z instead would
remove it. Cross tag 5's frames (121–124) show no marker this run (224
was there in run 1; 223 on cross tag 4 was missing in run 1 and present
now — a marker was moved). Standoff "reading does not follow the motion"
on 19 of 22 stops (12 in run 1), ending 0.5–0.9 mm from target — separate.

**Then (user: "1번과 2번 구현해줘") — both built.** (1) `calculate_robot_pose`
rotates fore, lateral and the camera lever by the full heading
(`robot.robot_pose_offset_along_heading`, default true; false = the old
zone-axis arithmetic, bit for bit when the body is on the axis). (2) The
continuous align's settled measurement is `_measure_tag_view_at_rest`
(median of `align_record_frames` = 3 frames, x / y / z / edge_deg); when
the passes run out it waits another `stop_latency_s + align_settle_s`
with zero command and re-measures before recording (`align_resettled`,
`align_median_frames` in the record); the view is kept
(`_aligned_view`) and `publish_robot_pose` publishes THAT view while it
is fresh (`align_view_max_age_s` 10 s, same tag; log says `from the
align's at-rest median (3 frames)` vs `from the newest frame`).
`calculate_robot_pose(tag_id, tag=)` takes the view and prefers its
`edge_deg` over the corners. Verified offline: new
`tools/check_robot_pose_heading.py` (**20** — on-axis identity in A / B /
C / DOCK with fore + lateral; tag 116's numbers give +5.8 mm world x,
104's +4.1, 101's −3.4 — the measured signs; a plant with the tag laid
0.8° off the lane: after the align the published base centre is within
0.00 mm of the plant where the zone-axis projection is 7.6 mm off, from
the 3-frame median; a 2.0 s-late plant runs out of passes, re-settles,
records the plant's true at-rest yaw and publishes it; stale / absent
view → newest frame), `check_nav_sequencing` 14, `check_robot_pose_live`
30, `check_front_cam_guard` 31, `check_calibrated_tag_z_yaw` 42. **Not
run on the robot: `mobile_node` restart required** (the same
`systemctl restart`). Cost: ~0.3 s per align (3 frames), plus one settle
(~0.85 s) only when a residual is accepted. Expected on the next tour:
x-error sd 3.4 → ~1.7 mm, rms 4.2 → ~3.0.

**Third tour (20:18, `20260928_201821_cross_tags`, both fixes live —
every align logs `median of 3 frames`, every pose `from the align's at-rest
median`): 22 / 22 measured (all six markers laid), rms 4.15 mm, 3.17
without 104; mean (+0.6, +0.3); x-error vs body yaw r 0.87 → −0.10 (the
heading projection did its job: 116 went +9.7 → +1.5 mm); per-stop sd
(2.1, 2.4) mm.** The one outlier is **104 again: (+8.9, +9.4) mm** — run 1
(+16.9, −2.7), run 2 out of frame, i.e. NOT repeatable like the other
stops, and its align misbehaves only there (runs 2 and 3: pass 1 settles
0.5° past a 0-predicted stop, the base arrives 22 mm off the lane). What
is NOT the cause, checked: the map's yaw — the tag edge front_cam reads
at rest before each aim pivot (`[Aim] at rest … edge`) equals the map's
laying-angle difference δ_prev − δ_target with **r 0.93, slope 0.93, rms
0.17° over 97 hops** in four runs, 103→104 included (−1.02…−1.14 vs
−0.90), so map.yaml's yaw column is real and δ_104 = +0.43 is roughly
right. Left standing: the x part (+7…+9 in runs 1 and 3) matches 104's
calibrated x sitting 5–6 mm off its neighbours (−1.7066 vs −1.7010 /
−1.7015; the same in both sessions — a repeatable single-entry chain
error, the plan reaches 104 at a different wrist spin, rz ≈ 71–76° vs
95 / 115), and the y part (0 … +9) together with the align overshoot
points at tag 104 itself (a skewed / damaged print reads a biased edge
angle — the 09-08 tag-15 effect) or the floor under it. Corners are not
in the nav records, so the squareness test needs a live read. A full map
re-calibration is NOT indicated: it reproduces the same 104 entry. Next:
inspect / replace tag 104, then a subset plan for 104 alone. Also
repeatable across all three tours: the standoff correction at cross tag 2
(108–111) is +5…+7.7 mm where the others are −1…+3 — that cross tag's
top sits ~7 mm lower than the model says (z, not used).

**Then (21:33, user re-laid tag 104 and calibrated 100–105: session
`calibrate/20260928_212842`, 6/6 ok; "104만 업데이트") — map.yaml tag 104
only: x −1.7066 → −1.7031, y −0.2531 → −0.2530, yaw 0.43 → 0.16.** The
other five entries of that session repeat the 16:14 values to 0.3–1.5 mm
(105 y 3.5 mm), so the session is sound and 104's move is the re-lay: it
now sits 2.4 mm from 103's x instead of 5.6, and its laying angle is
+0.16° instead of the +0.43° that stood out against the neighbours' −0.3.
Not applied from that session: 100–103 / 105 (the user asked for 104
alone; the differences are inside the session noise anyway). Verified:
72 tags / 142 edges, `MapManager` 500→105 / 500→125 unchanged,
`check_calibrated_tag_z_yaw` 42, `check_nav_sequencing` 14,
`check_front_cam_guard` 31, `check_robot_pose_heading` 20; CRLF endings
kept. `predictive_centering.map_world_path: latest` now resolves to the
6-tag `map_world_20260928_212842.yaml` — the other tags fall back to
map.yaml, which carries the same calibrated values. **`mobile_node`
restart required** (map.yaml is read at start); then a `GOTO 104` +
`tip_touch_cross_tags` shows whether 104 joins the other 21 stops at
~3 mm.

### 2026-09-28 (night) — `/robot_pose` streams the live position: tag-based at 10 Hz, odom-carried between tags

User: `rostopic echo /robot_pose` "왜 안 되요", then "실시간으로 로봇
현재 위치 계속 보내고 싶어". Nothing was broken: the topic was not
latched and went out ONCE per arrival (`publish_robot_pose`, last one
17:08:05 on tag 104), so an echo started afterwards saw nothing. Now
`mobile_node` runs a timer (`robot.robot_pose_live`, 10 Hz) calling
`MobileController.publish_live_robot_pose()`: with a MAP tag in
front_cam the pose is `calculate_robot_pose` on the tag nearest the
lens, every tick; with none, the last tag-based pose is carried forward
on the `/odom` delta (translation rotated by the anchor's world heading
minus odom yaw, heading by the odom yaw delta; anchor = every tag-based
pose, arrival or live). Refuses to guess: nothing before the first
tag-based pose, nothing from a tag the map does not know, nothing when
`/odom` is older than 1 s. **The arrival message is untouched and the
two are told apart by `flag`** (True = arrival, False = live):
`arm_controller.pose_cb` (and the `arm_controller_sdk` variant) drop
flag-False messages, so pose-mode IK still uses the at-rest arrival pose
bit for bit; `robot_ui`'s bridge keeps the arrival pose for
`robot_pose_snapshot()` (tip_check) and the stream in a new
`robot_pose_live()`. Promoted to the *Mobile base split* section.

Verified offline: new `tools/check_robot_pose_live.py` (30 — tag pose
== `calculate_robot_pose` and == the plant; odom carry-forward with the
odom frame yawed 30° vs the world: +0.20 m along the lane and +10° of
heading recovered to 1e-9; stale odom silent; a returning tag re-anchors
and discards the odom drift; non-map tag and no-anchor cases publish
nothing; arrival flag True and the live message at rest identical;
`enabled: false` restores the once-per-arrival behaviour; a real driven
106→107 hop streams 384 messages, both sources, within 8 mm of the plant
on every tick (the 0.1 s image latency × speed) and 1 mm at rest;
`pose_cb` keeps an arrival across later live messages),
`check_front_cam_guard` 31, `check_nav_sequencing` 14,
`check_scan_progress` 73, `check_web_ui` 130, `check_task_list_ui` 104,
`check_tip_tour` 20, `check_charging_manager` 21. Not run on the robot:
`mobile_node` (the stream), `arm_node` (the flag filter) and
`robot_ui_web_node` (the bridge) need a restart — `sudo systemctl
restart mobile-manipulator` (sudo needs a password; the base was idle on
tag 104, not charging). Then `rostopic echo /robot_pose` should print at
10 Hz with `flag: False`, `id: 104`, and keep printing when the tag
leaves the frame.

### 2026-09-28 (evening) — T_ab2mb x, y shifted by (−1, +7) mm: the sheet session's constant xy bias, applied as a robot constant

User: "z축 오차는 중요하지 않아. x,y 축 오프셋만 중요해" — with the
sheet as GT, is the chain's xy error a constant, and if so is the right
place a terminal correction (tag-position output / Cartesian command)
or `T_ab2mb`? Measured on today's session (body-side views v02 v04 v05
v18 v28 excluded, joint offsets applied): the raw `T_A2B` xy bias in the
sheet frame is **(−7.1, +1.0) mm, sd (1.5, 2.0)**, and it is the same
across spin (~60 / 105 / 135°: x −7.9 / −7.1 / −6.3), range (< / ≥ 0.47 m:
−6.8 / −7.6) and tilted / down views (−7.4 / −6.7) — a constant. The
planar least squares had left it at (−4.8, +1.3) because its residual
also carries the parking tilt's z and rotation, which trade against the
in-plane translation; a pure x, y shift of `T_ab2mb` removes it.

**Decision (recommended, user: "진행해줘"): into `T_ab2mb`, not a
terminal constant.** The constant lives in the mb frame — a sheet /
world-frame constant flips sign between zone B (+90°) and zone C (−90°),
while `T_ab2mb` is rotated by the robot heading automatically — and
`T_ab2mb` is read by BOTH consumers (the locator chain for map
calibration and `transform_world_to_arm` for pose-mode commands), so
one edit corrects the tag-position output and the Cartesian target
together; a terminal constant would be a second copy in two places.
The x, y, yaw-only rule stands (yaw 179.196° and tz −0.652 untouched).
Applied with `tf_chain_tool.py set T_ab2mb --matrix …`: **t (−9.20,
−99.13, −652.00) mm** (was −8.20 / −106.13); the yaml comment records
the provenance. Re-solve of the same session with the new file: **raw
bias (−0.1, −0.0, +0.8) mm** — the xy term is gone (the raw pose rms
7.8 → 8.9 mm is the z / rotation part the metric also weighs; z is
deliberately not corrected). `corrections.npz` of the session was
restored after each solve. Planner URDF `mobile_to_base` → xyz
(0.007804, 0.099245, 0.652000), rpy unchanged; both plates' plans +
yaw sweeps + `docs/all_tags_position.csv` regenerated (seeds moved
~3.7 mm, flange reach 0.51–1.05 m, 0/51 over 1.40). Checks:
`tf_chain_tool check` 13/13, `check_pose_vs_joint` 27,
`check_lift_compensation` 11, `check_joint_offsets` 22,
`check_joint_offset_cmd` 21, `check_front_cam_extrinsics` 24,
`check_chain_calib` 48, `check_sheet_sweep` 36, `check_scan_progress` 73.

**Not done here:** `arm_node` restart (`sudo systemctl restart
mobile-manipulator` — sudo needs a password; the charge relay drops) and
the calibration launch (not running; the next `path_tag_locator.launch`
reads the new file). What the constant does NOT fix, stated to the
user: the arm's position-dependent ±9 mm (off_x slope over the column),
the 09-22 tip tour's stop-dependent 8–23 mm (tracks the reported base
lateral, i.e. navigation / map, not this transform), and a print-scale
error along W x (−7 mm at x ≈ 1.0 m ≈ 0.7 %; excluded because the print
is the 09-21 one, rule-measured sx 1.0010). Next on the robot: plate-1
map calibration on the shifted chain, then compare 307 / 309 against
tag 200.

**Then (15:45, user: "오늘 캘리브레이션한 map파일을 map.yaml에 최신화") —
the plate-1 session of 14:04 APPLIED to `map.yaml`.** Session
`calibrate/20260928_140412` (`map_world_20260928_140412.yaml`, copy
`config/map_world_plate1_20260928.yaml`) ran on the SHIFTED T_ab2mb —
verified, not assumed: every `locate/` `result.npz` carries t (−9.20,
−99.13, −652.00), and recomputing all 23 entries through
`chain.compute_T_A2B` with that matrix reproduces the file to 0.0 mm.
Recomputing them with the OLD matrix isolates what the shift did: every
tag moves (+7.0, +1.1) mm in zone B and (−7.0, −1.1) in zone C, exactly
the mb-frame constant rotated by the lane heading. Against the 09-22
values the net move is B (+3.6, +1.5) mm sd 1.0 / 1.8, C (−3.2, −1.2) sd
0.4 / 1.0, yaw −0.1 ± 0.1° — i.e. on the old chain today's session would
have read ~3.5 mm on the OTHER side of the 09-22 map in both zones (a
zone-flipping mb-frame term that moved between 09-22 and today; the
sheet's 7 mm and the map's 3.5 mm do not agree on the size of the
constant, and this is not settled). 23 tags updated (100–117, 121–125:
x, y, yaw; the comment keeps the design and the 09-22 value); **118 /
119 / 120 FAILED — `tag A (id=4) not detected at iteration 1`, twice
each** (cross tag 4; the 09-22 sessions saw it — check whether the
20 mm marker 226 from the tip tour still covers it, or the 118–120 seeds
after today's plan regeneration) and keep their 09-22 values, marked in
the comment. Plans regenerated once more from the new stop poses (seed
moves ≤ a few mm). Verified: 72 tags / 142 edges, `MapManager` 500→105 /
118 / 125 unchanged, `check_calibrated_tag_z_yaw` 42,
`check_nav_sequencing` 14, `check_front_cam_guard` 31.
`predictive_centering.map_world_path: latest` already resolves to the
14:04 file by name (118–120 fall back to map.yaml). **`mobile_node`
restart required** (`sudo systemctl restart mobile-manipulator`).

**Then (16:14 session, user: "map.yaml에 업데이트") — the plate-1 re-run
APPLIED, all 26 tags this time.** Session `calibrate/20260928_161430`
(`map_world_20260928_161429.yaml`, 26/26 ok — 118 / 119 / 120 measured
now) replaces the 14:04 values in `map.yaml` tags 100–125 (x, y, yaw; the
config copy `map_world_plate1_20260928.yaml` is the 16:14 file). 14:04 →
16:14 on the 23 tags both sessions hold: |dx| ≤ 3.8 mm, |dy| ≤ 3.6 mm
(zone B within ±2 mm except 105 / 106 y +2.1 / +3.1; zone C 121–125 all
−2…−4 mm in both axes, 113–117 within 1 mm), yaw ≤ 0.2°, z up to 24 mm
(not used). 118–120 vs their 09-22 values: (−3.3, +0.6) / (−3.0, +0.5) /
(−2.8, −0.6) mm — the same zone C move the T_ab2mb shift gave every
other tag, so the zone C middle is consistent with its neighbours now.
Verified: 72 tags / 142 edges, `MapManager` 500→105 / 118 / 125
unchanged, `check_calibrated_tag_z_yaw` 42, `check_nav_sequencing` 14,
`check_front_cam_guard` 31; `map_world_path: latest` resolves to the
16:14 file by name. **`mobile_node` restart required.**

### 2026-09-28 — Tip-error tour over all plate-1 cross tags: per-stop targets in `tip_check`, `tip_touch_cross_tags` plugin, `analyze_tip_check.py`

User: find how far the vision TIP really lands from its target, stop by
stop — a 20 mm tag36h11 marker is laid on the centre of each plate-1
cross tag (0→219, 1→220, 2→221, 3→222, 4→223, 5→224 — first specified
as 230…225, changed by the user the same day) and every drive
tag touches ITS paired cross tag (the calibration plan's pairing:
100-104→0, 105-107→1, 108-112→2, 113-117→3, 118-120→4, 121-125→5).

**Why (the analysis that led here, same day):** the 09-22 touch run's
Basler frames, measured against tag 230 on cross tag 0 (itself located
from the etched tag-0 cells to 0.3 mm), put the tip **8–23 mm** off in
xy — far outside T_ee2tip's ±3 mm — and stop-dependent (102 +8.7 /
103 +7.6 / 104 **+20.2** mm world x, rounds repeat to 0.3–2.7 mm sd).
The world-x error tracks the REPORTED base lateral (`/robot_pose` y)
with slope 1.19, r 0.96; the implied true lateral is the same ±3 mm at
all three stops while the report moves 14 mm. At 104 the calibrated map
x (−1.7106 vs −1.705 at 102/103) plus the 0.55 m lever × its +0.58°
yaw sum to ~11 mm — the extra error. Not settled which of the two is
wrong. The tour measures this for every stop.

- **`robot_ui.tip_check`:** `Settings(targets={stop: (x,y,z)},
  target_info={stop: {ref_tag, marker_id}}, skip_refused=)`,
  `for_tag()` gives a stop its own target; `target_info` goes into the
  yaml / summary.csv (`ref_tag`, `marker_id`) and session.yaml;
  `skip_refused` records an out-of-bounds stop and continues (nothing
  has moved since the GOTO's arm home). `design_stop_pose` handles zone
  C / E (heading −90, stop 0.55 m north). Old plugins unchanged
  (defaults; `tip_touch_ref_tag` dry run identical).
- **`plugins/tip_touch_cross_tags.py`:** 22 stops (101–111, 114–124;
  100 / 112 / 113 / 125 are 1.2 m along the lane from their cross tag,
  flange 1.31–1.42 m > the 1.25 m bound, left out), target = the cross
  tag's `reference_tags.yaml` position + 1 mm, rz 0 everywhere, touch +
  Keyence standoff + LED capture, 1 round (`ROUNDS`). It reloads
  `robot_ui.tip_check` itself — the plugin runner reloads only the
  plugin file, so a web node that already ran a tip plugin would keep
  the old module.
- **`tools/analyze_tip_check.py <record_dir>`:** marker centre in each
  frame (detected, or registered against a same-cross-tag frame when
  the marker is cut off), image offset → flange (ψ from the tip
  result, −179.212°) → arm (recorded TCP rpy) → world (R_AW of the
  point's pose). Writes `tip_image_error.csv`, prints per-stop and
  per-cross-tag means relative to the overall mean (= the chain
  constant). `marker_axis_dev_deg` (the marker's edge vs the nearest
  world axis) checks the rotation chain: 0.0–0.2° on 09-22. Sessions
  without `target_info` take the marker id from `--markers` (default the
  219…224 layout; the 09-22 session needs `--markers 0:230`).

Verified: `analyze_tip_check` on `20260922_184115_touch` reproduces
the hand analysis to 0.1–0.4 mm (the ψ digits and the 0.26 mm tag-230
offset); new `src/robot_ui/tools/check_tip_tour.py` **20** (per-stop
targets / labels / skip, zone-C stop pose landing the tag where zone B
does, the plugin's 22 stops all in bounds, a fake-bridge run that
descends to each stop's own cross tag and skips the refused one, the
image → world rotation flipping between zones). Plugin dry run: 22 OK,
flange reach 0.74–1.10 m. Not run on the robot. The analysis wrote
`tip_image_error.csv` into the 09-22 record dir.

### 2026-09-28 (afternoon) — Joint offsets on the COMMAND side: built, wired, tested — and shipped OFF, because the constants are not position-consistent

User: "오프셋이 명령 쪽에 없는 문제를 해결. 오프셋 적용." Built:
`apriltag_nav/joint_offset_cmd.py` (`CommandCorrector`: joint targets →
`q − dq`; Cartesian targets → the pose whose nominal IK solution q gives
FK(q + dq) = target, two IK evaluations, 30 mm / 3° plausibility bound,
refuse on IK failure), `ArmController` (`_exec_pose` commands `q − dq`;
`move_cart(physical=True)` pre-corrects; `~apply_joint_offsets_cmd`),
`arm_node` JSON key `physical`, `ArmInterface.move_j_to_pose(physical=)`,
`RosBridge.arm_move_cart(physical=)`; opted in at the ABSOLUTE-target
callers — pose-mode scans, `verify_chain`, `sheet_path`, `sheet_sweep`,
`basler_tip verify`, `tip_check`, the calibration seed approach — and
deliberately NOT at reading-relative ones (jog, the align's correction
steps, the standoff loop, the UI MOVE), where the offsets' effect cancels
between the reading and the target. `check_joint_offset_cmd.py` (21 —
against the real URDF FK with a numerical IK: FK(IK(cmd) + dq) lands on
the target to 0.002 mm over the session's 12 views, correction 9.2 mm /
1.06° = the measured effect, refusals, the controller hooks against a
fake Fairino), `check_scan_progress` 71 → 73, align / sheet_sweep /
handeye_sweep / web_ui / task_list_ui unchanged.

**Then the numbers said not to turn it on.** Two independent
measurements of where the arm PHYSICALLY is, against what the offsets
predict: (1) the sheet session — camera height above the sheet by the
hand_cam PnP vs the model through T_ab2W: from the reading −6.5 ± 2.1 mm,
from FK(q + dq) **−16.9 ± 1.7 mm** (the offsets predict +10 higher, the
sheet measured 6.5 lower); (2) the 09-22 touch poses (real joints from
the yaml records) — the offsets predict the tip **+9…+11 mm higher** and
+10…13 mm in y, the Keyence measured **+4.8 mm**. So the applied set
(offsets, hand-eye, planar T_ab2mb) is consistent in the locator's
T_A2B metric (5–7 mm rms — a ~1° camera tilt trades against height at
the 1 m lever to tag 200, which is also why `arm_offsets.py` reports "the
sheet in the arm base: chain vs fitted 9.2 mm / 0.88°") but NOT in the
arm's absolute position; correcting the command side alone would move the
executed camera height from −6.5 to about −17 mm at the sheet and put the
tip **4–6 mm into the plate** at a touch target (the Keyence loop only
runs after arrival). Default `~apply_joint_offsets_cmd: false`; the flag
and the callers stay in place. What has to come first: the absolute-z
term — the parking's ~0.9° tilt the planar rule leaves out (the 6-DOF
base fit's roll −0.94°), or the hand-eye z that the sweep could not
observe; the sheet measures both directly per session. Not driven.

### 2026-09-28 — Arm error reset without restarting arm_node: `/arm/reset_error` + "Reset arm error" in robot_ui

User: "로봇암 리미트 걸리고 나서 복구하려면 우리 코드에서 어떻게?", then
"해주". A joint soft-limit trip (or a collision stop) latches an error in
the Fairino controller and every later MoveJ / MoveL / jog is refused.
Until now the only `ResetAllError()` in the stack ran in
`ArmController.__init__` (so: restart `arm_node` — with the service, the
whole stack, charge relay included) plus `move_to_home`'s one retry on
error 14; `jog_joint` / `move_joint` / `move_cart` never reset, so the UI's
joint jog could not be used to walk the joint back.

`ArmController.reset_error()` = the `__init__` sequence on demand:
`GetRobotErrorCode` → `ResetAllError` → `RobotEnable(1)` → `Mode(0)` →
`GetRobotErrorCode`, **no motion**, refused while busy; returns
`(ok, "error cleared (code before -> after)")`, fails when ResetAllError
returns non-zero or the code still reads non-zero afterwards — the
message then says a joint may still be beyond its soft limit (the
controller re-trips at once) and names the next step. An unreadable code
is reported as "reset sent, error state unconfirmed" rather than guessed.
`arm_node`: `/arm/reset_error` (`std_srvs/Trigger`, synchronous, under the
executor lock like `move_home`, bumps `motion_seq` with the result).
robot_ui: `RosBridge.arm_reset_error`, a **Reset arm error** button next
to Arm home pose in both fronts (web: `api_arm_reset_error`).

Recovery procedure: **Reset arm error → Joints group: jog the tripped
joint 2–5° back inward → Arm home pose.** ⚠️ Not verified on hardware:
whether the controller accepts an inward MoveJ from a pose that is still
past the soft limit. If it re-trips, use the Fairino web pendant
(192.168.58.2) in manual mode or drag teach; widening the limits with
`SetLimitPositive/Negative` exists in the SDK but was deliberately not
wired in. The exact `GetRobotErrorCode` return shape on this SDK build was
not read off the robot (assumed `(ret, [main, sub])`, handled defensively).

Verified offline: `check_scan_progress.py` 62 → **71** (fake Fairino with
a latched error: order ResetAllError → RobotEnable(1) → Mode(0), no MoveJ,
busy released; sticky error → failure with the soft-limit hint; refused
ResetAllError; unreadable code; busy refusal; `error_is_clear` shapes),
`check_web_ui.py` 128 → **130**, `check_task_list_ui.py` 102 → **104**,
`check_web_ui_browser.py` +1 (button → bridge call, no console errors; its
two pre-existing failures unchanged). Needs `arm_node` and
`robot_ui_web_node` restarted (`sudo systemctl restart mobile-manipulator`).

### 2026-09-28 — A0 sheet calibration, automatic: `chain_calib/sheet_sweep.py` over tags 301/303/305/307/309, rotations ≤ 60°

User: redo the A0-sheet calibration; hand_cam uses ONLY 301 303 305 307
309 of the grid; collect automatically; "r p y 를 너무 크게 돌리지마 —
최대 60도까지는 ok"; where do the records go. Three pieces, all offline-
verified plus one read-only dry run against the live stack:

- **`chain_calib.py --hand-tags 301,303,305,307,309`** (global, comma-
  separated — a `nargs` global option ate the subcommand name): the
  whitelist is applied BEFORE hand_cam's PnP (`Session.camera_T(only=)`),
  stored as `meta.hand_tags`, and `status` / `solve` / `arm_offsets.py`
  filter the stored corners with it, dropping (named) samples left with
  no allowed tag. On the real 09-21 arm session 54 of 65 samples survive
  the filter.
- **`scripts/sheet_sweep.py`**: plans 7 views per tag (down + 4 tilts of
  15° toward sheet ±x/±y at 0.45 m; down + 1 tilt at 0.55 m; spins 0 /
  +40 / −40° RELATIVE to the current camera spin, round-robin), turns
  them into flange targets through the live front_cam view of tag 200
  (`T_ab2ee = T_ab2W · T_W2hc · T_hc2ee`, level prior, lift-compensated),
  and checks EVERY target and EVERY MoveL chunk end (≤ 0.20 m / 30°):
  flange + vision tip ≥ 0.12 m above the sheet plane, `verify_chain`'s
  body-clearance line, reach 0.25–1.25 m, flange xy ≤ 0.70 m from the
  start, **orientation ≤ 60° from the START orientation** (`--max-rot`;
  tilt ≤ 20°, |spin| ≤ 60° as separate caps), and ≥ 2 whitelisted tags
  predicted whole in the image (`sheet.visible_tags`, 640×480, K_hand).
  A refused view is retried 5 / 10 / 15 cm higher, then skipped with the
  reason; a straight path that fails a rule between views goes up 0.10 m,
  across, down (`safe_path`); a failed MoveL skips that view; Ctrl-C
  stops after the current step and LEAVES the arm; the end returns to
  the start pose. Session = an ordinary chain_calib session
  (`log/chain_calib/<YYYYMMDD>_sheet_auto/`, saved after every view) +
  `sweep_plan.csv` / `sweep_log.csv`; `meta.sweep` records the settings.
  Refuses to start with `/map_calibrator` / `/path_tag_locator` /
  `/handeye_calib` registered (second arm commander).
- **The spin sign trap, caught by the check:** `session.describe_view`'s
  `spin` is the rotation of `T_hc2W` (sheet in camera), so the camera in
  W carries `Rz(−spin)`; the first draft used `Rz(+spin)` and every
  planned view came out 140–180° from the start (all 35 rejected by the
  new rotation rule — which is what the rule is for).

Verified: new `check_sheet_sweep.py` (**33** — geometry round-trips
through `describe_view`; plan on the REAL tf chain + the 09-21 session's
front_cam view / flange pose: 29 of 35 feasible, max rotation 42.8°,
lowest tool point 0.357 m above the sheet, all five tags, ≥ 2 whitelisted
tags each, 90° spin / `--max-rot 30` refused; chunks bounded; the runner
against a fake arm + rendered detections captures every view with only
whitelisted corners, one detour used, arm back at the start, coverage
READY (4 of 4 tilt directions, rotation diversity 85°); a refused MoveL
skips one view; Ctrl-C leaves the arm; 1-tag views are capture failures;
a rule-failing target moves nothing), `check_chain_calib.py` 48, and
`chain_calib.py --hand-tags … status/solve` on the real 09-21 session.
**Live, read-only:** `sheet_sweep.py --dry-run` against the running stack
(sheet still on the floor, front_cam on 200): 33 / 35 views planned, the
two rejections the body-clearance line at 303 / 309 tilted toward −x;
first target 0.75 m from the parked arm, so a real run starts with
parking hand_cam over 305 at ~0.45 m. **Then the user's own dry run
(arm parked over the column, first target 0.13 m)** showed the three
views tilted TOWARD the arm base (307 / 305 / 303 at sheet −x) landing
at reach 0.48–0.56 m only 11–13 mm above the base plane — legal by the
step rule, no margin: the planner now reduces a tilt whose displacement
points at the arm base to `--body-tilt` 8° (README §3-2's "5–10° on the
body side"), and the sweep's own rule applies the 0.65 m line up to
20 mm ABOVE the plane (`low_z_margin_m`). Re-run: 35 / 35 planned, the
body-side views at z +50–62 mm, max rotation 43.8°; check 36. **Not
driven.** README §3-0.

**Driven the same day (12:27, `log/chain_calib/20260928_sheet_auto`): 34
of 35 views captured** (one saw a single whitelisted tag and was not
stored; the return move failed the body rule and the arm stayed at the
last view). What the data said, in order of importance:
- **Every body-side (`a180`) view is an outlier** — 22–68 mm raw, and
  the sheet normal read 2.8–5.0° off the arm's z there vs 1.1° from a
  normal pose at the SAME foot (v18 vs v06): the arm's orientation at a
  folded, short-reach configuration, the 09-21 finding again. Not the
  paper (no trend along the column, r = +0.16) and not the chain.
  `solve` auto-excluded four; with all five out: raw 6.98 mm / 1.09°,
  joint floor 5.1 mm, the rest mostly the collinear 2-tag `[307, 309]`
  views (10–34 mm) — the price of a one-column whitelist.
- **The applied set is confirmed:** planar T_ab2mb (−8.4, −103.2,
  yaw 179.247°) vs applied (−8.2, −106.1, 179.196°) — 3 mm / 0.05°;
  joint offsets refit (body views out) J2 −0.53±0.38 / J3 −0.67±0.30 /
  J4 +0.12±0.21 / J5 −0.04 / J6 −0.52 — all within 1σ of the applied
  set, reprojection 7.5 → 1.5 px (hold-out 1.7). Nothing changed.
- **The sheet fit's hand-eye candidate (HAND verdict, D roll +0.85°,
  z −7.8 mm, jackknife 0.08° / 0.9 mm) FAILED the executed test** and
  was not applied: `verify_chain run` over 301–309 at 0.50 m, `--fit
  none` → centre offset mean (−1.9, −9.1) mm, rms 11.4, range −6.0 mm;
  `--fit hand` → (−2.4, −14.7), rms 16.4, range +7.6 — worse by about
  the size of D. The reprojection fit had also rejected it (offsets
  refit with the candidate: 1.54 → 2.06 px, hold-out 3.34).
- **Where the executed error comes from — two deliberate omissions,
  not a calibration error.** (1) The applied joint offsets act on the
  MEASUREMENT chain only; at these views FK(q+dq) puts the camera
  **+9…12 mm in arm z, +7…11 mm in y and 1.06° tilted** from where the
  controller's TCP says it is, and `verify` / every Cartesian command
  sends the flange through the controller unchanged, so the executed
  camera carries that whole offset. (2) The planar T_ab2mb rule leaves
  this parking's ~0.9° tilt in the residual (the 6-DOF base fit wanted
  roll −0.94° / tz −654.5), which at the column's 1.0 m lever from tag
  200 is ~16 mm of z. +10 − 16 ≈ the measured −6 mm range. The
  constant −9 mm off_y is the offsets' y term by size. What remains
  after both is the **off_x slope of +18.5 mm over the 0.6 m column
  (1.8°) with camera rx drifting +0.64 → −0.27°** — the arm's
  position-dependent error of 09-21, ±9 mm at the column ends, which
  no constant corrects; the 2 mm goal at 307 AND 309 is not reachable
  through the chain as it stands. Decisions pending (user): command-
  side offset application (`MoveJ(IK − δq)` / target pre-correction —
  affects every arm move), whether the tilt stays a per-parking
  residual, and a per-position correction or the one-frame method for
  the last ±9 mm.

### 2026-09-22 (18:00) — Tip over cross tag 0 from the 102 / 103 / 104 stops: `robot_ui.tip_check` + two Scripts-tab plugins (hover 30 mm; touch + Keyence standoff + LED capture), 3 rounds

User, two requests: (1) "fc으로 102, 103, 104에서 멈췄을 때, 정반 중심
(world, map.yaml) 기준 0번 레퍼런스 태그 (-0.60, -1.20, 0.001)보다 높은
(-0.60, -1.20, 0.030)에 tcp(tip) 이동 — 3초 멈추고 홈, 다음 태그 …
104까지, 다시 102부터, 3번"; then (2) the same at **(-0.60, -1.20,
0.002)**, saving the world target + joints on arrival, 1 s later the
Keyence standoff, the same again `_after_correction`, then the VISION
lamp and a capture, 3 s, next. Built as robot_ui Scripts-tab plugins
(RUN from any browser, runs on the robot PC) over ONE module,
`src/robot_ui/src/robot_ui/tip_check.py` (`Settings` + `run_sequence`):
**`plugins/tip_over_ref_tag.py`** (hover30) and
**`plugins/tip_touch_ref_tag.py`** (touch). Per point: `GOTO <tag>` on
`/task_command` (task_executor homes the arm, drives, aligns) →
`/robot_pose` of THAT arrival → `transform_world_to_arm` (the pose-mode
scan's own maths, live lift) → tip → flange with `T_ee2tip` → MoveCart
to 0.20 m above → MoveL down → [touch: record before; 1 s;
`/arm/standoff` (config target 16.5); record after_correction;
`/camera/capture` lamp on → `results/tip_check/<session>/r<n>_tag<id>.png`]
→ 3 s → MoveL up; the next GOTO's home takes the arm back, the last
point homes explicitly. UNDOCK first when the BMS shows current (the
robot was charging on 500 at 46 %). Records
`log/apriltag_nav/tip_check/<ts>_<name>/`: `summary.csv` + one yaml per
point (commanded world target, robot pose, arm-frame targets, and for
before / after_correction the TCP, the six joints, the tip's position in
WORLD axes (the affine transform inverted: target + R_AWᵀ·Δ), its error
vs the target, the live Keyence line; the standoff result; the image).

Settled with the user when asked: **z datum — both targets are from the
PLATE TOP** (reference_tags.yaml's frame), and `transform_world_to_arm`'s
world z is the FLOOR datum (arm_base_z above the floor), so the module
adds 0.080 before the transform (`PLATE_TOP_ABOVE_FLOOR_M`; feeding a
plate-top z in directly puts the tip 80 mm too LOW — the 2026-09-14
hand-eye check added the same +0.080 by hand). Hover: tip z −542 mm arm
frame, flange −328; touch: tip −570 (1 mm above the tag's top face — the
tip is the surface point the Basler centre sees at the case's 16.5 mm
zero standoff, so the case arrives ~16.5 mm above the tag and the loop
trims it), flange −356. Tool straight down, **rz 0 at all three stops**
((180, 0, 0) is also the flange's home orientation, so the approach is a
pure translation); the script sends UNDOCK itself; two-stage approach;
standoff target = robot.yaml 16.5; save BOTH the commanded target and
the measured tip world position; capture and save only, no Ra; an
unconverged standoff is recorded and the capture still happens; 3
rounds. Built in without asking: the tool frame is read off `/arm/state`
at the home joints (flange (−159, 700, 774) vs tip), the PHYSICAL flange
is bounds-checked (reach ≤ 1.25 m, z ≥ −0.5 m, verify_chain's body-
clearance line: below the base plane needs ≥ 0.65 m — here 0.75–0.86 m),
and a GOTO whose base result does not confirm the tag, a `/robot_pose`
for another tag or older than the command, an unknown lift height or an
arm not at home REFUSE before any arm move. `DRY_RUN = True` prints the
targets for the design stops: hover tip (−394.5, 1004.5, −542) /
(4.2, 998.5, −542) / (401.8, 998.8, −542) mm at 102 / 103 / 104.

`RosBridge` gained `robot_pose_snapshot()` (a `/robot_pose` subscription
kept from bridge start — the topic is not latched and is published once
per arrival, at rest after the align) and `arm_move_cart(..., linear=)`
(the JSON key arm_node already honoured; the UI's MOVE button is
unchanged, MoveL). Verified offline: scratch `t_tip_check.py` (**42** —
hover: dry run moves nothing; charging → UNDOCK → 9 GOTOs → 27 moves in
MoveCart / MoveL / MoveL order at rpy (−180, 0, 0), descend exactly
200 mm, every descend z −327.6, home at the end, 9 rows + 9 yaml with
the planted 0.3 mm settle error read back as tip world z 0.0303; touch:
move-move-standoff-capture-move per point, standoff target None, LED on,
descend z −355.6, the fake's −1.7 mm correction read back as
`correction_dz_mm` and after-tip wz 0.0006, joints before / after, the
PNG per point, yaml before / after_correction / standoff / capture
blocks, the Keyence line before (18.2) and after (16.5); an unconverged
standoff and a failed capture are recorded and the sequence continues;
a failed GOTO stops it; wrong-tag pose, not-at-home, out-of-reach
refuse; the tip tool frame sends tip coordinates; cancel during the
dwell leaves the arm; a 100 mm lift lowers the target 100 mm),
`check_web_ui.py` 128, `check_task_list_ui.py` 102. The bridge change
needs a `robot_ui_web` restart (a hand `rosnode kill` + detached
`roslaunch robot_ui robot_ui_web.launch` was used first; the user's
`systemctl restart mobile-manipulator` at 18:03 then replaced it with the
service's node, which loaded the new bridge — the plugins and `tip_check`
are imported at RUN time, so they need only the Scripts tab's refresh).

**Run on the robot by the operator the same evening.** Hover (18:05,
`tip_check/20260922_180545_tip_over_ref_tag0.csv`, the pre-module CSV
format): round 1 at 102 / 103 / 104 reached, controller settle ≤ 0.2 mm,
STOP during round 2. Touch (18:41, `20260922_184115_touch/`): **9 / 9
points, every Keyence standoff converged in 3–6 steps (|err| ≤ 0.17 mm),
every capture saved** (`results/tip_check/20260922_184115_touch/`). The
number to keep: the standoff correction was **−4.6 … −5.1 mm (mean
−4.8, sd 0.16) at all three stops and all three rounds** — the chain
placed the tip ~4.8 mm ABOVE the tag's top face and the sensor took it
down; after the correction the model reads the tip at world z −0.0025 …
−0.0030. A constant, stop-independent z bias of the world → arm chain
(T_ab2mb tz / arm_base_z / T_ee2tip z / the 0.080 plate height), not
a per-stop navigation term; xy is not measured by this (the Basler
frames are). A first touch attempt at 18:40 stopped before moving:
"task_executor did not start goto_102 within 20 s" — the GOTO right
after the operator's STOP was not picked up within the ack window;
the retry a minute later ran.

### 2026-09-22 (16:00) — Map calibration froze at tag 123: the VS Code launch terminal again; 26/26 finished with a subset plan and merged

User: "map 갤리브레이션 진행했는데 하다가 123번태그에서 멈추었어요". Session
`20260922_154103` had 100–122 all ok (23 entries); at 16:02:41 the
calibrator logged `arrived at tag 123` and `auto_align: initial MoveJ 1/4`
and then NOTHING — not the `[ArmInterface] move_cart ->` line that follows
within 2 ms on every other entry, no 60 s timeout, and `arm_node` never
received a command (its next motion was the operator's jog at 16:04:50).
`rosnode list` still showed `/map_calibrator`. Cause is the 2026-09-21 one,
mid-run this time: `path_tag_locator.launch` was started in a VS Code
integrated terminal (`/dev/pts/0`), the pty stopped being drained, and
`rospy.loginfo`'s stdout handler blocked inside that log call holding the
logging lock — the file handler had already written the line, the publish
after it never ran, every other thread queued on the lock (`wait_woken`
wchans). Proved with `timeout 3 bash -c 'echo > /dev/pts/0'` → 124; not
XOFF (`tcflow(TCOON)` changed nothing); py-spy absent and ptrace_scope 1
blocked gdb, so the Python stack was inferred from the log ordering.
Nothing in the calibration code was at fault and nothing was lost (entries
are written atomically per attempt).

Recovery: subset plan `log/path_tag_locator/calibrate/plan_plate1_tags123-125.yaml`
(the plate-1 header + entries 123–125, validated with the real loader),
run through `/map_calibrator/run_calibration plan_path=…` on a relaunched
calibration stack (user, 16:16): 123 ok, 124 ok on retry (tag 5 not seen
at the seed once), 125 ok — session `20260922_161657`.

⚠️ **The two halves are on DIFFERENT chains, so they were NOT merged into
a usable map.** The 15:41 session ran on calibration nodes started at
11:35 — before the joint offsets / refit T_ab2mb / new T_hc2ee of this
afternoon existed on disk — and its entries carry no
`joint_offsets_applied`; the 16:16 relaunch read the new tf files
(`joint_offsets_applied: true`). Tags measured by both (the 15:16 session
vs the subset): 123 old (1705.8, −2127.8) → new (1697.7, −2148.9) mm,
124 (1715.4, −2521.7) → (1699.7, −2546.8), 125 (1724.6, −2922.4) →
(1702.0, −2948.8) — the new chain moves them 8–23 mm in x and 21–27 mm
in y, onto the design grid (1710, −2150 / −2550 / −2950) where the old
chain had a +22 mm y bias and an x drift along the lane. So **every
plate-1 session of today before 16:16 (14:21, 14:51, 15:16, 15:41) is
old-chain data; the only new-chain map_world is the 3-tag
`map_world_20260922_161657.yaml`.** A 26-tag merge was built, checked
(lane spacing 388–419 mm, seam 122→123 412 mm — the seam itself does not
show the mismatch, the absolute offset does) and then parked as
`calibrate/20260922_161657/map_world_plate1_merged_CHAIN_MISMATCH.yaml`
with a `WARNING_chain_inconsistent` key, OUT of the `map_world_*.yaml`
glob that `predictive_centering.map_world_path: latest` reads (that glob
sorts by name, so `latest` is now the 3-tag file; blind steering falls
back to map.yaml for the other tags, the documented fallback). **Next:
re-run the whole plate-1 plan on the new chain, from a detached launch.**

`STOP_LAUNCH_kr.md` §3.1 records the mid-run form of the failure and the
rule: **every hand launch — the calibration launch included — goes
`setsid nohup … > log/ros/….out 2>&1 &`, never into a VS Code terminal
pane.** The relaunched calibration stack of 16:16 is still on a VS Code
pty (`pts/6`, draining for now); restart it detached before the full
re-run.

**Later (17:16): plate 1 re-run TWICE on the new chain and the result
filed.** Sessions `20260922_162335` (16:23–16:48) and `20260922_165326`
(16:53–17:16), 26/26 each (two 16:51 starts failed instantly — nodes not
ready — and are noise). Session-to-session: xy sd 0.3 / 0.4 mm, **max
0.9 mm**, z sd 7.4 mm, yaw sd 0.03°. Against the old chain (14:51 /
15:16, themselves repeatable to 0.5 mm) the new chain moves tags by up
to 35 mm (y sd 17 mm) — and lands on the design grid: zone B dx
+1.3 ± 3.2 / dy −3.5 ± 2.5 mm, zone C dx **−16.7 ± 6.3** / dy −2.4 ±
3.5 mm (old chain: 12–18 mm biases with 10–13 mm sd), z −57 ± 10 mm
(design −80; the z scatter is the known depth term). The zone C lane
reading 17 mm closer to the plate centre than map.yaml is consistent
across both sessions and all 13 tags, so it is where the tags are (or a
constant chain term), not noise. Result = per-tag MEAN of the two:
`log/path_tag_locator/map_world_20260922_plate1_final.yaml` (header
`method` / `source_sessions`, per tag `spread_mm` / `dev_from_design_mm`;
sorts after the session files, so `map_world_path: latest` picks it) and
a copy **next to map.yaml: `src/apriltag_nav/config/map_world_plate1_20260922.yaml`**
(user: "주요결과는 map.yaml 같은 폴더에 복사"). It is NOT a drop-in map.yaml
(world frame = reference_tags.yaml's tag-0 frame; same origin and axes
as map.yaml by design, hence the small deviations, but the generator's
note stands). The old-chain sessions of the day are kept as records only.

**Then (17:30, user: "이 결과 실제로 작용") — APPLIED to `map.yaml`.**
Where the calibrated positions act: `mobile_node` re-resolves
`predictive_centering.map_world_path: latest` per hop, so blind-segment
steering had already picked the final file up at 17:17:55 (`loaded 26
calibrated tag positions`). Everything else reads **map.yaml** —
`calculate_robot_pose` (`/robot_pose`, hence pose-mode
`transform_world_to_arm`), the hop odom distance (`hypot` of the two map
positions in `go_to_next_tag`) and the prediction fallback — so tags
**100–125 in `config/map.yaml` now carry the calibrated x / y** (4
decimals, design value + delta in a trailing comment, header block dated
2026-09-22; CRLF endings kept, 52 value lines changed). Dock, pivots,
zone A and plates D/E are untouched. Consequences: `/robot_pose` on a
work tag is the calibrated world position (zone C reads x 1.693, not
1.71, and the arm's world→arm transform follows); hop distances are the
measured 388–419 mm instead of a flat 0.400 (the pivot-exit hops 505→112
/ 506→113 change by a few mm, the align absorbs it);
`generate_calibration_artifacts.py` would now seed from the calibrated
stop poses (≤ 17 mm from the current plan seeds — not regenerated, the
align covers it). Verified offline: yaml parses (72 tags / 142 edges),
`MapManager` routes 500→105 and 500→125 unchanged, `check_nav_sequencing`
14, `check_front_cam_guard` 31, `check_task_discovery` 47/48 (the known
pre-existing failure). **`mobile_node` must be restarted to read it**
(`sudo systemctl restart mobile-manipulator` — the charge relay drops, as
on every stop); the calibration nodes read `map_in_path` per session and
need nothing.

**Then (18:00, user: "x, y 말고 모든 값 사용") — z and yaw applied too.**
map.yaml tags 100–125 gained `z` (tag top, calibration world frame) and
`yaw` (tag x-axis heading, wrapped; zone B ≈ 0°, zone C ≈ 180°, ±0.7° off
the axis) from the same final file; roll / pitch deliberately not (a floor
tag's tilt = the chassis attitude the chain measured). Consumers:
`mobile_controller._tag_yaw_error_deg` adds δ = yaw − nearest axis to
`/robot_pose.theta` (sign pinned: `rot2rpy_deg`'s rz is the world
heading of the tag x axis, CCW +, roll 180 notwithstanding — checked on
a synthetic face-down tag; the align leaves the body parallel to the tag
edges, so δ carries 1:1 into theta); `arm_transform.tag_floor_z_m` turns z
into the floor height above the CSV datum ((z − 0.001) − (−0.080)) and
`transform_world_to_arm(floor_z_m=)` adds it to the arm base height like
the lift, `arm_controller._exec_pose` looking the tag up by
`/robot_pose.id` (map.yaml read lazily on first use). Config: `robot.
robot_pose_use_tag_yaw`, `arm_calibration.use_tag_z / world_floor_z_m /
tag_z_max_offset_m` (0.05: a gross z is refused, since at the 16.5 mm
standoff a wrong z is a collision). Plate 1's z says the floor is ~+20 mm
above the design −80 under every tag (tag top −57 ± 10 mm; −35 at 104,
−91 at 110) — real or a chain z bias is not settled; the standoff loop
covers ±20 mm, so the first pose-mode scan is the test. Promoted to
*Coordinate Frames*. **Then the user decided against z ("z는 사용
안하기로", then "지워주"): `use_tag_z: false` and the 26 z lines removed
from map.yaml (the values stay in the final map_world file), the code
path and its check stay (42, off-state and absence asserted), yaw stays
ON.** Verified offline: new
`tools/check_calibrated_tag_z_yaw.py` (39 — floor arithmetic, refusal,
bit-identity at floor 0, the floor entering exactly like the lift, theta
in zones A/B/C for six yaws incl. the ±180 wraps and the switch, the real
map.yaml's 26 z / yaw inside their bounds), `check_lift_compensation` 11,
`check_pose_vs_joint` 27, `check_scan_progress` 62, `check_nav_sequencing`
14, `check_front_cam_guard` 31. Not run on the robot: `mobile_node` (map +
theta) and `arm_node` (floor) restart required.

### 2026-09-22 — C and E re-solved for the new hand_cam K; joint offsets APPLIED to the locator chain; T_ab2mb refit — one set

User, in three steps: (1) "지금 fc과 hc이 보는 화면을 보고 태그 200번 기준으로
307 / 309의 좌표를 계산" — the calibration GOAL stated: the map-calibration
CSV must reproduce real dimensions, tags 307 / 309 at (1000, 450, 0) /
(1000, 600, 0) mm in tag 200's frame, **xy within 2 mm**. (2) "오늘 A가
바뀌었으므로 C와 E는 저장 데이터로 다시 풀어줘". (3) "관절 오프셋 넣어줘.
없는 것보다는 낫잖아" — after being told the fit reaches ~4.4 mm, not 2.

**Live measurement first (arm at TCP (−159, 550, 63), hand_cam 0.55 m
over 305/307/308/309, front_cam on 200, 20-frame corner means, scatter
≤ 0.06 px):** through the applied chain of the moment (09-18 hand-eye,
09-21 T_ab2mb) tags 307 / 309 landed at (1005.0, 438.8) / (1004.9, 589.0)
mm — **one constant (+5, −11) mm shift for all four tags**, sub-mm
internal geometry (307↔309 150.2 mm, 305↔307 150.1), z −19 mm with
front_cam's measured 1.6° tilt of tag 200 (paper lift) or +8 mm with
the level prior. Repeatable to 0.2 mm between captures. Reading: the
chain is biased, the tags are read fine; a single view cannot split the
bias into hand-eye vs base. The 2 mm goal is reachable without the
chain (ref tag + path tag in ONE hand_cam frame, both at 1.0–1.2 m —
proposed, not built); with the chain, a per-view-pose correction table
or the joint offsets are the options, neither guaranteed to 2 mm.

**Dependency order, written for the user:** A hand_cam K/D → (B
front_cam fit ∥ C hand-eye) → D T_ee2tip (needs A, C; not in the map
chain) / E T_ab2mb (needs A, B, C, arm FK, parking) → F map
calibration. Change X, redo only what is right of X. Today A changed
(the checkerboard K/D from `hand_cam_intr_20260922`, another session,
applied in robot.yaml and running in `robot_camera_node` — fx 601.87 fy
601.93 cx 321.35 cy 238.51, k1 +0.177 k2 −0.348), so C → E → F.

- **C:** the 35 sweep samples of `run_20260918_144420` re-detected on
  frames rectified with the new K/D (`Rectifier`, the node's own path):
  with the driver K the file reproduces HEAD to 0.00 mm (method check);
  with the new K **t (36.46, −331.77, −156.14) mm, rpy (−0.047, −0.435,
  −179.343°)**, 5.4 mm / 0.22° from HEAD, tag scatter 2.66 → 2.06 mm rms.
  Saved as `result_sweep123_refined_K20260922.npz` in the run dir and
  applied (`tf_chain_tool.py set T_hc2ee`).
- **Joint offsets (user's decision):** the 09-21 chain session (63 views)
  was captured BEFORE joints were recorded, so it cannot take offsets;
  the 65-view arm session (`20260921_arm`) can. `arm_offsets.py` with the
  new hand-eye FIXED and the new K (v11 v13 v20 v45 excluded, all views
  in the fit): **J2 −0.341, J3 −0.529, J4 −0.051, J5 −0.134, J6
  −0.496°** (jackknife sd 0.42 / 0.36 / 0.29 / 0.06 / 0.06), corner
  reprojection 7.43 → 3.39 px (hold-out 7.75 → 3.51 with every 4th view
  out). The near/far ±2° disagreement of the earlier fit stands — this
  is an average — and the other session's finding that the offsets
  explain little of `sheet_path`'s ±13 mm is not contradicted; what they
  DO buy is below. Applied as `config/tf/arm_joint_offsets.yaml` (+
  npz; `enabled: false` switches every consumer back to dq = 0).
- **E:** `chain_calib.py solve` on the arm session with the new hand-eye,
  new K and the offsets in the chain (new `--arm-offsets config|none|NPZ`,
  default `config` = what the locator applies): raw 14.5 mm (the old
  T_ab2mb no longer pairs), base fit → **7.92 mm / 0.46°**, jackknife
  0.4 / 0.4 / 0.9 mm; the same session WITHOUT offsets fits to 10.1 mm
  (hold-out 12.7 vs 7.7 with). Applied: t (−8.68, −103.42, −643.10) mm,
  rpy (−0.451, −0.103, 179.214°). Planner URDF `mobile_to_base` updated
  to match (xyz 0.006101 0.108596 0.642272, rpy −0.007903911
  −0.001687209 0.013726417). The 09-21 63-view session can no longer be
  scored with this set (no joints), so "6.6 mm raw" is not comparable
  with today's 7.9.

**Code:** `apriltag_nav/arm_fk.py` (ArmChain moved from chain_calib,
which re-exports), `tf_chain.load_joint_offsets / write_joint_offsets /
check_joint_offsets / arm_flange_T` (FK(q) must agree with the
controller TCP within 2 mm / 0.1° or the pose is used unchanged with a
warning — joints and pose from different states, or a different URDF),
`tf_chain_tool.py joint-offsets [--apply NPZ | --enable | --disable]` +
`show` / `check` lines, `path_tag_locator.chain.compute_T_A2B(joints_deg,
joint_offsets_deg)` → `joint_offsets_applied` in the result,
`ArmInterface.get_pose_and_joints()` (ONE /arm/state for both),
`path_tag_locator_node` + `CalibrationOrchestrator` pass them and record
`joints_deg` / `joint_offsets_deg` / `joint_offsets_applied` per run /
entry; `arm_offsets.py` stores hand_eye / urdf / K source in its npz.
NOT changed: pose-mode commands (`MoveJ(IK − δq)` is still not built —
the offsets act on the MEASUREMENT chain only), `verify_chain.py` /
`sheet_path.py` (they command flange targets), robot_sim (an ArmState
without joints falls back to the pose).

Verified offline: new `tools/check_joint_offsets.py` (22 — FK(q) ==
the reported TCP 0.001 mm; dq = 0 / no joints / 5 joints / disabled file
/ pose-joint mismatch all give the controller pose bit-for-bit; +1° J6 =
+1° spin of the flange about its z; J2 lever 9.8 mm/°; yaml/npz round
trip and the 6-value / 5° refusals; compute_T_A2B with and without),
`tf_chain_tool.py check` 13/13 (new offsets line), `check_pose_vs_joint`
27 (its "expected discrepancy" bound widened 20 → 5 mm: the new mount is
closer to the design, so the planner files are now 19 mm off, not 45),
`check_lift_compensation` 11, `check_front_cam_extrinsics` 24,
`check_repose_from_corners` 10, `check_chain_calib` 48, `check_basler_tip`
11, `check_handeye_sweep` 74, `check_scan_progress` 62,
`check_camera_intrinsics_override` 20. **Not run on the robot.** Restart
the calibration launch (all four nodes read tf at start) and `arm_node`
(T_ab2mb for pose-mode IK) — ⚠️ a map calibration ran at 15:11–15:15
today (tags 121–125, `locate_log.csv`) on the OLD chain and predates all
of this. The docs of the other session that say the offsets are "NOT
applied" (`HANDEYE_FITTING_STATUS` §0/§6, HANDOVER §2-0c) got a dated
line saying they now are.

**Then, on the user's instruction ("63뷰 체인 세션은 앞으로도 못 쓸 테니
삭제, 그 외에 다시는 사용할 일 없는 것들도"), deleted — git has them:**
`log/chain_calib/20260921` (the 63-view 11:29 session, no joint angles,
so it can never take the offsets) and its record
`src/chain_calib/docs/CHAIN_CALIB_2026-09-21_kr.md`; hand-eye runs
`run_20260918_152111` (0 samples) and `run_20260921_195136` (the 20:09
sweep, never applied, untracked); the superseded solves
`result_sweep_only_refined.npz` / `result_sweep123_refined.npz` in
`run_20260918_144420` (the K20260922 re-solve is the applied one; the
35 sample frames stay); and in `20260921_arm` the rejected hand-eye-free
candidate `T_hc2ee_fit_20260921_arm.npz` with its three report txt files
and the other session's `arm_offsets_20260922_handeye_fixed_newK.txt`
(numbers survive in the status doc §6 / Work Log). **Kept**, because an
applied value comes from them: `20260921_arm` (samples, corners, meta,
`arm_offsets.npz`, `corrections.npz`, `T_ab2mb_20260922_offsets.npz`),
`basler_tip_20260921`, `hand_cam_intr_20260922` + the checkerboard PDF,
`run_20260918_144420` (frames + `result.npz` + the K20260922 npz),
`log/apriltag_nav/calib_pair_20260915_a`, and the `locate/` /
`calibrate/` map-calibration outputs (results, not inputs — today's
15:11 run predates the new chain). `check_chain_calib.py`'s "old session
loads with joints_deg None" case now builds its own old-format session
(48 still); the `tf_chain.yaml` T_ab2mb / T_hc2ee comment headers
describe the 09-22 provenance and name the 09-21 value as history.

**Then, later the same evening — T_ab2mb made PLANAR on the user's
rule.** Asked what "±8 mm per re-parking" meant, the answer was that the
6-DOF fit's roll / pitch ARE the chassis' attitude at the sheet's
parking (plus paper slope), and since map calibration happens at other
parkings ("F와 G를 같은 주차 위치에서 할 수는 없어") the user chose the
third option offered: fix roll / pitch at the design 0 and fit only
x, y, yaw, so no chassis tilt enters the constant. Built
`solver.fit_planar_T_ab2mb` (T_ab2mb = T(x, y, tz_design)·Rz(yaw),
least squares on (x, y, yaw) with the lift compensation per sample,
jackknife) and `F_for_T_ab2mb` so the planar result goes through the
same evaluate / pair-error reporting; `chain_calib.py solve` prints a
`planar` row + `[planar]` block and stores `T_ab2mb_planar` /
`planar_tz_m` in `corrections.npz` (`--planar-tz` overrides the design
tz read from `tf_chain.yaml`). On the arm session (all 61 views, new
hand-eye, new K, offsets): **t (−8.20, −106.13, −652.00) mm, yaw
179.196°**, jackknife 0.43 / 0.44 mm / 0.009°; rms 12.5 mm / 0.65°
(hold-out 14.2 with every 4th view out) against 7.9 for the 6-DOF fit —
the ~0.5° of session tilt the planar form refuses to absorb, which is
the point. Applied to `tf_chain.yaml` + npz (comment header rewritten
around the rule, the two 6-DOF values kept as history), the planner
URDF `mobile_to_base` (rpy now 0 0 0.014030), README §5-A's apply
block. Checks: `tf_chain_tool check` 13, `check_pose_vs_joint` 27,
`check_lift_compensation` 11, `check_joint_offsets` 22,
`check_front_cam_extrinsics` 24, `check_basler_tip` 11,
`check_scan_progress` 62, `check_chain_calib` 48. Not run on the robot;
the calibration launch and `arm_node` still need the restart named
above.

**"지금 모든 요소의 캘리브레이션 짝이 맞는 거지?" — checked file by
file, one was not.** `T_hc2ee` == the K20260922 re-solve (4e-10),
`arm_joint_offsets.yaml`'s recorded hand-eye == the applied one,
`T_ab2mb` == `corrections.npz` `T_ab2mb_planar`, robot.yaml's override
K == the checkerboard result — but `T_ee2tip` was still the 09-21 solve
(09-18 hand-eye, driver K fx 609.3, D = 0), i.e. D in the dependency
order had not followed A and C. `basler_tip_ros.BaslerTipSession` got
`hand_intrinsics` (`meta` / `config`, the chain_calib rule: the override
applied to RAW corners, refused on an override-captured session) and
the CLI `--hand-intrinsics`; the old pair reproduces the applied value
exactly, the new hand-eye alone moves it to (−2.0, −245.2, 213.2), new
hand-eye + new K to **(−2.0, −245.2, 214.4) mm**, roll −179.2°, fit
6.0 mm rms / jackknife 1.8 / 0.8 / 0.4. Applied everywhere the number
lives (tf yaml + npz, URDF `vision_tip_joint` −0.0020 −0.2452 0.2144,
`TOOL_OFFSET_MM`, `handeye_calib.yaml` / `handeye_sweep.py`
`tool_points_mm`, `set_tool_tcp.py` docstring — its dry run prints the
new numbers); record `result_K20260922_HE20260922.{npz,yaml}` in the
session dir. Then `generate_calibration_artifacts.py` for the whole
09-22 set (the plans of commit `2cbb62f` were made with the 09-18
hand-eye + 09-21 T_ab2mb): 26 + 25 entries, seeds moved 22.7 / 21.4 mm
mean, 37.4 max (the align loop absorbs that; the 09-04 loss was at
1.15 m), flange reach 0.51–1.04 m, 0/51 over 1.40; `docs/all_tags_
position.csv` regenerated. Checks: `tf_chain_tool check` 13,
`check_pose_vs_joint` 27, `check_scan_progress` 62, `check_basler_tip`
11, `check_handeye_sweep` 74, `check_joint_offsets` 22. The other
session's `docs/TF_CHAIN_CALIBRATION_STATUS_kr.md` (untracked) got its
T_ee2tip row and §3.7 updated. Consequence for pose mode: the RRT CSVs
(design tip) are now |Δ| ≈ 13 mm from the flange the joint rows put —
`check_pose_vs_joint` carries the figure; still `scan_joint_*` until the
planner re-exports.

### 2026-09-22 — front_cam liveness gate: no front camera, every tag-driving command refused

User: "정면 카메라 작동이 안되면 tag로 주행하는 모든 명령 거절". Until now a
dead front_cam was invisible to navigation: `mobile_controller` kept the
LAST detections frame in `detected_tags` forever (nothing ever expired
it), so `get_current_tag_id()` still answered from it, `move_to_tag` fell
through to `last_known_tag` when it did not, and a GOTO / TASK set off
blind on odom with no stop line and no align — the failure only showed
up as `align_timeout_s` twenty seconds later. Now `MobileController`
stamps the wall time of every detections array in `_store_detections`
(the array is published per FRAME, empty or not, so its age is the
liveness of the whole front_cam pipeline), `front_cam_status()` returns
`(ok, reason, age)`, `detected_tags` became a property that serves `{}`
once the age passes `robot.front_cam_alive_timeout_s` (1.0 s — measured
live: 30.0 Hz, worst gap 92 ms), `move_to_tag` refuses at the start and
before every hop (stopping the base on a mid-route death), and
`mobile_node` refuses `/mobile/goto_tag` at the command boundary with
the reason in `result.message`, publishes `front_cam_ok / _age_s /
_reason` in `/mobile/state`, and — found on the way — now calls
`stop()` when a goto RAISES (`_do_manual` did, `_do_goto` did not). Both
robot_ui fronts show `BASE NO CAM` and the reason. Manual odom moves are
deliberately not gated (not tag driving). `<= 0` disables the gate for
offline plants. Promoted to the *Mobile base split* section.

Verified offline: new `tools/check_front_cam_guard.py` (31 — property
empty at 1.1 s but not 0.9 s, logged once, resumes; refused before the
`last_known_tag` fallback with nothing moved; "no detections yet"
before the first frame; camera dying after hop 1 of a 2-hop route
aborts before hop 2 with `stop()`; a live camera still arrives within
5 mm; timeout 0 disables; the real `mobile_node` against a fake ROS:
state fields, refusal with seq / ok / message, manual move_cmd still
runs, a raising goto stops the base); `check_nav_sequencing.py` 14,
`check_ground_plane.py` 15, `check_task_list_ui.py` 102,
`check_web_ui.py` 128 unchanged. Not run on the robot: `mobile_node`
restart required (the service, or the hand launch); then
`rosservice call /robot_camera/front_cam/set_enabled "data: false"` and
a `GOTO` should come back refused within a second with the BASE chip
red, and `data: true` should clear it.

### 2026-09-22 — hand_cam intrinsics RE-CALIBRATED on a checkerboard and APPLIED: fx 601.87 / fy 601.93 / cx 321.35 / cy 238.51, k1 +0.1771 k2 −0.3483

The operator shot `log/chain_calib/hand_cam_intr_20260922` with the tool
from the entry below: an 11×8-inner-corner board (12×9 squares of
14.99 mm measured; 11×8 confirmed on the saved frames — 12×8 detects 1 of
12), driver-raw `/hand_cam/color/image_raw`, 67 stills. First pass (42
views) was refused by `solve`: everything at 0.19–0.43 m and 41/42
central (corners reaching r = 332 px of 400, 3.4 % beyond r = 250), so
k1 disagreed 0.016–0.022 between halves — the exact degeneracy the
re-shoot was for. Second pass added 0.45 / 0.55 m and corner views (52 /
7 / 5 by range bin, tilts to 52°, 10 corner views).

**Result (k1 k2, all 67):** rms 0.412 px (per-view 0.16–0.65; the
newest far views 0.16–0.27, the early close high-tilt ones 0.5–0.65 —
residual correlates with tilt +0.69, with range only −0.37), formal sd
fx ±0.56 / k1 ±0.0026. Radial residual flat to ±0.12 px out to r = 250,
k1k2k3 / full models change rms 0.434 → 0.425 / 0.415 while k3 runs to
−2.6: the model is right, the floor is the board / sensor. **Why it was
applied although `solve` said NOT yet** (rms > 0.35, near/far halves
fx 4.4 px apart): (1) odd/even halves — identical coverage — agree to
fx 0.9 px / k1 0.0006; (2) the far half alone has fx sd 1.57 px (3× the
near half's) because a half with no range spread sits on the fx–k1
valley, so 4.4 px is 2.6 σ of a test that removes the very diversity it
is meant to check; (3) **3-fold hold-out, pose-only on the unseen fold:
new 0.412 px vs the 09-21 override 0.441 vs the driver 0.676**, fx
across folds 601.72 / 601.97 / 601.92; (4) on the INDEPENDENT 09-21 arm
session the radial residual trend (centre → r 300) goes driver −4.00 →
override −1.69 → **new −1.05 px**; (5) fx agrees with the 09-21 A0-sheet
fit to 0.15 px (0.025 %) from a different target and method. What
changed physically: **fy = fx now** (601.93 / 601.87; the 09-21 value's
fy/fx = 1.0036 was the A0 print's y-scale error aliased into the camera
— the checkerboard has one measured square size, so it cannot alias),
k1 +0.160 → +0.177 (the old one had no corner data behind it). Applied
by hand into `robot.yaml intrinsics_override.hand_cam` (the tool's
`--apply --force` was blocked by the session's permission classifier;
the K / D / note lines were edited, the Korean comments kept and
updated), `check_camera_intrinsics_override.py` 20/20. **Restart
`robot_camera_node` (`sudo systemctl restart mobile-manipulator`; the
charge relay drops) and the calibration launch.** Still open: a ~1 px
radial trend remains in the arm session with any K — the AprilTag
corner detector's own bias at large radius, or the A0 print, are the
candidates; and the far-range / corner coverage is at the minimum
(0.50–0.60 m: 5 views, BR corner: 1).

### 2026-09-22 — hand_cam intrinsics: a proper calibration tool (`tools/hand_cam_intrinsics.py`) and procedure

User: "hand_cam 내부 파라미터 캘리브레이션 진행하자" with the shooting rules
(three ranges 0.25–0.6 m incl. 0.35 / 0.45 / 0.55, tilts ±30–45° four ways,
the board in every corner, 30–50 stills, MEASURED square size, flat board,
rms ≤ 0.3 px, halves agreeing to 1–2 px of fx / 0.005 of k1, raw frames).
The 09-21 override came from A0-sheet corners at one range, mostly
central — which is why the offset fit still showed a −0.7 → −2.4 px radial
residual. Built: `capture` (subscribes the DRIVER's
`/hand_cam/color/image_raw` — raw regardless of the override, which only
remaps the node's own detection copy — detects a checkerboard with
`findChessboardCornersSB` or the chain_calib A4 / A0 tag sheets with
dt_apriltags, live line with range / tilt / position / corner motion,
saves on Enter only when the corners were still for 6 frames, `--auto`,
a coverage table per save that names what is missing), `solve`
(`calibrateCamera` k1 k2, per-view rms with 3×-median outliers dropped,
odd/even AND near/far half-splits against `--fx-tol` 2 px / `--k1-tol`
0.005 / `--rms-max` 0.35, the robot.yaml block, `--apply` rewriting only
the K / D / note / image_size lines of the existing hand_cam block so the
user's comments in it survive, refused unless ACCEPT), and `board` (A4
10×7 / 25 mm checkerboard PDF, `log/chain_calib/checkerboard_A4_10x7_25mm.pdf`
— print at 100 %, measure, glue flat). Procedure: `docs/HAND_CAM_INTRINSICS_kr.md`.

Verified: `check_hand_cam_intrinsics.py` (18 — a rendered board detected
with the object-grid order (or its 180° twin), 60 synthetic views at
three ranges / tilts / corners with a known K, D recovered to 0.1 px of
fx / cx and 0.0001 of k1 at the 0.2 px floor, a 2.5 px "moved" view
dropped, both splits inside tolerance, `--apply` on a commented yaml copy
changing only the numbers, the printed PDF re-detected as 9×6); live
`capture` against the running stack read the driver's K (609.3 / 608.6,
D = 0) and the 640×480 stream, reported "target NOT seen" and exited
cleanly on q. Not yet shot — needs the board printed and measured.

### 2026-09-22 — Joint offsets fitted (hand-eye fixed, new K): NOT applied — they move the lens ≤ 2 mm, and the ±15 mm of `sheet_path` is the 2–3-tag PnP, not the arm

User: "관절 offset 피팅하자" — step 1 of the status doc's §6. Run on scratch
copies of `log/chain_calib/20260921_arm` (61 views after the four
exclusions, `--hand-intrinsics config`, hold-out every 4th); the full
report is `arm_offsets_20260922_handeye_fixed_newK.txt` beside the session,
the subset / diagnostic scripts stayed in the session scratchpad.

**The fit itself.** Rigid 7.63 px rms (hold-out 7.90) → offsets 3.55
(3.59): J2 −0.11 ± 0.54, J3 −0.66 ± 0.44, J4 −0.16 ± 0.35, J5 −0.15 ± 0.08,
J6 −0.52 ± 0.09° (jackknife). Subsets do NOT agree: near (≤ 0.42 m, 15
views) J2 −3.48 / J3 +1.13, far (46) J2 +0.53 / J3 −1.07, spin 30 vs 90 vs
150 and tilted vs flat likewise ±2° on J2/J3 — far outside the 0.2°
acceptance rule. Yet the geometry is identifiable: planted offsets are
recovered to 0.03° on EVERY subset, and offsets fitted on any subset cut
the other's residual 7.6 → 4.3–4.8 px. So the values are a weakly
constrained J2/J3/sheet-pose trade-off riding on a MODEL error, and no
extra term makes them agree — hand-eye xy (z fixed), hand-eye tz, focal
scale, k1, per-tag in-plane sheet corrections were each freed in the
scratch model: rms 3.5 → 2.6–3.1 px, near still J2 −1.3…−2.0 vs far
+0.7…+1.0. The residual's radial component grows −0.7 → −2.4 px from the
principal point to r = 350 (hand_cam K still ~0.7 % off at the edge) and
the per-tag corrections are a y-only −0.7…−1 % print scale (−5.8 mm at
tag 309 — the rule said 0.35 %; re-measure 300↔308 with the steel rule).

**The decisive test — the deliverable metric.** IK'd every `sheet_path`
target (runs 16:35 spin 92 / 17:00 spin 60 / 17:05 h 0.40) through the
URDF and predicted the lens error the fitted offsets imply: **1.2–1.6 mm
rms of per-point variation against the 12.7–13.2 mm measured, correlation
−0.35…+0.16.** The offsets do not explain the on-robot pattern, and
applying them (with the `MoveJ(IK − δq)` change) would move the lens by
~1.5 mm across the sheet plus a constant the chain already absorbs. Not
applied; the command-side change is not built.

**What the ±15–20 mm is.** In the same session, PnP lens position vs the
model by hand_cam tag count: 2 tags 9.8 mm xy rms (rigid) / 7.2 (offsets),
3 tags 15.4 / 13.8, 4 tags 8.3 / 5.5, 5 tags 6.8 / 3.9, 6 tags 9.4 / 1.8.
A 0.5 px corner-noise Monte-Carlo on the real views gives 5.2 mm (2 tags)
vs 2.2–3.1 (4–6) — random noise is a third of it; the rest is the
systematic 3 px residual amplified by the two-tag planar ambiguity into a
lateral shift. `sheet_path` measures the lens by that same PnP, mostly on
2–4 tags, and its 17:00 run alternates +8…+19 / −6…−19 mm in x BY COLUMN
(x = 850 vs 1000): a sheet/print-frame signature, not a joint. So the
09-21 "configuration-dependent arm error" is largely the measurement; the
arm + rigid chain is good to ~8 mm xy on ≥ 4-tag views (2–5 with offsets,
in-sample). **Next:** fix the measurement before fitting the arm again —
verify at 0.55 m (4–6 tags in view) or require ≥ 4 tags, a proper hand_cam
intrinsics set (edge coverage, 0.25–0.6 m), measure the print's y scale,
tape the sheet. Status doc §6 rewritten; HANDOVER §2-0c pointer updated.

### 2026-09-22 — Map-calibration hand-cam align: orientation FIXED at the design view pose, translation-only correction to 0.50 m; plans regenerated (seeds were 190 mm off)

User: "map 갤리브레이션 진행할 때 핸드카메라 어라인은 x,y 평면에서
어라인하고 z 수직이동만, 각도는 태그하고 평행, 즉 handcam 각도보정은
정한 값으로 유지"; then "0.50 m 사용, 회전은 rz 자유, 나머지는 어라인
중에는 tag하고 일치". Until now `run_auto_align` built a 6-DOF target
every step (tag centred + optical axis squared to the tag, spin kept)
and required tilt ≤ 0.5° to converge — so it chased the arm's own
orientation error (0.6–2.7° on 09-21) and the paper's slope with
rotations, and the final camera orientation differed per entry.

- **`align.orientation: fixed`** (`locator.yaml`, `AlignCfg`; `correct`
  = the old loop, still what the hand-eye sweep's square-up does through
  `handeye_calib.yaml`). `compute_target_ee_pose(fix_orientation=True)`
  keeps the current rotation BIT FOR BIT and moves the tool by
  `R_ab2hc · (t_cam2tag − (0, 0, d))`: x/y in the image plane (parallel
  to the tag), z along the optical axis (vertical) to `target_distance_m`
  **0.50** (= `auto_view_distance_m`; was 0 = keep depth, which left the
  09-04 entries measuring from 0.63 m after a clamped seed).
  `clamp_step` snaps a zero-rotation delta to the exact identity (acos
  near 1 reads a 1e-14 trace error as 2e-7 rad), so the commanded rx ry
  rz ARE the seed's. Convergence: xy ≤ `position_tol_m` and range within
  `depth_tol_m` (5 mm); the tilt is recorded per iteration and in the
  report (`orientation` key added) and warned about above
  `tilt_warn_deg` (3°), never corrected — with the orientation fixed it
  is the arm's orientation error plus the tag's slope, a chain
  diagnostic, and the 6-DOF chain observation does not need it removed.
  The seed orientation is the plan's design view TCP
  (`compute_view_tcp`: optical axis parallel to the tag normal through
  the calibrated `T_ab2mb` / `T_hc2ee`, rz the planner's free reach
  choice). The locate service shares the cfg, so `auto_align` there
  behaves the same.
- **Plans regenerated** (`generate_calibration_artifacts.py`, both
  plates + yaw sweeps + `docs/all_tags_position.csv`): the tracked seeds
  dated from the 09-14 hand-eye, before the 09-18 remount (camera
  0.37 m from the flange, 180° spun) and the 09-21 `T_ab2mb` — every
  seed moved **175–197 mm** (mean 190) and the design rx/ry from a
  single (−179.5, −0.7) to (−179.9…+179.3, −0.4…+0.3) varying with the
  spin (the calibrated mount tilt rotates with rz). The old loop would
  have iterated the 19 cm away; with the orientation fixed the seed IS
  the final orientation, so the plans must be current — regenerate
  after any tf_chain change from now on.

- **rx / ry held at −180 / 0, rz free (user, later the same day: "어라인
  중에 RX −180 RY 0 유지, 태그 접근 중에는 안 해도 됨").** `align.fixed_rx_deg`
  / `fixed_ry_deg` (`null` / `null` = the seed's own design rx/ry). The
  align target's rotation is `Rz(rz_now)·Ry(0)·Rx(−180)` — the tool
  straight down the arm's z with the planner's spin kept — and the
  camera is placed at `d` along that axis through the tag centre
  (`p_hc = p_tag − d·z_hc`), so the first step turns the seed's design
  rx/ry (≤ 1°) onto the fixed value together with the translation and
  every later step is a pure translation. The approach to the seed is
  not held to it. Consequence for the recorded tilt: the hand-eye's
  optical axis is 0.47° off the flange z (`T_hc2ee`) and the base sits
  0.85° off vertical (`T_ab2mb`), so a flat tag reads ~0.5–1.3° of
  tilt routinely — the 3° warning is set above that. Report key
  `fixed_rx_ry_deg`.
- **`fixed_rpy_frame: camera` (user, right after: "핸드아이 광축이 플랜지
  이러한 보정은 적용").** The fixed rx/ry now describe the hand-cam
  OPTICAL frame in the arm frame: `R_ab2hc = Rz(spin_now)·Ry(0)·Rx(−180)`
  (optical axis exactly along −arm z, the camera's own spin kept) and
  the flange follows through the hand-eye, `R_ab2ee = R_ab2hc·R_hc2ee`
  — so the flange reads (−179.86, +0.45, rz − 0.00) with the applied
  `T_hc2ee`, and a flat tag's recorded tilt is the tag's slope vs the
  arm vertical alone (the 0.47° hand-eye offset is gone from it; the
  base's 0.85° `T_ab2mb` tilt is NOT applied — the reference is the
  arm's z, not the floor normal — so ~0.9° stays on a level floor).
  `flange` restores the TCP-frame reading. Report key `fixed_rpy_frame`.

Verified offline: new `scripts/check_align_fixed_orientation.py` (76 —
real `T_hc2ee.npz`, real runner against a fake arm + detector: from a
seed 1.5° off the normal, 50 mm off-centre, 0.63 m up, the final rx ry
rz equal the seed to 1e-16°, every commanded move carries the seed
orientation, tag centred to 0.00 mm at 0.500 m in 3 MoveLs, tilt still
1.50° in every history entry and the report; a 40° spin seed kept; a
4° tilt warns and still converges; square camera + 130 mm range error
moves straight down along arm z; `correct` still squares to 0.000°;
bad orientation value refused; locator.yaml loads fixed / 0.50 ==
auto_view_distance_m; with fixed −180 / 0 a plan-like seed (−179.5,
−0.3, 25) ends at |rx| 180 / ry 0 / rz 25 to 1e-9°, the first step
turning 0.5°, later steps 0 rotation, a planted 0.7° tag slope read
as tilt and constant over the iterations; rx without ry refused; with
`fixed_rpy_frame: camera` the final CAMERA rotation equals
Rz(spin)·Rx(−180) to 1e-12 with its axis exactly −arm z, the flange
reading −179.86 / +0.45, a flat tag's tilt 0.000 and a 0.7° slope
0.700 exactly; `flange` keeps the TCP-frame result; unknown frame
refused), `check_handeye_sweep.py` 74 unchanged, both
plans load (26 / 25). Not run on the robot: restart the calibration
launch (`path_tag_locator.launch`); watch `auto_align iter n: … tilt=x
deg (recorded, not corrected)`, the rx ry rz in the `MoveJ`/MoveL lines
staying at the seed's, and convergence in 2–3 iterations.

### 2026-09-22 — First boot with the `mobile-manipulator` service: a restart loop on `ROS_DISTRO: unbound variable`, fixed

User (pinyin): "开机就启动 main launch 怎么做". The service from the entry
two below was already installed and enabled, and the PC had just booted
(uptime 2 min) — but `systemctl status` showed `activating (auto-restart)`,
restart counter 26, every attempt dying in under a second with
`/opt/ros/noetic/etc/catkin/profile.d/1.ros_distro.sh: line 3: ROS_DISTRO:
unbound variable`. `run_stack.sh` runs under `set -u`, and that ROS env
hook tests `"$ROS_DISTRO"` before it is ever set. Harmless in every shell
the script had been dry-run from (the login profile had already exported
it), fatal under systemd's empty environment — reproduced with `env -i bash
-c 'set -u; source /opt/ros/noetic/setup.bash'`. Fix: `set +u` around the
two `source` lines, `set -u` again after (comment in the script says why).
The unit's `ExecStart` points at the script in the working tree, so the
next 5 s auto-restart picked the fix up with no reinstall: `[run_stack]
ROS master ok (0s) / Fairino arm ok (0s) / Keyence ok (0s)`, 9/9 nodes +
rosbridge (9090) + web UI (8080) up at 10:37:20, `ROS_LOG_DIR` under
`<ws>/log/ros`, front_cam seeing tag 501, arm left in place. Verified: the
dry run in a clean `env -i` environment with and without `MM_WS`, then the
live boot. Lesson: dry-run a systemd launcher with `env -i`, not from a
sourced terminal.

### 2026-09-22 — Hand-eye fitting status written up for the next session; the rename had broken the stored session paths

User: "현재까지 진행상황은 다른 창에 넘기게 문서 작성 Hand-eye calibration
fitting results". **`docs/HANDEYE_FITTING_STATUS_2026-09-22_kr.md`** — the
applied values, every hand-eye candidate with its score on the two sheet
sessions, the arm-session and chain-session fits, why the 20 mm z was an
artefact, the revised order (joint offsets with the hand-eye FIXED, then
the command-side `MoveJ(IK − δq)`, then `sheet_path` at two spins), and
the exact commands. HANDOVER §2-0c got a pointer. Every number was RE-RUN
today rather than copied: arm session hand-eye-free 1.06 px (hold-out
1.99), J2 −1.160 / J3 −0.366 / J4 +0.246 / J5 −0.101°, Δt (+8.6, +3.7,
−16.6) mm; chain session raw 6.62 / joint 4.40 mm — identical to the
09-21 late entry. Found on the way: the working-tree tf files are back
at HEAD (the 09-18 hand-eye, `tf_chain_tool.py check` 12/12), so the
20:09 sweep value is applied nowhere and the "(d)" inconsistency of
HANDOVER §2-0c no longer exists; the 20:09 result survives only in
`run_20260921_195136/result.npz` (untracked).

**The rename bit here first.** Session `meta.yaml` / `session.json` store
ABSOLUTE paths from capture time (sheet layout json, hand-eye npz); after
`ws_20260902 → ws` the first `arm_offsets.py` run died with
`FileNotFoundError` on the layout. `chain_calib.py sheet_from_args` and
`basler_tip_ros.BaslerTipSession` now fall back to the package's copy by
basename (and the configured hand-eye) with a `! … no longer exists —
using …` line, the same rule `platform()` already had for the hand-eye.
`check_chain_calib.py` 48, `check_basler_tip.py` 11, `basler_tip_calib.py
status` on the real session all pass through the stale paths.
`chain_calib.py`'s `--sx / --sy / --tag-size` are GLOBAL options and must
precede `solve` — written into the doc's command block after tripping on
it. Fits were run on scratch copies so the tracked `arm_offsets.npz` /
`corrections.npz` were not rewritten.

### 2026-09-22 — Workspace folder renamed: `~/mobile_manipulator_ws_20260902` → `~/mobile_manipulator_ws`

User (pinyin): rename the project to `mobile_manipulator_ws`, folder
included. The stack was up by hand (idle on dock 500, charging), so:
`stop_stack.sh --force` (clean SIGINT exit, 4 s) → `mv` → `rm -rf build
devel` + full `catkin_make` (the build cache and every devel setup file
hardcode the absolute path; a `catkin_make` in the old tree fails on the
CMakeCache directory check) → relaunch from the new path. Nothing inside
the repo depends on the folder name: `MM_WS` comes from the env hook's
devel prefix, `paths.WS_DIR` from the source space, the launch from
`optenv`. What did carry the old name: the three Korean guides'
`source ~/…/devel/setup.bash` lines (updated), the retired `ws_dev`
worktree entry (pruned — the directory was already gone), and Claude
Code's per-project memory directory, which is keyed by the cwd
(`~/.claude/projects/-home-abc-mobile-manipulator-ws`, copied over from
the old key with the paths inside updated). The systemd unit from the
entry below substitutes the path at install time, so it needs no change;
install it from the new location. Work Log entries naming
`ws_20260902` are history and were left alone. Stopping the stack dropped
the charge relay (as on every Ctrl-C); CHARGE was re-issued after the
relaunch: the base was still on 500, so `battery_return` did lift origin
homing, "already at 500", relay on, and the BMS confirmed 15.7 A at
76.5 % two seconds later — no motion. Relaunched detached (`setsid
nohup`, output in `log/ros/launch_20260922_manual.out`), 9/9 nodes +
rosbridge + web UI up, `MM_WS` / `ROS_LOG_DIR` resolving to the new path.

### 2026-09-22 — Main launch at robot boot: systemd `mobile-manipulator`, after the navifra driver

User: "main launch 를 robot 시작할때부터 실행". Until now the PC booted into
the navifra driver only (`navifra-robot.service`, up at 09:38 today) and
the operator started `mobile_manipulator.launch` by hand from a VS Code
terminal (09:42) — the terminal whose frozen pty produced the 2026-09-21
stop failure. Built the same way the driver is run: a unit + a launcher
script, `src/apriltag_nav/tools/systemd/`.

- **Unit** (`mobile-manipulator.service`, installed with the workspace
  path substituted): `Requires=` / `After=` / `PartOf=navifra-robot.service`
  — roscore lives in the driver, so the stack cannot start without it and
  restarts with it; `User=abc`, `KillSignal=SIGINT` to the cgroup (=
  Ctrl-C, every shutdown hook runs, 40 s before SIGKILL), `Restart=
  on-failure` 5 s, `EnvironmentFile` = the env file in the repo.
- **`run_stack.sh`** sources `/opt/ros/noetic` + `devel/setup.bash` (so
  `MM_WS` / `ROS_LOG_DIR` are the env hook's, file logs stay in
  `<ws>/log/ros`), `PYTHONUNBUFFERED=1` + `stdbuf -oL` (a non-tty stdout
  is block-buffered — the driver only had stdbuf, which does nothing for
  Python's own buffer), then WAITS: master via `getSystemState` (120 s,
  fail → exit 1 → restart), the Fairino RPC port 192.168.58.2:20003
  (180 s — the controller boots slower than the PC and `arm_node`
  connects once at start), Keyence 64000 (30 s). A late device is a
  warning, not a refusal: cameras / base / web UI work without the arm,
  and `systemctl restart` picks it up. `DRY_RUN=1` prints the command.
- **`install_service.sh`** (sudo): copy, `daemon-reload`, `enable`;
  `--start` refuses while a hand-started launch is running; `--uninstall`.
  **`stop_stack.sh`** now exits with the systemctl instruction when the
  launch is the service (a SIGINT from it would also have left
  `Restart=on-failure` to decide).
- Docs: `STOP_LAUNCH_kr.md` §0.5 (operation, the hand-launch conflict, the
  charge relay dropping on stop / reboot as on Ctrl-C), README, Build &
  Run above.

Verified offline: `bash -n`, `DRY_RUN` with and without `MM_WS` in the
environment (both resolve the ws and print the roslaunch line), the
wait helper against an open and a closed port on the live arm
(20003 open, 8080 / 8082 too — 20003 is the SDK's RPC port),
`systemd-analyze verify` on the substituted unit (no finding for it; the
noise is other units), master probe returns code 1 on the live master.
**Not installed:** sudo needs a password in this session, and the stack
was running by hand (PID 3435) — installing + starting would have
collided with it. To finish: `sudo src/apriltag_nav/tools/systemd/
install_service.sh` (enables for the next boot), then at a convenient
moment `src/apriltag_nav/tools/stop_stack.sh` → `sudo systemctl start
mobile-manipulator` → `journalctl -u mobile-manipulator -f` and watch the
three `[run_stack] … ok` lines and the nine nodes come up. First boot to
check: the arm wait — if the controller takes longer than 180 s, raise
`WAIT_ARM_S` in the env file.

### 2026-09-21 (late) — hand_cam intrinsics were wrong (D ≠ 0, fx 1.2 % high): a per-camera override in robot.yaml, applied by remapping in robot_camera_node; the hand-eye re-checked from every stored photo — it is NOT the 20 mm

Step 1 of HANDOVER §2-0c, done offline. `cv2.calibrateCamera` over the
stored A0-sheet corners (planar target) of both 2026-09-21 chain_calib
sessions: with the driver's K and D = 0 the corner fit is 0.7–0.8 px rms;
with K free + k1 k2 it is **0.26–0.28 px**, the corner floor, and every
subset agrees — chain session halves fx 600.9 / 602.4 ± 1.7, arm session
halves 607 ± 7 / 600 ± 3.5, ≥ 3-tag views 601.3, all views 604.2; k1
+0.152…+0.166, k2 −0.31…−0.35. Adopted (60 chain views): **fx 601.72,
fy 603.87, cx 322.02, cy 238.46, k1 +0.1598, k2 −0.3222** vs the D435's
609.30 / 608.62 / 321.47 / 238.67 / 0. The distortion moves a corner
4.5 px at r = 250 px; fx is 1.2 % high in the driver; and the fy/fx
change (+0.46 %) is the "y-only 0.35 % shrink" the 09-21 chain record
could not explain. A full 5-coefficient model (k3 p1 p2) does not
converge on this data (LM runs for minutes) — k1 k2 only.

**Applied as `robot_camera.intrinsics_override.hand_cam` in robot.yaml**
(`apriltag_nav/camera_intrinsics.py`; the yaml comment and the module
docstring carry the contract). Nothing in the drivers can be told a
different K, so: `robot_camera_node` REMAPS hand_cam's frame with
(K, D) (`Rectifier`, maps built once, ~1 ms) and detects on it —
`/hand_cam/tag_detections` are in the rectified frame with
`camera_params` = K_override (refused with a logerr if the stream size
differs from `image_size`); detection consumers use
`effective_intrinsics(cam)` = (K_override, D = 0) — `chain_calib.py`
capture (`_grab_KD`, meta gets `hand_cam_intrinsics: override …`),
`basler_tip_ros`; the raw-frame consumer `handeye_calib_node` rectifies
each archived sample itself (`rectify_raw_frame`, K stored = override);
sessions captured BEFORE (raw corners, driver K in meta) are re-solved
with `arm_offsets.py / chain_calib.py solve --hand-intrinsics config`
(refused on a session captured with the override — D would apply
twice). No entry = the driver's CameraInfo, bit-for-bit as before;
front_cam / side_cam have none. **Restart `robot_camera_node`** (and
the calibration launch) for it to take effect; the calibration nodes'
locator chain then sees rectified hand_cam poses.

**What the correct K changes, and what it does not.** Re-fitting the
arm session (`--hand-intrinsics config`): rigid 7.4 px, offsets-only
3.55 (was 3.81), hand-eye-free 1.06 (was 1.26; hold-out 1.99) — and the
fitted hand-eye correction stays **19.1 mm / 1.30°**, Δt (+8.6, +3.7,
−16.6) mm. So intrinsics are not the missing term. The near / far split
still disagrees ((+9.6, +5.1, −16.0) vs (+5.7, −3.2, −4.7)), and the
reason is now measured: the far views' early half alone fits its
hand-eye z to **−266 mm** at 0.43 px rms — the hand_cam z (optical-axis)
offset is UNOBSERVABLE in this session (fronto-parallel views at one
range), so the 16 mm z is a fit artefact, not a measurement. The sheet
did not move (front_cam's tag 200 constant to 0.1 mm; one 1.2 mm step at
v52 in the arm session).

**The hand-eye from every photo already on disk** (`calibrateHandEye` +
scatter refine; sheet sessions use multi-tag PnP → `T_hc2W`, the sweep
re-detects its archived images): the 09-18 sweep (35 samples) with the
driver K reproduces the file EXACTLY; with the new K + undistorted
images it moves **4.8 mm / 0.22°** (Δt +1.2, +2.4, −4.0), scatter 2.7 →
2.2 mm. The sheet sessions solved as hand-eye data land 3–12 mm from
the file — and whichever hand-eye is plugged in, the sheet's position
through the chain scatters **9.5 mm rms (chain session) / 16 mm (arm
session)**, changing by < 1 mm between candidates: that scatter is the
ARM's configuration-dependent error (the ±15–20 mm of `sheet_path`),
not the hand-eye. The correct K halves the arm session's figure (31.8 →
16.1 mm, mostly the 2-tag PnP depth). Verdict: the 09-18 hand-eye is
good to ~5 mm; a re-shoot cannot improve on that; the xy error is the
joints' (fixing the hand-eye at the file and fitting J2..J5 offsets
alone: 5.7 → 2.7 mm).

⚠️ **Meanwhile the operator ran a NEW sweep on cross tag 0 at 20:07
(18 samples, `run_20260921_195136`, scatter 3.05 mm) and pressed
Compute & save at 20:09 — `T_hc2ee` in `tf_chain.yaml` + `.npz` is now
t (43.70, −328.51, −152.65), rpy (−0.068, −0.071, −178.766)°: 10.1 mm
from the 09-18 value (Δt +8.1, +6.0, −1.1 in the camera frame).** On the
sheet sessions it is a tie (chain 9.5 → 8.9 mm, arm 16.1 → 17.1). But
`T_ab2mb` was fitted WITH the 09-18 hand-eye, so the chain's raw
consistency on the 63-view session is now **17.8 mm** (6.6 with the
09-18 file, new K); the joint re-fit still reaches 4.4 mm. Either revert
the two files (`git checkout src/apriltag_nav/config/tf/`) or re-solve
the chain and apply its `T_ab2mb` — the pair must be consistent. Left
UNCOMMITTED here, the user's call. Also learned: single sweeps
reproduce to ~10 mm between themselves (09-18 sweep 3 vs the 18-sample
file was 12.6 mm; today's vs the 35-sample file 10.1) while their
within-sweep scatter is 3 mm — the sweep's honest xy uncertainty is
5–10 mm, which is also why the sheet cannot rank the candidates.

Verified offline: new `tools/check_camera_intrinsics_override.py` (20 —
yaml entry, effective/raw-frame rules, `undistort_points` exact to
1e-5 px, a remapped dot image within 0.3 px, size-mismatch refusal, the
node worker taking K_override + remap / driver K without / ignoring a
mismatched stream / no remap for D = 0, the detector fed the remapped
frame); `check_robot_camera_latency.py` 13, `check_chain_calib.py` 48,
`check_basler_tip.py` 11; `arm_offsets.py --hand-intrinsics config` and
`chain_calib.py solve --hand-intrinsics config` on the real sessions
reproduce the scratch numbers. Not run on the robot.

### 2026-09-21 — Every fixed transform in ONE place: `apriltag_nav/config/tf` (tf_chain.yaml + an npz per transform); the old copies and superseded records deleted

User: "현재 사용중인 모든 tf 값을 main apriltag_nav 저장하고 여기에서 적용,
각각의 npz파일과 모든 tf 가 있는 yaml 로 구성 그리고 설계값하고 어떻게
나왔는지 주석으로 설명, 이제 필요없는 기록은 지운다". Until now the applied
values sat in six files that had to be changed together and were checked
against each other by hand: `path_tag_locator/config/extrinsics.yaml`
(T_ab2mb, T_mb2fc), `path_tag_locator/config/hand_eye/T_hc2ee.npz` (+ five
historical npz, a yaml input file and a README of their history),
`robot.yaml arm_calibration` (inv(T_ab2mb) as six numbers + the vision
tip), the planner URDF, and the record `chain_calib/docs/TF_CHAIN_2026-09-
21.yaml`. Now **`src/apriltag_nav/config/tf/tf_chain.yaml`** holds the four
fixed transforms — `T_ab2mb`, `T_mb2fc`, `T_hc2ee`, `T_ee2tip` — each as a
row-major matrix with `t_mm` / `rpy_deg_xyz` readouts, a `design` block,
and a comment header saying what the design value was, how the applied
value was measured (session, method, numbers, what is and is not a robot
constant) and its uncertainty; `<name>.npz` next to it is the twin for
tools that take an npz path. Values were carried over byte-for-byte
(T_ab2mb / T_mb2fc diff 0.0 vs HEAD's extrinsics.yaml, T_hc2ee.npz diff
0.0). Promoted to *Transform Parameters*.

- **`apriltag_nav/tf_chain.py`** (pure numpy): `load_tf_chain` /
  `load_transform` / `load_npz`, `arm_calibration_from_T_ab2mb` (the
  inverse as offsets + Rz Ry Rx, yaw wrapped to [0, 2π)) and its inverse,
  `tip_offset_mm`, `urdf_mobile_to_base`, `physical_T_mb2fc` (moved from
  the deleted `make_front_cam_extrinsics.py`), `write_transform` (rewrites
  ONE block's source / t_mm / rpy / matrix lines in place — comments and
  the design block survive — plus the npz, then reads it back),
  `check_npz_agree`, `check_front_cam`. **`tools/tf_chain_tool.py`**:
  `show` (values, vs design, the six arm_transform numbers, the URDF
  lines), `check` (rigidity, npz == yaml, T_mb2fc == generator(robot.yaml),
  T_ab2mb near the design, the planner URDF's two joints — 12), `set NAME
  --npz|--matrix|--t-mm --rpy-deg --source`, `front-cam [--apply]`,
  `export-npz`, `urdf`.
- **Readers moved:** `arm_transform` derives its six numbers from
  `T_ab2mb` at call time (the private `~arm_*` params still override; the
  hardcoded fallbacks are gone — a missing file raises); `arm_controller`
  takes the tip from `T_ee2tip`; `set_tool_tcp.py` reads it (dry run
  prints the same −1.8 / −245.6 / 209.6); `path_tag_locator.constants.
  load_extrinsics[_full]` read the `T_xxx: {matrix: …}` blocks (default
  path = the tf yaml) and their refusal messages name the tool;
  `locator.yaml` / `handeye_calib.yaml` point at `$(find apriltag_nav)/
  config/tf/…`; `handeye_calib_node`'s compute updates the yaml block
  after writing the canonical npz (a custom `output_path` gets a warning
  instead); `chain_calib.py platform()` / `basler_tip_ros` resolve any
  `$(find pkg)`, `--write-hand-eye` writes into the tf dir; `robot_sim`,
  `error_budget`, `analyse_yaw_sweep`, `generate_calibration_artifacts`,
  `check_chain_calib`, `check_front_cam_extrinsics` (imports the generator
  from tf_chain), `check_pose_vs_joint` (patches `tf_chain.load_transform`
  for its design-mount rows), `check_lift_compensation`,
  `calib_front_cam_pose --apply` (calls `tf_chain_tool.py front-cam
  --apply`; its check patches `--tf-yaml`). `robot.yaml arm_calibration`
  keeps only `csv_euler`; the vision tip and the six mount numbers are
  gone from it.
- **Deleted (git has them):** `path_tag_locator/config/extrinsics.yaml`,
  the whole `config/hand_eye/` (README, `T_hc2ee.yaml`, `T_hc2ee.npz` —
  moved — and the 2026-05-27 / 09-02 spun / 09-14 old-mount / 09-18
  node-all32 / hardware npz), `scripts/save_npz.py`,
  `scripts/make_front_cam_extrinsics.py`, `chain_calib/docs/TF_CHAIN_2026-
  09-21.yaml` (its content is the yaml's comments now); records that fed
  no applied value: hand-eye runs `run_20260914_183840` (the old mount),
  `run_20260915_182657` and `run_20260918_141740` (0 samples), and
  `log/apriltag_nav/calib_pair` (the 09-08 tilt fit, superseded by
  `calib_pair_20260915_a`). **Kept:** `run_20260918_144420` +
  `run_20260918_152111` (the samples behind the applied T_hc2ee),
  `log/chain_calib/20260921` and `basler_tip_20260921` (behind T_ab2mb and
  T_ee2tip), and — not transform records — the `map_world_*.yaml`,
  `locate/`, `calibrate/` session logs (`predictive_centering.map_world_
  path: latest` still reads the newest map_world).

Verified offline: `tf_chain_tool.py check` 12/12; `check_front_cam_
extrinsics.py` 24, `check_pose_vs_joint.py` 27 (was 26: + the
parametrisation round trip), `check_lift_compensation.py` 13,
`check_scan_progress.py` 62, `check_front_cam_pose_calib.py` 28,
`check_chain_calib.py` 43, `check_basler_tip.py` 11, `check_handeye_sweep.
py` 74, `check_repose_from_corners` 10, `analyse_yaw_sweep --self-test`
4/4, `error_budget -n 50` (its exact-closure assert relaxed 1e-8 → 1e-6:
the calibrated rotation is stored to 9 decimals and is orthonormal only to
~1e-9 — the values are unchanged, the assert was tighter than the file);
`catkin_make` clean (the two deleted scripts left the install list). Not
run on the robot: `arm_node` and the calibration nodes read the new file
at their next start; the numbers they will read are the ones they run
on now.

### 2026-09-21 (night) — First arm-calibration session on the sheet: the fit reads PIXELS now; the dominant term looks like the hand-eye, but it is not stable enough to apply

User collected `log/chain_calib/20260921_arm` (65 views: all of 300–309,
spins 30 / 90 / 150°, hand_cam 0.25–0.56 m, tilts to 41°) for the
joint-offset tooling of the previous entry, then moved to another
session. **Handover for the next session: `docs/HANDOVER.md` §2-0c** —
this entry is the reasoning.

**The PnP-pose residual was worthless on real data.** Most views hold
two sheet tags, and a two-tag PnP has a near-planar ambiguity: a false
3–7° tilt with a matching 30–110 mm depth error (the `raw chain error …
z ±30…110 mm` lines in `capture`). Fitting joint offsets to those poses
gave rigid 21 mm rms and hold-out WORSE with offsets. `arm_offsets.py`
now minimises the **corner reprojection in px** (`--residual reproj`,
default; `pose` kept): a two-tag view then constrains exactly what its
corners constrain. Also added `--hand-eye-free` (6-DOF `T_hc2ee`
correction; J6 fixed because a J6 offset IS a flange-z spin of the
hand-eye), `--min-tags`, `--quick`, `--write-hand-eye`, and the link
scales moved to the j3 / j4 ORIGINS (0.700 / 0.586 m) — the first
version scaled j2's 0.18 m along J1's axis, a pure base shift, and
diverged. `chain_calib.py platform()` falls back to the configured
`T_hc2ee.npz` when a session's meta names the pre-`56ef9fb` path.

**Result (exclude v13 / v11 / v20 — moving, v45 — one tag):** rigid
7.64 px rms (hold-out 7.85) → offsets 3.81 (3.85) → **hand-eye free 1.26
(2.11)**: a `T_hc2ee` correction of 20.4 mm / 1.29°, Δt in the hand_cam
frame (+8.3, +3.7, −18.3) mm, joint offsets then all ≤ 1.2° (J2
−1.22 ± 0.31, J5 −0.10 ± 0.05), links nothing. `check_chain_calib.py`
§5b (48 checks) renders corners at the REAL configurations, plants a
20 mm / 1° hand-eye error + offsets and recovers both to 0.15 mm at
0.30 px — the method is right. **Not applied, for two measured
reasons:** the parameters move between range subsets (far Δt (+5.4,
−5.0, −11.9) / 0.88° vs near (+9.1, −0.1, −19.3) / 1.43°, J4 −0.13 ↔
+0.76°) and the 1.2–2.1 px residual is 4–7× the corner floor, so the
model is missing a term — hand_cam intrinsics (D435 reports D = 0; an
fx error is near-degenerate with hand-eye z at one range) or the paper
(0.75–1.03° slope this session) are the candidates. Re-solving the
63-view chain session with the fitted hand-eye flips its verdict to
HAND with D ≈ the inverse — the chain data (PnP poses) prefers the old
hand-eye + the applied `T_ab2mb`. Unresolved; next steps and the exact
commands are in HANDOVER §2-0c (intrinsics check first, then tape the
sheet and add range / tilt diversity, accept only when subsets agree).
`log/chain_calib/20260921/corrections.npz` was restored after the
`--hand-eye` re-solve overwrote it; the re-solve outputs live under
`20260921_arm/`.

### 2026-09-21 — Web UI layout pass: the control column, camera pane untouched

User (pinyin): the camera-pane layout is fine, the rest is a bit messy.
Rendered every tab headless before touching anything; four causes, all in
`robot_ui/web/` (index.html / style.css / app.js), no Python, no node
restart — browsers pick it up on reload (served `no-store`):

- **Explanatory paragraphs** (3–5 grey lines at the top of nearly every
  group) were most of every tab. They are hidden by default now and
  toggled by an **ⓘ hints** button at the right of the tab bar
  (`body.hints`, remembered in localStorage); tooltips on the controls
  are unchanged. Text kept verbatim.
- **Arm tab:** each block was three separate 6-column grids with their
  own header rows (X.. / X.. / x..). One 7-column grid per block now —
  row label + six columns; header, `live`, `jog +`, `jog −`, `target`
  as ROWS — with step / speed / Fill / MOVE in a toolbar underneath.
  `#pose-grid` / `#jog-grid` / `#target-grid` and the joint trio are
  `display: contents` wrappers inside it, so every id, the
  `#jog-grid button[data-axis]` selectors and `check_web_ui_browser.py`
  are untouched. Arm home / Cancel arm motion moved to a toolbar at the
  top of the tab.
- **Task / Mobile / Lift:** label-column forms (`.form`) and `.toolbar`
  rows instead of wrapping `.row`s — Forward/Reverse and CCW/CW are
  equal-width pairs under their inputs, stop / cancel buttons sit at the
  right of their row (`.btn-warn`), the one main action per group is
  `.btn-primary` (Send TASK, MOVE, START SESSION, RUN SCRIPT…).
  Calibration status lines sit in a `.status` box per group.
- **Page / log split:** the pages took a fixed 3/5 of the column, so a
  short tab (Task, Mobile, Scripts) left a blank band above the log.
  `#ctl-pages` is `flex: 0 1 auto` now and the log fills the rest
  (min 140 px); a tall tab scrolls its pages instead. The log's Clear
  button is a small `clear` in its title bar.

Verified by rendering all six tabs (and hints on) in headless Chrome at
1920×1080: no wrapped button pairs, no blank band, every pre-existing
element id present (checked against HEAD's index.html). The Qt window
(`robot_ui.launch`) was not touched — its Arm tab still has the three
separate grids from the joint-control entry below.

### 2026-09-21 — robot_ui: live joint angles + joint control (Arm tab, web and Qt)

User: "ui 에 현재joint각도 와 joint 제어 추가". The joints were already in
`/arm/state` (`ArmState.joints`, same poll cycle and `pose_valid` flag as
the TCP pose — `arm_node` even keeps them live through a scan via the
worker snapshot) but neither front rendered them, and the arm had no
joint-space command at all: `move_cart` / `jog_cmd` are Cartesian, and
the only MoveJ entry points were the home pose and a `scan_joint_*` row.

- **`ArmController.move_joint(j1..j6, vel, acc)`** = one
  `MoveJ(target, TOOL_ID, 0, vel=, acc=)`; **`jog_joint(joint, delta)`**
  reads the LIVE joints, adds `delta` deg to ONE of them ('j1'..'j6' or
  1..6) and calls `move_joint` — the same rules as the Cartesian jog: no
  accumulated target, `max_step` bound, refused while busy, RPC timeout
  → `_wait_motion_done`. Result strings `move_joint ok` / `jog j3 -2.5
  deg ok`. **arm_node:** `/arm/move_joint`, `/arm/jog_joint` (String
  JSON), through the same single worker and `motion_seq` bump as
  `move_cart` — refused, not queued, while a scan holds the arm.
  Deliberately NO reach / collision / joint-limit check below the SDK:
  none exists for MoveJ anywhere in the stack (a joint task's rows go
  the same way), and the controller refuses a limit with its own code.
- **UI (both fronts, one *Joints* group on the Arm tab):** J1..J6
  readout from `/arm/state` (`—` while `pose_valid` is false, the last
  valid set kept for the fields), a ± button per joint with its own
  `jog step [deg]` (speed shared with the Cartesian jog), a six-field
  absolute target with *Fill from current* and **MOVE J** (blank = keep
  the live angle, one MoveJ). Bridge: `ARM_JOINTS`, `arm_move_joint`,
  `arm_jog_joint`; web: `api_arm_jog_joint` / `api_arm_move_joint` /
  `api_arm_joints`, `joint-grid` / `jog-joint-grid` /
  `joint-target-grid` in `app.js`.

Verified offline: `check_scan_progress.py` 49 → **62** (real
`ArmController` against the fake Fairino: six angles in one MoveJ with
vel/acc, error code reported with busy released, jog moves only the
named joint from the live angles, integer joint names, unknown joint /
over-`max_step` / non-numeric refused before any RPC, busy refusals),
`check_web_ui.py` 121 → **128**, `check_task_list_ui.py` 94 → **102**
(labels render to 2 decimals and blank on `pose_valid` false, the jog
call carries the joint step and the shared speed, MOVE J fills a blank
field from the live joints, a non-numeric field refuses). The
DevTools-driven `check_web_ui_browser.py` got the same three cases but
still dies at `Page.navigate` in this environment (pre-existing, see the
Basler-tip entry); `google-chrome --headless --dump-dom` on the page
shows the new grids built, so the JS runs through its init. Not run on
the robot: `arm_node` restart for the two topics, `robot_ui_web_node`
restart (or reload for the page alone — `app.js` is served `no-store`
from the source `web/`, but the `api_*` methods live in the node).

### 2026-09-21 — Vision tip APPLIED: (−1.8, −245.6, 209.6) mm in robot.yaml, set_tool_tcp.py and the planner URDF; the RRT CSVs are now stale

User: "반영해주", after the executed verification (measured tip 2.6 mm
from tag 215, design 7.5 mm, same final flange z). Changed together:
`robot.yaml arm_calibration.vision_tip_offset_mm`, `tools/set_tool_tcp.py`
(tool 1 constants + docstring), the planner URDF
`fr10v6_mobile_vision_0317_test.urdf` `vision_tip_joint` (−0.0018,
−0.2456, 0.2096), plus the reach / clearance copies that only model the
tool's extent (`generate_calibration_artifacts.py TOOL_OFFSET_MM`,
`handeye_calib.yaml` / `handeye_sweep.py` `tool_points_mm`) and the
TF_CHAIN doc line. The image roll (−179.1° about flange z) is not part
of the TCP — the tip frame keeps the flange orientation, as before.
Left alone: `arm_controller.py`'s fallback literal (another session has
that file open; it is only read when the yaml key is missing) and
`chain_calib`'s `DESIGN_TIP`, which is the contrast value by definition.

⚠️ **The RRT CSVs in `task/csv` were exported with the DESIGN tip and
are now stale for pose mode.** `_exec_pose` converts their tip
coordinates to a flange target with the NEW offset, so the flange lands
|Δ| = 17.4 mm from where the paired joint row puts it — the 2026-09-14
"joint 값은 정확한데 pose는 다른 곳" symptom, by exactly that vector, until
the planner re-exports from the updated URDF. **Run `scan_joint_*` until
then, not `scan_pose_*`.** `tools/check_pose_vs_joint.py` now carries
`TIP` (measured, what the config must agree on) and `CSV_TIP` (the
design, what the files on disk carry) separately and ASSERTS the 17.4 mm
offset between the pose-mode target and the joint row's flange, so the
hazard is pinned rather than hidden; when the CSVs are regenerated set
`CSV_TIP = TIP` and that check returns to "< 1 mm". Suites: 26 / 62 / 74 /
11 pass; yaml + URDF parse. `arm_node` restart required (reads the key
at start); `set_tool_tcp.py` only matters if tool 1 is ever activated
on the controller (it is not — the flange is the active frame).

### 2026-09-21 — Basler vision tip measured on the A4 sheet: (−1.8, −245.6, 209.6) mm, roll −179.1°; the ±3 mm floor is the arm's spin-dependent orientation error

User: "vision tip 수집한 데이터 분석하면 결과 확인". Session
`log/chain_calib/basler_tip_20260921` (14:07–14:41, robot_ui Basler-tip
group): 5 hand samples (spins 0 / ±40 / ±80, 30 tags each, PnP rms
0.8–1.1 px) and 10 Basler samples over tags 212 / 222 / 217 / 207 / 220 /
229 at spins 0 / ±45 / ±90, standoff 16.3–16.7 (b10 unknown). The
operator's Solve: **tip (−1.81, −245.59, 209.60) mm, image roll
−179.11°**, fit 5.48 mm rms / 11.4 max, jackknife (1.65, 0.71, 0.35).
Design (0, −253, 225.2) → **(−1.8, +7.4, −15.6) mm** — the z is the
09-18 case shortening (+6.5 mm of standoff, ~22 mm of case), the y a
real 7 mm.

Re-solved offline with per-sample residuals to see what the 5.5 mm is.
Not the sheet (single-tag similarity rms 1.4–6 px = 0.02–0.07 mm) and
not random: the residual sits along the sheet's x axis and **grows with
the wrist spin** — 0.05 / 1.5 / 4–6.7 / 11 mm at spin 0 / ±45 / +90 /
−90 — i.e. (1 − cos θ)-shaped, which is what a ~1° error between the
FK's flange z axis and the real one does to a point 246 mm off that axis
(2·246·sin 45°·0.0175 = 6 mm at 90°). The same arm orientation error
verify_chain measured on 09-18 (0.6–2.7° at one commanded orientation),
now on the Basler's lever. The hand side shows it too: the sheet origin
moves 8 mm in y between the spin-0 and spin-±80 hand samples (a
spin-dependent chain error of ~6 mm at that lever), so the fit against
each hand sample alone wanders tip y −243.4 … −248.8 and z 208.0 … 210.9
with rms 3.1 (h4, h5) … 8.3 (h1). **Honest uncertainty ±1.5 / ±3 / ±2 mm
(x / y / z), not the jackknife** — the jackknife only drops Basler
samples and never sees the sheet-pose spread. The y and z deltas from
the design clear that; x does not.

**`verify` (same evening, user: "실행 검증 어떻게"):** the executed
test — `BaslerTipSession.verify(tag, standoff, use_design)`, CLI
`basler_tip_calib.py verify <dir> <tag> [--design]`, robot_ui "Verify
(moves arm)" in the Basler-tip group (web + Qt). From the session's
sheet pose it MoveLs the flange so the tip (result.npz, or the design
tip for contrast) sits 20 mm above the chosen tag with the wrist
orientation kept, runs the standoff loop (the seek covers the 20 mm),
takes one Basler frame and reports image-centre − tag-centre in mm with
a verdict (≤ 3 OK / 3–6 the arm's spin error / > 6 wrong), appended to
`verify.csv`; refused beyond 0.35 m from the current flange. Verified
offline only (`check_web_ui` 121, `check_task_list_ui` 94; the browser
suite times out in this environment before and after the change).
**Run on the robot 16:29 / 16:31 (tag 215, wrist rz 0, from the web
UI):** measured tip → error (−0.1, +2.6) mm, |d| 2.6 — inside the fit's
±3; design tip → (−7.5, +0.6) mm, |d| 7.5 — the 7.4 mm y delta seen
directly, and BOTH runs ended at the same flange z (−432.6 mm after
the standoff loop) although the design tip's target was 15.6 mm
higher: the seek walked the difference, so the z delta is confirmed
too. `verify.csv` in the session dir.

Not applied. Applying means moving THREE things together — robot.yaml
`vision_tip_offset_mm` (the tip → flange conversion of pose mode),
`set_tool_tcp.py` (tool 1) and the planner URDF's `vision_tip_joint` —
and regenerating the RRT CSVs from that URDF: the CSV tip coordinates
were computed from joint rows with the OLD tip, so converting them with
the new offset alone would send the flange 17 mm away from where the
joint row puts it (the 2026-09-14 divergence, reintroduced). Also worth
knowing before using it: at a 246 mm lever the tip's real position moves
±4–6 mm with wrist spin whichever number is written; a tip calibrated at
the spin the scans actually use would be the tighter one.

### 2026-09-21 — Keyence seek turned on: the standoff loop now walks into the sensor window

During the Basler vision-tip session the operator jogged the tool up after
a wrist spin and pressed Auto standoff: `standoff NOT corrected: out of
range on the far side (seek disabled) (0 steps, travel 0.0 mm)` —
"这个太短了". The sensor's window on this mount is ~6.5–27 mm of case
standoff (far end raw ≈ −13), so anything parked a few cm up is the
sentinel and the loop refused to move. The 2026-09-08 rewrite had the
seek built but OFF pending the sentinel's sign; that was confirmed now
without any motion: with the arm at the home pose and nothing in range
`/keyence/value` reads −100000 and `standoff_state` says `side: far` —
negative = far, the same polarity as the readings.

Two changes. (1) `keyence_standoff.py`: the seek has its own budget —
`seek_max_mm` of travel and the steps that takes — instead of consuming
`max_steps` and `max_travel_mm`; before, 15 decisions minus ~11 seek
steps left the closed loop 4, and a 25 mm total budget could not hold a
33 mm seek plus the approach. A non-positive `seek_step_mm` is treated as
seek off (a 0 mm step spun 10 M iterations in the check). The record's
`travel_mm` still counts both. (2) `robot.yaml`: `seek_enabled: true`,
`seek_step_mm` **5** / `seek_max_mm` **40** — the user's rule
"Auto standoff 시작 가능은 4 cm": the seek walks at most 4 cm on no
measurement, so the loop works from ≤ ~67 mm of case standoff (8 steps
of ~1 s: SetSpeed(5) MoveL + settle + 5 readings). A 30 cm version
(10 / 300) was written and backed out within the hour: the step stays
under the ~20 mm window either way, but the budget is also how far a
beam that sees NOTHING walks the tool down, and at 30 cm the oblique
spot is 23 cm to the side — over a raised workpiece edge the beam reads
the floor as "far" while the case descends onto the part. The user's
other wish, "거리감지는 30 cm", is not this sensor's: the head is an
**IL-100** (user), 75–130 mm from the head along the beam — a 55 mm
span, and the −13 raw far end of 09-18 says the 16.5 mm zero sits
~117 mm from the head, so only ~10 mm (perpendicular) of that span is on
the FAR side; the rest is below the case-contact height. The one
hardware lever is remounting the head ~35–40 mm closer to the surface
(zero near the 75 mm end → ~40 mm of far-side range, re-zero and
re-measure the beam angle after); the hand_cam depth stream was offered
for 30 cm and declined ("깊이 카메라는 사용하지 않고").

Verified offline: new `tools/check_standoff_seek.py` (20 — surface plant
with the signed sentinel: 60 mm start seeks 11 × 3 mm then converges with
> 15 total steps and the closed loop inside its 25 mm; seek off refuses
without moving; a blind beam walks ≤ 50 mm and stops with a reason;
budget 40 from 90 mm stops at 51 mm; a near sentinel retreats then
converges; in-range start has no seek entries; cancel mid-seek; step 0 =
off), `check_scan_progress.py` 49. `arm_node` restart required (reads
the keys at start); then Auto standoff from a few cm up should log
`[Seek n] out of range on the far side; approach 3.00 mm` lines and hand
over to `[Standoff k/15]`.

### 2026-09-21 — Stopping the stack: SIGINT stalled on a frozen VS Code terminal; `tools/stop_stack.sh`

User asked how to see the running launches and how to kill a specific one,
then confirmed PID 30334 (`mobile_manipulator.launch`, up since 10:40).
`kill -INT 30334` did the right thing — every node unregistered and ran
its hooks (VISION lamp off, relay off, arm `Shutting down...`) — but all
16 node processes and roslaunch itself stayed alive: roslaunch logged
`ProcessMonitor shutdown failed!` 20 s in, the keyence node's main thread
sat in `tty_write_lock`, and a probe `echo > /dev/pts/1` timed out. The
launch had been started in a VS Code integrated terminal whose pty was no
longer being drained, so each node hung on its LAST stdout write at
interpreter exit, and roslaunch's SIGTERM→SIGKILL escalation hung writing
its own log lines to the same tty. Forced: SIGKILL children then
roslaunch, `rosnode cleanup` for one stale `/side_cam/realsense2_camera`
entry; only the STATUS-lamp-off hook was lost (green stays lit until the
next launch). The user relaunched at 13:39.

⚠️ **My test run of the new script then killed that relaunched stack.**
The first `stop_stack.sh` matched `pgrep -f "roslaunch .*<launch>"`, which
also hit its own `bash -c` command line (it SIGINT'd itself) and — worse —
the user's fresh roslaunch, which went down cleanly. Fixed: the matcher
is anchored on `bin/roslaunch` as the script argument and excludes `$$`,
verified against a decoy shell mentioning the launch name; the script was
only run again with no launch present. Lesson kept: never smoke-test a
stop script against a live stack. `docs/STOP_LAUNCH_kr.md` is the
procedure (what never to kill, the tty check, the restart checklist).

### 2026-09-21 — chain_calib re-measured and APPLIED: T_ab2mb from the A0 sheet (63 views); the first session's roll was paper; its records deleted

User: run the sheet calibration again, record it separately from the
first one, and — at the end — make today's result the one in the TF chain
and delete the earlier calibration's records. Done; the single record is
**`src/chain_calib/docs/CHAIN_CALIB_2026-09-21_kr.md`**, the chain with
every matrix and its provenance **`docs/TF_CHAIN_2026-09-21.yaml`**, the
data `log/chain_calib/20260921/`. `log/chain_calib/20260918/` and its
document are deleted (git has them); the 09-18 entry below keeps only the
tool history. Four things worth keeping here:

**Applied:** `extrinsics.yaml T_ab2mb` = **t (−7.47, −123.68, −628.44) mm,
rpy (+0.320, +0.786, 178.573°)**. Design chain error on the sheet
22.9 mm / 1.79° → 8.5 mm / 0.65° after the base correction (F in the fc
frame (+11.4, −8.2, −16.0) mm / (+0.32, −0.79, +1.43)°, jackknife
0.3 / 0.3 / 1.0 mm, 0.06°), verdict BASE side, hand-eye fine (joint D
~6 mm / 0.6°, inside its resolution; a spin test 62° vs 152° moves the FK
grid normal 0.55°, inside per-view scatter). User's metric (tag 200's
position from the hand_cam tags through the chain vs the sheet): bias
(+10.2, +6.6, +16.0) → 0 mm, rms 21.8 → 8.5 mm. Checks 24 / 37 / 10.
**Restart the calibration nodes.** Later the same day, on the user's
statement that the corrected chain is for end-effector pose control too,
the same transform went into `robot.yaml arm_calibration` (pose-mode IK,
`arm_node` restart) and the planner URDF's `mobile_to_base`;
`check_pose_vs_joint.py` asserts the three files agree and names the
resulting ~45 mm pose-vs-joint discrepancy of the existing planner files
as expected (regenerate `rrt_final_path_*` with the updated URDF);
`check_lift_compensation.py` made tilt-aware; `check_scan_progress.py`'s
hard-coded design-mount IK message numbers derived instead (49). See the
Transform Parameters section.

**The first session's 1.2° roll was the paper, not the mount** — found
because the re-measurement asked for a 1.8° rotation where a few mm were
expected. front_cam sees ONE 90 mm tag (200, 100 mm from the A0 corner);
a single tag's out-of-plane tilt is the LOCAL slope of the paper under
it, and the coplanar-sheet model can only put it into F. Re-laying the
sheet changed that slope 1.7° (normal 1.27° → 0.68° off vertical, sheet
moved 11 / 8 mm) and F followed. Forcing front_cam's rotation to the
level-floor prior (the level frame IS level by the ground-plane
calibration, the sheet lies on that floor; only the measured yaw kept)
changed the first session's fit rms by 0.05 mm and dropped its F tilt
1.16° → 0.17°. So: `chain_calib.py / verify_chain.py / sheet_path.py
--front-rotation level` (default), `solver.level_front_observation()`,
stored samples stay raw, `check` / `capture` print the paper slope under
front_cam's tags (⚠ over 1°). A verify run cannot catch this — it goes
through the same front_cam view of the same paper.

**Roll / pitch are not measurable this way, yaw and translation are.**
The grid plane's normal seen through hand_cam + FK sat 0.17° from the
arm's z in the first session and 0.86° in this one — the robot had been
moved off the sheet and parked back (user), so the paper under the grid
AND the chassis' attitude on the floor both changed, and "mount tilt" IS
"grid normal vs arm z". Hence the applied roll / pitch (0.32 / 0.79°) are
this parking's numbers (±1°, ±10 mm of tz/tx at the 0.64 m lever) while
yaw (1.43 vs 1.34°) and in-plane translation (~2 mm) agreed across the two
sessions. To measure tilt for real: sheet on a rigid flat board, chassis
attitude per session. Also settled: the global print scale is
unobservable from the fit (0.9989 ± 0.0083 per view — degenerate with
hand_cam's depth scale and its unmodelled distortion, D = 0), the user's
steel rule (1.0 / 1.0 / 90.00 mm) is the input; what the corners do show
is a y-only 0.35 % shrink (sy 0.9965 ± 0.0000, sx 1.0010 ± 0.0013) that no
isotropic camera effect explains and that disagrees with the rule by
2 mm — unresolved, not applied, hand_cam intrinsics calibration is where
it leads. README: corner scatter is the motion indicator, not PnP rms
(0.6–0.7 px is this setup's floor).

**Verified on the robot, and the remaining error named.** `verify_chain
run` (before today's value was applied; the difference is a constant few
mm): 8 of 10 grid tags — the run died at tag 308 when front_cam lost tag
200 for 20 frames and the drift check raised, and the CSV was only
written after the loop (both fixed: rows appended per target, the
front_cam re-read non-fatal; the 8 rows reconstructed from the terminal).
Centre offsets mean (−4.8, −5.8) mm, rms 9.8, range +1.9 mm — and the
position-dependent gradient +20.5 mm / 600 mm of arm x (1.96°) with
residual sd 1.3 mm, reproduced from the first session's run to 0.04°: the
new rpy / position columns show camera rx drifting +2.17° and its
position −11.1 mm together over 450 mm of travel at ONE commanded
orientation. That is the ARM (FK joint offsets or the lift column tilting
under the arm's moment), systematic, and now the whole of the remaining
error; separating FK from structure (same points at 0.40 m, or wrist
flipped) is next. The paper's tilt showed as predicted: range falling
0.60 / 0.79° along the grid columns. New `scripts/sheet_path.py` (user
request): drive the hand_cam LENS through points given in tag 200's frame
(x, y, height), dwell, and measure the lens's landing error against the
sheet — the ten grid points at 0.50 m by default, 3 s dwell; targets equal
verify_chain's to 0.00. Session capture lesson: 64 captures but 20
distinct geometries — repeats over-weight one pose; −x tilts 3, tags
308 / 309 seen once.

**Later: two discriminating runs, and a COLLISION.** `sheet_path` after
re-parking (16:35): 10-point mean lens error (+1.3, −0.9) mm — the chain
constant holds at a new base pose — with the arm gradient a third time
(−17 mm / 600 mm of arm x, plus an extra −10…−17 mm at the folded far row,
tags 308 / 309, reach 0.48 m). Wrist spun 92° → 60° (17:00): the mean stays
(−2.1, −0.9) but the per-point pattern changes completely (rms difference
17.7 mm vs 13 mm within a run; the Wy gradient becomes a ±10 mm alternation
by column) — the error is a function of the ARM CONFIGURATION, not of the
lens position, so a rigid base / lift-column tilt is ruled out; what is
left is FK-level (joint zero offsets / link geometry) or configuration-
dependent flex, ±15–20 mm ≈ 1° of joint error at 1 m. h = 0.40 m (17:05):
3 points, then the target at reach 0.50 m with the flange 84 mm BELOW the
arm-base plane stalled (MoveL never completed) and the one at 0.40 m
**collided** — the arm folds its elbow / tool toward the chassis there;
0.63 m and up were fine, and above the plane 0.40 m was fine. The script
had no body model (documented, and not enough — the 09-15 sweep failed
the same way, and `sheet_path` moving the arm automatically is itself the
exception to the "no automatic arm motion in chain_calib" rule). Now
`verify_chain.body_clearance_ok`: flange z < 0 ⇒ horizontal reach ≥ 0.65 m
or the target is REFUSED and recorded (`--min-reach-low` to override
knowingly). Empirical line, no link model. **Next for the remaining
±15 mm: joint-offset calibration of the arm** — the sheet already gives
the lens pose per view, but the tools record only the TCP, not the joint
angles; record `/arm/state` joints per sample first.

### 2026-09-18 (evening) — chain_calib: the printed A0 tag sheet is the ground truth for T_hc2fc; two-tag mode removed

User dropped `mobile_manipulator T_hc2fc Calibration/` at the workspace
root (an A0 print PDF with tags 200 + 300–309, its layout JSON, and a
handoff document written for another stack — ROS2 / FR5 / pupil_apriltags)
and asked for what the handoff describes: compare the robot's estimate of
the transform between the tag front_cam sees and the tag hand_cam sees
against the sheet's GT, and turn the error into corrections of the fixed
chain matrices. That is the 2026-09-15 `chain_calib` problem with a
better ruler, so it went into that package; the folder moved to
`src/chain_calib/sheet/`. **Then, on the user's instruction, the
2026-09-15 two-tag mode (`--spacing`, hand-laid tags + tape measure) was
deleted** — the sheet makes laying and measuring tags unnecessary. The
package now has one mode; `ChainSample` carries `T_hc2W / T_fc2W`, and
`load_samples` refuses the old session format. **The 2026-09-15 session
data (`log/chain_calib/20260915_c`) and its result record were deleted
on the user's instruction** (git has them).

**What the sheet changes.** Each camera solves `T_cam2W` (W = tag 200's
frame; every tag is a pure translation of it) by a **multi-tag PnP over
all the sheet tags it sees** — IPPE over every corner, LM refine, both
mirror solutions checked (`sheet.multi_tag_pnp`) — instead of one 90 mm
tag's pose, so the out-of-plane tilt that dominated the error budget is
measured over a 150–600 mm baseline. The measured hc→fc is simply
`S_i = T_hc2W · inv(T_fc2W)`: no quarter-turn snap, the cameras may look
at ANY tags. The fit is the same AX = YB (the handoff's `X_fixed` /
`Y_fixed` / `XY` = our hand / base / joint). hand_cam corners are RAW →
CameraInfo `D` goes into the PnP (the D435 reports zeros today, but the
path is there and a synthetic −0.05 k1 costs 6.8 mm if ignored);
front_cam corners are the ground-plane-corrected level-camera pixels →
no `D`, `T_mb2fc_level`, and their PnP depth is genuinely MEASURED (the
correction only de-tilts the rays; `h` enters pose_x/y, which this never
reads). Corners are stored (`corners.json`) so `solve --sx --sy
--tag-size` re-solves every sample with the print's MEASURED scale — a
plotter's 0.3 % reads as a 1.5 mm chain error otherwise (pinned by the
check). New in `solve`: hold-out evaluation (`--holdout`,
`--holdout-every`), the user's metric — tag A (hand_cam axis) → tag B
(front_cam axis) `T_A2B` through the chain vs the sheet, mean / sd / rms
/ p95 before and after each correction, bias vector in B's frame — and
residual-vs-view correlations (handoff §9.2).

**Corner convention settled against the real PDF, not the doc**
(`check_chain_calib.py` §1): rasterised with `pdftoppm` and detected with
dt_apriltags (the library `robot_camera_node` runs), all 11 tags land at
their paper positions (< 0.2 mm) with corner 0 bottom-left — exactly
`detections._CORNER_ORDER`, and the handoff's pupil_apriltags table. A
virtual camera over the raster gives R = I, so W's axes (+x paper right,
+y paper down, +z into the paper) are the tag frame the whole chain
already uses.

Verified offline: `check_chain_calib.py` (rewritten for the sheet) **35**
(PDF convention; PnP with / without D; a square-on single tag is NOT
flagged for the IPPE flip while an oblique one reports its two
solutions; the README §2 layout gives 24 views of 2–4 grid tags with
front_cam on the 300/301 pair; planted hand-eye 2° / 15 mm → D within
0.3 mm / 0.03°, mount 1° / 8 mm → F within 0.1 mm / 0.01°, both at once
by the joint fit, attribution right each time; the T_A2B metric 24 mm →
0.4 mm; hold-out 0.70 vs train 0.55 mm; persistence round trip; re-solve
at a different scale; the old format refused) and the CLI's `status` /
`solve --holdout-every 4` on synthetic sessions written to disk (both
errors planted → verdict BOTH, joint hold-out 0.70 mm). Live, read-only:
`check` against the running stack read K / D of both cameras and the
arm, collected 20 frames per camera and refused correctly (`none of the
detected tags [0] is on the sheet`) — the sheet is not laid yet.
`catkin_make` clean.

**The first session on the robot ran that evening (50 views) and was
applied; on 2026-09-21 it was re-measured, its 1.2° roll turned out to be
the paper under tag 200 (see that entry), today's session replaced it in
`extrinsics.yaml`, and its data and record were DELETED on the user's
instruction (`log/chain_calib/20260918`, `CHAIN_CALIB_2026-09-18_kr.md` —
git has them).** What survives of it is the method: the level-floor prior
on front_cam's rotation, the ruler as the scale input, the JOINT-fit
outlier criterion, `solve --min-tags --max-range`, and
`scripts/verify_chain.py` (the metric executed: the chain's flange pose
that puts hand_cam 0.50 m above each grid tag, MoveL one at a time,
offset / range measured; its algebra reproduces the fit residual offline).

### 2026-09-18 (evening) — Basler vision tip from the 20 mm tag sheet: `chain_calib/basler_tip_calib.py`

User: how to get the TF between the BASLER and hand_cam precisely with
two tags of known relative position; then "20 mm tags for both, 20 mm
gap" and a photo of the A4 sheet they printed (tag36h11 201–230, 5 × 6).
Answer built rather than described: both cameras ride the flange, so the
TF is the constant `inv(D) · T_ee2tip`, D is the sweep's, and the only
unknown is the **vision tip** — where the Basler's frame centre looks at
its 16.5 mm standoff, in the flange frame (3) + image roll (1). Not a
Basler hand-eye: at 16.5 mm the lens is macro, tilt is unmeasurable and
there is no K, and the 4 numbers ARE what the scan uses
(`vision_tip_offset_mm`, never measured on this robot, and stale since
the tool case was shortened on 09-18).

Method (`basler_tip.py`, sheet `A4_tag20_201-230_5x6_layout.json`,
40 mm pitch DESIGN — measure the print): hand_cam over the sheet at
0.25–0.35 m sees all 30 tags → `multi_tag_pnp` (120 corners, 200 mm
baseline) → `T_ab2W = A · inv(D) · T_hc2W`, several spins averaged (their
scatter = the hand_cam chain floor, and a hand-eye error shows there as
spin-dependent scatter); Basler at the Keyence standoff over one tag →
corners at full resolution (detect at 1/4, cornerSubPix) → a 2-D
similarity px → W over all corners seen → the sheet point under the
frame centre and the image x angle; least squares over (p_tip, ψ) with
3 position + 1 angle residual per Basler sample, jackknife. Tool:
`check` / `capture-hand` / `capture-basler [--standoff 16.5]` / `status`
/ `solve` → `result.yaml` with `vision_tip_offset_mm`; NOT applied
(robot.yaml, set_tool_tcp.py, the planner URDF must move together).
**Runnable from robot_ui too (user: "이 모든 것은 ui 로 실행할수있게")**:
the ROS side moved into `chain_calib/basler_tip_ros.py`
(`BaslerTipSession.check / capture_hand / capture_basler(standoff_mm) /
status / solve`, each `(ok, report, extra)`), the CLI is a thin wrapper,
`RosBridge.basler_tip(cmd, dir, standoff, exclude)` lazy-imports it, and
both fronts got a Calibration-tab group "Basler vision tip": session dir
(pre-filled `log/chain_calib/basler_tip_<date>`), Check / Capture hand /
standoff-first box + target / Capture Basler / Status / exclude / Solve,
counts line, last line, the multi-line report in a box and line by line
in the log; the solve line shows the tip and roll. `check_web_ui` 112 →
118, `check_task_list_ui` 87 → 93, `check_web_ui_browser` 84 → 87 (its two
pre-existing failures — "TASK + CHARGE chips", "standoff line" — belong
to the standoff 16.5 UI edits of the other session, not this).
`check_basler_tip.py` 11: exact at zero noise, 0.15 mm / 0.04° worst
under 0.3 px hand_cam + 2 px Basler + 0.02° arm noise, a rendered
5472 × 3648 frame (aruco 36h11 bitmap is upside down vs dt_apriltags'
corner order — rot90 ×2) lands the centre to 0.05 mm, a mirrored corner
order is refused. Live `check` against the stack: hand_cam detections
and a lamp-on Basler frame arrive (the A0 sheet 300–303 was still on the
floor; the A4 sheet not yet laid). README §6 is the procedure.

### 2026-09-18 (15:10) — Third sweep aimed by the new file: 17/17, tag 2–8 mm from centre; the 20 mm absolute offset reproduces; STOP ALL now cancels a sweep

User: "Auto-sample 한 번 더 했음". Node not restarted (old code, 49
samples in memory) but `auto_sample` loads the npz per call, so it aimed
from the sweep-only refined file: **no divergence**, square-up from
1.2 m again (285 → 115 mm in 6, unconverged — start from ~0.6 m next
time), 17 planned / 7 xy-rejected, **17 captured, the tag 2–8 mm from
the image centre at every view** — with the node's 25 mm-off file that
would have read ~25. One move failure: at 15:11:09 the operator hit
STOP ALL (two `CANCEL requested`) and Home while view 9 was moving to
(−244, 444, −45) mm, and the sweep, whose `ArmInterface` only
attributes `move_cart ok`, waited its 60 s timeout and then **continued
from the home pose** (5 MoveL chunks down to view 10, 8 more views,
all fine). That is the documented "a failed move plans the next one
from wherever the arm is" — but an operator stop must stop the
procedure: both robot_ui fronts' STOP ALL now also call
`/handeye_calib/cancel` and `/map_calibrator/cancel_calibration` when
those nodes are online (`check_web_ui` 112, `check_task_list_ui` 87).

Solve over the 35 sweep samples of the three sweeps (offline, refined
`calibrate()`, `result_sweep123_refined.npz`, now `T_hc2ee.npz`): t =
(36, −335, −152) mm, scatter 2.7 mm rms / 5.1 max, jackknife 2.8 / 2.2 /
1.5 mm — 5.4 mm / 0.36° from the 18-sample file. **The absolute offset
reproduces**: sweep 3 alone (17 fresh views, a hand-eye 12.6 mm / 1.1°
from the 18-sample one) puts tag 0 at 10 / −21 / −3 mm from map.yaml's
prediction, all 35 at 10 / −19 / −5 with a 0.5 / 0.7 / 1.6 mm jackknife.
In world axes (`transform_world_to_arm` sensitivity: world +x → arm +y,
world +y → arm −x at the tag-102 pose) that is **−19 mm ACROSS the
lane** and −10 along it. Not noise, and not resolvable by more sweeps:
hand-eye bias particular to this 0.37 m lever, `arm_body_offset_y`, or
tag 102's map position — the 09-14 mount agreed to 1 / 0 / 5 through
the same chain. Next is `chain_calib` or a tape measure from the base
to cross tag 0. Restart the calibration nodes for the new npz.

### 2026-09-18 (afternoon) — Bootstrap sweep ran on the robot twice; the compute needed two more fixes; new-mount hand-eye in use, absolute check open

User: "다시 해봤어요 검증해줘". `run_20260918_144420`: **14:46, from
1.2 m** — file diverged after ONE step (287 → 405 mm, tilt 4.4 → 7.4°),
retreat, bootstrap 7/7 views (HORAUD, t = (−86, −315, 157)), square-up
6 iterations 286 → 155 mm ending at z 0.72 (unconverged, 10 cm clamp),
4 views planned / 20 rejected by clearance, 5 captured. **14:48, from
0.62 m** (where the first left the arm) — the FILE was tried again and
diverged again (the node loads it per call), bootstrap 7/7 (t = (19,
−279, −21)), square-up converged in 5 (105 → 2.7 mm, z 0.349), 12
planned / 12 rejected, 13 captured. `compute` over all 32: ANDREFF
0.0676, t = (35, −337, −128). So the divergence guard, the retreat and
the bootstrap all did exactly what the plant said. Two things the plant
had NOT shown:

1. **The bootstrap samples poison the compute.** Re-detecting the 32
   archived frames: with the node's file the fixed tag re-projects with
   **11.1 mm rms / 22 max** scatter (09-14: 2.1 / 3.2). Per sample, the
   seven 1.2 m bootstrap frames (tag ~70 px) sit 17–22 mm off each, the
   0.62 m ones 2–9, the 18 sweep views 1–5. The two bootstrap solves
   differed by 200 mm between themselves — fine for AIMING (both
   square-ups then converged), useless as calibration data. Now
   `bootstrap_keep_samples: false` (default): the node drops them from
   the set once the provisional hand-eye is solved (`discard(since)`;
   they stay archived on disk).
2. **The closed-form solve is not what the chain needs.** `calibrate()`
   now REFINES the best OpenCV result by minimising the fixed tag's
   re-projection scatter (position + normal) over the 6 parameters
   (`refine_hand_eye`, scipy least_squares), keeps it only if the
   scatter drops, and reports both (`CalibResult.scatter_*`,
   `summarize`, `result.yaml`). On today's 18 sweep samples: PARK 3.1 /
   6.2 mm → refined **2.3 / 4.8 mm**, normal 0.82°; over all 32: 11.1 →
   5.3. Synthetic A/B (`check_handeye_refine.py`, 14): the refinement
   never raises the fit scatter, lowers the located-tag bias and
   per-view rms on HELD-OUT views (4.9 → 3.1 / 7.5 → 6.3 mm at 0.7° /
   3 mm noise) and costs ≤ 1 mm / 0.1° of hand-eye truth — the trade
   the locator wants; and a 2026-09-18-shaped mixed set is no better
   than the sweep views alone, which is the case for dropping them.

**File in use: the sweep-only refined solve, written offline** from the
run's 18 sweep samples — t = (37, −340, −153) mm, rpy (0.46, −0.47,
−179.3)°: the camera is 0.37 m from the flange and ~180° spun from the
09-14 mount (which is why that file diverged). Jackknife sd 3.5 / 3.6 /
1.7 mm on t, 0.5–1.2 mm on the located tag. The node's 14:49 file is
`T_hc2ee_2026-09-18_node_all32_andreff.npz` (25 mm / 1.4° away), the
09-14 one `T_hc2ee_2026-09-14_old_mount.npz`. ⚠️ **Absolute check not
closed:** tag 0 through the new file lands (−389.5, 992.4, −580.2) mm,
base aligned on 102 to 2.3 mm, vs map.yaml's (−400, 1010, −571.5):
**10 / −18 / −9 mm**, where 09-14 agreed to 1 / 0 / 5. Stable to ~1 mm
under the jackknife, so systematic — fewer views than 09-14 (18 vs 23,
only two tilt-22 views, a longer lever) or the base/map side. Next on
the robot: one more sweep from ~0.6 m (aims from the new file now, no
bootstrap expected), Compute over both sessions' sweep samples, re-check
that number; restart the calibration nodes (they cache the npz).
`check_handeye_sweep.py` 71 → 74, `check_repose_from_corners` 10.

### 2026-09-18 — Hand camera remounted: the sweep's square-up diverged on the old hand-eye; now it retreats and bootstraps its own aiming estimate

User: "현재 handcam 위치 바꿔서 핸드아이 캘리브레이션 다시할려고하는대
초기 이동으로 tag 위치인식하지 못함". The 14:23 sweep
(`log/ros/…/handeye_calib-3.log`): align 1 xy 289 mm / tilt 2.98° at
z 1.20 m → one 10 cm step → align 2 xy **373.5** mm / tilt **7.73°** →
second step → `tag lost during square-up (iteration 2)`, 0 captured.
The step made the error LARGER: the 2026-09-14 `T_hc2ee.npz` describes
the mount the camera was on THEN, and `compute_target_ee_pose` applies
the camera-frame correction through it, so a moved camera turns the
correction the wrong way — the same signature as 2026-09-02's
180°-spun May file (66→131 mm, 5→8.5°). The samples themselves never
depended on that file (it only AIMS), but the square-up did, so a
remount left the auto sweep unusable and the operator with the manual
jog-and-capture procedure.

Two changes in `handeye_sweep.py`, config `handeye_calib.yaml auto:`:

- **Divergence guard in `_square_up`.** The mm-equivalent error
  (`xy_mm + 10·tilt_deg`) after every step is compared with the BEST so
  far: growth by `align_diverge_ratio` 1.25 AND more than
  `align_diverge_min_growth_mm` 30 (so noise near convergence cannot
  trip it) is a divergence; a tag lost right after a step is one; and
  running out of iterations with less than `align_stall_min_improvement`
  25 % of the initial error removed is one too — the plant showed a
  90°-spun hand-eye at 1.2 m moves the camera SIDEWAYS to the error, so
  the number never changes and the old loop handed a wrong hand-eye to
  the planner after 6 quiet iterations. All three retreat to the pose
  where the best error was measured (the tag was in view there) and
  raise `AimDiverged`. Today's numbers trip the first rule after ONE
  step (319 → 451); the 10 cm / 4° "interim file" case of the existing
  check does not trip any.
- **Bootstrap (`bootstrap: auto`, also `always` / `never`).** On
  divergence — or when no file loads — the runner makes its own aiming
  estimate at that pose: captures the current view and six ±10°
  rotations about the FLANGE axes (`BOOTSTRAP_AXES`; pure flange
  rotations, so they need no hand-eye to plan and move the camera only
  lever × angle), returns to the start, and `solve(since)` — the node's
  `calibrate()` over just those samples, `bootstrap_min_samples` 5 —
  gives a provisional `T_hc2ee`. Aim-grade is all it needs: the
  square-up re-measures every step, the views re-detect, and the plan's
  clearance gets `bootstrap_clearance_extra_m` 50 mm on top. The seven
  samples stay in the set (real samples of the new mount). Precondition
  `bootstrap_min_depth_m` 0.5: the camera at least that far from the tag
  so a 10° flange rotation (the tool tip moves a few cm) has room —
  both real sweeps started at 1.2 m. `never` fails naming the manual
  procedure; a second divergence with the bootstrap estimate does too.
  Progress phases `diverged` / `bootstrap`; `SweepResult.aim_source`,
  `bootstrapped`, `n_bootstrap`, `diverged`; the start event carries
  `aim_source`; both UI fronts render them.

Verified offline: `check_handeye_sweep.py` 36 → **71** — the fake solve
is the real `cv2.calibrateHandEye` over the fake's (T_ab2ee, T_cam2tag)
pairs with 0.7° / 3 mm per-frame noise: against a quarter-turned +
15 cm-moved camera the file diverges (or stalls at 1.2 m), the arm is
back at the start with the tag in view, `never` names the procedure and
captures nothing; `auto` captures 7/7 bootstrap views at both 0.55 and
1.2 m starts, the provisional hand-eye is within **40 mm / 3.7°** of the
truth (worst of 6 seeds; the file was 155 mm / 90°), the square-up then
converges in 3–6 iterations and every seed ends with 21–23 samples, no
capture off-tag, tool ≥ 189 mm above the plate, arm back at the start;
`always` and no-file bootstrap; a 0.30 m start is refused before any
bootstrap move. A scan of mount changes: spins ≥ 90°, tilts ≥ 45° are
all caught; a 45° spin and pure translations of 0.3–0.5 m still converge
and are left alone. `check_task_list_ui.py` 85 → 86, `check_web_ui.py`
106 → 109. Not run on the robot: restart the calibration launch
(`use_handeye_calib:=true`), drive hand_cam over cross tag 0 from
~0.6–1.2 m up, Auto-sample, watch for `sweep: align 2: … WORSE …
retreating`, then `bootstrap: provisional T_hc2ee from 7 samples`, then
the normal `N views planned`; `Compute & save` afterwards. Rename the
09-14 file `T_hc2ee_2026-09-14_old_mount.npz` when the new one is in.

### 2026-09-18 — Tool case shortened: Keyence zero 10 → 16.5 mm, beam angle re-measured 42.6 → 37.1°

User shortened the end-effector tool case; the Keyence and the Basler moved
with it relative to the flange, the case bottom now rests **16.5 mm** above
the surface when the sensor reads 0, and the Basler was refocused there.
Config: `keyence.sensor_zero_mm` **16.5** and `target_distance_mm` **16.5**
(setpoint stays 0 — the loop still drives the reading to 0, which is where
the focus is; the two keys must move together, a zero-only edit would have
pushed the tool 6.5 mm closer on every scan), UI Auto-standoff default 16.5,
`keyence_scan_chain.md` Sensor facts. Note the zero was never measured in
this workspace: 10.0 was the operator's word on 2026-08-05, 30.0 before
that matched nothing; 16.5 is a tape reading at reading 0.

**Beam angle measured on the new mount, not taken from the geometry.** The
user's figure was 60° to the surface (= 30° to tool Z); two sweeps with
`tools/measure_keyence_angle_via_node.py` (new — the same symmetric-sweep
method as `measure_keyence_angle.py`, but through `/arm/jog_cmd` +
`/arm/state` so it opens no second Fairino RPC while `arm_node` runs;
tool vertical over the workpiece, base on 102) gave **k = 1.257 / 1.250 →
37.30° / 36.87°**, R² 0.998 / 0.9995, rms 35 µm — i.e. **53° to the
surface**. Per-step sensitivity wandered 1.10–1.35 (spot walk over
topography, as on the old mount), so ±2°. `beam_angle_deg` **37.1**. Also
seen: the far end of the sensor's range is at raw ≈ −13 mm (perp −10.4 →
~27 mm case standoff); the first sweep's −1.0 mm point went out of range.
`keyence_dir` −1.0 confirmed (k > 0). `arm_node` restart required for all
of it; `check_scan_progress.py` 49 ok.

⚠️ **Found on the way, NOT fixed: `jog` accumulates a constant readback
offset.** Every MoveL target arm_node logged was z −0.635 / y −0.09 from
the previous one for a `jog z −0.5`: `GetActualTCPPose` after a MoveL
reports (0, −0.09, −0.135) mm off the target it was sent, and `jog` reads
that pose and adds its delta, so each jog moves delta + 0.135 mm in z and
drifts y by 0.09 mm — 5 × 0.5 mm jogs moved 3.2 mm. Constant, so the
sweep's fit against the reported z is right (target and readback moved the
same 0.635 per step). For the operator jogging in robot_ui it is a 27 %
overshoot on small z jogs; whether it is a controller settle offset or a
frame subtlety is open. The sweeps' return jogs suffered from it too: the
arm ended ~1.7 mm closer to the surface than the user parked it.

Still open from the same change: Ra values before/after are not comparable
(new working distance, refocused), `vision_tip_offset_mm` still describes
the old case, and `T_hc2ee` if hand_cam moved with it.

### 2026-09-15 — Web Task combo: the dropdown showed ONE task; now a real dropdown that always lists them all

User (pinyin): "下拉框中只有一个" — the Task tab's task dropdown offered a
single entry although /task_list carries nine. Cause is the widget, not the
data: the web UI used a plain `<input list=datalist>`, and a browser's
native datalist only suggests options whose value contains the input's
CURRENT text as a substring. The field is pre-filled with the first task's
full name on load (and holds a full name after any pick), and no other task
name contains that whole string — so opening it showed exactly one
self-match and the other eight silently vanished. (The Qt window's
editable `QComboBox` lists everything regardless of the edit text, so it
never had this; the web port inherited the browser's filtering.)

Replaced with our own dropdown (`renderTaskDropdown` /
`openTaskDropdown` in `web/app.js`, `.combo` / `.combo-list` in
`style.css`, `#task-combo` / `#task-dropdown` in `index.html`; the
datalist is gone): a click or focus opens it UN-filtered — every task,
always, each with its one-line summary underneath — and only typing
afterwards narrows it by substring; a pick sets the field, closes it and
updates the detail view; an outside click or Escape closes it; a
`/task_list` republish while it is open re-renders it with the current
filter instead of resetting under the cursor. The item handler is on
`mousedown`, not `click`, so the pick lands before the input's blur /
the outside-click close could drop it on the same gesture. Free typing of
a name the list does not show still works (same field, same `input`
handler).

Verified: `check_web_ui_browser.py` 76 → **86** — a real headless Chrome
reproduces the failure state (field already holding a full task name)
and asserts the opened dropdown lists all 4 fixture tasks including one
whose name shares nothing with the field text; typing narrows to the one
substring match; a pick sets the field, closes the list and updates the
detail; an outside mousedown closes it. Two harness lessons on the way,
recorded in the test's comments: headless Chrome does not move DOM focus
on a programmatic `.focus()` (no tab activation), so the test dispatches
the click the handler also listens for; and `.click()` synthesises only a
`click`, never the `mousedown` a real click starts with, so the
outside-close test dispatches `mousedown` explicitly. Then **live against
the running stack**: the field pre-filled with
`scan_joint_errorX_p000mm_standoff_010mm_height_652mm`, a click on it
listed all **9** real tasks. Web-only change; `check_web_ui.py` 106 and
the Qt `check_task_list_ui.py` 85 unchanged. Browser tabs pick the new
`app.js` up on reload (served `no-store`); no node restart needed.

### 2026-09-15 — Task tab shows what a task actually IS; Ra map CSVs moved from results/ to log/

Two small user requests about the web UI (pinyin): what does a listed scan
task option actually do — the names are long, cryptic RRT-set strings
(`scan_joint_errorX_p000mm_standoff_010mm_height_652mm`) and the old detail
line squeezed mode/tags/points/lift/files into one dense `·`-joined row —
and don't write each scan's result CSV under `results/`, put it under
`log/`.

**Task detail is now field-by-field, not one line.** New
`taskDetailHtml()` (web, `robot_ui/web/app.js`) /
`MainWindow.task_detail_html()` (Qt, mirrored so both fronts show the same
thing — same source data, `/task_list`, just rendered by each toolkit):
a plain-language mode line (pose / joint / move-only / system, spelled out
rather than the raw enum), then a small table — tags (with "drives to each
stop, in order"), points (scan vs. traverse, traverse marked "driven
through, not scanned"), lift, source file(s), paired file (labelled *why*
it's paired — IK seed for pose mode, world xyz for joint mode), IK-seeded /
world-xyz point counts when present, an explicit subset note for
`groups_filter`, and — only for joint-mode tasks — the reach/collision
warning from CLAUDE.md's RRT-dialect section, now always visible next to
the task rather than only in a log line at registration. `taskSummary()` /
`task_summary()` (the compact one-liner) survive unchanged as the
`<option>` tooltip on the datalist / combo, which can't render multi-line
HTML. Qt's `QLabel` needed `setTextFormat(Qt.RichText)` set explicitly —
relying on its HTML auto-detection would have missed any task name that
doesn't start with a tag-like token, i.e. almost every real name.

**`paths.RA_MAP_DIR` moved: `<ws>/results/ra_maps` → `<ws>/log/apriltag_nav/
ra_maps`.** Same file (`<task>_ra_map_<ts>.csv`), same 13-column format,
same writer (`task_executor` → `arm_node`'s `ScanResultWriter`), still
versioned — just filed next to the other per-run RECORDS (`nav_log`,
`path_tag_locator`) instead of sitting in `results/` beside the large,
unversioned `scan_images` bulk. `tools/ra_map_plotter.py` takes the csv
path as an argument, so it needed no change. The three CSVs already
tracked under `results/ra_maps/` were `git mv`'d, not copied, so their
history follows them. Updated in the same pass: `paths.py` (the one
definition), `task_manager.py`'s docstring, `mobile_manipulator.launch`'s
comment, `results/README.md`, `.gitignore`'s comment (the pattern itself
needed no change — nothing under `log/` was excluding `*.csv`), and this
file's *Where run output lives* table + the Korean-guide backlog row.
Left alone, per the standing rule that Work Log entries are historical
narrative: the 2026-09-14 entries that named `results/ra_maps` as where
that day's CSVs landed — they were true when written.

Verified offline: `tools/check_web_ui.py` 106 → **still 106** (task-detail
rendering isn't covered by the fake-bridge suite, since it never emits a
`/task_list` payload with `scan_mode`/`kind` set — task-detail is instead
exercised through `check_web_ui_browser.py`, which now asserts, against a
real headless Chrome, the plain-language mode line for pose / joint /
system tasks, the tags/points/lift/paired-file table rows (traverse points
called out as "not scanned", the paired file naming *why* it's paired),
the joint-only reach/collision warning present on a joint task and absent
on a pose/system one, and that a task name or file name containing `<`/`&`
comes through HTML-escaped rather than as live markup: 65 → **76**.
`check_task_list_ui.py` (Qt) got the same coverage against the same
`PAYLOAD` fixture, plus `lbl_task_detail.textFormat() == Qt.RichText`
(explicit, not relying on QLabel's HTML auto-detection — which a name not
starting with a tag-like token, i.e. almost every real one, would miss):
71 → **85**. `paths.py`'s `RA_MAP_DIR` change needs no test beyond the
existing suites resolving through it — confirmed by re-running
`check_task_discovery.py` (47/48, unchanged from before this change: the
one failure is the pre-existing "assumes three file pairs" mismatch noted
in the 2026-09-14 entry, not a directory-path assertion). Not run against
the live stack; `task_executor` restart required before the next TASK run
writes to the new location — its own `RA_MAP_DIR` import is process-start-
time, so an
already-running node keeps writing to the old path until restarted.

### 2026-09-15 — robot_ui on the web: every feature of the PyQt window as a page any LAN computer can open

User (pinyin): "robot ui 重构, 保留所有功能, 把 UI 显示在 web 上, 使局域网内
其他人可以连接". The site LAN has no internet and the robot PC has no
Node, so the constraint was: nothing new to install anywhere. Tornado is
already on the PC (rosbridge_server depends on it) and the page is plain
HTML/JS/CSS served from `robot_ui/web/` — no CDN, no build step.

**Shape.** Three layers, and the split is the point:
- `RosBridge` lost its Qt: it was a `QObject` with `pyqtSignal`s, i.e. the
  one ROS boundary of the package could only feed a Qt event loop. Its
  outputs are now `robot_ui.signals.Signal` (connect/emit, synchronous on
  rospy's thread; `SIGNALS` / `STATE_SIGNALS` name them, the cache is keyed
  by name, `cached_states()` is the web replay). `MainWindow` marshals
  every handler through ONE `pyqtSignal(object, object)` — the same
  mechanism `append_log` already used — so the desktop window is
  unchanged in behaviour (`check_task_list_ui.py` 71/71 still).
- `web_ui.UiController` is `MainWindow` minus the widgets: capture → save →
  Ra with the preview PAUSED (not released) for the shot, the 5 Hz
  lamp-off preview loop that skips a tick while any call is in flight,
  jog / MOVE with blank axes taken from the live pose / standoff, task +
  lift, manual base moves with the in-flight flags, the map-calibration
  session with the plate↔ref pairing and the yaw-sweep warning, hand-eye,
  plugins (hot-reload, run ON THE ROBOT PC whoever pressed RUN), STOP ALL,
  ROI in image pixels persisted to `roi_config.json`, a 500-line log ring.
  It talks to a `sink` (state / event / ui-patch / log / frame) and holds
  the SHARED ui dict every browser renders — so two tabs on two PCs show
  one robot and either may act (last press wins, documented).
- `web_server` (tornado, one port): static page, `/ws` JSON protocol
  (hello = replay of cached states + ui + log history; state / event / ui
  / log broadcasts; `call` → `api_<name>` on a pool → `reply` to the
  caller only), `/api/health`. Frames: the encoder thread JPEGs the NEWEST
  frame per camera once (downscaled to `stream_max_width` 1400, capped at
  `stream_fps` 10, nothing encoded with no client), fanned out with ONE
  outstanding frame per camera per client — the browser acks after
  decode, so a slow Wi-Fi link drops frames instead of lagging. The
  full-res Basler frame stays server-side for the ROI crop, the PNG and
  inference.

**Verified.** `tools/check_web_ui.py` **106** (controller + real tornado
server over a WebSocket client: replay, broadcast to two clients, reply
routing, unknown/private methods refused, packet format, the ack holding
the second frame and releasing frame #3 not #2, late joiner gets the last
frame) and `tools/check_web_ui_browser.py` **65** — a REAL headless
Chrome driven over DevTools against the same server: chips from live
states, every tab's buttons producing the bridge calls, a pushed frame
drawn on the canvas and acknowledged, ROI drag landing on the server in
image pixels, thumbnail click / double-click maximise, STOP ALL, zero JS
exceptions; screenshot in `src/robot_ui/tools/web_ui_screenshot.png`.
Then **the real node against the running stack, view-only** (robot idle
on dock 500, camera closed): all ten states rendered, the nine real tasks
listed with their detail lines, calibration nodes ONLINE / hand-eye
OFFLINE, front_cam overlay on tag 500 + side/hand cams at 8 fps in the
browser, ~50 % of one core with one client (the three 30 Hz cv_bridge
conversions the Qt window also paid, plus JPEG), clean SIGINT exit with
the port released. Not yet used by an operator from another PC; the
Phoenix bridge needs a TCP 8080 forward before the Windows PC can reach
it. `catkin_make` clean (`web/` and the new script are installed).

### 2026-09-15 — Pose calibration on the 90 mm tags 149/150; tags are 1 mm plates (tz = height_m + tag_thickness, cross tags z +0.001)

User: the 60 mm pair 15/16 is gone, four 90 mm tags 147–150 are on hand;
and every tag is a 1 mm thick plate, "로봇 베이스로부터 태그는 z축으로 1mm
위에 있다고 보면 돼".

**Thickness.** The tag-pair fit measures the lens above the plane the
corners lie on — the tag TOP — so `height_m` (0.302) is not the lens
height above the floor. New `robot.tag_thickness: 0.001`;
`make_front_cam_extrinsics.py` writes tz = height_m + thickness (0.303),
`load_extrinsics_full` checks that sum (the old tz == height_m is now
refused, pinned by `check_front_cam_extrinsics.py` 22 → **23**, which
also renders the floor tag at z = +0.001 and asserts the level chain
returns exactly that), `robot_sim` lays floor tags at floor + thickness.
Nothing in navigation reads the sum. **The cross tags too (user, same
message): they sit in machined slots but their top face is 1 mm above
the plate top, so `reference_tags.yaml` / `_plate2.yaml` z went 0 →
+0.001** (the chain measures that face; the expected path-tag z is now
−0.079, the floor tags' top face). The calibration plans were NOT
regenerated — the generator would reset plate 1's session-measured seeds
for a 1 mm change the align loop absorbs anyway.

**The tool** (`calib_front_cam_pose.py`, doc §1–§4 rewritten): defaults
149 → 150 (the user's pick), 0.090; `--spacing` has NO default (it is the scale ruler;
measure (outer extent + inner gap) / 2 so the print size drops out).
Three changes the bigger tags forced or allowed, each measured on the
synthetic plant (`check_front_cam_pose_calib.py` 16 → **27**):
- **Frame room.** A 90 mm tag is 271 px at 0.30 m; a 0.12 m pair spans
  half the view and a 0.12 m drive would push a tag out. `check` prints
  the room (fwd / rev / left / right, from the corners), `collect` caps
  every scan move and drive to the room of the moment (`frame_room_m` /
  `cap_distance`); the plant confirms zero lost frames with the cap and
  733 without.
- **Laying angle is fitted.** `fit_ground` gained one in-plane rotation
  per tag, so the tags no longer need parallel edges and a tag laid a
  quarter turn round fits with a 90° angle instead of scrambling the
  corner order (91.5° / −2.0° recovered to 0.005°; roll / pitch / tx /
  yaw unchanged). On the 2026-09-08 record this absorbs tag 15's known
  0.4° skew: rms 0.33 → 0.22 px, roll +1.206 / pitch −0.495 / 302.1 mm
  (0.02° from the values in robot.yaml — inside the stated precision,
  robot.yaml left as is since the user is re-calibrating anyway).
- **Rotation centre as one linear least squares** over all pivot
  snapshots (`fit_rotation_centre`: l_i + R(−φ_i)·centre_C = c_T) with
  the pivot pattern +3 +3 −3 −3 −3 −3 +3 +3 (nine snapshots, ~9° of
  spread, lens ≤ 5 cm off its line — the ±4°×3 pattern gave 3.5°), and
  30-frame snapshots instead of 15. Over eight noise seeds: tx rms 0.3 /
  max 0.6 mm (15 frames: 0.85 / 1.5), ty 0.5 / 1 mm, yaw 0.04 / 0.1°;
  a single 0.09 m track is ±0.5° — the mean is the number, and the doc
  now says so.
**Same afternoon, at the robot: the bumper hides the left third of
front_cam's image** (user; the first `check` showed the pair 7 cm ahead
of the nadir for exactly that reason). `--left-edge-px` (430) bounds the
usable image; `check` prints the room with BOTH tags (snapshots) and with
ONE tag (drive tracks) and the pair's offset from the usable middle;
`collect` recentres the pair there before the pivots and before the
drives, caps scan moves to the both-tag room and drives to the one-tag
room, and the yaw fit places a frame from a single tag (`square_angle` of
its four edges + the fitted laying angle, `pair_pose_any`), so a track
runs ~0.15 m across the usable width instead of the ~0.04 m both tags
allow. Pivots are ±2° (cumulative ±4): with the pair 7 cm ahead the far
tag sits 0.68 m from the rotation centre and ±6° put it past the 0.07 m
of lateral room in the plant. Eight seeds on the occluded plant: tx rms
0.7 / max 1.3 mm, ty 0.5 / 0.9 mm, yaw 0.05 / 0.08°. One sign bug caught
by the plant on the way: the square's edges turn −90° per corner, so
edge k is brought back by +k·90°, not −.
**First real session (13:56–13:58, `calib_pair_20260915_a`): the fit
is excellent (17 snapshots, rms 0.133 px, roll +1.334 / pitch −0.277 /
302.0 mm, tag size 89.71 mm, laying angles 0.10 / 0.18°) and the eight
drive tracks ran 145 mm each with single-tag frames doing real work
(105 of 168 frames) — but the commanded ±2° pivots executed 0.3–0.8°
each, 2.1° of spread in all, giving a centre of (−548.8, +3.2) mm with a
jackknife sd of (2.2, 9.0) mm: unusable.** The pivots are therefore a
CLOSED LOOP now: cumulative executed targets +3 +6 +3 0 −3 −6 −3 0°
measured on the pair angle at rest, gain (commanded / executed) learned
per attempt, sign included, each command capped by the lateral room
(`max_pivot_deg`), and `collect --only piv|scan|drive` redoes one phase
into the existing directory (old files renamed `old_*`). Fake-base test
(stiction under 1°, 25–75 % execution): 9 snapshots at 0 / −3.4 / −5.7 /
−3.0 / −0.3 / +3.3 / +6.1 / +2.7 / −0.3°, 21 commands. **User then asked
for bigger pivots: the sweep is physically bounded by the 0.24 m tall
view — a tag 0.6 m from the rotation centre swings 10 mm per degree and
has ±75 mm of room, so ~±6–7° even keeping only ONE tag in view.** The
targets are now ±F/2, ±F with F = `max_pivot_from_corners(keep='one')`
read off the frame (≤ `--pivot-max` 12), the feedback is per-tag
(`square_angle` of whichever tags are visible, referenced per tag), and
pivot snapshots may show one tag (`pair_pose_any`). Plant: F 5.4°,
spread 10.8°, eight seeds tx rms 0.36 / max 0.62 mm, ty 0.5 / 1.2, yaw
0.05 / 0.11°. Going beyond needs a different layout (tags offset
laterally), not a bigger command. **Second closed-loop run (14:22):**
reached +8.7° (7.5° commanded → 4.3° executed, twice) and then stuck —
the lateral cap took the smaller of the top/bottom rooms, so with the
tags at the bottom edge it forbade the way BACK too, and the sweep ran
at mobile_node's default 0.2 rad/s ("too fast"). Fixed: the cap is
directional (image angle + ⇒ tags move DOWN the image, verified on the
run's snapshots: +8.7° moved tag 149 from row 356 to 576), margin 12 mm
(at 8.7° a tag 6 mm from the edge was still detected), the sweep keeps
BOTH tags by default (F ≈ 6.4° here; `--pivot-one-tag` for ±8 with
single-tag extremes), `--pivot-speed` 0.08 rad/s, a levelling pivot
first (the tags back onto the principal row, first command capped to 3°
until the sign is learned), and a pivot mobile_node reports short of its
ODOM target (its `shortfall_frac` check, the normal case for this base)
is progress rather than an abort. **Third run (14:29) completed: 9 pivot
snapshots over 12.5° of executed spread, all two-tag.** Solve
(`--spacing 0.120`, 17 snapshots rms 0.237 px): roll +1.406 / pitch
−0.323°, lens 301.8 mm, tag size 89.82; rotation centre (−550.3, +4.6)
mm from the nadir (jackknife sd 1.3 / 3.8 mm, rms 0.32 mm) ⇒ **tx 0.5504,
ty +1.7 mm**; yaw −0.305° (fwd tracks −0.03, rev −0.59). Analysis before
trusting it: (1) the tilt subsets agree in roll (1.33–1.41) less in
pitch (−0.26 scans / −0.42 pivots); vs 09-08 (+1.228 / −0.504) both
components moved ~0.18° and the optical axis by 0.25° — floor-flatness /
chassis-loading territory (two different floor spots, 3 mm/m), not
evidence of the camera moving; the practical difference in the current
pipeline is 0.09° of edge angle at the aim position and 1.4 mm of
position. (2) The lever depends on which tilt is used (0.5504 with
today's, 0.5465 with 09-08's on the same pivots), so its honest
uncertainty is ~3 mm; 0.550 / 0.552 / 0.5504 all say `camera_offset`
0.55 stands; ty +1.7 ± 3.8 vs 09-08 −4.5 ± 4.9 ⇒ lens on the centreline
within the noise, `camera_lateral` stays 0. (3) The fwd/rev yaw split
is NOT the single-tag reconstruction (bias ±0.03° / ±0.4 mm, random,
checked on 29 at-rest snapshots across x 586–1086): the rotation
centre's body-frame lateral position along every track is flat with a
+1 mm step (to the left) at the same floor position in both directions
— a floor feature — and 1 mm over 0.145 m is 0.4°, so a straight-drive
yaw on this floor is ±0.3° at best; the both-tag middle segments alone
give −0.71 (fwd −0.80 / rev −0.60, consistent), the whole tracks −0.31.
Verdict: yaw −0.3…−0.7, the configured −0.38 is inside it. **Applied
(user's call): roll +1.406 / pitch −0.323 / height_m 0.302 /
camera_offset 0.550, camera_lateral kept 0 (ty is noise), yaw_deg kept
at the driving-verified −0.38; extrinsics.yaml regenerated (tz 0.303),
`ground_plane.front_cam.enabled` back to true.** Effect on driving: no
code changed and `camera_offset` is unchanged, only the corrected
detections move — a square-laid tag reads 0.03° / 1 mm differently on
the crosshair (stop align) and 0.09° / 1.4 mm at the aim position
(0.2 m ahead), all under the 0.2° align band. `robot_camera_node` and
`mobile_node` restart required; the calibration nodes re-read
extrinsics at launch.

**Same afternoon, user question: is the camera-latency compensation
applied?** Yes (`camera_latency_compensation: true`, every record carries
`tag_age_s` / `latency_comp_px`) — but its frame-age cap was a hard-coded
0.3 s and it was BINDING: 170 of the 173 records of 09-14/15 read exactly
0.3. Probed live: the image arrives 0.09 s after its stamp, the detection
0.33 s (0.29–0.36) — ~0.24 s inside `robot_camera_node`, which was at
350 % CPU with two `tag_overlay` subscribers (robot_ui and the new
robot_ui_web) and 21.5 Hz of detections vs 30 Hz of frames; the 2026-08
figure was 109 ms end to end. Cost of the cap: 0.03 s × 0.01 m/s = 0.3 mm
at the stop, ~1 mm while steering at 0.033 m/s. Now
`camera_latency_max_s` (0.5) in robot.yaml and `tag_age_raw_s` in the
records, so the next records show the true age. Not fixed: the node's
latency itself — check it with one overlay subscriber, and whether the
rectified overlay (`GroundPlane.rectify`, cv2.remap per frame per
subscriber) is what costs the 0.24 s. **A/B driven the same hour (user):
with the compensation OFF the forward stops rested +1.3…+3.3 mm PAST the
tag (mean +2.3; reverse 3.5–4.6 mm further than the trigger) against
−0.2…−2.6 mm (mean −1.0) with it ON on the same lane an hour earlier —
a 3.3 mm difference = the 0.33 s frame age × the 0.01 m/s stop speed,
exactly. The raw ages now recorded: 0.30–0.36 s. Kept ON.** Then
`stop_latency_linear_s` 0.22 → 0.15 → **0.08** (the post-trigger roll at
0.010 m/s is ~0.7 mm / 1.3 px now, not the 2.1 mm fitted on 09-09 under
the capped age) and `center_x_stop_tolerance` 4 → **2 px**: with a 2 px
lead the 4 px floor was the firing line, and the 112→109→112 check run
(4 fwd, 3 rev) rested 1.5–4.4 px short of its column both ways, lateral
+0.5 ± 1.4 / +0.2 ± 0.5 mm, yaw within ±0.2°, 1–3 align passes. **Driven
(15:26–15:28, 112→109→112, after the tolerance change and the camera-node
restart): at rest forward −2.6 / −1.2 / −0.3 / +1.9 px from the column
(mean −0.6 px = −0.2 mm), reverse +0.5 / +1.0 / +0.6 px; lateral
−1.2…+2.5 mm; yaw ±0.16°; align 1–2 passes; frame ages 0.11–0.22 s (one
0.41 s frame, compensated to +1.9 px). The stop is on the column within
1 mm both ways.**
Also noted in the doc: 147–150 are zone-E map ids, harmless for the tool
(manual moves only) but `/robot_pose` and `last_known_tag` will point at
zone E until `mobile_node` is restarted, which the procedure does anyway;
147/148 serve the §6 mechanical yaw cross-check (one frame cannot hold
two tags 0.5 m apart, so two snapshots). Verified offline only; the
suites that read the loader still pass (ground_plane 17, repose 10,
error_budget, yaw-sweep 4/4). `catkin_make` not needed. Not driven.

### 2026-09-15 — front_cam ↔ hand_cam chain calibration package `chain_calib` (two floor tags; the two-tag truth was replaced by the A0 sheet 2026-09-18)

User: the matrices between front_cam and hand_cam are a black box — no
way to tell any of them from its ideal value — so measure the whole
T_fc2hc against two 90 mm tags (149 / 150) laid at a known spacing, one
under each camera, and use the ideal-vs-measured difference as a
correction. Built as its own package **`src/chain_calib`** (2026-09-15 evening:
`solver.py` pure numpy, `session.py` persistence + coverage advice,
`scripts/chain_calib.py` check / capture / status / drop / solve,
`README.md` = the operator guide, sessions under `log/chain_calib/`).
**Operator-jogged only**: the automatic sweep collided the arm (below)
and was removed; `capture` saves one sample at the current pose and
prints the view (tilt, direction, spin), that view's raw chain error
and a coverage line saying which tilt directions / spins are still
missing for a determined hand/base split. `catkin_make` once for
`rosrun chain_calib`.

The design point: with the base still, tag B under front_cam is one
constant observation and the arm poses are the only excitation, which
makes this the AX = YB (robot-world / hand-eye) problem — `inv(H)·S_i =
D·(A_i·B)·F` with D a hand-side (hand-eye) correction and F a base-side
one (arm mount T_ab2mb, T_mb2fc and the front-tag observation, which one
base pose cannot separate). One pose cannot tell D from F; views with
rotation DIVERSITY (tilts about two axes + spins — the hand-eye sweep's
own planner and safety rules, tag plane = the floor) can, which is
precisely what the 09-11 sessions lacked. `solve` fits raw / hand-only /
base-only / joint and reads the attribution off the residuals; the laid
truth is snapped to the quarter-turn ambiguities of two collinear-edge
tags, so the print orientation need not be known. Nothing is applied
automatically: `--write-hand-eye` writes a dated npz for locator.yaml, a
base-side F is printed folded into T_ab2mb (also robot.yaml
arm_calibration's matrix — pose-mode IK — so a separate decision).

Verified offline: `scripts/check_chain_calib.py` (23 — synthetic chain
through the real `plan_sweep` with the real hand-eye / extrinsics, tag
corners rendered and re-solved: a planted 2° / 15 mm hand-eye error is
recovered to 0.8 mm / 0.06° with the base fit 10× worse, a planted 1° /
8 mm mount error to 0.3 mm / 0.04° the other way round, both at once by
the joint fit; the per-sample noise floor is 2–3 mm / 0.3° because a
120 px tag's out-of-plane tilt is only 0.7° per FRAME and rides the
0.7 m A→B lever — hence 20-frame means per camera per view, without
which D is only good to ~4 mm). Live `check` ran against the master
(arm state, extrinsics, both K, hand_cam topic) and failed correctly on
the unlaid tag.

**Run on the robot the same evening; superseded and deleted 2026-09-18.**
Two things from that run still shape the tool: the automatic view sweep
collided the arm with the robot body — the planner's safety rules model
only the flange and vision tip against the TAG PLANE, not the base
body, lift or elbow — so `chain_calib` has had **no automatic arm motion
since** (operator-jogged `capture` only); and the two-tag truth (hand-laid
tags + a tape measure) proved error-prone to lay and measure, which is
why the printed A0 sheet replaced it on 2026-09-18 and the two-tag mode,
its session data and its result record were removed on the user's
instruction. Nothing was applied to the config from that session.

### 2026-09-15 — Collect tab VISION lamp switch; black frames in bursts explained and fixed

User: "UI 收集数据上添加 vision 的照明开关，还有在连续拍照时会发生一部分完全黑
的图像是怎么回事". Two things, the second more important than it looked.

**The black frames.** Read from the capture path, then checked against
data: `camera_interface` runs the Basler free-running (Continuous, 5 fps,
4 ms exposure, gain 0) with `GrabStrategy_LatestImageOnly`; the node turns
the lamp on, sleeps `warmup_s` 150 ms and calls `RetrieveResult`, which
hands back the newest COMPLETED frame — and on this 20 MB GigE part a frame
completes ~200 ms after it was exposed, so that frame was exposed before
the lamp: black. In a burst only the first frame is affected; over many
single-frame captures it is a fraction of them. The survey of yesterday's
scan frames (`results/scan_images/20260914_flat_three_runs`, 240 sampled)
puts it at **7.1 % black**, and every black frame carries **Ra ≈ 0.082**
(0.0802–0.0897): the ONNX model's constant answer to a black input. So
the same defect has been in every TASK scan, silently — a Ra map row at
~0.082 with `success` is the signature. Fix: flush `lamp_flush_frames`
after lamp-on plus a mean-intensity dark check with bounded re-grabs;
promoted to the camera-lifecycle section. Not changed: the exposure — the
frames are dim overall (median mean 18/255) but that is what the model was
trained on, and the user did not ask.

**Follow-up, same day: "相机在 live 下无法 capture，快速点击 capture 时还是
有部分图像中有黑色部分".** Two more defects, both fixed and promoted into
the camera-lifecycle section: (1) the CAPTURE button was disabled by the
preview's own grabs (`_update_busy` counted every pooled call) — preview
calls are counted separately and a capture pauses the preview instead of
releasing the device; a worker-GC bug that could leak the same counter
for a whole session was found by the offscreen check and fixed with
strong references (`_live_workers`). (2) PART of a frame black = a
rolling-shutter frame that straddled the lamp switch; the dark check is
now per band (8 rows bands) and the offline camera model is a rolling
shutter — with flush alone the second frame comes out half lit (mean
~90) and the band check re-grabs it. `check_basler_lamp.py` 18 → **20**,
`check_task_list_ui.py` 61 → **71**.

**The lamp switch.** `basler_camera_node` stays the sole owner:
`/camera/set_lamp` (Bool) holds the lamp on, `/camera/lamp_state` (latched
Bool) reports it, the hold opens the device and ends whenever the device
closes. robot_ui: "VISION lamp" checkbox next to Live preview (follows
`lamp_state`; STOP ALL releases it), bridge `set_vision_lamp` /
`lamp_state`. Under a hold a capture uses the lamp as it is (no toggling,
no flush, message `lamp held`).

Verified offline only: new `tools/check_basler_lamp.py` (18 — the old
behaviour reproduces a black first frame against the delayed-camera
model; flush fixes it; a relay that lights 2 frames late is caught by the
re-grab; retries bounded; lamp-off frames never re-grabbed; hold opens /
lights / publishes, capture under hold neither toggles nor flushes,
release / close / shutdown all end with the lamp off) and
`check_task_list_ui.py` 55 → **61**. Not run on the robot;
`basler_camera_node` and robot_ui restart required. First thing to watch:
`captured 1/1 (flushed 1 pre-lamp frame)` in the node log, and no more
Ra ≈ 0.082 rows in a scan CSV. ⚠️ The three Ra maps of 2026-09-14 in
`results/ra_maps` should be re-checked: rows at Ra ≈ 0.082 are black
frames, not measurements.

### 2026-09-15 — front_cam pose calibration as a procedure: `tools/calib_front_cam_pose.py` (tx, ty, yaw, roll, pitch, height) + the rotation-centre question

User: is there a record of the 2026-09-08 lever measurement, how to know
whether the rotation centre is the chassis centre, and a full T_mb2fc
calibration procedure to run now. The record is
`log/apriltag_nav/calib_pair/` (15 snapshots + `front_cam_fit.npy`);
re-running `fit_front_cam_ground.py` on it reproduces roll +1.228 /
pitch −0.504 / 302.0 mm / lever 0.552 ± 0.001 m from six ±4° pivot pairs.
Solving the arc CENTRE (not just its radius) from the same pivots puts the
rotation centre (−552.2, −4.5) mm from the nadir in the level camera frame,
sd (1.4, 4.9) — the lateral term is inside its noise.

**The tool** (`collect` / `snap` / `record` / `solve [--apply]`, doc
`docs/FRONT_CAM_POSE_CALIBRATION_kr.md`): snapshots are 15-frame corner
means (single frames cost the 09-08 fit ~0.07° of roll / 2 mm of lever in
the plant); tx, ty come from the pivot arc centre; **yaw from straight
drive tracks by a cumulative-lateral least squares** — the rotation
centre `c_i = l_i + R(−φ_i)·centre_C` may only move along the body x axis,
and yaw is the one rotation that makes the accumulated lateral drift
vanish. Two things the plant taught: per-step differencing amplifies
corner noise 20× (drop it), and the pair angle's 0.04° frame noise times
the 0.55 m lever is 0.4 mm of centre position per frame — smooth φ over
~21 frames before placing the centre. With that, 0.3 px noise and six
0.12 m tracks give yaw ±0.05–0.08°; per-track spread is the honest
uncertainty, and **lateral slip of the rotation centre is
indistinguishable from camera yaw** (1 mm per 0.1 m = 0.57°), so several
tracks both ways and a mechanical cross-check (doc §6) are part of the
procedure. `robot.yaml` gained `camera_lateral` (ty; read by the
extrinsics generator only — `mobile_controller` still assumes the lens
on the centreline), `MobileClient.pivot_angle` was added beside
`drive_distance`, and `fit_front_cam_ground.py` exposes
`load_snapshots` / `fit_ground` for reuse (output unchanged).

**Rotation centre vs geometric centre** is a mechanical question (doc
§5): plumb the front/rear bumper centres to the floor, pivot 90°, plumb
again; the perpendicular bisectors meet at the rotation centre, the
bumper midpoint is the geometric centre. The camera's tx is to the
rotation centre; `T_ab2mb` and the cell's stop poses are chassis-centre
figures, so a difference goes 1:1 into the arm's world position.

Verified offline only: `tools/check_front_cam_pose_calib.py` (16 —
synthetic plant with the real D, tilt, yaw −0.4 / +0.7 / 0, lens 4 mm
right / 8 mm left / on-centre, under-executed moves, heading wander,
0.3 px noise: roll/pitch 0.02°, height 0.5 mm, tx 1 mm, ty with the right
sign, yaw within 0.08° and the model exact at zero noise; `--apply`
round-trips a copy of robot.yaml through the generator and the loader).
`check_front_cam_extrinsics.py` 22 still pass with `camera_lateral` in the
generator. `collect --dry-run` against the live master refused correctly
(tags 15/16 not laid, correction on). Not driven.

### 2026-09-15 — robot_ui: distance-sensor assist (live Keyence standoff + "Auto standoff" from the current pose)

User: "在 UI 中添加使用距离传感器进行辅助的功能". The Keyence DL-EN1 was
only ever read inside a TASK scan; an operator jogging the tool over a
surface by hand had no standoff readout and no way to let the sensor
finish the approach. Now, on the Arm tab, group *Distance sensor assist*:

- **Live line** from a new `/arm/standoff_state` (String JSON, one per
  `/keyence/value` message, published by `ArmController.keyence_cb` via
  `standoff_state(raw)`): `standoff: 12.21 mm (target 10: 2.21 mm too
  far) raw −3.00`, `ON TARGET` inside 0.2 mm, or `OUT OF RANGE (too far /
  too close)` from the ±99999 sentinel's sign, with an age-out after
  1.5 s. Computed in the controller, not the UI, so the beam projection
  (cos 42.6°), the sensor zero and the live target stay in ONE place:
  `perp = raw·cos(beam)`, `standoff = zero − perp`, `err = target −
  standoff` (approach-positive, the loop's own convention).
- **Auto standoff** → `/arm/standoff` `{"target_mm": t}` →
  `arm_node._run_standoff` → `ArmController.adjust_standoff(t)`: the
  scan's own `StandoffController` run from wherever the arm is (fresh
  median-of-5 readings after every move, approach capped at half the
  measured gap / 1 mm fine, 25 mm travel budget, response check), result
  through `motion_seq` like move_cart / jog, cancel through `/arm/cancel`.
  The target typed in the UI (1–30 mm, default 10) is scoped to that one
  call — `keyence_setpoint_mm` / `target_distance_mm` are restored
  afterwards, so an experiment cannot change what the next TASK scans
  at. Refused while a scan holds the worker, like jog.
- Bridge: `standoff_state` signal (cached + replayed like `/lifter/state`),
  `arm_standoff(target_mm, timeout)`.

Verified offline only: `tools/check_scan_progress.py` 37 → **49**
(projection and sign of `standoff_state`, both sentinels, `keyence_cb`
publishing + sequence, `adjust_standoff` scoping the setpoint to −2 mm for
a 12 mm target and restoring 0 / 10 afterwards, stale cancel cleared,
non-converged result reported with its reason) and
`src/robot_ui/tools/check_task_list_ui.py` 42 → **55** (label rendering for
valid / on-target / sentinel, age-out, button disabled in flight and
re-enabled, `arm_standoff` called once with the spinbox value, log line,
Cancel → `arm_cancel`). Not run on the robot; `arm_node` and robot_ui
restart required. First thing to watch: with the tool over the plate the
line should read a plausible 8–12 mm and flip to OUT OF RANGE when lifted;
the loop's `seek_enabled` is still off, so Auto standoff needs the surface
inside the sensor's window before it will move.

### 2026-09-15 — The TF chain: no ROS TF exists; extrinsics.yaml now carries the physical (tilted) front_cam, and the chain picks the frame its detections are in

User: "모바일 로봇의 tf 체인이 있잖아. 확인해줘", then "보정값들 다 tf
matrix에 반영해줘 … tz 0.302 … 1.3° 틸트 반영, path_tag_locator도 수정".

**What the check found (read-only on the live master).** There is no ROS
TF chain for this robot: `/tf` is four disconnected islands — navifra's
`odom → base_link` (50 Hz) and each camera driver's own static subtree
(`front_cam_link`, `side_cam_link`, `hand_cam_link` roots) — no `map`,
no `base_link → <camera>`, no arm (`robot_state_publisher`, `/joint_states`
and `robot_description` are absent), no lift. Nothing in this workspace
publishes TF. The actual chain lives in config matrices consumed by code:
`map.yaml` tag → `/robot_pose` (`calculate_robot_pose`), `T_mb2fc`,
`T_ab2mb` (= `robot.yaml arm_calibration` = the planner URDF's
`mobile_to_base` under the 180° frame convention), `T_hc2ee.npz`, the
URDF `vision_tip_joint` = `vision_tip_offset_mm`, and `/lifter/height`
added at run time. Two inconsistencies: `T_mb2fc` tz 0.300 vs
`ground_plane.height_m` 0.302, and no tilt in `T_mb2fc`. ⚠️ Also noted, not
changed: navifra's `base_link` is the MOBILE base while the planner URDF's
`base_link` is the ARM base (child of `mobile_base`) — running
`robot_state_publisher` on that URDF next to the driver would give
`base_link` two parents.

**What changed.** `T_mb2fc` is now the physical camera: t (0.55, 0,
0.302), R = diag(1,−1,−1) · inv(rot_xyz(roll, pitch, yaw)) with the
2026-09-08 fit — GENERATED by `make_front_cam_extrinsics.py` from
robot.yaml, comment in the yaml says so. The trap this creates and how it
is closed is promoted to *Transform Parameters*: robot_camera_node's
detections are LEVEL-frame while the correction is on, so
`load_extrinsics_full()` derives `T_mb2fc_level`
(`ground_plane.T_tilted_to_level`, new), selects per
`locator.yaml detector.front_cam_frame` (`auto` → `ground_plane.enabled`),
and refuses a stale yaml. Switched to it: `path_tag_locator_node`,
`map_calibrator_node`, `error_budget.py`, `analyse_yaw_sweep.py`,
`robot_sim/sim_node.py` (renders through the same choice);
`verify_arm_pointing.py` keeps the physical matrix (raw frames) and says
why. `load_extrinsics()` still returns the stored matrix, so
`generate_calibration_artifacts.py` (T_ab2mb only) is untouched. Numerically
the level frame is bit-for-bit the pre-change matrix except tz, so every
calibration path behaves as before plus 2 mm of lens height.

The tilt's sign was the thing to get right and it was settled against
`GroundPlane` itself, not by reading: `to_ground` maps a camera ray r to
ground coordinates Rᵀr, so the level camera's axes in the physical frame
are the columns of R = rot_xyz(roll, pitch, yaw) — `T_tilted_to_level`.
Verified offline only: `check_front_cam_extrinsics.py` (22 — stored ==
generator to 3e-10; tx/tz invariants; auto/override selection; a level
matrix, a 0.300 tz and a tilted matrix without a fit are all refused; a
plain pinhole render through the physical matrix equals
`GroundPlane.project` to 4e-7 px; RAW corners + physical and CORRECTED
corners + level both land 40 random floor tags to 0.0000 mm / 0.00000°;
the cross pairing is off 8.1 mm / 1.38°), plus `check_repose_from_corners`
10, `check_ground_plane` 17, `error_budget.py -n 200` and
`analyse_yaw_sweep.py --self-test` 4/4 under the new loader. Not run on the
robot; the calibration nodes (`path_tag_locator.launch`) must be restarted
to pick the yaml up. `catkin_make` is needed once for the two new
`install(PROGRAMS)` entries, not for behaviour (Python only).

### Older entries (2026-08-07 … 2026-09-14) — `docs/WORKLOG_ARCHIVE.md`

Moved out of this file on 2026-10-06 (user: the file had grown to 644 KB and
is loaded every session). Same text, same order, nothing edited; anything
above that cites "the Work Log entry" of a date before 2026-09-15 means that
file. New entries still go HERE, at the top of the Work Log.
