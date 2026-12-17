#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Single source of truth for on-disk locations inside the apriltag_nav package.

Why this exists
---------------
Paths used to be recomputed from `__file__` in a dozen modules, each assuming
"this file lives in <pkg>/scripts/" and walking up one level. That assumption
broke the moment library modules moved into a proper Python package (they now
sit two levels deeper), and it silently resolves to the WRONG directory rather
than failing — `<pkg>/src/config` instead of `<pkg>/config`. Resolve once, here.

Resolution order:
  1. rospkg — the ROS-correct answer, works in devel and install spaces
  2. __file__ walk-up via realpath — fallback for plain `python3 foo.py` runs
     outside a sourced workspace (tests, offline tools). realpath matters
     because catkin symlinks the package into the devel space.
"""

import os

_THIS_DIR = os.path.dirname(os.path.realpath(__file__))
# <pkg>/src/apriltag_nav/paths.py  ->  up two  ->  <pkg>
_FALLBACK_PKG_DIR = os.path.abspath(os.path.join(_THIS_DIR, os.pardir, os.pardir))


def _resolve_pkg_dir():
    try:
        import rospkg
        return rospkg.RosPack().get_path('apriltag_nav')
    except Exception:
        return _FALLBACK_PKG_DIR


PKG_DIR = _resolve_pkg_dir()

CONFIG_DIR = os.path.join(PKG_DIR, 'config')
CONFIG_PATH = os.path.join(CONFIG_DIR, 'robot.yaml')
MAP_PATH = os.path.join(CONFIG_DIR, 'map.yaml')

TASK_DIR = os.path.join(PKG_DIR, 'task', 'csv')
MODEL_DIR = os.path.join(PKG_DIR, 'model')
EXPORTED_MODEL_DIR = os.path.join(MODEL_DIR, 'exported')
# Every earlier scan model (ra_standard / ra_new, resnet3D_multi, the 2025
# resnet3D / resnet3D_gray), moved here 2026-11-13; nothing loads them by default.
OLD_MODEL_DIR = os.path.join(EXPORTED_MODEL_DIR, 'old_models')

# The graph the scan pipeline runs, and inference_node's primary slot — the same
# file on purpose, so an on-demand Ra from the UI is comparable with the numbers
# in the scan CSVs rather than being a second opinion nobody can reconcile.
#
# ra_standard since 2026-11-11 (the UPR_Ra_inference package of 2026-11-10):
# standard (ISO) Ra of UPR-die finishing / roughing surfaces, a 2D ResNet-18
# over 9 patches, scored on a 900 px window that FOLLOWS the standoff laser
# spot (spot filled in) — its sidecar ra_standard.json says
# `"preprocess": "spot_tile"`, see ra_predictor.py. Before it: resnet3D_multi
# (2026-10-27, fixed window left of the spot; its sidecar and LFS pointer are
# now in model/exported/old_models), and the 2025 resnet3D.onnx before that.
#
# ra_split since 2026-11-13 (UPR_Ra_inference v3, the package's recommended
# model): ra_split.json is a SPLIT manifest, not a graph — model A's stage
# head picks ra_finishing.onnx or ra_roughing.onnx per frame (ra_predictor.py,
# "SPLIT SLOTS"). Same spot-tile input as ra_standard. The single-graph v3
# models are RA_A_MODEL_PATH / RA_B_MODEL_PATH (B also knows the 2026-10
# surfaces); ra_standard.onnx is RA_STANDARD_V1_MODEL_PATH (old_models/).
MODEL_PATH = os.path.join(EXPORTED_MODEL_DIR, 'ra_split.json')
RA_A_MODEL_PATH = os.path.join(EXPORTED_MODEL_DIR, 'ra_A.onnx')
RA_B_MODEL_PATH = os.path.join(EXPORTED_MODEL_DIR, 'ra_B.onnx')
RA_STANDARD_V1_MODEL_PATH = os.path.join(OLD_MODEL_DIR, 'ra_standard.onnx')

# The GEOMETRY models (UPR_Ra_inference_v3_geo, 2026-11-13): the same recipe
# and spot-tile input, trained on the 2026-11-11/12 FLAT tiles only (418:
# finishing + roughing) and on the CURVED tiles only (573). The package calls
# them ra_flat.onnx / ra_curved.onnx; renamed `_only` here so the name says
# what they were trained on. The geometry is NOT judged from the image — the
# caller picks the model, and the wrong one reads nonsense. Loaded only when
# the operator chooses them (/arm/ra_model flat | curved, ra_model_choice.py);
# the default stays MODEL_PATH — the package itself recommends the split model
# as the default.
RA_FLAT_ONLY_MODEL_PATH = os.path.join(EXPORTED_MODEL_DIR, 'ra_flat_only.onnx')
RA_CURVED_ONLY_MODEL_PATH = os.path.join(EXPORTED_MODEL_DIR, 'ra_curved_only.onnx')

# The package's second model, the "new Ra" (legacy New Sum(Ra), deep valleys
# limited) of the SAME frame — a second quantity, not a cross-check of the
# first. Kept on disk and in the offline check, but NOT loaded anywhere.
RA_NEW_MODEL_PATH = os.path.join(OLD_MODEL_DIR, 'ra_new.onnx')

# inference_node's secondary slot. '' since 2026-11-12 (user: the UI shows
# only Ra, not the new Ra, and the inference time is Ra's alone), so the node
# runs ra_standard only. RA_NEW_MODEL_PATH here (or the node's
# ~model_secondary) brings the second slot back.
RA_MODEL_SECONDARY = ''

# model/exported/*.onnx is routed to Git LFS by .gitattributes: commit a model
# only from a machine with git-lfs installed (`git lfs install`), and a clone
# without it gets ~130-byte pointers, which RaPredictor refuses to load.

# The Fairino SDK is a sibling package in the catkin source space, not part of
# apriltag_nav, so it is resolved relative to the source space rather than the
# package. Kept here so there is exactly one place to fix if it ever moves.
SRC_SPACE = os.path.dirname(PKG_DIR)
FAIRINO_SDK_PATH = os.path.join(
    SRC_SPACE, 'fairino_sdk', 'fairino-python-sdk', 'Linux')


# ---------------------------------------------------------------------------
# Run output lives INSIDE the workspace (user rule, 2026-09-14): results and
# records under <ws>/results and <ws>/log, never ~/.ros or /tmp or $HOME.
#
# The workspace root is the parent of the catkin source space (PKG_DIR is
# <ws>/src/apriltag_nav in a devel-space build). `MM_WS` overrides it and is
# also what the yaml configs use (`${MM_WS}/log/...`), so it is exported into
# this process's environment here when the shell did not set it — the catkin
# env hook (env-hooks/50.apriltag_nav.sh.in) sets it, plus ROS_LOG_DIR, for
# a sourced shell; an unsourced `python3 tool.py` still gets the same answer.
# ---------------------------------------------------------------------------
WS_DIR = os.path.abspath(os.environ.get('MM_WS') or os.path.dirname(SRC_SPACE))
os.environ.setdefault('MM_WS', WS_DIR)

LOG_DIR = os.path.join(WS_DIR, 'log')
RESULTS_DIR = os.path.join(WS_DIR, 'results')

# mobile_controller: one yaml per TASK / GOTO command, <day>/<ts>_<cmd>.yaml
NAV_LOG_DIR = os.path.join(LOG_DIR, 'apriltag_nav', 'nav_log')
# path_tag_locator's calibrate/ locate/ handeye_calib/ map_world_*.yaml root
# (that package derives the same path itself; both must agree).
PTL_LOG_DIR = os.path.join(LOG_DIR, 'path_tag_locator')
# roslaunch / node logs (ROS_LOG_DIR, set by the env hook): <run_id>/*.log
ROS_LOG_DIR = os.path.join(LOG_DIR, 'ros')
# task_manager: <task>_ra_map_<ts>.csv (versioned — the deliverable).
# Under log/, not results/, since 2026-09-15 (user request) — same file,
# same content, just alongside the other per-run RECORDS (nav_log,
# path_tag_locator) rather than in results/ next to the large, unversioned
# scan_images bulk. `results/README.md` and CLAUDE.md's "Where run output
# lives" table both name this path; keep them in step with any change here.
RA_MAP_DIR = os.path.join(LOG_DIR, 'apriltag_nav', 'ra_maps')
# arm_node save_images: <ra_map stem>/point_<id>_sample_<n>_ra_<x>.png —
# unaffected: the bulk frames stay in results/ (unversioned, large).
SCAN_IMAGE_DIR = os.path.join(RESULTS_DIR, 'scan_images')
# arm_node collect mode (2026-10-06): <run>/<run>_ra_measured.csv (method A)
# and <run>/<run>_mark_template.csv (method B) — the hand-measured Ra per
# scanned point, keyed like the Ra map and the frames (run stem, group_id,
# point_id, run index). INSIDE the run's own frame folder under results/
# since 2026-10-06 (evening; user: "손으로 잰 Ra 도 log/ 밑에 말고 results/
# 에") — it was log/apriltag_nav/ra_measured/<run>_ra_measured.csv for the
# first run of that day (moved). The root is the frame root; .gitignore
# excludes only the png / jpg under it, so the CSVs stay versioned.
RA_MEASURED_DIR = SCAN_IMAGE_DIR


def ra_measured_path(run_stem, suffix='_ra_measured.csv', root=None):
    """<root>/<run_stem>/<run_stem><suffix> — the measured CSV (or the
    mark template) of a run, next to that run's frames."""
    return os.path.join(root or RA_MEASURED_DIR, run_stem, run_stem + suffix)
# KTL test records (docs/ktl_mobilerobot_test, 2026-12-10): one folder per
# repeatability / localization session, and speed/ for the top-speed runs
# (mobile_node writes the time series there, the UI script the summary).
KTL_TEST_DIR = os.path.join(LOG_DIR, 'apriltag_nav', 'ktl_test')
KTL_SPEED_DIR = os.path.join(KTL_TEST_DIR, 'speed')
# Plate manual calibration (apriltag_nav.plate_calib, 2026-12): one folder per
# session, tag<id>_raw.csv + tag<id>.yaml per tag (versioned records).
PLATE_CALIB_DIR = os.path.join(LOG_DIR, 'apriltag_nav', 'plate_calib')


def plate_calib_applied_path(plate):
    """The APPLIED per-tag arm base poses of one plate (config, versioned)."""
    return os.path.join(CONFIG_DIR, 'plate_calib_plate%d.yaml' % int(plate))


def plate_calib_planner_csv_path(plate):
    """The table handed to the path planner, generated from the applied file."""
    # name as in the document sent to the planner side (2026-12-17): plate1_calib_arm_base_poses.csv
    return os.path.join(WS_DIR, 'docs', 'plate%d_calib_arm_base_poses.csv' % int(plate))


# tools/merge_ra_dataset.py: one row per frame joining the three above.
RA_DATASET_DIR = os.path.join(RESULTS_DIR, 'ra_dataset')


def expand_path(path):
    """`~` and `${VAR}` expansion with MM_WS guaranteed to resolve."""
    return os.path.expandvars(os.path.expanduser(str(path)))


def add_fairino_sdk_to_path():
    """Put the Fairino SDK on sys.path. Idempotent; returns True if present."""
    import sys
    if not os.path.isdir(FAIRINO_SDK_PATH):
        return False
    if FAIRINO_SDK_PATH not in sys.path:
        sys.path.append(FAIRINO_SDK_PATH)
    return True


def load_config(path=None):
    """Load robot.yaml (or another yaml). Returns {} when unreadable."""
    import yaml
    try:
        with open(path or CONFIG_PATH, 'r') as f:
            return yaml.safe_load(f) or {}
    except Exception:
        return {}


def load_yaml_block(block_name, path=None):
    """Load one top-level block from robot.yaml; {} if absent."""
    return (load_config(path).get(block_name) or {})
