# -*- coding: utf-8 -*-
"""Per-tag stop columns and stop-pose nodes (2026-12-24, tag layout D-11 /
D-18 / D-20). Pure Python: no ROS, read by mobile_controller (the stop
decision) and robot_camera_node (the overlay), so the two cannot disagree.

STOP COLUMN = the image column, px from the calibrated cx, the target tag's
centre is stopped on. + = image right = AHEAD of the lens. The rule, in
order:

  1. `robot.stop_offset_by_tag` {tag_id: px} - that tag's own column, in
     BOTH directions of travel. The new tag layout lays some tags away from
     the lens position of their stop pose (so that no wheel runs over a tag
     plate) and keeps the stop pose; the column is what puts the base there.
  2. `robot.stop_offset_skip_tag_ranges` (the 500-series): the crosshair,
     offset 0, both directions.
  3. forward `center_x_stop_offset`, reverse `center_x_stop_offset_reverse`.

An empty / absent table leaves rules 2 and 3, i.e. the behaviour before
this module existed, bit for bit.

STOP-POSE NODE = a map node that is not a printed tag but a SECOND stop pose
on a printed tag: map.yaml `view_tag: <tag id>` on the node (same x / y as
the tag - it is the tag's position, not the base's). The controller gives the
node the tag's detection under the node's id, so everything that drives to,
aligns on or reports a pose from "tag N" works for it unchanged; what makes
it a different place is its own entry in the stop column table. The dock of
the new layout is one: tag 500 rests on +12 px at the zone B entry pose and
on +511 px at the dock pose 202 mm behind it. A node id must not be a
printable tag36h11 id (0 ... 586).
"""

TAG36H11_MAX_ID = 586
# front_cam fx (px) for OFFLINE tools, which have no CameraInfo: the driver's
# K[0] at 1280x720 (results/ktl_test/20261221_134905_localization/camera.yaml).
# The controller itself uses the live CameraInfo. `robot.front_cam_fx_px`
# in robot.yaml overrides it.
NOMINAL_FRONT_CAM_FX = 750.24


def _ranges(raw):
    out = []
    for rng in raw or []:
        try:
            lo, hi = int(rng[0]), int(rng[1])
        except (TypeError, ValueError, IndexError):
            continue
        out.append((min(lo, hi), max(lo, hi)))
    return out


def parse_by_tag(raw):
    """{tag_id: px} from the yaml value. Returns (table, problems): entries
    that are not `int: number` are left out and named in `problems`."""
    table, problems = {}, []
    if not raw:
        return table, problems
    if not isinstance(raw, dict):
        return table, ['stop_offset_by_tag must be a mapping {tag_id: px}, got %r' % (raw,)]
    for k, v in raw.items():
        try:
            tid, px = int(k), float(v)
        except (TypeError, ValueError):
            problems.append('bad stop_offset_by_tag entry %r: %r' % (k, v))
            continue
        if px != px or abs(px) > 640.0:
            problems.append('stop_offset_by_tag[%d] = %r px is outside the image' % (tid, v))
            continue
        table[tid] = px
    return table, problems


class StopColumns(object):
    """The stop column rule for one robot.yaml `robot:` block."""

    def __init__(self, robot_cfg):
        cfg = robot_cfg or {}
        self.forward = float(cfg.get('center_x_stop_offset', 0.0) or 0.0)
        rev = cfg.get('center_x_stop_offset_reverse', None)
        self.reverse = float(rev) if rev is not None else self.forward
        self.skip_ranges = _ranges(cfg.get(
            'stop_offset_skip_tag_ranges',
            cfg.get('center_x_stop_offset_reverse_skip_tag_ranges', [])))
        self.by_tag, self.problems = parse_by_tag(cfg.get('stop_offset_by_tag'))

    @staticmethod
    def _int(tag_id):
        try:
            return int(tag_id)
        except (TypeError, ValueError):
            return None

    def has_own(self, tag_id):
        """True when the tag has its own column (rule 1)."""
        return self._int(tag_id) in self.by_tag

    def offset_px(self, direction, tag_id):
        t = self._int(tag_id)
        if t is not None:
            if t in self.by_tag:
                return self.by_tag[t]
            if any(lo <= t <= hi for lo, hi in self.skip_ranges):
                return 0.0
        if 'backward' not in str(direction):
            return self.forward
        return self.reverse


def px_per_m(robot_yaml):
    """front_cam's px per metre on the tag-top plane, from a whole robot.yaml
    dict: fx / robot_camera.ground_plane.front_cam.height_m."""
    cfg = robot_yaml or {}
    fx = float((cfg.get('robot') or {}).get('front_cam_fx_px') or NOMINAL_FRONT_CAM_FX)
    gp = (((cfg.get('robot_camera') or {}).get('ground_plane') or {}).get('front_cam') or {})
    h = float(gp.get('height_m') or 0.302)
    return fx / h


def rest_fore_m(robot_yaml, tag_id):
    """Metres the tag rests AHEAD of the lens when the base stands on the
    tag's at-rest stop pose - the pose arm work is done from: the tag's own
    column when it has one, else the forward column (a reverse arrival is
    re-seated onto it before a command returns). 0.0 for every tag of a
    robot.yaml without `stop_offset_by_tag` and with center_x_stop_offset 0.

    For the tools that compute a stop pose without driving (stop-pose tables,
    calibration plans): base = tag - (camera_offset + rest_fore_m) * heading.
    """
    cols = StopColumns((robot_yaml or {}).get('robot'))
    return cols.offset_px('forward', tag_id) / px_per_m(robot_yaml)


def view_nodes_from_tags(tags):
    """Stop-pose nodes of a map `tags` mapping. Returns
    (node_to_tag {node: tag}, tag_to_nodes {tag: [node, ...]}, problems)."""
    node_to_tag, tag_to_nodes, problems = {}, {}, []
    for nid, info in (tags or {}).items():
        if not isinstance(info, dict) or info.get('view_tag') is None:
            continue
        try:
            node, tag = int(nid), int(info['view_tag'])
        except (TypeError, ValueError):
            problems.append('bad view_tag on map node %r: %r' % (nid, info.get('view_tag')))
            continue
        if node == tag:
            problems.append('map node %d has view_tag = itself' % node)
            continue
        if 0 <= node <= TAG36H11_MAX_ID:
            problems.append('stop-pose node %d is a printable tag36h11 id (0-%d): a real tag '
                            'with that number would be confused with it'
                            % (node, TAG36H11_MAX_ID))
        base = (tags or {}).get(tag)
        if not isinstance(base, dict):
            problems.append('stop-pose node %d views tag %d, which is not in the map' % (node, tag))
            continue
        if base.get('view_tag') is not None:
            problems.append('stop-pose node %d views %d, itself a stop-pose node' % (node, tag))
            continue
        try:
            same = (abs(float(info['x']) - float(base['x'])) < 1e-6
                    and abs(float(info['y']) - float(base['y'])) < 1e-6)
        except (KeyError, TypeError, ValueError):
            same = False
        if not same:
            problems.append('stop-pose node %d must carry the x / y of tag %d (the TAG position, '
                            'not the base position)' % (node, tag))
            continue
        node_to_tag[node] = tag
        tag_to_nodes.setdefault(tag, []).append(node)
    return node_to_tag, tag_to_nodes, problems


def load_view_nodes(map_yaml_path):
    """view_nodes_from_tags() of a map file; empty on any read error."""
    try:
        import yaml
        with open(map_yaml_path, 'r') as f:
            data = yaml.safe_load(f) or {}
    except Exception as e:          # the overlay must not die on a bad map
        return {}, {}, ['cannot read %s: %s' % (map_yaml_path, e)]
    return view_nodes_from_tags(data.get('tags') or {})


def overlay_lines(columns, tag_to_nodes, tag_id):
    """What the overlay draws for a tag in view: [(label, px, kind)], kind
    'tag' (the tag's own column) or 'node' (a stop-pose node on it). Empty
    for a tag that stops on the general FWD / REV columns."""
    out = []
    if columns.has_own(tag_id):
        out.append((str(tag_id), columns.offset_px('forward', tag_id), 'tag'))
    for node in tag_to_nodes.get(columns._int(tag_id), []):
        if columns.has_own(node):
            out.append(('%d (on %s)' % (node, tag_id), columns.offset_px('forward', node), 'node'))
    return out


def _id_ranges(ids):
    """[501, 502, 503, 504, 506] -> '501-504, 506'."""
    ids = sorted(set(int(i) for i in ids))
    out, i = [], 0
    while i < len(ids):
        j = i
        while j + 1 < len(ids) and ids[j + 1] == ids[j] + 1:
            j += 1
        out.append(str(ids[i]) if j == i else
                   ('%d, %d' % (ids[i], ids[j]) if j == i + 1 else '%d-%d' % (ids[i], ids[j])))
        i = j + 1
    return ', '.join(out)


def guide_lines(columns, node_to_tag=None):
    """The ALWAYS-VISIBLE guides of the overlay (2026-12-29, user: guide
    lines like the REV line, to lay a tag against): one entry per distinct
    column of `stop_offset_by_tag`, [(label, px, kind)] sorted by px, kind
    'tag' or 'node'. Tags sharing a column share a guide ('501-504, 506');
    a stop-pose node gets its own ('590 dock (on 500)'). Empty for an empty
    table."""
    node_to_tag = node_to_tag or {}
    tags, nodes = {}, {}
    for tid, px in columns.by_tag.items():
        (nodes if tid in node_to_tag else tags).setdefault(round(float(px), 1), []).append(tid)
    out = [(_id_ranges(ids), px, 'tag') for px, ids in tags.items()]
    for px, ids in nodes.items():
        for nid in sorted(ids):
            out.append(('%d dock (on %d)' % (nid, node_to_tag[nid]), px, 'node'))
    return sorted(out, key=lambda e: (e[1], e[2]))
