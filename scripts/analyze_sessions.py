#!/usr/bin/env python3
"""Summarise recorded evaluation sessions into ARTIFACTS/RESULTS.md.

Inputs (produced by scripts/run_all_sessions.sh):
  perception_bag/              /yolo/detections, /lidar_geometry, /odom
  track1_oracle_bag/           /tcri/segment_report, /nav/speed_override, ...
  track2_yolo_bag/             same, with real YOLO instead of the oracle

Every number in the report is computed from those files; the script writes no
conclusions of its own. It also runs sanity checks and lists failures at the
top, because a pipeline fault (a node that never started, a field that was
never published) otherwise looks just like a real result.

Needs: pip install rosbags numpy
"""

import argparse
import json
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
DEFAULT_SCENARIO = (REPO / 'src/pipeline_rover_description/scenarios/'
                    'scenario_baseline_ground_truth.json')
MSG_DIR = REPO / 'src/pipeline_msgs/msg'

# Must match LidarGeometryNode.NOMINAL_DIAMETER.
NOMINAL_DIAMETER_M = 0.300

# vision_msgs is not in rosbags' built-in Jazzy store. These are the
# vision_msgs 4.x definitions, used only if the bag does not carry its own.
VISION_MSGS = {
    'Point2D': 'float64 x\nfloat64 y\n',
    'Pose2D': 'vision_msgs/Point2D position\nfloat64 theta\n',
    'BoundingBox2D': 'vision_msgs/Pose2D center\nfloat64 size_x\nfloat64 size_y\n',
    'ObjectHypothesis': 'string class_id\nfloat64 score\n',
    'ObjectHypothesisWithPose': ('vision_msgs/ObjectHypothesis hypothesis\n'
                                 'geometry_msgs/PoseWithCovariance pose\n'),
    'Detection2D': ('std_msgs/Header header\nvision_msgs/ObjectHypothesisWithPose[] results\n'
                    'vision_msgs/BoundingBox2D bbox\nstring id\n'),
    'Detection2DArray': 'std_msgs/Header header\nvision_msgs/Detection2D[] detections\n',
}


# ── bag reading ────────────────────────────────────────────────────────────

def make_typestore():
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore
    store = get_typestore(Stores.ROS2_JAZZY)
    types = {}
    for path in sorted(MSG_DIR.glob('*.msg')):
        types.update(get_types_from_msg(path.read_text(), f'pipeline_msgs/msg/{path.stem}'))
    if 'vision_msgs/msg/Detection2DArray' not in store.fielddefs:
        for name, text in VISION_MSGS.items():
            types.update(get_types_from_msg(text, f'vision_msgs/msg/{name}'))
    store.register(types)
    return store


def read_topics(bag_path, topics, store):
    """Returns {topic: [(t_ns, msg), ...]} for the requested topics."""
    from rosbags.highlevel import AnyReader
    out = {topic: [] for topic in topics}
    with AnyReader([Path(bag_path)], default_typestore=store) as reader:
        connections = [c for c in reader.connections if c.topic in topics]
        for connection, t_ns, raw in reader.messages(connections=connections):
            out[connection.topic].append((t_ns, reader.deserialize(raw, connection.msgtype)))
    return out


def x_lookup(odom):
    """Rover x at any bag time, linearly interpolated from /odom."""
    if not odom:
        return lambda t_ns: float('nan')
    times = np.array([t for t, _ in odom], dtype=np.float64)
    xs = np.array([m.pose.pose.position.x for _, m in odom], dtype=np.float64)
    return lambda t_ns: float(np.interp(t_ns, times, xs))


# ── ground truth ───────────────────────────────────────────────────────────

def load_zones(scenario_path):
    """Zones from the scenario's ground-truth JSON, with expected LiDAR values."""
    zones = []
    for defect in json.loads(Path(scenario_path).read_text())['defects']:
        params = json.loads(defect.get('size_params_json') or '{}')
        radius = NOMINAL_DIAMETER_M / 2
        ovality = 0.0
        if 'a_m' in params and 'b_m' in params:
            a, b = params['a_m'], params['b_m']
            radius = (a + b) / 2
            # Same definition as the LiDAR node: (major - minor) / nominal diameter.
            ovality = (2 * a - 2 * b) / NOMINAL_DIAMETER_M * 100
        zones.append({
            'name': defect['defect_type'],
            'x0': float(defect['x_start']),
            'x1': float(defect['x_end']),
            'severity': float(defect['severity']),
            'radius_m': radius,
            'ovality_pct': ovality,
        })
    return zones


def zone_at(zones, x):
    for zone in zones:
        if zone['x0'] <= x < zone['x1']:
            return zone
    return None


# ── report helpers ─────────────────────────────────────────────────────────

def table(header, rows):
    lines = ['| ' + ' | '.join(header) + ' |', '|' + ' --- |' * len(header)]
    lines += ['| ' + ' | '.join(str(cell) for cell in row) + ' |' for row in rows]
    return '\n'.join(lines) + '\n'


def mean(values):
    return float(np.mean(values)) if values else float('nan')


# ── perception session ─────────────────────────────────────────────────────

def analyse_perception(bag, zones, store, checks, thresholds=(0.25, 0.5)):
    data = read_topics(bag, ['/odom', '/yolo/detections', '/lidar_geometry'], store)
    x_at = x_lookup(data['/odom'])
    md = '## Perception run (no decision engine, constant speed)\n\n'

    if not data['/odom']:
        checks.append(f'{bag.name}: no /odom messages')
    elif max(m.pose.pose.position.x for _, m in data['/odom']) < zones[-1]['x0']:
        checks.append(f'{bag.name}: rover never reached the last zone')

    # YOLO
    frames = Counter()
    hit_frames = {th: Counter() for th in thresholds}
    class_counts = defaultdict(Counter)
    scores_by_class = defaultdict(list)
    for t_ns, msg in data['/yolo/detections']:
        zone = zone_at(zones, x_at(t_ns))
        if zone is None:
            continue
        frames[zone['name']] += 1
        scores = []
        for detection in msg.detections:
            for result in detection.results:
                name, score = result.hypothesis.class_id, result.hypothesis.score
                scores.append(score)
                scores_by_class[name].append(score)
                if score >= thresholds[0]:
                    class_counts[zone['name']][name] += 1
        for th in thresholds:
            if any(s >= th for s in scores):
                hit_frames[th][zone['name']] += 1

    if not data['/yolo/detections']:
        checks.append(f'{bag.name}: no /yolo/detections messages recorded')
    md += '### YOLO: frames with at least one detection\n\n'
    md += table(
        ['Zone', 'Frames run'] + [f'Frames ≥{th}' for th in thresholds],
        [[z['name'], frames[z['name']]] + [hit_frames[th][z['name']] for th in thresholds]
         for z in zones])
    classes = sorted(scores_by_class)
    if classes:
        md += f'\n### YOLO: detections ≥{thresholds[0]} by class and zone\n\n'
        md += table(['Zone'] + classes,
                    [[z['name']] + [class_counts[z['name']][c] for c in classes] for z in zones])
        md += '\n### YOLO: confidence by class (all detections)\n\n'
        md += table(['Class', 'N', 'Mean', 'Median', 'Max'],
                    [[c, len(s), f'{np.mean(s):.3f}', f'{np.median(s):.3f}', f'{np.max(s):.3f}']
                     for c, s in ((c, scores_by_class[c]) for c in classes)])
    md += ('\nInference time is logged by yolo_inference every 100 frames; '
           'see the session log.\n\n')

    # LiDAR
    per_zone = defaultdict(lambda: defaultdict(list))
    missing_fields = 0
    for t_ns, msg in data['/lidar_geometry']:
        geometry = json.loads(msg.data)
        zone = zone_at(zones, x_at(t_ns))
        if zone is None:
            continue
        if 'rms_error_m' not in geometry or 'inlier_ratio' not in geometry:
            missing_fields += 1
        row = per_zone[zone['name']]
        row['radius'].append(geometry['radius_m'])
        row['ovality'].append(geometry['ovality_pct'])
        row['rms'].append(geometry.get('rms_error_m', float('nan')))
        row['inlier'].append(geometry.get('inlier_ratio', float('nan')))
        row['cls'].append(geometry.get('classification', '?'))

    if not data['/lidar_geometry']:
        checks.append(f'{bag.name}: no /lidar_geometry messages recorded')
    if missing_fields:
        checks.append(f'{bag.name}: {missing_fields} /lidar_geometry messages lack '
                      'rms_error_m/inlier_ratio (old build?)')
    rows = []
    for z in zones:
        row = per_zone[z['name']]
        if not row['radius']:
            rows.append([z['name'], 0] + ['-'] * 7)
            continue
        radius_mae = mean([abs(r - z['radius_m']) for r in row['radius']]) * 1000
        top_cls, top_n = Counter(row['cls']).most_common(1)[0]
        rows.append([
            z['name'], len(row['radius']),
            f"{z['radius_m'] * 1000:.1f}", f"{mean(row['radius']) * 1000:.1f}", f'{radius_mae:.2f}',
            f"{z['ovality_pct']:.1f}", f"{mean(row['ovality']):.1f}",
            f"{mean(row['rms']) * 1000:.2f} / {mean(row['inlier']) * 100:.0f}%",
            f'{top_cls} ({100 * top_n / len(row["cls"]):.0f}%)',
        ])
    md += '### LiDAR geometry per zone\n\n'
    md += ('Expected radius/ovality are computed from the scenario file. Ovality uses '
           'the node\'s definition, (major − minor axis) / nominal diameter. Local '
           'defects (dent, protrusion) and the bend are not captured by a single '
           'radius/ovality number.\n\n')
    md += table(['Zone', 'Scans', 'Exp. r (mm)', 'Meas. r (mm)', '|err| (mm)',
                 'Exp. ovality %', 'Meas. ovality %', 'Fit RMS (mm) / inliers',
                 'Most common class'], rows)
    return md


# ── decision sessions ──────────────────────────────────────────────────────

def expected_ok(action, zone):
    """Our scoring rule: defect-free zones should CONTINUE, defect zones should not."""
    if zone is None:
        return None
    return (action == 'CONTINUE') if zone['severity'] == 0 else (action != 'CONTINUE')


def summarise_reports(reports, zones):
    """Table + score from CaT-DISeR TCRISegmentReport messages (last one per segment)."""
    by_segment = {r.segment_id: r for r in reports}
    rows, actions, ok, scored = [], {}, 0, 0
    for seg_id in sorted(by_segment):
        r = by_segment[seg_id]
        zone = zone_at(zones, (r.segment_start_x + r.segment_end_x) / 2)
        actions[seg_id] = r.optimal_action
        verdict = expected_ok(r.optimal_action, zone)
        if verdict is not None:
            scored += 1
            ok += int(verdict)
        rows.append([
            seg_id, f'{r.segment_start_x:.1f}–{r.segment_end_x:.1f}',
            zone['name'] if zone else '-', r.optimal_action, r.escalation_level,
            f'{r.failure_probability:.2f}', f'{r.trust_mean:.2f}', r.causal_label,
            '-' if verdict is None else ('✓' if verdict else '✗'),
        ])
    md = table(['Seg', 'x (m)', 'Zone', 'Action', 'Escalation', 'P(fail)', 'Trust',
                'Cause', 'OK'], rows)
    md += (f'\n{ok}/{scored} segments match the scoring rule: CONTINUE in a '
           'defect-free zone, any other action in a defect zone.\n')
    return md, actions


def analyse_track(name, bag, zones, store, checks):
    md = f'## {name}\n\n'
    if not bag.exists():
        checks.append(f'{bag.name} not found')
        return md, {}
    data = read_topics(
        bag, ['/nav/speed_override', '/vision_evidence', '/tcri/segment_report'], store)
    overrides = Counter(round(float(m.data), 2) for _, m in data['/nav/speed_override'])
    reports = [m for _, m in data['/tcri/segment_report']]
    if not overrides:
        checks.append(f'{bag.name}: no /nav/speed_override messages. '
                      'The decision node probably did not run.')
    if not data['/vision_evidence']:
        checks.append(f'{bag.name}: no /vision_evidence messages')
    if not reports:
        checks.append(f'{bag.name}: no /tcri/segment_report messages')
    md += (f'Speed commands sent to the rover: '
           f'{dict(sorted(overrides.items())) or "none"}; '
           f'vision evidence messages: {len(data["/vision_evidence"])}.\n\n')
    if not reports:
        return md, {}
    table_md, actions = summarise_reports(reports, zones)
    return md + table_md + '\n', actions


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--artifacts', type=Path,
                        default=Path('~/pipeline_ws/ARTIFACTS').expanduser())
    parser.add_argument('--scenario', type=Path, default=DEFAULT_SCENARIO)
    args = parser.parse_args()

    store = make_typestore()
    zones = load_zones(args.scenario)
    checks = []
    sections = []

    perception = args.artifacts / 'perception_bag'
    if perception.exists():
        sections.append(analyse_perception(perception, zones, store, checks))
    else:
        checks.append('perception_bag not found')

    track_actions = {}
    for key, title in [('track1_oracle', 'Track 1: oracle vision evidence'),
                       ('track2_yolo', 'Track 2: YOLO vision evidence')]:
        md, actions = analyse_track(title, args.artifacts / f'{key}_bag', zones, store, checks)
        sections.append(md)
        track_actions[key] = actions

    t1, t2 = track_actions['track1_oracle'], track_actions['track2_yolo']
    common = sorted(set(t1) & set(t2))
    if common:
        same = sum(t1[s] == t2[s] for s in common)
        sections.append(f'## Track 1 vs Track 2\n\nCaT-DISeR chose the same action on '
                        f'{same}/{len(common)} segments.\n')

    header = '# TRUSTLINE evaluation results\n\n'
    header += f'Scenario: `{args.scenario.name}`. Generated by `scripts/analyze_sessions.py`.\n\n'
    header += '## Sanity checks\n\n'
    header += ('\n'.join(f'- ⚠ {c}' for c in checks) if checks else 'All checks passed.') + '\n\n'
    report = header + '\n'.join(sections)

    out = args.artifacts / 'RESULTS.md'
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(report)
    print(report)
    print(f'Wrote {out}')


if __name__ == '__main__':
    main()
