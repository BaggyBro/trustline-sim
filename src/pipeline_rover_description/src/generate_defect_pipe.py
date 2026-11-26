#!/usr/bin/env python3
"""
generate_defect_pipe.py
=======================
Generate a 5 m inspection pipe STL with controlled defect zones.

Pipe geometry:
  axis     = +X world
  centre   = (x, 0, 0.15) for all x  [pipe floor at z = 0]
  inner r  = 0.15 m nominal
  outer r  = 0.16 m (10 mm wall)

Defect zones (smooth 200 mm blend at every boundary):
  0.0 – 1.0 m  Zone 0: Normal circle r = 0.150 m
  1.0 – 2.0 m  Zone 1: Oval  a=0.180 (Y), b=0.150 (Z) – floor unchanged
  2.0 – 3.0 m  Zone 2: Inward dent at top  40 mm deep, ±60° arc
  3.0 – 4.0 m  Zone 3: Sinusoidal lateral bend ±25 mm in Y
  4.0 – 5.0 m  Zone 4: Protrusion on +Y side  35 mm deep, ±30° arc

All deformations are passable by the rover (min clearance > 30 mm).
"""

import math
import os
import argparse
import json
import struct
import numpy as np
import yaml

N_SEG    = 72     # circumferential segments (5° resolution)
N_X      = 500    # axial samples (10 mm resolution)
INNER_R  = 0.150
OUTER_R  = 0.160
# The SDF applies the world-frame centre offset with <pose> ... 0.15 ...</pose>.
# Keep generated mesh coordinates centred at z=0 to avoid applying that offset twice.
PIPE_CZ  = 0.0
def smooth_step(x, edge0, edge1):
    t = max(0.0, min(1.0, (x - edge0) / (edge1 - edge0)))
    return t * t * (3.0 - 2.0 * t)


def plateau(x, x0, x1, x2, x3):
    return smooth_step(x, x0, x1) * (1.0 - smooth_step(x, x2, x3))


def load_scenario(path):
    with open(path, encoding='utf-8') as scenario_file:
        scenario = yaml.safe_load(scenario_file)
    if not isinstance(scenario, dict) or not isinstance(scenario.get('zones'), list):
        raise ValueError('Scenario must contain a zones list')
    required = {'defect_type', 'x_start', 'x_end', 'severity', 'size_params', 'orientation_deg'}
    for index, zone in enumerate(scenario['zones']):
        if not isinstance(zone, dict) or not required.issubset(zone):
            raise ValueError(f'Zone {index} is missing one or more required fields')
        if zone['x_end'] <= zone['x_start']:
            raise ValueError(f'Zone {index} must have x_end greater than x_start')
    return scenario


def zone_for_x(x, zones):
    for zone in zones:
        if x <= zone['x_end']:
            return zone
    raise ValueError(f'x={x} is outside the configured scenario')


def inner_point(x, t, scenario):
    """
    Return (y, z_local) on inner surface at axial x and parametric angle t.
    t=0 → +Y side, t=π/2 → top (+Z), t=3π/2 → floor (-Z).
    z_world = z_local + PIPE_CZ.
    """
    zone = zone_for_x(x, scenario['zones'])
    defect_type = zone['defect_type'].lower()
    params = zone['size_params']
    x0 = float(zone['x_start'])
    x1 = float(zone['x_end'])
    blend_length = float(params.get('blend_length', 0.2))

    if defect_type == 'normal':
        return INNER_R * math.cos(t), INNER_R * math.sin(t)

    if defect_type == 'oval':
        blend = plateau(x, x0, x0 + blend_length, x1 - blend_length, x1)
        a_ov = float(params['a_m'])
        b_ov = float(params['b_m'])
        y = (1.0 - blend) * INNER_R * math.cos(t) + blend * a_ov * math.cos(t)
        z = (1.0 - blend) * INNER_R * math.sin(t) + blend * b_ov * math.sin(t)
        return y, z

    if defect_type == 'dent':
        blend = plateau(x, x0, x0 + blend_length, x1 - blend_length, x1)
        dent_depth = float(params['depth_m'])
        dent_half = math.radians(float(params['half_angle_deg']))
        dent_ctr = math.radians(float(params.get('center_angle_deg', 90.0)))
        dt = abs(t - dent_ctr)
        if dt > math.pi:
            dt = 2.0 * math.pi - dt
        factor = max(0.0, 1.0 - (dt / dent_half) ** 2)
        r = INNER_R - dent_depth * factor * blend
        return r * math.cos(t), r * math.sin(t)

    if defect_type == 'bend':
        x_norm = (x - x0) / (x1 - x0)
        y_shift = float(params['amplitude_m']) * math.sin(math.pi * x_norm)
        return INNER_R * math.cos(t) + y_shift, INNER_R * math.sin(t)

    if defect_type == 'protrusion':
        blend = plateau(x, x0, x0 + blend_length, x1 - blend_length, x1)
        prot_depth = float(params['depth_m'])
        prot_half = math.radians(float(params['half_angle_deg']))
        prot_ctr = math.radians(float(params.get('center_angle_deg', 0.0)))
        dt = abs(t - prot_ctr)
        if dt > math.pi:
            dt = 2.0 * math.pi - dt
        factor = max(0.0, 1.0 - (dt / prot_half) ** 2)
        r = INNER_R - prot_depth * factor * blend
        return r * math.cos(t), r * math.sin(t)

    raise ValueError(f'Unsupported defect_type: {zone["defect_type"]}')


def make_ring(x, inner, scenario):
    ring = np.empty((N_SEG, 3))
    for i in range(N_SEG):
        t = 2.0 * math.pi * i / N_SEG
        if inner:
            y, zl = inner_point(x, t, scenario)
            ring[i] = [x, y, zl + PIPE_CZ]
        else:
            ring[i] = [x, OUTER_R * math.cos(t), OUTER_R * math.sin(t) + PIPE_CZ]
    return ring


def normal_of(a, b, c):
    n = np.cross(b - a, c - a)
    L = np.linalg.norm(n)
    return n / L if L > 1e-12 else np.zeros(3)


def tessellate(rings, tris, norms, inward):
    n = rings[0].shape[0]
    for i in range(len(rings) - 1):
        r0, r1 = rings[i], rings[i + 1]
        for j in range(n):
            j1 = (j + 1) % n
            v = r0[j], r0[j1], r1[j], r1[j1]
            pairs = [(v[0], v[2], v[1]), (v[1], v[2], v[3])] if inward \
               else [(v[0], v[1], v[2]), (v[1], v[3], v[2])]
            for a, b, c in pairs:
                nn = normal_of(np.array(a), np.array(b), np.array(c))
                if np.linalg.norm(nn) > 0.5:
                    tris.append((a, b, c))
                    norms.append(nn)


def add_cap(inner, outer, tris, norms, at_start):
    n = len(inner)
    for i in range(n):
        i1 = (i + 1) % n
        vi0, vi1 = inner[i], inner[i1]
        vo0, vo1 = outer[i], outer[i1]
        pairs = [(vi0, vi1, vo0), (vi1, vo1, vo0)] if at_start \
           else [(vi0, vo0, vi1), (vi1, vo0, vo1)]
        for a, b, c in pairs:
            nn = normal_of(np.array(a), np.array(b), np.array(c))
            if np.linalg.norm(nn) > 0.5:
                tris.append((a, b, c))
                norms.append(nn)


def write_stl(tris, norms, path):
    with open(path, 'wb') as f:
        f.write(b'\x00' * 80)
        f.write(struct.pack('<I', len(tris)))
        for tri, n in zip(tris, norms):
            f.write(struct.pack('<fff', *n))
            for v in tri:
                f.write(struct.pack('<fff', float(v[0]), float(v[1]), float(v[2])))
            f.write(b'\x00\x00')


def write_ground_truth(scenario, scenario_path, output_path):
    ground_truth = []
    for zone in scenario['zones']:
        ground_truth.append({
            'defect_type': zone['defect_type'],
            'x_start': float(zone['x_start']),
            'x_end': float(zone['x_end']),
            'severity': float(zone['severity']),
            'size_params_json': json.dumps(zone['size_params'], sort_keys=True),
            'orientation_deg': float(zone['orientation_deg']),
        })
    payload = {
        'scenario': os.path.basename(scenario_path),
        'defects': ground_truth,
    }
    with open(output_path, 'w', encoding='utf-8') as ground_truth_file:
        json.dump(payload, ground_truth_file, indent=2)
        ground_truth_file.write('\n')
    print(f'  Writing ground truth -> {output_path}')


def main():
    parser = argparse.ArgumentParser(description='Generate a parameterized defect pipe.')
    parser.add_argument(
        '--scenario',
        default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scenarios', 'scenario_baseline.yaml'),
    )
    parser.add_argument('--ground-truth-output')
    args = parser.parse_args()
    scenario_path = os.path.abspath(args.scenario)
    scenario = load_scenario(scenario_path)
    pipe_len = float(scenario.get('pipe_length_m', max(zone['x_end'] for zone in scenario['zones'])))
    ground_truth_path = args.ground_truth_output or os.path.join(
        os.path.dirname(scenario_path),
        f'{os.path.splitext(os.path.basename(scenario_path))[0]}_ground_truth.json',
    )

    print(f"Generating defect pipe: {N_SEG} segments x {N_X} slices ...")
    x_vals = np.linspace(0.0, pipe_len, N_X + 1)

    print("  Inner rings ...")
    irings = [make_ring(x, inner=True, scenario=scenario) for x in x_vals]
    print("  Outer rings ...")
    orings = [make_ring(x, inner=False, scenario=scenario) for x in x_vals]

    tris, norms = [], []
    print("  Tessellating ...")
    tessellate(irings, tris, norms, inward=True)
    tessellate(orings, tris, norms, inward=False)
    add_cap(irings[0],  orings[0],  tris, norms, at_start=True)
    add_cap(irings[-1], orings[-1], tris, norms, at_start=False)

    out_dir  = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'meshes')
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.normpath(os.path.join(out_dir, 'pipeline_defect_pipe.stl'))
    print(f"  Writing {len(tris):,} triangles -> {out_path}")
    write_stl(tris, norms, out_path)

    print("  Writing colored visual zone meshes ...")
    for zone in scenario['zones']:
        x0 = float(zone['x_start'])
        x1 = float(zone['x_end'])
        name = zone['defect_type'].lower()
        zone_x = np.linspace(x0, x1, 101)
        zone_inner = [make_ring(x, inner=True, scenario=scenario) for x in zone_x]
        zone_outer = [make_ring(x, inner=False, scenario=scenario) for x in zone_x]
        zone_tris, zone_norms = [], []
        tessellate(zone_inner, zone_tris, zone_norms, inward=True)
        tessellate(zone_outer, zone_tris, zone_norms, inward=False)
        add_cap(zone_inner[0], zone_outer[0], zone_tris, zone_norms, at_start=True)
        add_cap(zone_inner[-1], zone_outer[-1], zone_tris, zone_norms, at_start=False)
        zone_path = os.path.join(out_dir, f'pipeline_defect_{name}.stl')
        write_stl(zone_tris, zone_norms, zone_path)
        print(f"    {name:11s}: {len(zone_tris):,} triangles -> {zone_path}")

    print("\nDefect zone verification:")
    for zone in scenario['zones']:
        x_chk = (float(zone['x_start']) + float(zone['x_end'])) / 2.0
        label = zone['defect_type'].title()
        pts = [inner_point(x_chk, 2*math.pi*k/N_SEG, scenario) for k in range(N_SEG)]
        ys  = [p[0] for p in pts]
        zs  = [p[1] for p in pts]  # local z
        rs  = [math.sqrt(y*y + z*z) for y, z in zip(ys, zs)]
        print(f"  x={x_chk:.1f} [{label:11s}]  r_min={min(rs):.4f}  r_max={max(rs):.4f}"
              f"  Y_span={max(ys)-min(ys):.4f}  Z_span={max(zs)-min(zs):.4f}")

    write_ground_truth(scenario, scenario_path, ground_truth_path)

    print("\nDone.")


if __name__ == '__main__':
    main()
