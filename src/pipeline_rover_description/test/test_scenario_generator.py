import importlib.util
from pathlib import Path

import pytest


GENERATOR_PATH = Path(__file__).parents[1] / 'src' / 'generate_defect_pipe.py'
spec = importlib.util.spec_from_file_location('generate_defect_pipe', GENERATOR_PATH)
generator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(generator)


BASELINE = generator.load_scenario(
    Path(__file__).parents[1] / 'scenarios' / 'scenario_baseline.yaml'
)


def test_baseline_zone_samples_match_hardcoded_geometry():
    expected = [
        (0.1500, 0.1500, 0.3000, 0.3000),
        (0.1500, 0.1800, 0.3600, 0.3000),
        (0.1100, 0.1500, 0.3000, 0.2600),
        (0.1250, 0.1750, 0.3000, 0.3000),
        (0.1150, 0.1500, 0.2799038105676658, 0.3000),
    ]
    for zone, expected_values in zip(BASELINE['zones'], expected):
        x = (zone['x_start'] + zone['x_end']) / 2.0
        points = [
            generator.inner_point(x, 2.0 * generator.math.pi * index / generator.N_SEG, BASELINE)
            for index in range(generator.N_SEG)
        ]
        radii = [generator.math.hypot(y, z) for y, z in points]
        ys = [point[0] for point in points]
        zs = [point[1] for point in points]
        actual = (min(radii), max(radii), max(ys) - min(ys), max(zs) - min(zs))
        assert actual == pytest.approx(expected_values, abs=1e-6)


def test_ground_truth_is_emitted_for_all_zones(tmp_path):
    output = tmp_path / 'ground_truth.json'
    generator.write_ground_truth(BASELINE, 'scenario_baseline.yaml', output)
    assert output.exists()
    assert output.read_text().count('defect_type') == 5
