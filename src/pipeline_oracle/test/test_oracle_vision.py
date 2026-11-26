import random

from pipeline_msgs.msg import GroundTruthDefect
from pipeline_oracle.oracle_vision_node import evidence_for_defect


def make_defect(defect_type, x_start, x_end, severity):
    defect = GroundTruthDefect()
    defect.defect_type = defect_type
    defect.x_start = x_start
    defect.x_end = x_end
    defect.severity = severity
    return defect


def test_zero_noise_oracle_matches_all_baseline_zones():
    zones = [
        ('Normal', 0.0, 1.0, 0.0),
        ('Oval', 1.0, 2.0, 0.55),
        ('Dent', 2.0, 3.0, 0.85),
        ('Bend', 3.0, 4.0, 0.35),
        ('Protrusion', 4.0, 5.0, 0.85),
    ]

    matches = 0
    for defect_type, x_start, x_end, severity in zones:
        evidence = evidence_for_defect(
            make_defect(defect_type, x_start, x_end, severity),
            (x_start + x_end) / 2.0,
            noise_std=0.0,
            dropout_rate=0.0,
            rng=random.Random(3),
        )
        matches += evidence is not None and evidence.defect_hypothesis == defect_type

    assert matches == 5


def test_oracle_ignores_rover_outside_defect_range():
    defect = make_defect('Dent', 2.0, 3.0, 0.85)

    assert evidence_for_defect(defect, 1.99, noise_std=0.0, dropout_rate=0.0) is None
    assert evidence_for_defect(defect, 3.01, noise_std=0.0, dropout_rate=0.0) is None


def test_oracle_dropout_is_injectable():
    defect = make_defect('Oval', 1.0, 2.0, 0.55)

    evidence = evidence_for_defect(
        defect,
        1.5,
        noise_std=0.0,
        dropout_rate=1.0,
        rng=random.Random(4),
    )

    assert evidence is None
