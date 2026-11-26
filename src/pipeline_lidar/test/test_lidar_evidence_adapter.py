import pytest

from pipeline_lidar.lidar_evidence_adapter import (
    evidence_from_geometry,
    normalize_geometric_severity,
)


def test_geometric_severity_combines_and_clamps_shape_errors():
    assert normalize_geometric_severity(10.0, 0.01) == 0.5
    assert normalize_geometric_severity(2.0, 0.04) == pytest.approx(0.8)
    assert normalize_geometric_severity(50.0, 0.10) == 1.0


def test_geometry_becomes_lidar_evidence_at_current_odom_x():
    evidence = evidence_from_geometry({
        'classification': 'OVAL',
        'confidence': 0.82,
        'ovality_pct': 8.0,
        'circle_max_error_m': 0.01,
    }, 1.4, type('Stamp', (), {'sec': 0, 'nanosec': 0})())

    assert evidence.source == 'lidar'
    assert evidence.defect_hypothesis == 'OVAL'
    assert evidence.x_position == 1.4
    assert evidence.confidence == pytest.approx(0.82)
    assert evidence.geometric_severity == pytest.approx(0.4)
