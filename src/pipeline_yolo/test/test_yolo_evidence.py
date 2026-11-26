import pytest

from pipeline_yolo.yolo_evidence_adapter import detection_to_evidence


def test_yolo_detection_maps_to_shared_vision_evidence():
    stamp = type('Stamp', (), {'sec': 4, 'nanosec': 2})()
    evidence = detection_to_evidence(
        'Deformation', 0.8, 480.0, 640, 1.5708, 2.25, 0.15, stamp)

    assert evidence.source == 'vision_yolo'
    assert evidence.defect_hypothesis == 'Deformation'
    assert evidence.confidence == pytest.approx(0.8)
    assert evidence.x_position == pytest.approx(2.25)
    assert evidence.x_uncertainty > 0.0
    assert evidence.stamp.sec == 4


def test_yolo_confidence_and_severity_are_clipped():
    stamp = type('Stamp', (), {'sec': 0, 'nanosec': 0})()
    evidence = detection_to_evidence(
        'Obstacle', 1.5, 320.0, 640, 1.5708, 0.5, 0.15, stamp)

    assert evidence.confidence == 1.0
    assert evidence.geometric_severity == 1.0
