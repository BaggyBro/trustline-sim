import random

import numpy as np
import pytest
from pipeline_msgs.msg import PerceptionEvidence

from pipeline_tcri.action_executor import ActionExecutor
from pipeline_tcri.tcri_node import result_to_report
from pipeline_tcri.tcri_segment_aggregator import (
    aggregate_evidence,
    estimate_trend_proxy,
)
from catdiser_engine import CaT_DISeR


def evidence(source, hypothesis, confidence, severity, x, geometry=None):
    message = PerceptionEvidence()
    message.source = source
    message.defect_hypothesis = hypothesis
    message.confidence = confidence
    message.geometric_severity = severity
    message.x_position = x
    if geometry:
        message.diameter_deviation_mm = geometry.get('diameter', 0.0)
        message.ovality_pct = geometry.get('ovality', 0.0)
        message.center_offset_mm = geometry.get('center', 0.0)
    return message


def test_aggregate_maps_clean_lidar_and_vision_to_engine_inputs():
    bundle = aggregate_evidence(
        3, 1.5, 2.0,
        [evidence('lidar', 'OVAL', 0.9, 0.4, 1.7,
                   {'diameter': 10.0, 'ovality': 15.0, 'center': 2.0})],
        [evidence('vision_oracle', 'Deformation', 0.8, 0.7, 1.7)],
        [0.0, 0.05, 0.10],
    )

    assert bundle['delta_diameter'] == pytest.approx(10.0)
    assert bundle['ovality_index'] == pytest.approx(0.15)
    assert bundle['center_shift'] == pytest.approx(2.0)
    assert bundle['crack_probability'] == pytest.approx(0.72)
    assert bundle['cnn_confidence'] == pytest.approx(0.8)
    assert bundle['temperature_celsius'] == 25.0


def test_trend_proxy_is_zero_for_flat_history_and_positive_for_rising_history():
    assert estimate_trend_proxy([0.1, 0.1, 0.1]) == pytest.approx(0.0)
    assert estimate_trend_proxy([0.0, 0.1, 0.2]) > 0.0


def test_engine_persists_segment_history_and_normal_is_stable():
    np.random.seed(2)
    engine = CaT_DISeR()
    first = engine.analyze_segment(segment_id=0, verbose=False)
    second = engine.analyze_segment(segment_id=1, verbose=False)

    assert first['optimal_action'] == 'CONTINUE'
    assert first['escalation_level'] == 'STABLE'
    assert second['segment_id'] == 1
    assert len(engine.segment_history) == 2


def test_structural_bundle_produces_engine_structural_attribution():
    np.random.seed(2)
    engine = CaT_DISeR()
    engine.analyze_segment(segment_id=0, verbose=False)
    result = engine.analyze_segment(
        segment_id=3,
        delta_diameter=10.0,
        ovality_index=0.15,
        center_shift=2.0,
        crack_probability=0.72,
        crack_severity=0.7,
        cnn_confidence=0.8,
        verbose=False,
    )

    assert result['latent_states']['causal_label'] == 'Structural Degradation'
    assert result['escalation_level'] in {'WARNING', 'CRITICAL', 'CATASTROPHIC'}
    assert result['optimal_action'] in {'CONTINUE', 'SLOW', 'STOP_RESCAN', 'RETREAT'}


def test_tcri_result_maps_report_and_speed_scale_without_changing_action():
    engine = CaT_DISeR()
    result = engine.analyze_segment(segment_id=2, verbose=False)
    stamp = type('Stamp', (), {'sec': 0, 'nanosec': 0})()
    report = result_to_report(result, 2, 1.0, 1.5, stamp)

    assert report.optimal_action == result['optimal_action']
    assert report.causal_label == result['latent_states']['causal_label']
    assert ActionExecutor().speed_for('STOP_RESCAN') == 0.0


def test_stop_rescan_pauses_then_resumes_cruise():
    executor = ActionExecutor(rescan_pause_ns=2_000_000_000)

    assert executor.start('STOP_RESCAN', rover_x=1.0, now_ns=0) == 0.0
    assert executor.on_tick(1_999_999_999) is None
    assert executor.on_tick(2_000_000_000) == 1.0
    assert executor.on_tick(3_000_000_000) is None


def test_retreat_reverses_until_distance_covered_then_resumes():
    executor = ActionExecutor(retreat_distance_m=0.3)

    assert executor.start('RETREAT', rover_x=2.0, now_ns=0) == -0.3
    assert executor.on_odom(1.8) is None
    assert executor.on_odom(1.7) == 1.0
    assert executor.on_odom(1.5) is None


def test_new_decision_cancels_pending_retreat():
    executor = ActionExecutor(retreat_distance_m=0.3)
    executor.start('RETREAT', rover_x=2.0, now_ns=0)

    assert executor.start('SLOW', rover_x=1.9, now_ns=0) == 0.3
    assert executor.on_odom(1.0) is None

