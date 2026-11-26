from pipeline_nav.pipe_follower_node import PipeFollowerController
from pipeline_nav.ground_truth_publisher import build_ground_truth_message


def test_positive_lateral_error_turns_negative_and_scales_with_gain():
    controller = PipeFollowerController(
        cruise_speed=0.08,
        angular_gain=2.0,
        max_angular_speed=1.0,
    )

    linear_x, angular_z = controller.command(cy=0.10)

    assert linear_x == 0.08
    assert angular_z == -0.20


def test_speed_override_scales_cruise_speed_without_changing_correction():
    controller = PipeFollowerController(
        cruise_speed=0.08,
        angular_gain=2.0,
        max_angular_speed=1.0,
    )

    linear_x, angular_z = controller.command(cy=-0.10, speed_override=0.3)

    assert linear_x == 0.024
    assert angular_z == 0.20


def test_negative_override_reverses_and_flips_steering():
    controller = PipeFollowerController(
        cruise_speed=0.08,
        angular_gain=2.0,
        max_angular_speed=1.0,
    )

    linear_x, angular_z = controller.command(cy=0.10, speed_override=-0.5)

    assert linear_x == -0.04
    assert angular_z == 0.20


def test_correction_is_clamped_to_configured_angular_limit():
    controller = PipeFollowerController(
        cruise_speed=0.08,
        angular_gain=10.0,
        max_angular_speed=0.5,
    )

    _, angular_z = controller.command(cy=0.20)

    assert angular_z == -0.5


def test_ground_truth_payload_converts_to_typed_defect_array():
    message = build_ground_truth_message({
        'defects': [{
            'defect_type': 'Dent',
            'x_start': 2.0,
            'x_end': 3.0,
            'severity': 0.8,
            'size_params_json': '{"depth_m": 0.04}',
            'orientation_deg': 0.0,
        }],
    })

    assert len(message.defects) == 1
    assert message.defects[0].defect_type == 'Dent'
    assert message.defects[0].x_start == 2.0
