import numpy as np

from pipeline_lidar.lidar_geometry_node import CrossSectionAnalyzer


def _scan_from_circle(center_xy, radius, n=720):
    theta = np.linspace(-np.pi, np.pi, n, endpoint=False)
    y = center_xy[0] + radius * np.sin(theta)
    z = center_xy[1] + radius * np.cos(theta)
    ang = np.arctan2(y, -z)
    rng = np.hypot(y, z)
    return ang, rng


def _scan_from_ellipse(center_xy, a, b, n=720):
    theta = np.linspace(-np.pi, np.pi, n, endpoint=False)
    y = center_xy[0] + a * np.sin(theta)
    z = center_xy[1] + b * np.cos(theta)
    ang = np.arctan2(y, -z)
    rng = np.hypot(y, z)
    return ang, rng


def test_normal_cross_section_is_classified_as_normal():
    center = (0.000, 0.061)
    radius = 0.150
    theta, ranges = _scan_from_circle(center, radius)
    points = np.column_stack((ranges * np.sin(theta), -ranges * np.cos(theta)))

    analysis = CrossSectionAnalyzer.analyse_points(points, nominal_diameter=0.300)

    assert analysis['classification'] == 'NORMAL'
    assert abs(analysis['diameter_m'] - 0.300) < 0.03
    assert analysis['confidence'] > 0.80


def test_offset_circle_is_classified_as_normal_after_offset_compensation():
    center = (0.000, 0.061)
    radius = 0.150
    theta, ranges = _scan_from_circle(center, radius)
    points = np.column_stack((ranges * np.sin(theta), -ranges * np.cos(theta)))

    analysis = CrossSectionAnalyzer.analyse_points(points, nominal_diameter=0.300)

    assert analysis['classification'] == 'NORMAL'
    assert abs(analysis['centre_offset_m']) < 0.01
    assert abs(analysis['diameter_m'] - 0.300) < 0.03
    assert analysis['confidence'] > 0.80


def test_oval_cross_section_is_classified_as_oval():
    center = (0.000, 0.061)
    a = 0.150
    b = 0.135
    theta, ranges = _scan_from_ellipse(center, a, b)
    points = np.column_stack((ranges * np.sin(theta), -ranges * np.cos(theta)))

    analysis = CrossSectionAnalyzer.analyse_points(points, nominal_diameter=0.300)

    assert analysis['classification'] == 'OVAL'
    assert abs(analysis['ovality_pct']) > 4.0
    assert analysis['confidence'] > 0.30


def test_local_dent_is_classified_as_local_deformed():
    theta = np.linspace(-np.pi, np.pi, 720, endpoint=False)
    radius = np.full_like(theta, 0.150)
    dent = np.abs(theta - np.pi / 2.0) < np.pi / 6.0
    radius[dent] = 0.110
    points = np.column_stack((radius * np.sin(theta), -radius * np.cos(theta)))

    analysis = CrossSectionAnalyzer.analyse_points(points, nominal_diameter=0.300)

    assert analysis['classification'] == 'LOCAL_DEFORMED'
    assert analysis['max_error_m'] > 0.020


def test_lateral_bend_shift_is_not_shape_deformation():
    theta = np.linspace(-np.pi, np.pi, 720, endpoint=False)
    points = np.column_stack((0.025 + 0.150 * np.sin(theta), 0.061 - 0.150 * np.cos(theta)))

    analysis = CrossSectionAnalyzer.analyse_points(points, nominal_diameter=0.300)

    assert analysis['classification'] == 'NORMAL'
    assert abs(analysis['diameter_m'] - 0.300) < 0.01


def test_enlarged_cross_section_is_classified_as_enlarged():
    theta = np.linspace(-np.pi, np.pi, 720, endpoint=False)
    points = np.column_stack((0.170 * np.sin(theta), 0.061 - 0.170 * np.cos(theta)))

    analysis = CrossSectionAnalyzer.analyse_points(points, nominal_diameter=0.300)

    assert analysis['classification'] == 'ENLARGED'
    assert analysis['diameter_m'] > 0.312


def test_narrowed_cross_section_is_classified_as_narrowed():
    theta = np.linspace(-np.pi, np.pi, 720, endpoint=False)
    points = np.column_stack((0.130 * np.sin(theta), 0.061 - 0.130 * np.cos(theta)))

    analysis = CrossSectionAnalyzer.analyse_points(points, nominal_diameter=0.300)

    assert analysis['classification'] == 'NARROWED'
    assert analysis['diameter_m'] < 0.288


def test_local_protrusion_is_classified_as_local_deformed():
    theta = np.linspace(-np.pi, np.pi, 720, endpoint=False)
    radius = np.full_like(theta, 0.150)
    protrusion = np.abs(theta) < np.pi / 6.0
    radius[protrusion] = 0.115
    points = np.column_stack((radius * np.sin(theta), -radius * np.cos(theta) + 0.061))

    analysis = CrossSectionAnalyzer.analyse_points(points, nominal_diameter=0.300)

    assert analysis['classification'] == 'LOCAL_DEFORMED'
    assert analysis['max_error_m'] > 0.025
