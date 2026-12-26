import random
from itertools import permutations
from unittest.mock import patch

import numpy as np
import pytest

import pyransac3d as pyrsc

# Each fitter samples a fixed number of points on every iteration, so this is the smallest cloud
# it is able to work with
MINIMUM_POINTS = [
    (pyrsc.Point, 1),
    (pyrsc.Line, 2),
    (pyrsc.Plane, 3),
    (pyrsc.Circle, 3),
    (pyrsc.Cylinder, 3),
    (pyrsc.Sphere, 4),
    (pyrsc.Cuboid, 6),
]


@pytest.mark.parametrize("shape_class, minimum", MINIMUM_POINTS)
def test_fit_rejects_a_cloud_smaller_than_the_sample(shape_class: type, minimum: int) -> None:
    points = np.zeros((minimum - 1, 3))

    with pytest.raises(ValueError, match=f"at least {minimum} point"):
        shape_class().fit(points, maxIteration=1)


@pytest.mark.parametrize("shape_class, minimum", MINIMUM_POINTS)
def test_fit_accepts_a_cloud_with_exactly_the_sample_size(shape_class: type, minimum: int) -> None:
    # Seeding both generators makes the cloud and the samples taken by RANSAC the same on every run
    random.seed(0)

    # Points taken from a gaussian are never collinear or coplanar in practice, so every fitter
    # gets a cloud it can sample without falling on a degenerate candidate
    points = np.random.default_rng(0).normal(size=(minimum, 3))

    shape_class().fit(points, maxIteration=1)


@pytest.mark.parametrize("shape_class", [pyrsc.Circle, pyrsc.Cylinder])
def test_vertical_chord_in_either_sample_order(shape_class: type) -> None:
    # The first or second chord can be vertical, even for a well-conditioned triangle.
    points = np.array([[5.0, -2.0, 7.0], [5.0, 6.0, 7.0], [-1.0, 6.0, 7.0]])
    for order in permutations(range(3)):
        with patch("random.sample", return_value=list(order)), np.errstate(divide="raise", invalid="raise"):
            center, axis, radius, inliers = shape_class().fit(points, thresh=1e-10, maxIteration=1)
        np.testing.assert_allclose(center, [2.0, 2.0, 7.0], atol=1e-12)
        np.testing.assert_allclose(np.abs(axis), [0.0, 0.0, 1.0], atol=1e-12)
        assert radius == pytest.approx(5.0)
        np.testing.assert_array_equal(inliers, [0, 1, 2])


@pytest.mark.parametrize("shape_class", [pyrsc.Circle, pyrsc.Cylinder])
def test_skip_degenerate_samples_before_tilted_circle(shape_class: type) -> None:
    points = np.array([[0, 0, 0], [0, 0, 0], [1, 0, 1], [2, 0, 2], [0, 2, 0]], dtype=float)
    samples = [[0, 1, 4], [0, 2, 3], [0, 3, 4]]
    with patch("random.sample", side_effect=samples), np.errstate(divide="raise", invalid="raise"):
        center, axis, radius, inliers = shape_class().fit(points, thresh=1e-10, maxIteration=3)
    np.testing.assert_allclose(center, [1.0, 1.0, 1.0])
    np.testing.assert_allclose(axis, [-1, 0, 1] / np.sqrt(2))
    assert radius == pytest.approx(np.sqrt(3))
    np.testing.assert_array_equal(inliers, [0, 1, 3, 4])
