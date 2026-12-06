import numpy as np
import pytest

from drona_controller.estimation.multi_drone_association import associate_detections


def test_global_assignment_prevents_detection_reuse_and_handles_crossing():
    predictions = np.array([[-0.1, 0.0, 0.5], [0.1, 0.0, 0.5]])
    covariance = np.repeat(np.eye(3)[None, :, :] * 0.0025, 2, axis=0)
    detections = np.array([[0.08, 0.0, 0.5], [-0.08, 0.0, 0.5]])

    assigned = associate_detections(
        predictions, covariance, detections, [0.0009] * 3, 16.266)

    assert assigned == [1, 0]
    assert len(set(assigned)) == len(assigned)


def test_unmatched_and_out_of_gate_tracks_receive_no_detection():
    predictions = np.array([[0.0, 0.0, 0.5], [2.0, 0.0, 0.5]])
    covariance = np.repeat(np.eye(3)[None, :, :] * 0.001, 2, axis=0)
    detections = np.array([[0.02, 0.0, 0.5]])

    assigned = associate_detections(
        predictions, covariance, detections, [0.001] * 3, 16.266)

    assert assigned == [0, None]


def test_no_detections_leave_all_tracks_unmatched():
    predictions = np.zeros((2, 3))
    covariance = np.repeat(np.eye(3)[None, :, :], 2, axis=0)

    assert associate_detections(
        predictions, covariance, [], [0.01] * 3, 16.266) == [None, None]


def test_invalid_covariance_shape_is_rejected():
    with pytest.raises(ValueError, match='covariances'):
        associate_detections(
            np.zeros((1, 3)), np.eye(3), np.zeros((1, 3)),
            [0.01] * 3, 16.266)
