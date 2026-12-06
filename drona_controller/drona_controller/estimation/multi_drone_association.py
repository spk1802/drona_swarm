import numpy as np


def _hungarian(cost):
    row_count, column_count = cost.shape
    if row_count > column_count:
        raise ValueError('row count exceeds column count')
    u = np.zeros(row_count + 1)
    v = np.zeros(column_count + 1)
    matched_row = np.zeros(column_count + 1, dtype=int)
    previous_column = np.zeros(column_count + 1, dtype=int)

    for row in range(1, row_count + 1):
        matched_row[0] = row
        min_cost = np.full(column_count + 1, np.inf)
        used = np.zeros(column_count + 1, dtype=bool)
        column = 0
        while True:
            used[column] = True
            active_row = matched_row[column]
            delta = np.inf
            next_column = 0
            for candidate in range(1, column_count + 1):
                if used[candidate]:
                    continue
                reduced = (
                    cost[active_row - 1, candidate - 1]
                    - u[active_row] - v[candidate])
                if reduced < min_cost[candidate]:
                    min_cost[candidate] = reduced
                    previous_column[candidate] = column
                if min_cost[candidate] < delta:
                    delta = min_cost[candidate]
                    next_column = candidate
            for candidate in range(column_count + 1):
                if used[candidate]:
                    u[matched_row[candidate]] += delta
                    v[candidate] -= delta
                else:
                    min_cost[candidate] -= delta
            column = next_column
            if matched_row[column] == 0:
                break
        while True:
            prior = previous_column[column]
            matched_row[column] = matched_row[prior]
            column = prior
            if column == 0:
                break

    assignment = np.full(row_count, -1, dtype=int)
    for column in range(1, column_count + 1):
        if matched_row[column] != 0:
            assignment[matched_row[column] - 1] = column - 1
    return assignment


def associate_detections(
    predictions,
    covariances,
    detections,
    measurement_variance,
    gate_threshold,
):
    predictions = np.asarray(predictions, dtype=float)
    covariances = np.asarray(covariances, dtype=float)
    detections = np.asarray(detections, dtype=float)
    measurement_variance = np.asarray(measurement_variance, dtype=float)

    if predictions.ndim != 2 or predictions.shape[1] != 3:
        raise ValueError('predictions must have shape (N, 3)')
    if covariances.shape != (len(predictions), 3, 3):
        raise ValueError('covariances must have shape (N, 3, 3)')
    if detections.size == 0:
        detections = np.empty((0, 3), dtype=float)
    if detections.ndim != 2 or detections.shape[1] != 3:
        raise ValueError('detections must have shape (M, 3)')
    if measurement_variance.shape != (3,):
        raise ValueError('measurement_variance must have shape (3,)')
    if (not np.all(np.isfinite(predictions))
            or not np.all(np.isfinite(covariances))
            or not np.all(np.isfinite(detections))
            or not np.all(np.isfinite(measurement_variance))
            or np.any(measurement_variance <= 0.0)
            or not np.isfinite(gate_threshold)
            or gate_threshold <= 0.0):
        raise ValueError('association inputs must be finite and positive')

    track_count = len(predictions)
    detection_count = len(detections)
    if track_count == 0:
        return []

    unmatched_cost = float(gate_threshold)
    invalid_cost = unmatched_cost + max(1.0, unmatched_cost)
    costs = np.full(
        (track_count, detection_count + track_count),
        invalid_cost,
        dtype=float,
    )
    measurement_covariance = np.diag(measurement_variance)
    for track in range(track_count):
        innovation_covariance = (
            0.5 * (covariances[track] + covariances[track].T)
            + measurement_covariance
        )
        try:
            for detection in range(detection_count):
                residual = detections[detection] - predictions[track]
                distance = float(
                    residual @ np.linalg.solve(
                        innovation_covariance, residual))
                if np.isfinite(distance) and distance < unmatched_cost:
                    costs[track, detection] = distance
        except np.linalg.LinAlgError:
            pass
        costs[track, detection_count + track] = unmatched_cost

    columns = _hungarian(costs)
    return [
        int(column) if column < detection_count
        and costs[row, column] < unmatched_cost else None
        for row, column in enumerate(columns)
    ]
