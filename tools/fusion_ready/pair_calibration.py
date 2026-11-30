"""Solve back optical -> front optical from measured static point pairs, metres."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np


FRONT = 'kinect_front_depth_optical_frame'
BACK = 'kinect_back_depth_optical_frame'


def fit(back, front):
    back, front = np.asarray(back, float), np.asarray(front, float)
    if back.ndim != 2 or back.shape != front.shape or back.shape[1:] != (3,) or len(back) < 4:
        raise ValueError('Need >=4 paired fit points, shape Nx3')
    if not np.isfinite([back, front]).all():
        raise ValueError('Nonfinite coordinates')
    a, b = back-back.mean(0), front-front.mean(0)
    for points in (a, b):
        if np.linalg.svd(points, compute_uv=False)[1] < 0.05:
            raise ValueError('Points nearly collinear or too close; spread targets in space')
    u, _, vt = np.linalg.svd(a.T @ b)
    d = np.eye(3)
    d[2, 2] = np.linalg.det(vt.T @ u.T)
    rotation = vt.T @ d @ u.T
    return rotation, front.mean(0)-rotation @ back.mean(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv')
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    output = Path(args.out)
    if output.exists():
        parser.error('Output exists: choose a fresh filename to avoid stale/overwritten calibration')
    with open(args.csv, newline='') as stream:
        rows = list(csv.DictReader(stream))
    if any(row['split'] not in ('fit', 'check') for row in rows):
        raise ValueError('split must be fit or check')
    if len({row['point_id'] for row in rows}) != len(rows):
        raise ValueError('Point IDs must be unique; no duplicated fit/check points')
    train = [row for row in rows if row['split'] == 'fit']
    check = [row for row in rows if row['split'] == 'check']
    if len(check) < 2:
        raise ValueError('Need >=2 independent check points')
    def xyz(group, prefix):
        values = np.array([[float(row[prefix + axis]) for axis in 'xyz'] for row in group])
        if not np.isfinite(values).all():
            raise ValueError('Nonfinite points')
        return values
    back, front = xyz(train, 'back_'), xyz(train, 'front_')
    rotation, translation = fit(back, front)
    fit_errors = np.linalg.norm(back @ rotation.T + translation - front, axis=1)
    check_errors = np.linalg.norm(xyz(check, 'back_') @ rotation.T + translation - xyz(check, 'front_'), axis=1)
    result = {
        'schema': 'kinect_pair_v1', 'source_frame': BACK, 'target_frame': FRONT,
        'R': rotation.tolist(), 't': translation.tolist(),
        'fit_rmse_m': float(np.sqrt(np.mean(fit_errors**2))),
        'check_errors_m': check_errors.tolist(),
        'fit_points': len(train), 'check_points': len(check),
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2) + '\n')
    print('Fit RMSE (mm):', result['fit_rmse_m'] * 1000)
    print('Independent errors (mm):', check_errors * 1000)
    print('Saved:', output)
    print('Inspect errors before use. File creation is NOT acceptance of calibration.')


if __name__ == '__main__':
    main()
