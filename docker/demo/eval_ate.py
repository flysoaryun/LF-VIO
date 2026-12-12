#!/usr/bin/env python
"""Absolute trajectory error of LF-VIO output vs. Vicon ground truth in a PALVIO bag.

usage: eval_ate.py <bag> <gt_topic> <stamped_traj_estimate.txt>
Estimate file: TUM format (t x y z qx qy qz qw) written by vins_estimator.
Alignment: SE(3) Umeyama (no scale; VIO scale is observable). Prints RMSE etc.
"""
from __future__ import print_function
import sys
import numpy as np
import rosbag


def load_gt(bag, topic):
    t, p = [], []
    with rosbag.Bag(bag) as b:
        for _, m, _ in b.read_messages(topics=[topic]):
            t.append(m.header.stamp.to_sec())
            q = m.pose.pose.position
            p.append([q.x, q.y, q.z])
    return np.array(t), np.array(p)


def load_est(path):
    d = np.loadtxt(path, ndmin=2)
    return d[:, 0], d[:, 1:4]


def associate(t_est, t_gt, max_dt=0.02):
    idx = np.searchsorted(t_gt, t_est)
    pairs = []
    for i, j in enumerate(idx):
        best = None
        for k in (j - 1, j):
            if 0 <= k < len(t_gt):
                dt = abs(t_gt[k] - t_est[i])
                if dt <= max_dt and (best is None or dt < best[1]):
                    best = (k, dt)
        if best is not None:
            pairs.append((i, best[0]))
    return np.array(pairs, dtype=int)


def umeyama(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    S = (dst - mu_d).T.dot(src - mu_s) / len(src)
    U, _, Vt = np.linalg.svd(S)
    D = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        D[2, 2] = -1
    R = U.dot(D).dot(Vt)
    return R, mu_d - R.dot(mu_s)


def main():
    bag, topic, est = sys.argv[1:4]
    t_gt, p_gt = load_gt(bag, topic)
    t_es, p_es = load_est(est)
    pairs = associate(t_es, t_gt)
    if len(pairs) < 10:
        print("[eval] only %d associated poses" % len(pairs))
        print("[eval] ATE_RMSE nan N %d" % len(pairs))
        return
    A, B = p_es[pairs[:, 0]], p_gt[pairs[:, 1]]
    R, t = umeyama(A, B)
    err = np.linalg.norm(A.dot(R.T) + t - B, axis=1)
    gt_len = np.sum(np.linalg.norm(np.diff(p_gt, axis=0), axis=1))
    print("[eval] estimate poses: %d (%.1f s), ground-truth poses: %d, associated: %d"
          % (len(t_es), t_es[-1] - t_es[0], len(t_gt), len(pairs)))
    print("[eval] ground-truth path length: %.2f m" % gt_len)
    print("[eval] ATE (SE3-aligned) RMSE %.4f m, mean %.4f m, median %.4f m, max %.4f m"
          % (np.sqrt(np.mean(err ** 2)), err.mean(), np.median(err), err.max()))
    print("[eval] ATE_RMSE %.4f N %d GT_LEN %.2f" % (np.sqrt(np.mean(err ** 2)), len(pairs), gt_len))


if __name__ == "__main__":
    main()
