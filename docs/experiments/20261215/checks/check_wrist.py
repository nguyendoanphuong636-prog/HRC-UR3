"""Offline regression tests. Coordinates below are synthetic and in metres."""
import sys
from pathlib import Path
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import UR3_buoc32_kiem_tra_co_tay as replay
import UR3_buoc33_dinh_va_mau_thieu as diagnostic
from UR3_so_sanh_lam_muot import Pair, Sample

L = np.array([0.0, 0.0, 0.5])
R = np.array([1.0, 0.0, 0.5])


def observations(ms, f15=R, f16=L, b15=L, b16=R):
    stamp = ms * 1_000_000
    return Pair(stamp, stamp, f15, b15), Pair(stamp, stamp, f16, b16)


class WristTests(unittest.TestCase):
    def test_uses_geometry(self):
        for module in (replay, diagnostic):
            self.assertEqual(module.mapping(*observations(0)), 16)
            self.assertEqual(module.mapping(*observations(0, L, R)), 15)
            self.assertIsNone(module.mapping(*observations(0, b15=None)))
            self.assertIsNone(module.mapping(*observations(0, L, L, L, L)))

    def test_hold_expires_without_new_evidence(self):
        frames = [observations(0)]
        frames.extend(observations(t, b15=None) for t in (150, 300, 450, 600, 750))
        a, b = map(list, zip(*frames))
        for module in (replay, diagnostic):
            _, ids, _ = module.hold_identity(a, b)
            self.assertEqual(ids, [16, 16, 16, 16, 16, None])
        self.assertEqual(diagnostic.hold_identity(a, b, memory=0)[1], [16] + [None]*5)

    def test_ambiguous_or_stale(self):
        for frame in (observations(100, L, L, None), observations(301, b15=None)):
            a, b = zip(observations(0), frame)
            self.assertIsNone(replay.hold_identity(a, b)[1][-1])

    def test_no_false_zero_when_missing(self):
        tr = [Sample(0, 'FRONT', L), Sample(100_000_000, 'MISSING', None),
              Sample(250_000_000, 'BACK', R), Sample(401_000_000, 'BACK', R)]
        out, rejected = replay.guard(tr)
        self.assertEqual(set(rejected), {2})
        self.assertIsNone(out[2].position)
        self.assertIsNotNone(out[3].position)
        self.assertEqual(replay.metrics(out), {})

    def test_recover_without_changing_hand(self):
        frames = [observations(0), observations(165, b15=None),
                  observations(310, b15=None), observations(460)]
        a, b = map(list, zip(*frames))
        pairs, ids, _ = replay.hold_identity(a, b)
        scores = [{p.stamp_ns: 0.9 for p in a} for _ in range(2)]
        result, rejects = replay.guard(replay.replay(pairs, ids, scores, scores))
        self.assertFalse(rejects)
        self.assertEqual([p.source for p in result], ['BOTH','FRONT','FRONT','BOTH'])
        self.assertTrue(all(np.allclose(p.position, L) for p in result))


if __name__ == '__main__':
    unittest.main()
