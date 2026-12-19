import unittest
from unittest.mock import patch
import numpy as np
from test_twin_teach import make_bridge
import axis_calib as ac
import teach_motion as motion


def samples():
    return [[j, sign, p, [p+sign*6+k for k in (-1, 0, 1)]]
            for j in (2, 3) for sign in (-1, 1) for p in range(1100, 2000, 100) for _ in range(2)]


class Calib(unittest.TestCase):
    def test_transfer_and_retime(self):
        curves = ac.reviewed(dict(approved=True, probes=samples()))
        for start, end in [(1300, 1800), (1800, 1280)]:
            points = [[i*50, [1500, 1500, p, p, 1500, 1500]]
                      for i, p in enumerate([start, 1600, 1600, end])]
            result = motion.plan(points, 1.5, calibration=curves)
            self.assertEqual(result[-1][1][2:4], [end-6 if start < end else end+6]*2)
            self.assertEqual(result[1][1], result[2][1])
            t, q = map(np.array, zip(*result))
            dt = np.diff(t)/1000.
            v = np.pad(np.diff(q, axis=0)/dt[:, None], ((1, 1), (0, 0)))
            self.assertTrue((abs(v) <= motion.RATE+.001).all())
            self.assertTrue((abs(np.diff(v, axis=0))*2 <=
                             (np.r_[dt,0]+np.r_[0,dt])[:,None]*motion.ACCEL+.01).all())
            self.assertEqual(points[-1][1][2], end)

    def test_refuse(self):
        self.assertRaises(ValueError, ac.fit, [(2, 1, 900, [900, 900, 910])])
        self.assertRaises(ValueError, ac.fit, [(2, 1, p, [900]*3) for p in [900, 1000]])
        self.assertRaises(ValueError, ac.reviewed, dict(approved=True, probes=samples()[1:]))
        self.assertIsNone(ac.inverse(ac.fit(samples()), 2, 2000, 1500))

    def test_wrist_one_correction(self):
        b, state = make_bridge(dict.fromkeys(range(6), 1500))
        b.calibration = ac.fit(samples())
        state.ok.update(dict.fromkeys(range(6), True))
        b.corrections[3] = dict(target=1512, due=1, attempts=0)
        for at in [1.1, 1.2, 1.3, 2., 2.1, 2.2]:
            with patch('twin_server.time.monotonic', return_value=at):
                b._store_pulse(3, 1500)
                b._service_corrections()
        self.assertEqual([f for f in b.device.frames if b"PRAD" not in f], [b'#003P1506T0180!'])
