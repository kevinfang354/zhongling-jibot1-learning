import unittest
from endpoint_state import SnapshotState, within_limits


class FrozenFrame(unittest.TestCase):
    def test_stale_or_changed(self):
        state = SnapshotState()
        vertices = [[0,0],[10,0],[10,10],[0,10]]
        shot = dict(token="ok", track="a", session=[1], cal="c", vertices=vertices)
        args = ["ok", 90, [1], "c", "a", vertices]
        state.pending = (0, shot)
        self.assertIs(state.validate(*args), shot)
        for i, change in [(1,90.01), (1,-1), (2,[2]), (3,None), (4,"b"), (5,[[5,5]]*4)]:
            state.pending = (0, shot)
            bad = args.copy()
            bad[i] = change
            self.assertRaises(ValueError, state.validate, *bad)
            self.assertIsNone(state.pending)

    def test_limits(self):
        self.assertTrue(within_limits([0,0,8,0], [3,0,.5]))
        for x, y, z, p in [(3,.1,0,1), (0,0,.501,1), (1,0,0,-9), (float("nan"),0,0,1)]:
            self.assertFalse(within_limits([p,0,0,0], [x,y,z]))
