from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_twin_teach import make_bridge
from board_flow import prepare, packets


class BoardFlowTests(unittest.TestCase):
    def test_unrecognized_board_no_position_sent(self):
        bridge, state=make_bridge(dict.fromkeys(range(6),1500))
        bridge.last_recording=[[0,[1500]*6],[400,[1600]*6]]
        bridge._start_playback(.5, True)
        self.assertEqual(bridge.device.frames,[b"$IPV!"])
        self.assertFalse(state.playing)

    def test_crc_data_packets(self):
        p=[[0,[1500]*6],[1000,[1500,1650,1500,1500,1500,1500]]]
        tx=list(packets(p))
        self.assertEqual(len(tx),4)
        self.assertEqual(list(map(lambda x:len(x[0]),tx)),[13,41,41,14])
        self.assertEqual(tx[-1][1],b"@IPGO!")

    def test_never_truncate(self):
        with self.assertRaises(ValueError):
            prepare([[i*120,[1500]*6] for i in range(193)])

    def test_accel(self):
        result=prepare([[0,[1500]*6],[150,[1500,1660,1500,1500,1500,1500]]])
        self.assertGreaterEqual(result[-1][0],1155)
        self.assertEqual(result[-1][1][1],1660)

