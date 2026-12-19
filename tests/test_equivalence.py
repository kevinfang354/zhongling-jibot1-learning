"""git show 固定旧实现及两份输入，避免以后误用新示教。只构造数据。"""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import ModuleType
import unittest
from unittest.mock import patch, Mock

import board_flow
import twin_server
from jibot import protocol, config, playback

ROOT = Path(__file__).resolve().parents[1]


def original(name):
    return subprocess.check_output(["git", "show", "b16f6ad:" + name], cwd=ROOT)


def baseline(name):
    module = ModuleType("before_" + name)
    module.__file__ = str(ROOT / (name + ".py"))
    exec(compile(original(name + ".py"), module.__file__, "exec"), vars(module))
    return module


class Equivalence(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch.dict(sys.modules), patch.object(sys, "path", sys.path.copy()):
            for name in ("safety_params", "teach_motion", "board_flow", "native_replay"):
                sys.modules[name] = baseline(name)
            cls.old = baseline("twin_server")

    def test_config(self):
        self.assertEqual(self.old.default_settings(), config.default_settings())
        self.assertEqual(self.old.load_settings(), twin_server.load_settings())
        with tempfile.TemporaryDirectory() as tmp:
            file = Path(tmp) / "test.json"
            with patch.object(self.old, "SETTINGS_FILE", file):
                for data in ({}, {"axes":{"003":{"zero":1300}}, "closed_loop_skip":[3,3,9],
                                  "closed_loop_max_attempts":15, "home_pose":[300]*6}):
                    self.old.save_settings(data)
                    raw = file.read_bytes()
                    config.save_settings(data, file)
                    self.assertEqual(raw, file.read_bytes())
                    self.assertEqual(self.old.load_settings(), config.load_settings(file))

    def test_wire(self):
        for buf in (b"#000P1023!", b"@000P-P2500!", b"#000P4999!", b"#003P1220!",
                    b"@000P-P0000!#000P1620!", b"#000P123!", b""):
            self.assertEqual(self.old.Bridge._base_value(buf), protocol.base_value(buf))
            stub = Mock()
            stub._query.return_value = buf
            stub.state = self.old.SharedState(config.default_settings())
            self.assertEqual(self.old.Bridge._read_axis(stub, 3), protocol.read_value(3, buf))
            self.assertEqual(stub._query.call_args.args[0], protocol.prad(3))
        for module in (self.old, twin_server):
            bridge = module.Bridge(module.SharedState(config.default_settings()))
            bridge.device = Mock()
            bridge._send_pose_group({1:1501, 3:1300}, 400)
            bridge.device.write.assert_called_once_with(b"{#001P1501T0400!#003P1300T0400!}")
            for reply in (b"@IPV2!", b"@IPV1!", b"@IPX!"):
                bridge._query = Mock(return_value=reply)
                bridge._probe_ip()
                self.assertEqual(bridge.ip_version, protocol.ip_version(reply))
                self.assertEqual(bridge._query.call_args.args[0], protocol.IPV)

    def test_reject(self):
        for invalid in ([], [[0, [1500]*6]], [[0, [1500]*6]]*2):
            for api in (self.old.board_flow, board_flow):
                with self.assertRaises(ValueError):
                    list(api.packets(invalid))
        for frame in (b"$IPB002*0000!", protocol._checked(b"$IPD000"), b"", b"$IPV!"):
            self.assertRaises(ValueError, protocol.parse_upload, frame)
        self.assertIsNone(protocol.ip_target(b"@IPR:123!"))
        self.assertRaises(ValueError, protocol.ip_target, b"@IPR:"+b"2501"*6+b"!")
        self.assertEqual(protocol.ip_target(b"@IPR:"+b"1501"*6+b"!"), [1501]*6)

    def test_tracks(self):
        for name, count in (("servo_fixture99.json", 99), ("teach_recording.json", 109)):
            raw = json.loads(original(name))["points"]
            self.assertEqual(len(raw), count)
            for profile, planner in (("board_ip1", self.old.board_flow.prepare),
                                     ("board_ip2", self.old.board_flow.prepare_smooth)):
                before = planner(raw)
                points, _, meta = playback.plan(raw, profile)
                self.assertEqual(json.dumps(before).encode(), json.dumps(points).encode())
                self.assertEqual(meta["duration_ms"], before[-1][0])
                frames = list(board_flow.packets(points))
                self.assertEqual(frames, list(self.old.board_flow.packets(before)))
                for i, (frame, _) in enumerate(frames):
                    self.assertEqual(frame, self.old.board_flow._checked(frame[:-6]))
                    parsed = protocol.parse_upload(frame)
                    if parsed[0] == "D":
                        self.assertEqual(parsed[1:], (i-1, points[i-1][0] -
                                         (points[i-2][0] if i>1 else 0), points[i-1][1]))
                    self.assertRaises(ValueError, protocol.parse_upload, frame[:-3]+b"XX!")
            self.assertEqual(playback.plan(raw, "native")[:2], self.old.native_replay.plan(raw))
            for profile, fn in (("dense", self.old.teach_motion.plan),
                                ("group", self.old.teach_motion.continuous_plan)):
                self.assertEqual(playback.plan(raw, profile)[0], fn(raw, 1.0))
