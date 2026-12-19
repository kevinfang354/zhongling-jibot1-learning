import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from experiments.recorder import Recorder, digest, BASE
from experiments.analysis.response import load, response


class Archive(unittest.TestCase):
    def test_abort_immutable(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(RuntimeError):
                with Recorder(tmp, 'E-test', {}) as run:
                    run.event('target', 2, 1500, 300, t_ms=4)
                    run.event('read', 2, None, t_ms=4)
                    self.assertRaises(ValueError, run.event, 'read', 2, 1500, t_ms=2)
                    raise RuntimeError('stop')
            info = json.loads((run.path/'summary.json').read_text())
            self.assertEqual((info['status'], info['event_count']), ('aborted', 2))
            self.assertRaises(FileExistsError, Recorder, tmp, 'E-test', {})
            self.assertRaises(ValueError, Recorder, tmp, '../tmp', {})
            self.assertRaises(ValueError, run.event, 'read', 2, 1500)

    def test_snapshot(self):
        with tempfile.TemporaryDirectory() as tmp, patch('subprocess.check_output', side_effect=['a'*40, '']):
            settings = {'jaw': {'closed': 1400}}
            with Recorder.start_run('E1', '@IPV2!', settings, [[0,[1500]*6]], ['空载'], tmp) as run:
                settings['jaw']['closed'] = 1444
                run.event('packet', None, None, frame='$IPV!')
                run.finish({'status':'ok'}, {'source':'camera'})
            meta = json.loads((run.path/'meta.json').read_text(encoding='utf8'))
            self.assertEqual(meta['settings']['jaw']['closed'], 1400)
            self.assertFalse(meta['dirty'])

    def test_e0(self):
        fixture = json.loads((BASE.parent/'servo_fixture99.json').read_text(encoding='utf8'))['points']
        runs = list(load())
        self.assertEqual(len(runs), 6)
        for key, events, s in runs:
            path = BASE/'E0'/key
            meta = json.loads((path/'meta.json').read_text(encoding='utf8'))
            self.assertEqual(digest(fixture), meta['recording_sha256'])
            self.assertIsNone(meta['settings'])
            self.assertEqual([r[0] for r in events], sorted(r[0] for r in events))
            self.assertEqual(sum(r[1]=='target' and r[2]==2 for r in events), s['commands'])
            self.assertEqual(sum(r[1]=='read' and r[2]==2 for r in events), s['requests'])

    def test_censor(self):
        trace = [(0,'target',2,1480,200),(20,'read',2,1500,None),(200,'read',2,1490,None)]
        self.assertIsNone(next(response('test',trace,1500))['drop5_ms'])
        trace.insert(2,(120,'read',2,1495,None))
        self.assertEqual(next(response('test',trace,1500))['drop5_ms'],120)
