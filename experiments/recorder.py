"""只记录观察到的事件，不打开相机、串口或启动回放。"""
from datetime import datetime, timezone
from hashlib import sha256
import json
from pathlib import Path
import re
import subprocess
from time import monotonic_ns
from uuid import uuid4

BASE = Path(__file__).resolve().parent


def digest(points):
    return sha256(json.dumps(points, separators=(',', ':')).encode()).hexdigest()


def dump(path, value):
    with path.open('x', encoding='utf8', newline='\n') as f:
        json.dump(value, f, ensure_ascii=False, allow_nan=False, indent=2)
        f.write('\n')


class Recorder:
    def __init__(self, root, run_id, meta):
        if not re.fullmatch(r'[A-Za-z0-9_-]+', run_id):
            raise ValueError('非法 run_id')
        self.path = Path(root)/run_id
        self.path.mkdir(parents=True, exist_ok=False)
        self.start = monotonic_ns()
        self.seq = 0
        self.closed = False
        self.last = -1
        dump(self.path/'meta.json', dict(meta, schema=1, run_id=run_id))
        for name in ('commands.jsonl', 'trace.jsonl'):
            (self.path/name).touch(exist_ok=False)

    @classmethod
    def start_run(cls, experiment, ipv, settings, recording, tags, root=None):
        if not ipv or not tags or not settings or not recording:
            raise ValueError('缺固件回包、标签、设置或录制')
        return cls._create(experiment, ipv, settings, recording, tags, root)

    @classmethod
    def failed_start(cls, experiment, settings, recording, tags, reason, root=None):
        """连接或版本核对失败时没有可信 IPV，只允许直接归档失败。"""
        run = cls._create(experiment, None, settings, recording, tags, root)
        run.finish(dict(status="failed", estop=None, safety_ok=None, reason=reason))
        return run.path

    @classmethod
    def _create(cls, experiment, ipv, settings, recording, tags, root):
        git = lambda *args: subprocess.check_output(['git', *args], cwd=BASE, text=True).strip()
        now = datetime.now(timezone.utc)
        key = f"{experiment}-{now:%Y%m%dT%H%M%S}-{uuid4().hex[:8]}"
        meta = dict(experiment=experiment, commit=git('rev-parse', 'HEAD'),
                    dirty=bool(git('status', '--porcelain')), ipv=ipv, settings=settings,
                    recording_sha256=digest(recording), started_at=now.isoformat(), tags=tags)
        if root is None:
            if not re.fullmatch(r'E[1-6]', experiment):
                raise ValueError('须指定 E1–E6 或显式归档目录')
            root = BASE/'runs'/experiment
        run = cls(root, key, meta)
        dump(run.path/'recording.json', recording)
        return run

    def event(self, kind, axis, p, duration_ms=None, *, t_ms=None, **extra):
        t = (monotonic_ns()-self.start)//1_000_000 if t_ms is None else t_ms
        if self.closed or kind not in ('target','read','packet') or t < self.last:
            raise ValueError('记录已结束、类型错误或时钟回退')
        if kind != 'packet' and (axis not in range(6) or (kind == 'target' and p is None)):
            raise ValueError('轴或目标缺失')
        name = 'trace' if kind == 'read' else 'commands'
        row = dict(extra, seq=self.seq, t_ms=t, kind=kind, axis=axis, p=p, duration_ms=duration_ms)
        with (self.path/(name+'.jsonl')).open('a', encoding='utf8', newline='\n') as f:
            f.write(json.dumps(row, ensure_ascii=False, allow_nan=False)+'\n')
        self.seq += 1
        self.last = t

    def finish(self, summary, vision=None, *, defer_vision=False):
        if self.closed:
            raise ValueError('不可覆盖已归档运行')
        if defer_vision and vision is None and summary.get("status") == "ok":
            # 侧视标注后独占新建，不能让 null 占用原件路径。
            summary = dict(summary, vision=None)
        else:
            dump(self.path/'vision.json', vision)
        dump(self.path/'summary.json', dict(summary, event_count=self.seq))
        self.closed = True

    def __enter__(self):
        return self

    def __exit__(self, exc, value, tb):
        if not self.closed:
            self.finish(dict(status='aborted', reason=exc.__name__ if exc else '未显式结束'))


def backfill(source, root):
    fixture = json.loads((BASE.parent/'servo_fixture99.json').read_text(encoding='utf8'))['points']
    for file in sorted(Path(source).glob('*.json')):
        if file.stem == 'index':
            continue
        raw = file.read_bytes()
        data = json.loads(raw)
        s = data['summary']
        if data['recording'] != fixture or digest(fixture) != s['track'] or file.stem != s['id']:
            raise ValueError(f'录制或编号不符 {file}')
        meta = dict(experiment='E0', commit=None, dirty=None, ipv=None, settings=None,
                    recording_sha256=s['track'], started_at=None, source_time=s['time'],
                    source_date='2026-12-14', source=file.name, source_sha256=sha256(raw).hexdigest(),
                    tags=dict(mode=s['mode'], offset_p=s['offset'], backend='native'))
        with Recorder(root, 'E0-'+file.stem, meta) as run:
            for t, kind, axis, p, duration in data['trace']:
                run.event(kind, axis, p, duration, t_ms=t)
            run.finish(dict(status='historical', original=s, checks=data.get('checks')))


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description='离线导入旧试验，拒绝覆盖已有 run')
    parser.add_argument('source', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    backfill(args.source, args.destination)
