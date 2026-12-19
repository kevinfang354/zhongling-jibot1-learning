from pathlib import Path
def edit(file, changes):
    src=(Path('original')/file).read_text(encoding="utf-8")
    for old,new in changes:
        assert src.count(old)==1,(old,src.count(old))
        src=src.replace(old,new)
    Path(file).write_text(src,encoding="utf-8")

edit("twin_server.py",[
('from validate_model import firmware_tip','import hold_guard\nfrom validate_model import firmware_tip'),
('        self.record_active = False','        self.hold_info = None\n        self.low_warning = ""\n        self.record_active = False'),
('                "playing": self.playing,','                "hold_info": self.hold_info, "low_warning": self.low_warning,\n                "playing": self.playing,'),
('        self.last_recording = self._load_recording()', '''        self.hold = None
        self.last_recording = self._load_recording()
        self.state.low_warning = hold_guard.warning(p for _,p in self.last_recording)'''),
('            saved = self._save_recording()', '''            self.state.low_warning = hold_guard.warning(p for _,p in self.last_recording)
            saved = self._save_recording()'''),
('            self.device = None\n        with self.state.lock:\n            self.state.connected = False','            self.device = None\n        self._watch()\n        with self.state.lock:\n            self.state.connected = False'),
('        self._record_sample(arm_sample_at)','        self._record_sample(arm_sample_at)\n        self._service_hold()'),
('    def _service_corrections(self) -> None:', '''    def _watch(self, ref=None, label="", wait=0):
        self.hold = None
        if ref is not None:
            self.hold = dict(ref=ref, label=label, at=time.monotonic()+wait, rows=[], alarm=None)
        with self.state.lock:
            self.state.hold_info = None if ref is None else {"text": label+" · 等待停稳回读"}

    def _service_hold(self):
        h = self.hold
        now = time.monotonic()
        if not h or now < h["at"] or self.corrections or self.vision_job or self.state.teaching:
            return
        with self.state.lock:
            fresh = all(self.state.ok[i] and h["at"] <= self.state.pulse_time[i] <= now
                        and now-self.state.pulse_time[i] < .4 and 500<=self.state.pulses[i]<=2500
                        for i in hold_guard.PITCH)
            row = dict(self.state.pulses)
        rows = h["rows"]
        if not fresh:
            if now-h["at"] < .4:
                return
            rows.clear()
            out = {"reason":"回读缺失", "text":"无法判断是否保持"}
        else:
            rows.append(row)
            del rows[:-5]
            out = hold_guard.metrics(h["ref"], rows)
            if len(rows)<3 and not out["reason"]:
                out["reason"] = "采样中"
        h["at"] = now+.10
        reason = out["reason"]
        out["text"] = h["label"]+" · "+(reason or "回读平稳")+" · "+out["text"]
        with self.state.lock:
            self.state.hold_info = out
        if reason and reason != "采样中" and h["label"]=="悬停":
            self.vision.clear_hover_mark()
        if reason != "采样中" and h["alarm"] != reason:
            if h["alarm"] is None or now-h.get("logged",0)>2:
                self.state.add_log(out["text"], "warn" if reason else "info")
                h["alarm"], h["logged"] = reason, now

    def _service_corrections(self) -> None:'''),
('        self._cancel_playback("手动控制")','        self._cancel_playback("手动控制")\n        self._watch()'),
('        self._start_base_motion(home[0], 2500)','        self._start_base_motion(home[0], 2500)\n        self._watch(home,"复位",3.2)'),
('    def _stop(self) -> None:', '    def _stop(self) -> None:\n        self._watch()'),
('            self._cancel_playback("进入示教")','            self._cancel_playback("进入示教")\n            self._watch()'),
('        self._send_pose_group(locks, 400)','''        self._send_pose_group(locks, 400)
        if all(pulses.get(i) is not None and 500<=pulses[i]<=2500 for i in hold_guard.PITCH):
            self._watch(locks,"锁定",.55)
        else:
            self.state.add_log("锁定基准不完整，无法监测下偏", "warn")'''),
('        self.vision_home_watch = {','        self._watch(values,"复位",duration/1000+.8)\n        self.vision_home_watch = {'),
('        start = points[0]["pulses"]','''        issue = hold_guard.warning([current]+[p["pulses"] for p in points[:pregrasp+1]])
        if issue:
            raise ValueError(issue)
        start = points[0]["pulses"]'''),
('        self.vision.clear_hover_mark()\n        self.vision.set_task(f"{cell}', '        self._watch()\n        self.vision.clear_hover_mark()\n        self.vision.set_task(f"{cell}'),
('            "hover": plan["id"],','            "hover": plan["id"], "anchor": points[pregrasp]["pulses"],'),
('        grip = int(jaw.get("grip", closed - 60))','''        issue = hold_guard.warning([current]+[p["pulses"] for p in points[pregrasp+1:]]+
                                   [p["pulses"] for p in reversed(points)]+[plan["start"]])
        if issue:
            raise ValueError(issue)
        self._watch()
        grip = int(jaw.get("grip", closed - 60))'''),
('        for index in range(pregrasp + 1, len(points)):', '''        # Keep smooth short segments together, check at each ~8 mm change.
        previous_z = hold_guard.z(anchor)
        for index in range(pregrasp + 1, len(points)):
            height = hold_guard.z(points[index]["pulses"])
            verify = abs(height-previous_z)>=8 or index == len(points)-1
            if verify:
                previous_z = height'''),
('self._route_duration(points[index - 1], points[index]), index == len(points) - 1))','self._route_duration(points[index - 1], points[index]), verify))'),
('            "plan_pick": plan.get("pick"),','            "plan_pick": plan.get("pick"),'),
('            "steps": iter(steps), "due": 0, "check": None, "cell": cell,\n            "plan_pick"', '''            "steps": iter(steps), "due": 0, "cell": cell,
            "check": ({**dict(enumerate(anchor)), 5: opened}, "下降前"),
            "open_jaw": opened,
            "plan_pick"'''),
('            if name=="张开夹爪" and not bad', '            if name in ("张开夹爪","下降前") and not bad'),
('            job["check"] = None\n        if job.get("grip_stage")', '''            if name in ("下降前","沿示范路线接近","回到示范路线起点","下降并夹取"):
                samples = job.setdefault("z_samples", [])
                samples.append(readback)
                try:
                    state = hold_guard.metrics(values, samples)
                except ValueError as error:
                    self._end_vision_pick(str(error), stop=True)
                    return
                if state["reason"]:
                    self._end_vision_pick(name+"中止 · "+state["reason"]+" · "+state["text"],stop=True)
                    return
                if len(samples)<3:
                    job["due"] = time.monotonic()+.14
                    return
                job.pop("z_samples")
                self.state.add_log(name+" · 三轮核对 · "+state["text"])
            job["check"] = None
        if job.get("grip_stage")'''),
('                    self.vision.mark_route_hover(job["cell"], job["hover"])','                    self.vision.mark_route_hover(job["cell"], job["hover"])\n                    self._watch(job.get("anchor"),"悬停")'),
('        self._send_pose_group(values, duration)\n        if 0 in values:', '''        self._send_pose_group(values, duration)
        if name=="下降并夹取" and verify:
            values = {**values, 5: job["open_jaw"]}
        if 0 in values:'''),
('            if name in ("张开夹爪","下降前") and not bad','            if name in ("张开夹爪","下降前","下降并夹取") and not bad'),
('            events = []\n            if trial','''            issue = hold_guard.warning(p for _,p in self.last_recording)
            if issue:
                raise ValueError(issue)
            events = []
            if trial'''),
('                points = teach_motion.continuous_plan(self.last_recording, float(speed))','''                points = teach_motion.continuous_plan(self.last_recording, float(speed))
            issue = hold_guard.warning(p for _,p in points)
            if issue:
                raise ValueError(issue)
            self._watch()'''),
('                    duration = teach_motion.approach_ms(measured, start)','''                    issue = hold_guard.warning([measured, start])
                    if issue:
                        raise ValueError(issue)
                    duration = teach_motion.approach_ms(measured, start)'''),
('                self.state.add_log("起点核对通过，实测减目标 P · " + report)','''                check = hold_guard.metrics(target,[measured])
                if check["reason"]:
                    self._cancel_playback(check["reason"]+" · "+check["text"])
                    return
                self.state.add_log("起点核对通过，实测减目标 P · " + report)'''),
('            self.playback = None\n            with self.state.lock:\n                self.state.playing = False','            self.playback = None\n            self._watch(target,"复现终点",.15)\n            with self.state.lock:\n                self.state.playing = False'),
])
edit("twin_ui/app.js",[
('!state.hasRecording || state.teaching || visionBusy);','!state.hasRecording || state.teaching || visionBusy || !!data.low_warning);'),
('  const closedLoopOn = Boolean(data.settings && data.settings.closed_loop);','''  if(!state.playing && !state.teaching && data.low_warning) $("#teachHint").textContent=data.low_warning;
  const hold=$("#holdInfo");
  hold.hidden=!data.hold_info;
  hold.textContent=data.hold_info?.text||"";
  hold.style.color=data.hold_info?.reason?"#ffbd78":"#64dfcc";
  const closedLoopOn = Boolean(data.settings && data.settings.closed_loop);''')])
edit("twin_ui/index.html",[
('        <span class="teach-hint" id="teachHint">','        <span id="holdInfo" role="status" style="flex:1 0 100%;font-size:12px;line-height:1.6" hidden></span>\n        <span class="teach-hint" id="teachHint">'),
('怎样标记指尖？</summary><p>', '怎样标记指尖？</summary><p>顶视自动匹配夹爪外形，粉圈为估计位置。只作观察，不能用于自动微调。未匹配时可手动标点。</p><p>'),
('<script src="/live_pair.js">','<script src="/jaw_shape.js"></script>\n<script src="/live_pair.js">')])
