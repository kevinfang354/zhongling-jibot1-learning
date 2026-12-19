"""Turn one Chinese instruction into a safe skill proposal.

The model only names a skill and a colour; coordinates, pulses and code are
rejected by ``validate_proposal``.  The HTTP endpoint never executes the
proposal — the operator still adopts it, previews, hovers and confirms.
"""

import base64
import json
import os
import time
import urllib.error
import urllib.request

COLORS = ("红色", "黄色", "绿色", "蓝色")
SKILLS = ("pick", "release", "home", "ask", "refuse")
AREA_MARGIN = -0.55

OLLAMA_URL = os.environ.get("VLM_BASE_URL", "http://127.0.0.1:11434").rstrip("/")
OLLAMA_MODEL = os.environ.get("VLM_MODEL", "qwen2.5vl:3b")
VLM_BACKEND = os.environ.get("VLM_BACKEND", "").strip().lower()
VLM_API_KEY = os.environ.get("VLM_API_KEY", "").strip()
VLM_OPENAI_URL = os.environ.get("VLM_OPENAI_URL", "").strip()
DEEPSEEK_KEY = os.environ.get("DEEPSEEK_API_KEY", "").strip()
DEEPSEEK_URL = "https://api.deepseek.com/chat/completions"
DEEPSEEK_MODEL = os.environ.get("DEEPSEEK_MODEL", "deepseek-flash")

SYSTEM_PROMPT = (
    "你是桌面机械臂的指令解析器。只输出一个 JSON 对象，不要输出任何解释或代码。\n"
    "可用技能：\n"
    "1. pick：args.color 必须是 红色/黄色/绿色/蓝色 之一；抓取场景中该颜色唯一、"
    "稳定、且在标定区内的方块。\n"
    "2. release：张开夹爪，放下当前物块。\n"
    "3. home：机械臂回到保存的默认位（只动 000-004）。\n"
    "4. ask：args.question，指令不明确或需要用户确认。\n"
    "5. refuse：args.reason，做不到或场景里没有。\n"
    "输出格式：{\"skill\":\"pick\",\"args\":{\"color\":\"黄色\"},\"say\":\"...\",\"confidence\":0.9}\n"
    "规则：只能使用场景中出现的颜色和以上技能；不要发明坐标、格号、脉冲或代码；"
    "数量不是 1 或不在标定区的颜色不能 pick；不确定时必须 ask。"
)

_status = {"at": 0.0, "value": None}


def _request_json(url, payload, headers, timeout):
    request = urllib.request.Request(
        url, json.dumps(payload).encode("utf-8"), method="POST",
        headers={"Content-Type": "application/json", **headers})
    with urllib.request.urlopen(request, timeout=timeout) as reply:
        return json.load(reply)


def _ollama_models():
    try:
        with urllib.request.urlopen(f"{OLLAMA_URL}/api/tags", timeout=0.8) as reply:
            data = json.load(reply)
    except (urllib.error.URLError, TimeoutError, OSError, ValueError):
        return []
    return [str(item.get("name", "")) for item in data.get("models", [])]


def _model_present(models, name):
    return any(model == name or model.split(":")[0] == name.split(":")[0] for model in models)


def status(force=False):
    """Cached backend availability for the page (no per-poll model call)."""
    now = time.monotonic()
    if not force and _status["value"] is not None and now - _status["at"] < 10:
        return _status["value"]
    models = _ollama_models()
    local = _model_present(models, OLLAMA_MODEL)
    if VLM_BACKEND == "ollama" or (not VLM_BACKEND and local):
        value = {"available": local, "backend": "ollama", "model": OLLAMA_MODEL,
                 "image": True,
                 "detail": "本地 Qwen2.5-VL" if local else "Ollama 在运行，但模型还没拉取"}
    elif VLM_BACKEND == "openai" and VLM_OPENAI_URL and VLM_API_KEY:
        value = {"available": True, "backend": "openai",
                 "model": os.environ.get("VLM_MODEL", ""), "image": True,
                 "detail": "多模态 API"}
    elif DEEPSEEK_KEY:
        value = {"available": True, "backend": "deepseek", "model": DEEPSEEK_MODEL,
                 "image": False, "detail": "DeepSeek 文本 + 场景摘要"}
    else:
        value = {"available": False, "backend": "", "model": "", "image": False,
                 "detail": "未配置：装 Ollama+qwen2.5vl:3b，或设置 DEEPSEEK_API_KEY"}
    _status.update(at=now, value=value)
    return value


def parse_content(content):
    """Accept plain JSON, fenced JSON, or a short sentence around one object."""
    text = (content or "").strip()
    if text.startswith("```"):
        text = text.strip("`")
        if text.lower().startswith("json"):
            text = text[4:]
    start, end = text.find("{"), text.rfind("}")
    if start < 0 or end < start:
        raise ValueError("VLM 没有返回 JSON。")
    try:
        value = json.loads(text[start:end + 1])
    except json.JSONDecodeError as error:
        raise ValueError("VLM 返回的 JSON 无法解析。") from error
    return value


def validate_proposal(proposal, scene):
    """Only scene-known colours/skills survive. Never returns a raw model dict."""
    if not isinstance(proposal, dict):
        raise ValueError("VLM 输出格式错误。")
    skill = proposal.get("skill")
    if skill not in SKILLS:
        raise ValueError("VLM 选择了不支持的技能。")
    args = proposal.get("args") if isinstance(proposal.get("args"), dict) else {}
    say = str(proposal.get("say", "")).strip()[:200]
    try:
        confidence = float(proposal.get("confidence", 0))
    except (TypeError, ValueError):
        confidence = 0.0
    confidence = max(0.0, min(1.0, confidence))
    result = {"skill": skill, "args": {}, "say": say, "confidence": round(confidence, 2)}
    if skill == "pick":
        color = str(args.get("color", "")).strip()
        block = (scene.get("blocks") or {}).get(color)
        if block is None:
            raise ValueError(f"场景里没有{color or '该颜色'}方块。")
        cubes = block.get("cubes") or []
        if block.get("count") != 1 or len(cubes) != 1:
            raise ValueError(f"{color}方块不是唯一，无法确定抓哪个。")
        cube = cubes[0]
        if not cube.get("in_area"):
            raise ValueError(f"{color}方块在四点标定区外。")
        if not (scene.get("area") or {}).get("confirmed"):
            raise ValueError("四点标定还没保存，不能抓取。")
        cell = cube.get("cell")
        if not cell:
            raise ValueError("认不出方块所在格。")
        result["args"] = {"color": color}
        result["cell"] = cell
        if not result["say"]:
            result["say"] = f"抓取{color}方块（{cell}）。"
    elif skill == "ask":
        question = str(args.get("question", "")).strip()[:200]
        if not question:
            question = "请再说明要抓哪个颜色、哪一格。"
        result["args"] = {"question": question}
        result["say"] = result["say"] or question
    elif skill == "refuse":
        reason = str(args.get("reason", "")).strip()[:200]
        result["args"] = {"reason": reason}
        result["say"] = result["say"] or reason or "当前做不到。"
    else:
        result["say"] = result["say"] or ("张开夹爪。" if skill == "release" else "回默认位。")
    return result


def propose(instruction, scene, image_jpeg=None):
    """One blocking model call. Raises ValueError with a user-facing reason."""
    state = status()
    if not state["available"]:
        raise ValueError("VLM 不可用：" + state["detail"])
    user_text = ("用户指令：" + instruction + "\n场景：" +
                 json.dumps(scene, ensure_ascii=False, separators=(",", ":")))
    try:
        if state["backend"] == "ollama":
            message = {"role": "user", "content": user_text}
            if image_jpeg:
                message["images"] = [base64.b64encode(image_jpeg).decode("ascii")]
            payload = {"model": state["model"],
                       "messages": [{"role": "system", "content": SYSTEM_PROMPT}, message],
                       "format": "json", "stream": False, "options": {"temperature": 0}}
            reply = _request_json(f"{OLLAMA_URL}/api/chat", payload, {}, 60)
            content = reply["message"]["content"]
        elif state["backend"] == "openai":
            content_parts = [{"type": "text", "text": user_text}]
            if image_jpeg:
                encoded = base64.b64encode(image_jpeg).decode("ascii")
                content_parts.append({"type": "image_url",
                                      "image_url": {"url": "data:image/jpeg;base64," + encoded}})
            payload = {"model": state["model"], "temperature": 0, "max_tokens": 300,
                       "response_format": {"type": "json_object"},
                       "messages": [{"role": "system", "content": SYSTEM_PROMPT},
                                    {"role": "user", "content": content_parts}]}
            reply = _request_json(VLM_OPENAI_URL, payload,
                                  {"Authorization": f"Bearer {VLM_API_KEY}"}, 45)
            content = reply["choices"][0]["message"]["content"]
        else:
            payload = {"model": state["model"], "temperature": 0, "max_tokens": 300,
                       "messages": [{"role": "system", "content": SYSTEM_PROMPT},
                                    {"role": "user", "content": user_text}]}
            reply = _request_json(DEEPSEEK_URL, payload,
                                  {"Authorization": f"Bearer {DEEPSEEK_KEY}"}, 45)
            content = reply["choices"][0]["message"]["content"]
    except (urllib.error.HTTPError, urllib.error.URLError, TimeoutError, KeyError,
            IndexError, TypeError, ValueError) as error:
        raise ValueError(f"VLM 调用失败：{error}") from error
    return validate_proposal(parse_content(content), scene)
