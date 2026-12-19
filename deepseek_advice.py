"""Text-only calibration advice. Model output is presentation data."""

import json
import os
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

MODEL = "deepseek-flash"
ENDPOINT = "https://api.deepseek.com/chat/completions"


def available():
    return bool(os.environ.get("DEEPSEEK_API_KEY", "").strip())


def advise(summary):
    key = os.environ.get("DEEPSEEK_API_KEY", "").strip()
    if not key:
        raise ValueError("启动上位机的环境未配置 DEEPSEEK_API_KEY。")
    prompt = (
        "你是桌面机械臂的标定诊断助手。用中文给出不超过 120 字的两条建议，按优先级解释"
        "下一步应验证哪个格或哪类误差。已知算法用四个格中心共同拟合夹尖位置（仿射）和"
        "夹爪俯角（平面），并给出每点残差；抓取动作来自一条示范路线模板。误差为舵机位置"
        "反算的模型误差，实际夹爪还需要目测验证。不要生成控制指令，不要要求重写策略或"
        "自动执行动作。"
    )
    payload = {
        "model": MODEL,
        "messages": [{"role": "system", "content": prompt},
                     {"role": "user", "content": json.dumps(summary, ensure_ascii=False)}],
        "thinking": {"type": "disabled"}, "max_tokens": 240, "stream": False,
    }
    request = Request(ENDPOINT, json.dumps(payload).encode("utf-8"), method="POST",
                      headers={"Content-Type": "application/json", "Authorization": f"Bearer {key}"})
    try:
        with urlopen(request, timeout=25) as reply:
            response = json.load(reply)
        answer = response["choices"][0]["message"]["content"]
        if not isinstance(answer, str) or not answer.strip():
            raise ValueError("DeepSeek 未返回标定建议。")
        return answer.strip()[:1000]
    except HTTPError as error:
        raise ValueError(f"DeepSeek 请求失败（HTTP {error.code}）。") from error
    except (URLError, TimeoutError, KeyError, IndexError, TypeError, json.JSONDecodeError) as error:
        raise ValueError("DeepSeek 暂不可用，请检查网络或稍后重试。") from error
