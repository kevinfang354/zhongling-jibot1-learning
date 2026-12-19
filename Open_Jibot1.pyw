"""Open or start the local Jibot1 workbench on Windows. Never connect a device on launch."""
import ctypes
from http.client import HTTPConnection, HTTPException
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent
SERVER = ROOT / "twin_server.py"
LOG = ROOT / "logs" / "local_start.log"
HOST, PORT = "127.0.0.1", 8765
URL = f"http://{HOST}:{PORT}/"


def status():
    # Direct loopback, even when a VPN or proxy is configured.
    # Windows can take slightly over 2 s to return WSAECONNREFUSED (10061).
    conn = HTTPConnection(HOST, PORT, timeout=5)
    try:
        conn.request("GET", "/")
        res = conn.getresponse()
        if not res.getheader("Server", "").startswith("JibotTwin/"):
            raise RuntimeError(f"端口 {PORT} 被其他程序占用，没有关闭或替换它。")
        if res.status == 200 and b"Jibot1 Digital Twin" in res.read(16384):
            return "ready"
        return "waiting"
    except ConnectionRefusedError:
        return "offline"
    except (HTTPException, OSError):
        return "waiting"
    finally:
        conn.close()


def ensure_running():
    state = status()
    if state == "ready":
        return "existing"
    child = None
    if state == "offline":
        if not SERVER.is_file():
            raise FileNotFoundError(f"找不到工作台文件 {SERVER}")
        LOG.parent.mkdir(exist_ok=True)
        with LOG.open("ab") as out:
            out.write(time.strftime("\n[%Y-%m-%d %H:%M:%S] Starting Jibot1\n").encode())
            out.flush()
            child = subprocess.Popen(
                [str(Path(sys.executable).with_name("python.exe")), "-B", "-u",
                 str(SERVER), "--offline", "--no-browser", "--port", str(PORT)],
                cwd=ROOT, stdin=subprocess.DEVNULL, stdout=out, stderr=out,
                creationflags=subprocess.CREATE_NO_WINDOW)
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline:
        time.sleep(.35)
        if status() == "ready":
            return "started" if child else "existing"
        if child and child.poll() is not None:
            raise RuntimeError(f"服务启动失败。请检查日志文件\n{LOG}")
    raise RuntimeError(f"本地服务暂未就绪。请稍后重试。\n{URL}\n{LOG}")


def main():
    # Repeated clicks during startup should neither start another instance nor take over the port.
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel.CreateMutexW.restype = ctypes.c_void_p
    kernel.CreateMutexW.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_wchar_p]
    kernel.CloseHandle.argtypes = [ctypes.c_void_p]
    handle = kernel.CreateMutexW(None, False, r"Local\Jibot1Open8765")
    if not handle:
        raise ctypes.WinError(ctypes.get_last_error())
    try:
        if ctypes.get_last_error() == 183:
            return
        result = ensure_running()
        if "--no-browser" in sys.argv:
            print(result, URL)
        else:
            os.startfile(URL)
    finally:
        kernel.CloseHandle(handle)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        if "--no-browser" in sys.argv:
            raise
        ctypes.windll.user32.MessageBoxW(None, str(exc), "Jibot1 工作台", 0x10)
        sys.exit(1)

