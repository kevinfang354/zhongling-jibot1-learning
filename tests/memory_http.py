"""用内存字节流测试现有 HTTP 处理器，不绑定端口、不建立连接。"""
from http.client import HTTPResponse
from io import BytesIO
import json

from twin_server import Handler


class Stream:
    def __init__(self, data):
        self.data = data
        self.output = bytearray()

    def makefile(self, mode, *args):
        assert mode == "rb"
        return BytesIO(self.data)

    def setsockopt(self, *args):
        pass  # StreamRequestHandler.setup 设置 TCP_NODELAY，内存流无此选项。

    def sendall(self, data):
        self.output.extend(data)


def request(path, payload=None):
    body = b"" if payload is None else json.dumps(payload).encode()
    method = "GET" if payload is None else "POST"
    headers = (f"{method} {path} HTTP/1.0\r\nHost: offline\r\n"
               f"Content-Type: application/json\r\nContent-Length: {len(body)}\r\n\r\n")
    stream = Stream(headers.encode("ascii")+body)
    Handler(stream, ("offline", 0), None)
    response = HTTPResponse(Stream(stream.output))
    response.begin()
    return response
