"""Deploy this checkout's K210 Python files to the CanMV SD card."""
import argparse
import ast
import hashlib
import os
from pathlib import Path
import re
import sys
import tempfile
import time

try:
    import serial
except ModuleNotFoundError:
    sys.path.insert(0, str(Path(tempfile.gettempdir()) / "zdhsx-serial-deps"))
    try:
        import serial
    except ModuleNotFoundError:
        raise SystemExit("缺少 pyserial。请先运行 python -m pip install pyserial。")
from serial.tools.list_ports import comports


def select_port(requested):
    if requested:
        return requested
    ports = [p.device for p in comports() if p.vid == 0x1A86]
    if len(ports) != 1:
        raise RuntimeError(f"需要一个 CH340 串口，当前找到 {ports}。可手动指定 COM 号。")
    return ports[0]


class Board:
    def __init__(self, link):
        self.link = link
        self.ready = False

    def connect(self):
        for _ in range(4):
            self.link.write(b"\x02\r\x03\x03\x03")
            time.sleep(0.7)
            self.link.reset_input_buffer()
            self.link.write(b"\x01")
            response = self.link.read_until(b"raw REPL; CTRL-B to exit\r\n>")
            if b"raw REPL" in response:
                break
        else:
            raise RuntimeError("K210 未响应。按板上 RESET，等画面出现后重试。")
        identity = self.run("import os;print(os.uname());print(os.getcwd())")
        if b"kendryte-k210" not in identity or identity.splitlines()[-1].strip() != b"/sd":
            self.link.write(b"\x02")
            raise RuntimeError("串口没有确认是从 /sd 启动的 K210，停止更新。")
        self.ready = True

    def run(self, code):
        self.link.write(("print('@@',end='');" + code).encode() + b"\x04")
        data = self.link.read_until(b"\x04")
        err = self.link.read_until(b"\x04")
        prompt = self.link.read_until(b">")
        start = data.find(b"OK@@")
        if start < 0 or not data.endswith(b"\x04") or err != b"\x04" or not prompt.endswith(b">"):
            raise RuntimeError(err.rstrip(b"\x04").decode("utf-8", "replace") or "K210 串口响应不完整")
        return data[start + 4:-1].strip()

    def read(self, path):
        self.run(f"f=open({path!r},'rb')")
        out = bytearray()
        while True:
            data = ast.literal_eval(self.run("print(repr(f.read(192)))").decode())
            out.extend(data)
            if len(data) < 192:
                break
        self.run("f.close()")
        return bytes(out)

    def stage(self, path, data):
        self.run(f"f=open({path!r},'wb')")
        for start in range(0, len(data), 192):
            chunk = data[start:start + 192]
            if int(self.run(f"print(f.write({chunk!r}))")) != len(chunk):
                raise RuntimeError(f"{path} 写入不完整")
        self.run("f.close()")

    def digest(self, path):
        supports_hash = self.run("exec('try:\\n import uhashlib,ubinascii\\n print(1)\\nexcept ImportError:\\n print(0)')") == b"1"
        if supports_hash:
            code = (f"f=open({path!r},'rb')\nh=uhashlib.sha256()\nwhile True:\n"
                    " b=f.read(1024)\n if not b: break\n h.update(b)\nf.close()\n"
                    "print(ubinascii.hexlify(h.digest()).decode())")
            return self.run(f"exec({code!r})").decode()
        return checksum(self.read(path))

    def restart(self):
        self.link.write(b"\x02\rimport machine; machine.reset()\r\n")

    def vision_started(self):
        self.link.timeout = 0.25
        end = time.monotonic() + 18
        data = b""
        while time.monotonic() < end:
            data = (data + self.link.read(512))[-8192:]
            if re.search(rb"seq=\d+ sign=", data):
                return True
            if b"Traceback" in data:
                raise RuntimeError(data.decode("utf-8", "replace"))
        return False


def checksum(data):
    return hashlib.sha256(data).hexdigest()


def deploy(board, sources):
    directory = ast.literal_eval(board.run("print(repr(os.listdir('/sd')))").decode())
    suffix = str(time.time_ns())
    pending = []
    for name, data in sources:
        path = "/sd/" + name
        if name in directory and board.digest(path) == checksum(data):
            print(f"已一致  {name}", flush=True)
            continue
        pending.append((name, path, path + ".upload-" + suffix, data))

    if not pending:
        return
    backup = Path(tempfile.mkdtemp(prefix="zdhsx-k210-backup-"))
    print(f"旧文件备份到 {backup}", flush=True)
    for name, path, staged, data in pending:
        if name in directory:
            (backup / name).write_bytes(board.read(path))
        board.stage(staged, data)
        if board.digest(staged) != checksum(data):
            raise RuntimeError(f"{name} 临时文件校验失败")
    updated = []
    try:
        for name, path, staged, data in pending:
            updated.append((name, path))
            board.run(f"os.rename({staged!r},{path!r})")
            if board.digest(path) != checksum(data):
                raise RuntimeError(f"{name} 读回校验失败")
            print(f"写入并校验  {name}", flush=True)
    except Exception:
        for name, path in reversed(updated):
            old = backup / name
            try:
                if old.exists():
                    recovery = path + ".restore-" + suffix
                    board.stage(recovery, old.read_bytes())
                    board.run(f"os.rename({recovery!r},{path!r})")
                else:
                    remove = f"try:\n os.remove({path!r})\nexcept OSError:\n pass"
                    board.run(f"exec({remove!r})")
            except Exception as error:
                print(f"恢复 {name} 失败：{error}。备份在 {backup}", file=sys.stderr)
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", help="例如 COM13，默认自动选 CH340")
    parser.add_argument("--check", action="store_true", help="只核对板上文件，不写入")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1] / "K210"
    paths = sorted(root.glob("*.py"), key=lambda p: (p.name == "main.py", p.name))
    if not any(p.name == "main.py" for p in paths):
        raise RuntimeError("找不到 K210/main.py")
    sources = [(p.name, p.read_bytes()) for p in paths]
    for name, data in sources:
        compile(data, name, "exec")
    port = select_port(args.port)
    print(f"连接 {port}，程序来源 {root}", flush=True)
    with serial.Serial(port, 115200, timeout=2, write_timeout=3) as link:
        board = Board(link)
        try:
            board.connect()
            if args.check:
                names = ast.literal_eval(board.run("print(repr(os.listdir('/sd')))").decode())
                for name, data in sources:
                    same = name in names and board.digest("/sd/" + name) == checksum(data)
                    print(f"{'一致' if same else '不同'}  {name}", flush=True)
            else:
                deploy(board, sources)
        finally:
            if board.ready:
                board.restart()
        if board.vision_started():
            print("重启后已收到视觉输出。")
        else:
            print("未收到重启后的视觉日志，请检查板上屏幕。", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (RuntimeError, OSError, ValueError, SyntaxError) as error:
        print(f"操作失败：{error}", file=sys.stderr)
        sys.exit(1)
