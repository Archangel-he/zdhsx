"""Capture a raw K210 frame through its USB serial port."""
import binascii
import io
import os
import re
import sys
import time
import tkinter as tk
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, ttk

from PIL import Image, ImageTk

try:
    import serial
except ModuleNotFoundError:
    # Reuse the serial package already installed for this workspace, if present.
    sys.path.insert(0, str(Path(os.environ.get("TEMP", ".")) / "zdhsx-serial-deps"))
    import serial
from serial.tools.list_ports import comports


def capture(port):
    with serial.Serial(port, 115200, timeout=1.5, write_timeout=2) as link:
        entered = False

        def run(code):
            link.write(("print('@@',end='');" + code).encode() + b"\x04")
            data = link.read_until(b"\x04")
            error = link.read_until(b"\x04")
            prompt = link.read_until(b">")
            marker = data.find(b"OK@@")
            if marker < 0 or not data.endswith(b"\x04") or error != b"\x04" or not prompt.endswith(b">"):
                detail = error.rstrip(b"\x04").decode("utf-8", "replace").strip()
                raise RuntimeError(detail or "K210 串口响应不完整")
            return data[marker + 4:-1].strip()

        try:
            for _ in range(3):
                link.write(b"\x02\r\x03\x03\x03")
                time.sleep(0.65)
                link.reset_input_buffer()
                link.write(b"\x01")
                if b"raw REPL" in link.read_until(b"raw REPL; CTRL-B to exit\r\n>"):
                    entered = True
                    break
            if not entered:
                raise RuntimeError("板子没有响应。请确认是 K210 串口，按 RESET 后等画面出现再拍。")
            if b"kendryte-k210" not in run("import os;print(os.uname())"):
                link.write(b"\x02")
                entered = False
                raise RuntimeError("这个串口没有识别为 K210")
            size = int(run("import sensor,ubinascii; im=sensor.snapshot();"
                           "jpg=bytes(im.compress(quality=90));print(len(jpg))"))
            if not 0 < size < 150000:
                raise RuntimeError("照片长度异常")
            chunks = []
            for start in range(0, size, 320):
                end = min(size, start + 320)
                chunk = binascii.unhexlify(run(f"print(ubinascii.hexlify(jpg[{start}:{end}]).decode())"))
                if len(chunk) != end - start:
                    raise RuntimeError("照片传输不完整")
                chunks.append(chunk)
            jpeg = b"".join(chunks)
            with Image.open(io.BytesIO(jpeg)) as img:
                img.verify()
            return jpeg
        finally:
            if entered and link.is_open:
                link.write(b"\x02\rimport machine; machine.reset()\r\n")


def photo_name(value, taken_at):
    name = value.strip()
    if not name:
        return taken_at.strftime("%Y%m%d_%H%M%S_%f") + ".jpg"
    if (re.search(r'[<>:"/\\|?*\x00-\x1f]', name) or name.endswith(".")
            or name.split(".")[0].upper() in {"CON", "PRN", "AUX", "NUL",
                 *(f"COM{i}" for i in range(1, 10)), *(f"LPT{i}" for i in range(1, 10))}):
        raise ValueError("文件名含 Windows 不支持的字符或保留名称。")
    return name if name.lower().endswith((".jpg", ".jpeg")) else name + ".jpg"


def save_photo(folder, name, data):
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / name
    candidate = path
    number = 2
    while True:
        try:
            with candidate.open("xb") as out:
                out.write(data)
            return candidate
        except FileExistsError:
            candidate = path.with_stem(f"{path.stem}_{number}")
            number += 1


class CameraApp:
    def __init__(self, root):
        self.root = root
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.job = None
        self.preview = None
        self.folder = Path(__file__).resolve().parents[1] / "docs" / "lane-samples"
        root.title("K210 场地拍照")
        root.minsize(620, 520)
        root.protocol("WM_DELETE_WINDOW", self.close)
        page = ttk.Frame(root, padding=18)
        page.pack(fill="both", expand=True)
        ttk.Label(page, text="K210 场地拍照", font=("Microsoft YaHei UI", 18, "bold")).pack(anchor="w")
        ttk.Label(page, text="接上 Type-C，等相机画面出现。小车保持静止，拍完相机会自动重启。",
                  wraplength=580).pack(anchor="w", pady=(5, 14))
        row = ttk.Frame(page)
        row.pack(fill="x")
        ttk.Label(row, text="串口").pack(side="left")
        self.port = ttk.Combobox(row, state="readonly", width=15)
        self.port.pack(side="left", padx=6)
        self.refresh = ttk.Button(row, text="刷新", command=self.refresh_ports)
        self.refresh.pack(side="left")
        self.button = ttk.Button(row, text="拍照并保存", command=self.take)
        self.button.pack(side="left", padx=(14, 0))
        row = ttk.Frame(page)
        row.pack(fill="x", pady=10)
        self.folder_label = ttk.Label(row, text=str(self.folder), wraplength=440)
        self.folder_label.pack(side="left")
        self.choose = ttk.Button(row, text="更换保存目录", command=self.choose_folder)
        self.choose.pack(side="right")
        name_row = ttk.Frame(page)
        name_row.pack(fill="x", pady=(0, 10))
        ttk.Label(name_row, text="照片文件名").pack(side="left")
        self.filename = ttk.Entry(name_row, width=27)
        self.filename.pack(side="left", padx=8)
        self.filename.bind("<Return>", self.take)
        ttk.Label(name_row, text="留空按拍摄时间命名").pack(side="left")
        self.image = ttk.Label(page, text="拍照后在此预览", anchor="center", relief="groove")
        self.image.pack(fill="both", expand=True)
        self.status = ttk.Label(page, wraplength=580)
        self.status.pack(fill="x", pady=(10, 0))
        self.refresh_ports()

    def refresh_ports(self):
        ports = list(comports())
        choices = [p.device for p in ports]
        preferred = [p.device for p in ports if p.vid == 0x1A86]
        self.port["values"] = choices
        if self.port.get() not in choices or len(preferred) == 1:
            self.port.set(preferred[0] if len(preferred) == 1 else "")
        self.status["text"] = "选择 K210 的串口后拍照。"

    def choose_folder(self):
        folder = filedialog.askdirectory()
        if folder:
            self.folder = Path(folder)
            self.folder_label["text"] = folder

    def take(self, event=None):
        port = self.port.get()
        if self.job:
            return
        if not port:
            self.status["text"] = "请先选择 K210 串口。找不到端口时可重新插线，再点刷新。"
            return
        try:
            name = photo_name(self.filename.get(), datetime.now())
        except ValueError as exc:
            self.status["text"] = str(exc)
            return
        self.pending_name = name
        for button in (self.button, self.refresh, self.choose):
            button.state(["disabled"])
        self.status["text"] = f"正在从 {port} 读取照片…"
        self.job = self.pool.submit(capture, port)
        self.root.after(80, self.poll)

    def poll(self):
        if not self.job.done():
            self.root.after(80, self.poll)
            return
        try:
            data = self.job.result()
            path = save_photo(self.folder, self.pending_name, data)
            with Image.open(io.BytesIO(data)) as img:
                scale = min(520 / img.width, 340 / img.height)
                img = img.resize((round(img.width * scale), round(img.height * scale)))
                self.preview = ImageTk.PhotoImage(img)
            self.image.configure(image=self.preview, text="")
            self.status["text"] = f"已保存 {path}。等板上画面恢复后可拍下一张。"
        except Exception as exc:
            self.status["text"] = f"拍照失败：{exc}"
        finally:
            self.job = None
            for button in (self.button, self.refresh, self.choose):
                button.state(["!disabled"])

    def close(self):
        if self.job:
            self.status["text"] = "正在传输照片，请等本次拍摄结束后再关闭。"
            return
        self.pool.shutdown(wait=False)
        self.root.destroy()


if __name__ == "__main__":
    window = tk.Tk()
    CameraApp(window)
    window.mainloop()
