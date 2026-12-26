"""上位机访问的回环 HTTP 接口。硬件操作均由 FieldService 仲裁。"""
from configparser import Error as ConfigError
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import re
from threading import Lock
from urllib.parse import parse_qs, urlsplit

from radar import RadarError


INDEX = """<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>工创车现场预览</title>
<style>
:root { color-scheme: dark; font: 15px system-ui; }
body { margin: 24px auto; padding: 0 20px; max-width: 1140px; background: #101720; color: #e2eef7; }
h1 { font-size: 26px; } h2 { font-size: 16px; }
.cameras { display: grid; grid-template-columns: repeat(auto-fit,minmax(260px,1fr)); gap: 16px; }
section, pre { padding: 14px 16px; background: #1b2734; border-radius: 8px; }
img { display: block; width: 100%; aspect-ratio: 4 / 3; object-fit: contain; background: #0b1118; }
pre { overflow: auto; white-space: pre-wrap; overflow-wrap: anywhere; }
.recording { display: flex; gap: 10px; align-items: center; flex-wrap: wrap; margin-top: 16px; }
button, a { font: inherit; color: inherit; padding: 7px 11px; } button { cursor: pointer; }
</style>
<h1>工创车现场预览</h1>
<div class="cameras">
  <section><h2>前摄</h2><img id="front" alt="暂无前摄画面"></section>
  <section><h2>夹爪摄像头</h2><img id="hand" alt="暂无夹爪画面"></section>
</div>
<section class="recording" aria-label="取料回放">
  <button type="button" id="start" disabled>开始取料记录</button>
  <button type="button" id="stop" disabled>结束记录</button>
  <a id="download" href="/recording.zip" hidden>下载画面和观测</a>
  <span id="recording" aria-live="polite">未记录</span>
</section>
<pre id="status" aria-live="off">正在读取现场服务状态</pre>
<script>
const start = document.getElementById("start");
const stop = document.getElementById("stop");
const recording = document.getElementById("recording");
const download = document.getElementById("download");
let actionPending = false;
let actionError = "";
async function record(action) {
  if (actionPending) return;
  if (action === "start" && !download.hidden && !window.confirm("新记录会覆盖最近一次。是否继续？")) return;
  start.disabled = stop.disabled = actionPending = true;
  actionError = "";
  try {
    const reply = await fetch("/recording/" + action, { method: "POST" });
    if (!reply.ok) actionError = (await reply.text()).trim();
  } catch (_) { actionError = "现场服务连接已中断"; }
  finally { actionPending = false; }
}
start.addEventListener("click", () => record("start"));
stop.addEventListener("click", () => record("stop"));
async function view(name) {
  const image = document.getElementById(name);
  try {
    const reply = await fetch("/" + name + ".jpg", { cache: "no-store" });
    if (!reply.ok) throw new Error();
    const old = image.src;
    image.src = URL.createObjectURL(await reply.blob());
    if (old.startsWith("blob:")) URL.revokeObjectURL(old);
  } catch (_) {
    const old = image.src;
    image.removeAttribute("src");
    if (old.startsWith("blob:")) URL.revokeObjectURL(old);
  }
  setTimeout(() => view(name), 350);
}
async function status() {
  const element = document.getElementById("status");
  try {
    const reply = await fetch("/status", { cache: "no-store" });
    element.textContent = reply.ok ? await reply.text() : "现场服务状态暂不可读";
    if (reply.ok && !actionPending) {
      const data = Object.fromEntries(element.textContent.trim().split(String.fromCharCode(10)).map(line => {
        const equals = line.indexOf("=");
        return [line.slice(0, equals), line.slice(equals + 1)];
      }));
      const mode = data.recording;
      start.disabled = mode === "active";
      stop.disabled = mode !== "active";
      download.hidden = mode !== "ready";
      const label = mode === "active" ? "记录中" : mode === "ready" ? "已结束" : "未记录";
      recording.textContent = actionError || label + " · " + (data.jpeg_count || "0") +
        " 张图像 · " + (data.obs_count || "0") + " 条观测";
    }
  } catch (_) { element.textContent = "现场服务连接已中断"; }
  setTimeout(status, 1000);
}
view("front");
view("hand");
status();
</script>
"""


class FieldError(RuntimeError):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


class FieldServer(ThreadingHTTPServer):
    def __init__(self, address, service):
        if address[0] != "127.0.0.1":
            raise ValueError("现场服务只允许绑定 127.0.0.1")
        self.service = service
        self.downloading = Lock()
        super().__init__(address, FieldHandler)


class FieldHandler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(4)

    def log_message(self, fmt, *args):
        # 页面周期读图，不打印重复请求。
        pass

    def reply(self, content, status=HTTPStatus.OK, media="text/plain; charset=utf-8", headers=None):
        if isinstance(content, str):
            content = content.encode("utf-8")
        try:
            self.send_response(status)
            self.send_header("Content-Type", media)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("X-Frame-Options", "DENY")
            for key, value in (headers or {}).items():
                self.send_header(key, value)
            self.end_headers()
            self.wfile.write(content)
        except OSError:
            # 上位机关闭窗口或取消等待。实体扫描仍由雷达协议退场。
            pass

    def local_request(self):
        port = self.server.server_port
        allowed = (f"127.0.0.1:{port}", f"localhost:{port}")
        host = self.headers.get("Host")
        origin = self.headers.get("Origin")
        if (host not in allowed or self.headers.get("Sec-Fetch-Site") == "cross-site" or
                origin is not None and origin != "http://" + host):
            raise FieldError(HTTPStatus.FORBIDDEN, "只接受本机回环客户端")

    def parameters(self, query, fields):
        args = parse_qs(query, strict_parsing=True, keep_blank_values=True, max_num_fields=len(fields))
        if set(args) != set(fields) or any(len(v) != 1 or not re.fullmatch(r"-?[0-9]{1,5}", v[0])
                                           for v in args.values()):
            raise ValueError("请求参数不完整或格式错误")
        values = []
        for name, (low, high) in fields.items():
            value = int(args[name][0])
            if not low <= value <= high:
                raise ValueError(f"{name} 应在 {low} 到 {high} 之间")
            values.append(value)
        return values

    def body(self, max_size):
        size = self.headers.get("Content-Length", "0")
        if self.headers.get("Transfer-Encoding") or not re.fullmatch("[0-9]{1,7}", size):
            raise ValueError("请求长度无效")
        count = int(size)
        if count > max_size:
            raise FieldError(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, "请求内容过长")
        data = self.rfile.read(count)
        if len(data) != count:
            raise ValueError("请求内容不完整")
        return data

    def route(self, post):
        self.local_request()
        parsed = urlsplit(self.path)
        path, query = parsed.path, parsed.query
        service = self.server.service
        if not post:
            if query:
                raise ValueError("此读取接口无需参数")
            if path == "/":
                self.reply(INDEX, media="text/html; charset=utf-8")
                return
            if path == "/status":
                self.reply(service.status())
                return
            if path in ("/hand.jpg", "/front.jpg"):
                jpeg, headers = service.picture(path[1:-4])
                self.reply(jpeg, media="image/jpeg", headers=headers)
                return
            if path == "/camera":
                content, tag = service.camera_settings()
                self.reply(content, headers={"ETag": tag})
                return
            if path == "/recording.zip":
                if not self.server.downloading.acquire(blocking=False):
                    raise FieldError(HTTPStatus.CONFLICT, "记录正在下载")
                try:
                    archive = service.recording.archive()
                    if archive is None:
                        raise FieldError(HTTPStatus.CONFLICT, "请先结束记录")
                    self.reply(archive, media="application/zip",
                               headers={"Content-Disposition": 'attachment; filename="gx-field-recording.zip"'})
                finally:
                    self.server.downloading.release()
                return
        else:
            if path == "/scan":
                self.body(0)
                zone, = self.parameters(query, {"zone": (1, 2)})
                self.reply(service.scan(zone))
                return
            if path == "/calibrate":
                self.body(0)
                fields = {"zone": (1, 2), "swap": (0, 1), "fx": (0, 1), "fy": (0, 1),
                          "bx": (-2400, 2400), "by": (-2400, 2400)}
                self.reply(service.calibrate(*self.parameters(query, fields)))
                return
            if path == "/camera":
                if query or self.headers.get_content_type() != "text/plain":
                    raise ValueError("相机配置使用 text/plain UTF-8 INI")
                content, tag = service.configure_camera(self.body(16384).decode("utf-8-sig"),
                                                        self.headers.get("If-Match"))
                self.reply(content, headers={"ETag": tag})
                return
            if path in ("/recording/start", "/recording/stop"):
                self.body(0)
                if query:
                    raise ValueError("录制接口无需参数")
                if path.endswith("start"):
                    if not service.recording.start():
                        raise FieldError(HTTPStatus.CONFLICT, "已有正在进行的记录")
                    self.reply("RECORDING active\n")
                else:
                    if not service.recording.stop():
                        raise FieldError(HTTPStatus.CONFLICT, "还没有取料记录")
                    self.reply("RECORDING ready\n")
                return
        raise FieldError(HTTPStatus.NOT_FOUND, "没有此接口")

    def dispatch(self, post):
        try:
            self.route(post)
        except FieldError as exc:
            self.reply(str(exc) + "\n", exc.code)
        except (ConfigError, KeyError, ValueError, RadarError) as exc:
            self.reply(str(exc) + "\n", HTTPStatus.BAD_REQUEST)
        except TimeoutError:
            self.reply("读取请求超时\n", HTTPStatus.REQUEST_TIMEOUT)
        except OSError as exc:
            self.reply(str(exc) + "\n", HTTPStatus.SERVICE_UNAVAILABLE)

    def do_GET(self):
        self.dispatch(False)

    def do_POST(self):
        self.dispatch(True)
