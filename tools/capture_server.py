#!/usr/bin/env python3
"""RoboQuest photo collector: live camera preview over the USB cable (no Wi-Fi).

Run:   ~/.platformio/penv/bin/python tools/capture_server.py
Then open http://localhost:8000 in a browser.
Photos are saved in the project's dataset/ folder, one sub-folder per label.
"""
import glob, os, struct, sys, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import serial  # pyserial (already included with PlatformIO)

BAUD = 460800
MAGIC = b"\xa5\x5aIM"
LABELS = ("x", "decoy", "background")
ROOT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "dataset")

lock = threading.Lock()
ser = None
last_jpeg = None


def open_port(port):
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, BAUD, 3
    s.dtr = False   # keep the board out of reset / bootloader mode
    s.rts = False
    s.open()
    time.sleep(2.5)  # the board restarts when the port opens; let it boot
    s.reset_input_buffer()
    return s


def grab():
    """Ask the car for one JPEG frame."""
    global last_jpeg
    with lock:
        ser.reset_input_buffer()
        ser.write(b"c")
        window = b""
        deadline = time.time() + 4
        while time.time() < deadline:
            b = ser.read(1)
            if not b:
                continue
            window = (window + b)[-4:]
            if window == MAGIC:
                (n,) = struct.unpack("<I", ser.read(4))
                if not 0 < n < 200000:
                    return None
                data = ser.read(n)
                if len(data) == n and data[:2] == b"\xff\xd8":
                    last_jpeg = data
                    return data
                return None
    return None


def counts():
    return {l: len(glob.glob(os.path.join(ROOT, l, "*.jpg"))) for l in LABELS}


PAGE = """<!doctype html><html><head><title>RoboQuest photo collector</title>
<style>body{font-family:sans-serif;text-align:center;background:#111;color:#eee}
img{width:640px;max-width:95%;image-rendering:pixelated;border:1px solid #555}
button{font-size:18px;margin:6px;padding:10px 16px}</style></head><body>
<h3>RoboQuest photo collector (USB)</h3>
<img id="v"><p id="st">connecting...</p>
<button onclick="flip('v')">Flip vertical</button>
<button onclick="flip('h')">Mirror horizontal</button><p id="o"></p>
<button onclick="save('x')">Save X &nbsp;(key 1)</button>
<button onclick="save('decoy')">Save decoy &nbsp;(key 2)</button>
<button onclick="save('background')">Save background &nbsp;(key 3)</button>
<p id="n"></p>
<script>
const v=document.getElementById('v'),n=document.getElementById('n'),
      o=document.getElementById('o'),st=document.getElementById('st');
const orient={v:0,h:0};let url=null,frames=0;
function show(){o.textContent='FLIP_VERTICAL = '+orient.v+'    MIRROR_HORIZONTAL = '+orient.h;}
async function flip(k){orient[k]=1-orient[k];await fetch('/orient?v='+orient.v+'&h='+orient.h);show();}
async function tick(){
  try{const r=await fetch('/capture?t='+Date.now());
    if(r.ok){const b=await r.blob();if(url)URL.revokeObjectURL(url);url=URL.createObjectURL(b);
      v.src=url;frames++;st.textContent='live - frame '+frames;}
    else st.textContent='no frame from the car (is the cable connected?)';
  }catch(e){st.textContent='capture_server.py is not running';}
  setTimeout(tick,60);}
async function save(l){const r=await fetch('/save?label='+l);n.textContent=await r.text();}
document.addEventListener('keydown',e=>{if(e.key==='1')save('x');if(e.key==='2')save('decoy');if(e.key==='3')save('background');});
show();tick();
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def reply(self, code, ctype, body):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        if u.path == "/":
            self.reply(200, "text/html", PAGE.encode())
        elif u.path == "/capture":
            data = grab()
            if data:
                self.reply(200, "image/jpeg", data)
            else:
                self.reply(503, "text/plain", b"no frame")
        elif u.path == "/orient":
            code = int(q.get("v", ["0"])[0]) | (int(q.get("h", ["0"])[0]) << 1)
            with lock:
                ser.write(str(code).encode())
            self.reply(200, "text/plain", b"ok")
        elif u.path == "/save":
            label = q.get("label", [""])[0]
            if label in LABELS and last_jpeg:
                d = os.path.join(ROOT, label)
                os.makedirs(d, exist_ok=True)
                with open(os.path.join(d, "%s_%d.jpg" % (label, int(time.time() * 1000))), "wb") as f:
                    f.write(last_jpeg)
            c = counts()
            self.reply(200, "text/plain", ("saved in dataset/   x: %d   decoy: %d   background: %d" % (c["x"], c["decoy"], c["background"])).encode())
        else:
            self.reply(404, "text/plain", b"not found")


def main():
    global ser
    port = sys.argv[1] if len(sys.argv) > 1 else None
    if not port:
        found = sorted(glob.glob("/dev/cu.usbserial*") + glob.glob("/dev/cu.wchusbserial*"))
        if not found:
            sys.exit("No USB serial port found. Plug the cable into the car's ESP32 board and check with: ls /dev/cu.*")
        port = found[0]
    print("Opening", port, "...")
    ser = open_port(port)
    ok = grab() is not None
    print("Camera answered." if ok else "No answer from the car yet. Is the usb_capture program uploaded?")
    print("Open http://localhost:8000   (stop with Ctrl+C)")
    ThreadingHTTPServer(("127.0.0.1", 8000), Handler).serve_forever()


if __name__ == "__main__":
    main()