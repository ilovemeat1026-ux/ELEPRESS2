#!/usr/bin/env python3
"""Smoother wall-camera viewer for the lossy 2.4GHz link. New file; does NOT
touch the existing 8765 panel/stream.

Why this exists: the original /wall/stream is a 640x480 ~16KB/frame (~500KB/s)
multipart MJPEG. On this 2.4GHz link the TCP send queue stands ~300KB deep
(RTT spikes to ~200ms), so the picture buffers then bursts -> occasional
stutter. This server re-encodes each upstream frame smaller (default 400x300
q60, ~218KB/s) and serves every frame as an INDEPENDENT short response with a
long-poll ("after=SEQ"): the browser keeps 2 requests in flight, so a slow
frame is simply skipped instead of stalling the whole stream, and RTT is
hidden by pipelining (no per-frame round trip).

Upstream (read-only): http://127.0.0.1:8765/wall/frame.jpg
"""
import os, io, time, threading, urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT   = int(os.environ.get('PORT', 8771))
CAPFPS = float(os.environ.get('CAPFPS', 30))   # upstream capture/encode rate
W      = int(os.environ.get('W', 400))
H      = int(os.environ.get('H', 300))
Q      = int(os.environ.get('Q', 60))
LPOLL  = float(os.environ.get('LPOLL', 2.0))   # long-poll hold seconds
UP     = os.environ.get('UP', 'http://127.0.0.1:8765/wall/frame.jpg')

_cond = threading.Condition()
_latest = b''
_seq = 0
_ts = 0.0
_up_err = ''


def _encode(src_bytes):
    try:
        import cv2, numpy as np
        img = cv2.imdecode(np.frombuffer(src_bytes, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return None
        img = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)
        ok, enc = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), Q])
        return enc.tobytes() if ok else None
    except Exception:
        try:
            from PIL import Image
            im = Image.open(io.BytesIO(src_bytes)).convert('RGB').resize((W, H))
            b = io.BytesIO(); im.save(b, 'JPEG', quality=Q); return b.getvalue()
        except Exception:
            return None


def _pump():
    global _latest, _seq, _ts, _up_err
    try:
        import cv2; cv2.setNumThreads(2)
    except Exception:
        pass
    period = 1.0 / max(1.0, CAPFPS)
    while True:
        t0 = time.time()
        try:
            with urllib.request.urlopen(UP, timeout=2.0) as r:
                src = r.read()
            out = _encode(src)
            if out:
                with _cond:
                    _latest = out
                    _seq += 1
                    _ts = time.time()
                    _up_err = ''
                    _cond.notify_all()
        except Exception as e:
            _up_err = str(e)[:120]
        dt = time.time() - t0
        if dt < period:
            time.sleep(period - dt)


PAGE = b"""<!doctype html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>wall smooth</title>
<style>html,body{margin:0;background:#111;color:#8f8;font:12px monospace}
#s{position:fixed;top:4px;left:6px;z-index:2;text-shadow:0 0 3px #000}
img{width:100vw;height:auto;display:block}</style></head><body>
<div id=s>connecting...</div><img id=i alt=waiting>
<script>
var seq=0, frames=0, bytes=0, t0=performance.now(), url=null, INFLIGHT=2, live=0;
function tick(){var el=(performance.now()-t0)/1000;
 if(el>0.05)document.getElementById('s').textContent=
  (frames/el).toFixed(1)+' fps  '+((bytes/1024/el)|0)+' KB/s  rtt-q'+live;}
function run(){
  live++;
  fetch('/f.jpg?after='+seq,{cache:'no-store'}).then(function(r){
    if(r.status===204){live--;return {skip:true};}
    var ns=parseInt(r.headers.get('X-Seq')||'0',10);
    return r.arrayBuffer().then(function(b){live--;return {ns:ns,b:b};});
  }).then(function(o){
    if(o.skip){setTimeout(run,120);return;}
    if(o.ns>seq){seq=o.ns;frames++;bytes+=o.b.byteLength;
      var nu=URL.createObjectURL(new Blob([o.b],{type:'image/jpeg'}));
      document.getElementById('i').src=nu; if(url)URL.revokeObjectURL(url); url=nu; tick();}
    run();
  }).catch(function(){live--;setTimeout(run,300);});
}
for(var k=0;k<INFLIGHT;k++) run();
setInterval(tick,500);
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.0'
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype=None, extra=None):
        self.send_response(code)
        if ctype:
            self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store, max-age=0')
        self.send_header('Connection', 'close')
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        if body:
            self.wfile.write(body)

    def do_GET(self):
        raw = self.path
        path, _, query = raw.partition('?')
        if path == '/':
            self._send(200, PAGE % (), 'text/html; charset=utf-8')
        elif path == '/f.jpg':
            after = 0
            if query:
                for kv in query.split('&'):
                    k, _, v = kv.partition('=')
                    if k == 'after':
                        try: after = int(v)
                        except Exception: after = 0
            deadline = time.time() + LPOLL
            with _cond:
                while _seq <= after:
                    left = deadline - time.time()
                    if left <= 0:
                        break
                    _cond.wait(timeout=min(left, 0.2))
                seq = _seq; data = _latest
            if seq <= after or not data:
                self._send(204, b'')
                return
            self._send(200, data, 'image/jpeg', {'X-Seq': str(seq)})
        elif path == '/health':
            with _cond:
                age = time.time() - _ts if _ts else -1
                body = ('{"size":%d,"seq":%d,"age":%.2f,"up_err":"%s","w":%d,"h":%d,"q":%d,"capfps":%g}'
                        % (len(_latest), _seq, age, _up_err, W, H, Q, CAPFPS)).encode()
            self._send(200, body, 'application/json')
        else:
            self.send_error(404)


def main():
    threading.Thread(target=_pump, daemon=True).start()
    srv = ThreadingHTTPServer(('0.0.0.0', PORT), Handler)
    srv.daemon_threads = True
    print('smooth_mjpeg on :%d W=%d H=%d Q=%d CAPFPS=%g LPOLL=%.1f UP=%s'
          % (PORT, W, H, Q, CAPFPS, LPOLL, UP), flush=True)
    srv.serve_forever()


if __name__ == '__main__':
    main()
