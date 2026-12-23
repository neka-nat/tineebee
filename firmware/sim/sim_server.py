"""Try the phone page without the aircraft: a simulated TineeBee behind the real page and the real protocol.
  g++ -std=c++17 -O2 -shared -fPIC -pthread -I../tineebee simlib.cpp ../tineebee/flight.cpp ../tineebee/protocol.cpp -o libtineebee.so
  pip install aiohttp numpy pillow ;  python3 sim_server.py   ->  http://localhost:8080  (keys: arrows, w/s, a/d)"""
import asyncio, ctypes, io, os, sys, threading, time
import numpy as np
from aiohttp import web
from PIL import Image
D = os.path.dirname(os.path.abspath(__file__)); PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8080; HOST = sys.argv[2] if len(sys.argv) > 2 else '127.0.0.1'
L = ctypes.CDLL(os.path.join(D, 'libtineebee.so')); L.tb_new.restype = ctypes.c_void_p
for f in ('tb_run', 'tb_bin', 'tb_text', 'tb_json', 'tb_pose', 'tb_push'): getattr(L, f).argtypes = {'tb_run': [ctypes.c_void_p, ctypes.c_double], 'tb_bin': [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int], 'tb_text': [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p, ctypes.c_int], 'tb_json': [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int], 'tb_pose': [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double)], 'tb_push': [ctypes.c_void_p, ctypes.c_double, ctypes.c_double]}[f]
drone = ctypes.c_void_p(L.tb_new()); LOCK = threading.Lock(); lag = 0.0
def pose():
    a = (ctypes.c_double * 6)()
    with LOCK: L.tb_pose(drone, a)
    return list(a)
def physics():
    """Own thread, so that drawing the camera picture never slows the aircraft down."""
    global lag; last = time.perf_counter()
    while True:
        now = time.perf_counter(); d = now - last; last = now
        if d > .5: lag += d - .5; d = .5
        while d > 0:
            with LOCK: L.tb_run(drone, min(d, .01))
            d -= .01
        time.sleep(.004)
W, H = 480, 270; u, v = np.meshgrid((np.arange(W) - W / 2 + .5) / (W * .62), (np.arange(H) - H / 2 + .5) / (W * .62)); RAY = np.stack([np.ones_like(u), -u, -v], -1); RAY /= np.linalg.norm(RAY, axis=-1, keepdims=True)
def view():
    """Simple ray-traced room: wooden floor, rug, walls, window, shelf."""
    x, y, z, r, p, w = pose(); cr, sr, cp, sp, cw, sw = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(w), np.sin(w)
    R = np.array([[cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr], [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr], [-sp, cp * sr, cp * cr]]); d = RAY @ R.T; o = np.array([x + .04, y, z + .01]); best = np.full((H, W), 1e9); img = np.zeros((H, W, 3))
    lo, hi = np.array([-2.0, -2.6, 0.0]), np.array([4.2, 2.6, 2.4])
    for ax in range(3):
        for side, b in ((0, lo[ax]), (1, hi[ax])):
            with np.errstate(divide='ignore', invalid='ignore'): t = (b - o[ax]) / d[..., ax]
            ok = (t > 1e-3) & (t < best); best = np.where(ok, t, best); q = o + d * t[..., None]; a, c = [q[..., i] for i in range(3) if i != ax]
            if ax == 2 and side == 0: k = np.floor(c / .12); s = .93 + .07 * np.sin(k * 12.9898) + .03 * np.sin(a * 40 + k * 7); col = np.stack([176 * s, 132 * s, 88 * s], -1); col[(np.mod(c, .12) < .006)] *= .6; rug = (np.abs(a - 1.6) < .9) & (np.abs(c) < .7); ch = (np.mod(np.floor(a / .15) + np.floor(c / .15), 2) == 0); col[rug & ch] = (70, 96, 128); col[rug & ~ch] = (214, 208, 190)
            elif ax == 2: col = np.full((H, W, 3), 236.0)
            else:
                col = np.full((H, W, 3), 216.0 if ax == 0 else 200.0); col[c < .09] = (246, 244, 238)
                if ax == 0 and side == 1: win = (a > -1.7) & (a < -.3) & (c > .9) & (c < 2.0); col[win] = (170, 208, 236); col[win & ((np.abs(a + 1.0) < .02) | (np.abs(c - 1.45) < .02))] = (250, 250, 250); sh = (a > .4) & (a < 1.7) & (c < 1.5); col[sh] = (126, 92, 62); bk = sh & (np.mod(c, .36) > .05) & (np.mod(c, .36) < .29); h = np.floor(a / .055); col[bk] = np.stack([110 + 90 * np.sin(h * 3.1), 120 + 60 * np.sin(h * 5.3 + 1), 110 + 80 * np.sin(h * 1.7 + 2)], -1)[bk]
            fade = np.clip(1.08 - t * .07, .5, 1)[..., None]; img = np.where(ok[..., None], np.nan_to_num(col * fade), img)
    b = io.BytesIO(); Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)).save(b, 'JPEG', quality=80); return b.getvalue()
async def page(_): return web.FileResponse(os.path.join(D, '..', 'ui', 'index.html'))
async def ws(req):
    s = web.WebSocketResponse(); await s.prepare(req); out = ctypes.create_string_buffer(1024)
    async for m in s:
        if m.type == web.WSMsgType.BINARY:
            with LOCK: L.tb_bin(drone, m.data, len(m.data)); n = L.tb_json(drone, out, 1024)
            if len(m.data) == 8 and m.data[6] % 3 == 0: await s.send_str(out.raw[:n].decode())
        elif m.type == web.WSMsgType.TEXT:
            b = m.data.encode()
            with LOCK: n = L.tb_text(drone, b, len(b), out, 1024)
            if n: await s.send_str(out.raw[:n].decode())
    return s
async def push(req):
    with LOCK: L.tb_push(drone, float(req.query.get('x', 0)), float(req.query.get('y', 0)))
    return web.json_response(pose() + [lag])
async def stream(req):
    r = web.StreamResponse(headers={'Content-Type': 'multipart/x-mixed-replace;boundary=tbf'}); await r.prepare(req)
    while True:
        t = time.time(); j = await asyncio.to_thread(view); await r.write(b'--tbf\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(j) + j + b'\r\n'); await asyncio.sleep(max(.01, .08 - (time.time() - t)))
async def main():
    threading.Thread(target=physics, daemon=True).start(); a = web.Application(); a.add_routes([web.get('/push', push), web.get('/{x:.*}', page)]); b = web.Application(); b.add_routes([web.get('/stream', stream)]); c = web.Application(); c.add_routes([web.get('/ws', ws)])
    for app, p in ((a, PORT), (b, PORT + 1), (c, PORT + 2)): r = web.AppRunner(app); await r.setup(); await web.TCPSite(r, HOST, p).start()
    print(f'http://{HOST}:{PORT}', flush=True); await asyncio.Event().wait()
asyncio.run(main())
