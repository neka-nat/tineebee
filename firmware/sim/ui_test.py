"""Drives the real phone page in Chrome (touch events) against the simulated aircraft and checks what happens."""
import json, sys, time, urllib.request
from playwright.sync_api import sync_playwright
U = sys.argv[1]; OUT = sys.argv[2]; bad = 0
def pose(): return json.load(urllib.request.urlopen(U + '/push'))
def ck(n, ok, info=''):
    global bad; print('PASS' if ok else 'FAIL', n, info, flush=True); bad += not ok
with sync_playwright() as p:
    b = p.chromium.launch(channel='chrome'); c = b.new_context(viewport={'width': 844, 'height': 390}, device_scale_factor=2, is_mobile=True, has_touch=True, locale='ja-JP'); g = c.new_page(); err = []; g.on('pageerror', lambda e: err.append(str(e))); g.on('console', lambda m: err.append(m.text) if m.type == 'error' else None)
    cdp = c.new_cdp_session(g)
    def touch(kind, pts): cdp.send('Input.dispatchTouchEvent', {'type': kind, 'touchPoints': [{'x': x, 'y': y, 'id': i} for i, x, y in pts]})
    g.goto(U); g.wait_for_timeout(1500); T = lambda: g.evaluate('T'); ck('page connects', T().get('sim') == 1); ck('video runs', g.evaluate("document.getElementById('video').naturalWidth") > 0); g.screenshot(path=OUT + '/ui_ready.png')
    ck('take-off button enabled', not g.locator('#go').is_disabled()); g.locator('#go').tap(); g.wait_for_timeout(5000); t = T(); ck('take-off by button', t['st'] == 2 and abs(t['h'] - .6) < .12, f"h {t['h']}"); ck('position hold on', t['hold'] == 1); g.screenshot(path=OUT + '/ui_fly.png')
    a = pose(); touch('touchStart', [(1, 700, 290)]); touch('touchMove', [(1, 700, 232)]); g.wait_for_timeout(1500); g.screenshot(path=OUT + '/ui_stick.png'); touch('touchEnd', []); g.wait_for_timeout(1800); d = pose(); ck('right stick up = forward', d[0] - a[0] > .4 and abs(d[1] - a[1]) < .25, f'dx {d[0]-a[0]:.2f} dy {d[1]-a[1]:.2f}')
    a = pose(); touch('touchStart', [(1, 700, 290)]); touch('touchMove', [(1, 758, 290)]); g.wait_for_timeout(1300); touch('touchEnd', []); g.wait_for_timeout(1800); d = pose(); ck('right stick right = right', d[1] - a[1] < -.35, f'dy {d[1]-a[1]:.2f}')
    a = pose(); touch('touchStart', [(1, 140, 290)]); touch('touchMove', [(1, 140, 232)]); g.wait_for_timeout(1000); touch('touchEnd', []); g.wait_for_timeout(1500); d = pose(); ck('left stick up = climb', d[2] - a[2] > .25, f'dz {d[2]-a[2]:.2f}')
    a = pose(); touch('touchStart', [(1, 140, 290)]); touch('touchMove', [(1, 82, 290)]); g.wait_for_timeout(900); touch('touchEnd', []); g.wait_for_timeout(1200); d = pose(); ck('left stick left = turn left', d[5] - a[5] > .6, f'dyaw {d[5]-a[5]:.2f}')
    a = pose(); touch('touchStart', [(1, 140, 290), (2, 700, 290)]); touch('touchMove', [(1, 140, 340), (2, 700, 340)]); g.wait_for_timeout(1000); touch('touchEnd', []); g.wait_for_timeout(1000); d = pose(); ck('two thumbs: down and backwards together', d[2] - a[2] < -.12 and abs(d[0] - a[0]) + abs(d[1] - a[1]) > .15, f'dz {d[2]-a[2]:.2f} moved {abs(d[0]-a[0])+abs(d[1]-a[1]):.2f}')
    g.locator('#gear').tap(); g.wait_for_timeout(600); g.screenshot(path=OUT + '/ui_panel.png'); g.evaluate("(()=>{const e=document.getElementById('spd');e.value=1;e.dispatchEvent(new Event('input'));e.dispatchEvent(new Event('change'))})()"); g.wait_for_timeout(900); ck('speed setting reaches the aircraft', abs(T()['spd'] - 1.0) < .01); g.evaluate("cmd('speed=0.6')")
    g.evaluate("document.getElementById('panel').scrollTo(0,520)"); g.wait_for_timeout(300); g.screenshot(path=OUT + '/ui_panel2.png'); g.locator('#x').evaluate('e=>e.click()'); g.wait_for_timeout(300)
    k = g.locator('#kill').bounding_box(); x, y = k['x'] + 60, k['y'] + 20; touch('touchStart', [(1, x, y)]); g.wait_for_timeout(120); touch('touchEnd', []); g.wait_for_timeout(300); ck('short tap on emergency stop does nothing', T()['st'] == 2)
    g.locator('#go').tap(); g.wait_for_timeout(300); ck('landing starts', T()['st'] == 3); g.wait_for_timeout(6500); ck('landed, motors off', T()['st'] == 0 and T()['ev'] == 5, str(T()['ev']))
    g.wait_for_timeout(1500); g.locator('#go').tap(); g.wait_for_timeout(4000); ck('second take-off', T()['st'] == 2); touch('touchStart', [(1, x, y)]); g.wait_for_timeout(700); touch('touchEnd', []); g.wait_for_timeout(300); ck('emergency stop held 0.4 s', T()['st'] == 0 and T()['ev'] == 4); g.wait_for_timeout(1500)
    # phone locked or another app opened: the page lets go, the aircraft waits and then lands by itself; back on the page everything continues
    hide = lambda h: g.evaluate("h=>{Object.defineProperty(document,'hidden',{value:h,configurable:true});document.dispatchEvent(new Event('visibilitychange'))}", h)
    g.wait_for_timeout(1500); g.locator('#go').tap(); g.wait_for_timeout(5000); up = pose()[2]; hide(True); g.wait_for_timeout(1800); mid = pose()[2]; g.wait_for_timeout(8000); end = pose()[2]; ck('page hidden: hovers first, then lands by itself', up > .45 and mid > .45 and end < .03, f'height {up:.2f} -> {mid:.2f} -> {end:.2f} m')
    hide(False); g.wait_for_timeout(1500); t = T(); ck('page visible again: connected, reason shown', t['st'] == 0 and t['ev'] == 2 and t['pilot'] == 1 and g.evaluate("document.getElementById('off').classList.contains('hide')"), f"event {t['ev']}"); n = T()['pic']; g.wait_for_timeout(1500); ck('video runs again', T()['pic'] != n and g.evaluate("document.getElementById('video').naturalWidth") > 0)
    ck('no script errors', not err, str(err[:3])); s = c.new_page(); s.set_viewport_size({'width': 390, 'height': 844}); s.goto(U); s.wait_for_timeout(1500); s.screenshot(path=OUT + '/ui_portrait.png'); b.close()
print('UI TEST', 'FAILED' if bad else 'PASSED'); sys.exit(bad)
