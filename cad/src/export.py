"""Rebuilds the printed parts and the assembly from the dimensions in params.py.
Run it in the cad folder; SolidCraft writes only below the folder it is started in:
  python src/export.py                  all parts and the assembly
  python src/export.py Frame FitTest    only these (Frame Belly Foot PropTool FitTest Assembly)
Writes solidcraft/*.sc, step/*.step, stl/*.stl in the current folder.
Needs: pip install solidcraft==0.62.*"""
import math, os, sys, time
from params import *; from cadlib import *
import belly, dummies, frame, small
OUT = os.getcwd()
PARTS = {'Frame': lambda d, k: frame.build(d), 'Belly': lambda d, k: belly.build(k), 'Foot': lambda d, k: small.foot(k), 'PropTool': lambda d, k: small.tool(k), 'FitTest': lambda d, k: small.gauge(k)}
for q in ('solidcraft', 'step', 'stl'): os.makedirs(os.path.join(OUT, q), exist_ok=True)
for w in sys.argv[1:] or [*PARTS, 'Assembly']:
    t0 = time.time()
    with sc.session() as d:
        k = K(d); f = d.cmd.file
        if w == 'Assembly':          # printed parts and simplified bought parts in one design
            frame.build(d); belly.build(k)
            for n, (x, y) in MOTORS.items():
                tx, ty = {'FL': (-15, 19.6), 'FR': (15, 19.6), 'RL': (-15, -13.6), 'RR': (15, -13.6)}[n]; small.foot(k, x, y, 'Foot_' + n, math.degrees(math.atan2(ty - y, tx - x)))
            dummies.pcb(k); dummies.motors(k); dummies.rest(k); f.save_as(path=os.path.join(OUT, 'solidcraft', 'TineeBee_assembly.sc')); print(w, len(d.measure()['bodies']), 'bodies', round(time.time() - t0, 1), 's'); continue
        PARTS[w](d, k); b = d.measure()['bodies']; assert len(b) == 1 and b[0]['closed'], [x['name'] for x in b]
        f.export_step(path=os.path.join(OUT, 'step', w + '.step')); f.export(path=os.path.join(OUT, 'stl', w + '.stl')); f.save_as(path=os.path.join(OUT, 'solidcraft', w + '.sc'))
        print(w, round(b[0]['volume_mm3'], 1), 'mm3', {q: [round(v, 2) for v in b[0]['bbox'][q]] for q in ('min', 'max')}, round(time.time() - t0, 1), 's')
