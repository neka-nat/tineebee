"""Bought parts as simple bodies in their mounted position (for fit, clearance, mass and pictures)."""
from params import *; from cadlib import *; import json, os
HERE=os.path.dirname(os.path.abspath(__file__))
Z_TAPE=-7.7-1.0      # back of the sensor board (1 mm foam tape under the roof at z=-7.7)
def pcb(k,B='PCB'):
    r=1.5; k.box(-PCB_W/2,PCB_W/2,-PCB_L/2,PCB_L/2,-PCB_T,0,'new',body=B,name='Board')
    for s in(1,-1):
        for h in(HOLE_F,HOLE_R): k.cyl(s*h[0],h[1],-2,3,2.2,'cut',targets=[B],name='BH')
    P=json.load(open(HERE+'/pcb_parts.json')); names=[]
    big=[n for n in P if P[n]['z'][0]<-1.5 or n in('J1','SW1')]          # everything taller than 0.7 mm
    for n in big:
        q=P[n]; names.append(k.box(q['x'][0],q['x'][1],q['y'][0],q['y'][1],q['z'][0],min(q['z'][1],-PCB_T+.02),'new',body='E_'+n,name='E_'+n))
    return [B]+names
def motors(k):
    o=[]
    for n,(x,y) in MOTORS.items():
        b=k.cyl(x,y,Z_MBOT,MOTOR_L,MOTOR_D,'new',body='Motor_'+n,name='Can'); k.cyl(x,y,Z_MTOP-.1,5.6,1.0,'join',targets=[b],name='Shaft'); o.append(b)
        p=k.cyl(x,y,Z_MTOP+.6,7.0,4.2,'new',body='Prop_'+n,name='Hub'); k.cyl(x,y,Z_MTOP+.6+1.2,5.1,2*PROP_R,'join',targets=[p],name='Disc'); o.append(p)
    return o
def rest(k):
    o=[k.box(-BAT[0]/2,BAT[0]/2,-41.75,-41.75+BAT[1],Z_FLOOR+T_FLOOR,Z_FLOOR+T_FLOOR+BAT[2],'new',body='Battery',name='Battery')]
    zb=Z_TAPE; f=k.box(-10.8,10.8,FLOW_Y-8,FLOW_Y+8,zb-1.2,zb,'new',body='FlowSensor',name='FlowPcb')
    k.box(-4.0-3.6,-4.0+3.6,FLOW_Y-4.2-2.6,FLOW_Y-4.2+2.6,zb-6.5,zb-1.1,'join',targets=[f],name='ToF'); k.box(-4.3-3,-4.3+3,FLOW_Y+2.5-3,FLOW_Y+2.5+3,zb-3.8,zb-1.1,'join',targets=[f],name='FlowChip')
    k.cyl(-4.3,FLOW_Y+2.5,zb-6.5,3,5.2,'join',targets=[f],name='FlowLens'); k.box(6.6,10.8,FLOW_Y+.1-3,FLOW_Y+.1+3,zb-4.1,zb-1.1,'join',targets=[f],name='FlowConn'); o.append(f)
    o.append(k.box(10.81,13.2,FLOW_Y+.1-2.5,FLOW_Y+.1+2.5,zb-4.0,zb-1.3,'new',body='FlowPlug',name='FlowPlug'))
    c=k.box(-4.5,4.5,CAM_Y0+.05,CAM_Y0+2.8,CAM_Z0,CAM_Z0+9,'new',body='Camera',name='CamHead'); k.cyl(0,CAM_Y0+2.7,CAM_Z0+4.5,3.45,8.0,'join',targets=[c],name='CamLens',axis=[0,1,0]); k.box(-3.25,3.25,CAM_Y0+.05,CAM_Y0+.25,-1.9,CAM_Z0+.1,'join',targets=[c],name='CamFlex'); o.append(c)
    P=json.load(open(HERE+'/pcb_parts.json'))
    for j,n in(('J5','FL'),('J8','FR'),('J6','RL'),('J7','RR')):
        q=P[j]; s=1 if q['x'][1]>0 else -1; yc=sum(q['y'])/2; xe=max(abs(q['x'][0]),abs(q['x'][1])); a,b=sorted((s*(xe+.02),s*(xe+3.0))); o.append(k.box(a,b,yc-2.2,yc+2.2,-4.1,-1.0,'new',body='MPlug_'+n,name='MPlug_'+n))
    q=P['J2']; xc=sum(q['x'])/2; o.append(k.box(xc-2.9,xc+2.9,q['y'][0]-5.0,q['y'][0]-.02,-6.3,-1.3,'new',body='BatPlug',name='BatPlug'))
    q=P['J1']; xc=sum(q['x'])/2; o.append(k.box(xc-6.2,xc+6.2,q['y'][0]-22,q['y'][0]-1.0,-2.4-3.25,-2.4+3.25,'new',body='UsbPlug',name='UsbPlug'))
    i=0
    for s in(1,-1):
        for h in(HOLE_F,HOLE_R):
            i+=1; b=k.cyl(s*h[0],h[1],BOSS_H-8,8.01,2.0,'new',body=f'Screw{i}',name='Shank'); k.cyl(s*h[0],h[1],BOSS_H,1.6,3.8,'join',targets=[b],name='SHead'); o.append(b)
    return o
