"""Belly: battery tray, flow-sensor roof and the four posts that clamp the board. One print, floor on the bed."""
from params import *; from cadlib import *
POST_D, PILOT_D = 4.6, 1.7
Z_POST0 = -7.6                        # start of the full-diameter post
Z_ROOF0, ROOF_T = -7.7, 1.0            # flow-sensor roof (sensor is taped to its underside)
def gable(k,body,x0,x1,z0,zt,plane,depth,name):
    """Window with a 45 degree gable, so that it prints without support."""
    w=(x1-x0)/2; zs=max(z0+.2,zt-w); xm=(x0+x1)/2; pk=min(w,zt-zs)
    k.poly([(x0,z0),(x1,z0),(x1,zs),(xm+w-pk,zs+pk),(xm-w+pk,zs+pk),(x0,zs)],0,depth,'cut',targets=[body],name=name,plane=plane)
def build(k,B='Belly'):
    z0=Z_FLOOR; hw=BAY_HW; ho=hw+T; po=POCKET_HW+T
    # ---- floor of the battery bay
    k.box(0,ho,BAY_Y0-T*0,BAY_Y1+T,z0,z0+T_FLOOR,'new',body=B,name='Floor')
    # windows in the floor (right half, mirrored later): hexagons with 45 deg ends
    for y0,y1 in((-20.0,-9.6),(-6.6,3.8),(6.8,14.2)):
        c=1.5; k.poly([(-1,y0),(hw-3.0-c,y0),(hw-3.0,y0+c),(hw-3.0,y1-c),(hw-3.0-c,y1),(-1,y1)],z0-1,3,'cut',targets=[B],name='FloorWin')
    # ---- battery side wall with a retaining lip on top
    zl=Z_BTOP; k.poly([(hw,z0),(ho,z0),(ho,zl),(hw-.7,zl),(hw-.7,zl-.25),(hw,zl-.95)],0,BAY_Y1+T-BAY_Y0,'join',targets=[B],name='Wall',plane={"origin":[0,BAY_Y1+T,0],"x_dir":[1,0,0],"y_dir":[0,0,1]})
    pl={"origin":[hw-2,0,0],"x_dir":[0,1,0],"y_dir":[0,0,1]}     # +x normal
    for i in range(5):
        c=[-37.6,-29.0,-10.6,-1.0,8.6][i]; w=[6.6,6.6,7.4,7.4,7.4][i]
        gable(k,B,c-w/2,c+w/2,z0+1.6,z0+7.0,pl,4,'WallWin')
    # wall between battery and sensor
    k.box(0,po,BAY_Y1,BAY_Y1+T,z0,Z_ROOF0+ROOF_T,'join',targets=[B],name='Divider')
    k.poly([(-1,z0+1.6),(6.0,z0+1.6),(6.0,z0+3.2),(3.0,z0+6.2),(-1,z0+6.2)],0,4,'cut',targets=[B],name='DivWin',plane={"origin":[0,BAY_Y1+2.5,0],"x_dir":[1,0,0],"y_dir":[0,0,1]})
    # ---- sensor pocket: side and front wall, two roof bars
    y1=POCKET_Y1; zt=Z_ROOF0+ROOF_T
    k.box(POCKET_HW,po,BAY_Y1,y1+T,z0,zt,'join',targets=[B],name='PocketSide'); k.box(0,po,y1,y1+T,z0,zt,'join',targets=[B],name='PocketFront')
    for a,b in((POCKET_Y0-.4,POCKET_Y0+4.2),(HOLE_F[1]-2.4,HOLE_F[1]+2.4)): k.box(0,po,a,b,Z_ROOF0,zt,'join',targets=[B],name='Roof')
    # front wall window, side slot for the plug and the cable
    k.poly([(-1,z0+1.6),(8.0,z0+1.6),(8.0,z0+3.0),(5.4,z0+5.6),(-1,z0+5.6)],0,4,'cut',targets=[B],name='FrontWin',plane={"origin":[0,y1+2.5,0],"x_dir":[1,0,0],"y_dir":[0,0,1]})
    # ---- posts
    for (hx,hy),xw in((HOLE_F,po),(HOLE_R,ho)):
        r=POST_D/2; e=hx+r-xw
        # 45 degree gusset below the post, tapering into the wall
        k.poly([(xw-T*.5,Z_POST0+.6),(hx+r*.7,Z_POST0+.6),(hx+r*.7,Z_POST0-r*.3),(xw,Z_POST0-e),(xw-T*.5,Z_POST0-e)],0,3.0,'join',targets=[B],name='Gusset',plane={"origin":[0,hy+1.5,0],"x_dir":[1,0,0],"y_dir":[0,0,1]})
        k.cyl(hx,hy,Z_POST0,-PCB_T-Z_POST0,POST_D,'join',targets=[B],name='Post')
    # rear post: inner side reaches over the battery edge by 0.5 mm -> 45 degree underside
    hx,hy=HOLE_R; r=POST_D/2
    # ---- latch tongue
    k.box(0,5.0,-46.2,BAY_Y0+1,z0,z0+T_FLOOR,'join',targets=[B],name='Tongue')
    k.poly([(-46.0,z0+.4),(-46.0,z0+T_FLOOR),(-44.3,z0+T_FLOOR+1.7),(-42.35,z0+T_FLOOR+1.7),(-42.15,z0+T_FLOOR),(-42.15,z0+.4)],0,4.0,'join',targets=[B],name='Bump',plane={"origin":[0,0,0],"x_dir":[0,1,0],"y_dir":[0,0,1]})
    k.box(5.0,6.2,-50,-23.0,z0-1,z0+2,'cut',targets=[B],name='TongueSlit')
    # stop at the rear of the floor beside the tongue
    k.box(-5,0,-80,80,-30,5,'cut',targets=[B],name='Half')
    k.c.solid.mirror(bodies=[B],plane='YZ',name='BellyMirror'); k.join(B,[B+' (2)'])
    # right side: slot for the sensor plug, open at the bottom (the sensor goes in from below with its cable attached)
    k.box(POCKET_HW-2,po+3,FLOW_Y-2.9,FLOW_Y+2.9,z0-1,-9.2,'cut',targets=[B],name='CableSlot')
    # right side: relief below the battery connector (0.7 mm clearance to its housing)
    k.box(BAY_HW-1.5,BAY_HW+T+1,-33.4,-23.1,Z_BTOP-.5,Z_BTOP+1,'cut',targets=[B],name='J2Relief')
    # left side: window
    gable(k,B,FLOW_Y-3.4,FLOW_Y+2.0,z0+1.6,-9.2,{"origin":[-POCKET_HW-3,0,0],"x_dir":[0,1,0],"y_dir":[0,0,1]},4,'PocketWin')
    for s in(1,-1):
        for h in(HOLE_F,HOLE_R): k.cyl(s*h[0],h[1],-7.2,8,PILOT_D,'cut',targets=[B],name='Pilot')
    return B
