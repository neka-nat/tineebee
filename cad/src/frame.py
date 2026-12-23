import sys, math, time, json
from params import *; from cadlib import *
def ring(k,body,x,y,phase):
    """Guard ring with gabled windows; phase = angle (deg) of a solid post."""
    c=k.c
    c.solid.cylinder(diameter=f"2*(Ri+t_wall)",height="h_ring",base=[x,y,0],operation="new",body_name=body,name=body+'_wall')
    c.solid.cylinder(diameter="2*Ri",height=H_RING+2,base=[x,y,-1],operation="cut",targets=[body],name=body+'_bore')
    a=math.radians(phase+180/N_WIN); ux,uy=math.cos(a),math.sin(a)
    pl={"origin":[x+ux*(RI-2.5),y+uy*(RI-2.5),0],"x_dir":[-uy,ux,0],"y_dir":[0,0,1]}
    h=W_WIN/2
    k.poly([(-h,Z_WIN0),(h,Z_WIN0),(h,Z_WINV),(0,Z_WINV+h),(-h,Z_WINV)],0,6,'cut',targets=[body],name=body+'_win',plane=pl)
    c.solid.pattern.circular(features=[f'{body}_win{k.n}'],axis={"origin":[x,y,0],"dir":[0,0,1]},count=N_WIN,name=body+'_wins')
def sleeve(k,body,x,y):
    k.cyl(x,y,0,"h_sleeve","bore+2*t_wall",'join',targets=[body],name='Sleeve')
def sleeve_cut(k,body,x,y):
    k.cyl(x,y,-1,Z_CONE+1.01,BORE,"cut",targets=[body],name="Bore")
    k.c.solid.cone(diameter=BORE,top_diameter=LIP_D,height=(BORE-LIP_D)/2,base=[x,y,Z_CONE],operation='cut',targets=[body],name=k._nm('Seat'))      # 45 degree seat for the motor face
    if H_SLEEVE>Z_CONE+(BORE-LIP_D)/2: k.cyl(x,y,Z_CONE+.1,3,LIP_D,'cut',targets=[body],name='Lip')
def ribs(k,body,x,y,z0,h,phase=0,n=6,bore=BORE,rib=RIB_D,t=1.0):
    """Crush ribs: narrow strips that reduce the bore to rib diameter."""
    for i in range(n):
        a=math.radians(phase+i*360/n); r0=rib/2; r1=bore/2+0.3
        k.web((x+r0*math.cos(a),y+r0*math.sin(a)),(x+r1*math.cos(a),y+r1*math.sin(a)),0.5,z0,h,'join',targets=[body],name='Rib')
def build(d):
    """Right half first (light skeleton, then the two rings), mirrored at the end."""
    k=K(d); c=k.c
    for n,e in dict(Ri=f"{RI} mm",t_wall=f"{T} mm",h_ring=f"{H_RING} mm",bore=f"{BORE} mm",h_sleeve=f"{H_SLEEVE} mm").items(): c.parameters.add(name=n,expression=e)
    fx,fy=MOTORS['FR']; rx,ry=MOTORS['RR']; hf,hr=HOLE_F,HOLE_R; F=['Frame']
    ang=lambda x,y,h: math.degrees(math.atan2(h[1]-y,-math.sqrt((RI+T/2)**2-(h[1]-y)**2)))      # direction in which a cross member meets the ring
    pf,pr=ang(fx,fy,hf),ang(rx,ry,hr)
    # ---- skeleton of the right half
    k.web((-0.6,YC),(AX,YC),SIDE_T,0,SIDE_H,'new',body='Frame',name='Mid')
    k.web(hf,hr,SIDE_T,0,SIDE_H,'join',targets=F,name='Side')
    for (x,y),h,ph in(((fx,fy),hf,pf),((rx,ry),hr,pr)):
        k.web(h,(-0.6,h[1]),CROSS_T,0,CROSS_H,'join',targets=F,name='Cross')
        k.cyl(h[0],h[1],0,ARM_H,BOSS_D,'join',targets=F,name='Boss')
        dx,dy=h[0]-x,h[1]-y; L=math.hypot(dx,dy); r0=BORE/2+T*.4
        k.web((x+dx/L*r0,y+dy/L*r0),h,ARM_T,0,ARM_H,'join',targets=F,name='Arm')
        sleeve(k,'Frame',x,y)
        for da in(90,180,270):
            a=math.radians(ph+da); r1=RI+T*.5
            k.web((x+r0*math.cos(a),y+r0*math.sin(a)),(x+r1*math.cos(a),y+r1*math.sin(a)),SPOKE_T,0,SPOKE_H,'join',targets=F,name='Spoke')
    # ---- camera pocket (right half)
    wi,wo=CAM_W/2+.15,CAM_W/2+.15+T; yb,yf=CAM_Y0,CAM_Y0+CAM_DEPTH; zt=CAM_Z0+CAM_W+.2
    k.box(wi,wo,hf[1],yf+T,0,CROSS_H,'join',targets=F,name='CamLow'); k.box(wi,wo,yb-T,yf+T,0,zt+T,'join',targets=F,name='CamSide')
    k.box(3.8,wo,yb-T,yb,0,zt+T,'join',targets=F,name='CamBack'); k.box(-0.6,wo,yb-T,yf+T,zt,zt+T,'join',targets=F,name='CamTop')
    k.box(-0.6,wo,yf,yf+T,0,zt+T,'join',targets=F,name='CamFront')
    xr=fx-math.sqrt(RI**2-(yf-fy)**2); k.web((wo-.2,yf),(xr-.2,yf),T,0,SPOKE_H,'join',targets=F,name='CamTie')
    zc=CAM_Z0+CAM_W/2; r=CAM_LENS_D/2; pts=[(-8,-1),(r,-1)]+[(r*math.cos(math.radians(a)),zc+r*math.sin(math.radians(a))) for a in range(0,91,6)]+[(-8,zc+r)]
    k.poly(pts,0,T+1.0,'cut',targets=F,name='Lens',plane={"origin":[0,yf+T+.5,0],"x_dir":[1,0,0],"y_dir":[0,0,1]})   # lens opening: round at the top, open at the bottom
    k.poly([(wi+.1,CAM_Z0-1.3),(wi+.1,CAM_Z0-.1),(wi-.35,CAM_Z0-.1-.45),(wi-.35,CAM_Z0-.75)],0,1.4,'join',targets=F,name='Snap',plane={"origin":[0,yf-.8,0],"x_dir":[1,0,0],"y_dir":[0,0,1]})   # bump that holds the head from below
    # ---- motor bores with crush ribs, screw seats
    for x,y in((fx,fy),(rx,ry)): sleeve_cut(k,'Frame',x,y); ribs(k,'Frame',x,y,0.6,Z_MTOP-1.2,phase=30)
    for h in(hf,hr): k.cyl(h[0],h[1],-1,10,SCREW_CLR,'cut',targets=F,name='Screw'); k.cyl(h[0],h[1],BOSS_H,10,HEAD_D,'cut',targets=F,name='Head')
    # ---- guard rings
    ring(k,'RingF',fx,fy,pf); ring(k,'RingR',rx,ry,pr)
    k.box(-6.6,6.6,YC-AY-30,YC-AY+12,-1,1.2,'cut',targets=['RingR'],name='UsbRelief')      # room for the USB plug
    k.join('Frame',['RingF','RingR'])
    k.box(-20,0,-80,80,-5,30,'cut',targets=F,name='Half')
    c.solid.mirror(bodies=F,plane='YZ',name='MirrorX'); k.join('Frame',['Frame (2)'])
    return k
