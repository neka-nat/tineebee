"""Feet (x4), propeller tool and motor-fit test ring."""
from params import *; from cadlib import *; import frame
def foot(k,x=0,y=0,B='Foot',slot_deg=0):
    """Cap on the lower end of a motor; the slot lets the leads out. Prints standing on its flat bottom."""
    z0=FOOT_Z0; od=BORE+2*T
    k.cyl(x,y,z0,FOOT_H,od,'new',body=B,name='FootBody')
    k.cyl(x,y,z0+T_FLOOR,FOOT_H,BORE,'cut',targets=[B],name='FootBore')
    k.cyl(x,y,z0-1,3,4.0,'cut',targets=[B],name='FootHole')
    # three ledges carry the motor and keep 3 mm free for the leads; above them crush ribs
    for i in range(3):
        a=math.radians(slot_deg+60+120*i); ca,sa=math.cos(a),math.sin(a)
        k.web((x+2.9*ca,y+2.9*sa),(x+(BORE/2+.3)*ca,y+(BORE/2+.3)*sa),1.0,z0+.2,Z_MBOT-z0-.2,'join',targets=[B],name='Ledge')
        k.web((x+RIB_D/2*ca,y+RIB_D/2*sa),(x+(BORE/2+.3)*ca,y+(BORE/2+.3)*sa),0.6,Z_MBOT-.3,z0+FOOT_H-.7-Z_MBOT+.3,'join',targets=[B],name='FRib')
    a=math.radians(slot_deg); k.web((x+1.5*math.cos(a),y+1.5*math.sin(a)),(x+8*math.cos(a),y+8*math.sin(a)),3.4,z0+T_FLOOR,20,'cut',targets=[B],name='LeadSlot')
    return B
def tool(k,x=0,y=0,z=0,B='PropTool'):
    """Fork: slide the thin tip under the propeller hub, then twist."""
    pts=[(-4.5,0),(4.5,0),(4.5,14),(3.6,16),(1.35,16),(1.35,6.5),(0,5.4),(-1.35,6.5),(-1.35,16),(-3.6,16),(-4.5,14)]
    k.poly([(x+a,y+b) for a,b in pts],z,2.4,'new',body=B,name='Fork')
    k.box(x-4.5,x+4.5,y-32,y+.5,z,z+2.4,'join',targets=[B],name='Handle')
    # wedge: 0.8 mm at the tip, 2.4 mm at the root of the fork
    k.poly([(5.5,.0+z+2.4),(5.5,z+3),(17,z+3),(17,z+.8),(13.5,z+.8)],0,20,'cut',targets=[B],name='Wedge',plane={"origin":[x-10,y,0],"x_dir":[0,1,0],"y_dir":[0,0,1]})
    k.cyl(x,y-28,z-1,5,3.2,'cut',targets=[B],name='KeyHole')
    return B
def gauge(k,x=0,y=0,B='FitTest'):
    """One motor sleeve exactly as in the frame, to check the press fit before printing the frame."""
    k.cyl(x,y,0,H_SLEEVE,BORE+2*T,'new',body=B,name='GBody'); frame.sleeve_cut(k,B,x,y)
    frame.ribs(k,B,x,y,0.6,Z_MTOP-1.2,phase=30); k.box(x+BORE/2+.2,x+14,y-3,y+3,0,1.2,'join',targets=[B],name='GTab'); return B
