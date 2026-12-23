import solidcraft as sc, math, time
class K:
    """Small helpers on top of a SolidCraft session."""
    def __init__(s,d): s.d=d; s.c=d.cmd; s.n=0
    def _nm(s,p): s.n+=1; return f'{p}{s.n}'
    def poly(s,pts,z0,h,op='new',body=None,targets=None,name='P',plane=None):
        """Closed polygon in the XY plane (or a given plane), extruded by h along the normal."""
        q=[]
        for a,b in pts:
            if not q or math.hypot(a-q[-1][0],b-q[-1][1])>1e-4: q.append((a,b))
        if math.hypot(q[0][0]-q[-1][0],q[0][1]-q[-1][1])<1e-4: q.pop()
        pts=q
        nm=s._nm(name); pl=plane or {"origin":[0,0,z0],"x_dir":[1,0,0],"y_dir":[0,1,0]}
        s.c.sketch.create(plane=pl,name=nm+'_sk'); s.c.sketch.line(points=[[round(a,4),round(b,4)] for a,b in pts],closed=True); s.c.sketch.finish()
        k=dict(distance=h,operation=op,name=nm)
        if op=='new': k['body_name']=body or nm
        if targets: k['targets']=targets
        r=s.c.solid.extrude(**k); return body or nm
    def web(s,p,q,t,z0,h,op='new',body=None,targets=None,name='Web',ext=0.0):
        """Straight upright strip from p to q, thickness t."""
        dx,dy=q[0]-p[0],q[1]-p[1]; L=math.hypot(dx,dy); ux,uy=dx/L,dy/L; nx,ny=-uy*t/2,ux*t/2
        a=(p[0]-ux*ext,p[1]-uy*ext); b=(q[0]+ux*ext,q[1]+uy*ext)
        return s.poly([(a[0]+nx,a[1]+ny),(b[0]+nx,b[1]+ny),(b[0]-nx,b[1]-ny),(a[0]-nx,a[1]-ny)],z0,h,op,body,targets,name)
    def box(s,x0,x1,y0,y1,z0,z1,op='new',body=None,targets=None,name='Box'):
        nm=s._nm(name); k=dict(length=x1-x0,width=y1-y0,height=z1-z0,corner=[x0,y0,z0],operation=op,name=nm)
        if op=='new': k['body_name']=body or nm
        if targets: k['targets']=targets
        s.c.solid.box(**k); return body or nm
    def cyl(s,x,y,z0,h,dia,op='new',body=None,targets=None,name='Cyl',axis=None):
        nm=s._nm(name); k=dict(diameter=dia,height=h,base=[x,y,z0],operation=op,name=nm)
        if axis: k['axis']=axis
        if op=='new': k['body_name']=body or nm
        if targets: k['targets']=targets
        s.c.solid.cylinder(**k); return body or nm
    def join(s,target,tools,name='Join'):
        return s.c.solid.combine(target=target,tools=tools,operation='join',name=s._nm(name))
    def cut(s,target,tools,name='Cut'):
        return s.c.solid.combine(target=target,tools=tools,operation='cut',name=s._nm(name))
    def vol(s,b=None):
        m=s.d.measure(); return {x['name']:x for x in m['bodies']}
