"""Grid router with rip-up for RK-NET. Finds the tracks that rk_net.py does not draw itself and stores them in routes.json.

    python route.py [--minutes 15] [--fresh]          (needs numpy and numba)
    python -m kigen.build ../rk-net/rk_net.py --to out --reuse-route     (in ../tools, builds the board from routes.json)

1. Builds the placed board without router tracks and reads its copper with route_dump.py.
2. Keeps the stored tracks that still fit, unless --fresh is given.
3. Connects every open net on a 0.05 mm grid. A path may cross tracks of other nets at a cost. Those nets are then routed again.
4. Replaces small steps by straight lines, widens supply tracks where there is room and writes routes.json.

Rules built in: 0.15 mm clearance, 1.5 mm between the cable side of the magnetics and the rest, no signals on In1 and In4, and no via
closer than 0.02 mm to a pad. The KiCad design rule check of the build is the proof, not this program.
"""
import argparse
import collections
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
from numba import njit

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.join(HERE, '..', 'tools')
sys.path.insert(0, TOOLS)
from kigen.build import SCR, inner, k10

G=0.05; W,H=64.0,150.0; NX,NY=int(W/G)+1,int(H/G)+1; NL=6
FILL=.35  # zone clearance 0.2, half of the smallest zone width 0.125 and the grid error
OWN=.02   # free space between a via and a pad of the same net
B=None                                                  # build.json of the placed board, read in main()
LN=['F.Cu','In1.Cu','In2.Cu','In3.Cu','In4.Cu','B.Cu']
SUPPLY={'+12V_FMC','+12V_NAV','SW_3V3','SW_5V','SW_1V2'}; RAIL={'+3V3','+5V','+1V2','+1V2A','+2V5','V_ADJ','+0V9_I210','+1V5_I210'}
def rule(n):
    if n=='+12V_NAV': return (.6,.6,.3)
    if n in SUPPLY: return (.4,.6,.3)
    if n in RAIL or n=='GND': return (.25,.5,.25)
    return (.15,.5,.25)
def is_line(n):
    if n=='CHASSIS': return True
    if n[:1]=='L' and len(n)>4 and n[1] in '2345' and n[2] in 'ABCD' and n[3]=='_': return True
    if n in ('BS2','BS3','BS4','BS5'): return True
    return n[:2]=='CT' and n[3]=='_' and n.split('_')[1] in ('15','16','21','22')

@njit(cache=True)
def seg_d2(px,py,ax,ay,bx,by):
    dx=bx-ax;dy=by-ay;l=dx*dx+dy*dy
    t=0.0
    if l>0:
        t=((px-ax)*dx+(py-ay)*dy)/l
        if t<0:t=0.0
        elif t>1:t=1.0
    ex=px-ax-t*dx;ey=py-ay-t*dy
    return ex*ex+ey*ey
@njit(cache=True)
def stamp_seg(m,ax,ay,bx,by,r,v,add):
    ny,nx=m.shape
    x0=max(0,int(math.floor((min(ax,bx)-r)/G)));x1=min(nx-1,int(math.ceil((max(ax,bx)+r)/G)))
    y0=max(0,int(math.floor((min(ay,by)-r)/G)));y1=min(ny-1,int(math.ceil((max(ay,by)+r)/G)))
    r2=(r-1e-4)**2 if r>1e-4 else 0.0
    for j in range(y0,y1+1):
        for i in range(x0,x1+1):
            if seg_d2(i*G,j*G,ax,ay,bx,by)<r2:
                if add: m[j,i]+=v
                else: m[j,i]=v
@njit(cache=True)
def stamp_poly(m,P,r,v,add):
    ny,nx=m.shape;n=P.shape[0]
    x0=max(0,int(math.floor((P[:,0].min()-r)/G)));x1=min(nx-1,int(math.ceil((P[:,0].max()+r)/G)))
    y0=max(0,int(math.floor((P[:,1].min()-r)/G)));y1=min(ny-1,int(math.ceil((P[:,1].max()+r)/G)))
    r2=(r-1e-4)**2 if r>1e-4 else 0.0
    for j in range(y0,y1+1):
        for i in range(x0,x1+1):
            px=i*G;py=j*G;ins=False;ok=False
            k2=n-1
            for k in range(n):
                xi=P[k,0];yi=P[k,1];xj=P[k2,0];yj=P[k2,1]
                if (yi>py)!=(yj>py) and px<(xj-xi)*(py-yi)/(yj-yi)+xi: ins=not ins
                if r2>0 and seg_d2(px,py,xi,yi,xj,yj)<r2: ok=True;break
                k2=k
            if ins or ok:
                if add: m[j,i]+=v
                else: m[j,i]=v

@njit(cache=True)
def astar(hard,soft,vh,vs,lc,src,tgt,bb,K,VC,maxpop,rx0,rx1,ry0,ry1):
    """hard[l,y,x] blocked, soft counts, vh/vs for vias, lc[l,y,x] layer cost multiplier (uint8 /10); src list of l,y,x ; tgt mask uint8"""
    nl,ny,nx=hard.shape;N=ny*nx
    g=np.full(nl*N,np.float32(1e9),np.float32);par=np.full(nl*N,np.int8(-1),np.int8);done=np.zeros(nl*N,np.uint8)
    cap=1<<20
    hk=np.empty(cap,np.float32);hv=np.empty(cap,np.int32);hn=0
    dx=(1,-1,0,0,1,1,-1,-1);dy=(0,0,1,-1,1,-1,1,-1)
    def_h=0.0
    x0,x1,y0,y1=bb
    for s in range(src.shape[0]):
        l=src[s,0];y=src[s,1];x=src[s,2];u=l*N+y*nx+x
        if g[u]==0: continue
        g[u]=0
        ex=max(x0-x,0,x-x1);ey=max(y0-y,0,y-y1)
        f=np.float32(max(ex,ey)+0.4142*min(ex,ey))
        if hn>=cap-1:
            cap*=2;a=np.empty(cap,np.float32);a[:hn]=hk[:hn];hk=a;c=np.empty(cap,np.int32);c[:hn]=hv[:hn];hv=c
        i=hn;hn+=1
        while i>0:
            p=(i-1)>>1
            if hk[p]<=f:break
            hk[i]=hk[p];hv[i]=hv[p];i=p
        hk[i]=f;hv[i]=u
    pops=0
    end=-1
    while hn>0:
        u=hv[0];hn-=1
        fk=hk[hn];fv=hv[hn];i=0
        while True:
            c=2*i+1
            if c>=hn:break
            if c+1<hn and hk[c+1]<hk[c]:c+=1
            if hk[c]>=fk:break
            hk[i]=hk[c];hv[i]=hv[c];i=c
        hk[i]=fk;hv[i]=fv
        if done[u]:continue
        done[u]=1;pops+=1
        l=u//N;r=u-l*N;y=r//nx;x=r-y*nx
        if tgt[l,y,x]:end=u;break
        if pops>maxpop:break
        gu=g[u]
        for d in range(8+nl):
            if d<8:
                X=x+dx[d];Y=y+dy[d]
                if X<rx0 or X>rx1 or Y<ry0 or Y>ry1 or hard[l,Y,X]:continue
                L=l
                st=(1.0 if d<4 else 1.41421)*(lc[l,Y,X]*0.1+K*soft[l,Y,X])
                q=par[u]
                if q>=0 and q<8 and q!=d:
                    st+=0.6
                    if dx[q]*dx[d]+dy[q]*dy[d]<=0 : st+=4.0
            else:
                L=d-8;X=x;Y=y
                if L==l or L==1 or L==4 or vh[y,x] or hard[L,y,x]:continue
                st=VC+K*3*vs[y,x]
            v=L*N+Y*nx+X
            if done[v]:continue
            ng=np.float32(gu+st)
            if ng<g[v]-1e-4:
                g[v]=ng;par[v]=d
                ex=max(x0-X,0,X-x1);ey=max(y0-Y,0,Y-y1)
                f=np.float32(ng+max(ex,ey)+0.4142*min(ex,ey))
                if hn>=cap-1:
                    cap*=2;a=np.empty(cap,np.float32);a[:hn]=hk[:hn];hk=a;c=np.empty(cap,np.int32);c[:hn]=hv[:hn];hv=c
                i=hn;hn+=1
                while i>0:
                    p=(i-1)>>1
                    if hk[p]<=f:break
                    hk[i]=hk[p];hv[i]=hv[p];i=p
                hk[i]=f;hv[i]=v
    path=[]
    if end>=0:
        u=end
        # parent layer for via moves is found by looking for the layer with matching cost
        while True:
            l=u//N;r=u-l*N;y=r//nx;x=r-y*nx
            path.append((l,y,x))
            d=par[u]
            if g[u]==0 or d<0:break
            if d<8: u=l*N+(y-dy[d])*nx+(x-dx[d])
            else:
                best=-1;bg=1e9
                for L in range(nl):
                    if L!=l and done[L*N+y*nx+x] and g[L*N+y*nx+x]<bg: bg=g[L*N+y*nx+x];best=L
                u=best*N+y*nx+x
    return path,pops,(g[end] if end>=0 else np.float32(-1))

@njit(cache=True)
def label(m,lab,stack):
    ny,nx=m.shape;n=0;best=0;bi=0
    lab[:]=0
    for y0 in range(ny):
        for x0 in range(nx):
            if m[y0,x0]==0 or lab[y0,x0]!=0: continue
            n+=1;sp=0;stack[0]=y0*nx+x0;sp=1;lab[y0,x0]=n;c=0
            while sp>0:
                sp-=1;u=stack[sp];y=u//nx;x=u-y*nx;c+=1
                for d in range(4):
                    Y=y+(1 if d==0 else -1 if d==1 else 0);X=x+(1 if d==2 else -1 if d==3 else 0)
                    if 0<=Y<ny and 0<=X<nx and m[Y,X]!=0 and lab[Y,X]==0:
                        lab[Y,X]=n;stack[sp]=Y*nx+X;sp+=1
            if c>best: best=c;bi=n
    return n,bi

class DSU(dict):
    rec=None
    def f(s,a):
        while s.setdefault(a,a)!=a: s[a]=s[s[a]];a=s[a]
        return a
    def u(s,a,b):
        if s.rec is not None: s.rec.append((a,b))
        s[s.f(a)]=s.f(b)

@njit(cache=True)
def pip(P,x,y):
    ins=False;n=P.shape[0];j=n-1
    for i in range(n):
        if (P[i,1]>y)!=(P[j,1]>y) and x<(P[j,0]-P[i,0])*(y-P[i,1])/(P[j,1]-P[i,1])+P[i,0]: ins=not ins
        j=i
    return ins
@njit(cache=True)
def pdist_edge(P,x,y):
    m=1e18
    for i in range(P.shape[0]):
        d=seg_d2(x,y,P[i-1,0],P[i-1,1],P[i,0],P[i,1])
        if d<m: m=d
    return math.sqrt(m)
@njit(cache=True)
def pdist(P,x,y):
    x0=1e9;x1=-1e9;y0=1e9;y1=-1e9
    for i in range(P.shape[0]):
        x0=min(x0,P[i,0]);x1=max(x1,P[i,0]);y0=min(y0,P[i,1]);y1=max(y1,P[i,1])
    if x<x0-1 or x>x1+1 or y<y0-1 or y>y1+1: return 9.0
    if pip(P,x,y): return 0.0
    return pdist_edge(P,x,y)
def segseg(a,b):
    # min distance between two segments, small
    ax,ay,bx,by=a;cx,cy,dx_,dy_=b
    def cr(o,p,q): return (p[0]-o[0])*(q[1]-o[1])-(p[1]-o[1])*(q[0]-o[0])
    A,B_,C,D=(ax,ay),(bx,by),(cx,cy),(dx_,dy_)
    if cr(A,B_,C)*cr(A,B_,D)<0 and cr(C,D,A)*cr(C,D,B_)<0: return 0
    return math.sqrt(min(seg_d2(ax,ay,*b),seg_d2(bx,by,*b),seg_d2(cx,cy,*a),seg_d2(dx_,dy_,*a)))

class R:
    def __init__(s,st):
        s.it={};s.k=0;s.ver=0;s.freeze=False;s.fc={};s.by=collections.defaultdict(set)
        for n,l,x1,y1,x2,y2,w,lk in st['tracks']: s.add(('t',n,l,x1,y1,x2,y2,w,lk))
        for n,x,y,d,dr,lk in st['vias']: s.add(('v',n,x,y,d,dr,lk))
        s.pads=[(n,r,p,ls,np.array(pts),x,y,th) for n,r,p,ls,pts,x,y,th in st['pads']]
        s.pn=collections.defaultdict(list)
        for i,p in enumerate(s.pads): s.pn[p[0]].append(i)
        s.holes=st['holes']
        s.zones=[(z['net'],[LN.index(l) for l in z['layers']],np.array(z['poly'] if z['poly'] else [[.4,.4],[63.6,.4],[63.6,149.6],[.4,149.6]],float),z['poly'] is None,z['priority']) for z in B['zones']]
        s.keep=[([LN.index(l) for l in k['layers']],np.array(k['poly'],float),k['tracks'],k['vias']) for k in B['keepouts']]
        s.cache={};s.fc={};s.ver=0
        # layer cost
        lc=np.full((NL,NY,NX),10,np.int16); lc[1]=255;lc[4]=255
        for n,ls,P,full,pr in s.zones:
            if full or n in('GND','CHASSIS') or n[:3]=='SW_': continue
            for l in ls:
                if l in(2,3): stamp_poly(lc[l],P,0.0,22 if n=='+3V3' else 30,False)
        s.lc=lc
    def add(s,t): s.ver+=1;s.k+=1; s.it[s.k]=t; s.by[t[1]].add(s.k); return s.k
    def rem(s,k): s.ver+=1;t=s.it.pop(k); s.by[t[1]].discard(k); return t
    def fill(s,zi,l):
        """raster of the real pour of zone zi on layer l: component number per cell and the number of the main component"""
        n,ls,P,full,pr=s.zones[zi]
        sig=(zi,l);ver=s.ver
        if sig in s.fc and (s.freeze or s.fc[sig][0]==ver): return s.fc[sig][1:]
        key=('zm',zi,l)
        if key not in s.cache:
            m=np.zeros((NY,NX),np.uint8);stamp_poly(m,P,0,1,False)
            for n2,ls2,P2,f2,pr2 in s.zones:
                if l in ls2 and pr2>pr and n2!=n: stamp_poly(m,P2,.3,0,False)
            for a in range(P.shape[0]): stamp_seg(m,*P[a-1],*P[a],.1,0,False)
            for i,p in enumerate(s.pads):
                if p[0]!=n and (p[7] or l in p[3]): stamp_poly(m,p[4],FILL,0,False)
            for x,y,dr,np_ in s.holes:
                if np_: stamp_seg(m,x,y,x,y,dr/2+.35,0,False)
            for t in s.it.values():
                if t[-1] and t[1]!=n: s.cut(m,t,l)
            s.cache[key]=m
        m=s.cache[key].copy()
        for t in s.it.values():
            if not t[-1] and t[1]!=n: s.cut(m,t,l)
        lab=np.zeros((NY,NX),np.int32);k,bi=label(m,lab,np.empty(NY*NX,np.int32))
        s.fc[sig]=(ver,lab,bi)
        return lab,bi
    def cut(s,m,t,l):
        if t[0]=='t':
            if t[2]==l: stamp_seg(m,*t[3:7],t[7]/2+FILL,0,False)
        else: stamp_seg(m,t[2],t[3],t[2],t[3],t[4]/2+FILL,0,False)
    def in_poly(s,net,l,x,y): return any(z[0]==net and l in z[1] and pip(z[2],x,y) for z in s.zones)
    def comp(s,zi,l,x,y):
        lab,bi=s.fill(zi,l);j,i=round(y/G),round(x/G);
        return int(lab[j,i]) if 0<=j<NY and 0<=i<NX else 0
    def zone_at(s,net,l,x,y,m=.3):
        return any(z[0]==net and l in z[1] and s.comp(zi,l,x,y) for zi,z in enumerate(s.zones))
    def tidy(s,net):
        """split tracks at every junction, keep a minimum spanning tree, drop dead ends, join straight runs"""
        L_=lambda t:math.hypot(t[5]-t[3],t[6]-t[4])
        def pts():
            P=collections.defaultdict(list)
            for k in s.by[net]:
                t=s.it[k]
                if t[0]=='t': P[t[2]]+=[(t[3],t[4]),(t[5],t[6])]
                else:
                    for l in(0,2,3,5): P[l].append((t[2],t[3]))
            for i in s.pn[net]:
                q=s.pads[i]
                for l in ((0,2,3,5) if q[7] else q[3]): P[l].append((q[5],q[6]))
            return P
        P=pts()
        tl=[s.it[k] for k in s.by[net] if s.it[k][0]=='t']
        for i,t in enumerate(tl):                    # crossings of two tracks of this net
            for u in tl[i+1:]:
                if t[2]!=u[2] or min(t[3],t[5])>max(u[3],u[5]) or min(u[3],u[5])>max(t[3],t[5]) or min(t[4],t[6])>max(u[4],u[6]) or min(u[4],u[6])>max(t[4],t[6]): continue
                ax,ay,bx,by=t[5]-t[3],t[6]-t[4],u[5]-u[3],u[6]-u[4];q=ax*by-ay*bx
                if abs(q)<1e-9: continue
                f=((u[3]-t[3])*by-(u[4]-t[4])*bx)/q;g=((u[3]-t[3])*ay-(u[4]-t[4])*ax)/q
                if 0<=f<=1 and 0<=g<=1: P[t[2]].append((t[3]+f*ax,t[4]+f*ay))
        for k in list(s.by[net]):
            t=s.it[k]
            if t[0]!='t' or t[-1]: continue
            L=L_(t);cut=[]
            if L<1e-6: s.rem(k);continue
            for x,y in P[t[2]]:
                u=((x-t[3])*(t[5]-t[3])+(y-t[4])*(t[6]-t[4]))/L
                if .02<u<L-.02 and seg_d2(x,y,*t[3:7])<.04**2: cut.append(round(u,3))
            if cut:
                s.rem(k);c=[0]+sorted(set(cut))+[L]
                for a,b in zip(c,c[1:]):
                    if b-a>.01: s.add(('t',net,t[2],t[3]+(t[5]-t[3])*a/L,t[4]+(t[6]-t[4])*a/L,t[3]+(t[5]-t[3])*b/L,t[4]+(t[6]-t[4])*b/L,t[7],0))
        E=[];s.clusters(net,E)
        def w(a):
            if isinstance(a,tuple): return 0
            t=s.it[a];return 0 if t[-1] else (L_(t)+(0 if t[7]>=rule(net)[0] else .3) if t[0]=='t' else .8)
        d=DSU();adj=collections.defaultdict(set)
        for a,b in sorted(E,key=lambda e:(w(e[0])+w(e[1]),str(e))):
            if d.f(a)!=d.f(b): d.u(a,b);adj[a].add(b);adj[b].add(a)
        free=[k for k in s.by[net] if not s.it[k][-1]];st=[k for k in free if len(adj[k])<2];n=0
        while st:
            k=st.pop()
            if k not in s.it: continue
            for b in adj[k]:
                adj[b].discard(k)
                if not isinstance(b,tuple) and b in s.it and not s.it[b][-1] and len(adj[b])<2: st.append(b)
            adj[k]=set();s.rem(k);n+=1
        c0=None
        for k in [k for k in s.by[net] if s.it[k][0]=='t' and not s.it[k][-1] and L_(s.it[k])<.2]:
            if c0 is None: c0=len(s.clusters(net))
            t=s.rem(k)
            if len(s.clusters(net))>c0: s.add(t)
        for k in [k for k in s.by[net] if s.it[k][0]=='v' and not s.it[k][-1]]:
            t=s.it[k];ls={s.it[q][2] for q in s.by[net] if s.it[q][0]=='t' and seg_d2(t[2],t[3],*s.it[q][3:7])<(t[4]/2)**2}
            if len(ls)>1 or any(z[0]==net for z in s.zones): continue
            if c0 is None: c0=len(s.clusters(net))
            s.rem(k)
            if len(s.clusters(net))>c0: s.add(t)
        go=True                                      # stubs that end in nothing
        while go:
            go=False
            for k in [k for k in s.by[net] if s.it[k][0]=='t' and not s.it[k][-1]]:
                t=s.it[k]
                for ex,ey in((t[3],t[4]),(t[5],t[6])):
                    if any(q!=k and ((u[0]=='v' and math.hypot(u[2]-ex,u[3]-ey)<u[4]/2) or (u[0]=='t' and u[2]==t[2] and seg_d2(ex,ey,*u[3:7])<(u[7]/2+.01)**2)) for q in s.by[net] for u in (s.it[q],)): continue
                    if any((t[2] in s.pads[i][3] or s.pads[i][7]) and pdist(s.pads[i][4],ex,ey)<.02 for i in s.pn[net]): continue
                    if c0 is None: c0=len(s.clusters(net))
                    s.rem(k)
                    if len(s.clusters(net))>c0: s.add(t)
                    else: go=True
                    break
        # join straight runs
        go=True
        while go:
            go=False;ends=collections.defaultdict(list)
            for k in s.by[net]:
                t=s.it[k]
                if t[0]=='t':
                    for e in((t[3],t[4]),(t[5],t[6])): ends[(t[2],round(e[0],2),round(e[1],2))].append(k)
                else:
                    for l in(0,2,3,5): ends[(l,round(t[2],2),round(t[3],2))].append(None)
            for q,v in ends.items():
                if len(v)!=2 or None in v or v[0]==v[1] or v[0] not in s.it or v[1] not in s.it: continue
                a,b=s.it[v[0]],s.it[v[1]]
                if a[-1] or b[-1] or a[7]!=b[7]: continue
                fa=(a[5],a[6]) if math.hypot(a[3]-q[1],a[4]-q[2])<.02 else (a[3],a[4]);fb=(b[5],b[6]) if math.hypot(b[3]-q[1],b[4]-q[2])<.02 else (b[3],b[4])
                va=(q[1]-fa[0],q[2]-fa[1]);vb=(fb[0]-q[1],fb[1]-q[2])
                if abs(va[0]*vb[1]-va[1]*vb[0])<.004*math.hypot(*va)*math.hypot(*vb)+1e-9 and va[0]*vb[0]+va[1]*vb[1]>0:
                    if any(math.hypot(s.pads[i][5]-q[1],s.pads[i][6]-q[2])<.03 for i in s.pn[net]): continue
                    s.rem(v[0]);s.rem(v[1]);s.add(('t',net,a[2],*fa,*fb,a[7],0));go=True
        return n
    def clusters(s,net,E=None):
        """list of clusters, each a list of ('p',i) or item keys. Plane layers In1..In4 join vias; outer pours are ignored."""
        d=DSU();d.rec=E;its=[(k,s.it[k]) for k in s.by[net]];pads=s.pn[net]
        for i in pads: d.f(('p',i))
        tr=[(k,t) for k,t in its if t[0]=='t'];vi=[(k,t) for k,t in its if t[0]=='v']
        for k,t in its: d.f(k)
        for a in range(len(tr)):
            ka,ta=tr[a]
            for kb,tb in tr[a+1:]:
                if ta[2]!=tb[2]: continue
                if min(ta[3],ta[5])-max(tb[3],tb[5])>.5 or min(tb[3],tb[5])-max(ta[3],ta[5])>.5 or min(ta[4],ta[6])-max(tb[4],tb[6])>.5 or min(tb[4],tb[6])-max(ta[4],ta[6])>.5: continue
                if segseg(ta[3:7],tb[3:7])<.035: d.u(ka,kb)
        for kv,v in vi:
            for kt,t in tr:
                if seg_d2(v[2],v[3],*t[3:7])<(v[4]/2)**2: d.u(kv,kt)
            for kw,w in vi:
                if kw!=kv and math.hypot(v[2]-w[2],v[3]-w[3])<v[4]/2: d.u(kv,kw)
        for i in pads:
            n,r,p,ls,P,x,y,th=s.pads[i]
            bx0,by0=P.min(0);bx1,by1=P.max(0)
            for kt,t in tr:
                if t[2] not in ls and not th: continue
                for ex,ey in((t[3],t[4]),(t[5],t[6])):
                    if bx0-.2<ex<bx1+.2 and by0-.2<ey<by1+.2 and pdist(P,ex,ey)<.02: d.u(('p',i),kt)
                if seg_d2(x,y,*t[3:7])<.0025: d.u(('p',i),kt)
            for kv,v in vi:
                if bx0-.3<v[2]<bx1+.3 and by0-.3<v[3]<by1+.3 and pdist(P,v[2],v[3])<v[4]/2-.02: d.u(('p',i),kv)
        # planes
        for zi,(n,ls,P,full,pr) in enumerate(s.zones):
            if n!=net: continue
            for l in ls:
                inner=l in(1,2,3,4)
                if not inner and full: continue
                lab,bi=s.fill(zi,l);d.f(('z',zi,l,bi,1))
                def nd(x,y):
                    q=s.comp(zi,l,x,y);return ('z',zi,l,q,int(q==bi)) if q else None
                for kv,v in vi:
                    q=nd(v[2],v[3])
                    if q: d.u(kv,q)
                for kt,t in tr:
                    if t[2]==l:
                        for q in (nd(t[3],t[4]),nd(t[5],t[6])):
                            if q: d.u(kt,q)
                for i in pads:
                    q=s.pads[i]
                    if q[7] or l in q[3]:
                        z_=nd(q[5],q[6])
                        if z_: d.u(('p',i),z_)
        c=collections.defaultdict(list)
        for a in list(d): c[d.f(a)].append(a)
        # GND: pours on outer layers join everything they touch, so ignore dangling items without pads
        return [v for v in c.values() if any(a[0]=='p' if isinstance(a,tuple) else False for a in v)]
    def static(s,w,vd,ln):
        key=('base',w,vd,ln)
        if key in s.cache: return s.cache[key]
        hw=w/2+.003;vr=vd/2+.003;C=.15
        hard=np.zeros((NL,NY,NX),np.int16);vh=np.zeros((NY,NX),np.int16)
        hard[1]=1;hard[4]=1
        e=int(math.ceil((.3+hw)/G));
        for l in range(NL): hard[l,:e]=1;hard[l,-e:]=1;hard[l,:,:e]=1;hard[l,:,-e:]=1
        e=int(math.ceil((.3+vr)/G));vh[:e]=1;vh[-e:]=1;vh[:,:e]=1;vh[:,-e:]=1
        for i in range(len(s.pads)): s.st_pad(hard,vh,i,hw,vr,ln,1)
        for x,y,dr,np_ in s.holes:
            if np_:
                for l in(0,2,3,5): stamp_seg(hard[l],x,y,x,y,dr/2+.25+hw,1,True)
            stamp_seg(vh,x,y,x,y,dr/2+.25+max(vr,.125),1,True)
        if not ln:
            for n,ls,P,full,pr in s.zones:
                if n=='CHASSIS':
                    for l in ls:
                        if l not in(1,4): stamp_poly(hard[l],P,hw,1,True)
                    stamp_poly(vh,P,vr,1,True)
        for ls,P,tk,vv in s.keep:
            if tk:
                for l in ls: stamp_poly(hard[l],P,hw,1,True)
            if vv: stamp_poly(vh,P,vr,1,True)
        for t in s.it.values():
            if t[-1]: s.st_it(hard,vh,t,hw,vr,ln,1)
        s.cache[key]=(hard,vh)
        return hard,vh
    def st_pad(s,hard,vh,i,hw,vr,ln,v):
        n,r,p,ls,P,x,y,th=s.pads[i];c=.15 if is_line(n)==ln else 1.5
        for l in ((0,2,3,5) if th else ls):
            if l in(1,4): continue
            stamp_poly(hard[l],P,hw+c,v,True)
        stamp_poly(vh,P,vr+c,v,True)
    def st_it(s,hard,vh,t,hw,vr,ln,v,vv=None):
        c=.15 if is_line(t[1])==ln else 1.5;vv=vv or v
        if t[0]=='t':
            a=t[3:7];r=t[7]/2;stamp_seg(hard[t[2]],*a,r+c+hw,v,True);stamp_seg(vh,*a,r+c+vr,v,True)
        else:
            x,y=t[2],t[3];r=t[4]/2
            for l in(0,2,3,5): stamp_seg(hard[l],x,y,x,y,r+c+hw,vv,True)
            stamp_seg(vh,x,y,x,y,r+c+vr,vv,True)
    def maps(s,net,w,vd,win):
        """cropped obstacle maps for one net in window (y0,y1,x0,x1)"""
        a0,a1,b0,b1=win;hw=w/2+.003;vr=vd/2+.003;ln=is_line(net);W_=(slice(a0,a1),slice(b0,b1))
        X0,X1,Y0,Y1=b0*G-2.2,b1*G+2.2,a0*G-2.2,a1*G+2.2
        def near(x0,y0,x1,y1): return max(x0,x1)>X0 and min(x0,x1)<X1 and max(y0,y1)>Y0 and min(y0,y1)<Y1
        def nt(t): return near(t[3],t[4],t[5],t[6]) if t[0]=='t' else near(t[2],t[3],t[2],t[3])
        h0,v0=s.static(w,vd,ln)
        if 'scr' not in s.cache:
            s.cache['scr']=(np.zeros((NL,NY,NX),np.int16),np.zeros((NY,NX),np.int16),np.zeros((NL,NY,NX),np.uint8),np.zeros((NY,NX),np.uint8))
        h,v,soft,vs=s.cache['scr']
        A=(slice(None),)+W_
        h[A]=h0[A];v[W_]=v0[W_];soft[A]=0;vs[W_]=0
        pn=[i for i in s.pn[net] if near(*s.pbb(i))]
        for i in pn: s.st_pad(h,v,i,hw,vr,ln,-1)
        ow=[s.it[k] for k in s.by[net]];ow=[t for t in ow if nt(t)]
        for t in ow:
            if t[-1]: s.st_it(h,v,t,hw,vr,ln,-1)
        hard=(h[A]>0).astype(np.uint8)
        v2=np.zeros_like(v[W_],np.uint8);v2[v[W_]>0]=1
        vv=s.cache.setdefault('scr2',np.zeros((NY,NX),np.uint8));vv[W_]=0
        for i in pn:
            if not s.pads[i][7]: stamp_poly(vv,s.pads[i][4],vr+OWN,1,False)
        for t in ow:
            if t[0]=='v': stamp_seg(vv,t[2],t[3],t[2],t[3],.503,1,False)
        v2|=vv[W_]
        for t in s.it.values():
            if t[1]!=net and not t[-1] and nt(t): s.st_it(soft,vs,t,hw,vr,ln,1,2)
        return hard,np.ascontiguousarray(soft[A]),v2,np.ascontiguousarray(vs[W_])
    def pbb(s,i):
        k=('bb',i)
        if k not in s.cache: P=s.pads[i][4];s.cache[k]=(*P.min(0),*P.max(0))
        return s.cache[k]
    def pad_cells(s,i):
        k=('pc',i)
        if k not in s.cache:
            n,r,p,ls,P,x,y,th=s.pads[i];x0,y0=P.min(0);x1,y1=P.max(0);o=[]
            for j in range(int(math.ceil(y0/G)),int(y1/G)+1):
                for q in range(int(math.ceil(x0/G)),int(x1/G)+1):
                    if pip(P,q*G,j*G) and pdist_edge(P,q*G,j*G)>=.07: o.append((j,q))
            o=o or [(round(y/G),round(x/G))]
            s.cache[k]=[(l,j,q) for l in ([m for m in ls if m not in(1,4)] if not th else(0,2,3,5)) for j,q in o]
        return s.cache[k]
    def cells(s,net,cl):
        out=set()
        for a in cl:
            if isinstance(a,tuple):
                if a[0]=='p': out.update(s.pad_cells(a[1]))
            else:
                t=s.it[a]
                if t[0]=='v':
                    for l in(0,2,3,5): out.add((l,round(t[3]/G),round(t[2]/G)))
                else:
                    L=math.hypot(t[5]-t[3],t[6]-t[4]);n=max(1,int(L/G))
                    for q in range(n+1):
                        x=t[3]+(t[5]-t[3])*q/n;y=t[4]+(t[6]-t[4])*q/n;i,j=round(x/G),round(y/G)
                        if math.hypot(i*G-x,j*G-y)<.03: out.add((t[2],j,i))
        return [c for c in out if 0<=c[1]<NY and 0<=c[2]<NX]
    def prune(s,net):
        """remove free ends left by a rip-up"""
        while True:
            its=[(k,s.it[k]) for k in s.by[net]];gone=False
            for k,t in its:
                if t[0]=='t':
                    if t[8]: continue
                    for ex,ey in((t[3],t[4]),(t[5],t[6])):
                        ok=any(k2!=k and ((u[0]=='v' and math.hypot(u[2]-ex,u[3]-ey)<u[4]/2) or (u[0]=='t' and u[2]==t[2] and seg_d2(ex,ey,*u[3:7])<(u[7]/2+.01)**2)) for k2,u in its if k2 in s.it)
                        if not ok: ok=any((t[2] in s.pads[i][3] or s.pads[i][7]) and pdist(s.pads[i][4],ex,ey)<.02 for i in s.pn[net])
                        if not ok: ok=t[2] in(2,3) and s.in_poly(net,t[2],ex,ey)
                        if not ok: s.rem(k);gone=True;break
                elif not t[6]:
                    if any(s.in_poly(net,l,t[2],t[3]) for l in(2,3)) or net in('GND','CHASSIS'): z=1
                    else: z=0
                    ls={u[2] for k2,u in its if k2 in s.it and u[0]=='t' and seg_d2(t[2],t[3],*u[3:7])<(t[4]/2)**2}
                    for i in s.pn[net]:
                        if pdist(s.pads[i][4],t[2],t[3])<t[4]/2: ls|=set(s.pads[i][3])
                    if len(ls)+z<2: s.rem(k);gone=True
            if not gone: return


NARROW=set()
def isz(c): return any(isinstance(a,tuple) and a[0]=='z' and a[4] for a in c)
def route_one(s,net,K,cl,i0,w=None):
    """connect cluster i0 of cl to any other. Returns ok, ripped nets, index of the cluster that was reached"""
    c0=cl[i0]
    tag=(net,min((a[1] for a in c0 if isinstance(a,tuple) and a[0]=='p'),default=-1))
    w0,vd,dr=rule(net); first=w is None
    if first and tag in NARROW: return False,['narrow'],None
    w=w or w0
    src=s.cells(net,c0)
    zt=False
    for zi,(n,ls,P,full,pr) in enumerate(s.zones):
        if n!=net: continue
        for l in ls:
            if l not in(1,2,3,4): continue
            lab,bi=s.fill(zi,l);m=(lab==bi).astype(np.uint8);r_=4
            if l in(1,2,3,4):
                m2=m.copy()
                m2[r_:]&=m[:-r_];m2[:-r_]&=m[r_:];m2[:,r_:]&=m[:,:-r_];m2[:,:-r_]&=m[:,r_:]
                m=m2
            zt=m if zt is False else np.maximum(zt,m)
    hz=isz(c0)
    own={}
    for ci,c in enumerate(cl):
        if ci==i0 or (zt is not False and not hz and isz(c) and len(c)>60): continue
        for q in s.cells(net,c): own[q]=ci
    if not src: return False,['no start'],None
    S_=np.array(src,np.int64)
    def attempt(mg):
        a0=max(0,int(S_[:,1].min())-mg);a1=min(NY,int(S_[:,1].max())+mg+1);b0=max(0,int(S_[:,2].min())-mg);b1=min(NX,int(S_[:,2].max())+mg+1)
        hard,soft,vh,vs=s.maps(net,w,vd,(a0,a1,b0,b1))
        tgt=np.zeros(hard.shape,np.uint8)
        for l,j,i in own:
            if a0<=j<a1 and b0<=i<b1: tgt[l,j-a0,i-b0]=1
        if zt is not False and not hz:
            g=((zt[a0:a1,b0:b1]>0)&(vh==0)).astype(np.uint8)
            for l in(2,3): tgt[l]|=g
        tgt[hard>0]=0
        if not tgt.any(): return [],0,None,None
        q=S_-np.array([0,a0,b0]);q=q[hard[q[:,0],q[:,1],q[:,2]]==0]
        if not len(q): return [],0,None,None
        ys=np.nonzero(tgt.any(axis=0));bb=(int(ys[1].min()),int(ys[1].max()),int(ys[0].min()),int(ys[0].max()))
        p,pops,cost=astar(hard,soft,vh,vs,np.ascontiguousarray(s.lc[:,a0:a1,b0:b1]),q,tgt,bb,float(K),16.0,60_000_000,0,b1-b0-1,0,a1-a0-1)
        return [(int(l),int(j)+a0,int(i)+b0) for l,j,i in p],pops,cost,None
    path=[]
    for mg in ((60,200) if first and w>.15 and zt is not False and not hz else (60,240,4000)):
        path,pops,cost,_=attempt(mg)
        if path:
            if mg<4000 and cost>1.3*mg:
                p2,_,c2,_=attempt(min(4000,int(cost)+10))
                if p2 and c2<cost: path=p2
            break
    if not path:
        if first and w>.15: NARROW.add(tag)
        return False,['no path'],None
    path=path[::-1]
    reached=own.get(path[-1],-1)
    # to items
    new=[];run=[path[0]]
    def flush(run):
        if len(run)<2: return
        p=[run[0]]
        for a,b,c in zip(run,run[1:],run[2:]):
            if (b[1]-a[1],b[2]-a[2])!=(c[1]-b[1],c[2]-b[2]): p.append(b)
        p.append(run[-1])
        for a,b in zip(p,p[1:]): new.append(('t',net,a[0],a[2]*G,a[1]*G,b[2]*G,b[1]*G,w,0))
    nv=0
    for a,b in zip(path,path[1:]):
        if a[0]!=b[0]:
            flush(run);run=[b];new.append(('v',net,a[2]*G,a[1]*G,vd,dr,0));nv+=1
        else: run.append(b)
    flush(run)
    l,j,i=path[-1]
    if reached<0 and not any(l in z[1] and z[0]==net and s.zone_at(net,l,i*G,j*G) for z in s.zones) and (len(path)<2 or path[-2][0]==l):
        new.append(('v',net,i*G,j*G,vd,dr,0))      # walked in on a layer without the plane
    ripped=set()
    for t in new:
        for k in [k for k in s.it if s.it[k][1]!=net and not s.it[k][-1]]:
            u=s.it[k]
            if t[0]=='t':
                if u[0]=='t': hit=u[2]==t[2] and segseg(t[3:7],u[3:7])<(t[7]+u[7])/2+.14999
                else: hit=seg_d2(u[2],u[3],*t[3:7])<(t[7]/2+u[4]/2+.14999)**2
            else:
                if u[0]=='t': hit=seg_d2(t[2],t[3],*u[3:7])<(t[4]/2+u[7]/2+.14999)**2
                else: hit=math.hypot(t[2]-u[2],t[3]-u[3])<t[4]/2+u[4]/2+.14999
            if hit:
                ripped.add(u[1]);s.rem(k)
                if t[0]=='t': stamp_seg(s.lc[t[2]],*t[3:7],.11,15,True)
                else:
                    for l_ in(0,2,3,5): stamp_seg(s.lc[l_],t[2],t[3],t[2],t[3],.3,10,True)
    for t in new: s.add(t)
    for n in ripped: s.prune(n)
    return True,sorted(ripped),reached

def dist_ok(s,t,w):
    """t: track tuple; is it clear of everything foreign with width w"""
    ln=is_line(t[1]);h=w/2;a=t[3:7];x0,x1=min(a[0],a[2])-2.5,max(a[0],a[2])+2.5;y0,y1=min(a[1],a[3])-2.5,max(a[1],a[3])+2.5
    if x0+2.5-h<.3 or y0+2.5-h<.3 or x1-2.5+h>W-.3 or y1-2.5+h>H-.3: return False
    for u in s.it.values():
        if u[1]==t[1]: continue
        c=(.15 if is_line(u[1])==ln else 1.5)+.002
        if u[0]=='t':
            if u[2]!=t[2] or min(u[3],u[5])>x1 or max(u[3],u[5])<x0 or min(u[4],u[6])>y1 or max(u[4],u[6])<y0: continue
            if segseg(a,u[3:7])<h+u[7]/2+c: return False
        elif seg_d2(u[2],u[3],*a)<(h+u[4]/2+c)**2: return False
    for i,p in enumerate(s.pads):
        if p[0]==t[1] or not(p[7] or t[2] in p[3]): continue
        b=s.pbb(i)
        if b[0]>x1 or b[2]<x0 or b[1]>y1 or b[3]<y0: continue
        c=(.15 if is_line(p[0])==ln else 1.5)+.002;P=p[4]
        if pip(P,a[0],a[1]) or min(segseg(a,(*P[q-1],*P[q])) for q in range(len(P)))<h+c: return False
    for x,y,dr,np_ in s.holes:
        if np_ and seg_d2(x,y,*a)<(dr/2+.25+h+.002)**2: return False
    for ls,P,tk,vv in s.keep:
        if tk and t[2] in ls and (pip(P,a[0],a[1]) or min(segseg(a,(*P[q-1],*P[q])) for q in range(len(P)))<h): return False
    if not ln:
        for n,ls,P,full,pr in s.zones:
            if n=='CHASSIS' and t[2] in ls and (pip(P,a[0],a[1]) or min(segseg(a,(*P[q-1],*P[q])) for q in range(len(P)))<h): return False
    return True
def straighten(s,net):
    """replace runs of small steps between two junctions by one or two straight lines at 45 degree steps"""
    ends=collections.defaultdict(list)
    for k in s.by[net]:
        t=s.it[k]
        if t[0]=='t':
            for e in((t[3],t[4]),(t[5],t[6])): ends[(t[2],round(e[0],2),round(e[1],2))].append(k)
        else:
            for l in(0,2,3,5): ends[(l,round(t[2],2),round(t[3],2))].append(0)
    pc={(l,round(p[5],2),round(p[6],2)) for p in (s.pads[i] for i in s.pn[net]) for l in range(6)}
    P=[s.pads[i] for i in s.pn[net]]
    def inpad(q): return any((p[7] or q[0] in p[3]) and pdist(p[4],q[1],q[2])<.02 for p in P)
    free=lambda q: len(ends[q])==2 and all(z in s.it for z in ends[q]) and not s.it[ends[q][0]][-1] and not s.it[ends[q][1]][-1] and q not in pc and not inpad(q)
    done=set();saved=0
    for k0 in list(s.by[net]):
        if k0 in done or k0 not in s.it: continue
        t=s.it[k0]
        if t[0]!='t' or t[-1]: continue
        def walk(k,q):
            o=[]
            while free(q):
                k2=[z for z in ends[q] if z!=k]
                if not k2 or k2[0] in o or k2[0]==k0: break
                k=k2[0];o.append(k);u=s.it[k];a=(u[2],round(u[3],2),round(u[4],2));b=(u[2],round(u[5],2),round(u[6],2));q=b if a==q else a
            return o,q
        A=(t[2],round(t[3],2),round(t[4],2));B_=(t[2],round(t[5],2),round(t[6],2))
        l1,q1=walk(k0,A);l2,q2=walk(k0,B_)
        ch=l1[::-1]+[k0]+l2;done.update(ch)
        if len(ch)<2: continue
        # node list
        nd=[q1];q=q1
        for k in ch:
            u=s.it[k];a=(u[2],round(u[3],2),round(u[4],2));b=(u[2],round(u[5],2),round(u[6],2));q=b if a==q else a;nd.append(q)
        if nd[-1]!=q2: continue
        w=min(s.it[k][7] for k in ch);l=t[2];N=[(x,y) for _,x,y in nd]
        lc_=lambda pts:sum(math.dist(a,b) for a,b in zip(pts,pts[1:]))
        def cand(a,b):
            dx,dy=b[0]-a[0],b[1]-a[1];m=min(abs(dx),abs(dy));sx,sy=(1 if dx>0 else -1),(1 if dy>0 else -1)
            if m<1e-6 or abs(abs(dx)-abs(dy))<1e-6: return [[a,b]]
            c=(a[0]+sx*m,a[1]+sy*m);d=(b[0]-sx*m,b[1]-sy*m)
            return [[a,c,b],[a,d,b]]
        out=[N[0]];i=0;ch_=False
        while i<len(N)-1:
            hit=None
            for j in range(len(N)-1,i+1,-1):
                old=lc_(N[i:j+1])
                for c in cand(N[i],N[j]):
                    if len(c)-1>=j-i: continue
                    if lc_(c)<=old+.12 and all(dist_ok(s,('t',net,l,*a,*b,w,0),w) for a,b in zip(c,c[1:])): hit=(c,j);break
                if hit: break
            if hit: out+=hit[0][1:];i=hit[1];ch_=True
            else: out.append(N[i+1]);i+=1
        if ch_:
            for k in ch: s.rem(k)
            for a,b in zip(out,out[1:]): s.add(('t',net,l,round(a[0],4),round(a[1],4),round(b[0],4),round(b[1],4),w,0))
            saved+=len(ch)-len(out)+1
    return saved
def widen(s,nets):
    """wider supply tracks where there is room, taken back when they cut a pour of another net"""
    old={}
    for k,t in list(s.it.items()):
        if t[0]!='t' or t[-1] or is_line(t[1]): continue
        steps={.6:(1.0,.8,.6),.4:(1.0,.8,.6,.5,.4,.3,.25,.2),.25:(.25,.2) if t[1]=='GND' else (.4,.3,.25,.2)}.get(rule(t[1])[0],())
        for w in steps:
            if w<=t[7]: break
            if dist_ok(s,t,w): old[k]=t;s.it[k]=t[:7]+(w,)+t[8:];s.ver+=1;break
    zn={z[0] for z in s.zones}
    if any(len(s.clusters(n))>1 for n in nets if n in zn):
        for k,t in old.items():
            if t[2] in (2,3,5): s.it[k]=t;s.ver+=1
    return len(old)
def finish(s,nets):
    a=b=0
    for r in range(3):
        for n in nets:
            c0=len(s.clusters(n));sv={k:s.it[k] for k in s.by[n]}
            q=straighten(s,n);s.tidy(n)
            if len(s.clusters(n))>c0:
                for k in list(s.by[n]): s.rem(k)
                for t in sv.values(): s.add(t)
            else: a+=q
    for n in nets: s.tidy(n)
    b=widen(s,nets)
    print('straighten removed',a,'segments, widened',b,flush=True)
def route(st,minutes):
    """route everything; returns the board state and the nets that stayed open"""
    s=R(st);T=60*minutes
    nets=[n for n in s.pn if n and not n.startswith('unconnected-')]
    t0=time.time();todo=collections.deque();cnt=collections.Counter()
    for n in nets:
        c=s.clusters(n)
        if len(c)>1: cnt[n]=len(c)-1
    print('open nets',len(cnt),'missing links',sum(cnt.values()),dict(cnt.most_common(40)),f'{time.time()-t0:.1f}s',flush=True)
    pw=[n for n in ('GND','+12V_FMC','+1V2','+1V2A','+2V5','+5V','+3V3') if n in cnt]
    def span(n): 
        P=[s.pads[i][5:7] for i in s.pn[n]];return max(p[0] for p in P)-min(p[0] for p in P)+max(p[1] for p in P)-min(p[1] for p in P)
    todo.extend(pw+sorted([n for n in cnt if n not in pw],key=span))
    tries=collections.Counter();fails=collections.Counter()
    def rip_net(n):
        for k in [k for k in s.by[n] if not s.it[k][-1]]: s.rem(k)
    rounds=0
    while time.time()-t0<T:
        if not todo:
            op_=[n for n in nets if len(s.clusters(n))>1]
            print('--- check',rounds,op_,flush=True);rounds+=1
            if rounds>30: break
            if not op_:                         # all connected: clean up, then check again because a moved track can cut a pour
                finish(s,nets);op_=[n for n in nets if len(s.clusters(n))>1]
                if not op_: break
                print('open after clean-up',op_,flush=True)
            todo.extend(op_)
        n=todo.popleft();tries[n]+=1
        K=2+1.5*min(tries[n],12);last=None;ok=True;R_=set()
        s.prune(n)
        while True:
            cl=s.clusters(n);cl.sort(key=lambda c:(isz(c),len(c)))
            if len(cl)<2: break
            if last is not None and len(cl)>=last: ok=False;why='no progress';break
            last=len(cl);used=set();good=0;s.freeze=True
            for i in range(len(cl)-1):
                if i in used: continue
                r=route_one(s,n,K,cl,i,.15 if tries[n]>6 and n not in SUPPLY and len(cl[i])<8 else None)
                if not r[0] and rule(n)[0]>.15: r=route_one(s,n,K,cl,i,.2 if n in SUPPLY else .15)
                if not r[0]: ok=False;why=r[1]; bad_=cl[i]; continue
                good+=1;used.add(i);used.add(r[2]);R_|=set(r[1])
            s.freeze=False;s.prune(n)
            if not good: break
            ok=True
        s.tidy(n)
        for r in sorted(R_):
            if r not in todo and r!=n: todo.append(r)
        if not ok:
            fails[n]+=1; print('   FAIL',n,why,flush=True)
            if fails[n]%3==2 and n not in pw: rip_net(n)
            if fails[n]<12: todo.append(n)
        print(f'{time.time()-t0:6.0f}s {n:16s} K={K:.0f} links {cnt[n]} ripped {sorted(R_)} left {len(todo)}',flush=True)
    return s,[n for n in nets if len(s.clusters(n))>1]


# ================================================================ around the router
def dump(board, out):
    """copper, pads and holes of a KiCad board as JSON; runs route_dump.py in the KiCad 10 Python"""
    k10('python3', inner(os.path.join(HERE, 'route_dump.py')), inner(board), inner(out))
    return json.load(open(out))


def merge(base, old):
    """fixed copper of the new board plus the stored tracks that still fit"""
    s = R(base); L = list(s.it.values()); nets = {p[0] for p in base['pads']}; n = 0
    def clash(t):
        for u in L:
            if u[1] == t[1]: continue
            c = (.15 if is_line(t[1]) == is_line(u[1]) else 1.5) - 1e-5
            if t[0] == 't' and u[0] == 't': d = segseg(t[3:7], u[3:7]) - (t[7] + u[7]) / 2 if t[2] == u[2] else 9
            elif t[0] == 'v' and u[0] == 'v': d = math.hypot(t[2] - u[2], t[3] - u[3]) - (t[4] + u[4]) / 2
            else:
                q, v = (t, u) if t[0] == 't' else (u, t)
                d = math.sqrt(seg_d2(v[2], v[3], *q[3:7])) - q[7] / 2 - v[4] / 2
            if d < c: return True
        a, r, ls = (t[3:7], t[7] / 2, [t[2]]) if t[0] == 't' else ((t[2], t[3], t[2], t[3]), t[4] / 2, range(NL))
        for l2, P, tk, vv in s.keep:                            # keepout areas for tracks (vias are stored with a through-hole layer range)
            if (tk if t[0] == 't' else vv) and set(ls) & set(l2) and (pip(P, a[0], a[1]) or min(segseg(a, (*P[q - 1], *P[q])) for q in range(len(P))) < r): return True
        for i, p in enumerate(s.pads):                          # a part that moved may now sit on an old track
            if p[0] == t[1] or not (p[7] or set(ls) & set(p[3])): continue
            c = (.15 if is_line(t[1]) == is_line(p[0]) else 1.5) - 1e-5; b = s.pbb(i); P = p[4]
            if b[0] - r - c > max(a[0], a[2]) or b[2] + r + c < min(a[0], a[2]) or b[1] - r - c > max(a[1], a[3]) or b[3] + r + c < min(a[1], a[3]): continue
            if pip(P, a[0], a[1]) or min(segseg(a, (*P[q - 1], *P[q])) for q in range(len(P))) < r + c: return True
        return False
    out = dict(base, tracks=list(base['tracks']), vias=list(base['vias']))
    for t in old['tracks']:
        t = [t[0], LN.index(t[1]), *t[2:7], 0]
        if t[0] in nets and not clash(('t', *t)): out['tracks'].append(t)
        else: n += 1
    for v in old['vias']:
        v = [*v[:5], 0]
        if v[0] in nets and not clash(('v', *v)): out['vias'].append(v)
        else: n += 1
    print(f'stored copper kept: {len(out["tracks"]) - len(base["tracks"])} tracks, {len(out["vias"]) - len(base["vias"])} vias, dropped {n}')
    return out


def unused_dogbones(s):
    """nets whose via next to J1 joins nothing but its own short track"""
    o = set()
    for n in s.by:
        if n == 'GND' or any(z[0] == n for z in s.zones): continue
        for k in s.by[n]:
            v = s.it[k]
            if v[0] != 'v' or not v[-1]: continue
            t = [s.it[q] for q in s.by[n] if s.it[q][0] == 't' and seg_d2(v[2], v[3], *s.it[q][3:7]) < (v[4] / 2) ** 2]
            if {q[2] for q in t} == {0} and any(q[-1] and abs(math.hypot(q[5] - q[3], q[6] - q[4]) - .898) < .01 for q in t) and any(s.pads[i][1] == 'J1' for i in s.pn[n]):
                o.add(n)
    return o


def main():
    global B
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--minutes', type=float, default=15)
    ap.add_argument('--fresh', action='store_true', help='forget the stored tracks, keep the stored positions')
    a = ap.parse_args()
    path = os.path.join(HERE, 'routes.json'); tmp = os.path.join(SCR, 'kigen', 'rk-net')
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))      # so that the stored tracks are put back
    for turn in range(4):
        raw = open(path).read() if os.path.exists(path) else ''
        old = json.loads(raw) if raw else dict(place={}, flat=[], tracks=[], vias=[])
        json.dump(dict(old, tracks=[], vias=[]), open(path, 'w'))
        try:
            subprocess.run([sys.executable, '-m', 'kigen.build', os.path.join(HERE, 'rk_net.py'), '--to', 'place'], cwd=TOOLS, env=dict(os.environ, PYTHONPATH=TOOLS, PYTHONDONTWRITEBYTECODE='1'), check=True)
            B = json.load(open(f'{tmp}/build.json'))
            base = dump(os.path.join(HERE, 'rk-net.kicad_pcb'), f'{tmp}/route-in.json')
            s, open_ = route(base if a.fresh and turn == 0 else merge(base, old), a.minutes)
        except BaseException:
            if raw:
                open(path, 'w').write(raw)
            raise
        flat = sorted(set(old.get('flat', [])) | unused_dogbones(s))
        r3 = lambda v: round(v, 3)
        T = sorted([t[1], LN[t[2]], *map(r3, t[3:8])] for t in s.it.values() if t[0] == 't' and not t[-1])
        V = sorted([v[1], *map(r3, v[2:6])] for v in s.it.values() if v[0] == 'v' and not v[-1])
        P = {p['ref']: [r3(p['at'][0]), r3(p['at'][1]), p['rot']] for p in B['parts']}
        with open(path, 'w') as f:
            f.write('{"place": {\n' + ',\n'.join(f'"{k}": {json.dumps(v)}' for k, v in sorted(P.items())) + '},\n"flat": ' + json.dumps(flat) + ',\n"tracks": [\n'
                    + ',\n'.join(map(json.dumps, T)) + '],\n"vias": [\n' + ',\n'.join(map(json.dumps, V)) + ']}\n')
        print(f'routes.json: {len(T)} tracks, {len(V)} vias, {len(P)} positions, nets without a via at J1: {len(flat)}; open nets: {open_ or "none"}', flush=True)
        if open_ or flat == old.get('flat', []):
            break                                   # otherwise build again without the vias at J1 that nothing uses
    return bool(open_)


if __name__ == '__main__':
    sys.exit(main())
