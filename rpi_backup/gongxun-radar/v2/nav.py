"""Field frame in mm. Heading from +X toward +Y in centidegrees."""
import math,heapq,struct,binascii
def packet(kind,seq,x,y,angle,flag):
    b=struct.pack('<2sBHhhHB',b'FP',kind,seq,x,y,angle,flag)
    return b+struct.pack('<H',binascii.crc_hqx(b,65535))
def poses(buf):
    while len(buf)>=14:
        if buf[:3]!=b'FP\x01' or binascii.crc_hqx(buf[:12],65535)!=int.from_bytes(buf[12:14],'little'):
            del buf[0];continue
        yield struct.unpack('<HhhHB',buf[3:12])
        del buf[:14]
def project(points,origin,pose,angle,dx,dy):
    # Reference field to chassis, then chassis to field
    def turn(x,y,a):
        t=math.radians(a)
        return x*math.cos(t)-y*math.sin(t),x*math.sin(t)+y*math.cos(t)
    for x,y,*rest in points:
        u,v=turn(x-origin[0],y-origin[1],-angle)
        u,v=turn(u+dx,v+dy,pose[2]/100)
        yield [round(u+pose[0]),round(v+pose[1]),*rest]
def plan(start,goal,points,r):
    # corridor clearance for each straight segment including first/last
    def clear(a,b):
        if any(v<r or v>2400-r for v in (*a,*b)):return False
        x,y=a;u=b[0]-x;v=b[1]-y;d=u*u+v*v or 1
        for i,j in points:
            if min(x,b[0])-r<=i<=max(x,b[0])+r and min(y,b[1])-r<=j<=max(y,b[1])+r:
                t=max(0,min(1,((i-x)*u+(j-y)*v)/d))
                if (i-x-t*u)**2+(j-y-t*v)**2<=r*r:return False
        return True
    a=tuple(start);b=tuple(goal)
    if not clear(a,a) or not clear(b,b):return []
    Q=[(0,0,a)];dist={a:0};prev={a:None}
    while Q:
        _,g,p=heapq.heappop(Q)
        if g!=dist[p]:continue
        if clear(p,b):
            route=[b]
            while p is not None:
                route.append(p);p=prev[p]
            return route[::-1]
        for i in (-1,0,1):
            for j in (-1,0,1):
                q=(round(p[0]/100)*100+i*100,round(p[1]/100)*100+j*100)
                h=g+math.dist(p,q)
                if h<dist.get(q,1e9) and clear(p,q):
                    prev[q]=p;dist[q]=h;heapq.heappush(Q,(h+math.dist(q,b),h,q))
    return []
