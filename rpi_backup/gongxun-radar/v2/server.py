import sys,os,time,threading,json,urllib.request,struct,argparse
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
from nav import *
ap=argparse.ArgumentParser()
ap.add_argument('--bridge',action='store_true')
ap.add_argument('--mcu')
ap.add_argument('--mount',nargs=3,type=float,metavar=('REF_DEG','DX','DY'))
ap.add_argument('--radius',type=int,default=220)
args=ap.parse_args()
assert 50<=args.radius<=600
if args.mcu and not args.mount:ap.error("Specify --mount REF_DEG DX DY for vehicle radar")
if not args.bridge:
    import radar,termios,tty,fcntl
    threading.Thread(target=radar.worker,daemon=True).start()
else:assert not args.mcu
now=time.monotonic
pose=None;received=0;link='未连接';goal=None;route=[];out={};deadline=0
def uart():
    global link,received,pose
    while True:
        fd=None
        try:
            fd=os.open(args.mcu,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
            fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB);tty.setraw(fd)
            a=termios.tcgetattr(fd);a[4]=a[5]=termios.B115200
            a[2]=termios.CS8|termios.CREAD|termios.CLOCAL
            termios.tcsetattr(fd,termios.TCSAFLUSH,a)
            buf=bytearray();last=None;sent=0;i=0;link='等待位姿'
            while True:
                try:
                    data=os.read(fd,4096)
                    if not data:raise IOError('串口断开')
                    buf.extend(data)
                except BlockingIOError:pass
                for n,x,y,h,v in poses(buf):
                    if n==last:continue
                    last=n
                    pose=[x,y,h] if v==1 and 0<=x<=2400 and 0<=y<=2400 and h<36000 else None
                    received=now()
                if now()-sent>=.1:
                    valid=pose and now()-received<.3
                    link='已同步' if valid else '定位无效或超时'
                    path=route
                    ok=bool(valid and now()<deadline and len(path)>1 and math.dist(path[0],pose[:2])<60)
                    x,y=path[1] if ok else (0,0)
                    if os.write(fd,packet(2,i,x,y,0,int(ok)))!=14:raise IOError('短写')
                    sent=now();i=(i+1)%65536
                time.sleep(.01)
        except Exception as e:link=str(e);pose=None
        finally:
            if fd is not None:os.close(fd)
        time.sleep(1)
def update():
    global out,route,deadline
    while True:
        try:
            if args.bridge:
                with urllib.request.urlopen('http://127.0.0.1:8765/state',timeout=1) as resp:s=json.load(resp)
            else:
                s=dict(radar.state,ports=[p for p in radar.ports() if not args.mcu or os.path.realpath(p)!=os.path.realpath(args.mcu)])
            age=time.time()-s.get('stamp',0);fresh=0<=age<.55 and s.get('msg')=='正在扫描'
            car=pose if now()-received<.3 else None
            g=goal;path=[];why='等待雷达数据' if not fresh else '等待定位'
            if car and args.mount and s.get('pos') and fresh:
                s['points']=list(project(s['points'],s['pos'],car,*args.mount))
                s['targets']=[] # aggregated multi-turn results do not follow the moving chassis
                s['pos']=list(project([s['pos']],s['pos'],car,*args.mount))[0]
            elif args.mount:why='等待定位，显示雷达参考坐标'
            if fresh and car and s.get("pos") and s.get('points'):
                why='点击地图设定目标'
                if g:
                    cells={(round(x/25)*25,round(y/25)*25) for x,y,*_ in s['points']}
                    if not args.mount and 0<=time.time()-s.get('target_time',0)<.55:
                        cells.update((x,y) for x,y,*_ in s['targets'])
                    path=plan(car[:2],g,cells,args.radius+18)
                    why='路径建议' if path else '净空不足或无可用路径'
            route=path;deadline=now()+max(0,.55-age)-.05 if path else 0
            out=dict(s,car=car,goal=g,path=path,why=why,link=link,fresh=fresh,radius=args.radius,mobile=bool(args.mount))
        except Exception as e:route=[];deadline=0;out=dict(error=str(e))
        time.sleep(.11)
class Handler(BaseHTTPRequestHandler):
    def log_message(self,*a):pass
    def reply(self,data,mime='application/json'):
        self.send_response(200);self.send_header('Content-Type',mime);self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(data)
    def do_GET(self):
        if self.path=='/':self.reply(Path(__file__).with_name('index.html').read_bytes(),'text/html;charset=utf-8')
        elif self.path=='/state':self.reply(json.dumps(out).encode())
        else:self.send_error(404)
    def do_POST(self):
        global goal,route,deadline
        if self.headers.get('Origin') not in ('http://127.0.0.1:8766','http://127.0.0.1:8767') or self.headers.get('X-Pi')!='scan':return self.send_error(403)
        try:
            b=self.rfile.read(min(512,int(self.headers['Content-Length'])));v=json.loads(b)
            if self.path=='/goal':
                if v!=[] and not(len(v)==2 and all(type(x)==int and 0<=x<=2400 for x in v)):raise ValueError()
                deadline=0;route=[];goal=v or None
            elif self.path=='/run':
                p,z,m=v
                if z not in (1,2) or m not in ('live','once','stop') or (m!='stop' and p not in out['ports']):raise ValueError()
                if args.bridge:
                    req=urllib.request.Request('http://127.0.0.1:8765/run',b,{'Origin':'http://127.0.0.1:8765','X-Pi':'scan'})
                    urllib.request.urlopen(req,timeout=2).close()
                else:radar.jobs.put_nowait(v)
            else:raise ValueError()
        except Exception:return self.send_error(400)
        self.reply(b'{}')
srv=ThreadingHTTPServer(('127.0.0.1',8766),Handler)
if args.mcu:threading.Thread(target=uart,daemon=True).start()
threading.Thread(target=update,daemon=True).start()
print('http://127.0.0.1:8766',flush=True)
try:srv.serve_forever()
finally:
    if not args.bridge:radar.jobs.put(('',1,'stop'));time.sleep(.4)

