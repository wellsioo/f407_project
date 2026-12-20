#!/usr/bin/env python3
"""Linux / Python 3.10+ • 雷达协议 6 • 只在回环接口提供服务"""
import os,tty,termios,struct,binascii,select,time,queue,threading,json,glob,sys,fcntl
from http.server import BaseHTTPRequestHandler,HTTPServer
clock=time.monotonic
pack,unpack=struct.pack,struct.unpack
def wire(c,i,p=b''):
    b=pack('<2sBBBHH',b'LR',6,1,c,i,len(p))+p
    b+=pack('<H',binascii.crc_hqx(b,65535))
    return b''.join(bytes([len(x)+1])+x for x in b.split(b'\0'))+b'\0'
def decode(b):
    r=b''
    while b:
        n=b[0]
        if not 0<n<=len(b): raise ValueError()
        r+=b[1:n];b=b[n:]
        if b:r+=b'\0'
    if len(r)<11 or r[:4]!=b'LR\x06\x01' or int.from_bytes(r[7:9],'little')!=len(r)-11 or binascii.crc_hqx(r[:-2],65535)!=int.from_bytes(r[-2:],'little'):raise ValueError()
    return r[4],r[9:-2]
assert wire(1,0)==bytes.fromhex('064c5206010101010103adf800')
def blank():
    return dict(msg='等待连接',points=[],targets=[],rounds=0,bad=0,hz=0,port='',stamp=0)
state=blank()
jobs=queue.Queue(2)
def ports():return sorted(glob.glob('/dev/ttyUSB[0-9]*')+glob.glob('/dev/ttyACM[0-9]*'))
def scan(port,zone,mode):
    if port not in ports():raise RuntimeError('请插入 CH340 并刷新页面')
    fd=os.open(port,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
    seq=0
    def tx(c,p=b''):
        nonlocal seq
        w=wire(c,seq,p);seq=(seq+1)%65536
        if os.write(fd,w)!=len(w):raise IOError('串口写入不完整')
    owned=False
    try:
        fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        tty.setraw(fd)
        a=termios.tcgetattr(fd);a[4]=a[5]=termios.B115200
        a[2]=termios.CS8|termios.CREAD|termios.CLOCAL
        termios.tcsetattr(fd,termios.TCSAFLUSH,a)
        state.clear();state.update(blank());state.update(port=port,msg='握手中')
        buf=b'';hb=hello=last=clock()
        def recv():
            nonlocal buf,hb,hello,last
            if not jobs.empty():return -1,b''
            t=clock()
            if t-last>5:raise TimeoutError('5 秒无回复')
            if t-hb>=.47:tx(2);hb=t
            if t-hello>=1.8:tx(1);hello=t
            if b'\0' not in buf:
                if not select.select([fd],[],[],.025)[0]:return 0,b''
                data=os.read(fd,4096)
                if not data:raise IOError('串口断开')
                buf+=data
                if len(buf)>8192:raise IOError('无有效帧边界')
                if b'\0' not in buf:return 0,b''
            b,buf=buf.split(b'\0',1)
            try:event=decode(b)
            except ValueError:
                state['bad']+=1;return 0,b''
            last=clock()
            if event[0]==0x8c:raise RuntimeError('设备错误 '+event[1].hex())
            return event
        def ask(c,p=b'',want=None):
            tx(c,p);ack=False;ans=None;start=retry=clock()
            while clock()-start<1.5:
                t,b=recv()
                if t==-1:raise InterruptedError()
                if c==1 and clock()-retry>.2:tx(1);retry=clock()
                if t==130 and b[0]==c:
                    if b[1]:raise RuntimeError('命令 %02x 被拒绝 %s'%(c,b.hex()))
                    ack=True
                if t==want:ans=b
                if ack and (not want or ans is not None):return ans
            raise TimeoutError('命令 %02x 超时，请检查供电、串口、节点 1'%c)
        info=ask(1,want=129)
        if info[2]!=6 or info[10]:raise RuntimeError('协议不符或雷达正在运行')
        ask(19,want=142)
        if info[3]!=zone:info=ask(5,bytes([zone]),129)
        if info[3]!=zone:raise RuntimeError('区域未确认')
        state.update(fw='%d.%d'%tuple(info[:2]),zone=zone,pos=unpack('<hh',info[4:8]),msg='正在扫描')
        owned=True;ask(25,b'\1');ask(7 if mode=='once' else 3)
        q=None;grid={};res={};start=clock()
        while True:
            if mode=='once' and clock()-start>9:raise TimeoutError('扫描超时')
            t,b=recv()
            if t==-1:break
            if t==132:
                if q is not None:state['bad']+=1
                q,_,hz,n,_=unpack('<IIHHH',b);pts=[None]*n
            elif t==133:
                j,o,k=unpack('<IHB',b[:7])
                if j!=q or o+k>n or len(b)!=7+k*5:state['bad']+=1;q=None;continue
                for i,x in enumerate(struct.iter_unpack('<hhB',b[7:]),o):
                    if pts[i] not in (None,x):raise ValueError('点云重复冲突')
                    pts[i]=x
            elif t==134:
                j,m,v,_=unpack('<IHBH',b)
                if q==j and n==m and not v and None not in pts:
                    state.update(points=pts,rounds=state['rounds']+1,hz=hz/10,stamp=time.time())
                else:state['bad']+=1
                q=None
            elif t in (135,141):
                j=int.from_bytes(b[:4],'little')
                if t==141 and len(b)==5+b[4]:grid[j]=b[5:]
                elif t==135 and len(b)==8+b[7]*8 and not b[6] and (mode!='once' or b[4]==14):
                    res[j]=list(struct.iter_unpack('<hhBBH',b[8:]))
                if j in grid and j in res and len(grid[j])==len(res[j]):
                    state.update(targets=[(*x,g) for x,g in zip(res[j],grid[j])],result=j)
                    grid.clear();res.clear()
                    if mode=='once':state['msg']='14 圈扫描完成';return
                if len(grid)+len(res)>64:raise IOError('方格与坐标未配对')
    finally:
        try:
            if owned:tx(4);tx(25,b'\0');termios.tcdrain(fd)
        finally:os.close(fd)
def worker():
    while True:
        p,z,m=jobs.get()
        try:
            if m=='stop':state['msg']='已停止'
            else:scan(p,z,m)
        except InterruptedError:pass
        except Exception as e:state['msg']=str(e)
page="""<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>工训雷达 · Pi 5</title><style>
body{background:#091421;color:#def0ff;font:15px system-ui;margin:4% auto;width:92%;max-width:1080px}header,section{display:flex;flex-wrap:wrap;gap:12px;align-items:center}
button,select{padding:11px;border:1px solid #37506b;border-radius:9px;background:#142b41;color:white;cursor:pointer}button:hover{border-color:cyan}b,small{color:#50e1c4}button:first-of-type{background:#50e1c4;color:#082234}canvas{width:min(100%,600px);background:#101f30;border-radius:14px}article{flex:auto}td,th{text-align:right;padding:10px;border-bottom:1px solid #273949}p{color:#a9c2d7}table{width:100%}</style>
<small>PI 5　 /　 UART　115200　 /　 ID 01</small><h2>工训雷达　<span style="font-weight:400">桌面测试</span></h2>
<header><select id="port"></select><select id="zone"><option value="1">启停区 1</option><option value="2">启停区 2</option></select>
<button onclick="go('once')">单次 14 圈</button><button onclick="go('live')">持续扫描</button><button onclick="go('stop')">停止并释放串口</button><button onclick="location.href='/snapshot'">导出快照</button></header>
<p id="statusline"></p><section><canvas id="plot" width="760" height="760"></canvas><article><b id="stats"></b>
<h3>障碍物　·　毫米</h3><table><thead><tr><th>编号</th><th>X</th><th>Y</th><th>方格</th><th>置信度</th></tr></thead><tbody id="rows"></tbody></table>
<p>青色为点云，橙色为目标，白色为雷达。<br>参考网格为 5 × 5，边长 480 mm。<br>未校准时，坐标仅用于观察变化。<br>停止后保留最后一帧，离开前请点停止。</p></article></section>
<script>
const el=id=>document.getElementById(id),c=el('plot').getContext('2d')
async function go(m){let r=await fetch('/run',{method:'POST',headers:{'X-Pi':'scan'},body:JSON.stringify([el('port').value,+el('zone').value,m])});if(!r.ok)alert('操作未接受，请稍后重试')}
async function poll(){
try{let a=await (await fetch('/state')).json(),p=el('port')
if(p.dataset.last!=a.ports.join('|')||!p.options.length){p.dataset.last=a.ports.join('|');p.replaceChildren(...(a.ports.length?a.ports:['未找到串口']).map(x=>new Option(x)))}
el('statusline').textContent=[a.msg,a.port,a.fw?'固件 '+a.fw+' · 区域 '+a.zone:'','异常帧 '+a.bad,a.stamp?'末帧 '+new Date(a.stamp*1000).toLocaleTimeString():''].join('　')
el('stats').textContent=a.hz+' Hz　 /　'+a.rounds+' 圈　 /　末圈 '+a.points.length+' 点'
c.clearRect(0,0,760,760);c.font='16px monospace';c.fillStyle='#96b1c8';c.strokeStyle='#36516b'
for(let i=0;i<=5;i++){let x=64+i*128;c.strokeRect(x,48,1,640);c.strokeRect(64,x-16,640,1);c.fillText(i*480,x-9,716);c.fillText(i*480,10,693-i*128)}
function dot([x,y],r,color,label){x=64+x/3.75;y=688-y/3.75;c.fillStyle=color;c.beginPath();c.arc(x,y,r,0,7);c.fill();if(label)c.fillText(label,x+10,y+5)}
a.points.forEach(v=>dot(v,3,'#50e1c4'));if(a.pos)dot(a.pos,7,'white','R')
el('rows').innerHTML=a.targets.map((v,i)=>{dot(v,7,'#ffac56',i+1);return '<tr>'+[i+1,v[0],v[1],v[5]==255?'—':v[5],v[3]+'%'].map(x=>'<td>'+x+'</td>').join('')+'</tr>'}).join('')
}catch(e){el('statusline').textContent='连接中断，请检查 SSH 隧道'}setTimeout(poll,180)}
poll()</script>"""
class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def reply(self,data,mime):
        self.send_response(200);self.send_header('Content-Type',mime);self.send_header('Cache-Control','no-store')
        if self.path=='/snapshot':self.send_header('Content-Disposition','attachment; filename=radar.json')
        self.end_headers();self.wfile.write(data.encode())
    def do_GET(self):
        if self.path=='/':self.reply(page,'text/html;charset=utf-8')
        elif self.path in ['/state','/snapshot']:self.reply(json.dumps(dict(state,ports=ports())),'application/json')
        else:self.send_error(404)
    def do_POST(self):
        if self.path!='/run' or self.headers.get('X-Pi')!='scan' or self.headers.get('Origin')!='http://127.0.0.1:8765':return self.send_error(403)
        try:
            p,z,m=json.loads(self.rfile.read(min(256,int(self.headers['Content-Length']))))
            if z not in [1,2] or m not in ['once','live','stop']:raise ValueError()
            jobs.put_nowait((p,z,m))
        except Exception:return self.send_error(400)
        self.reply('{}','application/json')
if __name__=='__main__':
    server=HTTPServer(('127.0.0.1',8765),Handler)
    thread=threading.Thread(target=worker,daemon=True);thread.start()
    print('http://127.0.0.1:8765',ports(),flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:
        jobs.put(('',1,'stop'));time.sleep(.4);server.server_close()
