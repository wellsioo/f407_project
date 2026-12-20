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
        state.update(blank(),target_time=0,pos=None,result=None,fw=None);state.update(port=port,msg='握手中')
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
        if info[2]!=6:raise RuntimeError('协议不符')
        if info[10]:ask(4);time.sleep(.15)
        ask(19,want=142)
        if info[3]!=zone:info=ask(5,bytes([zone]),129)
        if info[3]!=zone:raise RuntimeError('区域未确认')
        state.update(fw='%d.%d'%tuple(info[:2]),zone=zone,pos=unpack('<hh',info[4:8]),msg='正在扫描')
        owned=True;ask(25,b'\1');ask(7 if mode=='once' else 3)
        q=None;grid={};res={};start=last_cloud=clock()
        while True:
            if clock()-last_cloud>3:raise TimeoutError('点云中断，请重新启动扫描')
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
                    last_cloud=clock();state.update(points=pts,rounds=state['rounds']+1,hz=hz/10,stamp=time.time())
                else:state['bad']+=1
                q=None
            elif t in (135,141):
                j=int.from_bytes(b[:4],'little')
                if t==141 and len(b)==5+b[4]:grid[j]=b[5:]
                elif t==135 and len(b)==8+b[7]*8 and not b[6] and (mode!='once' or b[4]==14):
                    res[j]=list(struct.iter_unpack('<hhBBH',b[8:]))
                if j in grid and j in res and len(grid[j])==len(res[j]):
                    state.update(target_time=time.time(),targets=[(*x,g) for x,g in zip(res[j],grid[j])],result=j)
                    grid.clear();res.clear()
                    if mode=='once':state['msg']='14 圈扫描完成';return
                if len(grid)+len(res)>64:raise IOError('方格与坐标未配对')
    finally:
        try:
            if owned:tx(4);tx(25,b'\0');time.sleep(.04)
        finally:os.close(fd)
def worker():
    while True:
        p,z,m=jobs.get()
        try:
            if m=='stop':state['msg']='已停止'
            else:scan(p,z,m)
        except InterruptedError:pass
        except Exception as e:state['msg']=str(e)
