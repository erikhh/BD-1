"""BD-1 only. A 50 Hz input and inference benchmark with READ-only STS3215 feedback.
Run via the Pi's runtime .venv interpreter (-I -B). The only sensor setting
changed is BNO055 mode, from CONFIG to NDOF, then restored in finally.
"""
import hashlib
import sys
import resource
import ctypes as c, fcntl, os, subprocess, socket, time
import struct, math, json, signal
from time import perf_counter as clock
from pathlib import Path

if socket.gethostname() != 'BD-1' or Path('/sys/bus/i2c/devices/i2c-1/name').read_text().strip() != '1.i2c':
    sys.exit('Expected BD-1 with software I2C bus 1')
os.environ.update(SDL_VIDEODRIVER='dummy', SDL_AUDIODRIVER='dummy', PYGAME_HIDE_SUPPORT_PROMPT='1')
import pygame
import numpy as np
import onnxruntime as ort

class Msg(c.Structure):
    _fields_ = [('addr', c.c_uint16), ('flags', c.c_uint16), ('length', c.c_uint16), ('buf',c.c_void_p)]
class Batch(c.Structure):
    _fields_ = [('msgs', c.POINTER(Msg)), ('n', c.c_uint32)]

def read(reg,n):
    ptr=c.c_ubyte(reg)
    out=(c.c_ubyte*n)()
    msgs=(Msg*2)(Msg(0x28,0,1,c.addressof(ptr)), Msg(0x28,1,n,c.addressof(out)))
    if fcntl.ioctl(fd,0x0707,Batch(msgs,2))!=2: raise OSError("partial read")
    return bytes(out)
def mode_write(mode):
    if mode not in (0x00,0x0c): raise ValueError(mode)
    payload=(c.c_ubyte*2)(0x3d,mode)
    msgs=(Msg*1)(Msg(0x28,0,2,c.addressof(payload)))
    if fcntl.ioctl(fd,0x0707,Batch(msgs,1))!=1: raise OSError("mode write failed")
def health():
    return json.loads(subprocess.check_output(['curl','-fsS','--max-time','3','http://127.0.0.1:8000/api/health']))

HOME = np.array([.002,.053,-.63,1.368,-.784,0,0,0,0,-.003,-.065,.635,1.379,-.796])
STEP = .020
N = 1500

def check_idle():
    state=health()
    if state.get("walking") is not False or state.get("paused") is not False:
        raise RuntimeError("Walk not idle")
    if subprocess.run(["fuser","/dev/i2c-1"]).returncode != 1:
        raise RuntimeError("IMU bus occupied or unavailable")

def imu_read():
    result=[]
    for reg, count in [(0x14,6),(0x08,6),(0x20,8)]:
        if read(0x3d,1)[0] != 12:
            raise RuntimeError('Unexpected mode readback')
        result.append(read(reg,count))
    # pi config imu_upside_down=False, implement axis remap in software only
    x,y,z=struct.unpack('<hhh',result[0])
    gyro=np.array([-y,x,z])*math.pi/(16*180)
    x,y,z=struct.unpack('<hhh',result[1])
    acc=np.array([-y,x,z])/100
    qnorm=math.hypot(*struct.unpack('<hhhh',result[2]))/16384
    return gyro,acc,qnorm

def pad_read(pad):
    events=pygame.event.get()
    if pygame.joystick.get_count()!=1 or any(e.type==pygame.JOYDEVICEREMOVED for e in events):
        raise RuntimeError('Pad disconnected')
    values=[pad.get_axis(j) for j in range(6)]
    return np.round([-.15*values[1],-.2*values[0],-values[2],0,0,0,0],3)

import select
import termios
from contextlib import contextmanager

IDS = (20,21,22,23,24,30,31,32,33,10,11,12,13,14)
LEG = ('hip_yaw','hip_roll','hip_pitch','knee','ankle')
NAMES = (['left_'+j for j in LEG]+['neck_pitch','head_pitch','head_yaw','head_roll']
         +['right_'+j for j in LEG])
cfg=json.loads((Path.home()/'duck_config.json').read_text())
if any(cfg.get(k) for k in ('legs_swapped','swapped_pairs','servo_ids','imu_upside_down')):
    sys.exit('Check hardware mapping before running')
OFFSETS=np.array([cfg['joints_offsets'][j] for j in NAMES])
SIGNS=np.array([cfg.get('joints_signs',{}).get(j,1) for j in NAMES])
if not np.isfinite(OFFSETS).all() or not np.isin(SIGNS,[-1,1]).all():
    sys.exit("Invalid joint calibration")

# Only prebuilt unicast instruction 0x02 packets. The action array is never passed here.
def request(mid,address,count):
    if mid not in IDS or (address,count) not in ((40,26),(56,2),(58,2),(56,4)):
        raise ValueError("Unexpected read")
    body=bytes((mid,4,0x02,address,count))
    return b'\xff\xff'+body+bytes((~sum(body)&255,))
READS={(m,a,n):request(m,a,n) for m in IDS for a,n in ((40,26),(56,2),(58,2),(56,4))}
# Replies per ID whose error byte had only bit 0, the voltage flag. Diagnostic only.
voltage_flags=dict.fromkeys(IDS,0)
def feedback(bus,mid,address,count):
    pkt=READS[mid,address,count]
    if os.write(bus,pkt)!=8:
        raise IOError("short READ request")
    limit=clock()+0.05
    length=count+6
    reply=b''
    while len(reply)<length:
        wait=limit-clock()
        if wait<=0 or not select.select([bus],[],[],wait)[0]:
            raise TimeoutError(f"servo {mid} reg {address}, timeout, {reply.hex()}")
        chunk=os.read(bus,length-len(reply))
        if not chunk:
            raise OSError("adapter closed")
        reply+=chunk
    if reply[:4]!=bytes([255,255,mid,count+2]) or sum(reply[2:])&255!=255 or reply[4]&~1:
        raise IOError(f"bad servo {mid} reply {reply.hex()}")
    voltage_flags[mid]+=reply[4]
    return reply[5:-1]

def survey(bus,label):
    rows=[feedback(bus,m,40,26) for m in IDS]
    print(label,'IDs',IDS,'ticks',[int.from_bytes(r[16:18],'little') for r in rows])
    print('torque',[r[0] for r in rows], 'status',[r[25] for r in rows])
    print('volts',[r[22]/10 for r in rows],'temperatures',[r[23] for r in rows])
    print('voltage flag replies so far',[voltage_flags[m] for m in IDS],flush=True)
    if any(r[0] or r[25]&~1 for r in rows):
        raise RuntimeError("Unexpected torque or servo status")

@contextmanager
def servo_bus():
    serial_id = Path(__file__).with_name("adapter.local").read_text(encoding="ascii").strip()
    if not serial_id.isalnum():
        raise ValueError("Expected the USB adapter serial number in adapter.local")
    dev=Path(f'/dev/serial/by-id/usb-1a86_USB_Single_Serial_{serial_id}-if00').resolve(strict=True)
    parent=(Path('/sys/class/tty')/dev.name/'device').resolve().parent
    if not dev.name.startswith('ttyACM') or tuple((parent/k).read_text().strip().lower() for k in ('idVendor','idProduct','serial'))!=('1a86','55d3',serial_id.lower()):
        raise RuntimeError("Adapter mismatch")
    if subprocess.run(['fuser',str(dev)]).returncode!=1:
        raise RuntimeError('adapter in use')
    bus=os.open(dev,os.O_NOCTTY|os.O_RDWR|os.O_NONBLOCK)
    try:
        fcntl.ioctl(bus,termios.TIOCEXCL)
        old=termios.tcgetattr(bus)
        params=termios.tcgetattr(bus)
        params[:6]=[0,0,termios.CS8|termios.CREAD|termios.CLOCAL,0,termios.B1000000,termios.B1000000]
        params[6][termios.VMIN]=1
        params[6][termios.VTIME]=0
        termios.tcsetattr(bus,termios.TCSANOW,params)
        termios.tcflush(bus,termios.TCIFLUSH)
        survey(bus,'before')
        try:
            yield bus
        finally:
            survey(bus,'after')
    finally:
        try:
            if 'old' in locals():
                termios.tcsetattr(bus,termios.TCSANOW,old)
        finally:
            os.close(bus)

def joints(bus,combined):
    if combined:
        pos,vel=zip(*(struct.unpack('<HH',feedback(bus,m,56,4)) for m in IDS))
    else:
        pos=[int.from_bytes(feedback(bus,m,56,2),'little') for m in IDS]
        vel=[int.from_bytes(feedback(bus,m,58,2),'little') for m in IDS]
    if max(pos)>4095:
        raise ValueError('tick out of range')
    q=(np.array(pos)*math.tau/4096-math.pi-OFFSETS)*SIGNS
    v=np.array([-(s&32767) if s&32768 else s for s in vel])*math.tau/4095*SIGNS
    return np.concatenate((np.round(q,3)-HOME,np.round(v,3)*.05))

def trial(net,pad,bus,combined):
    # Foot contacts remain fixed as in the original inference-only test.
    feet=np.ones(2)
    history=np.zeros((3,14))
    target=HOME.copy()
    phase=np.zeros(2)
    timing=[]
    sampled=[]
    action_peaks=[]
    for _ in range(30):
        net.run(None,{"obs":[np.zeros(101)]})
    print("Begin",N,"iterations,",14 if combined else 28,"servo READs per cycle",flush=True)
    servo_data=[]
    cpu0=time.process_time()
    start=clock()
    due=start
    for i in range(N):
        remaining=due-clock()
        if remaining>0:
            time.sleep(remaining)
        t0=clock()
        gyro,acc,qnorm=imu_read()
        t1=clock()
        cmd=pad_read(pad)
        t2=clock()
        joint_state=joints(bus,combined)
        ts=clock()
        servo_data.append(joint_state)
        obs=np.concatenate((gyro,acc,cmd,joint_state,history.ravel(),target,feet,phase))
        p=math.tau*((i+1)%27)/27
        phase[:]=math.cos(p),math.sin(p)
        t3=clock()
        action=net.run(None,{"obs":[obs]})[0][0]
        t4=clock()
        if action.shape!=(14,) or not np.isfinite(action).all():
            raise RuntimeError("Invalid output")
        history[1:]=history[:-1].copy()
        history[0]=action
        target=HOME+.25*action
        action_peaks.append(float(np.max(np.abs(action))))
        sampled.append([*cmd[:3],math.hypot(*acc),math.hypot(*gyro),qnorm])
        done=clock()
        timing.append([t1-t0,t2-t1,t3-ts,t4-t3,done-t0,t0-due,done-due,ts-t2])
        due=max(due+STEP,done)  # no accumulating lateness after overruns
    time.sleep(max(0,due-clock()))
    wall=clock()-start
    cpu=time.process_time()-cpu0
    data=np.array(sampled)
    durations=1000*np.array(timing)
    print('cycles',len(data),'wall seconds',round(wall,4),'Hz',round(N/wall,3),'process CPU percent of one core',round(cpu*100/wall,2))
    print('ms                     median      p95      p99      max')
    for name,row in zip(['full imu','xbox','prepare','inference','total work','start lateness','scheduled to done','servos+conversion'], durations.T):
        print('%-20s'%name,*(f'{x:8.3f}' for x in np.percentile(row,[50,95,99,100])))
    print('work >20ms',int(sum(durations[:,4]>20)), 'deadline misses',int(sum(durations[:,6]>20)))
    print('servo replies',N*(14 if combined else 28),'of',N*(14 if combined else 28),
          'max abs velocity rad/s',round(float(np.max(np.abs(np.array(servo_data)[:,14:]))/.05),4))
    print('pad nonzero direction frames',int(np.any(data[:,:3]!=0,axis=1).sum()),'command range',data[:,:3].min(axis=0),data[:,:3].max(axis=0))
    print('accel m/s2, gyro rad/s, quat norm: min/median/max',np.percentile(data[:,3:],[0,50,100],axis=0))
    print('finite actions',len(action_peaks),'peak absolute value',max(action_peaks),'peak RSS KiB',resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)

check_idle()
policy=Path.home()/'Open_Duck_Mini_Runtime/scripts/BEST_WALK_ONNX_2.onnx'
if hashlib.sha256(policy.read_bytes()).hexdigest()!='3c606f9381a1710cc8fecdb7442787dcbfce3ee9bc02a6f1224774ab2b3a1067':
    raise RuntimeError('wrong policy')
opts=ort.SessionOptions()
threads=1
opts.intra_op_num_threads=1
opts.inter_op_num_threads=1
net=ort.InferenceSession(str(policy),sess_options=opts,providers=['CPUExecutionProvider'])
print('ORT',ort.__version__,'threads',threads or 'default',net.get_inputs()[0].shape,net.get_outputs()[0].shape,flush=True)
pygame.display.init()
pygame.joystick.init()
if pygame.joystick.get_count()!=1:
    raise RuntimeError('Expected one gamepad')
pad=pygame.joystick.Joystick(0)
if 'xbox' not in pad.get_name().lower() or pad.get_numaxes()<6:
    raise RuntimeError('Unexpected joystick')
print(pad.get_name(),pad_read(pad),flush=True)
check_idle()
fd=os.open('/dev/i2c-1',os.O_RDWR)
try:
    for _ in range(3):
        if read(0,8)!=bytes.fromhex('a0fb320f11031500') or read(0x3d,1)[0]&15 or read(0x3b,1)[0]&3 or read(0x41,2)!=bytes([0x24,0]):
            raise RuntimeError('Unexpected chip, mode, units or mapping')
    signal.signal(signal.SIGHUP,signal.SIG_IGN)
    signal.signal(signal.SIGPIPE,signal.SIG_IGN)
    try:
        mode_write(12)
        time.sleep(1)
        if read(0x39,1)[0]!=5:
            raise RuntimeError('fusion not ready')
        with servo_bus() as bus:
            trial(net,pad,bus,False)
            trial(net,pad,bus,True)
    finally:
        mode_write(0)
        time.sleep(.1)
        restored=[read(0x3d,1)[0]&15 for _ in range(5)]
        print('restored mode:',restored)
        if any(restored): raise RuntimeError('check IMU mode')
finally:
    os.close(fd)
    pygame.quit()
print('Walk after:',health()['walking'])
