"""BD-1 only. A 50 Hz input and inference benchmark with no robot runtime or servo IO.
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

def trial(net,pad):
    # Simulate home posture, zero velocities, both feet planted. No actuator interface.
    joint_state=np.zeros(28)
    feet=np.ones(2)
    history=np.zeros((3,14))
    target=HOME.copy()
    phase=np.zeros(2)
    timing=[]
    sampled=[]
    action_peaks=[]
    for _ in range(30):
        net.run(None,{"obs":[np.zeros(101)]})
    print("Begin 30 s run",flush=True)
    cpu0=time.process_time()
    start=clock()
    for i in range(N):
        due=start+i*STEP
        remaining=due-clock()
        if remaining>0:
            time.sleep(remaining)
        t0=clock()
        gyro,acc,qnorm=imu_read()
        t1=clock()
        cmd=pad_read(pad)
        t2=clock()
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
        timing.append([t1-t0,t2-t1,t3-t2,t4-t3,done-t0,t0-due,done-due])
    time.sleep(max(0,start+N*STEP-clock()))
    wall=clock()-start
    cpu=time.process_time()-cpu0
    data=np.array(sampled)
    durations=1000*np.array(timing)
    print('cycles',len(data),'wall seconds',round(wall,4),'Hz',round(N/wall,3),'process CPU percent of one core',round(cpu*100/wall,2))
    print('ms                     median      p95      p99      max')
    for name,row in zip(['full imu','xbox','prepare','inference','total work','start lateness','scheduled to done'], durations.T):
        print('%-20s'%name,*(f'{x:8.3f}' for x in np.percentile(row,[50,95,99,100])))
    print('work >20ms',int(sum(durations[:,4]>20)), 'deadline misses',int(sum(durations[:,6]>20)))
    print('pad nonzero direction frames',int(np.any(data[:,:3]!=0,axis=1).sum()),'command range',data[:,:3].min(axis=0),data[:,:3].max(axis=0))
    print('accel m/s2, gyro rad/s, quat norm: min/median/max',np.percentile(data[:,3:],[0,50,100],axis=0))
    print('finite actions',len(action_peaks),'peak absolute value',max(action_peaks),'peak RSS KiB',resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)

check_idle()
policy=Path.home()/'Open_Duck_Mini_Runtime/scripts/BEST_WALK_ONNX_2.onnx'
if hashlib.sha256(policy.read_bytes()).hexdigest()!='3c606f9381a1710cc8fecdb7442787dcbfce3ee9bc02a6f1224774ab2b3a1067':
    raise RuntimeError('wrong policy')
opts=ort.SessionOptions()
threads=int(os.environ.get('BENCH_THREADS',0))
if threads:
    opts.intra_op_num_threads=threads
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
        trial(net,pad)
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
