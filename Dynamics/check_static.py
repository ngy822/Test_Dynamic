"""Offline only: no port is opened. Run with Python -B check_static.py."""
import tempfile
from pathlib import Path
import json
from run import monitor, replay, fingerprint, display_row
from ads_k import ADS
from static_k import (load_model, HERE, N, MAGIC, FIXED_POSE, Estimator, coordinates,
                      sensitivity, torch, np, LEGACY, HEADER)

cfg = json.loads((HERE/'settings.json').read_text())
model = load_model()
pos = np.array([51.,-57.,354.,0.])
q = coordinates(pos)
with torch.no_grad():
    x = torch.tensor([*q,0,0,0,0,0,0],dtype=torch.float32)
    gravity = model(x[None])[0].numpy()
dz = [1.3351654,1.6148920]
geometry = (200.,130.,11.4,-1.)


def numeric_arm(q_af, geo):
    # Independently differentiate K height relative to E.
    d, a, ref, direction = geo
    def z(x):
        angle = np.deg2rad(ref)-direction*x
        return (a*np.sin(angle)-d*np.cos(angle))/1000
    return (z(q_af+1e-6)-z(q_af-1e-6))/2e-6


def block(i, phase, mass=0., known=0., config=cfg, run=None):
    start = 13300000000000+i*1000
    data = np.empty((N,10))
    data[:,0] = start+2*np.arange(N)
    data[:,1:5] = pos
    geo = config.get('geometry',geometry)
    h = 9.81*np.array([dz[0],numeric_arm(q[1],geo),dz[1]]) if geo else sensitivity(q,dz,config)
    u = gravity+mass*h
    data[:,5:8] = [-u[0]/92.,-u[1]/19.12,u[2]*.0025*100/(2*np.pi*2.39)]
    data[:,8:] = dz
    return np.r_[MAGIC if geo else LEGACY,start+998,1,phase,known,phase if run is None else run,
                 np.asarray(geo or ()),data.ravel()]


def frames(config,known):
    return ([block(i,1,config=config) for i in range(3)]+
            [block(i,2,7.25,known,config) for i in range(3,6)]+
            [block(i,3,config=config) for i in range(6,9)])


for setting in (cfg,dict(cfg,geometry=(260.,130.,11.4,-1.)),dict(cfg,geometry=None),
                dict(cfg,geometry=None,ek_mm_at_minus1=[150.,80.],rotation_sign=-1)):
    for known in (1.,7.25,85.):
        f = Estimator(model,setting)
        results = np.array([f.update(b) for b in frames(setting,known)])
        assert results[:,2].tolist()==[11,11,15,11,11,0,11,11,0]
        assert np.allclose(results[5,5:8],7.25,atol=1e-5)
        assert np.allclose(results[5,8:11],7.25-known,atol=1e-5)
        assert np.allclose(results[-1,5:8],0,atol=1e-5)
        geo = setting.get('geometry',geometry)
        assert results[5,4]==int(bool(geo or setting.get('ek_mm_at_minus1')))
        assert np.allclose(results[5,14:17],gravity)
        if geo:
            assert np.isclose(results[5,21],9.81*numeric_arm(q[1],geo))
        elif results[5,4]:
            assert np.isclose(results[5,21],-9.81*(.15*np.cos(q[1])+.08*np.sin(q[1])))
        else:
            assert results[5,21]==0

assert np.isclose(sensitivity([0,np.deg2rad(78.6),0],dz,cfg,geometry)[1],1.962)
assert np.isclose(sensitivity([0,np.deg2rad(-11.4),0],dz,cfg,geometry)[1],1.2753)
# The ordinary synthetic fixture lies outside the calibrated AF and BD range.
test_rows = frames(cfg,7.25)
f = Estimator(model,cfg)
out = [f.update(b) for b in test_rows][5]
assert out[36]==0 and out[37]==7 and display_row(out)[-2]==out[7]
for changed_offset in (False,True):
    f = Estimator(model,cfg)
    test_rows = frames(cfg,7.25)
    for block_i,b in enumerate(test_rows[:6]):
        d = b[len(HEADER):].reshape(N,10)
        d[:,1:5] = [60.,-2.457,317.526,1.733]
        if changed_offset:
            b[6] = 250
        if block_i>=3:
            d[:,5] = test_rows[0][len(HEADER)+5]
        out = f.update(b)
    assert out[2]==0 and out[36]==int(not changed_offset) and out[39]==1
    assert np.allclose(out[24:27]@out[30:33],display_row(out)[-2])
    assert np.isclose(out[38],display_row(out)[-2]-7.25)
    assert np.isclose(out[30:33].sum(),1)
    assert np.isclose(out[33],out[25:27].mean())
    if not changed_offset:
        assert np.allclose(out[30:33],cfg['static_calibration']['weights'])
        assert not np.isclose(out[7],display_row(out)[-2])

f=Estimator(model,cfg)
for i in range(6):
    out=f.update(block(i,1,0 if i<3 else 3))
assert out[40]==1 and out[2]==15
assert f.update(block(6,1,run=10))[40]==1
reset = block(7,1,run=11)
reset[2] = 2
assert f.update(reset)[40]==0

f=Estimator(model,cfg)
for b in frames(cfg,7.25)[:6]:
    b[len(HEADER):].reshape(N,10)[:,8]=0
    out=f.update(b)
assert out[37]==6 and out[36]==0 and out[39]==1
assert np.isfinite(out).all()
for case in [10,12,13,14,16,17,19,20]:
    f = Estimator(model,cfg)
    for i,b in enumerate(frames(cfg,10.)[:6]):
        d = b[len(HEADER):].reshape(N,10)
        if i>=3:
            if case==10: d[0,0]+=1
            if case==12: d[0,2]+=1
            if case==13: d[0:250,5]+=10
            if case==14: d[:,8:]=0; d[:,2]=-1; b[6]=0; b[8]=90
            if case==16: b[2]=2
            if case==17: d[:,4]+=1
            if case==19: b[6]=-1
            if case==20: b[6]=250
        out = f.update(b)
    assert out[2]==(16 if case==20 else case), (case,out)
    assert np.all(display_row(out)[-2:]==0)

# Stop after a three-axis change: different position, different Jacobian,
# fresh gravity and a 70 kg load. Initial reference intentionally biased.
def pose_block(i, phase, kg, known, run):
    pose = [79.714,-15.,358.864,0.]
    new_q = coordinates(pose)
    with torch.no_grad():
        g = model.rigid.factors(torch.tensor(new_q,dtype=torch.float32))[1][1].numpy()
    deriv = [1.59,1.52]
    h = 9.81*np.array([deriv[0],numeric_arm(new_q[1],geometry),deriv[1]])
    u = g+kg*h
    b = block(i,phase,known=known,run=run)
    data = b[len(HEADER):].reshape(N,10)
    data[:,1:5] = pose
    data[:,5:8] = [-u[0]/92.,-u[1]/19.12,u[2]*.0025*100/(2*np.pi*2.39)]
    data[:,8:] = deriv
    return b


for label in (0.,70.,99.):
    est = Estimator(model,cfg)
    for i in range(3):
        out = est.update(block(i,1,2.))
    assert out[2]==15
    for i in range(20,23):
        out=est.update(pose_block(i,2,70.,label,4))
        if i<22:
            assert out[2]==11 and out[41]==0
    assert out[2]==0 and out[41]==3 and out[3]==1 and out[36]==0
    assert np.allclose(out[42:45],[28.714,42.,4.864])
    assert np.allclose(out[24:27],70) and np.allclose(out[6:8],0)
    assert np.allclose(display_row(out)[-2:],[70.,686.7])
    # Unload here, then return to the initial pose without retaring.
    for i in range(26,29):
        out=est.update(pose_block(i,3,0.,0.,5))
    assert out[41]==3 and abs(display_row(out)[-2])<1e-5
    for i in range(36,39):
        out=est.update(block(i,3,2.,run=6))
    assert out[41]==1 and abs(display_row(out)[-2])<1e-5
for protocol in (MAGIC,FIXED_POSE):
    est = Estimator(model,cfg)
    for i in range(6):
        b=block(i,1) if i<3 else pose_block(i,2,70.,70.,4)
        b[0]=protocol
        out=est.update(b)
    assert out[2]==(0 if protocol==MAGIC else 17)

class Sim:
    def __init__(self):
        self.queue = iter(frames(cfg,7.25))
        self.replies = []

    def poll(self,last):
        return next(self.queue)

    def publish(self,out):
        self.replies.append(display_row(out))
        return True


sim = Sim()
with tempfile.TemporaryDirectory() as tmp:
    folder = Path(tmp)
    (folder/'session.json').write_text(json.dumps(dict(settings=cfg,sha256=fingerprint())))
    try:
        monitor(sim,folder,cfg,model)
    except StopIteration:
        pass
    output = replay(folder)
    assert np.allclose(output,sim.replies)
    assert np.allclose(output[5,-2:],[7.25,71.1225])
    assert np.allclose(output[8,-2:],0,atol=1e-5)
sim = Sim()
sim.queue = iter([block(i,1) for i in range(3)]+
                 [pose_block(i,2,70.,70.,2) for i in range(10,13)])
with tempfile.TemporaryDirectory() as tmp:
    folder = Path(tmp)
    (folder/'session.json').write_text(json.dumps(dict(settings=cfg,sha256=fingerprint())))
    try:
        monitor(sim,folder,cfg,model)
    except StopIteration:
        pass
    output = replay(folder)
    assert np.allclose(output,sim.replies) and output[-1,41]==3
    assert np.allclose(output[-1,-2:],[70.,686.7])

# A new publication while a read is in progress must discard the old data.
transport = ADS.__new__(ADS)
frame = block(0,1)
reads = iter([[frame[1]],frame,[frame[1]+1000]])
transport.read = lambda key,n: next(reads)
assert transport.poll(0) is None
transport.read = lambda key,n: [0.]
assert not transport.publish(results[-1])
print("PASS: gravity, static weights, fallback, baseline drift, axis diagnostics, mass independence, unload, invalid gates, ADS staleness, raw replay")

