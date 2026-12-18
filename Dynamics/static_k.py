"""Static, vertical increment at K. Order AC, AF, BD. No motion commands."""
import os
os.environ.setdefault("MKL_THREADING_LAYER", "SEQUENTIAL")
from collections import deque
from pathlib import Path
import numpy as np
import torch
from models import BasePINN

HERE = Path(__file__).resolve().parent
MAGIC = 26121603
FIXED_POSE = 26121602
PREVIOUS = 26121601
LEGACY = 26121301
HEADER = "protocol end_ms session phase known_kg run k_offset_mm k_along_mm ej_ref_deg ej_dir".split()
N = 500
SCALE = np.array([-11.5*800, -2.39*800, 2.39*2*np.pi/0.0025])/100
FIELDS = "end_ms phase code baseline_ok uses_af mass_pinn mass_diff mass_corrected err_pinn err_diff err_corrected actual_ac actual_af actual_bd g_ac g_af g_bd residual_ac residual_af residual_bd h_ac h_af h_bd fit_residual".split()
RAW = "ms ac_deg af_deg bd_mm yaw_deg ac_pct af_pct bd_pct J21 J22".split()
FIELDS += "mass_ac mass_af mass_bd delta_ac delta_af delta_bd weight_ac weight_af weight_bd mass_af_bd mass_static spread_kg static_active axis_mask error_payload_kg axis_warning reference_shift".split()
FIELDS += "estimate_mode shift_ac_deg shift_af_deg shift_bd_mm".split()
REPLY_SIZE = len(FIELDS)+1


def load_model():
    torch.set_num_threads(1)
    ck = torch.load(HERE/'base.pt', map_location='cpu', weights_only=True)
    model = BasePINN.from_config(ck['config']).eval()
    model.load_state_dict(ck['base'])
    return model


def coordinates(pos):
    return np.array([np.deg2rad(111.5-pos[0]), np.deg2rad(-1-pos[1]),
                     (1010+pos[2])/1000])


def sensitivity(q, dz, cfg, geometry=None):
    arm = 0.0
    if geometry is not None:
        # K = E + along * (cos,sin) + offset * (sin,-cos).
        offset, along, ref, direction = geometry
        theta = np.deg2rad(ref) - direction*q[1]
        arm = -direction*(along*np.cos(theta)+offset*np.sin(theta))/1000
    elif cfg.get('ek_mm_at_minus1') is not None:
        # Archived v1 sessions used a Cartesian EK vector instead.
        dx, dz0 = np.asarray(cfg['ek_mm_at_minus1'])/1000
        s = cfg['rotation_sign']
        if s not in (-1, 1) or not np.isfinite([dx,dz0]).all() or np.hypot(dx,dz0)==0:
            raise ValueError("Check E-to-K offset and rotation_sign")
        arm = s*(dx*np.cos(s*q[1])-dz0*np.sin(s*q[1]))
    return 9.81*np.array([dz[0], arm, dz[1]])


class Estimator:
    def __init__(self, model, cfg):
        self.model, self.cfg = model, cfg
        self.history = deque(maxlen=3)
        self.session = self.run = self.last_ms = self.reference = None
        self.shift = False
        self.cal = cfg.get('static_calibration')
        if self.cal:
            self.weights = np.asarray(self.cal['weights'], dtype=float)
            if self.weights.shape!=(3,) or not np.isclose(self.weights.sum(),1) or np.any(self.weights<0):
                raise ValueError("Invalid static weights")
        self.sigma = np.array(cfg['sigma_Nm_Nm_N'])
        if not np.all(np.isfinite(self.sigma) & (self.sigma > 0)):
            raise ValueError("Check sigma")

    def update(self, frame):
        magic, stamp, session, phase, known, run = frame[:6]
        if magic not in (MAGIC, FIXED_POSE, PREVIOUS, LEGACY) or phase not in (1,2,3) or stamp <= 0:
            raise ValueError("Unexpected PLC protocol")
        geometry = tuple(frame[6:10]) if magic!=LEGACY else None
        data = frame[len(HEADER) if geometry else 6:].reshape(N,10)
        if self.session != (session,geometry):
            self.history.clear()
            self.reference = None
            self.session = (session,geometry)
        if self.run != run or self.last_ms != stamp-1000:
            self.history.clear()
            self.run = run
            # v3 PLC starts a fresh session on explicit entry to phase 1.
            # A new run after a jog is not permission to tare again.
            if phase == 1 and magic!=MAGIC:
                self.reference = None
        self.last_ms = stamp
        if self.reference is None:
            self.shift = False
        out = np.zeros(REPLY_SIZE)
        out[[0,1,-1]] = stamp,phase,stamp
        out[40] = self.shift
        out[3] = self.reference is not None
        out[4] = geometry is not None or self.cfg.get('ek_mm_at_minus1') is not None

        def invalid(code):
            out[2] = code
            return out

        if not np.isfinite(frame).all() or data[-1,0] != stamp or np.any(np.diff(data[:,0])!=2):
            self.history.clear()
            return invalid(10)
        if geometry and (geometry[0]<0 or geometry[1]<=0 or abs(geometry[3])!=1):
            self.history.clear()
            return invalid(19)
        self.history.append(data.copy())
        if len(self.history)<3:
            return invalid(11)
        samples = np.vstack(self.history)
        if np.any(np.ptp(samples[:,1:5],axis=0)>self.cfg['max_span_deg_deg_mm_deg']):
            return invalid(12)
        # Compare successive 0.5 s means to reject sustained torque drift.
        pct = samples[:,5:8]
        if not np.any(pct):
            return invalid(18)
        if np.any(np.ptp(pct.reshape(6,250,3).mean(1),axis=0)>self.cfg['max_drift_pct']):
            return invalid(13)
        pos = samples[:,1:5].mean(0)
        q = coordinates(pos)
        actual = pct.mean(0)*SCALE
        # Exact zero-velocity/zero-acceleration branch of this checkpoint.
        with torch.no_grad():
            gravity = self.model.rigid.factors(torch.tensor(q,dtype=torch.float32))[1][1].numpy().astype(float)
        residual = actual-gravity
        h = sensitivity(q, samples[:,8:10].mean(0), self.cfg, geometry)
        out[11:23] = np.r_[actual,gravity,residual,h]
        norm = np.linalg.norm(h/self.sigma)
        if not np.isfinite(out).all() or norm < self.cfg['min_weighted_sensitivity']:
            out[11:23] = 0
            return invalid(14)
        projection = (h/self.sigma**2)/norm**2
        out[5] = projection@residual
        if phase == 1 and self.reference is None:
            self.reference = pos,actual,residual
            out[3] = 1
        if self.reference is None:
            return invalid(16)
        p0,u0,r0 = self.reference
        out[42:45] = pos[:3]-p0[:3]
        outside = np.abs(pos-p0)>self.cfg['reference_tolerance_deg_deg_mm_deg']
        cross = bool(outside.any())
        if cross and (magic!=MAGIC or phase==1 or outside[3]):
            return invalid(17)
        # At another pose the old static error is not a valid zero. Use current
        # gravity and K Jacobian only. No bias transfer or 5 kg calibration.
        effort = residual if cross else residual-r0
        # Per-axis masses are defined only when the load sensitivity is usable.
        eligible = np.abs(h) >= self.cfg.get('axis_floor', [1., .15, 1.])
        out[37] = eligible @ np.array([1,2,4])
        kg = np.divide(effort,h,out=np.zeros(3),where=eligible)
        out[24:27] = kg
        if not cross:
            out[27:30] = actual-u0
        out[30:33] = projection*h
        if eligible[1:].all():
            out[33] = kg[1:].mean()
        if eligible.any():
            out[35] = np.ptp(kg[eligible])
        warn = self.cfg.get('warn_kg',1.)
        out[39] = out[35]>warn or not eligible.all()
        if phase == 1:
            self.shift |= bool(np.max(np.abs(kg))>warn)
            out[40] = self.shift
            return invalid(15)
        if cross:
            out[41] = 3
            out[23] = np.linalg.norm((effort-h*out[5])/self.sigma)
            if phase==2 and known>0:
                out[8] = out[38] = out[5]-known
            elif phase==3:
                out[38] = out[5]
            return out
        out[6] = projection@(actual-u0)
        out[7] = projection@(residual-r0)
        if self.cal and geometry and eligible.all():
            out[34] = self.weights @ kg
            lo,hi = self.cal['positions']
            tol = np.array(self.cfg['reference_tolerance_deg_deg_mm_deg'])
            if (np.all((pos>=lo-tol)&(pos<=hi+tol)) and
                    np.allclose(geometry,self.cal['geometry'],rtol=0,atol=1e-6)):
                out[30:33] = self.weights
                out[36] = 1
        out[41] = 2 if out[36] else 1
        if phase == 2 and known > 0:
            out[8:11] = out[5:8]-known
            out[38] = (out[34] if out[36] else out[7])-known
        if phase == 3:
            out[38] = out[34] if out[36] else out[7]
        use = np.array([True,bool(out[4]),True])
        out[23] = np.linalg.norm(((residual-r0-h*out[7])/self.sigma)[use])
        return out

