"""Offline comparison for the two 2026-12-16 weight trials; never writes to the PLC."""
import csv
import json
from run import HERE, np, Estimator, load_model, fingerprint, display_row, N, PREVIOUS
from scipy.optimize import minimize
from pathlib import Path
import argparse


def fit(groups):
    # Give each experiment and each of its two phases equal influence.
    def objective(w):
        return np.mean([np.mean((x@w-target)**2)
                        for group in groups for x,target in group])
    sol = minimize(objective,np.ones(3)/3,method='SLSQP',bounds=[(0,1)]*3,
                   constraints={'type':'eq','fun':lambda w:w.sum()-1},
                   options={'ftol':1e-12})
    if not sol.success:
        raise RuntimeError(sol.message)
    return sol.x


def review(root, dest):
    model = load_model()
    cfg = json.loads((HERE/'settings.json').read_text())
    groups = []
    outputs = []
    for name in ['20261216_140509_195280','20261216_145555_884156']:
        folder = root/name
        meta = json.loads((folder/'session.json').read_text())
        assert meta['sha256']==fingerprint()
        x = np.loadtxt(folder/'raw.csv',delimiter=',',skiprows=1).reshape(-1,N,20)
        y = np.loadtxt(folder/'online.csv',delimiter=',',skiprows=1)
        assert np.all(x[:,:,0]==PREVIOUS) and np.all(x[:,-1,10]==y[:,0])
        assert np.all(x[:,:,:10]==x[:,0:1,:10])
        est = Estimator(model,cfg)
        shadow = Estimator(model,cfg)
        data = []
        for block in x:
            frame = np.r_[block[0,:10],block[:,10:].ravel()]
            row = display_row(est.update(frame))
            # A deliberately wrong reference label may only affect scoring.
            frame[4] = 99.
            other = display_row(shadow.update(frame))
            np.testing.assert_allclose(row[[5,6,7,34,-2,-1]],other[[5,6,7,34,-2,-1]])
            data.append(row)
        rows = np.array(data)
        np.testing.assert_allclose(rows[:,:24],y[:,:24],atol=1e-6,rtol=1e-7)
        group = []
        for phase in (2,3):
            ok = (y[:,1]==phase)&(y[:,2]==0)
            assert np.all(rows[ok,37]==7)
            known = np.unique(x[ok,0,4])
            assert len(known)==1 and known[0]==(5 if phase==2 else 0)
            group.append((rows[ok,24:27],known[0]))
        groups.append(group)
        outputs.append(rows)
        print(name,len(y),'baseline shift',bool(rows[:,40].any()))
    weights = fit(groups)
    print('weights',weights.tolist())
    dest.mkdir(exist_ok=True,parents=True)
    with (dest/'comparison.csv').open('w',newline='') as f:
        log = csv.writer(f)
        log.writerow(['trial','phase','windows','method','median_kg','mean_kg','MAE_kg','RMSE_kg','min_kg','max_kg'])
        for i,rows in enumerate(outputs):
            held = fit([groups[1-i]])
            print('held out',i+1,'trained on',2-i,held)
            for phase,(kg,truth) in enumerate(groups[i],2):
                valid = rows[(rows[:,1]==phase)&(rows[:,2]==0)]
                if cfg.get('static_calibration'):
                    assert np.all(valid[:,36]==1)
                    np.testing.assert_allclose(valid[:,-2],kg@weights,atol=1e-6)
                for name,vals in [('AC',kg[:,0]),('AF',kg[:,1]),('BD',kg[:,2]),
                                  ('old',valid[:,7]),('AF_BD',valid[:,33]),
                                  ('equal',kg.mean(1)),('held_out',kg@held),('calibrated',kg@weights)]:
                    metrics = [np.median(vals),np.mean(vals),np.mean(abs(vals-truth)),
                               np.mean((vals-truth)**2)**.5,np.min(vals),np.max(vals)]
                    log.writerow([i+1,phase,len(vals),name,*metrics])
                    if name in ('old','held_out','calibrated'):
                        print(phase,name,np.round(metrics,3))
            header = 'end_ms,phase,code,original_kg,ac_kg,af_kg,bd_kg,af_bd_kg,spread_kg,reference_shift,held_out_kg,calibrated_kg'
            data = np.c_[rows[:,[0,1,2,7,24,25,26,33,35,40]],rows[:,24:27]@held,rows[:,24:27]@weights]
            data[rows[:,2]!=0,-2:] = np.nan
            np.savetxt(dest/f'trial_{i+1}.csv',data,delimiter=',',header=header,comments='',fmt='%.15g')


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--root',type=Path,default=HERE.parent/'recordings')
    parser.add_argument('--out',type=Path,required=True)
    args = parser.parse_args()
    review(args.root,args.out)
