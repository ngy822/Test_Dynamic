"""Online K-point ADS monitor or offline replay of identical 500-scan frames."""
import argparse
import csv
from datetime import datetime
import hashlib
import json
from pathlib import Path
import time
from static_k import Estimator, load_model, HERE, FIELDS, RAW, N, HEADER, LEGACY, PREVIOUS, FIXED_POSE, np
from ads_k import ADS


def fingerprint():
    return hashlib.sha256((HERE/'base.pt').read_bytes()).hexdigest()


def display_row(out):
    mass = out[{1:7, 2:34, 3:5}[int(out[41])]] if out[2]==0 else 0.0
    return np.r_[out[:-1],mass,abs(mass)*9.81]


DISPLAY = FIELDS + ['payload_mass_kg','resultant_force_N']


def replay(folder):
    config = json.loads((folder/'session.json').read_text(encoding='utf-8'))
    if config['sha256'] != fingerprint():
        raise ValueError("Different base.pt")
    estimator = Estimator(load_model(),config['settings'])
    raw = np.loadtxt(folder/'raw.csv',delimiter=',',skiprows=1,ndmin=2)
    if not len(raw) or len(raw)%N:
        raise ValueError("Empty or incomplete raw data")
    results = []
    legacy = raw[0,0]==LEGACY
    width = 6 if legacy else len(HEADER)
    for block in raw.reshape(-1,N,width+len(RAW)):
        if not np.all(block[:,:width]==block[0,:width]):
            raise ValueError("Mixed frame")
        results.append(display_row(estimator.update(np.r_[block[0,:width],block[:,width:].ravel()])))
    results = np.array(results)
    dest = folder/('replay_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.csv')
    np.savetxt(dest,results,delimiter=',',header=','.join(DISPLAY),comments='',fmt='%.17g')
    print(dest)
    online = np.loadtxt(folder/'online.csv',delimiter=',',skiprows=1,ndmin=2)
    compare = results[:,:24] if legacy else results
    if raw[0,0]==PREVIOUS:
        compare = np.column_stack((results[:,:24],results[:,-2:]))
    elif raw[0,0]==FIXED_POSE:
        compare = np.column_stack((results[:,:41],results[:,-2:]))
    print('Online match:',online.shape==compare.shape and np.allclose(online,compare,atol=1e-6,rtol=1e-7))
    # Group by run, not by known mass, so repeats are separate.
    with dest.with_name(dest.name.replace('replay_', 'summary_')).open('x',newline='') as report:
        table = csv.writer(report)
        table.writerow(['run','phase','known_kg','total','valid','method','median_kg','std_kg','bias_kg','mae_kg','mode'])
        runs = raw[::N,5]
        for run,mode in np.unique(np.column_stack((runs, results[:,41])),axis=0):
            group = runs==run
            if mode==0 and np.any(results[group,2]==0):
                continue
            if mode:
                group &= results[:,41]==mode
            use = group & (results[:,2]==0)
            phase,known = raw[::N][group][0,3:5]
            if phase==1:
                continue
            truth = 0.0 if phase==3 else known if known>0 else None
            for j in (5,6,7,24,25,26,33,len(FIELDS)):
                if mode==3 and j in (6,7):
                    continue
                mask = {24:1,25:2,26:4,33:6}.get(j,0)
                valid = use & ((results[:,37].astype(int)&mask)==mask)
                values = results[valid,j]
                row = [int(run),int(phase),truth,group.sum(),len(values),DISPLAY[j]]
                if len(values):
                    row.extend([np.median(values),np.std(values)])
                    if truth is not None:
                        row.extend([np.mean(values-truth),np.mean(abs(values-truth))])
                table.writerow(row+['']*(10-len(row))+[int(mode)])
            if use.any():
                print('run',int(run),'phase',int(phase),'mode',int(mode),'valid windows',use.sum(),
                      'median payload kg',np.median(results[use,-2]))
    return results


def monitor(ads,folder,cfg,model):
    estimator = Estimator(model,cfg)
    last = 0
    with (folder/'raw.csv').open('x',newline='') as raw, (folder/'online.csv').open('x',newline='') as result:
        csv.writer(raw).writerow(HEADER+RAW)
        log = csv.writer(result)
        log.writerow(DISPLAY)
        while True:
            frame = ads.poll(last)
            if frame is None:
                time.sleep(.08)
                continue
            last = frame[1]
            block = np.column_stack([np.tile(frame[:len(HEADER)],(N,1)),frame[len(HEADER):].reshape(N,10)])
            np.savetxt(raw,block,delimiter=',',fmt='%.17g')
            raw.flush()
            out = estimator.update(frame)
            row = display_row(out)
            log.writerow(row)
            result.flush()
            sent = ads.publish(out)
            print(int(last),'phase',int(out[1]),'code',int(out[2]),'reply',sent,
                  f'K: {row[-2]:.3f} kg |F|={row[-1]:.2f} N mode={int(out[41])} spread={out[35]:.2f} kg' if out[2]==0 else '',
                  'CROSS POSE - PINN ONLY' if out[41]==3 else '',
                  'OUTSIDE CALIBRATION' if out[2]==0 and (not out[36] or abs(row[-2])>5 or frame[4]>5) else '',
                  'AXIS WARNING' if out[39] else '', 'REFERENCE SHIFT' if out[40] else '',flush=True)


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--online',metavar='AMS_NET_ID')
    mode.add_argument('--replay',type=Path,metavar='SESSION_FOLDER')
    args = parser.parse_args()
    if args.replay:
        replay(args.replay)
        return
    cfg = json.loads((HERE/'settings.json').read_text(encoding='utf-8'))
    model = load_model()
    ads = ADS(args.online)
    try:
        folder = HERE.parent/'recordings'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        folder.mkdir(parents=True)
        meta = dict(settings=cfg,sha256=fingerprint(),net_id=args.online,port=851)
        (folder/'session.json').write_text(json.dumps(meta,indent=2),encoding='utf-8')
        print(folder,'Waiting for MAIN.Dyn. Ctrl+C stops the monitor.',flush=True)
        monitor(ads,folder,cfg,model)
    except KeyboardInterrupt:
        print("Monitor stopped")
    finally:
        ads.close()


if __name__=='__main__':
    main()

