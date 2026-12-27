"""Read an automated experiment offline; no hardware commands. Preserve all samples."""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean


def read(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def one(directory, prefix):
    files = sorted(directory.glob(prefix+'*.csv'))
    if len(files) != 1:
        raise ValueError(f'Expected exactly one {prefix} CSV in {directory}, found {len(files)}')
    return read(files[0])


def rmse(rows):
    return math.sqrt(mean((float(r['rpm_filtered'])-float(r['target_rpm']))**2 for r in rows))


def analyze(directory):
    directory = Path(directory)
    summary = json.loads((directory/'test_summary.json').read_text())
    if summary['outcome'] != 'COMPLETED' or summary['final_phase'] != 'STOPPED':
        raise ValueError('Run not completed with confirmed STOP; inspect logs before comparing')
    motor = one(directory,'node2_interactive_')
    schedule = read(directory/'test_schedule.csv')
    handoff = one(directory,'adaptive_handoff_')
    samples = one(directory,'can_samples_')
    frames = one(directory,'can_frames_')
    est = one(directory,'estimator_')
    # Use Node 2 session and timestamp, not PC wall clock. Both trials are short
    # enough that timestamp wrap is not expected. Keep all raw speed values.
    if any(int(b['timestamp_ms']) < int(a['timestamp_ms']) for a,b in zip(motor,motor[1:])):
        raise ValueError('Timestamp wrap/reset: split by boot before analysis')
    result = {'source':directory.name,'outcome':summary['outcome'],'order':summary['order'],
              'motor_samples':len(motor),'can_frames':len(frames),
              'received_groups':len([r for r in samples if r['kind']=='sample']),
              'missed_slots':sum(int(r['missed_slots']) for r in motor),
              'fault_samples':sum(int(r['faults'])!=0 for r in motor),
              'max_report_late_ms':max(float(r['report_late_ms']) for r in schedule if r['report_late_ms']),
              'max_request_late_ms':max(float(r['request_late_ms']) for r in schedule if r['request_late_ms']),
              'max_work_before_log_ms':max(float(r['work_before_log_ms']) for r in motor),
              'max_tx_batch_ms':max(float(r['max_tx_batch_ms']) for r in motor),
              'estimator_queue_drops':max(int(r['queue_drops']) for r in est),
              'proposals':len(handoff),'trials':{}}
    for trial in summary['trials']:
        mode=trial['mode']; sid=trial['session']
        start=int(next(r['node2_timestamp_ms'] for r in schedule if r['event']=='START_CONFIRMED' and r['mode']==mode))
        rows=[r for r in motor if int(r['session'])==sid and int(r['state'])==3 and int(r['target_rpm'])>0]
        if not rows: raise ValueError(f'No running samples for {mode}')
        after=[r for r in rows if int(r['timestamp_ms'])-start>=30000]
        changes=[r for r in rows if int(r['gain_applied_this_cycle'])]
        out={'running_samples':len(rows),'rmse_rpm':rmse(rows),'rmse_after_30s_rpm':rmse(after),
             'mae_rpm':mean(abs(float(r['rpm_filtered'])-float(r['target_rpm'])) for r in rows),
             'applied_updates':len(changes),'first_update_s':(int(changes[0]['timestamp_ms'])-start)/1000 if changes else None,
             'max_bumpless_pwm_difference_percent':max((abs(float(r['pwm_applied_percent'])-float(r['pwm_before_percent'])) for r in changes),default=0),
             'final_kp':float(rows[-1]['kp']),'final_ki':float(rows[-1]['ki'])}
        # Cross-check transmitted staged gain values, ACK and motor application.
        from common.can_protocol import decode
        proposals=[r for r in handoff if int(r['session'])==sid]
        accepted=set(); reported=set()
        for f in frames:
            if f['direction']!='RX' or f['can_id'].upper() not in ('185','183'):continue
            i=int(f['can_id'],16); d=decode(i,bytes.fromhex(f['payload_hex']))
            if d['session']!=sid:continue
            if i==0x185 and d['operation']==6 and d['result']==0:accepted.add(d['request'])
            elif i==0x183:reported.add((d['update'],d['kp_scaled'],d['ki_scaled']))
        motor_pairs={(int(r['gain_update_id']),round(float(r['kp'])*1e8),round(float(r['ki'])*1e8)) for r in changes}
        out['confirmed_gain_pairs']=sum(int(p['update']) in accepted and (int(p['update']),int(p['staged_kp_scaled']),int(p['staged_ki_scaled'])) in reported & motor_pairs for p in proposals)
        result['trials'][mode]=out
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory',type=Path);p.add_argument('--out',type=Path)
    a=p.parse_args(); result=json.dumps(analyze(a.directory),indent=2)+'\n'
    if a.out:a.out.write_text(result)
    print(result,end='')

if __name__=='__main__':main()
