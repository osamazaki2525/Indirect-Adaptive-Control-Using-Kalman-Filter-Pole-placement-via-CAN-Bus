"""Re-encode actual historical sensor readings; no hardware IO."""
import argparse,csv,json
from pathlib import Path
from node2.sensors.sensor_live import motor_fields
from simulation.verify_estimator import frame,replay

def frames(path):
    with open(path,newline='') as f:
        for n,r in enumerate(csv.DictReader(f)):
            t=float(r['time_s']); seq=n&65535
            rpm=round(float(r['interval_rpm_filtered'])); raw=round(float(r['interval_rpm_raw']))
            v=float(r['ads_motor_voltage_v']); i=float(r['ina_supply_current_a']); vs=float(r['ina_supply_voltage_v'])
            timing=.015<=float(r['dt_s'])<=.025 and not int(r['missed_slots']); good=not int(r['ina_math_overflow_flag'])
            mv,flags=motor_fields(v,True,timing and good)
            flags|=(0x21 if int(r['interval_valid']) else 0)|(6 if good else 0)|(0x40 if timing else 0)
            yield t,frame(0x180,seq,rpm,0,round(float(r['pwm_percent'])*100))
            yield t+.001,frame(0x181,seq,round(vs*1000),round(i*1000),round(float(r['electrical_read_ms'])*1000))
            yield t+.002,frame(0x182,seq,mv,-32768,raw)
            yield t+.003,frame(0x184,seq,round(t*1000),flags)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('input',type=Path);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    m,r=replay(frames(a.input),'RECORDED_SENSOR_REPLAY',a.out)
    m['experimental_candidates']=sum(q['status']=='EXP_CANDIDATE' for q in r)
    last=next((q for q in reversed(r) if q['kf_update']),None)
    if last: m.update(last_ra=last['ra_hat_ohm'],last_ke=last['ke_hat_vs_rad'])
    print(json.dumps(m,indent=2))
