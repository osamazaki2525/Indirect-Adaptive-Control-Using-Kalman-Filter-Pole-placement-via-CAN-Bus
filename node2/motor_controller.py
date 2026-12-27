#!/usr/bin/env python3
"""Persistent fixed/manual and opt-in experimental adaptive PI motor controller."""
import argparse, csv, json, math, secrets, signal, struct, time
from pathlib import Path
from contextlib import closing
from datetime import datetime
from common.can_protocol import *
from node2.control.control_core import (Encoder, PI, PPR, GPIOCHIP, ENCODER, ENA, IN1, IN2,
                          PWM_HZ, TS, FC, KP, KI, MAX_SAMPLE_GAP, STARTUP_TIMEOUT)
from common.health import Health
from common.can_init import initialize_can
from common.mode_policy import *
from config.home import OVERSPEED, SHUNT_OHM, ADS_SCALE, I2C_BUS
from node2.communication.cycle_pacing import CycleBudgetError, trim_startup_integral
from node2.communication.telemetry_worker import TelemetryWorker
from node2.sensors.sensor_live import ads_ok, motor_fields, check_inputs

DISABLED, ARMED, RUNNING, FAULT = 1, 2, 3, 4
WATCHDOG = .5

def u16(x): return max(0, min(65535, round(x)))
def i16(x): return max(-32767, min(32767, round(x)))

from node2.communication.persistent_remote import PersistentRemote

def send(sock,i,*vals):
    if sock.send(pack_frame(i,encode(i,*vals)))!=16: raise OSError('Short CAN write')

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface',default='can0')
    parser.add_argument('--log-dir',default='.',help='Directory for local motor and fault logs')
    parser.add_argument('--pace-ms',type=float,choices=[0.,1.5],default=1.5,help='0 for stationary comparison only; default 1.5 ms')
    parser.add_argument('--startup-trim',action='store_true',help='Experimental first-feedback integral cap for 1000 RPM starts')
    parser.add_argument("--live-ads",action="store_true",help="Protected motor differential input; provisional measurements")
    parser.add_argument("--ads-scale",type=float,choices=[6.,7.],default=ADS_SCALE)
    parser.add_argument("--experimental-adaptive",action="store_true",help="Opt in to provisional sensor-based adaptive commissioning; requires live ADS")
    args=parser.parse_args()
    if args.experimental_adaptive and (not args.live_ads or args.pace_ms!=1.5): parser.error("Experimental adaptive requires protected live ADS and default pacing")
    import lgpio
    from gpiozero import PWMOutputDevice, DigitalOutputDevice
    from smbus import SMBus
    from node2.sensors.electrical import Electrical
    peer_version=COMMISSIONING_PEER_VERSION if args.experimental_adaptive else PEER_VERSION
    initialize_can(args.interface)
    signal.signal(signal.SIGTERM,lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    log_dir=Path(args.log_dir).expanduser(); log_dir.mkdir(parents=True,exist_ok=True)
    filename=str(log_dir/datetime.now().strftime('node2_interactive_%Y%m%d_%H%M%S.csv'))
    enc,pi,remote=Encoder(),PI(),PersistentRemote(args.experimental_adaptive); boot=secrets.randbits(32)
    handle=lgpio.gpiochip_open(GPIOCHIP); cb=None
    try:
        lgpio.gpio_claim_alert(handle,ENCODER,lgpio.RISING_EDGE,lgpio.SET_PULL_UP)
        cb=lgpio.callback(handle,ENCODER,lgpio.RISING_EDGE,enc.edge)
        with PWMOutputDevice(ENA,frequency=PWM_HZ,initial_value=0) as ena, \
             DigitalOutputDevice(IN1,initial_value=False) as in1, \
             DigitalOutputDevice(IN2,initial_value=False) as in2, \
             closing(SMBus(I2C_BUS)) as bus, open_can(args.interface) as sock, \
             Health(args.interface) as health, open(filename,'w',newline='') as f:
            w=csv.writer(f); w.writerow(['time_s','sample_seq','timestamp_ms','dt_ms','lateness_ms','missed_slots','target_rpm','rpm_raw','rpm_filtered','encoder_valid','pwm_before_percent','pwm_applied_percent','error_rpm','p_term','i_term','saturated','supply_v','supply_a','ads_scaled_v','electrical_read_ms','control_update_ms','work_before_log_ms','validity','session','command_seq','state','faults','tx_frames','tx_errors','kp','ki','gain_update_id','mode','gain_applied_this_cycle','startup_trim_duty_fraction','pace_ms','tx_batch_frames','previous_tx_batch_ms','max_tx_batch_ms','health_tx_skips_total'])
            missed_total=0; tx=0; tx_errors=0; sent_status=0; sent_gain=0; last_health={}; health_queue=[]
            start=time.monotonic(); previous=start; deadline=start+TS; sample=0; filtered=0.; duty=0.; previous_ref=0; active_since=None; had_feedback=False; last_print=start; gain_key=None; batch=[]
            def raw_emit(i,*vals):
                nonlocal tx,tx_errors
                try: send(sock,i,*vals); tx+=1
                except OSError: tx_errors+=1; raise
            def emit(i,*vals):
                batch.append((i,tuple(vals)))
            def off(): ena.off(); in1.off(); in2.off(); pi.reset()
            worker=TelemetryWorker(raw_emit,args.pace_ms)
            try:
                sensors=Electrical(bus,'motor',SHUNT_OHM,args.ads_scale,0.)
                if args.live_ads:
                    print('ADS stationary A0/A1 volts:',check_inputs(bus),flush=True)
                supply,current,_,_,_,ads,ovf=sensors.read()
                if not 6<=supply<=13 or not ads_ok(ads,args.live_ads) or ovf: raise RuntimeError(f'Initial sensor check failed: supply={supply:.4f} V, ADS={ads:.4f} V, overflow={ovf}, live_ads={args.live_ads}')
                start=time.monotonic(); previous=start; deadline=start+TS
                print('ADS mode:', 'LIVE PROVISIONAL' if args.live_ads else 'GROUNDED', 'scale', args.ads_scale,flush=True)
                print('B06 v2.0 Node 2 (v1.9.1 timing core) ready; experimental adaptive:',args.experimental_adaptive,'max target 3000 RPM',flush=True)
                last_version=start-3
                while True:
                    time.sleep(max(0,deadline-time.monotonic()))
                    now,_,rpm,age,valid=enc.snapshot(); dt=now-previous
                    worker.check(); batch=[]; first_feedback=False
                    filtered+=-math.expm1(-2*math.pi*FC*dt)*(rpm-filtered)
                    read_start=time.monotonic()
                    supply,current,_,_,_,ads,ovf=sensors.read()
                    read_end=time.monotonic(); read_ms=(read_end-read_start)*1000
                    remote.reset_safe = bool(remote.faults==1 and dt<=MAX_SAMPLE_GAP and read_end-now<=MAX_SAMPLE_GAP and age is not None and age>=.5 and abs(filtered)<1 and duty==0 and 6<=supply<=13 and not ovf and abs(ads)<=.15 and health.snapshot().get(0x206,(None,))[0]==0)
                    # No encoder edges ever: cannot verify prior motion; require inspection/restart.
                    if age is None: remote.reset_safe=False
                    remote.experimental_ready=bool(args.live_ads and valid and 6<=supply<=13 and math.isfinite(current) and current>0 and not ovf and ads_ok(ads,True) and dt<=MAX_SAMPLE_GAP and read_end-now<=MAX_SAMPLE_GAP)
                    remote.poll(sock)
                    if remote.faults or remote.stop: off()
                    if remote.state==DISABLED and remote.session==0: pi.kp,pi.ki=KP,KI
                    ref=remote.ref
                    if args.pace_ms==0 and ref>0: remote.fail(9); ref=0
                    if ref>0 and previous_ref==0: active_since=now; had_feedback=False; pi.reset()
                    if dt>MAX_SAMPLE_GAP or read_end-now>MAX_SAMPLE_GAP: remote.fail(5)
                    elif not 6<=supply<=13 or ovf: remote.fail(3)
                    elif not ads_ok(ads,args.live_ads): remote.fail(6)
                    elif rpm>OVERSPEED: remote.fail(2)
                    elif ref>0:
                        if valid:
                            first_feedback=not had_feedback; had_feedback=True
                        elif had_feedback or now-active_since>=STARTUP_TIMEOUT: remote.fail(1)
                    if remote.state in (ARMED,RUNNING) and health.snapshot().get(0x206,(None,))[0]==3: remote.fail(8)
                    if remote.last is not None and time.monotonic()-remote.last>=WATCHDOG: remote.fail(0)
                    ref=remote.ref; old_duty=duty
                    trim=trim_startup_integral(pi,ref,first_feedback,args.startup_trim and not remote.faults)
                    changed=remote.apply_pending(pi,filtered,old_duty,valid,time.monotonic())
                    if changed:
                        # Skip integration for this boundary; next cycle uses new Ki.
                        duty=old_duty; error=ref-filtered; p=pi.kp*error; sat=False
                    else:
                        duty,error,p,sat=pi.step(ref,filtered,dt)
                    if remote.faults or remote.stop or ref==0:
                        off(); duty=0.
                    else:
                        in1.on(); in2.off(); ena.value=duty
                    control_ms=(time.monotonic()-now)*1000
                    stamp=int((now-start)*1000)&0xffffffff
                    # Invalid at standstill/startup without fresh edges; no fabricated motor V/I.
                    validity=(0x21 if valid else 0) | (6 if 6<=supply<=13 and not ovf else 0) | (0x40 if dt<=MAX_SAMPLE_GAP and read_end-now<=MAX_SAMPLE_GAP else 0)
                    # Control is applied before sending; electrical readings preceded this new duty.
                    if remote.fault_event: emit(0x090,*remote.status()); remote.fault_event=False
                    for i,vals in remote.replies: emit(i,*vals)
                    remote.replies.clear()
                    if remote.version_requested or now-last_version>=2:
                        emit(0x203,*peer_version,boot); remote.version_requested=False; last_version=now
                    emit(0x180,sample,u16(filtered),ref,u16(duty*10000))
                    emit(0x181,sample,u16(supply*1000),i16(current*1000),u16(read_ms*1000))
                    motor_mv, motor_flags = motor_fields(ads,args.live_ads,bool(validity & 0x40) and not ovf and not remote.faults)
                    validity |= motor_flags
                    emit(0x182,sample,motor_mv,UNAVAILABLE,u16(rpm))
                    emit(0x184,sample,stamp,validity)
                    if now-sent_status>=.099 or remote.stop:
                        emit(0x186,*remote.status()); sent_status=now
                    new_gain_key=(remote.session,remote.mode,remote.applied_update,pi.kp,pi.ki)
                    if changed or new_gain_key!=gain_key or now-sent_gain>=.999:
                        gain_key=new_gain_key
                        emit(0x183,remote.session,remote.applied_update,gain_to_wire(pi.kp),gain_to_wire(pi.ki)); sent_gain=now
                    # At most one health frame per cycle, staggered rather than burst.
                    if not health_queue:
                        for i,vals in health.snapshot().items():
                            if now-last_health.get(i,0)>=(5 if i==0x201 else 1): health_queue.append((i,vals))
                    if health_queue and not remote.stop and len(batch)<=5:
                        i,vals=health_queue.pop(0)
                        if i==0x205: vals=(vals[0],missed_total)
                        emit(i,*vals); last_health[i]=now
                    prior_batch_ms=worker.last_batch_ms; max_batch_ms=worker.max_batch_ms
                    worker.submit(batch,deadline+TS)
                    work_ms=(time.monotonic()-now)*1000
                    next_deadline=deadline+TS; missed=max(0,math.floor((time.monotonic()-next_deadline)/TS)+1) if time.monotonic()>next_deadline else 0
                    missed_total+=missed; next_deadline+=missed*TS
                    w.writerow([f'{now-start:.6f}',sample,stamp,dt*1000,max(0,now-deadline)*1000,missed,ref,rpm,filtered,int(valid),old_duty*100,duty*100,error,p,pi.integral,int(sat),supply,current,ads,read_ms,control_ms,work_ms,validity,remote.session,remote.seq,remote.state,remote.faults,tx,tx_errors,pi.kp,pi.ki,remote.applied_update,remote.mode,int(changed),trim,args.pace_ms,len(batch),prior_batch_ms,max_batch_ms,worker.optional_skips])
                    if now-last_print>=.5 or remote.stop:
                        print(f'{now-start:6.2f}s | SP {ref:4} | RPM {filtered:7.1f} | PWM {duty*100:5.1f}% | dt {dt*1000:.2f} ms | state {remote.state} faults 0x{remote.faults:04X} | missed {missed_total}',flush=True); f.flush(); last_print=now
                    remote.stop=False
                    previous=now; previous_ref=ref; sample=(sample+1+missed)&65535; deadline=next_deadline
            except KeyboardInterrupt:
                print('Interrupted.')
            except Exception as exc:
                off(); remote.fail(5 if isinstance(exc,CycleBudgetError) else 6 if isinstance(exc,RuntimeError) else 9)
                print('Fault:',repr(exc),flush=True)
                if isinstance(exc,CycleBudgetError):
                    diagnostic={'reason':repr(exc),'sample_seq':sample,'control_deadline_monotonic':deadline,'fault_mask':remote.faults,'missed_slots':missed_total,'tx_errors':tx_errors,'health_tx_skips_total':worker.optional_skips,'worker':worker.last_failure or worker.current_batch}
                    try:
                        with open(filename.replace('.csv','_timing_fault.json'),'w') as diag: json.dump(diagnostic,diag,indent=2)
                    except OSError as diagnostic_error: print('Could not write timing diagnostics:',diagnostic_error,flush=True)
                raise
            finally:
                off()
                closed=worker.close()
                if remote.faults and closed:
                    try: raw_emit(0x090,*remote.status()); raw_emit(0x186,*remote.status())
                    except OSError: pass
                print(f'Motor disabled. CSV: {filename} | missed={missed_total} | TX errors={tx_errors}',flush=True)
    finally:
        if cb is not None: cb.cancel()
        lgpio.gpiochip_close(handle)

if __name__=='__main__': main()
