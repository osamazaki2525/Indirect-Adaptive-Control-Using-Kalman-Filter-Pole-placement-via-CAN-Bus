"""Provisional voltage telemetry; never mark supply current as armature current."""
import math
EXPERIMENTAL_V=0x200

def ads_ok(v, live):
    return math.isfinite(v) and (-2 <= v <= 14 if live else abs(v)<=.15)

def motor_fields(v, live, valid):
    if live and valid and ads_ok(v,True):
        return round(v*1000), 0x08 | EXPERIMENTAL_V
    return -32768, 0

def check_inputs(bus):
    """Stationary sanity check only, cannot observe switching peaks."""
    import time
    from node2.sensors.electrical import ADS_ADDRESS, ADS_BASE_CONFIG, ADS_FSR, read16, write16, signed16
    vals=[]
    try:
        for mux in (0x4000,0x5000):
            write16(bus,ADS_ADDRESS,1,ADS_BASE_CONFIG|mux)
            time.sleep(.025)
            vals.append(signed16(read16(bus,ADS_ADDRESS,0))*ADS_FSR/32768)
    finally:
        write16(bus,ADS_ADDRESS,1,ADS_BASE_CONFIG)
        time.sleep(.025)
    if not all(-.01<=v<=3.0 for v in vals):
        raise RuntimeError('ADS stationary pin voltage outside margin: '+str(vals))
    return vals
