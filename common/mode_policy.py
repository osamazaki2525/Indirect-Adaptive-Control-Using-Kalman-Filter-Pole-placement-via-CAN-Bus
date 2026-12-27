"""v1.4 application mode policy; wire layout unchanged. Experimental limits, not stability proof."""
FIXED_MODE, ADAPTIVE_MODE, MANUAL_MODE = 0, 1, 2
PEER_VERSION = (1,1,6,0)
COMMISSIONING_PEER_VERSION = (1,1,6,1)
EXPERIMENTAL_ELECTRICAL = 0x200 | 0x08 | 0x04 | 0x02 | 0x40
EXPERIMENTAL_REQUIRED = EXPERIMENTAL_ELECTRICAL | 0x01
BASE_WIRE = (3000,17000)
KP_RANGE = (1000,6000)
KI_RANGE = (5000,34000)
FAULT_NAMES = {0:'Command watchdog',1:'Encoder feedback',2:'Overspeed',3:'Supply range',4:'Overcurrent',5:'Timing / TX worker',6:'Electrical acquisition',7:'Gain validation',8:'CAN bus-off',9:'Software / command',10:'Estimator invalid'}
def manual_pair(pair):
    return isinstance(pair,tuple) and len(pair)==2 and all(type(v) is int for v in pair) and KP_RANGE[0]<=pair[0]<=KP_RANGE[1] and KI_RANGE[0]<=pair[1]<=KI_RANGE[1]
def gain_step_ok(pair, old):
    return all(abs(n-o)<=.25*o+1e-9 for n,o in zip(pair,old))


def staged_pair(desired, old):
    """Move toward a valid candidate without exceeding 25% on either gain.
    Integer arithmetic avoids rounding above the step limit."""
    if not manual_pair(desired) or not manual_pair(old):
        raise ValueError('Gain outside commissioning envelope')
    return tuple(min(max(n, o-o//4), o+o//4) for n,o in zip(desired,old))
