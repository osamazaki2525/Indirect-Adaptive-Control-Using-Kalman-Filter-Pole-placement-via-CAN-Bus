"""Sampled PI pole placement for the experimental live sensor path.
The plant is a local first-order PWM-to-RPM model, not a validated physical plant.
Matches control_core.PI.step: integrate error before computing duty.
"""
import math
from dataclasses import dataclass

TS = .020
WN_BASE = 4.
KP_MIN = 1e-5  # design floor, inherited from existing manual limits

@dataclass(frozen=True)
class Design:
    kp: float
    ki: float
    wn: float
    pole: float
    kp_wire: int
    ki_wire: int

    @property
    def quantized(self):
        return self.kp_wire / 1e8, self.ki_wire / 1e8


def design(k, tau):
    if not (math.isfinite(k) and math.isfinite(tau) and k > 0 and tau > 0):
        raise ValueError('Nonpositive or nonfinite plant')
    a = math.exp(-TS/tau)
    b = -k*math.expm1(-TS/tau)
    # det(Acl)=a-b*Kp; require Kp >= KP_MIN by choosing the desired pole.
    cap = a - b*KP_MIN
    if cap <= 0 or b <= 0:
        raise ValueError('Positive design floor infeasible for this sampled plant')
    r = min(math.exp(-WN_BASE*TS), math.sqrt(cap))
    kp = max(KP_MIN, (a-r*r)/b)  # roundoff only at the design boundary
    ki = (1-r)**2/(b*TS)
    p, i = round(kp*1e8), round(ki*1e8)
    if not (0 < p <= 65535 and 0 < i <= 65535):
        raise ValueError('Design cannot be represented by positive CAN gain fields')
    return Design(kp,ki,-math.log(r)/TS,r,p,i)


def poles(k,tau,kp,ki):
    """Eigenvalues of exact ZOH first-order model + integral-before-output PI."""
    import cmath
    a=math.exp(-TS/tau); b=-k*math.expm1(-TS/tau)
    tr=a+1-b*(kp+ki*TS); det=a-b*kp
    d=cmath.sqrt(tr*tr-4*det)
    return (tr+d)/2,(tr-d)/2


# v1.7: independently chosen real poles, not a minimum-Kp clamp.
# Slower dominant pole trades speed of integral correction for robustness.
# The second pole follows the local plant time constant.
OPTIMIZED_METHOD = 'DISCRETE_TWO_POLE'
V19_METHOD = 'DISCRETE_TWO_POLE_V19'

def method_for(optimized, design_profile='v18'):
    if design_profile not in ('v18','v19') or (design_profile=='v19' and not optimized):
        raise ValueError('Unsupported design profile')
    return (V19_METHOD if design_profile=='v19' else OPTIMIZED_METHOD) if optimized else 'DISCRETE_SCHEDULED'

def _two_pole(k, tau, slow_rate, fast_factor, kp_ceiling=None):
    from common.mode_policy import manual_pair
    if not (math.isfinite(k) and math.isfinite(tau) and k > 0 and tau > 0):
        raise ValueError('Nonpositive or nonfinite plant')
    a = math.exp(-TS/tau)
    b = -k*math.expm1(-TS/tau)
    slow = math.exp(-slow_rate*TS)
    fast = math.exp(-fast_factor*TS/tau)
    if kp_ceiling is not None and (a-slow*fast)/b > kp_ceiling:
        # Redesign the second desired pole, not a post-hoc gain clip.
        # Retain the slow pole and recompute BOTH gains from the new pair.
        fast = (a-b*kp_ceiling)/slow
        if not 0 < fast < 1:
            raise ValueError('Constrained second pole is infeasible')
    kp = (a-slow*fast)/b
    ki = (1-slow)*(1-fast)/(b*TS)
    pair = round(kp*1e8), round(ki*1e8)
    if not manual_pair(pair):
        raise ValueError('Two-pole design outside commissioning envelope')
    if not all(abs(p)<1 for p in poles(k,tau,*(v/1e8 for v in pair))):
        raise ValueError('Quantized model poles unstable')
    # Design.pole is dominant pole; wn is equivalent continuous natural
    # frequency (geometric mean of rates), not a critical damping claim.
    return Design(kp,ki,math.sqrt((-math.log(slow)/TS)*(-math.log(fast)/TS)),max(slow,fast),*pair)


def design_optimized(k, tau):
    """v1.7/v1.8 reference controller; unchanged."""
    return _two_pole(k,tau,2.8,1.1)


def design_v19(k, tau):
    """Experimental tradeoff: stronger P, less I, independent real poles.
    Redesign second pole when the requested Kp would exceed 55e-6.
    No post-hoc gain clipping; outside the existing envelope raises ValueError.
    """
    return _two_pole(k,tau,2.1,1.375,kp_ceiling=5.5e-5)
