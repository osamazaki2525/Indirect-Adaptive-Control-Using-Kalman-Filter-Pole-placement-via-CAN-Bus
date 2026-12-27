"""Experimental allowlist, NOT certified adaptive gain limits."""
BASE = (3000, 17000)
PAIR_B = (3300, 15300)
PAIR_C = (2700, 18700)
ALLOWED = {BASE, PAIR_B, PAIR_C}
# elapsed seconds, request ID, Kp/Ki wire values, expected result
PLAN = [(8., 100, PAIR_B, 0), (8.35, 101, BASE, 5),
        (14., 102, PAIR_C, 0), (20., 103, (60000,60000), 3),
        (26., 104, BASE, 0), (28., 100, PAIR_B, 7)]
