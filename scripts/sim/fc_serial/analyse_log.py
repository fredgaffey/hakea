#!/usr/bin/env python3
"""Summarise a DataFlash log from the FC serial-link Renode run: ESCR/ESCS counts, PM loop stats."""
import sys
from pymavlink import mavutil
log = mavutil.mavlink_connection(sys.argv[1])
escr, escs, pm = 0, [], []
seq_prev, seq_gaps = None, 0
t0 = t1 = None
while True:
    m = log.recv_match(type=['ESCR', 'ESCS', 'PM'])
    if m is None:
        break
    t = m.get_type()
    if t == 'ESCR':
        escr += 1
        tu = m.TimeUS
        t0 = tu if t0 is None else t0
        t1 = tu
        if seq_prev is not None and ((m.Seq - seq_prev) & 0xFF) != 1:
            seq_gaps += 1
        seq_prev = m.Seq
    elif t == 'ESCS':
        escs.append(m.to_dict())
    else:
        pm.append(m.to_dict())
span = (t1 - t0) / 1e6 if escr > 1 else 0
print("ESCR records: %d over %.1f s (%.1f /s), seq gaps: %d" % (escr, span, escr / span if span else 0, seq_gaps))
if escs:
    s = escs[-1]
    steady = escs[3:] if len(escs) > 4 else escs
    print("ESCS final: sent=%d good=%d bad=%d lost=%d junk=%d" % (s['Sent'], s['Good'], s['Bad'], s['Lost'], s['Junk']))
    print("Lua update(): mean of per-second avg %.1f us, worst per-second max %d us, calls/s %.0f, max bytes waiting %d" % (
        sum(e['TAvg'] for e in steady) / len(steady), max(e['TMax'] for e in steady),
        sum(e['Calls'] for e in steady) / len(steady), max(e['MaxAv'] for e in steady)))
if pm:
    keys = pm[0].keys()
    steady = pm[3:] if len(pm) > 4 else pm
    def col(k):
        v = [p[k] for p in steady]
        return min(v), sum(v) / len(v), max(v)
    for k in ('NLon', 'NLoop', 'MaxT', 'Load', 'IntE', 'ErrL', 'ErrC'):
        if k in keys:
            print("PM.%s min/mean/max: %.0f / %.1f / %.0f" % ((k,) + col(k)))
