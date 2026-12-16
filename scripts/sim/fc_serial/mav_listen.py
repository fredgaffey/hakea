#!/usr/bin/env python3
"""Connect to Renode's telem1 socket (UART7 / SERIAL1) and record STATUSTEXT and SYS_STATUS load."""
import sys, time
from pymavlink import mavutil
port, out, dur = int(sys.argv[1]), sys.argv[2], float(sys.argv[3])
t_end = time.time() + dur
m = None
while m is None and time.time() < t_end:
    try:
        m = mavutil.mavlink_connection('tcp:127.0.0.1:%d' % port, source_system=255)
    except Exception:
        time.sleep(1)
with open(out, 'w') as f:
    while time.time() < t_end:
        msg = m.recv_match(type=['STATUSTEXT', 'SYS_STATUS', 'HEARTBEAT'], blocking=True, timeout=2)
        if msg is None:
            continue
        t = msg.get_type()
        if t == 'STATUSTEXT':
            f.write('TXT %s\n' % msg.text)
        elif t == 'SYS_STATUS':
            f.write('LOAD %d\n' % msg.load)
        elif t == 'HEARTBEAT':
            f.write('HB\n')
        f.flush()
