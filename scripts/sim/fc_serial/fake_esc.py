# Fake ESC on the other end of UART4, run inside Renode's monitor (IronPython).
# Waits for an 8-byte command (A5 seq ack amp phL phH base crc8), replies with a
# 24-byte record (5A seq ... crc8) after ESC_DELAY_US of *virtual* time.
# Globals expected (set by the .resc before include): esc_delay_us, esc_stats_path
from Antmicro.Renode.Time import TimeInterval
import System

_m = monitor.Machine
_uart = _m.SystemBus.WhatPeripheralIsAt(0x40004C00)  # uart4 (STM32F7_USART)
_ok = _uart is not None
# Reply through the harness's AP_UARTPacer so bytes arrive one frame-time apart at the
# programmed baud (writing uart4.WriteChar directly lands all 24 bytes in one instant).
_tx = _m.SystemBus.WhatPeripheralIsAt(0x60000274)  # uart4Host pacer from the generated repl
_tab = []
for _i in range(256):
    _c = _i
    for _k in range(8):
        _c = ((_c << 1) ^ 0x07) & 0xFF if (_c & 0x80) else (_c << 1) & 0xFF
    _tab.append(_c)

def _crc(buf):
    c = 0
    for b in buf:
        c = _tab[c ^ b]
    return c

_st = {'cmds': 0, 'badcrc': 0, 'junk': 0, 'replies': 0, 'ackgap': 0, 'lastack': -1,
       'buf': [], 'rev': 0, 'mode': 'scheduled'}
_f = open(esc_stats_path, 'w')

def _send(seq):
    st = _st
    st['rev'] = (st['rev'] + 1) & 0xFFFF
    zc = int(_m.LocalTimeSource.ElapsedVirtualTime.TotalMicroseconds) & 0xFFFFFFFF
    r = [0x5A, seq, st['rev'] & 0xFF, st['rev'] >> 8, 0x2C, 0x01,
         zc & 0xFF, (zc >> 8) & 0xFF, (zc >> 16) & 0xFF, (zc >> 24) & 0xFF,
         0x10, 0x00, 40, 0x48, 0x06, 0x20, 0x03, 45, 0, 0, 0, 0, 0]
    r.append(_crc(r))
    for b in r:
        _tx.WriteChar(b)
    st['replies'] += 1

def _on_char(b):
    st = _st
    buf = st['buf']
    if len(buf) == 0 and b != 0xA5:
        st['junk'] += 1
        return
    buf.append(b)
    if len(buf) < 8:
        return
    st['buf'] = []
    if _crc(buf[:7]) != buf[7]:
        st['badcrc'] += 1
        return
    st['cmds'] += 1
    seq, ack = buf[1], buf[2]
    if st['lastack'] >= 0 and ack != st['lastack'] and ((ack - st['lastack']) & 0xFF) != 1:
        st['ackgap'] += 1
    st['lastack'] = ack
    if esc_delay_us <= 0:
        st['mode'] = 'immediate'
        _send(seq)
    else:
        try:
            _m.ScheduleAction(TimeInterval.FromMicroseconds(esc_delay_us),
                              System.Action[TimeInterval](lambda t, s=seq: _send(s)))
        except Exception as e:
            st['mode'] = 'immediate(fallback: %s)' % e
            _send(seq)
    if st['cmds'] % 212 == 0:
        vt = _m.LocalTimeSource.ElapsedVirtualTime.TotalSeconds
        _f.write("vt=%.3f cmds=%d replies=%d badcrc=%d junk=%d ackgap=%d mode=%s\n" % (
            vt, st['cmds'], st['replies'], st['badcrc'], st['junk'], st['ackgap'], st['mode']))
        _f.flush()

_uart.CharReceived += System.Action[System.Byte](_on_char)
_f.write("fake_esc attached ok=%s tx=%s delay_us=%s\n" % (_ok, _tx, esc_delay_us))
_f.flush()
