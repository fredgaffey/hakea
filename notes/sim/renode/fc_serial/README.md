# FC <-> ESC half-duplex serial link in Renode (MatekH743, ArduPilot 261f5ddf)

Question: can the Matek H743 FC run a single-wire half-duplex UART to the ESC
(FC sends an 8-byte cyclic command, ESC answers with a 24-byte per-revolution
record, ~212/s at hover, up to 261/s), parse every reply in Lua and write one
DataFlash message per record without dropping bytes or hurting the 400 Hz loop?

## Setup

- ArduPilot: private clone of the `ardupilot-hakea` submodule at 261f5ddf in
  `fc_build/ardupilot` (git-ignored, not committed). Submodules came from the
  local module repos; `CrashDebug/CrashCatcher` was copied from
  `~/AP/ardupilot`.
- Board `MatekH743-renode` = `MatekH743-bdshot` unchanged + the Lua script in
  ROMFS + `defaults.parm` (SCR_ENABLE 1, SERIAL6_PROTOCOL 28,
  SERIAL6_OPTIONS 4 = half-duplex, LOG_DISARMED 1). UART4 is SERIAL6 (the
  bdshot hwdef marks it "spare", NODMA). Files are in
  `scripts/sim/fc_serial/` (`hwdef.dat`, `hwdef-bl.dat`, `defaults.parm`).
- Renode 1.16.1 (the ESCSim cache) driven by the existing ArduPilot Renode
  harness `Tools/renode/run.py` from `~/AP/ardupilot-rovercopter` (copied into
  the build tree; not modified). It generates the H743 platform from the
  hwdef, models the ICM42688 IMU, DPS310 baro, SDMMC + FAT SD card, PWR/RCC,
  flash storage, and fixes the Renode TIM tick-timer CCR==0 bug.
- Fake ESC: `fake_esc.py`, IronPython inside the Renode monitor. It listens on
  UART4 TX (`CharReceived`), checks the command CRC-8, and after
  `ESC_DELAY_US` of *virtual* time writes a 24-byte reply (seq echo, rev
  counter, timestamp, CRC-8 poly 0x07) through the harness `AP_UARTPacer`, so
  reply bytes arrive one character time apart at the programmed baud.
- FC side: `fc_esc_link.lua` (runs every 1 ms): sends a command every
  1/RATE s, reads all available bytes, frames on 0x5A, checks CRC-8, writes
  `ESCR` per good record and `ESCS` stats (sent/good/bad/lost/junk, Lua call
  time avg/max, calls/s, max bytes waiting) once per second.
- `run.sh BAUD RATE DELAY_US` builds, runs Renode unthrottled for WALL_SECS,
  extracts the BIN from the emulated SD card and runs `analyse_log.py`
  (ESCR rate, ESCS, PM NLon/MaxT/Load). `sweep.sh` is the table below.

## What had to be stubbed

1. First attempt with plain Renode `stm32h743.repl` + Sim-on-HW build: boots
   through ChibiOS clock init (needed PWR_CSR1 ACTVOSRDY and OTG GRSTCTL
   AHBIDL tags) but then idles forever: stock `STM32_Timer` never fires the
   TIM12 tickless compare. That is the known blocker the rovercopter harness
   already fixes, so I switched to it. With the harness nothing was stubbed in
   the firmware: stock bdshot hwdef, real IMU/baro/SD drivers.
2. Fake ESC reply path: writing straight into `uart4.WriteChar` delivers all
   24 bytes in the same instant and the firmware loses most of them (first
   sweep: ~1% of replies parsed). Routing through `AP_UARTPacer` fixed that;
   only paced results are reported below.

## Results

All runs ~70-93 s of virtual time, one fake ESC, Renode CPU at the default
100 MIPS. "good %" = replies that passed CRC and were logged / commands sent.
Baseline = Lua running but only 1 exchange/s.

| baud | rate /s | ESC reply delay | sent | good (CRC ok, logged) | good % | ESCR logged /s | CRC bad | junk bytes | Lua update() avg / worst us | max bytes waiting | PM Load mean (0.1%) | PM MaxT mean / max us | PM NLon mean |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1M | 1 (baseline) | 1 ms | 84 | 83 | 99 | 1.0 | 0 | 0 | 39 / 1464 | 24 | 646 | 28740 / 68047 | 0.6 |
| 1M | 212 | 20 us | 13816 | 7954 | 58 | 112 | 10 | 14112 | 84 / 1706 | 84 | 119 | 18903 / 68034 | 0.2 |
| 1M | 212 | 1 ms | 13877 | 8137 | 59 | 114 | 33 | 15734 | 86 / 2030 | 95 | 607 | 51657 / 68036 | 0.8 |
| 1M | 261 | 300 us | 16521 | 10234 | 62 | 136 | 8 | 15664 | 95 / 1995 | 89 | 619 | 35275 / 68036 | 0.5 |
| 2M | 261 | 300 us | 14946 | 9875 | 66 | 145 | 4 | 7138 | 97 / 2242 | 115 | 328 | 24367 / 68046 | 0.7 |
| 115200 | 212 | 300 us | 14627 | 1097 | 7.5 | 15 | 2911 | 122510 | 82 / 1998 | 48 | 622 | 51664 / 68040 | 0.8 |

The fake ESC answered every command it received with a valid CRC (replies =
cmds - 1 in every run, zero bad command CRCs), so all losses are on the FC
receive side. The FC's per-second ESCS counters and the ESCR record count in
the log agree.

Reading the table:
- Main loop: PM Load/MaxT/NLon are the same with the link idle (baseline) and
  at 261/s. The ~68 ms MaxT spikes and high Load are there in the baseline too,
  so they are this emulation's own artefact (100 MIPS core plus emulated SD/IMU),
  not the link's cost. Within what Renode can resolve, the link does not
  hurt the 400 Hz loop. Lua costs ~85-100 us of CPU per 1 ms call at 100 MIPS,
  roughly 9-10% of one emulated core.
- Link: Lua + half-duplex gets only 58-66% of records at 1-2 Mbaud and 7.5% at
  115200 (each reply takes 1.9 ms on the wire there, so it collides with the
  next command and the sdStop queue reset). It does not meet the "every record"
  requirement.
- 400-MIPS repeat of 1M/212/1 ms: 13709 sent, 11111 good (81%), 154 ESCR/s,
  86 CRC bad, Lua avg 75 us, PM Load mean 768, MaxT max 68 ms (no 400-MIPS
  baseline, so the load figure has nothing to compare against). A faster
  emulated core helps, but even then about a fifth of the records are lost.

## Verdict

**The bandwidth and CPU are fine, but Lua plus ArduPilot's half-duplex UART
mode is not.** Only 58-66% of records got through, and losses come from the
firmware's receive path, not from Renode. In emulation the link did not
measurably load the main loop. The wire budget is 8-16% of the line at
1-2 Mbaud. 115200 is not workable at these rates.

What would make it work (to be shown by a bench test, not Renode):
1. A C++ driver (an AP_ESC_Telem backend or a new AP_SerialManager protocol)
   that reads on its own UART thread and frames by length + CRC. It should
   send the next command only after the reply has arrived or timed out, never
   on a fixed timer.
2. Either a two-wire full-duplex link (UART4 TX/RX are both broken out on the
   bdshot board; there is no sdStop/sdStart per exchange), or keep half-duplex
   but have the ESC wait at least about 2 ms. The ESC's wait must be longer
   than the UART thread tick plus the sdStart turnaround, and the reply must
   finish before the FC's next write, which resets the input queue.
3. 1 or 2 Mbaud. One 21-byte log record per reply is about 5.5 kB/s per ESC,
   which is trivial for SD logging.


## Findings that matter for real hardware

- **Half-duplex turnaround in ArduPilot's UART driver.** With
  SERIALn_OPTIONS=4 every write calls `half_duplex_setup_tx()` which does
  `sdStop(); HDSEL off; sdStart()`, and the UART thread does the reverse after
  TX-complete (`_tx_timer_tick`). `sdStop()` resets the ChibiOS input queue, so
  any reply byte that arrives before the switch back, or that is still in the
  queue when the *next* command is written, is thrown away. Half-duplex RX is
  also only moved into the AP read buffer from the UART thread's ~1 kHz tick.
  So the ESC must wait before replying (not 20 us) and the FC must not send the
  next command until the reply has been read. In Renode a 20 us reply delay was
  clearly worse than 1 ms (table).
- **Lua is the wrong place for this at 200+ Hz.** The script runs at ~1 kHz
  (1 ms period) but stalls of tens of ms (PM MaxT up to ~68 ms in emulation)
  let replies pile up (up to 95 bytes waiting), framing then slips and records
  are dropped. A C++ backend (AP_ESC_Telem-style driver on its own UART thread,
  or a two-wire full-duplex link so no sdStop/sdStart per exchange) avoids all
  of this: per exchange it is 32 bytes, 32 RX/TX interrupts and one 21-byte
  log write (~5.5 kB/s per ESC at 261/s, ~22 kB/s for four ESCs, well within
  SD logging budgets).
- **Wire time is not the problem at 1 or 2 Mbaud.** 10 bits/byte: 1 Mbaud is
  80 us command + 240 us reply = 320 us/exchange (8% of the line at 261/s);
  2 Mbaud halves that. At 115200 it is 2.78 ms of a 3.83 ms period at 261/s
  (73%), which leaves no room for turnaround slack.

## Caveats (Renode timing is virtual, not real)

- Renode's Cortex-M7 runs at its default 100 MIPS with no caches/pipeline
  model; a real H743 at 400 MHz does several times more work per virtual
  second. PM Load/MaxT are therefore pessimistic, and the 400-MIPS row is the
  better load estimate. Neither is a substitute for a bench test.
- Runs are unthrottled: virtual time runs faster/slower than wall time; all
  rates here are virtual-time rates measured by the firmware itself.
- The STM32F7_USART model has no HDSEL/line model: it does not drop bytes
  while HDSEL is off, there is no TX echo, no framing/overrun on a 1-byte RDR.
  Byte spacing comes from the pacer (9 bit-times/byte). Losses seen here come
  from firmware behaviour (queue reset on sdStop, Lua scheduling), so real
  hardware can only be worse at the turnaround, not better.
- One ESC only. SITL physics is not running, so the vehicle is disarmed;
  LOG_DISARMED=1 makes the log path real.
