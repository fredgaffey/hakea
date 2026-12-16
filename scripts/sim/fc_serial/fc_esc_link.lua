-- FC side of the cyclic ESC serial link (Renode feasibility test).
-- SERIAL6 (UART4 on MatekH743) with SERIAL6_PROTOCOL=28, SERIAL6_OPTIONS=4 (half-duplex).
-- Sends an 8-byte command every PERIOD_US, parses 24-byte replies, checks CRC-8 (poly 0x07),
-- logs one ESCR dataflash message per good reply, and reports stats once a second.
local BAUD      = 1000000          -- patched by run.sh
local PERIOD_US = 4717             -- 212 exchanges/s (hover); patched by run.sh
local CMD_LEN, REP_LEN = 8, 24

local port = serial:find_serial(0)
if not port then gcs:send_text(0, "ESCL: no scripting serial") return end
port:begin(BAUD)
port:set_flow_control(0)

local T = {}
for i = 0, 255 do
  local c = i
  for _ = 1, 8 do
    if (c & 0x80) ~= 0 then c = ((c << 1) ~ 0x07) & 0xFF else c = (c << 1) & 0xFF end
  end
  T[i] = c
end

local rx, rxn = {}, 0
local seq, last_rx_seq = 0, 0
local sent, good, bad, lost, junk = 0, 0, 0, 0, 0
local awaiting = false
local last_send = 0
local tmax, tsum, ncalls, maxavail = 0, 0, 0, 0
local last_stat = 0

local function now_us() return micros():toint() end

local function handle_frame()
  local c = 0
  for i = 1, REP_LEN - 1 do c = T[c ~ rx[i]] end
  if c ~= rx[REP_LEN] then return false end
  -- layout: 5A seq rev(2) period(2) zc_t(4) phase(2) amp vbat(2) cur(2) temp flags pad(4) crc
  local function u16(i) return rx[i] | (rx[i+1] << 8) end
  local zc = rx[7] | (rx[8] << 8) | (rx[9] << 16) | (rx[10] << 24)
  logger:write('ESCR', 'Seq,Rev,Per,ZcT,Ph,Amp,Vb,Cur,Tmp,Flg', 'BHHIHBHHBB',
               rx[2], u16(3), u16(5), zc, u16(11), rx[13], u16(14), u16(16), rx[18], rx[19])
  last_rx_seq = rx[2]
  return true
end

local function update()
  local t0 = now_us()
  local n = port:available():toint()
  if n > maxavail then maxavail = n end
  while n > 0 do
    local b = port:read()
    n = n - 1
    if rxn == 0 and b ~= 0x5A then
      junk = junk + 1
    else
      rxn = rxn + 1
      rx[rxn] = b
      if rxn == REP_LEN then
        if handle_frame() then good = good + 1; awaiting = false
        else bad = bad + 1 end
        rxn = 0
      end
    end
  end
  if (t0 - last_send) >= PERIOD_US then
    if awaiting then lost = lost + 1; rxn = 0 end
    seq = (seq + 1) & 0xFF
    local ph = (seq * 97) & 0xFFFF
    local cmd = {0xA5, seq, last_rx_seq, 40, ph & 0xFF, ph >> 8, 120}
    local c = 0
    for i = 1, CMD_LEN - 1 do c = T[c ~ cmd[i]] end
    cmd[CMD_LEN] = c
    for i = 1, CMD_LEN do port:write(cmd[i]) end
    sent = sent + 1
    awaiting = true
    last_send = t0
  end
  local dt = now_us() - t0
  if dt > tmax then tmax = dt end
  tsum = tsum + dt
  ncalls = ncalls + 1
  if t0 - last_stat >= 1000000 then
    local avg = ncalls > 0 and (tsum // ncalls) or 0
    logger:write('ESCS', 'Sent,Good,Bad,Lost,Junk,TAvg,TMax,Calls,MaxAv', 'IIIIIIIII',
                 sent, good, bad, lost, junk, avg, tmax, ncalls, maxavail)
    gcs:send_text(6, string.format("ESCL s=%d g=%d b=%d l=%d j=%d tavg=%d tmax=%d calls=%d av=%d",
                  sent, good, bad, lost, junk, avg, tmax, ncalls, maxavail))
    tmax, tsum, ncalls, maxavail = 0, 0, 0, 0
    last_stat = t0
  end
  return update, 1
end

gcs:send_text(6, string.format("ESCL start baud=%d period=%d", BAUD, PERIOD_US))
return update, 1
