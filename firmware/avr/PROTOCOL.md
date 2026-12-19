# U7 ↔ XIAO serial protocol (version 9)

The binary contract is `../lib/protocol.h` (shared with the XIAO firmware); this page explains it. Keep both in sync.
The register model of the original mainboard (remote control on J9, `CMD_P300_READ` / `CMD_P300_WRITE`) is
`../lib/p300_regs.h` and the P300 repository `docs/modbus.md`.

## Roles

- **The AVR (U7) is the controller.** It runs the ventilation on its own:
  - level from its week schedule or the fallback level (default level 2);
  - bypass, frost protection, supply-air monitoring and the fan-failure stop;
  - weekly calibration (from the RTC; without valid time, every 7 days of uptime).
- **The XIAO extends it.** It requests levels for a limited time (demand control from sensor nodes, Home Assistant, user). It also changes settings and the schedule, sets the clock, and receives every measurement.
- Safety functions always win over a request: frost cycle, supply air too cold, fan fault, calibration.
- If the XIAO stops sending, its request ends after `link_timeout_s` (default 300 s) and the AVR goes back to its own schedule. The AVR also raises warning fault 9 (`FAULT_LINK`).

## Physical link

| | |
|---|---|
| UART | 1 000 000 bit/s, 8N1, no flow control |
| AVR TX | PA4 → 1 kΩ → XIAO D7 |
| AVR RX | PA5 ← 1 kΩ ← XIAO D6 |
| Attention line | PA6 → XIAO D0, high while a fault other than a warning is active |

The AVR runs from its internal 24 MHz oscillator (factory calibrated, no crystal). 24 MHz / 16 / 1 Mbit/s gives an exact baud register value (96), so the residual error is only the oscillator tolerance.

## Frame

```
0xA5 | LEN | TYPE | SEQ | PAYLOAD (LEN bytes) | CRC16 low | CRC16 high
```

| Field | Meaning |
|---|---|
| CRC | CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over LEN, TYPE, SEQ and PAYLOAD |
| LEN | at most 200 |
| Byte order | little endian for all multi-byte fields |
| Resync | a receiver drops a partial frame after 5 ms of silence and waits for the next 0xA5 |
| TYPE | below 0x80: command XIAO → AVR. 0x80 and above: message AVR → XIAO |
| SEQ | chosen by the sender. Every command is answered with `MSG_ACK` carrying the command's SEQ and TYPE. The AVR numbers its own messages with a running SEQ; the XIAO does not acknowledge them |

**Units:**

| Quantity | Unit |
|---|---|
| Temperature | 0.01 °C |
| Pressure | mPa |
| Voltage | mV |
| Speed | rpm |
| Flow | m³/h |
| Fan output | 0–255 (≙ 0–10 V) |

Invalid values are `0x8000` (int16), `0x80000000` (int32) or `0xFFFF` (uint16).

## Commands (XIAO → AVR)

| Type | Name | Payload | Notes |
|---|---|---|---|
| 0x01 | PING | – | keeps the link alive; send every few seconds |
| 0x02 | GET_INFO | – | → `MSG_INFO` |
| 0x03 | GET_STATUS | – | → `MSG_STATUS`, all measurements and `MSG_NODE_PRESENCE` |
| 0x10 | SET_LEVEL | level u8 (0–3), duration_min u16 | request; 0 = until CLEAR_LEVEL or link loss. A level set at the remote control ends the request (the last command wins) |
| 0x16 | CLEAR_LEVEL | – | back to the level of the remote control / timer program |
| 0x17 | P300_WRITE | addr u16, n u8, n values | writes the register model of the original exactly like the remote control does (e.g. Reg 0 level incl. 9 = 1F, Reg 7 commands summer/SOS/calibration, Reg 512 ff. programs). Same checks as on J9; Reg 12 and Reg 47 are refused (`BAD_VALUE`) |
| 0x18 | P300_READ | addr u16, n u8 (1–120) | → `MSG_P300_REGS`, the values the remote control would read |
| 0x11 | SET_BYPASS_MODE | mode u8 | 0 auto, 1 open, 2 closed, 3 open forced. 1 is refused (`NOT_POSSIBLE`) unless T1 > T min and falls back to auto below T min − 0.5 K (`EV_BYPASS_MODE_RESET`), like the original. 3 ignores T min and sets warning 13 |
| 0x12 | SET_OUTPUT | output u8, on u8 | 0 EXT1 (J15-6), 1 EXT2 (J15-7), 2 K4 (J3 / J15-5). K4 answers `LOCKED` while the heater function is enabled |
| 0x13 | SET_IO | mode u8 | J15 pin 1 (PD0 via 1 kΩ): 0 input, 1 input with pull-up, 2 analog, 3 output low, 4 output high |
| 0x14 | BUZZER | count u8, on_ms u16, off_ms u16 | e.g. acknowledgement tones |
| 0x15 | FAN_MANUAL | enable u8, out_exhaust u8, out_supply u8 | test mode, raw outputs, ends after 10 min |
| 0x20 | START_CALIBRATION | kind u8 | 0 regular, 1 initial (also sets the filter reference) |
| 0x21 | ABORT_CALIBRATION | – | |
| 0x22 | CLEAR_FAULTS | – | ends the fan lock-out, a failed initial calibration, I²C and config faults |
| 0x23 | FILTER_CHANGED | – | the next successful calibration becomes the new filter reference |
| 0x24 | SET_HOURS | hours u32, service_left_h u16 | restore or correct the operating hours (also lower values) and, unless 0xFFFF, the service countdown. Used for the 16-bit overflow correction after a migration and to restore the backup |
| 0x25 | GET_CAL_DATA | – | → `MSG_CAL_DATA` (backup on the XIAO) |
| 0x26 | SET_CAL_DATA | `msg_cal_data` | restore the calibration, e.g. after replacing the mainboard. `BUSY` during a calibration |
| 0x30 | GET_CONFIG | id u8 | → `MSG_CONFIG` |
| 0x31 | SET_CONFIG | id u8, value i32 | range-checked, stored in the flash 3 s after the last change (see "Settings in the flash") |
| 0x32 | CONFIG_DEFAULTS | – | calibration and schedule are kept |
| 0x34 | GET_CONFIG_ALL | first u8 | → `MSG_CONFIG_ALL`: all values from id `first` on in one frame (up to 48), with `settings_crc` |
| 0x33 | SET_CONFIG_FORCE | id u8, value i32 | like SET_CONFIG, but bypass T max / T min may leave the limits of the original (force range below); sets warning 13 while a value is outside the original limits |
| 0x38 | GET_TIME | – | → `MSG_TIME` |
| 0x39 | SET_TIME | local_time u32 | seconds since 1970-01-01 00:00 **local time**; re-send after DST changes |
| 0x3A | GET_SCHEDULE | index u8 (0–19) | → `MSG_SCHEDULE` |
| 0x3B | SET_SCHEDULE | index, level, days, start_h, start_m, end_h, end_m (u8 each) | timer program in the format of the original (Reg 512 ff.): days bit 0 = Monday … bit 6 = Sunday, 0 = unused; level 0–3 or 9 (1F). At the start minute the level is saved and set, at the end minute the saved level returns. Overlapping programs keep the first saved level; setting a level by hand ends the program state; deleting the running program restores the saved level |
| 0x40 | SPS30_CLEAN | port u8 | fan cleaning of the SPS30 on that port |
| 0x41 | RESCAN_NODES | – | probe all sensor ports → `MSG_NODE_PRESENCE` |
| 0x42 | CO2_FRC | port u8 (0xFF = control sensor), ref_ppm u16 (0 = config 45) | maintenance calibration of an SCD41 whose module sits in outdoor / supply air: fans stay at the chosen level, automatic functions paused (1F or off recommended: a strong air stream disturbs the photoacoustic sensor), wait at least 3 min until the last 3 min of readings lie within 20 ppm, then forced recalibration (datasheet v1.5, 3.7.1); limit 30 min. Result as `MSG_CO2_EVENT`. `BUSY` while one runs, `NO_HARDWARE` without a measuring SCD41 |
| 0x43 | CO2_ABORT | – | ends a waiting CO2_FRC (`BUSY` during the < 1 s the sensor executes it) |
| 0x44 | CO2_RESET | – | forget the CO₂ baseline history and the offset |
| 0x45 | CTRL_DISABLE | mask u8 (`CTRL_F_*`, 0 = none) | switch automatic functions off at runtime, in addition to config 44 (e.g. the XIAO has room sensors and switches the bedroom estimate off). Cleared on link loss: then the AVR runs all functions of config 44 again |
| 0x46 | REQUEST_FLOW | flow u16 (m³/h, 0 = clear), duration_min u16 (0 = until cleared) | minimum exhaust flow of the XIAO, e.g. from room sensors. Raises the flow of the level, at most to the flow of level 3 and below the pressure limit (config 76). Ends on link loss |
| 0x4A | GAS_STATE | valid u8 (bit per port), mean f32 × 5, std f32 × 5 (as `MSG_GAS_STATE`) | learned VOC baselines back after a restart of the AVR: an SGP41 that started less than 5 min ago (or starts within 5 min) continues with them instead of learning for about an hour. The XIAO sends them only if not older than 10 min (Sensirion: resume after an interruption of up to 10 min) |
| 0x7D | GATEWAY_TEST | – | after the ACK the XIAO link becomes Modbus RTU 4800 8N1, slave 1, with the register model of the original mainboard (as on J9; only the baud register changes, TX/RX stay enabled). The AVR keeps controlling the unit; back only by a reset (UPDI from the XIAO, SW1, power). For testing the gateway mode of the XIAO on this board |
| 0x7E | REBOOT | magic u8 = 0x5A | |

**ACK results:**

| Code | Meaning |
|---|---|
| 0 | OK |
| 1 | bad length |
| 2 | bad value |
| 3 | unknown command |
| 4 | busy |
| 5 | not possible (preconditions) |
| 6 | no hardware |
| 7 | locked |

## Messages (AVR → XIAO)

| Type | Name | When | Content |
|---|---|---|---|
| 0x80 | ACK | per command | ref_seq, ref_type, result |
| 0x81 | INFO | boot, on request | protocol and firmware version, reset flags, hardware found, uptime, UART errors, build id (git commit), dirty flag, flash CRC, operating hours (u32), service countdown in hours (u16, like original Reg 40/41), state flags (bit 0: settings were invalid at power-up and set to defaults; bit 1 unused, was "migration") |
| 0x82 | STATUS | on every change, at least every 5 s | see below |
| 0x83 | FANS | every `report_period_ms` (1 s) | flow setpoints; rpm setpoint and measured; outputs |
| 0x84 | TEMPS | every report period | T1 outdoor, T2 supply, T3 extract, T4 exhaust |
| 0x85 | PRESSURE | every report period | source in use; SDP810 exhaust/supply; J7 sensor 1/2 (mPa); J7 zero point per sensor (mV, 1000 until measured) and a bit per sensor "measured at standstill since power-up" (version 8; version 7 frames end after J7 sensor 2) |
| 0x86 | ANALOG | every report period | J8 AQ/RH/VOL and J7 1/2 in mV (input side); J15 IO; die temperature in 0.1 °C and the RAM the stack never reached in bytes (version 9; version 8 frames end after IO) |
| 0x87 | NODE | **immediately after each sensor reading** | port, kind, data (below) |
| 0x88 | CONFIG | on request | id, value |
| 0x89 | NODE_PRESENCE | boot, rescan, on request | per port a bit mask of the sensors found |
| 0x8A | EVENT | when it happens | code, arg (below) |
| 0x8B | CALIBRATION | start, every 5 s cycle, result | kind, result, point, step, rpm, outputs, dp, dp target |
| 0x8C | TIME | on request | local_time, valid |
| 0x8D | SCHEDULE | on request | one timer program (`program_entry`) |
| 0x90 | P300_REGS | on request | addr u16, n u8, n values (answer to `P300_READ`) |
| 0x91 | CONFIG_ALL | on request | first u8, count u8, total u8 (number of ids of this firmware), settings_crc u16, count × value i32. If `first + count < total`, ask again from `first + count` |
| 0x8E | – | – | unused (was LEGACY, migration over J9; removed 14.11.2026, do not reuse) |
| 0x8F | CAL_DATA | on request | calibration data incl. the operating hours at the start of the service countdown |
| 0x92 | CO2 | with every reading of the control sensor (5 s) | port, flags (bit 0 corrected, 1 ASC off, 2 FRC running, 3 FRC reference pending), raw ppm, corrected ppm, offset, baseline (0xFFFF = not yet), baseline source (1 minimum, 2 decay curves), days, needed exhaust flow (m³/h, 0 = unknown), bedroom estimate (0xFFFF = none), CO₂ source (0.1 l/h, 0xFFFF = not yet), FRC phase and seconds left, serial number |
| 0x93 | CO2_DAY | end of every day | day (since 1970, local; 0 without RTC), stored flag, lowest 10 min mean, decay estimate, baseline, offset, serial number (history on the XIAO) |
| 0x94 | CO2_EVENT | when it happens | code (1 FRC ok, value = correction; 2 FRC failed; 3 not stable in time; 4 aborted; 5 other sensor, baseline restarted; 6 reset; 7 offset changed, value = offset), port, value, reference, day, serial number |
| 0x97 | GAS_STATE | once a minute, if an SGP41 runs for at least 3 h | valid u8 (bit per port), mean f32 × 5, std f32 × 5: states of the Sensirion VOC algorithm (`GasIndexAlgorithm_get_states`), kept by the XIAO in RAM that survives its restart, given back with `CMD_GAS_STATE` |

**`MSG_STATUS` fields:**
- state, level, level_source (0 remote control, 1 timer program, 2 XIAO, 6 XIAO minimum flow, 7 demand mode; 3–5 no longer used), remaining request minutes, faults (bit field)
- bypass state and mode, driver outputs (bit 0 K1 alarm relay … bit 6 buzzer)
- calibration status and point (0 high, 1 low), filter index (speed rise vs. reference in 0.1 %)
- pressure source, heater active and its 0–10 V output
- remote control view: `p300_level` (Reg 0: 0–3, 9 = 1F), running `program` (0–19, −1 none), `remote_flags` (bit 0 summer mode: supply fan off, bit 1 SOS: extract fan off until restart, bit 2 standby, bit 3 1F in its off phase), `standby_left_min` (level 0 returns to level 2 after Reg 42 hours)
- `settings_crc`: CRC over all configuration values and timer programs. It changes with every setting change, also those made at the remote control; calibration, operating hours and measurements do not change it
- automatic functions: `ctrl_active` (`CTRL_F_*` acting now), `ctrl_disabled` (runtime mask), `ctrl_funcs` (config 44), `auto_flow` (exhaust flow set by them, 0 = flow of the level), `xiao_flow_left_min`

**States:**

| Code | State |
|---|---|
| 0 | startup |
| 1 | normal |
| 2 | off (level 0, fans at 0 V) |
| 3 | frost cycle |
| 4 | supply air too cold (fans off for a while) |
| 5 | calibration |
| 6 | fan fault (both fans stopped) |
| 7 | manual test |

**Sensor nodes:**
- Ports 0–4 are J30–J34, which are TCA9548A channels 7, 4, 6, 5, 3. The SDP810 on J20 share channel 7 (exhaust, with port 0) and channel 6 (supply, with port 2); channel 2 is the RTC.
- The kinds and their bits in `MSG_NODE_PRESENCE`:

| Kind | Sensor | Bit | Data | Rate |
|---|---|---|---|---|
| 1 | SHT45 | 0 | t, rh | every 2 s |
| 2 | SCD41 | 1 | CO₂ ppm, t, rh | every 5 s |
| 3 | SGP41 | 2 | raw VOC/NOx ticks and a conditioning flag | every 1 s |
| 4 | SPS30 | 3 | mass concentrations PM1/2.5/4/10 (0.1 µg/m³); number concentrations PM0.5–10 (0.1 #/cm³); typical particle size (0.001 µm) | every 1 s |

- For the SGP41, the VOC/NOx index algorithm runs on the XIAO. The AVR compensates the SGP41 with the SHT45 on the same node.
- SCD41: at every start the AVR reads the serial number and switches the automatic self-calibration (ASC) off (not
  persisted in the sensor). `MSG_NODE` carries the raw value; baseline, offset and demand are in `MSG_CO2`.

**CO₂ (control sensor = config 46, or the first port with an SCD41):**
- Software baseline (`lib/co2_baseline.h`): 10 min means while the unit ventilates normally; per day the lowest mean
  and the outdoor estimate from decay curves (three means 60 min apart while the level falls exponentially at
  constant level). Baseline over the last 14 days = median of the decay estimates (at least 3, at most 150 ppm below
  the lowest minimum), else the lowest daily minimum. From 3 days on: offset = outdoor level (config 45) + home delta −
  baseline, at most ±50 ppm change per day, limited to ±400 ppm. The home delta is 0 until the first FRC; an FRC
  records it so that afterwards only drift is corrected.
- History in the EEPROM at 0x0190 (14 days, 74 bytes with magic and CRC), written once a day; another serial number
  on the control port restarts it.
- Demand estimate (`co2_demand`): the home as one mixed volume, V dC/dt = G − Q (C − C_out). From minute means of
  the corrected extract value C and the exhaust flow Q over 10 min the CO₂ source G = Q (C − C_out) + V dC/dt is
  estimated and low-pass filtered (10 min). The term V dC/dt keeps it right while the flow changes. V = 2 × base
  flow (0.5 air changes per hour); a wrong V only slows the estimate. `MSG_CO2` reports G (0.1 l/h; about 15–20 l/h
  per person). The flow itself comes from the demand mode (config 50–71, 76, 77); the day / night CO₂ functions,
  pre-ventilation and the bedroom estimate of 17.11.2026 were removed on 11.12.2026.

**Automatic functions (config 44 `CTRL_F_*`, also switchable at runtime with `CTRL_DISABLE`):** bit 0 baseline
correction. `REQUEST_FLOW` of the XIAO raises the flow of the level (`level_source` 6). Changes ramp by the control
curve (demand mode) or by at most +20 / −5 m³/h per minute; during the maintenance calibration the chosen level applies
at once.

**Events:**

| Code | Event |
|---|---|
| 1 | boot (arg = reset flags) |
| 2 / 3 | fault set / cleared (arg = code) |
| 4 | bypass move done |
| 5 | XIAO request expired |
| 6 / 7 | frost cycle start / end |
| 8 | config changed |
| 9 | node changed |
| 10 | I²C recovery |
| 11 | calibration started by the AVR itself |
| 12 | factory reset by button SW1 held at power-up (arg 1 = settings and schedule, 2 = also calibration) |
| 13 | unused (was "migration over J9", removed 14.11.2026) |
| 14 | manual bypass "open" ended: T1 fell below T min; arg = T1 in 0.1 °C |
| 15 | button SW1 held ≥ 10 s at runtime: the XIAO resets its Wi-Fi and login settings |
| 16 | `EV_STORE_BEGIN`: the settings go to the flash in 20 ms (arg); the XIAO sends nothing until `EV_STORE_END`, at most 300 ms |
| 17 | `EV_STORE_END`: arg 0 = written, 1 = write or verify error, 2 = not writable (fuses, `INFO_STORE_FUSES`) |

## Faults, blink and beep codes

The fault code is the bit number in `MSG_STATUS.faults`, and it is also the blink code on the fault LED (D92). Warnings are shown as well.

- Every active fault is shown in turn, in ascending order: n flashes (0.2 s on, 0.3 s off), then a pause of 1.5 s, then the next code.
- After the highest active code the sequence starts again at the lowest. There is no longer pause at the start of a round, so with several codes count two rounds.
- Example with codes 1 and 12: 1 flash, pause, 12 flashes, pause, 1 flash, …

For errors, the buzzer beeps the same code once when the fault appears, and repeats it every `buzzer_repeat_min` (default 30 min). Warnings (W) never beep.

| Code | Fault | Original |
|---|---|---|
| 1 | W: not calibrated, fans run on fallback speeds | Error 01 |
| 2 | calibration pressure not reachable | Error 02 |
| 3 | temperature sensor open/short | (Error 03) |
| 4 | pressure source lost | (Error 04) |
| 5 | fan does not turn although driven → both fans stopped, 3 retries every 10 min, then fans stay at 0 V until CLEAR_FAULTS | (Error 05) |
| 6 | W: filter, speed rise above `filter_warn_pct` | filter detection |
| 7 | calibration reached pressure below 1100 rpm (icing) | Error 07 |
| 8 | supply air below 6 °C → fans off 60 min, then 2 min test | Error 08 |
| 9 | W: XIAO silent, its request expired | – |
| 10 | I²C bus stuck | – |
| 11 | W: settings invalid (flash and EEPROM), defaults loaded | – |
| 12 | W: RTC fitted but time lost → no schedule, weekly calibration by uptime | – |
| 13 | W: bypass safety of the original overridden (bypass forced open, or T max / T min outside 20–30 / 10–20 °C) | – |
| 14 | W: bypass position implausible: flap closed but heat recovery (T2−T1)/(T3−T1) < 60 %, or flap open but heat recovery > 70 %; 30 min steady operation (15 min after a flap move or level change, T3−T1 ≥ 8 K). The original cannot detect this (no flap feedback; only Error 02 at the next calibration) | – |

**Run LED:**

| State | Pattern |
|---|---|
| Normal | 1 s on / 1 s off |
| Level 0 | short flash every 3 s |
| Calibration | 4 Hz |
| Frost or supply cold | double flash |
| Fan fault | off |
| Test mode | 0.5 s on / 0.5 s off |
| Startup | steady |

**At power-up:** both LEDs on for 0.6 s with a short beep (0.1 s, lamp and buzzer test). With the J7 board, a long beep (0.5 s) follows when the zero point measurement starts; the run LED stays on (startup) until it is done (about 10 s, at most 30 s), then the fans start. No long beep with J7 plugged in means that J7 was not detected (both inputs below 0.5 V).

## Configuration ids

Defaults, limits and their sources are in `src/settings.c`.

| Id | Name | Default |
|---|---|---|
| 0 | variant (0 AP300, 1 AP450) | 0 |
| 1 | base flow at level 2, m³/h | 140 |
| 2 / 3 | level 1 / level 3 in % of base | 70 / 130 |
| 4 | supply in % of exhaust | 95 |
| 5 | fallback level | 2 |
| 6 | link timeout, s (0–86400) | 300 |
| 7 | bypass enabled | 1 |
| 8 / 9 | bypass Tmax / Tmin, 0.1 °C. Limits of the original (remote control, manual p. 18): 20–30 / 10–20 °C; with SET_CONFIG_FORCE 15–35 / 5–25 °C | 250 / 150 |
| 10 | bypass run time, s (5-300, short values for test moves) | 190 |
| 11 / 12 | frost on / off (T4), 0.1 °C | 20 / 80 |
| 13 | frost delay, s | 90 |
| 14 / 15 | frost supply min / exhaust min, rpm | 680 / 1000 |
| 16 | supply cold limit (T2), 0.1 °C | 60 |
| 17 | supply cold off time, min | 60 |
| 18 | heater function enabled | 0 |
| 19 | heater on below T1, 0.1 °C | 0 |
| 20 | heater T4 target, 0.1 °C | 30 |
| 21 | min supply rpm with heater | 1200 |
| 22 / 23 | fallback rpm at level 2, exhaust / supply | 1850 / 2010 |
| 24 / 25 / 26 | fan feed forward / Kp / Ki | 75 / 20 / 40 |
| 27 | fan min output | 31 |
| 28 | fan max rpm | 3200 |
| 29 | filter warning, % | 15 |
| 30 | buzzer enabled | 1 |
| 31 | buzzer repeat, min | 30 |
| 32 | pressure source (0 auto, 1 SDP810, 2 J7, 3 none) | 0 |
| 33 / 34 | calibration dp high / low, 0.1 Pa | 500 / 350 |
| 35 | invert SDP810 sign (bit 0 exhaust, bit 1 supply) | 0 |
| 36 | report period, ms | 1000 |
| 37 | weekly calibration | 1 |
| 38 / 39 | weekly calibration day (0 = Sunday) / hour | 1 / 10 |
| 40 | schedule enabled | 1 |
| 41 | radio address reported to the remote control (original Reg 5/6, high byte = Reg 5) | 0xFAFA (unknown) |
| 42 | fireplace (original Reg 13: 0 none, 1 fireplace; 4 = factory value of the original) | 0 |
| 43 | standby after switching off, hours (Reg 42) | 2 |
| 44 | automatic functions, bits `CTRL_F_*`: 0 CO₂ baseline correction | 1 |
| 45 | assumed outdoor CO₂ level, ppm | 425 |
| 46 | port of the CO₂ control sensor, −1 = first port with an SCD41 | −1 |
| 47 | start delay after power-up, s (2–600): fans stay off, e.g. to close the housing; 2 short beeps when they start | 60 |
| 48 | sensor map: bits 3p..3p+2 place of port J3p (0 none, 1 outdoor, 2 supply, 3 extract, 4 exhaust); bit 16+i: T(i+1) from the SHT45 of its place. Bypass and frost keep the NTC; a failed NTC is replaced by the SHT45 of its place | J30–J33 = places 1–4, NTC |
| 49 | remote control fields T1–T4, S1, S2: 5 bits each (`RVIEW_*` in lib/protocol.h: 0 default, 1–4 measuring point, 5–8 RH, 9–12 NTC, 13–16 SHT45, 17/18 flow, 19/20 rpm / 10, 21/22 heat recovery %, 23/24 pressure Pa, 25 CO₂ ppm / 10) | 0 |
| 50 | demand mode: 0 fixed flows, 1 profiles | 0 |
| 51–71 | profiles of level 1–3, 7 values each (51 + 7 × (level − 1) + `PROF_*`: flow min, flow max, CO₂, RH max, RH min, VOC, NOx; 0 = off / default) | see `src/settings.c` |
| 72 / 73 | bypass dew point check (0/1) / margin, 0.1 K | |
| 74 | bypass goal: 0 cool, 1 warm | 0 |
| 75 | heat exchanger: 0 sensible, 1 enthalpy | 0 |
| 76 | pressure limit of demand mode and XIAO flow, 0.1 Pa (0 = off) | 500 |
| 77 | demand control curve: 0 tolerant, 1 quiet, 2 balanced, 3 fast, 4 strict | 3 |

The layout changed on 11.12.2026 (old 45/46 and 49–57 removed, the rest moved down); a stored page with 89 values
is converted once at start.

Sources of the defaults: `src/settings.c`.

### Settings in the flash

Config values (32 bit) and timer programs are kept in the AVR flash, not in the EEPROM (decision 17.11.2026: the
512 bytes of EEPROM were full; these values rarely change). The EEPROM keeps calibration data, operating hours, the
CO₂ baseline and the factory reset stage.

- Two pages at the end of the flash, 0x1FC00 and 0x1FE00, written in turn. Each holds magic, number of values,
  sequence number, the 120 bytes of timer programs, the values and a CRC. At power-up the valid page with the higher
  sequence number counts; a power failure while writing costs at most the last change. A page of a firmware with
  more or fewer values is read as far as both know them, the rest gets defaults.
- A change is written 3 s after the last one, so a remote-control menu or a slider costs one write. 10 000 erase
  cycles per page (AVR DA datasheet, flash endurance), two pages in turn.
- While a page is erased and written the CPU stalls for some milliseconds and the UART loses received bytes. The
  AVR therefore sends `EV_STORE_BEGIN`, waits until it is sent plus 20 ms, writes, and sends `EV_STORE_END`. A
  command that still got lost is repeated by the XIAO (3 tries). The level and the bypass state are not stored:
  after a power failure the unit starts at level 2 like the original.
- **Fuses:** the AVR can only write its own flash from the BOOT section into the APPCODE section behind it. Therefore
  `BOOTSIZE = 0xFE` (BOOT 0x00000–0x1FBFF, the whole firmware) and `CODESIZE = 0x00` (APPCODE = the two pages). The
  firmware moves the interrupt vectors to the start of the BOOT section (`CPUINT.CTRLA.IVSEL`). Without these fuses
  `MSG_INFO` has `INFO_STORE_FUSES` (0x04) and changes hold only until the next power-up. The XIAO sets the fuses
  after flashing the image, or alone if the image is right; `make flash` sets them with pymcuprog.
- **No valid page** (new AVR, `make flash` with chip erase): defaults, written to the flash, `INFO_DEFAULTS`; the
  XIAO restores its backup. EEPROM 0x0020–0x016F is free.

## Firmware update (XIAO → AVR)

The XIAO flashes the AVR through UPDI (SerialUPDI on D2/D3). The AVR has no bootloader and does not take part in the update. During programming it is held in reset: all pins are inputs, the ULN2003A pull-downs switch the relays off, and the 47k pull-downs put both fan inputs at 0 V. So the ventilation stops for the few seconds of the update and starts again cleanly afterwards.

Version check before and after an update uses `MSG_INFO` (`CMD_GET_INFO`):

| Field | Use |
|---|---|
| `proto_version` | the XIAO only talks to an AVR firmware with a protocol version it knows |
| `fw_major` / `fw_minor` / `fw_patch` | release version |
| `fw_build` | first 8 hex digits of the git commit of the build (Makefile) |
| `fw_dirty` | 1 = built from a working tree with uncommitted changes |
| `fw_crc` | CRC-16/CCITT-FALSE over the flashed program image, computed at every boot. The XIAO compares it with the CRC of the image it flashed, so a successful update is verified byte-exact |

Recommended sequence on the XIAO:
1. `CMD_GET_INFO` to read the version.
2. If it differs from the bundled image: UPDI erase, write, verify, then the fuses `BOOTSIZE`/`CODESIZE` (only if they
   differ). With the right image but `INFO_STORE_FUSES`: only the fuses.
3. Reset.
4. Wait for `MSG_INFO` after boot and check `fw_build` and `fw_crc`.
5. If the write or verify fails, flash again. Until a verified image is in place the AVR does not run, and the outputs stay in their safe reset state. After repeated failures, report the error to Home Assistant.

## Factory reset without the XIAO (button SW1)

SW1 (PB5 against GND) is read once at power-up:

| Power-up | Effect | Feedback |
|---|---|---|
| button held | settings and timer programs back to defaults (calibration kept) | 3 beeps, `EV_FACTORY_RESET` arg 1 |
| button held again at the next power-up | additionally the calibration is cleared | 5 beeps, `EV_FACTORY_RESET` arg 2 |
| button not held | the stage marker in EEPROM is cleared | – |

`CMD_CONFIG_DEFAULTS` does the same as the first stage from the XIAO.

## Migration from an original mainboard and backup on the XIAO

**Taking over the settings of an original mainboard.** The AVR does not read an original mainboard itself (the
migration mode over J9 was removed on 14.11.2026: the board cannot be supplied over USB-C, and the XIAO does the
reading anyway). The XIAO reads the original as gateway, keeps the raw data as backup and imports them into the AVR
with the normal commands: `SET_CONFIG` (radio address `CFG_RADIO_ADDR`, base flow, variant, bypass T max / T min,
fireplace, standby hours), `SET_SCHEDULE` (the programs have the same format on both boards), `SET_HOURS` (operating
hours, service countdown), then an initial calibration. See docs/migration.md.

**Operating hours overflow.** The original counts in 16 bit (wraps after 65 536 h, about 7.5 years). The AVR takes the
16-bit value; the XIAO corrects it with `SET_HOURS` once the date is known: hours ≈ 16-bit value + k × 65 536, with
k chosen so that the result fits continuous operation since commissioning (date from the production label, e.g.
"Date: YYWW", entered by the user, or the start of the sales period as an assumption).

**Backup on the XIAO.** The XIAO keeps a copy of everything that defines the unit: its own settings, all
configuration values of the AVR (`GET_CONFIG`), the timer programs (`GET_SCHEDULE`), the operating hours
(`MSG_INFO`) and the raw data of an original mainboard it read as gateway.

- **Versioned, only on changes.** A new backup version is written only when a setting changes: `settings_crc` in
  `MSG_STATUS` differs from the one of the last version (the XIAO then reads `GET_CONFIG_ALL` and `GET_SCHEDULE`),
  or a setting of the XIAO itself changes. Calibration results, operating hours and
  measured values do not create a version; they are refreshed in the current one. The XIAO keeps several versions
  so that a wrong change can be undone.
- **Restore.** If `MSG_INFO` reports state flag bit 0 (new or erased AVR, e.g. after replacing the mainboard) or the
  user selects a version, the XIAO restores it with `SET_CONFIG`, `SET_SCHEDULE`, `SET_CAL_DATA` and `SET_HOURS` and
  then starts a calibration: restored settings can change the flows, and the old speeds may belong to other fans or
  another board. With restored calibration data a regular calibration (kind 0) keeps the filter reference; without
  them an initial one (kind 1).
- In the other direction a replacement XIAO fetches its backup from the AVR.
- **Backup straight from an original mainboard.** The XIAO can also read an original mainboard itself (connected
  without the new board, as gateway between remote control and original). It stores the raw data as a backup version
  "original" (Reg 0–47 and the timer programs, raw). Placed on the new board later, it imports this version into an empty AVR
  with the conversion of `lib/p300_import.c`: `SET_CONFIG` for the settings,
  `SET_SCHEDULE` for the programs (only if none is set), `SET_HOURS` for hours and service countdown, then an
  initial calibration.

## Button SW1

| Action | Effect |
|---|---|
| held at power-up | factory reset (see above) |
| short press (50 ms – 3 s) at runtime | restart of the AVR (one beep) |
| held ≥ 10 s at runtime | one long beep while held, `EV_BUTTON_LONG`: the XIAO resets Wi-Fi and login to the setup state; the AVR settings stay |
| released after 3–10 s | nothing |

