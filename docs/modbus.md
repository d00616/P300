# Remote control protocol (Modbus RTU)

The original remote control of the Avent P300 talks to the mainboard over its radio module, which is connected to the
mainboard connector "COM" (J9) with a ribbon cable. The radio module is the Modbus **master**, the mainboard is the
**slave**. The replacement mainboard takes over the slave role, so that the original remote control keeps working.

This document describes

- the **original** register map, as far as it is known (recorded from the bus, analysed from the original firmware
  and the Pluggit manual), and
- what the **replacement mainboard (V4)** delivers for each register.

Valid for mainboard DTH-0003-0804-05 with remote control software **3.x (tested 03.08.01)**. With software 02.00.03
the protocol does not work. Other generations are not covered.

> **Firmware status:** the hardware for J9 is in place (AVR USART2); the migration from the original mainboard runs
> over the XIAO as gateway (not yet tested on a unit). The Modbus slave for the remote control in the AVR firmware is planned;
> this document is its specification.

## Physical layer

| Parameter | Value |
|---|---|
| Interface | UART, 3.3 V TTL, point to point |
| Format | 4800 baud, 8N1 |
| Protocol | Modbus RTU, slave address 1 |
| Master | radio module of the remote control |
| Slave | mainboard (original: NXP P89LPC936; replacement: AVR128DA48) |

J9 (2×4, 2.54 mm, only one row used, pins 1-3-5-7):

| Pin | Signal |
|---|---|
| 1 | +12 V supply for the radio module (replacement: via a 200 mA PTC fuse) |
| 3 | TxD mainboard → RxD radio module |
| 5 | TxD radio module → RxD mainboard |
| 7 | GND |

## Sequence

### Power-up

1. The radio module reads the radio address: `01 03 00 05 00 02 D4 0A` → answer `01 03 04 00 aa 00 bb cc cc`
   (Reg 5 = aa, Reg 6 = bb, cc cc = CRC; the address differs from unit to unit).
2. About 5.1 s later the same request again, although the first answer was valid. This is normal.
3. About 60 s of silence on the bus, then the radio module reports ready.
4. Cyclic operation.

### Cyclic operation

While the remote control is in use about once per second, otherwise about every 10 seconds, alternating:

```
master > 01 03 04 00 00 0C 44 FF        read 0x0400, 12 registers (Reg 0-23)
slave  < 01 03 18 03 0E 08 13 27 aa bb 01 00 00 00 00 00 04 17 10 FF 12 16 03 5B 56 02 00 cc cc
master > 01 03 04 0C 00 0C 84 FC        read 0x040C, 12 registers (Reg 24-47)
slave  < 01 03 18 00 03 02 08 08 02 7F 01 00 08 7A 08 AF 00 00 00 22 E3 02 60 67 17 52 00 4B F9
```

aa bb = radio address, cc cc = CRC. While the remote control shows temperatures it also reads 0x0408 (Reg 16–39) several times per second. The original answers about 40 ms after the request; a transaction takes about
80 ms. First block decoded: level 3,
base flow 140 m³/h, Thursday 19:39, T1 = −1 °C, T2 = 18 °C, T3 = 22 °C, T4 = 3 °C, S1 = 182, S2 = 172 m³/h.

### Writing

Always one register with function 0x10:

```
01 10 00 00 00 01 02 00 02 27 91    Reg 0 = 2   (level 2)
01 10 00 00 00 01 02 00 09 66 56    Reg 0 = 9   (level 1F, passed when stepping down to off)
01 10 00 00 00 01 02 00 00 A6 50    Reg 0 = 0   (off)
01 10 00 2A 00 01 02 00 02 20 5B    Reg 42 = 2  (right after switching off)
01 10 00 07 00 01 02 00 01 66 27    Reg 7 = 1   (start calibration)
```

Navigating the settings menu of the remote control produces no bus traffic. What is sent when settings are saved
has not been recorded yet.

### Summer mode

The summer mode switches the supply fan off (manual: only possible above T1 = 14 °C, ends below it).

- The remote control checks T1 itself: below 14 °C it does not send anything.
- On: the remote control writes Reg 7 = 0x21. The original mainboard stores the value, but only switches over if
  its own T1 is above 14 °C (Reg 26 = 0x16, supply fan off). Otherwise Reg 26 stays 0x02 and the remote control
  keeps re-sending 0x21.
- Off: Reg 7 = 0x20.

### Setting the clock

Setting weekday and time on the remote control produces two writes (capture, set to Sunday 12:01):

```
01 10 00 02 00 01 02 00 40 A6 42                 Reg 2 = 0x40           (Sunday)
01 10 00 02 00 03 06 00 40 00 0C 00 01 47 46     Reg 2-4 = 0x40, 12, 1  (Sunday 12:01)
```

The original mainboard knows weekday and time only, no date and no seconds. The replacement board sets its RTC
from these writes and keeps the date.

### SOS mode

Activated on the remote control with Service + Enter for 5 s (manual: only after consulting Pluggit, ends with a
short power interruption). The remote control writes Reg 7 = 0x80; the mainboard reports Reg 26 = 0x0B, the extract
fan stops and the supply fan slows down (capture). What the mode is for is not documented.

### Timer programs

The week programs are set on the remote control but **stored on the mainboard** (Reg 512–631, 6 registers per
program). When a program is saved, the remote control first reads the program, then writes one register at a time
(function 0x10): days, start time (2 registers), end time (2 registers) and the level last.

```
01 10 02 01 00 01 02 00 20 85 99          Reg 513 = 0x20       (Saturday)
01 10 02 02 00 02 04 00 0A 00 2C 4A C9    Reg 514/515 = 10:44  (start)
01 10 02 04 00 02 04 00 0A 00 2D 0B 23    Reg 516/517 = 10:45  (end)
01 10 02 00 00 01 02 00 01 44 50          Reg 512 = 1          (level 1)
```

Deleting a program writes all six registers as 0 in one request:

```
01 10 02 00 00 06 0C 00 00 00 00 00 00 00 00 00 00 00 00 AB B7    Reg 512-517 = 0
```

**The mainboard runs the programs itself** (capture, program Saturday 10:44–10:45 level 1, level 3 set by
hand before):

| Time | Reg 0 (level) | Reg 30 | Cause |
|---|---|---|---|
| 10:44 | 3 → 1 | 0x7F → 0x32 | program start, no command from the remote control |
| 10:45 | 1 → 3 | 0x32 → 0x7F | program end: back to the level before the program |

While a program runs, the low 7 bits of Reg 30 read 0x32 (a fixed value, not the program number) and the remote
control shows "program active"; it takes this from Reg 30 alone (checked by faking the value). Logic of the original
firmware:

- Every minute all 20 programs are checked: day set and start or end time equal to the current time (exact minute).
- Start: if no program is running, the current level is saved; then the level of the program is set and Reg 30 =
  0x32. The number of the active program is kept internally (readable at 0x0125 = Reg 293, not used by the remote).
- End: only if the ending program is the active one, the saved level is restored and Reg 30 = 0x7F. The same happens
  if the active program is deleted while it runs.
- Setting the level by hand ends the program state (Reg 30 = 0x7F).
- A program starting while another one runs keeps the level saved first.

The replacement board accepts the writes to Reg 512–631, keeps the programs and runs them in the same way.

### CRC

Modbus CRC16, polynomial 0xA001 (reflected), start value 0xFFFF, low byte first.
Example: `01 03 00 05 00 02` → CRC `D4 0A`.

## Addressing

- Function codes 0x03 (read holding registers) and 0x10 (write multiple registers, always one at a time).
- **Direct registers 0x0000–0x002F:** one register = one value (16 bit, mostly only the low byte used).
- **Packed registers 0x0400–0x0417:** each register holds two byte registers, `0x0400 + n` → high byte = Reg `2n`,
  low byte = Reg `2n+1`. The remote control only reads this range (2 × 12 registers = Reg 0–47).
- **0x0413** (Reg 38/39) is a real 16-bit value: countdown in seconds.
- Multi-byte values in Reg 33–46 are big-endian over two consecutive byte registers.
- **Read at most 12 registers per request** from an original mainboard, as the remote control does. The original
  checks neither address nor length: a read of 60 registers (0x0500, timer programs) overwrote its RAM behind the
  send buffer (observed 14.11.2026). The service interval went to 0, so the next calibration set Reg 40/41 to 0 and
  the remote control showed the filter symbol; the fan controllers oscillated and a calibration hung. A power cycle
  restores the RAM. The gateway reads in 12-register blocks for this reason. The replacement board answers longer
  requests correctly.

## Register map

Confidence of the original meaning: **confirmed** = verified with the remote control display, **strong** =
consistent over several recordings or found in the original firmware, **hypothesis** = plausible, not verified.

Column "V4": **yes** = real value from the replacement board, **emulated** = value that keeps the remote control
happy without a real function behind it, **–** = not supported.

| Reg | Access | Original meaning | Values / unit | Confidence | V4 |
|---|---|---|---|---|---|
| 0 | rw | fan level | 0 = off, 1–3 = level, **9 = level 1F** (moisture protection: 36 min level 1, 24 min off; the remote control writes 1, then 9) | confirmed | yes |
| 1 | rw | base volume flow | × 10 m³/h (14 = 140 m³/h, level 2); set in the menu of the remote control, applied at once without a new calibration (capture) | confirmed | yes |
| 2 | rw | day of week | bit mask 1 = Mon, 2 = Tue, 4 = Wed … 64 = Sun | confirmed | yes (real-time clock) |
| 3 | rw | hour | 0–23 | confirmed | yes (real-time clock) |
| 4 | rw | minute | 0–59 | confirmed | yes (real-time clock) |
| 5 | r | radio address part 1 | differs from unit to unit; 0xFA if none is stored | strong | yes, see note |
| 6 | r | radio address part 2 | differs from unit to unit; 0xFA if none is stored | strong | yes, see note |
| 7 | rw | command register | complete list from the original firmware: **0x01** start calibration; **0x20 / 0x21** summer mode off / on (on only at T1 ≥ 15 °C); **0x60** stop the countdown Reg 38/39 until restart; **0x80** SOS mode until restart. Other values have no effect. 0x20, 0x21 and 0x80 confirmed with the remote control. Reads back the last command | confirmed | yes (0x60 / 0x80: planned) |
| 8–11 | – | unknown | always 0 | – | emulated (0) |
| 12 | rw | **unit variant** | selects the defaults (base flow 160/230 m³/h …); **writing triggers a software reset – never write** | strong | read: yes (AP300/AP450); write: rejected |
| 13 | rw | fireplace mode | 0 = none, 1 = fireplace (set on the remote control, which then shows the fireplace symbol; capture). The factory default of the original firmware is 4 | confirmed | yes (planned: frost protection with fireplace) |
| 14 | rw | summer bypass T max | °C, 20–30: extract air temperature above which the bypass opens; written by the remote control after confirming (capture) | confirmed | yes |
| 15 | rw | summer bypass T min | °C, 10–20: outdoor temperature below which the bypass stays closed; written right after T max | confirmed | yes |
| 16 | r | T1 outdoor air | °C, int8 | confirmed | yes |
| 17 | r | T2 supply air | °C, int8 | confirmed | yes |
| 18 | r | T3 extract air | °C, int8 | confirmed | yes |
| 19 | r | T4 exhaust air | °C, int8 | confirmed | yes |
| 20 | r | volume flow S1 = extract | × 2 m³/h | confirmed | yes |
| 21 | r | volume flow S2 = supply | × 2 m³/h (always 95 % of S1) | confirmed | yes |
| 22 | r | calibration point index | 0/1 = high point (≈ 50 Pa), 2/3 = low point (≈ 35 Pa); 2 in normal operation | strong | emulated (2, changes during calibration) |
| 23 | r | **message code** for the display of the remote control | 0 = none, **0x90 = filter** (service countdown Reg 40/41 at 0, or calibration speed above the filter reference + 50). The original also sets 0x20, 0x30, 0x50 (fan fault), 0x70 and 0x80, partly with bit 0 (function 0x247F); not yet mapped to Error 03/04/05 | 0x90 confirmed (filter symbol on the remote control, 14.11.2026), rest firmware | 0x90 when FAULT_FILTER is set or the service countdown is 0, otherwise 0 |
| 24 | r | pre-heater control voltage | 0 = off, otherwise volts | strong | yes |
| 25 | r | calibration status | 0 = not calibrated, 1 = requested, 2 = initial calibration running, 3 = calibrated, 4 = weekly calibration running, 6 = initial calibration failed | confirmed | yes |
| **26** | r | **operating state** | 0x02 normal, 0x06 initial calibration, 0x07 weekly calibration, **0x08 not calibrated ("Error 01")**, 0x15 off, 0x05 frost protection cycle, 0x0A frost shutdown (fireplace), 0x0C initial calibration failed (Error 02/07), 0x14 supply air < 6 °C (Error 08), 0x16 summer mode, **0x0B SOS**, **0x01 test mode** (factory test), 0x09 locked/fault (several internal flags). The remote control shows summer mode as active only while this reads 0x16 | strong | yes (mapped to these codes) |
| 27, 28 | r | unknown | always 8 | – | emulated (8) |
| 29 | r | unknown | always 2 | – | emulated (2) |
| 30 | r | bypass and program status | bit 7 = 1: bypass not closed (0xFF open/moving, 0x7F closed); low 7 bits 0x32 while a timer program runs (0x7F otherwise) | confirmed | yes |
| 31 | r | unknown | always 1 | – | emulated (1) |
| 32 | – | unknown | always 0 | – | emulated (0) |
| 33/34 | r | speed fan 1 = extract | rpm (16 bit) | confirmed | yes |
| 35/36 | r | speed fan 2 = supply | rpm (16 bit) | confirmed | yes |
| 37 | – | unknown | always 0 | – | emulated (0) |
| 38/39 | r | countdown (= 0x0413) | seconds; starts at 7 200 s after power-up; without calibration (Error 01) the unit stops when it expires | confirmed | emulated: remaining time of a running calibration or fault wait, otherwise 0 |
| **40/41** | r | **service countdown** | hours; set to 9 000 after an initial calibration, counts down per operating hour. At 0 → Reg 23 = 0x90 (filter symbol) | confirmed | yes (see below) |
| 42 | rw | standby duration | hours: switching off (level 0) lasts Reg 42 × 60 min, then back to level 2 ("2-hour standby" of the manual). The remote control writes 2 when switching off | strong (firmware) | yes |
| 43, 44 | r | reference speed fan 1 / 2 ÷ 14 | learned during calibration (× 14 = rpm) | strong | yes |
| **45/46** | r | **operating hours** | hours (16 bit) | strong | yes (see below) |
| 47 | w | **service/test register** of the factory test | 2 = factory defaults + reset, 4 = factory defaults + calibration status 3 + reset, 128–157 test functions. **Never write** | strong | – (writes rejected) |
| 48–55 | r | pressure set points sensor 1/2 per calibration point | 47, 47, 33, 33 (≈ 50 / 35 Pa) | strong | yes |
| 58/59 | r | output fan 1 / 2 | 0–255 = 0–10 V | confirmed | yes |
| 60/61 | r | differential pressure sensor 1 / 2 | sensor units | confirmed | yes (converted) |
| 512–631 | rw | 20 timer programs × 6 registers, stored and run by the mainboard | per program: level, days (Monday = bit 0 … Sunday = bit 6), start hour, start minute, end hour, end minute; all 0 = empty | confirmed | planned: stored and run by the AVR |

### Notes for the replacement board

- **Radio address (Reg 5/6):** the remote control is paired with the address the original mainboard reports, and it
  differs from unit to unit. Test: with a different address the radio module reads it once at power-up and
  then stays silent; the remote control shows "00" (no communication, "remote control belongs to another unit").
  After a power cycle with the correct address it works again. **The replacement board must report exactly the
  original address.** It is only data: the Modbus slave address of the mainboard is always 1, so the address
  can be read without knowing it. The replacement board takes it over from the original mainboard automatically
  (see migration below); it can also be set manually.
- **Bypass safety as on the original:** T max 20–30 °C and T min 10–20 °C (the limits of the remote control menu,
  manual p. 18); writes outside are rejected. The bypass opens only if T1 < T3 − 2 K, T3 > T max and T1 > T min,
  and it closes during every calibration. Over Wi-Fi the limits can be overridden on purpose ("force"); the board
  then reports a warning.
- **Writes are only applied if the value changes.** Settings are stored in the AVR EEPROM (100 000 write cycles per
  cell).
- **Reg 12 and Reg 47 are never executed.** On the original they reset the controller or restore factory settings.
  The replacement board has its own factory reset (button SW1 held at power-up).
- **Unknown requests** (other addresses or function codes) are answered with a Modbus exception and reported to the
  XIAO, so the protocol can be completed later.

### Operating hours and service countdown (Reg 40/41, 45/46)

The original keeps both in its EEPROM. Counting hours means one write per hour, about 8 800 writes per year. On the
replacement board the counter is spread over a ring of 8 four-byte cells in the AVR EEPROM (wear levelling). Each
cell is written only every 8 hours, so the 100 000 write cycles last for about 91 years. Each cell carries a checksum;
at power-up the highest valid value wins, so an interrupted write costs at most one hour.

- Operating hours count while the board is powered. Up to 59 minutes are lost per power cycle. The factory reset
  (button SW1) does not clear them.
- The service countdown starts at 9 000 h when the fan reference speeds are learned: at the initial calibration and
  at the first calibration after a filter change has been reported. When it reaches 0 the service is due and Reg 23
  reports 0x90, so the remote control shows the filter symbol.
- The original (firmware analysis, 14.11.2026): after a successful initial calibration it loads the countdown from a
  RAM variable that is set to 9 000 at power-up, and at power-up it reloads it if it is 0. It decrements it every
  operating hour. **The remote control has no filter reset**: the user starts a calibration (Service + arrow left,
  Reg 7 = 0x01) after changing the filters, and that restarts the countdown. The replacement board treats this
  calibration request like a filter change as far as the countdown is concerned (initial calibration).
- Reg 45/46 is 16 bit; the board counts in 24 bit and reports the low 16 bits (wraps after about 7.5 years of
  operation, like a 16-bit counter on the original).

## Assigning a remote control (pairing)

Assumption from the original firmware and the manual, **not yet confirmed by a capture**:

- The radio address is stored in the EEPROM of the original mainboard. Its firmware has one way to set it: write
  Reg 92/93 (high / low byte), then Reg 47 = 153. A board without address reports 0xFAFA in Reg 5/6.
- Manual (09/2011) p. 25, display "000" (remote control not yet assigned to the board): interrupt the supply of the
  unit and press any button of the remote control within one minute.
- Test 15.11.2026: a radio module that is paired gets 0xFAFA instead of its address: it asks once, then stays silent
  until the next power-up, and the remote control shows "00". So the radio module keeps the address itself and
  compares; 0xFAFA is just a wrong address for it. Whether pairing writes Reg 92/93 and Reg 47 = 153 is not tested yet.
- The replacement board reports 0xFAFA while no address is set and accepts Reg 92/93 with Reg 47 = 153 (the only
  value of Reg 47 it executes). If the radio module assigns the remote control this way, it works on the new board
  without a migration. Not tested yet.

## Migration from the original mainboard

The XIAO reads the original mainboard as gateway (Reg 0–47 and the 20 timer programs, in blocks of 12 registers),
stores the data and imports it into the new mainboard later: radio address, base volume flow, unit variant, bypass
temperatures, operating hours, service countdown, fan reference speeds and the timer programs. See
[migration.md](migration.md). The controller of the new mainboard does not read the original itself.

## Detecting faults

Registers to evaluate together:

| State | Reg 7 | Reg 22 | Reg 25 | Reg 26 | Countdown 38/39 |
|---|---|---|---|---|---|
| normal operation | 1 | 2 | 3 | 0x02 | 0 |
| calibration pending (after power-up) | 0 | 2 | 3 | 0x02 | running |
| calibration running | 1 | 0 | 2 | 0x06 | running |
| **"Error 01"** (unit needs calibration) | 0 | 0 | 0 | **0x08** | running |
| switched off | 1 | 2 | 3 | 0x15 | 0 |

The replacement board additionally reports all faults in detail over Wi-Fi and with LED blink and buzzer codes.
