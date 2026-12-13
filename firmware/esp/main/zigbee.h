/*
 * Zigbee end device (ESP32-C6, IEEE 802.15.4 radio next to Wi-Fi), optional: built with CONFIG_P300_ZIGBEE, started
 * only if the setting "zigbee" is on. What is published is chosen with the setting zigbee_items (ZB_ITEM_*,
 * settings.h). End device only, never a router. Endpoints:
 *   1  Fan Control: fan mode off / low / medium / high = off / level 1 / 2 / 3     (ZB_ITEM_FAN)
 *   2  On/Off "1F": on = level 1F (fan mode reads low), off = the level before      (ZB_ITEM_1F)
 *   3-6 T1 outdoor, T2 supply, T3 extract, T4 exhaust: Temperature Measurement      (ZB_ITEM_TEMPS)
 *      from the source chosen per point (setting zigbee_tsrc: SHT45 at the place, else NTC; NTC; measuring point),
 *      plus the sensors of the board at that place (AVR setting sensor_map):
 *        Relative Humidity of the SHT45                                              (ZB_ITEM_AIR)
 *        Carbon Dioxide of the SCD41; the control sensor sends its corrected value  (ZB_ITEM_CO2)
 *        PM2.5 of the SPS30 (ug/m3)                                                  (ZB_ITEM_PM)
 *      The places are read once at start (up to 30 s wait for the AVR): a board added or moved later needs a
 *      restart of the module and "Reconfigure" in ZHA.
 *   7  On/Off summer mode                                                           (ZB_ITEM_SUMMER)
 *   8  On/Off calibration: switching on starts one, reads on while it runs          (ZB_ITEM_CALIBRATE)
 *   9/10  Flow Measurement extract / supply air flow (0.1 m3/h)                    (ZB_ITEM_FLOWS)
 *   11/12 Analog Input fan speed extract / supply (rpm, engineering unit 104)      (ZB_ITEM_RPM)
 *   13/14 Analog Input heat recovery supply / extract side (%, unit 98)           (ZB_ITEM_HEAT_RECOVERY)
 *   15 Analog Input error code as on the remote control: 0 none, 1-8 = Error 01-08 (ZB_ITEM_FAULTS)
 *   16 Analog Input calibration state: 0 none, 1 running, 2 ok, 3 failed            (ZB_ITEM_CALIBRATE)
 *   17 On/Off bypass goal: off = cool, on = warm                                    (ZB_ITEM_BYPASS)
 *   18/19 Analog Output bypass T max / T min (degC, unit 62)                        (ZB_ITEM_BYPASS)
 *   20-24 unused (sensor ports until 10.12.2026)
 *   25 On/Off dew point check of the bypass                                         (ZB_ITEM_BYPASS)
 *   26 On/Off demand mode (level 1-3 = night / normal / airing profile)             (ZB_ITEM_DEMAND)
 *   27 Analog Output CO2 target (ppm, unit 96; 0 = off; sets the runtime target)    (ZB_ITEM_DEMAND)
 *   28 On/Off "Home Assistant control": on = hold the flow running now, off = the unit controls itself.
 *   29 Analog Output flow of the Home Assistant control (m3/h, unit 135, 0-400): sets the flow and switches 28 on.
 *      Ends by itself 2 min after the network is lost. The protection functions of the AVR (frost, 1F, faults)
 *      stay. The fan mode reads the nearest level 1-3. (28 was a dimmer until 12.12.2026: the level transitions
 *      crashed the stack.)                                                       (ZB_ITEM_HACTRL)
 *   30-33 / 34-37 Analog Input VOC / NOx index (Sensirion gas index, no unit) of the SGP41 at T1-T4, only where a
 *      board with an SGP41 sits (like humidity / CO2 / PM2.5, fixed at start)                  (ZB_ITEM_GAS)
 *   38 On/Off switch: kindling aid, extract fan off and supply at least level 2 for the minutes of the setting
 *      (AVR CFG_KINDLE_MIN), ends by itself                                               (ZB_ITEM_FIREPLACE)
 *   17-19, 25-29 and 30-38 need the AVR (not in gateway mode).
 * Not implemented yet: filter.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "settings.h"

#define ZB_ITEM_IMPLEMENTED (ZB_ITEM_FAN | ZB_ITEM_1F | ZB_ITEM_TEMPS | ZB_ITEM_SUMMER | ZB_ITEM_CALIBRATE | ZB_ITEM_FAULTS | ZB_ITEM_FLOWS | ZB_ITEM_RPM | ZB_ITEM_HEAT_RECOVERY | ZB_ITEM_AIR | ZB_ITEM_CO2 | ZB_ITEM_PM | ZB_ITEM_BYPASS | ZB_ITEM_DEMAND | ZB_ITEM_HACTRL | ZB_ITEM_GAS)

void zigbee_start(void);                       /* no-op without CONFIG_P300_ZIGBEE or with the setting off */
bool zigbee_link(int *lqi, int *rssi);         /* link to the parent (LQI 0-255, dBm); false if not joined */
size_t zigbee_json(char *buf, size_t max);     /* built, enabled, joined, channel, implemented, items, debug, uptime, log [{t, ep, value, done}] newest first */
bool zigbee_leave(void);                       /* forget the network and search again (pairing mode) */
/* send a ZDO Device_annce: the coordinator (zigpy/ZHA) then interviews the device again and learns changed endpoints.
 * Also sent by itself 30 s after every join. false if not in a network. */
bool zigbee_announce(void);
/* debug mode: commands from the coordinator are listed (zigbee_json "log") but not executed; the real values are
 * reported as always. on: starts or renews a lease of 15 s (the open dialog of the web UI renews it), off: ends it.
 * false if Zigbee is not running. */
bool zigbee_debug(bool on);
