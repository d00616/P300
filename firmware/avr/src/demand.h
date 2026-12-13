/*
 * Demand mode (CFG_DEMAND, user 10.12.2026): level 1 night, 2 normal, 3 airing each run a profile (CFG_PROF): the
 * flow moves without steps between the minimum and maximum of the profile so that the targets hold: CO2 of the
 * control sensor, humidity, VOC and NOx index of the extract air (place 3). One PI controller per target, each gives a
 * demand of 0-100 % of the range; the nearer the value to its target, the lower the demand.
 * Priorities (user 10.12.2026): 1 protection of the unit (frost, 1F, faults, flow min / max) is outside; 2 CO2 always;
 * 3 VOC / NOx; 4 humidity on the side air exchange helps. The highest demand of 2-4 wins. 5 humidity on the side air
 * exchange makes worse holds 3 and 4 down, never CO2. Which side is which follows the dew points of T1 and T3
 * (SHT45 at both): outdoor drier -> too humid raises, too dry holds down (heating season); outdoor wetter -> too dry
 * raises, too humid holds down (humid summer); about equal -> humidity left out. Without an SHT45 at T1 outdoor
 * counts as drier. A profile without any active
 * target runs the flow of its level within min / max. VOC / NOx: Sensirion gas index of the SGP41 at T3; an SGP41
 * at T1 with a raised index (outdoor event) blocks them.
 * CO2 target 1 = outdoor level (CFG_CO2_OUTDOOR): proportional only (full flow 250 ppm above it), the integral
 * would wind up at a target the air never reaches.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* wanted exhaust flow for level 1-3 (fixed flows lf[0..2] of levels 1-3), called every control step */
uint16_t demand_flow(uint32_t now, uint8_t level, const uint16_t lf[3], bool fans_running);
void demand_idle(void);                       /* no profile runs (fixed mode, 1F, off, calibration): reset */
uint8_t demand_set_co2(uint16_t ppm);         /* CMD_DEMAND_CO2: runtime CO2 target, 0 = off, 0xFFFF = profile */
void demand_link_lost(void);                  /* runtime target back to the profile */
void demand_report(void);                     /* MSG_DEMAND */
/* cfg() for reading out: a profile flow min / max stored as 0 reads as its default (from the level flows), so the
 * user sees the numbers in use; writing 0 brings the default back */
int32_t demand_cfg(uint8_t id);
void demand_pa_limited(bool on);
bool demand_restarted(void);   /* once after a restart of the control (new level, settings, CO2 target) */
uint8_t demand_ramp_up(void);   /* m3/h per minute of the control curve (CFG_DEMAND_CURVE) */
uint8_t demand_ramp_down(void); /* control.c: the flow is held below CFG_DEMAND_PA_MAX (reported in MSG_DEMAND) */
