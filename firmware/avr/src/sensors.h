#ifndef SENSORS_H
#define SENSORS_H

#include <stdbool.h>
#include <stdint.h>

#include "protocol.h"

void sensors_init(void);
/* Non-blocking scheduler for SDP810, TCA9548A ports and RTC. Pushes MSG_NODE / MSG_NODE_PRESENCE itself. */
void sensors_task(uint32_t now_ms);

/* SDP810: averaged differential pressure in mPa since the last call of sdp_take_average(); valid flag. */
bool sdp_present(uint8_t i); /* 0 = exhaust (TCA channel 7), 1 = supply (channel 6) */
/* Latest 1 s average in mPa, PROTO_INVALID_I32 if not available */
int32_t sdp_mpa(uint8_t i);

uint8_t sensors_hw_flags(void); /* HW_SDP_*, HW_TCA, HW_RTC (HW_J7_PRESENT is added by the caller) */
void nodes_rescan(void);
void nodes_send_presence(void);
uint8_t sps30_clean(uint8_t port); /* proto_result */
uint8_t node_kinds(uint8_t port);  /* KIND bits as msg_node_presence */
/* last SHT45 reading of a port (not older than 10 s), or of the first port at a place (SMAP_LOC_*, CFG_SENSOR_MAP) */
bool sht45_at_port(uint8_t port, int16_t *t_c100, uint16_t *rh_c100);
bool sht45_at_place(uint8_t place, int16_t *t_c100, uint16_t *rh_c100);
/* VOC / NOx index of the SGP41 at a place (SMAP_LOC_*), false if none or not yet (NOx may be 0 while conditioning) */
bool sgp41_at_place(uint8_t place, uint16_t *voc, uint16_t *nox);
/* learned VOC baselines (msg_gas_state): MSG_GAS_STATE once a minute; CMD_GAS_STATE takes them back after a restart */
uint8_t sgp41_restore(const msg_gas_state *s, uint32_t now); /* proto_result */

/* SCD41 per port */
bool scd41_ready(uint8_t port);              /* present and measuring periodically */
const uint8_t *scd41_serial(uint8_t port);   /* 6 bytes big endian, NULL if not read */
bool scd41_asc_off(uint8_t port);
bool scd41_frc(uint8_t port, uint16_t ref_ppm); /* starts stop + forced recalibration -> co2_frc_done() */

/* RTC (DS3231MZ on TCA9548A channel 2, address 0x68). Local time in seconds since 1970. */
bool rtc_present(void);
bool rtc_time_valid(void);
uint32_t rtc_now(void);           /* extrapolated with millis() between RTC reads; 0 if invalid */
uint8_t rtc_set(uint32_t local_time); /* proto_result */

#endif
