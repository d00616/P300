/*
 * CO2 calibration history on the XIAO (notes repository, sensoren.md "CO2-Kalibrierung" item 6). The AVR computes
 * baseline and offset and keeps only the last 14 days; the XIAO keeps the long history in the storage partition:
 *
 *   /store/co2.bin, fixed size, three rings of fixed-size records, each with sequence number and CRC
 *     days    CO2LOG_DAYS   one record per MSG_CO2_DAY (minimum, decay estimate, baseline, offset, serial)
 *     weeks   CO2LOG_WEEKS  aggregate of the days of a week (Monday start), updated in place every day
 *     events  CO2LOG_EVENTS MSG_CO2_EVENT (FRC with correction, sensor changed, reset, offset changed)
 *   A power failure while writing costs at most the record being written. Not part of the backup file (size);
 *   the daily values also go to Home Assistant as sensors (long-term statistics there).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "protocol.h"

#define CO2LOG_DAYS 400
#define CO2LOG_WEEKS 520
#define CO2LOG_EVENTS 256

void co2log_init(void);                         /* after store_init() */
void co2log_day(const msg_co2_day *d);
void co2log_event(const msg_co2_event *e);
/* JSON document in pieces: out(chunk) is called repeatedly; returns false if out failed */
bool co2log_json(bool (*out)(void *ctx, const char *s, size_t n), void *ctx);
