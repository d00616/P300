/*
 * Air paths of the unit for the overview graphic and the sensor page (10.12.2026): per place (1 outdoor, 2 supply,
 * 3 extract, 4 exhaust, numbered like T1-T4; places of the sensor ports: AVR setting sensor_map) the NTC, the
 * measuring point, the sensor board found there, and a 24 h mean of SHT45 - NTC as a help to choose the source.
 * Also the heat balance with NTC and with SHT45 (supply gain against exhaust loss), and the die temperatures.
 */
#pragma once

#include <stddef.h>

void air_start(void);                     /* sampling task (every 10 s) and the ESP temperature sensor */
size_t air_json(char *buf, size_t max);   /* JSON object, see web.c /api/sensors "air" */
