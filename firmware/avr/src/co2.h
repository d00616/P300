#ifndef CO2_H
#define CO2_H

#include <stdbool.h>
#include <stdint.h>

/* CO2 baseline correction, demand level and maintenance calibration (FRC) of the SCD41, see co2.c */
void co2_init(void);
void co2_task(uint32_t now_ms);

/* from sensors.c */
void co2_reading(uint8_t port, uint16_t raw_ppm, uint32_t now_ms);
void co2_frc_done(uint8_t port, uint16_t word); /* answer of perform_forced_recalibration, 0xFFFF = failed */

/* for control.c */
uint16_t co2_ppm(uint32_t now_ms);                   /* corrected extract value, 0 = no fresh reading */
bool co2_frc_active(void);                           /* maintenance calibration: fans at the chosen level, no automatic */
bool co2_corrected(void);                            /* baseline offset applied */

/* commands, proto_result */
uint8_t co2_cmd_frc(uint8_t port, uint16_t ref_ppm);
uint8_t co2_cmd_abort(void);
uint8_t co2_cmd_reset(void);

#endif
