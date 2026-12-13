#ifndef CONTROL_H
#define CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "protocol.h"

void control_init(void);
uint16_t level_flow(uint8_t lv); /* exhaust flow of level 1-3 (m3/h) */
void control_task(uint32_t now_ms); /* call often; works in 250 ms steps internally */

/* XIAO interface */
void control_link_seen(uint32_t now_ms);
uint8_t control_request_level(uint8_t level, uint16_t duration_min);
void control_clear_request(void);
uint8_t control_set_bypass_mode(uint8_t mode);
uint8_t control_set_output(uint8_t output, bool on);
uint8_t control_set_io(uint8_t mode);
uint8_t control_start_calibration(uint8_t kind);
uint8_t control_abort_calibration(void);
void control_clear_faults(void);
void control_filter_changed(void);
uint8_t control_fan_manual(bool enable, uint8_t out_exhaust, uint8_t out_supply);

/* Reporting */
void control_fill_status(msg_status *s);
void control_fill_fans(msg_fans *f);
void control_fill_temps(msg_temps *t);
void control_fill_pressure(msg_pressure *p);
void control_fill_analog(msg_analog *a);
uint32_t control_faults(void);
uint8_t control_state(void);
uint8_t control_vent_class(void);   /* exhaust flow / 2 while the fans run normally, else 0 (CO2 baseline windows) */
uint16_t control_flow_exhaust(void); /* exhaust flow while the fans run normally, else 0 (CO2 demand estimate) */
uint8_t control_funcs(void);        /* CTRL_F_* enabled: CFG_CTRL_FUNCS without the runtime mask of the XIAO */
uint8_t control_set_flow(uint16_t flow, uint16_t duration_min); /* CMD_SET_FLOW */
uint8_t control_kindle(bool on);                                 /* CMD_KINDLE */
uint8_t control_ctrl_disable(uint8_t mask);                   /* CMD_CTRL_DISABLE */
uint8_t control_request_flow(uint16_t flow, uint16_t duration_min); /* CMD_REQUEST_FLOW */
bool control_j7_present(void);
uint16_t control_j8_co2_ppm(void);         /* J8 pin 2 as CO2 sensor (CFG_J8_AQ_MODE), 0 = not used / none */
bool control_j8_rh_c100(uint16_t *rh_c100); /* J8 pin 4 as humidity sensor (CFG_J8_RH_MODE), 0.01 % */

/* Faults (also used by other modules) */
void fault_set(uint8_t code, bool active);

/* Remote control behaviour (J9 slave, CMD_P300_WRITE): see lib/p300_remote.h */
#include "p300_remote.h"
p300_remote *control_remote(void);
uint8_t control_remote_set_level(uint8_t lv);   /* Reg 0 */
void control_remote_command(uint8_t cmd);       /* Reg 7 */
void control_remote_programs(uint8_t offset, const uint8_t *vals, uint8_t n); /* Reg 512 ff., stored */
int16_t control_temp_c100(uint8_t i);           /* T1-T4, PROTO_INVALID_I16 if missing */

#endif
