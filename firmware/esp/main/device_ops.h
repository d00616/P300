/* Internal: the two implementations of device.h, chosen at start (device.c). */
#pragma once

#include "device.h"

typedef struct {
    const char *mode;
    void (*start)(void);
    bool (*get_status)(device_status *s);
    bool (*set_level)(uint8_t user_level);
    int16_t (*read_reg)(uint16_t byte_addr);
    bool (*write_regs)(uint16_t byte_addr, const uint8_t *vals, uint8_t n);
    size_t (*backup_json)(char *buf, size_t max);
    uint16_t (*settings_crc)(bool *valid);
    bool (*busy)(void);
    int (*cal_result)(void);
    bool (*weekly_calibration)(int *wday, int *hour);
    const char *(*restore)(const struct cJSON *root, unsigned flags); /* RESTORE_* */
    size_t (*avr_fw_json)(char *buf, size_t max);
    uint32_t (*faults)(void);
    size_t (*setup_json)(char *buf, size_t max);
    const char *(*setup_apply)(const struct cJSON *o);
    /* CMD_CO2_FRC (a = reference ppm, b = port + 1 or 0 = control sensor) / CMD_CO2_ABORT / CMD_CO2_RESET / CMD_CTRL_DISABLE (a = mask) /
     * CMD_REQUEST_FLOW (a = flow, b = minutes) / CMD_SET_CONFIG: bit a of CFG_CTRL_FUNCS = b */
    bool (*co2_cmd)(uint8_t cmd, uint16_t a, uint16_t b);
    size_t (*sensors_json)(char *buf, size_t max);
    const char *(*fan_test)(bool enable, uint8_t exhaust_pct, uint8_t supply_pct);
    const char *(*bypass_mode)(uint8_t mode);                              /* bypass_mode (protocol.h) */
    const char *(*beep)(uint8_t count, uint16_t on_ms, uint16_t off_ms);
    /* sensor nodes, AVR mode only (NULL in gateway mode): see device_node_kinds / device_node_read */
    int (*node_kinds)(uint8_t port);
    bool (*node_read)(uint8_t port, uint8_t kind, void *out, size_t len);
    int (*co2_port)(void);
    bool (*sensor_map)(int32_t *map, int32_t *view);
    /* installer page, AVR mode only (NULL in gateway mode): see device_params_json / device_param_set */
    size_t (*params_json)(char *buf, size_t max);
    const char *(*param_set)(uint8_t id, int32_t value, bool force);
} device_ops;

/* builder for device_sensors_json (device_common.c) */
typedef struct {
    char *b;
    size_t max, o;
    bool first, overflow;
} sens_buf;
void sens_begin(sens_buf *s, char *buf, size_t max); /* writes "items":[ */
void sens_add_heat_recovery(sens_buf *s);             /* "Wärmerückgewinnung" from device_status (device.h) */
void sens_add(sens_buf *s, const char *name, const char *state, const char *info, const char *value_fmt, ...)
    __attribute__((format(printf, 5, 6)));
size_t sens_end(sens_buf *s); /* writes ], returns the length or 0 on overflow */

extern const device_ops GATEWAY_OPS, AVR_OPS;
void gateway_test_start(void);       /* device_gateway.c */
bool avr_gateway_test_enter(void);   /* device_avr.c */
void avr_keep_for_update(void);      /* device_avr.c: VOC baselines into the NVS before the update firmware runs */
extern bool gw_test_ack;             /* device_gateway.c: result of avr_gateway_test_enter */
