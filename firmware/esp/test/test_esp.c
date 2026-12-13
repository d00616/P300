/* Host tests: HA discovery and state JSON, MQTT commands, update manifest. Writes every generated JSON
 * document as one line into argv[1]; the Makefile parses them with Python. */
#include <stdio.h>
#include <string.h>

#include "device.h"
#include "ha.h"
#include "json_util.h"
#include "notify_fmt.h"
#include "p300_regs.h"
#include "protocol.h"
#include "update_manifest.h"

static int failures;
#define CHECK(c)                                                                                                    \
    do {                                                                                                            \
        if (!(c)) {                                                                                                 \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                                                     \
            failures++;                                                                                             \
        }                                                                                                           \
    } while (0)

static void test_ha(FILE *json)
{
    ha_device d = {"homeassistant", "p300_a1b2c3", "P300 \"Keller\"", "v3.0.0", "P300 gateway", false};
    char topic[160], payload[1600];
    int empty_gw = 0, empty_avr = 0;
    for (int avr = 0; avr < 2; avr++) {
        d.avr = avr;
        for (int i = 0; i < ha_entity_count(); i++) {
            CHECK(ha_discovery(&d, i, topic, sizeof topic, payload, sizeof payload));
            CHECK(strstr(topic, "homeassistant/") == topic && strstr(topic, "/p300_a1b2c3/") && strstr(topic, "/config"));
            if (!payload[0]) { /* removed: not in this mode or gone */
                (*(avr ? &empty_avr : &empty_gw))++;
                continue;
            }
            CHECK(strstr(payload, "\"availability_topic\":\"p300_a1b2c3/availability\""));
            CHECK(strstr(payload, "P300 \\\"Keller\\\"")); /* escaped device name */
            CHECK(!strstr(payload, "%s"));
            if (avr)
                fprintf(json, "%s\n", payload);
        }
    }
    CHECK(empty_avr == 5 && empty_gw > empty_avr); /* the gone entities; gateway also without the AVR ones */
    CHECK(!ha_discovery(&d, ha_entity_count(), topic, sizeof topic, payload, sizeof payload));
    CHECK(!ha_discovery(&d, 0, topic, sizeof topic, payload, 50)); /* too small: refused, not truncated */

    device_status s;
    memset(&s, 0, sizeof s);
    s.online = true;
    s.level = 1;
    s.program = -1;
    s.t_c10[0] = -5;
    s.t_c10[1] = 215;
    s.t_c10[2] = -123;
    s.t_c10[3] = DEV_T_UNKNOWN;
    s.state = P300_ST_SUMMER;
    s.summer = true;
    s.hours = 59616;
    char st[1400];
    ha_extra x = {1, "Unit filter \"A\""};
    CHECK(ha_state_json(&s, &x, st, sizeof st) > 0);
    CHECK(strstr(st, "\"maintenance_due\":1") && strstr(st, "Unit filter \\\"A\\\""));
    CHECK(strstr(st, "\"t1\":-0.5") && strstr(st, "\"t2\":21.5") && strstr(st, "\"t3\":-12.3") && strstr(st, "\"t4\":null"));
    CHECK(strstr(st, "\"state_text\":\"summer mode\"") && strstr(st, "\"level\":1"));
    fprintf(json, "%s\n", st);
    CHECK(strstr(st, "\"co2\":null") && strstr(st, "\"co2_baseline\":null"));
    s.co2_valid = true;
    s.co2_ppm = 1234;
    s.co2_raw = 1189;
    s.co2_offset = 45;
    s.co2_days = 14;
    s.co2_source_dlh = 312;
    s.ctrl_funcs = 0x1F;
    s.ctrl_disabled = CTRL_F_BASELINE;
    s.have_demand = s.demand_mode = s.demand_on = true;
    s.demand = (msg_demand){DEMAND_F_ACTIVE | DEMAND_F_CO2_HOLD, 2, 98, 182, 140, 55, 0xFF, 0xFF, 0xFF, 100, 4512};
    s.co2_target = 900;
    s.ext_co2 = 900;
    s.ext_flow = 0xFFFF;
    s.bypass_goal = 1;
    s.auto_flow = 120;
    s.co2_baseline = 380;
    s.hours = 4294967295u; /* longest values */
    s.service_left_h = 65535;
    s.co2_offset = -400;
    size_t len = ha_state_json(&s, &x, st, sizeof st);
    CHECK(len > 0 && len < sizeof st - 150); /* reserve in the 1400 byte buffers of web.c and mqtt.c */
    CHECK(strstr(st, "\"co2\":1234") && strstr(st, "\"co2_offset\":-400") && strstr(st, "\"co2_baseline\":380"));
    CHECK(strstr(st, "\"co2_source\":31.2") && strstr(st, "\"demand_level\":2") && strstr(st, "\"demand_flow\":140") &&
          strstr(st, "\"demand_co2\":55") && strstr(st, "\"demand_rh\":null") && strstr(st, "\"demand_hold\":true") &&
          strstr(st, "\"co2_target\":900") && strstr(st, "\"co2_target_set\":true") && strstr(st, "\"ha_control\":false") &&
          strstr(st, "\"ha_flow\":null") && strstr(st, "\"bypass_goal\":\"warm\""));
    printf("state JSON: %zu of %zu bytes\n", len, sizeof st);
    fprintf(json, "%s\n", st);
    s.level = 0xFF;
    ha_state_json(&s, NULL, st, sizeof st);
    CHECK(strstr(st, "\"level\":null"));
    fprintf(json, "%s\n", st);

    ha_action a;
    CHECK(ha_command("level", "1F", 2, &a) && a.kind == HA_ACT_LEVEL && a.value == 1);
    CHECK(ha_command("level", "Off", 3, &a) && a.value == 0);
    CHECK(!ha_command("level", "4", 1, &a));
    CHECK(ha_command("fan", "ON", 2, &a) && a.value == 3);
    CHECK(ha_command("fan_speed", "4", 1, &a) && a.value == 4);
    CHECK(ha_command("fan_speed", "2.0", 3, &a) && a.value == 2);
    CHECK(!ha_command("fan_speed", "5", 1, &a));
    CHECK(ha_command("summer", "ON", 2, &a) && a.kind == HA_ACT_REG && a.reg == P300_REG_COMMAND &&
          a.value == P300_CMD_SUMMER_ON);
    CHECK(ha_command("bypass_tmax", "26", 2, &a) && a.reg == P300_REG_BYPASS_TMAX && a.value == 26);
    CHECK(!ha_command("bypass_tmax", "31", 2, &a));
    CHECK(!ha_command("bypass_tmin", "9", 1, &a));
    CHECK(ha_command("calibrate", "PRESS", 5, &a) && a.value == P300_CMD_CALIBRATE);
    CHECK(ha_command("install_update", "install", 7, &a) && a.kind == HA_ACT_INSTALL_UPDATE);
    CHECK(ha_command("co2_calibrate", "PRESS", 5, &a) && a.kind == HA_ACT_CO2_FRC);
    CHECK(!ha_command("night_mode", "OFF", 3, &a)); /* gone with the demand mode */
    CHECK(ha_command("demand", "ON", 2, &a) && a.kind == HA_ACT_UNIT && !strcmp(a.ukey, "demand") && a.num == 1);
    CHECK(ha_command("bypass_goal", "warm", 4, &a) && a.kind == HA_ACT_UNIT && a.num == 1);
    CHECK(!ha_command("bypass_goal", "hot", 3, &a));
    CHECK(ha_command("co2_target", "850", 3, &a) && a.kind == HA_ACT_CO2_TARGET && a.num == 850);
    CHECK(ha_command("co2_target", "0", 1, &a) && a.num == 0);
    CHECK(!ha_command("co2_target", "300", 3, &a));
    CHECK(ha_command("co2_target_profile", "PRESS", 5, &a) && a.num == 0xFFFF);
    CHECK(ha_command("ha_flow", "150", 3, &a) && a.kind == HA_ACT_FLOW && a.num == 150);
    CHECK(ha_command("ha_control", "ON", 2, &a) && a.num == -1);
    CHECK(ha_command("ha_control", "OFF", 3, &a) && a.num == 0xFFFF);
    CHECK(!ha_command("variant", "2", 1, &a)); /* no way to Reg 12 */
}

static void test_manifest(void)
{
    const char *t = "p300-update 1\n"
                    "version v3.0.1\n"
                    "file gateway p300-esp-gateway.bin 838000 "
                    "00112233445566778899aabbccddeeff00112233445566778899aabbccddeeff\n"
                    "file avr p300-esp-avr.bin 811000 "
                    "ffeeddccbbaa99887766554433221100ffeeddccbbaa99887766554433221100\r\n"
                    "future key ignored\n";
    update_manifest m;
    CHECK(manifest_parse(t, strlen(t), &m));
    CHECK(!strcmp(m.version, "v3.0.1") && m.n_files == 2);
    const manifest_file *f = manifest_find(&m, "avr");
    CHECK(f && f->size == 811000 && f->sha256[0] == 0xFF && f->sha256[31] == 0x00 && !strcmp(f->file, "p300-esp-avr.bin"));
    CHECK(!manifest_find(&m, "zigbee"));
    const char *bad1 = "p300-update 2\nversion v3\nfile a b 1 00\n";
    CHECK(!manifest_parse(bad1, strlen(bad1), &m));
    const char *bad2 = "p300-update 1\nversion v3.0.1\nfile gateway ../x.bin 10 "
                       "00112233445566778899aabbccddeeff00112233445566778899aabbccddeeff\n";
    CHECK(!manifest_parse(bad2, strlen(bad2), &m));

    CHECK(version_cmp("v3.0.1", "v3.0.0") > 0);
    CHECK(version_cmp("v3.0.1", "v3.0.1-4-gabcdef1-dirty") < 0); /* local build after the tag is newer */
    CHECK(version_cmp("v3.1.0", "v3.0.9-12-g1234567") > 0);
    CHECK(version_cmp("v3.0.1", "v3.0.1") == 0);
    CHECK(version_cmp("v3.0.1", "abc1234") == 0); /* not comparable */

}

static void test_util(void)
{
    char o[32];
    json_esc(o, sizeof o, "a\"b\\c\n");
    CHECK(!strcmp(o, "a\\\"b\\\\c\\u000a"));
    uint8_t h[4];
    CHECK(hex_parse("0aFf", h, sizeof h) == 2 && h[0] == 0x0A && h[1] == 0xFF);
    CHECK(hex_parse("0g", h, sizeof h) == -1 && hex_parse("abc", h, sizeof h) == -1);
    hex_str(o, h, 2);
    CHECK(!strcmp(o, "0aff"));
}

static void test_heat_recovery(void)
{
    device_status s;
    memset(&s, 0, sizeof s);
    s.online = true;
    s.level = 2;
    s.rpm_exhaust = s.rpm_supply = 1500;
    s.t_c10[0] = 0;   /* T1 outdoor 0.0 */
    s.t_c10[1] = 160; /* T2 supply 16.0 */
    s.t_c10[2] = 200; /* T3 extract 20.0 */
    s.t_c10[3] = 40;  /* T4 exhaust 4.0 */
    int a = -1, b = -1;
    CHECK(device_heat_recovery(&s, &a, &b) && a == 80 && b == 80);
    s.t_c10[3] = DEV_T_UNKNOWN; /* T4 missing */
    CHECK(!device_heat_recovery(&s, &a, &b));
    s.t_c10[3] = 40;
    s.t_c10[2] = 70; /* T3 - T1 below 8 K */
    CHECK(!device_heat_recovery(&s, &a, &b));
    s.t_c10[2] = 200;
    s.rpm_supply = 0; /* fans stand */
    CHECK(!device_heat_recovery(&s, &a, &b));
}

static void test_notify(void)
{
    char o[400];
    CHECK(url_encode(o, sizeof o, "a b&c=ä/") && !strcmp(o, "a%20b%26c%3D%C3%A4%2F"));
    CHECK(!url_encode(o, 4, "abcd"));
    const uint8_t plain[] = "\0user\0secret"; /* AUTH PLAIN: NUL user NUL password */
    CHECK(base64_encode(o, sizeof o, plain, 12) && !strcmp(o, "AHVzZXIAc2VjcmV0"));
    CHECK(base64_encode(o, sizeof o, (const uint8_t *)"ab", 2) && !strcmp(o, "YWI="));
    CHECK(issue_link(o, sizeof o, "d00616/P300", "Update v3.0.1 rolled back", "Firmware: v3.0.1\nReason: x") &&
          !strcmp(o, "https://github.com/d00616/P300/issues/new?title=Update%20v3.0.1%20rolled%20back&body="
                     "Firmware%3A%20v3.0.1%0AReason%3A%20x"));
    CHECK(mail_message(o, sizeof o, "p300@example.org", "me@example.org", "Test", NULL, "line 1\n.dot\nend") &&
          strstr(o, "Subject: Test\r\n") && strstr(o, "\r\n\r\nline 1\r\n..dot\r\nend\r\n") && !strstr(o, "Date:"));
    CHECK(!mail_message(o, 40, "a", "b", "c", NULL, "d"));
    /* German subject: RFC 2047 encoded word ("Wartung fällig") */
    CHECK(mail_message(o, sizeof o, "a", "b", "Wartung f\xc3\xa4llig", NULL, "d") &&
          strstr(o, "Subject: =?UTF-8?B?V2FydHVuZyBmw6RsbGln?=\r\n"));
}

int main(int argc, char **argv)
{
    FILE *json = fopen(argc > 1 ? argv[1] : "/dev/null", "w");
    if (!json)
        return 2;
    test_ha(json);
    test_manifest();
    test_util();
    test_notify();
    test_heat_recovery();
    fclose(json);
    printf(failures ? "%d FAILURES\n" : "all esp host tests passed\n", failures);
    return failures ? 1 : 0;
}
