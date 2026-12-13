/*
 * Wi-Fi: station with the stored network. Without one (new module, or after the long button press) or without any API token
 * (not claimed yet) the ESP opens the setup access point "P300-xxxxxx" at 192.168.4.1: the first token is created
 * there, then the network is set. The access point has no password; it exists only until the setup is done.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

void net_start(void);
bool net_setup_mode(void);
bool net_set_wifi(const char *ssid, const char *password); /* stores and restarts the station */
const char *net_ssid(void);
const char *net_password(void); /* only for the backup file with secrets */
void net_reset(void);  /* forget the network */
bool net_time_valid(void);       /* NTP time received (time zone from the settings applied) */
bool net_connected(void);        /* station has an IP address */
const char *net_node_id(void);   /* "p300_xxxxxx" from the MAC, unique per module (MQTT topics, HA ids) */
const char *net_host(void);      /* "p300-xxxxxx": host name for DHCP, mDNS (<host>.local) and the certificate */
/* networks in range as JSON array [{"ssid","rssi","open"}], strongest first; only in setup mode. 0 on error. */
size_t net_scan_json(char *buf, size_t max);
