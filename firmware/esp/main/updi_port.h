/* UPDI over a UART of the ESP (XIAO D2 = TX through 1 kOhm, D3 = RX, both on the UPDI pin of the AVR). */
#pragma once

#include "updi.h"

/* Configures the UART (115200 8E2) and fills port. Call updi_port_close() afterwards. */
bool updi_port_open(updi_port *port);
void updi_port_close(void);
