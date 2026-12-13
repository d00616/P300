#ifndef NTC_H
#define NTC_H

#include <stdint.h>

/* NTC conversion (pure function, host-tested): ratio = U_pin / VDD (0..65535) -> 0.01 degC.
 * Returns PROTO_INVALID_I16 for an open (ratio > ~0.985) or shorted (ratio < ~0.02) sensor. */
int16_t ntc_ratio_to_c100(uint16_t ratio);

#endif
