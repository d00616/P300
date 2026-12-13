/*
 * P300-ESP32 mainboard, U7 (AVR128DA48): pin map and board helpers.
 *
 * Source of the pin map: hardware/mainboard.py (AVR dict, U7 at 39/54) and the table
 * "U7 neben dem XIAO, Pinbelegung nach Lage der Quellen" in docs/mainboard-konzept.md.
 * If the board changes, change it here and nowhere else.
 */
#ifndef BOARD_H
#define BOARD_H

#include <avr/io.h>
#include <stdbool.h>
#include <stdint.h>

/* --- Driver outputs: ULN2003A (U8) inputs, active high, internal pull-downs keep relays off during reset --- */
#define DRV_PORT      PORTC
#define DRV_K4_bm     PIN7_bm /* PC7 -> U8 I1 -> K4: heater enable (J3 pin 1/4) */
#define DRV_K1_bm     PIN6_bm /* PC6 -> U8 I2 -> K1: alarm relay (J3 pin 3/6 = COM/NO), also J15 pin 5.
                                 * Like the original (manual p. 20): energised on an error only. */
#define DRV_K2_bm     PIN5_bm /* PC5 -> U8 I3 -> K2: bypass motor power */
#define DRV_K3_bm     PIN4_bm /* PC4 -> U8 I4 -> K3: bypass direction, off = winter/closed (NC), on = summer/open */
#define DRV_EXT1_bm   PIN2_bm /* PC2 -> U8 I5 -> J15 pin 6 */
#define DRV_EXT2_bm   PIN1_bm /* PC1 -> U8 I6 -> J15 pin 7 */
#define DRV_BZ_bm     PIN0_bm /* PC0 -> U8 I7 -> BZ1 (active 12 V buzzer, low side switched) */
#define DRV_ALL_bm    (DRV_K4_bm | DRV_K1_bm | DRV_K2_bm | DRV_K3_bm | DRV_EXT1_bm | DRV_EXT2_bm | DRV_BZ_bm)

/* --- LEDs, active high (anode via 1k) --- */
#define LED_RUN_PORT   PORTA
#define LED_RUN_bm     PIN7_bm /* PA7 -> D91 "Run" (green, R91 100 Ohm, dimmed by TCD0 PWM) */
#define LED_FAULT_PORT PORTB
#define LED_FAULT_bm   PIN0_bm /* PB0 -> D92 "Fault" */

/* --- Attention line to the XIAO (D0), active high while a fault is active --- */
#define IRQ_PORT      PORTA
#define IRQ_bm        PIN6_bm /* PA6 */

/* --- TCA9548A reset, active low, 10k pull-up R52 --- */
#define TCA_RST_PORT  PORTD
#define TCA_RST_bm    PIN7_bm /* PD7 */

/* --- J9 (original COM / remote control): USART2 on the default pins, TX PF0 -> 1k -> J9 pin 3,
 *     RX PF1 <- 1k <- J9 pin 5 (10k pull-up R82). Original bus: Modbus RTU 4800 8N1 (docs/protokoll.md). --- */
#define J9_TX_bm      PIN0_bm /* PF0 */
#define J9_RX_bm      PIN1_bm /* PF1 */

/* SW1 push button on PB5 (pin 9) against GND (internal pull-up): short press = restart, held at power-up = factory reset */
#define BTN_bm        PIN5_bm

/* --- J15 pin 1: free I/O, PD0 via R93 1k (digital or ADC AIN0) --- */
#define IO_PORT       PORTD
#define IO_bm         PIN0_bm
#define IO_PINCTRL    PORTD.PIN0CTRL

/* --- Fans: PWM 5.86 kHz -> inverting N-MOSFET with 4.7k to +12 V -> the fan's control input (TCA0 split mode on PORTF,
 *     pins inverted in the port: see fan.c) --- */
/* PF5 = WO5 = HCMP2 -> exhaust fan (M1, J4 pins 1-4), PF4 = WO4 = HCMP1 -> supply fan (M2, J4 pins 5-8) */
#define FAN_PWM_EXHAUST_bm PIN5_bm
#define FAN_PWM_SUPPLY_bm  PIN4_bm
/* Tacho: PA0 exhaust, PA1 supply (open collector, 10k pull-up, 1k + 100 nF) -> EVSYS -> TCB0/TCB1 */

/* --- UART to the XIAO: USART0 on the alternative pins (PORTMUX ALT1): TX PA4, RX PA5 --- */

/* --- I2C: only TWI1 (PF2/PF3) to the TCA9548A (0x70). Behind it: channels 7/4/6/5/3 sensor ports J30-J34,
 *     channel 2 RTC DS3231MZ U9 (0x68). SDP810 exhaust (J20 pin 2/9) shares channel 7 (J30), SDP810 supply (J20 pin 4/7)
 *     shares channel 6 (J32).
 *     TWI0 (PA2/PA3) is not connected. --- */

/* --- Analog inputs, reference VDD (3.3 V), 12 bit --- */
enum adc_channel {
    ADC_CH_T1 = 0, /* PE3 AIN11, NTC outdoor air  (J5) */
    ADC_CH_T2,     /* PE2 AIN10, NTC supply air   (J5) */
    ADC_CH_T3,     /* PE1 AIN9,  NTC extract air  (J5) */
    ADC_CH_T4,     /* PE0 AIN8,  NTC exhaust air  (J5) */
    ADC_CH_VOL,    /* PD3 AIN3,  J8 pin 7 external volume flow 0-10 V via 33k/10k */
    ADC_CH_RH,     /* PD4 AIN4,  J8 pin 4 humidity 0-10 V via 33k/10k */
    ADC_CH_AQ,     /* PD5 AIN5,  J8 pin 2 air quality 0-10 V via 33k/10k */
    ADC_CH_P1,     /* PD1 AIN1,  J7 pin 2 old pressure board sensor 1 (extract->exhaust), 1-5 V via 20k/33k */
    ADC_CH_P2,     /* PD2 AIN2,  J7 pin 3 old pressure board sensor 2 (outdoor->supply), 1-5 V via 20k/33k */
    ADC_CH_IO,     /* PD0 AIN0,  J15 pin 1 (only sampled in analog mode) */
    ADC_CH_COUNT
};

/* Divider ratios (input voltage / ADC pin voltage), from the resistor values in hardware/mainboard.py */
#define DIV_J8_NUM 43 /* (33k + 10k) / 10k */
#define DIV_J8_DEN 10
#define DIV_J7_NUM 53 /* (20k + 33k) / 33k */
#define DIV_J7_DEN 33
#define NTC_PULLUP_OHM 2700.0f /* R41-R44, 2k7 0.1 % to +3V3, NTC to GND */

#define VDD_MV 3300u

void board_init(void);
void drv_set(uint8_t mask, bool on);
bool drv_get(uint8_t mask);
void led_run_pwm_init(void);
void led_run(bool on); /* 50 % PWM (TCD0 WOD), see board.c */
void led_fault(bool on);
void irq_line(bool on);
void tca_reset_pulse(void);
bool frst_button(void); /* true while SW1 is held (checked at power-up: factory reset) */
bool btn_down(void);    /* SW1 pressed (raw, not debounced) */

#endif
