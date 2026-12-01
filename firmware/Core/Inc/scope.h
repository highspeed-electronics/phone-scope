/*
 * scope.h - one-channel USB oscilloscope for the STM32F407G-DISC1
 *
 * Input: PA1 (ADC channel 1), 0 V .. VDDA (about 3.0 V on this board).
 * Link:  USB, one vendor-specific (WebUSB) interface on the micro-USB connector
 *        at the bottom of the board. VID 0x0483, PID 0x5741, "Discovery Scope".
 *
 * Protocol (all numbers little-endian):
 *   Host -> board, 12 bytes:  'S' 'C' 0 0 | rate_hz:u32 | n:u16 | 0 0
 *   Board -> host, 12-byte header then n samples (u16, 12-bit):
 *                             'S' 'D' mode 0 | rate_hz:u32 | vdda_mv:u16 | n:u16
 *   mode 0 = ADC1 triggered by TIM2, mode 1 = ADC1+2+3 interleaved.
 *   rate_hz in the reply is the rate the board really used.
 */
#ifndef SCOPE_H
#define SCOPE_H

#include <stdint.h>

void scope_usb_identity(void);                   /* call once BEFORE MX_USB_DEVICE_Init() */
void scope_init(void);                           /* call once after MX_USB_DEVICE_Init() */
void scope_poll(void);                           /* call in the main while(1) loop */
void scope_on_rx(const uint8_t *buf, uint32_t len); /* call from CDC_Receive_FS() */

#endif
