/*
 * Copyright (c) 2020 Raspberry Pi (Trading) Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

// -----------------------------------------------------
// NOTE: THIS HEADER IS ALSO INCLUDED BY ASSEMBLER SO
//       SHOULD ONLY CONSIST OF PREPROCESSOR DIRECTIVES
// -----------------------------------------------------

// Board header for the iLabs OpenDec02 V2.0 (sold by The Pi Hut as "Open Source DCC Locomotive Decoder V2.0")
// Pin assignments taken from the iLabs firmware fork (github.com/PontusO/RP2040-Decoder, src/shared.h)
// No USB on V2.0: program over SWD (BConnect 4-pin FFC / iLabs iProbe). Debug UART TX is GPIO12.

// pico_cmake_set PICO_PLATFORM=rp2040

#ifndef _BOARDS_RP2040_DECODER_H
#define _BOARDS_RP2040_DECODER_H

// For board detection
#define RP2040_DECODER
#define ILABS_OPENDEC02
#define ILABS_OPENDEC02_V20 1

// Decoder ID (CV_109)
#define DECODER_ID 3

// --- UART (debug output to the iProbe) ---
#ifndef PICO_DEFAULT_UART
#define PICO_DEFAULT_UART 0
#endif
#ifndef PICO_DEFAULT_UART_TX_PIN
#define PICO_DEFAULT_UART_TX_PIN 12
#endif
#ifndef PICO_DEFAULT_UART_RX_PIN
#define PICO_DEFAULT_UART_RX_PIN 13
#endif

// --- LED ---
#ifndef RP2040_DECODER_DEFAULT_LED_PIN
#define RP2040_DECODER_DEFAULT_LED_PIN 15
#endif

// --- FLASH ---
#define PICO_BOOT_STAGE2_CHOOSE_W25Q080 1
#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES 8388608
#endif
#define FLASH_TARGET_OFFSET (PICO_FLASH_SIZE_BYTES-FLASH_SECTOR_SIZE)
// Same conservative flash clock as the upstream boards (avoids occasional hard faults)
#ifndef PICO_FLASH_SPI_CLKDIV
#define PICO_FLASH_SPI_CLKDIV 4
#endif

// Longer crystal start-up delay, as in the upstream and iLabs builds (slow-starting oscillator).
// Without it the clocks, and so the UART baud rate, can come up wrong.
#ifndef PICO_XOSC_STARTUP_DELAY_MULTIPLIER
#define PICO_XOSC_STARTUP_DELAY_MULTIPLIER 64
#endif

#ifndef PICO_RP2040_B0_SUPPORTED
#define PICO_RP2040_B0_SUPPORTED 1
#endif

// Other pins
#define DCC_INPUT_PIN 20u
#define MOTOR_FWD_PIN 22u
#define MOTOR_REV_PIN 21u
#define FWD_V_EMF_ADC_PIN 28u
#define REV_V_EMF_ADC_PIN 29u
#define FWD_V_EMF_ADC_CHANNEL (FWD_V_EMF_ADC_PIN-26u)
#define REV_V_EMF_ADC_CHANNEL (REV_V_EMF_ADC_PIN-26u)

// Aux output transistors on GPIO 23-26, direct logic outputs on GPIO 0-5
// (debug UART is on GPIO12 on V2.0, so GPIO 0 and 1 stay free for outputs)
#define GPIO_OUTPUT_PIN_MASK ((1u<<23) | (1u<<24) | (1u<<25) | (1u<<26) | (1u<<5) | (1u<<4) | (1u<<3) | (1u<<2) | (1u<<1) | (1u<<0))

#define GPIO_ILLEGAL_MASK ((1u<<DCC_INPUT_PIN) | (1u<<MOTOR_FWD_PIN) | (1u<<MOTOR_REV_PIN) | (1u<<FWD_V_EMF_ADC_PIN) | (1u<<REV_V_EMF_ADC_PIN))

#define GPIO_ALLOWED_OUTPUTS (GPIO_OUTPUT_PIN_MASK) & ~(GPIO_ILLEGAL_MASK)

#endif
