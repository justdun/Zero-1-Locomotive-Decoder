/*!
 *
 * \file zero1.h
 * Hornby Zero 1 track-signal decoding for the RP2040-Decoder (core0 only)
 *
 * Frame format, as decoded by ZeroDCC_Mega rc3.0:
 *  - The time between successive edges of the same direction is one bit:
 *      10..150 us  -> 0      160..250 us -> 1      > 1000 us -> end of frame (gap)
 *  - A complete frame is 33 bits, numbered 1..33 in the order received.
 *  - Bits 5..8 all zero  -> accessory frame (ignored by a loco decoder).
 *  - Otherwise a loco frame carrying four locos:
 *      tag             = bit3 + 2*bit4                 (0..3)
 *      loco slot       = j + 4*tag                     (j = 1..4  ->  slots 1..16)
 *      speed nibble    = bits (1+4j)..(4+4j), LSB first; 0 = slot not in use,
 *                        1..15 = speed 0..14
 *      direction       = bit (20+j)                    (1 = forward)
 *
 */
#pragma once

#include "pico/stdlib.h"
#include "shared.h"

/** Edge-to-edge period limits in microseconds (same as ZeroDCC_Mega) */
#define ZERO1_BIT0_MIN_US       10
#define ZERO1_BIT0_MAX_US       150
#define ZERO1_BIT1_MIN_US       160
#define ZERO1_BIT1_MAX_US       250
#define ZERO1_GAP_MIN_US        1000

/** Bits in one complete frame */
#define ZERO1_FRAME_BITS        33

/** Frames that can wait between the interrupt and the main loop */
#define ZERO1_RING_BUFFER_FRAMES 8

/** Identical readings in a row needed before a new speed/direction is accepted (noise filter) */
#define ZERO1_CONFIRM_COUNT     2

/** CV holding the signal-loss timeout in 0.1 s steps (0 = never). CV_101 -> array index 100 */
#define ZERO1_TIMEOUT_CV_INDEX  100

/** Window over which the two edge streams are compared (ms) */
#define ZERO1_STREAM_WINDOW_MS  500

/** CV selecting the edge direction (0 = automatic, 1 = falling, 2 = rising). CV_104 -> array index 103 */
#define ZERO1_EDGE_CV_INDEX     103

/** CV holding this loco's Zero 1 number (1..16). CV_100 -> array index 99 */
#define ZERO1_SLOT_CV_INDEX     99

/** Accessory key presses that can wait for the main loop */
#define ZERO1_ACC_QUEUE         16

/** The Zero 1 repeats accessory frames: the same key again within this time is the same press (ms) */
#define ZERO1_ACC_REPEAT_MS     250

/** Accessory key press */
typedef struct {
    uint8_t number;         /**< 0..99 (0 cannot be keyed on a real Zero 1 master) */
    bool left;              /**< true = "<-", false = "->" */
} zero1_acc_t;

/** Command decoded for this loco */
typedef struct {
    uint8_t speed;          /**< 0..14 */
    bool forward;           /**< true = forward */
} zero1_cmd_t;

/**
 * @brief Feed one track-signal edge (call from the GPIO interrupt, for both edge directions).
 * @param now Time of the edge.
 * @param rising true for a rising edge, false for a falling edge.
 */
void zero1_edge(absolute_time_t now, bool rising);

/** @brief Complete frames received from one edge direction since power-up. */
uint32_t zero1_frames_received_stream(bool rising);

/** @brief Edge direction currently decoded: 0 = falling, 1 = rising. */
uint8_t zero1_active_stream(void);

/**
 * @brief Pick the edge direction to decode (call from the main loop).
 * @param cv104 CV_104 value: 0 = automatic (whichever gives more frames), 1 = falling, 2 = rising.
 */
void zero1_update_stream(uint8_t cv104);

/**
 * @brief Process waiting frames (call from the main loop).
 * @param slot This loco's Zero 1 number (1..16).
 * @param cmd Filled with the newest confirmed command for this slot.
 * @return true when cmd holds a new or repeated confirmed command for this slot.
 */
bool zero1_poll(uint8_t slot, zero1_cmd_t *cmd);

/**
 * @brief Get the next accessory key press (call from the main loop after zero1_poll()).
 * @return true when acc holds a key press.
 */
bool zero1_get_accessory(zero1_acc_t *acc);

/** @brief Complete frames received since power-up (any slot). */
uint32_t zero1_frames_received(void);

/** @brief Milliseconds since a confirmed command for our slot was last seen. */
uint32_t zero1_ms_since_slot_seen(void);

/**
 * @brief Convert a Zero 1 speed (0..14) and direction to the 128-step speed byte used by core1.
 *
 * Uses the same scaling as ZeroDCC_Mega (speed * 9 on DCC-EX's 0..126 scale),
 * so a loco behaves the same on Zero 1 track as through Zero DCC.
 */
speed_step_t zero1_to_speed_step(uint8_t speed, bool forward);

/** @brief Extract bit n (1..33) from a frame. */
static inline uint8_t zero1_bit(uint64_t frame, uint8_t n) {
    return (uint8_t)((frame >> (n - 1)) & 1u);
}
