//////////////////////////
//   RP2040-Decoder     //
//   Zero 1 support     //
//      zero1.c         //
//////////////////////////

#include "zero1.h"
#include "hardware/sync.h"

// ---- Interrupt side -------------------------------------------------------
//
// The decoder senses one rail only, so turning the loco round inverts the signal it sees. Zero 1 bits are timed
// between edges of the same direction, so the frame is assembled twice - once from rising edges and once from
// falling edges - and the stream that gives more complete frames is used (see zero1_update_stream()).

typedef struct {
    absolute_time_t last_edge_time;
    bool have_last_edge;
    uint64_t frame_bits;
    uint8_t bit_count;                      // ZERO1_FRAME_BITS + 1 means "too many bits, discard"
} zero1_assembler_t;

static zero1_assembler_t asm_[2];           // [0] = falling edges, [1] = rising edges

static volatile uint64_t frame_ring[ZERO1_RING_BUFFER_FRAMES];
static volatile uint8_t frame_stream[ZERO1_RING_BUFFER_FRAMES];
static volatile uint8_t ring_wr = 0;
static volatile uint8_t ring_rd = 0;
static volatile uint32_t frames_received[2] = {0, 0};

void zero1_edge(absolute_time_t now, bool rising) {
    zero1_assembler_t *const a = &asm_[rising ? 1 : 0];
    if (!a->have_last_edge) {
        a->last_edge_time = now;
        a->have_last_edge = true;
        return;
    }
    const int64_t period = absolute_time_diff_us(a->last_edge_time, now);
    a->last_edge_time = now;

    if (period > ZERO1_GAP_MIN_US) {
        // End of frame: keep it only if exactly 33 bits arrived
        if (a->bit_count == ZERO1_FRAME_BITS) {
            const uint8_t next = (uint8_t)((ring_wr + 1) % ZERO1_RING_BUFFER_FRAMES);
            if (next != ring_rd) {              // drop the frame if the main loop has fallen behind
                frame_ring[ring_wr] = a->frame_bits;
                frame_stream[ring_wr] = rising ? 1 : 0;
                __dmb();
                ring_wr = next;
            }
            frames_received[rising ? 1 : 0]++;
        }
        a->frame_bits = 0;
        a->bit_count = 0;
    }
    else if (period > ZERO1_BIT0_MIN_US && period < ZERO1_BIT0_MAX_US) {
        if (a->bit_count < ZERO1_FRAME_BITS) a->bit_count++;
        else a->bit_count = ZERO1_FRAME_BITS + 1;
    }
    else if (period > ZERO1_BIT1_MIN_US && period < ZERO1_BIT1_MAX_US) {
        if (a->bit_count < ZERO1_FRAME_BITS) {
            a->frame_bits |= (1ull << a->bit_count);  // bit_count before increment = bit number - 1
            a->bit_count++;
        }
        else a->bit_count = ZERO1_FRAME_BITS + 1;
    }
    // Any other period is noise and is ignored, as in ZeroDCC_Mega
}

uint32_t zero1_frames_received(void) {
    return frames_received[0] + frames_received[1];
}

uint32_t zero1_frames_received_stream(bool rising) {
    return frames_received[rising ? 1 : 0];
}

// ---- Stream (edge direction) selection --------------------------------------

static uint8_t active_stream = 0;           // 0 = falling, 1 = rising

uint8_t zero1_active_stream(void) {
    return active_stream;
}

void zero1_update_stream(uint8_t cv104) {
    static absolute_time_t window_start;
    static uint32_t start_count[2];
    if (cv104 == 1 || cv104 == 2) {             // fixed by CV_104
        const uint8_t fixed = (cv104 == 2) ? 1 : 0;
        if (fixed != active_stream) {
            active_stream = fixed;
            LOG(1, "Zero 1: using %s edges (CV_104 = %u)\n", fixed ? "rising" : "falling", cv104);
        }
        return;
    }
    const absolute_time_t now = get_absolute_time();
    if (absolute_time_diff_us(window_start, now) < ZERO1_STREAM_WINDOW_MS * 1000) return;
    window_start = now;
    uint32_t n[2];
    for (uint8_t i = 0; i < 2; i++) {
        const uint32_t c = frames_received[i];
        n[i] = c - start_count[i];
        start_count[i] = c;
    }
    const uint8_t other = active_stream ^ 1;
    // Switch only with a clear margin, so the choice doesn't flap when both streams decode
    if (n[other] > n[active_stream] + n[active_stream] / 4 + 2) {
        active_stream = other;
        LOG(1, "Zero 1: switched to %s edges (%lu vs %lu frames in %u ms)\n", other ? "rising" : "falling",
            (unsigned long)n[other], (unsigned long)n[other ^ 1], ZERO1_STREAM_WINDOW_MS);
    }
}

// ---- Main loop side -------------------------------------------------------

static zero1_acc_t acc_queue[ZERO1_ACC_QUEUE];
static uint8_t acc_wr = 0, acc_rd = 0;

static void accessory_frame(uint64_t f) {
    static zero1_acc_t last;
    static absolute_time_t last_time;
    static bool have_last = false;
    zero1_acc_t a;
    a.number = (uint8_t)(10 * (zero1_bit(f, 13) + 2 * zero1_bit(f, 14) + 4 * zero1_bit(f, 15) + 8 * zero1_bit(f, 16))
                          +    (zero1_bit(f, 17) + 2 * zero1_bit(f, 18) + 4 * zero1_bit(f, 19) + 8 * zero1_bit(f, 20)));
    a.left = zero1_bit(f, 24);
    const absolute_time_t now = get_absolute_time();
    const bool repeat = have_last && a.number == last.number && a.left == last.left
                        && absolute_time_diff_us(last_time, now) < (int64_t)ZERO1_ACC_REPEAT_MS * 1000;
    last = a;
    last_time = now;
    have_last = true;
    if (repeat) return;
    const uint8_t next = (uint8_t)((acc_wr + 1) % ZERO1_ACC_QUEUE);
    if (next == acc_rd) return;                 // queue full
    acc_queue[acc_wr] = a;
    acc_wr = next;
    LOG(1, "Zero 1 accessory %u%s\n", a.number, a.left ? "<-" : "->");
}

bool zero1_get_accessory(zero1_acc_t *acc) {
    if (acc_rd == acc_wr) return false;
    *acc = acc_queue[acc_rd];
    acc_rd = (uint8_t)((acc_rd + 1) % ZERO1_ACC_QUEUE);
    return true;
}

static absolute_time_t slot_last_seen;
static bool slot_ever_seen = false;

uint32_t zero1_ms_since_slot_seen(void) {
    if (!slot_ever_seen) return UINT32_MAX;
    return (uint32_t)(absolute_time_diff_us(slot_last_seen, get_absolute_time()) / 1000);
}

bool zero1_poll(uint8_t slot, zero1_cmd_t *cmd) {
    static uint8_t candidate_nibble = 0xFF;
    static bool candidate_forward = false;
    static uint8_t candidate_count = 0;
    bool got_command = false;

    if (slot < 1 || slot > 16) {
        ring_rd = ring_wr;                      // invalid slot CV: discard everything
        return false;
    }
    const uint8_t my_tag = (uint8_t)((slot - 1) / 4);
    const uint8_t j = (uint8_t)(((slot - 1) % 4) + 1);

    while (ring_rd != ring_wr) {
        __dmb();
        const uint64_t f = frame_ring[ring_rd];
        const uint8_t stream = frame_stream[ring_rd];
        ring_rd = (uint8_t)((ring_rd + 1) % ZERO1_RING_BUFFER_FRAMES);
        if (stream != active_stream) continue;  // frame from the other edge direction

        #if LOGLEVEL >= 2
        {   // Log frames only when they change, so the UART keeps up
            static uint64_t last_logged[4];
            const uint8_t t = (uint8_t)(zero1_bit(f, 3) + 2 * zero1_bit(f, 4));
            if (f != last_logged[t]) {
                last_logged[t] = f;
                LOG(2, "Z1 %c frame 0x%09llx\n", stream ? 'R' : 'F', f);
            }
        }
        #endif

        // Accessory frame: bits 5..8 all zero
        if ((zero1_bit(f, 5) | zero1_bit(f, 6) | zero1_bit(f, 7) | zero1_bit(f, 8)) == 0) {
            accessory_frame(f);
            continue;
        }

        const uint8_t tag = (uint8_t)(zero1_bit(f, 3) + 2 * zero1_bit(f, 4));
        if (tag != my_tag) continue;

        const uint8_t nibble = (uint8_t)( zero1_bit(f, 1 + 4 * j)
                                       + 2 * zero1_bit(f, 2 + 4 * j)
                                       + 4 * zero1_bit(f, 3 + 4 * j)
                                       + 8 * zero1_bit(f, 4 + 4 * j));
        if (nibble == 0) continue;              // slot not in use on the controller
        const bool forward = zero1_bit(f, 20 + j);

        // Noise filter: accept only after ZERO1_CONFIRM_COUNT identical readings in a row
        if (nibble == candidate_nibble && forward == candidate_forward) {
            if (candidate_count < ZERO1_CONFIRM_COUNT) candidate_count++;
        }
        else {
            candidate_nibble = nibble;
            candidate_forward = forward;
            candidate_count = 1;
        }

        if (candidate_count >= ZERO1_CONFIRM_COUNT) {
            cmd->speed = (uint8_t)(nibble - 1);
            cmd->forward = forward;
            slot_last_seen = get_absolute_time();
            slot_ever_seen = true;
            got_command = true;
        }

    }
    return got_command;
}

speed_step_t zero1_to_speed_step(uint8_t speed, bool forward) {
    if (speed > 14) speed = 14;
    // speed 0 = stop; otherwise 9*speed on DCC-EX's 0..126 scale = step byte 9*speed + 1 (10..127)
    uint8_t step = (speed == 0) ? 0 : (uint8_t)(9 * speed + 1);
    if (forward) step |= 0x80;
    return (speed_step_t)step;
}
