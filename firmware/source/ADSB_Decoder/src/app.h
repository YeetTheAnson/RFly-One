// State shared between main.cpp and protocol.cpp.
#pragma once
#include <stdint.h>

#include "config.h"
#include "mode_s_decoder.h"

struct DecodeStats {
    uint32_t demod_calls = 0, demod_none = 0;
    uint32_t valid = 0, valid_squitter = 0, valid_extended = 0, valid_ap = 0;
    uint32_t bad_crc = 0, unknown_addr = 0, ignored = 0;
    uint32_t fixed1 = 0, fixed2 = 0, retry_rescues = 0;
    uint32_t short_msgs = 0, long_msgs = 0;
};

// Run time configuration (changed by the host with SET_CONFIG or by USB keys).
struct RuntimeConfig {
    uint32_t status_interval_ms = CFG_DEFAULT_STATUS_INTERVAL_MS;  // 0 = no periodic status
    uint32_t aircraft_interval_ms = 0;                              // 0 = only on request
    uint32_t df_mask = 0xFFFFFFFFu;                                 // bit n set = forward frames of DF n
    bool frames_enabled = true;                                     // send FRAME packets
    bool bad_frames_enabled = false;                                // send BAD_FRAME packets
    bool usb_print_frames = CFG_PRINT_FRAMES_DEFAULT;
    bool usb_print_bad = CFG_PRINT_BAD_FRAMES_DEFAULT;
    bool usb_print_stats = true;
    bool usb_raw_hex = true;
};

extern mode_s::Decoder g_decoder;
extern DecodeStats g_ds;
extern RuntimeConfig g_cfg;

void UsbPrintf(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void UsbPrint(const char* s);
