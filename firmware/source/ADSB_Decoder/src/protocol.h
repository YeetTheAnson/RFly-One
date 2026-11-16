// Binary host link on UART1 (GPIO4 TX / GPIO5 RX). Documented in README.md. Everything here is non-blocking.
#pragma once
#include <stdint.h>

#include "mode_s_decoder.h"

namespace proto {

constexpr uint8_t kProtocolVersion = 1;

enum PacketType : uint8_t {
    // device -> host
    kFrame = 0x01,
    kStatus = 0x02,
    kAircraft = 0x03,
    kInfo = 0x04,
    kBadFrame = 0x05,
    kEvent = 0x06,
    kAck = 0x10,
    // host -> device
    kCmdPing = 0x80,
    kCmdGetInfo = 0x81,
    kCmdGetStatus = 0x82,
    kCmdGetAircraft = 0x83,
    kCmdSetConfig = 0x84,
    kCmdGetConfig = 0x85,
    kCmdClearAircraft = 0x86,
    kCmdReboot = 0x87,
    kCmdBootloader = 0x88,
};

enum EventCode : uint8_t { kEvBoot = 1, kEvLearnStart = 2, kEvLearnDone = 3, kEvCaptureOverflow = 4, kEvTxDrop = 5 };

void Init();
void Poll();  // every loop(): drains the TX ring, parses incoming commands, sends periodic status / aircraft list
void SendFrame(const mode_s::Frame& f, uint64_t timestamp_us, uint16_t rssi_mv);
void SendBadFrame(const mode_s::Frame& f, uint64_t timestamp_us, uint16_t rssi_mv);
void SendEvent(EventCode code, uint32_t arg);
uint32_t TxDropped();

}  // namespace proto
