// The TWAI (CAN) driver, behind one lock so the bus detection can change
// the bitrate and the mode (listen-only / normal) while the capture,
// request and control tasks use it. Every call is safe from any task.
#pragma once

#include <driver/twai.h>
#include <stdint.h>

namespace can {

// (Re)starts the driver: bitrate 500 or 250 kbit/s, listen-only (never
// drives the bus) or normal (ACKs, may transmit). Resets the TWAI
// counters. False if the driver would not start.
bool start(uint16_t kbps, bool listenOnly);

uint16_t bitrate();
bool listenOnly();

// Waits up to timeoutMs for a frame; false if none (or while restarting).
bool receive(twai_message_t& msg, uint32_t timeoutMs);

// Queues a frame; false in listen-only mode or if TWAI refuses it.
bool transmit(const twai_message_t& msg);

bool status(twai_status_info_t& st);

// After a bus-off: starts recovery, then restarts the controller.
void recoverIfBusOff();

}  // namespace can
