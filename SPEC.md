# Specification: ESP32-C3 CAN → ASAM CMP UDP Sender

## 1. Purpose

Firmware for the ESP32-C3 that reads the CAN bus on a vehicle's OBD2 connector (through the internal TWAI controller), wraps every received CAN frame in the ASAM CMP (Capture Module Protocol) format, and sends the packets over UDP and WiFi to a data sink (PC) on the local network.

On the CAN bus we transmit only what §9 allows: standard OBD2 read requests asked for by the laptop, and the ISO-TP flow control for their answers. By default the controller ACKs received frames (TWAI normal mode, see §3); listen-only remains available and then nothing is transmitted.

## 2. Hardware (confirmed, wired)

Three boards: ESP32-C3-MINI (dev board), WCMCU-230 (SN65HVD230 CAN transceiver), a step-down module (MP1584EN) for power.

| From | Pin | To | Pin |
|---|---|---|---|
| OBD2 | Pin 16 (+12V) | Step-down | IN+ |
| OBD2 | Pin 4/5 (GND) | Step-down | IN- |
| OBD2 | Pin 6 (CAN High) | WCMCU-230 | CANH |
| OBD2 | Pin 14 (CAN Low) | WCMCU-230 | CANL |
| Step-down | OUT+ (5V) | ESP32-C3 | 5V |
| Step-down | OUT- | ESP32-C3 | G |
| ESP32-C3 | 3V3 | WCMCU-230 | 3V3 |
| ESP32-C3 | G | WCMCU-230 | GND |
| ESP32-C3 | GPIO1 | WCMCU-230 | CTX (TWAI_TX) |
| ESP32-C3 | GPIO3 | WCMCU-230 | CRX (TWAI_RX) |

No 120Ω termination resistor on this node (the vehicle bus is already terminated at both physical ends).

Target vehicle: VW Golf 7, 2017, 1.6 TDI (MQB platform, Gateway J533). OBD2 pins 6/14 = the diagnostic bus, ISO 15765-4 standard.

## 3. TWAI configuration (ESP32-C3 internal CAN driver)

- **Mode: normal** (`TWAI_MODE_NORMAL` in ESP-IDF, build flag `CAN_ACK=1`, the default). The firmware transmits only the frames of §9; the controller ACKs every valid frame and sends error frames on errors. Originally listen-only (`TWAI_MODE_LISTEN_ONLY`, now `CAN_ACK=0`) was mandatory; the first in-car test (2026-10-17) showed why that is not enough on the Golf 7 OBD2 bus: with ignition on, one node sends ID `0x17F00010` (extended, data `20 10 00 00 00 00 00 00`), nobody ACKs it, so it is retransmitted back to back at 100% bus load. A listen-only node only ever sees that retransmission. With ACKs (second test, same day) the same frame comes once every ~500 ms and nothing else is on the bus, engine running or not. Normal mode is only safe at the correct bitrate: a wrong one makes this node send error frames on the live bus.
- **Baud rate: 500 kbit/s** as the first test (ISO 15765-4 standard for most post-2008 diagnostic buses). If massive bit/frame errors show up, try 250 kbit/s.
- **Since 2026-12 (§10):** bitrate and mode are found at run time: listen-only first, normal mode only once clean frames confirm the bitrate, requests only when a client asks.
- Classic CAN only (2.0A/B), no CAN-FD: neither the transceiver (SN65HVD230) nor the ESP32-C3 TWAI supports CAN-FD.
- We accept both 11-bit and 29-bit IDs (open filter, no masking on reception, at least during the initial test/traffic exploration phase).

## 4. ASAM CMP framing format, verified from source

**Source of truth used:** the open-source library `openDAQ/ASAM-CMP-Library` (Apache-2.0), read directly from its source code (not from memory/assumption). We have no access to the official ASAM PDF (paid/members only), so wherever the library does not explicitly confirm something, it is marked below as unknown.

All multi-byte fields are **big-endian (network byte order)**.

### 4.1 CmpHeader: 8 bytes, once per UDP packet

```
offset  size  field
0       1     version            (=1)
1       1     reserved           (=0)
2       2     deviceId           (to be configured, see §6)
4       1     messageType        (enum: undefined=0x00, data=0x01, control=0x02, status=0x03, vendor=0xFF)
5       1     streamId           (to be configured, see §6)
6       2     sequenceCounter    (incremented with every packet sent, per stream)
```
For our messages: `messageType = data (0x01)`.

### 4.2 MessageHeader: 16 bytes, immediately after CmpHeader

```
offset  size  field
0       8     timestamp          (nanoseconds since the Unix epoch, confirmed from the library example)
8       4     interfaceId        (logical identifier of the source CAN interface, e.g. 0 for the only channel)
12      1     commonFlags        (bit 0x01=recalc, 0x02=insync, 0x0C=seg mask, 0x10=diOnIf, 0x20=overflow, 0x40=errorInPayload)
13      1     payloadType        (see §4.4: the RAW 1-byte value, NOT the library's 16-bit enum)
14      2     payloadLength      (length of the payload that follows, in bytes)
```

**Note on payloadType:** the library internally defines a 16-bit enum (e.g. `can = 0x0101`), but the high byte (0x01) is actually the `messageType` already present in the CmpHeader, and the low byte (0x01) is the real value written in this 1-byte field. So for CAN: `payloadType (1 byte) = 0x01`.

### 4.3 CAN payload: 16-byte header + up to 8 data bytes (classic CAN)

```
offset  size  field
0       2     flags              (bitmask, see below)
2       2     reserved
4       4     id + RTR + IDE     (see bit packing below)
8       4     crc + SBC          (see bit packing below)
12      2     errorPosition
14      1     dlc                (raw DLC, 0-8 for classic CAN)
15      1     dataLength         (actual length of the included data, 0-8)
16      N     CAN data (N = dataLength)
```

**Bit packing of the `id` field (4 bytes, offset 4):**
- The actual CAN ID is masked with `0xFFFFFF1F` (exact bit packing, not just the first N bits; to be implemented exactly like the library, with its getId/setId functions)
- bit masked with `0x20` = reserved (rsvd)
- bit masked with `0x40` = RTR/RRS (remote request)
- bit masked with `0x80` = IDE (extended ID, 29-bit vs 11-bit)

> **Note (added after implementation):** these masks apply to the raw 32-bit word as read by the library on a little-endian host, not to the big-endian value on the wire. On the wire the `id` field holds the CAN ID in bits 0–28, `rsvd` in bit 29, `RTR` in bit 30 and `IDE` in bit 31. See [README.md, "CMP format"](README.md#cmp-format).
>
> **Note (2026-10-17):** for an **11-bit** ID the library uses bits 0–10, but Wireshark 4.6 decodes it by default from **bits 18–28** (the base-ID position of an extended ID) and keeps bits 0–10 only as "the old encoding" preference. With our first recording, Wireshark 4.6 read every 11-bit ID as 0 and showed the OBD2 frames as AUTOSAR NM. The firmware now writes bits 18–28; the decoder accepts both. The ASAM standard itself was not available to settle which is correct.

**Bit packing of the `crc` field (4 bytes, offset 8):** holds the CAN CRC + CRC support + SBC (stuff bit count) + parity. Fine details, less critical for a simple sender (we can put 0 if we do not compute the real CRC of the received frame; the ESP32 TWAI does not expose the raw frame CRC through the standard API; to be checked during implementation whether any workaround exists or whether it is left 0/unsupported).

**Flags (offset 0, 2 bytes):** per-frame error bits: crcErr=0x0001, ackErr=0x0002, passiveAckErr=0x0004, activeAckErr=0x0008, ackDelErr=0x0010, formErr=0x0020, stuffErr=0x0040, crcDelErr=0x0080, eofErr=0x0100, bitErr=0x0200, rsvd=0x0400, srrDom=0x0800, brs=0x1000 (CAN-FD, not applicable), esi=0x2000 (CAN-FD, not applicable).

### 4.4 Total size per CAN frame

`8 (CmpHeader) + 16 (MessageHeader) + 16 (CAN header) + dataLength` = minimum 40, maximum 48 bytes for a full classic CAN frame (8 data bytes). Fits in a single UDP datagram, no segmentation needed.

## 5. Proposed firmware architecture

1. **TWAI capture task**: TWAI driver initialized in receive-only mode (§3), reads frames from the receive queue (blocking or with a short timeout), puts them into an internal FreeRTOS queue.
2. **Encode + send task**: takes frames from the queue, builds the CMP packet (CmpHeader + MessageHeader + CAN payload) as in §4, increments `sequenceCounter`, sends it through a UDP socket.
3. No need for large buffering: one CAN frame = one UDP packet, sent as soon as it is available (we do not aggregate several frames into one UDP packet, following the reference library's model where one CMP "frame" = one message).

## 6. Decisions/configuration REQUIRED before coding (do not assume; ask or choose explicitly and document the choice)

- **Toolchain:** native ESP-IDF (direct access to `driver/twai.h`) or the Arduino framework (through PlatformIO, which also has `twai.h` available on the recent ESP32 Arduino core). To be chosen explicitly: native ESP-IDF gives finer control, Arduino is faster to prototype.
- **deviceId / streamId:** arbitrary values chosen by us (there is no central ASAM registry for hobby projects), e.g. deviceId=1, streamId=1. To be clearly documented in the code as "chosen locally, not from an official registry".
- **Destination UDP port:** there is no confirmed standard IANA port for CMP; choose an arbitrary port (e.g. 50000) and document it as such, not as "standard". (Chosen: 12670 for CMP only, 12671 for the own control protocol; see README.)
- **Destination IP (data sink):** static IP configured in code, or broadcast/multicast? To be decided.
- **WiFi credentials:** hardcoded in code (simple, for a prototype) or through a configuration mechanism (e.g. WiFiManager)? To be decided based on workflow preference.
- **interfaceId (in MessageHeader):** fixed arbitrary value (e.g. 0) as long as there is a single physical CAN channel.

## 7. Validation

Wireshark has an official `asam-cmp` dissector: use it to confirm that the packets sent by the ESP32 are parsed correctly by a third-party tool, before assuming the encoding is correct based only on our own code.

## 8. Not covered by this document (uncertainties stated explicitly)

- The exact format of the CMP **Status/Control** messages (device discovery on the network): not verified, not needed for a simple data sender.
- The exact computation of the CAN CRC for the payload's `crc` field: the ESP32 TWAI might not expose this value raw; to be checked during implementation and, if not available, explicitly documented in the code that 0/unsupported is sent, not an invented value.
- ~~100% confirmation that the bus on pins 6/14 of the Golf 7 runs at 500 kbit/s~~ Confirmed by the in-car test of 2026-10-17: ~300,000 frames at 500 kbit/s, 0 bus errors while the bus was active.

## 9. OBD2 requests

The OBD2 bus of the target vehicle carries no vehicle data by itself (in-car tests of 2026-10-17, §3), so data has to be requested, as any OBD2 tester does. Decision: the laptop chooses what to request, the ESP32 checks it against a whitelist and transmits it. Definitions shared by firmware and tests: `lib/LsuObd/src/lsu_obd.h`.

- **Protocol:** REQUEST `"LSUR"` + mode + PID from the laptop, REQUEST_RESULT `"LSUK"` + mode + PID + result from the ESP32 (`lsu_protocol.h`). Results: sent, not allowed, not subscribed, busy, transmit disabled, transmit failed.
- **Whitelist:** SAE J1979 mode 01 (current data) and mode 09 (vehicle information), any PID. Both are read-only. Not allowed in this version: mode 03/07/0A (stored codes), mode 04 (clear codes), any UDS service.
- **Who may request:** any current subscriber; never with `CAN_ACK=0`.
- **Polling (WATCH):** a client sends the list of mode 01 PIDs it wants (`"LSUW"`, up to 16, every 4 s). The board polls the union of the lists of all clients itself, round robin, at most one request per 20 ms for everything (`kMinRequestIntervalMs`), and drops a client's list 10 s after its last WATCH. When no ECU has answered for 2 s (ignition off) it polls only one PID per second, back to full rate at the first answer.
- **One-off requests (REQUEST):** queued (`kRequestQueueLen` = 8, duplicates merged) and sent before the watched PIDs; only a full queue answers busy. A REQUEST may carry 1–6 PIDs; several PIDs only in mode 01, sent as one single frame `<1+n> 01 <PID>…` (SAE J1979). The answer is one ISO-TP message with `<PID> <data>` for each PID; splitting it needs each PID's data length (`obd::mode01DataLength`). Tested on the Golf (2026-12-06): the 6-PID request is answered in one 16-byte message, all values in ~8 ms. Watched PIDs go grouped too, up to 6 per request (`obd::nextPidGroup`; only PIDs of known answer length). The board reassembles answers while a grouped request is checked (`obd::IsoTpRx`, `obd::countMode01Values`): an answer with 2+ values confirms grouping; 3 grouped requests in a row answered with at most one value while the ECUs talk switch it off until restart (`kGroupFailuresMax`, `kGroupAnswerMs` = 100 ms). Silence (ignition off) decides nothing. Grouping of watched PIDs is not yet tested in the car.
- History: until 2026-10-18 each client sent every request itself, first refused when within 50 ms of the previous one, then queued; WiFi delivering the requests in bunches still left values stalling, which led to WATCH.
- **Frames (ISO 15765-4, 11-bit, 500 kbit/s):** request on `0x7DF` (functional), `02 <mode> <PID>` padded to DLC 8 with `0xAA` (receivers ignore the padding; `0xAA` is what the engine ECU uses in its answers, earlier versions used `0x55` and worked the same). Answers on `0x7E8 + n`.
- **Multi-frame answers:** on a first frame from `0x7E8 + n` the ESP32 sends a flow control `30 00 00` (continue, no block limit, STmin 0) to `0x7E0 + n`, but only within 1 s of its own last request (`kFlowControlWindowMs`), so it never answers in place of another tester.
- **Single shot:** requests and flow controls are transmitted without automatic retransmission. A frame nobody ACKs (bus asleep, ignition off) would otherwise be repeated back to back, as `0x17F00010` was in the first test. A lost request is simply not answered; the laptop asks again.
- **Visibility:** requests and flow controls are transmitted with TWAI self reception, so they are also in the CMP stream, timestamped like any received frame.
- **Bus-off:** now that we transmit, the controller can reach bus-off; the firmware then starts recovery and restarts the controller.
- **Decoding** is on the laptop (`tools/cmp_client/obd_decoder.*`): ISO-TP reassembly per ECU, values for common mode 01 PIDs, VIN and ECU name.

Full discovery (2026-12-06): `01 60` adds 67 69 77 78 and `01 80` adds 8B; `01 A0` and above are not supported. `09 00` lists 02 (VIN), 04 (calibration ID `04L056GT3757BEAD`), 06 (CVN), 0A (ECU name `ECM-EngineControl`), 0B (in-use performance tracking). All 32 mode 01 PIDs answered; still only the engine ECU (`0x7E8`). A 7-minute drive recorded rail pressure (01 23) 265-1600 bar, exhaust gas temperature sensor 1 (01 78) 150-655 °C, MAP 57-203 kPa, accelerator pedal 15 % at rest, MIL off and 0 DTCs (01 01), and rpm up to 2584 while driving (~2500 is the limit parked).

Verified in the car (2026-10-17): only the engine ECU answers (`0x7E8`), in 3–6 ms, padding its answers with `0xAA`. Supported mode 01 PIDs: 01 04 05 0B 0C 0D 0F 10 11 13 1C 1F 20 21 23 24 25 30 31 33 40 41 42 45 46 49 4A 4C 4F 60. The VIN (09 02) arrives as first frame + 2 consecutive frames after our flow control. With the laptop asking every 100 ms, about 30% of the requests were refused as busy: WiFi jitter brings some REQUESTs closer than 50 ms.

## 10. Any car: bus detection and discovery

Goal: plug the board into an unknown car's OBD2 port without risk. Principle: there is no car-specific behaviour anywhere (firmware, app, protocol); every car, the Golf 7 included, is just "a car" and goes through the same steps. Car names in this document only record what a tested car did. Definitions shared by firmware and tests: `lib/LsuBus/src/lsu_bus.h`; TWAI access behind one lock in `src/can_driver.*` (bitrate and mode change at run time).

- **Listen first.** Listen-only at 500 kbit/s for `bus::kListenMs` (2 s), judged by `bus::judgeListen(frames, errors)`: clean (frames, errors rare) / errors (3+ and at least 10 % of the frames: a wrong bitrate, or CAN-FD frames among classic ones) / quiet. Errors -> 250 kbit/s; errors at both -> **not supported**, passive until restart. Quiet -> **silent**, listening goes on.
- **Confirmed** (clean frames): normal mode, so the board ACKs (§3), without sending any frame of its own.
- **Probing only on demand:** when a client has a WATCH or a REQUEST, the board sends `01 00` on `0x7DF`. On a silent bus 500 kbit/s is assumed, so until an ECU answers the bitrate counts as unconfirmed: 3 bus errors, or no client for `kWatchTimeoutMs`, put it back to listen-only. Without clients nothing goes on the bus.
- **Ready** at the first ECU answer (11-bit IDs). From then on, `bus::kTxErrorLimit` (8) bus errors within `bus::kTxErrorWindowMs` (2 s) after our own frames -> **tx errors**, listen-only until restart.
- **Discovery** (per responding ECU, `bus::EcuPids`): `01 00`, then each next bitmap `01 20 / 40 / ...` while its last bit is set, then `09 00`; one step per `kDiscoveryIntervalMs` (100 ms), a step unanswered `kDiscoveryAttempts` (3) times while the ECUs answer other requests is skipped. The answers are single frames, read by the capture task. Watched PIDs no ECU supports are dropped.
- **Protocol:** STATUS version 2 adds bus state, ID size, ECU count and a discovery counter (version 1 still decodes). QUERY_PIDS `"LSUQ"` / PIDS `"LSUP"`: per ECU the response ID and the mode 01 (256 bits) and mode 09 (32 bits) bitmaps; clients ask again whenever the counter in STATUS changes.

Not covered yet: 29-bit IDs (`0x18DB33F1` / `0x18DAF1xx`), which the first plan included; and only the Golf's case (500 kbit/s, 11-bit, silent with ignition off, a periodic `0x17F00010` with ignition on) is known from a real car. The 250 kbit/s and CAN-FD paths follow the standard but are untested.
