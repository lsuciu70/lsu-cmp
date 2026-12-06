// ESP32-C3 CAN -> ASAM CMP UDP sender (SPEC.md).
//
// Tasks:
//   bus      - detects the bus safely and drives the TWAI mode (SPEC.md
//              §10, lsu_bus.h): listen-only at 500 / 250 kbit/s, ACK once
//              the bitrate is confirmed, OBD2 probe only when a client asks,
//              back to listen-only on bus errors after our transmissions
//   capture  - TWAI receive (can_driver.h), timestamps frames, queues them
//              while a subscriber is active (SPEC.md §5.1); sends the ISO-TP
//              flow control for multi-frame OBD2 responses (lsu_obd.h);
//              records the ECUs' supported PIDs from discovery answers
//   sender   - one CMP packet per CAN frame, UDP from the data port to the
//              subscriber (§5.2)
//   control  - receives SUBSCRIBE / UNSUBSCRIBE / REQUEST / WATCH on the
//              control port, replies STATUS / REQUEST_RESULT; queues
//              one-off OBD2 requests, keeps each client's watched PIDs
//   requests - every 20 ms puts one OBD2 request on the bus: a discovery
//              step, a queued one-off, else the next group of up to 6
//              watched PIDs (SPEC.md §9); only while the bus state allows it
//   loop()   - LsuWifi web UI, ArduinoOTA, TCP log client and a periodic
//              stats log (net_log.h: USB serial + TCP port kLogTcpPort)
//
// Subscription protocol (own, not part of ASAM CMP): lsu_protocol.h.
// Up to kMaxSubscribers clients at once; each gets every CMP packet, with
// its own sequence counter, and timestamps in its own clock: the offset is
// reset from the client's time on each of its SUBSCRIBEs, so CMP timestamps
// are that client's time, accurate to about the WiFi latency (a few ms; no
// latency compensation). Nothing is sent without a subscriber, so every
// packet sent carries the insync flag.

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <LsuWifi.h>
#include <esp_timer.h>
#include <lwip/sockets.h>

#include <atomic>

#include "can_driver.h"
#include "cmp_encoder.h"
#include "config.h"
#include "lsu_bus.h"
#include "lsu_obd.h"
#include "lsu_protocol.h"
#include "net_log.h"

namespace {

struct QueuedFrame {
  int64_t rxUs;  // esp_timer time at reception
  cmp::CanFrame frame;
};

struct Subscriber {
  bool active = false;
  uint32_t id = 0;  // new for each subscription: the sender restarts its sequence
  sockaddr_in addr{};
  int64_t offsetNs = 0;  // laptop time - esp_timer time
  int64_t lastSeenUs = 0;
  // Mode 01 PIDs this client wants polled (its last WATCH).
  lsu::WatchEntry watch[lsu::kMaxWatch];
  int watchCount = 0;
  int64_t watchSeenUs = 0;
};

const cmp::StreamConfig kStream = {kCmpDeviceId, kCmpStreamId, kCmpInterfaceId};

QueueHandle_t frameQueue;
int dataSocket = -1;     // sends CMP from kDataPort
int controlSocket = -1;  // SUBSCRIBE / REQUEST in, STATUS / REQUEST_RESULT out

portMUX_TYPE subMux = portMUX_INITIALIZER_UNLOCKED;
Subscriber subscribers[kMaxSubscribers];  // guarded by subMux
uint32_t nextSubscriberId = 1;           // guarded by subMux

// Frames dropped since boot: each subscriber's next packet gets the overflow
// flag when this changed since its previous one.
std::atomic<uint32_t> dropCount{0};
volatile bool otaInProgress = false;    // streaming paused during an update

// Counters for the stats log.
volatile uint32_t statRx = 0;
volatile uint32_t statNoSubscriber = 0;
volatile uint32_t statQueueFull = 0;
volatile uint32_t statSent = 0;
volatile uint32_t statSendErr = 0;
volatile uint32_t statObdRequests = 0;
volatile uint32_t statFlowControls = 0;
volatile uint32_t statTxErr = 0;
volatile uint32_t statObdBusy = 0;

// One-off OBD2 requests waiting for the bus (ring buffer, guarded by
// requestMux); requestTask sends them before the watched PIDs. A one-off
// request may carry up to 6 mode 01 PIDs; watched PIDs go one per request.
struct ObdRequest {
  uint8_t mode = 0;
  uint8_t count = 0;
  uint8_t pids[obd::kMaxPidsPerRequest] = {};

  bool sameAs(const ObdRequest& o) const {
    return mode == o.mode && count == o.count && memcmp(pids, o.pids, count) == 0;
  }
};
portMUX_TYPE requestMux = portMUX_INITIALIZER_UNLOCKED;
ObdRequest requestQueue[kRequestQueueLen];
int requestHead = 0, requestCount = 0;

// esp_timer ms of the last frame from an ECU (0x7E8..0x7EF), 0 = none yet.
std::atomic<uint32_t> lastAnswerMs{0};
volatile int statWatched = 0;     // PIDs in the watched list
volatile bool statSlowPoll = true;

// Grouping of watched PIDs (config.h, kGroupFailuresMax).
enum GroupState : int { kGroupUnknown, kGroupOk, kGroupOff };
std::atomic<int> groupState{kGroupUnknown};
// A grouped request waiting for its check: captureTask records the most
// values seen in one answer since it was sent.
std::atomic<bool> groupPending{false};
std::atomic<int> groupBestAnswer{0};

const char* groupStateName(int s) {
  return s == kGroupOk ? "on" : s == kGroupOff ? "off" : "?";
}

// Reassembles the answers of each response ID (0x7E8..0x7EF) while a
// grouped request is being checked; captureTask only.
obd::IsoTpRx answerRx[8];

void checkGroupAnswer(const twai_message_t& msg) {
  if (!groupPending || !obd::isResponseId(msg.identifier, msg.extd)) return;
  obd::IsoTpRx& rx = answerRx[msg.identifier - 0x7E8];
  if (!rx.feed(msg.data, msg.data_length_code)) return;
  int values = obd::countMode01Values(rx.data(), rx.length());
  if (values > groupBestAnswer) groupBestAnswer = values;
}

// esp_timer ms of the last OBD2 request put on the bus, 0 = none yet.
std::atomic<uint32_t> lastRequestMs{0};

// --- Bus detection (bus task, lsu_bus.h) ---
std::atomic<uint8_t> busState{bus::kListening};
std::atomic<bool> clientWantsData{false};  // set by the request task
uint8_t idBits = 0;                        // 11 once an ECU answered

void setBusState(uint8_t s, const char* why) {
  if (busState == s) return;
  busState = s;
  netLog.printf("[bus] %s: %s\n", bus::stateName(s), why);
}

// --- Supported PIDs per ECU (discovery, guarded by discoMux) ---
portMUX_TYPE discoMux = portMUX_INITIALIZER_UNLOCKED;
bus::EcuPids ecus[lsu::kMaxEcus];  // slot = response ID - 0x7E8
bool ecuSeen[lsu::kMaxEcus] = {};
uint16_t discoveryCounter = 0;
std::atomic<int> discoveryAttempts{0};  // same discovery step asked without progress

int ecuCount() {
  int n = 0;
  portENTER_CRITICAL(&discoMux);
  for (bool seen : ecuSeen) n += seen;
  portEXIT_CRITICAL(&discoMux);
  return n;
}

// Discovery answers are single frames: 41 <00|20|...> + 4 bytes, or
// 49 00 + 4 bytes. Called by the capture task for every frame.
void recordDiscoveryAnswer(const twai_message_t& msg) {
  if (!obd::isResponseId(msg.identifier, msg.extd) || msg.data_length_code < 7) return;
  const uint8_t* d = msg.data;
  if ((d[0] >> 4) != obd::kPciSingle || (d[0] & 0x0F) < 6) return;
  int slot = int(msg.identifier - obd::kFirstResponseId);
  bool known = false;
  portENTER_CRITICAL(&discoMux);
  bus::EcuPids& e = ecus[slot];
  e.id = msg.identifier;
  bool changed = !ecuSeen[slot];
  ecuSeen[slot] = true;
  if (d[1] == obd::kPositiveResponse + obd::kModeCurrentData && d[2] % 0x20 == 0) {
    e.applyMode01Bitmap(d[2], d + 3);
    changed = known = true;
  } else if (d[1] == obd::kPositiveResponse + obd::kModeVehicleInfo && d[2] == 0x00) {
    e.applyMode09Bitmap(d + 3);
    changed = known = true;
  }
  if (changed) discoveryCounter++;
  if (known) discoveryAttempts = 0;
  portEXIT_CRITICAL(&discoMux);
}

// The next discovery request, false if discovery is complete: 01 00 until
// an ECU answered, then each ECU's next 01 xx bitmap, then 09 00.
bool nextDiscoveryRequest(uint8_t& mode, uint8_t& pid) {
  bool any = false, found = false;
  portENTER_CRITICAL(&discoMux);
  for (int i = 0; i < lsu::kMaxEcus && !found; i++) {
    if (!ecuSeen[i]) continue;
    any = true;
    bus::EcuPids& e = ecus[i];
    if (!e.mode01Done && e.nextBitmap) {
      mode = obd::kModeCurrentData;
      pid = e.nextBitmap;
      found = true;
    } else if (!e.mode01Done) {  // no 01 00 answer from this ECU yet
      mode = obd::kModeCurrentData;
      pid = 0x00;
      found = true;
    } else if (!e.mode09Done) {
      mode = obd::kModeVehicleInfo;
      pid = 0x00;
      found = true;
    }
  }
  if (!any) {
    mode = obd::kModeCurrentData;
    pid = 0x00;
    found = true;
  }
  portEXIT_CRITICAL(&discoMux);
  return found;
}

// A discovery step asked kDiscoveryAttempts times while the ECUs answer
// other requests is given up (e.g. an ECU that does not answer 09 00).
void giveUpDiscoveryStep(uint8_t mode, uint8_t pid) {
  portENTER_CRITICAL(&discoMux);
  for (int i = 0; i < lsu::kMaxEcus; i++) {
    if (!ecuSeen[i]) continue;
    bus::EcuPids& e = ecus[i];
    if (mode == obd::kModeCurrentData && !e.mode01Done && (e.nextBitmap == pid || pid == 0)) {
      e.mode01Done = true;
      e.nextBitmap = 0;
    }
    if (mode == obd::kModeVehicleInfo) e.mode09Done = true;
  }
  discoveryCounter++;
  portEXIT_CRITICAL(&discoMux);
}

// After discovery: is this mode 01 PID supported by some ECU? Before any
// ECU's 01 00 answer, everything is allowed.
bool pidSupported(uint8_t pid) {
  bool anyBitmap = false, supported = false;
  portENTER_CRITICAL(&discoMux);
  for (int i = 0; i < lsu::kMaxEcus; i++) {
    if (!ecuSeen[i] || ecus[i].mode01[0] == 0) continue;
    anyBitmap = true;
    supported = supported || ecus[i].supports(obd::kModeCurrentData, pid);
  }
  portEXIT_CRITICAL(&discoMux);
  return !anyBitmap || supported;
}

uint32_t nowMs() { return uint32_t(esp_timer_get_time() / 1000); }

bool sameAddr(const sockaddr_in& a, const sockaddr_in& b) {
  return a.sin_addr.s_addr == b.sin_addr.s_addr && a.sin_port == b.sin_port;
}

void getSubscribers(Subscriber out[kMaxSubscribers]) {
  portENTER_CRITICAL(&subMux);
  for (int i = 0; i < kMaxSubscribers; i++) out[i] = subscribers[i];
  portEXIT_CRITICAL(&subMux);
}

bool anySubscriber() {
  bool any = false;
  portENTER_CRITICAL(&subMux);
  for (int i = 0; i < kMaxSubscribers && !any; i++) any = subscribers[i].active;
  portEXIT_CRITICAL(&subMux);
  return any;
}

// Slot of the active subscriber at `addr`, or -1. Call inside subMux.
int findSubscriber(const sockaddr_in& addr) {
  for (int i = 0; i < kMaxSubscribers; i++)
    if (subscribers[i].active && sameAddr(subscribers[i].addr, addr)) return i;
  return -1;
}

bool isSubscriber(const sockaddr_in& addr) {
  portENTER_CRITICAL(&subMux);
  bool found = findSubscriber(addr) >= 0;
  portEXIT_CRITICAL(&subMux);
  return found;
}

int openUdpSocket(uint16_t port) {
  int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (s < 0) {
    netLog.printf("[udp] socket() failed: errno %d\n", errno);
    return -1;
  }
  sockaddr_in local{};
  local.sin_family = AF_INET;
  local.sin_port = htons(port);
  local.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(s, (sockaddr*)&local, sizeof(local)) < 0) {
    netLog.printf("[udp] bind(%u) failed: errno %d\n", port, errno);
    close(s);
    return -1;
  }
  return s;
}

bool openSockets() {
  dataSocket = openUdpSocket(kDataPort);
  controlSocket = openUdpSocket(kControlPort);
  if (dataSocket < 0 || controlSocket < 0) return false;
  // Lets the control task wake up to expire a silent subscriber.
  timeval tv = {0, 200 * 1000};
  setsockopt(controlSocket, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  return true;
}

// Queues one standard 11-bit frame for transmission. Self reception puts
// it into our own receive queue too, so it shows up in the CMP stream.
// Single shot: no automatic retransmission, so a frame nobody ACKs (bus
// asleep, ignition off) is not repeated back to back on the bus.
bool transmit(uint32_t id, const uint8_t data[8]) {
  if (!CAN_ACK || !bus::mayTransmit(busState)) return false;
  twai_message_t m{};
  m.identifier = id;
  m.data_length_code = 8;
  m.self = 1;
  m.ss = 1;
  memcpy(m.data, data, 8);
  if (can::transmit(m)) return true;
  statTxErr++;
  return false;
}

// Multi-frame OBD2 response to our request: tell the ECU to continue.
void maybeSendFlowControl(const twai_message_t& msg) {
  if (!obd::isFirstFrame(msg.identifier, msg.extd, msg.data_length_code, msg.data))
    return;
  uint32_t last = lastRequestMs;
  if (last == 0 || nowMs() - last > kFlowControlWindowMs) return;
  uint8_t fc[8];
  obd::buildFlowControl(fc);
  if (transmit(obd::flowControlId(msg.identifier), fc)) statFlowControls++;
}

// Queues an accepted request, unless the same one is already waiting (its
// answer reaches every subscriber anyway). False if the queue is full.
bool queueRequest(const ObdRequest& req) {
  portENTER_CRITICAL(&requestMux);
  bool queued = false;
  for (int i = 0; i < requestCount && !queued; i++)
    queued = requestQueue[(requestHead + i) % kRequestQueueLen].sameAs(req);
  bool ok = queued || requestCount < kRequestQueueLen;
  if (!queued && ok) {
    requestQueue[(requestHead + requestCount) % kRequestQueueLen] = req;
    requestCount++;
  }
  portEXIT_CRITICAL(&requestMux);
  return ok;
}

bool popRequest(ObdRequest& out) {
  portENTER_CRITICAL(&requestMux);
  bool any = requestCount > 0;
  if (any) {
    out = requestQueue[requestHead];
    requestHead = (requestHead + 1) % kRequestQueueLen;
    requestCount--;
  }
  portEXIT_CRITICAL(&requestMux);
  return any;
}

uint8_t handleRequest(const sockaddr_in& from, uint8_t mode, const uint8_t* pids, int count) {
  if (!isSubscriber(from)) return lsu::kRequestNotSubscribed;
  if (!obd::isAllowedRequest(mode, pids, count)) return lsu::kRequestNotAllowed;
  if (!CAN_ACK || busState == bus::kUnsupported || busState == bus::kTxErrors)
    return lsu::kRequestTxDisabled;
  ObdRequest req;
  req.mode = mode;
  req.count = uint8_t(count);
  memcpy(req.pids, pids, count);
  if (!queueRequest(req)) {
    statObdBusy++;
    return lsu::kRequestBusy;
  }
  return lsu::kRequestSent;
}

// A client's WATCH replaces its list of polled PIDs (mode 01 only; the
// rest is dropped). Ignored from a client that is not subscribed.
void handleWatch(const sockaddr_in& from, const lsu::WatchEntry* entries, int count) {
  lsu::WatchEntry kept[lsu::kMaxWatch];
  int n = 0;
  for (int i = 0; i < count; i++)
    if (entries[i].mode == obd::kModeCurrentData && obd::isAllowedRequest(entries[i].mode, entries[i].pid))
      kept[n++] = entries[i];
  portENTER_CRITICAL(&subMux);
  int slot = findSubscriber(from);
  bool changed = false;
  if (slot >= 0) {
    Subscriber& s = subscribers[slot];
    changed = s.watchCount != n || memcmp(s.watch, kept, sizeof(kept[0]) * n) != 0;
    memcpy(s.watch, kept, sizeof(kept[0]) * n);
    s.watchCount = n;
    s.watchSeenUs = esp_timer_get_time();
  }
  portEXIT_CRITICAL(&subMux);
  if (changed) {
    char ip[16];
    inet_ntoa_r(from.sin_addr, ip, sizeof(ip));
    netLog.printf("[obd] %s:%u watches %d PID(s)\n", ip, ntohs(from.sin_port), n);
  }
}

// Union of the watched PIDs of all subscribers whose WATCH is recent
// enough; returns its size.
int watchedPids(lsu::WatchEntry out[]) {
  int64_t nowUs = esp_timer_get_time();
  int n = 0;
  portENTER_CRITICAL(&subMux);
  for (const Subscriber& s : subscribers) {
    if (!s.active || nowUs - s.watchSeenUs > (int64_t)lsu::kWatchTimeoutMs * 1000) continue;
    for (int i = 0; i < s.watchCount; i++) {
      bool dup = false;
      for (int k = 0; k < n && !dup; k++) dup = out[k].mode == s.watch[i].mode && out[k].pid == s.watch[i].pid;
      if (!dup) out[n++] = s.watch[i];
    }
  }
  portEXIT_CRITICAL(&subMux);
  // Drop what the car does not support, once discovery knows it.
  int kept = 0;
  for (int i = 0; i < n; i++)
    if (pidSupported(out[i].pid)) out[kept++] = out[i];
  return kept;
}

int watchedPidsUnfiltered() {
  int n = 0;
  int64_t nowUs = esp_timer_get_time();
  portENTER_CRITICAL(&subMux);
  for (const Subscriber& s : subscribers) {
    if (s.active && nowUs - s.watchSeenUs <= (int64_t)lsu::kWatchTimeoutMs * 1000) n += s.watchCount;
  }
  portEXIT_CRITICAL(&subMux);
  return n;
}

void sendRequest(uint8_t mode, const uint8_t* pids, int count) {
  uint8_t data[8];
  obd::buildRequest(mode, pids, count, data);
  // Before transmit: the first frame of the answer may come back quickly.
  uint32_t now = nowMs();
  lastRequestMs = now ? now : 1;
  if (transmit(obd::kFunctionalRequestId, data)) statObdRequests++;
}

// Ends the check of a grouped request once answered or timed out, and
// settles the grouping state (config.h).
void settleGroupCheck(uint32_t now, uint32_t sentMs, bool ecuTalking, int& failures) {
  int best = groupBestAnswer;
  if (best < 2 && now - sentMs < kGroupAnswerMs) return;  // give it time
  groupPending = false;
  if (best >= 2) {
    groupState = kGroupOk;
    netLog.printf("[obd] grouped requests answered (%d values), grouping on\n", best);
  } else if (ecuTalking && ++failures >= kGroupFailuresMax) {
    groupState = kGroupOff;
    netLog.print("[obd] grouped requests not answered, one PID per request\n");
  }
}

// Every kMinRequestIntervalMs, while the bus state allows transmitting: a
// discovery step, else a queued one-off request, else the next group of
// watched PIDs (all slowly while the ECUs are silent).
void requestTask(void*) {
  lsu::WatchEntry watched[kMaxSubscribers * lsu::kMaxWatch];
  uint8_t pids[kMaxSubscribers * lsu::kMaxWatch];
  int next = 0;
  uint32_t lastPollMs = 0;
  uint32_t groupSentMs = 0;
  int groupFailures = 0;
  uint32_t lastDiscoveryMs = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(kMinRequestIntervalMs));
    uint32_t now = nowMs();
    uint32_t answer = lastAnswerMs;
    bool slow = answer == 0 || now - answer > kEcuSilentMs;
    if (groupPending) settleGroupCheck(now, groupSentMs, !slow, groupFailures);
    portENTER_CRITICAL(&requestMux);
    bool queued = requestCount > 0;
    portEXIT_CRITICAL(&requestMux);
    clientWantsData = queued || watchedPidsUnfiltered() > 0;
    uint8_t st = busState;
    if (st != bus::kProbing && st != bus::kReady || !clientWantsData) {
      statWatched = 0;
      continue;  // the bus task decides; nothing goes on the bus unasked
    }
    int n = watchedPids(watched);
    if (n > 0 && slow != statSlowPoll)
      netLog.printf(slow ? "[obd] no answers, polling slowly\n" : "[obd] answers, polling at full rate\n");
    statSlowPoll = slow;
    statWatched = n;

    ObdRequest r;
    uint8_t dMode, dPid;
    bool discovering = nextDiscoveryRequest(dMode, dPid);
    if (discovering && now - lastDiscoveryMs >= (slow ? kSlowPollMs : kDiscoveryIntervalMs)) {
      // Given up only while the ECUs answer other requests.
      if (!slow && ++discoveryAttempts > kDiscoveryAttempts) {
        discoveryAttempts = 0;
        netLog.printf("[obd] no answer to %02X %02X, discovery step skipped\n", dMode, dPid);
        giveUpDiscoveryStep(dMode, dPid);
      } else {
        sendRequest(dMode, &dPid, 1);
      }
      lastDiscoveryMs = now;
      lastPollMs = now;
    } else if (popRequest(r)) {
      sendRequest(r.mode, r.pids, r.count);
    } else if (n > 0 && (!slow || now - lastPollMs >= kSlowPollMs)) {
      for (int i = 0; i < n; i++) pids[i] = watched[i].pid;  // all mode 01
      int max = groupState == kGroupOff ? 1 : obd::kMaxPidsPerRequest;
      uint8_t group[obd::kMaxPidsPerRequest];
      int count = obd::nextPidGroup(pids, n, next % n, max, group);
      next = (next + count) % n;
      if (count >= 2 && groupState == kGroupUnknown && !groupPending) {
        groupBestAnswer = 0;
        groupPending = true;
        groupSentMs = now;
      }
      sendRequest(obd::kModeCurrentData, group, count);
      lastPollMs = now;
    }
  }
}

void captureTask(void*) {
  QueuedFrame q;
  twai_message_t msg;
  for (;;) {
    if (!can::receive(msg, 100)) continue;
    q.rxUs = esp_timer_get_time();
    statRx++;
    if (obd::isResponseId(msg.identifier, msg.extd)) lastAnswerMs = nowMs() | 1;
    recordDiscoveryAnswer(msg);
    maybeSendFlowControl(msg);
    checkGroupAnswer(msg);
    if (!anySubscriber()) {
      statNoSubscriber++;
      continue;
    }
    q.frame.id = msg.identifier;
    q.frame.extended = msg.extd;
    q.frame.rtr = msg.rtr;
    q.frame.dlc = msg.data_length_code;
    memcpy(q.frame.data, msg.data, sizeof(q.frame.data));
    if (xQueueSend(frameQueue, &q, 0) != pdTRUE) {
      statQueueFull++;
      dropCount++;
    }
  }
}

void senderTask(void*) {
  // Per slot, owned by this task: which subscription it is serving, its
  // next sequence number and the drop count its last packet reflected.
  struct Stream {
    uint32_t id = 0;
    uint16_t sequence = 0;
    uint32_t drops = 0;
  };
  Stream streams[kMaxSubscribers];
  Subscriber subs[kMaxSubscribers];
  QueuedFrame q;
  uint8_t packet[cmp::kMaxPacketSize];
  for (;;) {
    if (xQueueReceive(frameQueue, &q, portMAX_DELAY) != pdTRUE) continue;
    getSubscribers(subs);
    uint32_t drops = dropCount;
    for (int i = 0; i < kMaxSubscribers; i++) {
      if (!subs[i].active) continue;
      Stream& st = streams[i];
      if (st.id != subs[i].id) {  // new subscriber in this slot
        st.id = subs[i].id;
        st.sequence = 0;
        st.drops = drops;
      }

      uint8_t flags = cmp::kFlagInsync;
      if (st.drops != drops) flags |= cmp::kFlagOverflow;
      st.drops = drops;
      uint64_t ts = (uint64_t)(q.rxUs * 1000 + subs[i].offsetNs);
      size_t len = cmp::encodeCanPacket(kStream, st.sequence++, ts, flags, q.frame, packet);
      if (sendto(dataSocket, packet, len, 0, (sockaddr*)&subs[i].addr,
                 sizeof(subs[i].addr)) == (int)len) {
        statSent++;
      } else {
        statSendErr++;  // shows as a sequenceCounter gap on that client
      }
    }
  }
}

lsu::Status currentStatus() {
  twai_status_info_t st{};
  if (!can::status(st)) st.state = TWAI_STATE_STOPPED;
  lsu::Status s;
  s.canState = st.state;
  s.bitrateKbps = can::bitrate();
  s.canRx = statRx;
  s.sent = statSent;
  s.queueFull = statQueueFull;
  s.sendErrors = statSendErr;
  s.busErrors = st.bus_error_count;
  s.rxMissed = st.rx_missed_count;
  s.rxOverrun = st.rx_overrun_count;
  s.uptimeS = esp_timer_get_time() / 1000000;
  s.busState = busState;
  s.idBits = idBits;
  s.ecuCount = uint8_t(ecuCount());
  portENTER_CRITICAL(&discoMux);
  s.discovery = discoveryCounter;
  portEXIT_CRITICAL(&discoMux);
  return s;
}

void sendPids(const sockaddr_in& to) {
  lsu::EcuSupport list[lsu::kMaxEcus];
  int n = 0;
  uint16_t counter;
  portENTER_CRITICAL(&discoMux);
  for (int i = 0; i < lsu::kMaxEcus; i++) {
    if (!ecuSeen[i]) continue;
    list[n].id = ecus[i].id;
    memcpy(list[n].mode01, ecus[i].mode01, sizeof(list[n].mode01));
    list[n].mode09 = ecus[i].mode09;
    n++;
  }
  counter = discoveryCounter;
  portEXIT_CRITICAL(&discoMux);
  uint8_t buf[lsu::kPidsMaxSize];
  size_t len = lsu::encodePids(counter, list, n, buf);
  sendto(controlSocket, buf, len, 0, (const sockaddr*)&to, sizeof(to));
}

// Bus detection and the TWAI mode (SPEC.md §10, lsu_bus.h). Runs every
// 50 ms; judges kListenMs windows of frames and bus errors.
void busTask(void*) {
  const bool canAck = CAN_ACK;
  uint16_t kbps = 500;
  bool errorsAt500 = false;
  bool confirmed = false;  // bitrate proven by clean frames or an ECU answer
  uint32_t lastClientMs = 0;
  can::start(kbps, true);
  setBusState(bus::kListening, "listen-only at 500 kbit/s");
  uint32_t windowStart = nowMs();
  uint32_t rxAtStart = statRx;
  uint32_t errAtStart = 0;
  uint32_t txAtWindow = statObdRequests + statFlowControls;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(50));
    uint32_t now = nowMs();
    uint8_t st = busState;
    twai_status_info_t info{};
    can::status(info);
    uint32_t frames = statRx - rxAtStart;
    uint32_t errors = info.bus_error_count - errAtStart;
    auto newWindow = [&] {
      windowStart = now;
      rxAtStart = statRx;
      errAtStart = info.bus_error_count;
      txAtWindow = statObdRequests + statFlowControls;
    };
    auto restart = [&](uint16_t k, bool listen) {
      kbps = k;
      can::start(kbps, listen);
      can::status(info);
      info.bus_error_count = 0;  // counters reset by the restart
      newWindow();
    };

    if (st == bus::kUnsupported || st == bus::kTxErrors) continue;  // until restart
    if (clientWantsData) lastClientMs = now;

    if (st == bus::kListening || st == bus::kSilent) {
      if (now - windowStart < bus::kListenMs) {
        // A client wants data on a silent bus: probe at 500 kbit/s.
        if (st == bus::kSilent && clientWantsData && canAck) {
          restart(500, false);
          setBusState(bus::kProbing, "a client wants data, probing 01 00 at 500 kbit/s");
        }
        continue;
      }
      bus::Verdict v = bus::judgeListen(frames, errors);
      if (v == bus::kClean) {
        confirmed = true;
        if (canAck) restart(kbps, false);
        else newWindow();
        char why[48];
        snprintf(why, sizeof(why), "clean frames at %u kbit/s", kbps);
        setBusState(bus::kConfirmed, why);
      } else if (v == bus::kErrors) {
        if (kbps == 500) {
          errorsAt500 = true;
          restart(250, true);
          setBusState(bus::kListening, "errors at 500 kbit/s, listen-only at 250");
        } else if (errorsAt500) {
          restart(500, true);
          setBusState(bus::kUnsupported, "errors at 500 and 250 kbit/s (CAN-FD?), passive until restart");
        } else {
          restart(500, true);
          setBusState(bus::kListening, "errors at 250 kbit/s, listen-only at 500");
        }
      } else {  // quiet
        if (kbps != 500) restart(500, true);
        else newWindow();
        errorsAt500 = false;
        setBusState(bus::kSilent, "no traffic yet, listen-only at 500 kbit/s");
      }
      continue;
    }

    if (st == bus::kConfirmed) {
      if (clientWantsData && canAck) setBusState(bus::kProbing, "a client wants data, probing 01 00");
      if (now - windowStart >= bus::kListenMs) newWindow();
      continue;
    }

    // Probing / ready: normal mode, we may transmit.
    if (st == bus::kProbing && lastAnswerMs != 0 && now - lastAnswerMs < kEcuSilentMs) {
      confirmed = true;
      idBits = 11;
      setBusState(bus::kReady, "an ECU answered, discovery");
    }
    if (!confirmed) {
      // 500 kbit/s only assumed on a silent bus. In normal mode a wrong
      // bitrate makes this node send error frames even without our own
      // frames, so any errors, or the client leaving, mean listen-only
      // again and a new detection.
      if (errors >= 3) {
        restart(500, true);
        setBusState(bus::kListening, "bus errors at an unconfirmed bitrate, listen-only again");
        continue;
      }
      if (now - lastClientMs > lsu::kWatchTimeoutMs) {
        restart(500, true);
        setBusState(bus::kSilent, "no client any more, listen-only at 500 kbit/s");
        continue;
      }
    }
    // Too many bus errors right after our own frames: listen-only for good.
    bool transmitted = statObdRequests + statFlowControls != txAtWindow;
    if (transmitted && errors >= bus::kTxErrorLimit) {
      restart(kbps, true);
      setBusState(bus::kTxErrors, "bus errors after our requests, listen-only until restart");
      continue;
    }
    if (now - windowStart >= bus::kTxErrorWindowMs) newWindow();
  }
}

void sendStatus(const sockaddr_in& to) {
  uint8_t buf[lsu::kStatusSize];
  lsu::encodeStatus(currentStatus(), buf);
  sendto(controlSocket, buf, sizeof(buf), 0, (const sockaddr*)&to, sizeof(to));
}

void controlTask(void*) {
  uint8_t buf[64];  // largest message: WATCH, lsu::kWatchMaxSize (37)
  for (;;) {
    sockaddr_in from{};
    socklen_t fromLen = sizeof(from);
    int n = recvfrom(controlSocket, buf, sizeof(buf), 0, (sockaddr*)&from, &fromLen);
    int64_t nowUs = esp_timer_get_time();
    char ip[16];

    uint64_t laptopNs;
    uint8_t mode, pids[lsu::kMaxRequestPids];
    int pidCount;
    lsu::WatchEntry watch[lsu::kMaxWatch];
    int watchCount;
    if (n > 0 && lsu::isQueryPids(buf, n)) {
      if (isSubscriber(from)) sendPids(from);
    } else if (n > 0 && lsu::decodeWatch(buf, n, watch, watchCount)) {
      handleWatch(from, watch, watchCount);
    } else if (n > 0 && lsu::decodeRequest(buf, n, mode, pids, pidCount)) {
      uint8_t reply[lsu::kRequestResultSize];
      lsu::encodeRequestResult(mode, pids[0], handleRequest(from, mode, pids, pidCount), reply);
      sendto(controlSocket, reply, sizeof(reply), 0, (sockaddr*)&from, sizeof(from));
    } else if (n > 0 && lsu::decodeSubscribe(buf, n, laptopNs) && !otaInProgress) {
      portENTER_CRITICAL(&subMux);
      int slot = findSubscriber(from);
      bool isNew = slot < 0;
      for (int i = 0; i < kMaxSubscribers && slot < 0; i++)
        if (!subscribers[i].active) slot = i;
      if (slot >= 0) {
        Subscriber& s = subscribers[slot];
        if (isNew) {
          s.active = true;
          s.id = nextSubscriberId++;
          s.addr = from;
          s.watchCount = 0;
        }
        s.offsetNs = (int64_t)laptopNs - nowUs * 1000;
        s.lastSeenUs = nowUs;
      }
      portEXIT_CRITICAL(&subMux);
      inet_ntoa_r(from.sin_addr, ip, sizeof(ip));
      if (slot < 0) {
        netLog.printf("[sub] %s:%u ignored, all %d slots taken\n", ip, ntohs(from.sin_port),
                      kMaxSubscribers);
      } else {
        if (isNew) netLog.printf("[sub] subscriber %s:%u\n", ip, ntohs(from.sin_port));
        sendStatus(from);
      }
    } else if (n > 0 && lsu::isUnsubscribe(buf, n)) {
      portENTER_CRITICAL(&subMux);
      int slot = findSubscriber(from);
      if (slot >= 0) subscribers[slot].active = false;
      portEXIT_CRITICAL(&subMux);
      if (slot >= 0) {
        inet_ntoa_r(from.sin_addr, ip, sizeof(ip));
        netLog.printf("[sub] %s:%u unsubscribed\n", ip, ntohs(from.sin_port));
      }
    }

    for (int i = 0; i < kMaxSubscribers; i++) {
      portENTER_CRITICAL(&subMux);
      Subscriber& s = subscribers[i];
      bool expired = s.active && nowUs - s.lastSeenUs > (int64_t)kSubscriberTimeoutMs * 1000;
      if (expired) s.active = false;
      sockaddr_in addr = s.addr;
      portEXIT_CRITICAL(&subMux);
      if (expired) {
        inet_ntoa_r(addr.sin_addr, ip, sizeof(ip));
        netLog.printf("[sub] %s:%u timed out\n", ip, ntohs(addr.sin_port));
      }
    }
  }
}

void logStats() {
  lsu::Status st = currentStatus();
  Subscriber subs[kMaxSubscribers];
  getSubscribers(subs);
  char list[kMaxSubscribers * 16 + 1] = "";
  for (int i = 0; i < kMaxSubscribers; i++) {
    if (!subs[i].active) continue;
    char ip[16];
    inet_ntoa_r(subs[i].addr.sin_addr, ip, sizeof(ip));
    if (list[0]) strcat(list, ",");
    strcat(list, ip);
  }
  const char* ip = list[0] ? list : "-";
  netLog.printf(
      "[stats] can=%s rx=%lu no_sub=%lu q_full=%lu sent=%lu send_err=%lu | "
      "twai missed=%lu overrun=%lu bus_err=%lu | obd req=%lu busy=%lu fc=%lu tx_err=%lu "
      "watch=%d%s group=%s | bus=%s %ukbit ecus=%d disc=%u | "
      "sub=%s\n",
      lsu::canStateName(st.canState), (unsigned long)st.canRx,
      (unsigned long)statNoSubscriber, (unsigned long)st.queueFull,
      (unsigned long)st.sent, (unsigned long)st.sendErrors,
      (unsigned long)st.rxMissed, (unsigned long)st.rxOverrun,
      (unsigned long)st.busErrors, (unsigned long)statObdRequests, (unsigned long)statObdBusy,
      (unsigned long)statFlowControls, (unsigned long)statTxErr, statWatched,
      statWatched ? (statSlowPoll ? " slow" : " fast") : "", groupStateName(groupState),
      bus::stateName(st.busState), st.bitrateKbps, st.ecuCount, st.discovery, ip);
}

// Since we transmit, the controller can end up bus-off (e.g. requests with
// no other node to ACK them). Recover, then restart once it has.
void checkBusOff() { can::recoverIfBusOff(); }

// LsuWifi follows the board between networks (e.g. home router -> phone
// hotspot) but logs only to USB; report each change on the TCP log too.
void logNetworkChanges() {
  static bool wasAp = false, wasConnected = false;
  static IPAddress lastIp;
  bool ap = LsuWifi.isApMode(), connected = LsuWifi.isConnected();
  IPAddress ip = LsuWifi.ip();
  if (ap == wasAp && connected == wasConnected && ip == lastIp) return;
  if (ap)
    netLog.printf("[net] AP mode, IP %s\n", ip.toString().c_str());
  else if (connected)
    netLog.printf("[net] connected to '%s', IP %s\n", LsuWifi.ssid().c_str(), ip.toString().c_str());
  else
    netLog.printf("[net] lost '%s'\n", LsuWifi.ssid().c_str());
  wasAp = ap;
  wasConnected = connected;
  lastIp = ip;
}

void startOta() {
  ArduinoOTA.setHostname(kOtaHostname);
#ifdef OTA_PASSWORD
  ArduinoOTA.setPassword(OTA_PASSWORD);
#endif
  ArduinoOTA.onStart([] {
    // Free the WiFi link for the upload: drop the subscribers and ignore new
    // SUBSCRIBEs until the board restarts.
    otaInProgress = true;
    portENTER_CRITICAL(&subMux);
    for (Subscriber& s : subscribers) s.active = false;
    portEXIT_CRITICAL(&subMux);
    netLog.print("[ota] update started, streaming stopped\n");
  });
  ArduinoOTA.onEnd([] { netLog.print("[ota] update done, restarting\n"); });
  ArduinoOTA.onError([](ota_error_t e) {
    netLog.printf("[ota] error %u\n", e);
    otaInProgress = false;
  });
  ArduinoOTA.begin();
}

}  // namespace

void setup() {
  Serial.begin(115200);
  netLog.printf("[boot] lsu-cmp, reset reason %d\n", (int)esp_reset_reason());
  frameQueue = xQueueCreate(kFrameQueueLen, sizeof(QueuedFrame));

  LsuWifi.begin();  // blocks until connected or the AP is up
  netLog.printf("[net] %s, IP %s, UDP data port %u, control port %u\n",
                LsuWifi.isApMode() ? "AP mode" : "station mode",
                LsuWifi.ip().toString().c_str(), kDataPort, kControlPort);
  netLog.begin(kLogTcpPort);
  startOta();  // before the socket, so a bind failure can't block updates

  if (!openSockets()) return;
  xTaskCreate(busTask, "bus", 3072, nullptr, 5, nullptr);
  xTaskCreate(captureTask, "capture", 3072, nullptr, 5, nullptr);
  xTaskCreate(senderTask, "sender", 4096, nullptr, 4, nullptr);
  xTaskCreate(requestTask, "requests", 3072, nullptr, 4, nullptr);
  xTaskCreate(controlTask, "control", 4096, nullptr, 3, nullptr);
}

void loop() {
  LsuWifi.loop();
  logNetworkChanges();
  ArduinoOTA.handle();
  netLog.loop();
  static uint32_t lastStats = 0;
  if (millis() - lastStats >= kStatsIntervalMs) {
    lastStats = millis();
    logStats();
  }
  static uint32_t lastBusCheck = 0;
  if (CAN_ACK && millis() - lastBusCheck >= 100) {
    lastBusCheck = millis();
    checkBusOff();
  }
  delay(2);
}
