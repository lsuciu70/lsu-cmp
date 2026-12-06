#include "cmp_subscriber.h"

#include <arpa/inet.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>

namespace {

int64_t monoMs() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

uint64_t unixNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

}  // namespace

CmpSubscriber::CmpSubscriber(Callbacks callbacks) : CmpSubscriber(std::move(callbacks), Options{}) {}

CmpSubscriber::CmpSubscriber(Callbacks callbacks, Options options)
    : _cb(std::move(callbacks)), _opt(options) {}

CmpSubscriber::~CmpSubscriber() { close(); }

bool CmpSubscriber::open(const std::string& host, uint16_t controlPort, std::string* error) {
  close();
  addrinfo hints{};
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_DGRAM;
  addrinfo* addr = nullptr;
  if (int err = getaddrinfo(host.c_str(), std::to_string(controlPort).c_str(), &hints, &addr)) {
    if (error) *error = "cannot resolve " + host + ": " + gai_strerror(err);
    return false;
  }
  // Not connect()ed: CMP comes from the data port, everything else from
  // the control port. receive() keeps only packets from the ESP32's IP.
  const sockaddr_in* esp = (const sockaddr_in*)addr->ai_addr;
  _espIp = esp->sin_addr.s_addr;
  _controlPort = esp->sin_port;
  freeaddrinfo(addr);
  _sock = socket(AF_INET, SOCK_DGRAM, 0);
  // Bind now, so the port is known before the first send (addresses()).
  sockaddr_in any{};
  any.sin_family = AF_INET;
  if (_sock < 0 || bind(_sock, (sockaddr*)&any, sizeof(any)) < 0) {
    if (error) *error = std::string("socket: ") + strerror(errno);
    close();
    return false;
  }

  _nextSubscribeMs = 0;
  _lastStatusMs = monoMs();
  _reachable = true;
  _hasStatus = false;
  _haveSeq = false;
  _pidsDiscovery = -1;
  _pidsQueriedMs = 0;
  _counters = {};
  return true;
}

void CmpSubscriber::close() {
  if (_sock < 0) return;
  sendToEsp(lsu::kMagicUnsubscribe, lsu::kUnsubscribeSize);
  ::close(_sock);
  _sock = -1;
}

bool CmpSubscriber::poll(int timeoutMs) {
  if (_sock < 0) return false;
  int64_t now = monoMs();
  if (now >= _nextSubscribeMs) sendSubscribe(now);

  // Wake up in time for the next SUBSCRIBE even with a long timeout.
  int untilSubscribe = int(_nextSubscribeMs - now);
  int wait = timeoutMs < untilSubscribe ? timeoutMs : untilSubscribe;
  pollfd pfd = {_sock, POLLIN, 0};
  if (::poll(&pfd, 1, wait < 0 ? 0 : wait) > 0) receive();

  checkTimeout(monoMs());
  return true;
}

bool CmpSubscriber::sendRequest(uint8_t mode, uint8_t pid) {
  return sendRequest(mode, &pid, 1);
}

bool CmpSubscriber::sendRequest(uint8_t mode, const uint8_t* pids, int count) {
  if (_sock < 0) return false;
  uint8_t msg[5 + lsu::kMaxRequestPids];
  return sendToEsp(msg, lsu::encodeRequest(mode, pids, count, msg));
}

bool CmpSubscriber::sendWatch(const lsu::WatchEntry* entries, int count) {
  if (_sock < 0) return false;
  uint8_t msg[lsu::kWatchMaxSize];
  return sendToEsp(msg, lsu::encodeWatch(entries, count, msg));
}

bool CmpSubscriber::addresses(uint32_t& localIp, uint16_t& localPort, uint32_t& espIp) const {
  sockaddr_in local{};
  socklen_t len = sizeof(local);
  if (_sock < 0 || getsockname(_sock, (sockaddr*)&local, &len) < 0) return false;
  localPort = ntohs(local.sin_port);
  espIp = ntohl(_espIp);
  // The unconnected socket is bound to 0.0.0.0: ask the routing table which
  // local address reaches the ESP32 (connect() on UDP sends nothing).
  int probe = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in esp{};
  esp.sin_family = AF_INET;
  esp.sin_addr.s_addr = _espIp;
  esp.sin_port = _controlPort;
  bool ok = probe >= 0 && connect(probe, (sockaddr*)&esp, sizeof(esp)) == 0 &&
            getsockname(probe, (sockaddr*)&local, &len) == 0;
  if (probe >= 0) ::close(probe);
  if (!ok) return false;
  localIp = ntohl(local.sin_addr.s_addr);
  return true;
}

bool CmpSubscriber::sendToEsp(const uint8_t* data, size_t size) {
  sockaddr_in esp{};
  esp.sin_family = AF_INET;
  esp.sin_addr.s_addr = _espIp;
  esp.sin_port = _controlPort;
  return sendto(_sock, data, size, 0, (sockaddr*)&esp, sizeof(esp)) == ssize_t(size);
}

void CmpSubscriber::sendSubscribe(int64_t nowMs) {
  uint8_t msg[lsu::kSubscribeSize];
  lsu::encodeSubscribe(unixNs(), msg);
  // Failures (e.g. network down) show up as onUnreachable.
  sendToEsp(msg, sizeof(msg));
  _nextSubscribeMs = nowMs + _opt.subscribeIntervalMs;
}

void CmpSubscriber::receive() {
  // Drain everything queued, so a burst of frames is handled in one poll().
  uint8_t buf[2048];
  for (;;) {
    sockaddr_in from{};
    socklen_t fromLen = sizeof(from);
    ssize_t n = recvfrom(_sock, buf, sizeof(buf), MSG_DONTWAIT, (sockaddr*)&from, &fromLen);
    if (n < 0) return;  // EAGAIN
    if (from.sin_addr.s_addr != _espIp) continue;  // not from the ESP32
    handlePacket(buf, size_t(n), ntohs(from.sin_port));
  }
}

void CmpSubscriber::handlePacket(const uint8_t* data, size_t size, uint16_t srcPort) {
  if (_cb.onPacket) _cb.onPacket(data, size, srcPort);
  uint8_t mode, pid, result;
  if (lsu::decodeRequestResult(data, size, mode, pid, result)) {
    if (_cb.onRequestResult) _cb.onRequestResult(mode, pid, result);
    return;
  }
  uint16_t discovery;
  lsu::EcuSupport ecus[lsu::kMaxEcus];
  int ecuCount;
  if (lsu::decodePids(data, size, discovery, ecus, ecuCount)) {
    _pidsDiscovery = discovery;
    if (_cb.onPids) _cb.onPids(ecus, ecuCount);
    return;
  }
  if (lsu::isStatus(data, size)) {
    lsu::Status st;
    if (!lsu::decodeStatus(data, size, st)) {
      _counters.unknown++;
      if (_cb.onUnknownPacket) _cb.onUnknownPacket(data, size);
      return;
    }
    _lastStatusMs = monoMs();
    _lastStatus = st;
    _hasStatus = true;
    if (!_reachable) {
      _reachable = true;
      if (_cb.onReachable) _cb.onReachable();
    }
    if (_cb.onStatus) _cb.onStatus(st);
    // New supported PIDs on the board (version 2 STATUS): ask, at most once
    // a second until they arrive.
    int64_t now = monoMs();
    if (st.busState != lsu::kStateUnknown && st.ecuCount > 0 && st.discovery != _pidsDiscovery &&
        now - _pidsQueriedMs >= 1000) {
      sendToEsp(lsu::kMagicQueryPids, 4);
      _pidsQueriedMs = now;
    }
    return;
  }

  cmp::DecodedCanPacket pkt;
  if (!cmp::decodeCanPacket(data, size, pkt)) {
    _counters.unknown++;
    if (_cb.onUnknownPacket) _cb.onUnknownPacket(data, size);
    return;
  }
  if (_haveSeq && pkt.sequenceCounter != _expectedSeq) {
    unsigned lost = uint16_t(pkt.sequenceCounter - _expectedSeq);
    _counters.lost += lost;
    if (_cb.onGap) _cb.onGap(lost);
  }
  _haveSeq = true;
  _expectedSeq = pkt.sequenceCounter + 1;
  _counters.frames++;
  if (_cb.onFrame) _cb.onFrame(pkt);
}

void CmpSubscriber::checkTimeout(int64_t nowMs) {
  if (_reachable && nowMs - _lastStatusMs >= _opt.statusTimeoutMs) {
    _reachable = false;
    if (_cb.onUnreachable) _cb.onUnreachable();
  }
}
