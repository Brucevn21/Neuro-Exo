// Raw-ATT BLE client for the BeagleBone loop test (BlueZ kernel sockets, no D-Bus).
//   att_test rx  <nano-mac> <frames>        receive 50 Hz telemetry, report loss
//   att_test cmd <nano-mac> <hex frame>     one control frame, write with response
//   att_test tx  <peer-mac> <rate|0> <sec>  write-without-response control frames (0 = flat out)
//   att_test txr <peer-mac> <rate|0> <sec>  same, but write with response (waits for each ACK)
//   att_test sweep <peer-mac> <from Hz> <to Hz> <sec/step> <stop loss %> <first seq> [step Hz] [nr]
//       fixed-clock stream on one connection, rate += step Hz (default 1) each step.
//       Default: write with response; ATT allows one outstanding request, so a slot whose previous
//       write is still un-ACKed is dropped (lost). "nr": write without response (link layer still
//       ACKs/retransmits); a slot whose send would block (controller queue full) is dropped.
// Build: g++ -O2 -std=c++17 -o att_test att_test.cpp
#include <endian.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

// Kernel Bluetooth socket ABI (libbluetooth-dev is not installed on the BBB).
#define BTPROTO_L2CAP 0
#define BDADDR_LE_PUBLIC 0x01
#define BDADDR_LE_RANDOM 0x02
#define htobs(x) htole16(x)
struct bdaddr_t { uint8_t b[6]; } __attribute__((packed));
struct sockaddr_l2 {
  sa_family_t l2_family;
  unsigned short l2_psm;
  bdaddr_t l2_bdaddr;
  unsigned short l2_cid;
  uint8_t l2_bdaddr_type;
};
static void str2ba(const char* s, bdaddr_t* a) {  // "AA:BB:.." -> little-endian bytes
  for (int i = 5; i >= 0; --i, s += 3) a->b[i] = uint8_t(strtoul(s, nullptr, 16));
}

static int sock = -1;

static uint8_t crc8(const uint8_t* d, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; ++i) {
    c ^= d[i];
    for (int b = 0; b < 8; ++b) c = (c & 0x80) ? uint8_t((c << 1) ^ 0x07) : uint8_t(c << 1);
  }
  return c;
}

static double now() {
  timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec + t.tv_nsec / 1e9;
}

static void connectTo(const char* mac) {
  // Retry: the previous link can still be tearing down (EINPROGRESS / EBUSY).
  for (int attempt = 0; attempt < 8; ++attempt) {
    if (attempt) sleep(1);
    uint8_t type = attempt % 4 == 3 ? BDADDR_LE_RANDOM : BDADDR_LE_PUBLIC;
    sock = socket(AF_BLUETOOTH, SOCK_SEQPACKET, BTPROTO_L2CAP);
    sockaddr_l2 a{};
    a.l2_family = AF_BLUETOOTH;
    a.l2_cid = htobs(4);  // ATT fixed channel
    a.l2_bdaddr_type = BDADDR_LE_PUBLIC;
    bind(sock, (sockaddr*)&a, sizeof(a));
    timeval ctmo{25, 0};  // bounds connect() and later blocking writes
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &ctmo, sizeof(ctmo));
    str2ba(mac, &a.l2_bdaddr);
    a.l2_bdaddr_type = type;
    if (connect(sock, (sockaddr*)&a, sizeof(a)) == 0) return;
    close(sock);
  }
  perror("connect");
  exit(1);
}

// Reads one PDU; answers any server->client request with "not supported" so the
// peer's ATT transaction never times out. Returns length, 0 on timeout.
static int readPdu(uint8_t* buf, int timeoutMs) {
  for (;;) {
    pollfd p{sock, POLLIN, 0};
    if (poll(&p, 1, timeoutMs) <= 0) return 0;
    int n = read(sock, buf, 512);
    if (n <= 0) { fprintf(stderr, "link lost\n"); exit(1); }
    uint8_t op = buf[0];
    if (op == 0x1D) { uint8_t c = 0x1E; write(sock, &c, 1); continue; }  // indication -> confirm
    // Requests are even opcodes without the command bit; responses to ours are odd.
    if (!(op & 0x40) && (op & 1) == 0 && op != 0x1E) {
      uint8_t e[5] = {0x01, op, 0, 0, 0x06};
      write(sock, e, 5);
      continue;
    }
    return n;
  }
}

// Value handle of the characteristic with 16-bit UUID `uuid`.
// Retried because a peer whose GATT database just changed (the laptop) can
// answer the first discovery with an error.
static uint16_t findChar(uint16_t uuid) {
  uint8_t buf[512];
  for (int attempt = 0; attempt < 4; ++attempt) {
  if (attempt) usleep(300000);
  uint16_t start = 1;
  while (start) {
    uint8_t req[7] = {0x08, uint8_t(start), uint8_t(start >> 8), 0xFF, 0xFF, 0x03, 0x28};
    write(sock, req, 7);
    int n;
    do n = readPdu(buf, 5000); while (n > 0 && buf[0] != 0x09 && buf[0] != 0x01);
    if (n <= 0 || buf[0] != 0x09) break;
    int len = buf[1];
    for (int i = 2; i + len <= n; i += len) {
      uint16_t h = buf[i] | buf[i + 1] << 8, vh = buf[i + 3] | buf[i + 4] << 8;
      if (len == 7 && (buf[i + 5] | buf[i + 6] << 8) == uuid) return vh;
      start = h + 1;
    }
  }
  }
  fprintf(stderr, "characteristic %04X not found\n", uuid);
  exit(1);
}

// The laptop peripheral asks for 50 ms after connecting; as central, set 7.5 ms back.
// Returns a shell prefix that puts this link's handle in $h.
static std::string fastInterval(const char* peer) {
  char mac[18];
  snprintf(mac, sizeof(mac), "%s", peer);
  std::string handle = std::string("h=$(hcitool con | grep -i ") + mac +
      " | sed -n 's/.*handle \\([0-9]*\\).*/\\1/p'); [ -n \"$h\" ] && ";
  if (system((handle + "hcitool lecup --handle $h --min 6 --max 6 --latency 0 --timeout 200").c_str()) != 0)
    fprintf(stderr, "warning: connection update failed\n");
  usleep(500000);
  return handle;
}

static void writeReq(uint16_t h, const uint8_t* v, int n) {
  uint8_t pdu[32] = {0x12, uint8_t(h), uint8_t(h >> 8)};
  memcpy(pdu + 3, v, n);
  write(sock, pdu, 3 + n);
  uint8_t buf[512];
  int r;
  do r = readPdu(buf, 5000); while (r > 0 && buf[0] != 0x13 && buf[0] != 0x01);
  if (r <= 0 || buf[0] != 0x13) { fprintf(stderr, "write to handle %u failed\n", h); exit(1); }
}

int main(int argc, char** argv) {
  if (argc < 4) { fprintf(stderr, "see usage at top of att_test.cpp\n"); return 2; }
  const char* mode = argv[1];
  connectTo(argv[2]);

  if (!strcmp(mode, "rx")) {
    int expected = atoi(argv[3]);
    uint16_t tel = findChar(0x2A57);
    uint8_t on[2] = {1, 0};
    writeReq(tel + 1, on, 2);  // CCCD follows the value handle on ArduinoBLE
    std::vector<bool> seen(expected + 1);
    int unique = 0, dup = 0, bad = 0, maxSeq = 0;
    double first = 0, last = 0;
    uint8_t buf[512];
    while (maxSeq < expected) {
      int n = readPdu(buf, first ? 3000 : 15000);
      if (!n) break;  // stream ended
      if (buf[0] != 0x1B || (buf[1] | buf[2] << 8) != tel) continue;
      const uint8_t* f = buf + 3;
      int len = n - 3;
      if (len != 12 || f[0] != 2 || f[1] != 0x11 || f[2] != 7 || f[11] != 3 || crc8(f + 1, 9) != f[10]) { ++bad; continue; }
      int seq = int16_t(f[3] << 8 | f[4]);
      last = now();
      if (!first) first = last;
      if (seq < 1 || seq > expected) { ++bad; continue; }
      if (seen[seq]) { ++dup; continue; }
      seen[seq] = true;
      ++unique;
      if (seq > maxSeq) maxSeq = seq;
    }
    double secs = last - first;
    printf("RX sent_by_nano=%d received=%d lost=%d loss_pct=%.3f dup=%d bad_crc=%d duration_s=%.2f rate_hz=%.2f\n",
           expected, unique, expected - unique, 100.0 * (expected - unique) / expected, dup, bad, secs,
           secs > 0 ? (unique - 1) / secs : 0.0);
  } else if (!strcmp(mode, "cmd")) {
    uint8_t v[32];
    int n = 0;
    for (const char* p = argv[3]; *p && n < 32; ) {
      if (*p == ' ') { ++p; continue; }
      v[n++] = uint8_t(strtoul(std::string(p, 2).c_str(), nullptr, 16));
      p += 2;
    }
    uint16_t cmd = findChar(0x2A56);
    double t0 = now();
    writeReq(cmd, v, n);
    printf("CMD wrote %d bytes to 2A56 (handle %u), write-response ACK in %.1f ms\n", n, cmd, (now() - t0) * 1000);
    usleep(300000);  // let the Nano print before the link drops
  } else if (!strcmp(mode, "sweep") && argc > 7) {
    int from = atoi(argv[3]), to = atoi(argv[4]);
    double stepS = atof(argv[5]), stopLoss = atof(argv[6]);
    unsigned seq = strtoul(argv[7], nullptr, 10);
    int stepHz = argc > 8 ? atoi(argv[8]) : 1;
    bool noResponse = argc > 9 && !strcmp(argv[9], "nr");
    uint16_t cmd = findChar(0x2A56);
    std::string handle = fastInterval(argv[2]);
    uint8_t rbuf[512];
    bool waiting = false;
    auto takeAck = [&](int timeoutMs) {  // true if an ACK (or ATT error) for our request arrived
      int n = readPdu(rbuf, timeoutMs);
      if (n > 0 && (rbuf[0] == 0x13 || rbuf[0] == 0x01)) { waiting = false; return rbuf[0] == 0x13; }
      return false;
    };
    for (int rate = from; rate <= to; rate += stepHz) {
      int slots = int(rate * stepS + 0.5), sent = 0, acked = 0, missed = 0;
      unsigned firstSeq = seq;
      double t0 = now();
      for (int k = 0; k < slots; ++k, ++seq) {
        double slot = t0 + double(k) / rate;
        for (double w; waiting && (w = slot - now()) > 0;) acked += takeAck(int(w * 1000) + 1);
        while (now() < slot) usleep(200);
        if (waiting) acked += takeAck(0);
        if (waiting) { ++missed; continue; }  // previous write not ACKed yet: this slot is lost
        uint8_t body[6] = {0x10, 4, 2, 0, uint8_t(seq >> 8), uint8_t(seq)};  // Neutral, angle = seq
        uint8_t pdu[12] = {uint8_t(noResponse ? 0x52 : 0x12), uint8_t(cmd), uint8_t(cmd >> 8), 2};
        memcpy(pdu + 4, body, 6);
        pdu[10] = crc8(body, 6);
        pdu[11] = 3;
        if (noResponse) {
          if (send(sock, pdu, 12, MSG_DONTWAIT) == 12) { ++sent; ++acked; continue; }
          if (errno == EAGAIN || errno == EWOULDBLOCK) { ++missed; continue; }  // queue full: slot lost
          perror("send");
          return 1;
        }
        if (write(sock, pdu, 12) != 12) { perror("write"); return 1; }
        ++sent;
        waiting = true;
      }
      if (noResponse) usleep(300000);  // let queued packets reach the peer before it is counted
      for (double end = now() + 2; waiting && now() < end;) acked += takeAck(100);
      if (waiting) { fprintf(stderr, "link stalled at %d Hz (no write response)\n", rate); return 1; }
      double loss = 100.0 * (slots - acked) / slots;
      printf("STEP rate=%d slots=%d sent=%d acked=%d missed=%d first_seq=%u last_seq=%u loss_pct=%.2f\n",
             rate, slots, sent, acked, missed, firstSeq, seq - 1, loss);
      fflush(stdout);
      if (loss >= stopLoss) break;
    }
    system((handle + "hcitool ledc $h").c_str());
  } else if (!strcmp(mode, "tx") || !strcmp(mode, "txr")) {
    bool withResponse = !strcmp(mode, "txr");
    double rate = atof(argv[3]), secs = argc > 4 ? atof(argv[4]) : 5;
    uint16_t cmd = findChar(0x2A56);
    std::string handle = fastInterval(argv[2]);
    timeval tmo{3, 0};  // a stalled link reports instead of hanging
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tmo, sizeof(tmo));
    int sent = 0, acked = 0;
    uint8_t rbuf[512];
    double t0 = now(), next = t0;
    while (now() - t0 < secs && sent < 32767) {
      ++sent;
      uint8_t body[6] = {0x10, 4, 2, 0, uint8_t(sent >> 8), uint8_t(sent)};  // Neutral, angle = seq
      uint8_t pdu[12] = {uint8_t(withResponse ? 0x12 : 0x52), uint8_t(cmd), uint8_t(cmd >> 8), 2};
      memcpy(pdu + 4, body, 6);
      pdu[10] = crc8(body, 6);
      pdu[11] = 3;
      if (write(sock, pdu, 12) != 12) { perror("write"); system((handle + "hcitool ledc $h").c_str()); return 1; }
      if (withResponse) {
        int r;
        do r = readPdu(rbuf, 3000); while (r > 0 && rbuf[0] != 0x13 && rbuf[0] != 0x01);
        if (r <= 0) { fprintf(stderr, "write response timed out\n"); break; }
        if (rbuf[0] == 0x13) ++acked;
      }
      if (rate > 0) {
        next += 1.0 / rate;
        double wait = next - now();
        if (wait > 0) usleep(useconds_t(wait * 1e6));
      }
    }
    double el = now() - t0;
    printf("TX sent=%d elapsed_s=%.3f achieved_hz=%.1f", sent, el, sent / el);
    if (withResponse) printf(" acked=%d", acked);
    printf("\n");
    fflush(stdout);
    usleep(1500000);  // keep the link up so queued packets drain before close
    // Drop the link so the next run starts fresh (reusing it stalled after a second update).
    system((handle + "hcitool ledc $h").c_str());
  }
  close(sock);
  return 0;
}
