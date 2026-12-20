#include "SecureClient.h"

#include <Logging.h>
#include <Network.h>

// wolfSSL is only pulled in when explicitly enabled. This keeps the default SDK
// build free of the wolfSSL dependency while leaving a single, well-defined
// integration point for the TLS 1.3 transport.
#if defined(FREEINK_NET_WOLFSSL)
#include <wolfssl/ssl.h>
#include <wolfssl/error-ssl.h>
#include <wolfssl/wolfcrypt/error-crypt.h>
#include <wolfssl/wolfcrypt/wolfmath.h>
#if defined(FREEINK_WOLFSSL_RETAIN_INPUT_BUFFER)
#include <wolfssl/internal.h>
#include <atomic>
#endif
#endif

namespace freeink {

bool SecureClient::tls13Available() {
#if defined(FREEINK_NET_WOLFSSL)
  return true;
#else
  return false;
#endif
}

SecureClient::~SecureClient() { stop(); }

void SecureClient::setCACert(const char* rootCA) {
  _rootCA = rootCA;
  _insecure = false;
}
void SecureClient::setInsecure() { _insecure = true; }

#if defined(FREEINK_NET_WOLFSSL)

namespace {
#if defined(FREEINK_WOLFSSL_RETAIN_INPUT_BUFFER)
// Admission only, never an allocator hook or a buffer loan. One connection
// reserves proactively; others retain their existing on-demand allocation path.
std::atomic<SecureClient*> recordReservationOwner{nullptr};
constexpr int kFullRecordCapacity = (1 << 14) + 256 + 64;
#endif

// Bridge wolfSSL's I/O to the underlying WiFiClient transport.
int wcSend(WOLFSSL* /*ssl*/, char* buf, int sz, void* ctx) {
  auto* t = static_cast<WiFiClient*>(ctx);
  const int n = t->write(reinterpret_cast<const uint8_t*>(buf), sz);
  if (n <= 0) {
    // A dead transport must surface as CONN_CLOSE: mapping it to WANT_WRITE
    // makes the handshake spin until the deadline instead of failing fast.
    if (!t->connected()) return WOLFSSL_CBIO_ERR_CONN_CLOSE;
    return WOLFSSL_CBIO_ERR_WANT_WRITE;
  }
  return n;
}
int wcRecv(WOLFSSL* /*ssl*/, char* buf, int sz, void* ctx) {
  auto* t = static_cast<WiFiClient*>(ctx);
  if (!t->connected() && t->available() == 0) return WOLFSSL_CBIO_ERR_CONN_CLOSE;
  if (t->available() == 0) return WOLFSSL_CBIO_ERR_WANT_READ;
  const int n = t->read(reinterpret_cast<uint8_t*>(buf), sz);
  if (n <= 0) return WOLFSSL_CBIO_ERR_WANT_READ;
  return n;
}

// One resumable session (TLS 1.3 ticket or TLS 1.2 session ID) for the last
// host:port. OPDS browsing hits one server again and again; resuming skips
// the certificate exchange and verify on every request after the first. A
// connection takes the session out of the slot, so two concurrent connections
// never share one; the one that closes last puts its session back.
struct ResumeSlot {
  WOLFSSL_SESSION* session = nullptr;
  uint16_t port = 0;
  char host[64] = {};
};
ResumeSlot resumeSlot;
portMUX_TYPE resumeMux = portMUX_INITIALIZER_UNLOCKED;

WOLFSSL_SESSION* takeResumable(const char* host, const uint16_t port) {
  WOLFSSL_SESSION* session = nullptr;
  taskENTER_CRITICAL(&resumeMux);
  if (resumeSlot.session && resumeSlot.port == port && strcmp(resumeSlot.host, host) == 0) {
    session = resumeSlot.session;
    resumeSlot.session = nullptr;
  }
  taskEXIT_CRITICAL(&resumeMux);
  return session;
}

void putResumable(WOLFSSL_SESSION* session, const char* host, const uint16_t port) {
  taskENTER_CRITICAL(&resumeMux);
  WOLFSSL_SESSION* old = resumeSlot.session;
  resumeSlot.session = session;
  resumeSlot.port = port;
  strlcpy(resumeSlot.host, host, sizeof(resumeSlot.host));
  taskEXIT_CRITICAL(&resumeMux);
  if (old) wolfSSL_SESSION_free(old);  // outside the critical section: it frees heap
}

bool isWantIo(const int err) {
  // Only the wolfSSL_get_error() codes. The WOLFSSL_CBIO_ERR_* callback return
  // codes never come out of wolfSSL_get_error and collide with fatal wolfCrypt
  // errors (MP_MEM is -2 == WOLFSSL_CBIO_ERR_WANT_READ); matching them here made
  // an out-of-memory handshake spin until the deadline instead of failing fast.
  return err == WOLFSSL_ERROR_WANT_READ || err == WOLFSSL_ERROR_WANT_WRITE;
}

bool isOutOfMemory(const int err) {
  // wolfSSL reports a failed allocation inside RSA math as MP_EXPTMOD_E.
  if (err == MEMORY_E || err == MP_MEM || err == MP_EXPTMOD_E) return true;
  // PEER_KEY_ERROR also means a bad server key. Decoding an RSA key allocates
  // blocks of about 9KB, so blame memory only when such a block may not fit.
  constexpr uint32_t kKeyDecodeBlock = 16 * 1024;
  // malloc can place it in PSRAM, so that heap counts too (0 without PSRAM).
  return err == PEER_KEY_ERROR && ESP.getMaxAllocHeap() < kKeyDecodeBlock && ESP.getMaxAllocPsram() < kKeyDecodeBlock;
}
}  // namespace

int SecureClient::connectWithMethod(const char* host, uint16_t port, void* method, const char* label) {
#if defined(FREEINK_WOLFSSL_DEBUG)
  // Routes wolfSSL's internal trace through wolfSSL_Arduino_Serial_Print (the
  // application provides that hook). Shows exactly where a handshake stalls.
  static bool debugEnabled = false;
  if (!debugEnabled) {
    wolfSSL_Debugging_ON();
    debugEnabled = true;
  }
#endif
  const uint32_t started = millis();
  stop();
  const uint32_t timeoutMs = getTimeout();
  if (abortRequested()) return 0;
  _transport.setConnectionTimeout(timeoutMs);
  _tcpConnected = false;
  if (!_transport.connect(host, port)) {
    LOG_ERR("TLS", "TCP connect failed (%s): %s:%u", label, host, port);
    return 0;
  }
  _tcpConnected = true;
  if (abortRequested()) {
    _transport.stop();
    return 0;
  }

  auto* ctx = wolfSSL_CTX_new(static_cast<WOLFSSL_METHOD*>(method));
  if (!ctx) {
    _outOfMemory = true;
    LOG_ERR("TLS", "CTX alloc failed (%s), free heap %u", label, (unsigned)ESP.getFreeHeap());
    _transport.stop();
    return 0;
  }
  _ctx = ctx;

  if (_insecure) {
    wolfSSL_CTX_set_verify(ctx, WOLFSSL_VERIFY_NONE, nullptr);
  } else if (_rootCA) {
    wolfSSL_CTX_load_verify_buffer(ctx, reinterpret_cast<const unsigned char*>(_rootCA),
                                   strlen(_rootCA), WOLFSSL_FILETYPE_PEM);
  }
  wolfSSL_SetIORecv(ctx, wcRecv);
  wolfSSL_SetIOSend(ctx, wcSend);

  auto* ssl = wolfSSL_new(ctx);
  if (!ssl) {
    _outOfMemory = true;
    LOG_ERR("TLS", "SSL alloc failed (%s), free heap %u", label, (unsigned)ESP.getFreeHeap());
    stop();
    return 0;
  }
  _ssl = ssl;
  wolfSSL_SetIOReadCtx(ssl, &_transport);
  wolfSSL_SetIOWriteCtx(ssl, &_transport);
  wolfSSL_UseSNI(ssl, WOLFSSL_SNI_HOST_NAME, host, strlen(host));
  // Chain verification alone accepts any certificate under the pinned root.
  if (!_insecure) wolfSSL_check_domain_name(ssl, host);
  const size_t hostLen = strlen(host);
  if (hostLen < sizeof(_host)) {
    memcpy(_host, host, hostLen + 1);
    _port = port;
    if (WOLFSSL_SESSION* resume = takeResumable(host, port)) {
      // ssl takes its own reference; a rejected or expired session just means
      // a full handshake.
      wolfSSL_set_session(ssl, resume);
      wolfSSL_SESSION_free(resume);
    }
  } else {
    _host[0] = '\0';
  }
#if defined(WOLFSSL_TLS13) && defined(HAVE_CURVE25519)
  // MEMFIX-PORT: pin the TLS 1.3 key_share to X25519. wolfSSL's default is a
  // P-256 share, generated with fast-math bignums that WOLFSSL_SMALL_STACK
  // heap-allocates at ~4KB apiece (FP_MAX_BITS-sized) -- at the free-heap
  // levels a reading session leaves (~45-50KB) that keygen fails with MP_MEM
  // and the ClientHello is never sent. Curve25519 uses fixed 32-byte field
  // arithmetic with no bignum temporaries. A server without X25519 answers
  // with a HelloRetryRequest and wolfSSL falls back to its group list.
  wolfSSL_UseKeyShare(ssl, WOLFSSL_ECC_X25519);
#endif
#ifdef HAVE_MAX_FRAGMENT
  // Ask the peer to cap TLS records at 2KB (RFC 6066 max_fragment_length).
  // wolfSSL sizes its receive buffer to each incoming record, so a default
  // 16KB record demands a ~17KB contiguous allocation per record -- measured
  // failing (MEMORY_E mid-download) at the ~20KB free heap a busy activity
  // leaves. With 2KB records the receive buffer stays trivial. Servers that
  // ignore the extension keep 16KB records and behave as before.
  wolfSSL_UseMaxFragment(ssl, WOLFSSL_MFL_2_11);
#endif

  // The recv callback is non-blocking (returns WANT_READ when no bytes are
  // buffered), so wolfSSL_connect must be retried across handshake round-trips
  // rather than called once.
  const uint32_t deadline = millis() + timeoutMs;
  int ret;
  while ((ret = wolfSSL_connect(ssl)) != WOLFSSL_SUCCESS) {
    const int err = wolfSSL_get_error(ssl, ret);
    if (!isWantIo(err)) {
      if (isOutOfMemory(err)) _outOfMemory = true;
      LOG_ERR("TLS", "wolfSSL_connect failed (%s): %d", label, err);
      stop();
      return 0;
    }
    if (abortRequested()) {
      LOG_INF("TLS", "handshake aborted by caller (%s)", label);
      stop();
      return 0;
    }
    if (static_cast<int32_t>(millis() - deadline) >= 0) {
      LOG_ERR("TLS", "handshake timeout (%s): last err %d, transport %s, free heap %u", label, err,
              _transport.connected() ? "up" : "down", (unsigned)ESP.getFreeHeap());
      stop();
      return 0;
    }
    delay(5);
  }
  _connected = true;
  _outOfMemory = false;  // the first attempt may have run out before this one succeeded
  _handshakeOk = true;
  LOG_DBG("TLS", "Handshake ok (%s): %s / %s in %lu ms resumed=%d", label, wolfSSL_get_version(ssl),
          wolfSSL_get_cipher(ssl), (unsigned long)(millis() - started), wolfSSL_session_reused(ssl));
  return 1;
}

void SecureClient::reserveFullRecord() {
#if defined(FREEINK_WOLFSSL_RETAIN_INPUT_BUFFER)
  auto* ssl = static_cast<WOLFSSL*>(_ssl);
  if (!_connected || !ssl) return;
#ifdef HAVE_MAX_FRAGMENT
  if (ssl->max_fragment < MAX_RECORD_SIZE) return;
#endif
  const auto& input = ssl->buffers.inputBuffer;
  // Do not relocate unread ciphertext or a buffer still referenced by plaintext.
  // Normal wolfSSL reads will consume it and grow on demand if necessary.
  if (input.bufferSize >= kFullRecordCapacity || input.length != input.idx ||
      ssl->buffers.clearOutputBuffer.length != 0) return;
  SecureClient* expected = nullptr;
  if (!recordReservationOwner.compare_exchange_strong(expected, this)) return;
  // ~16.7 KB is too large for a task stack or permanent DRAM. GrowInputBuffer
  // allocates through wolfSSL's own allocator and transfers ownership to ssl;
  // the consumer's retention patch reuses it until wolfSSL_free().
  if (GrowInputBuffer(ssl, kFullRecordCapacity, 0) != 0) {
    recordReservationOwner.store(nullptr);
    if (Serial) Serial.printf("[SecureClient] no full-record buffer, max block %u\n",
                              (unsigned)ESP.getMaxAllocHeap());
  }
#endif
}

bool SecureClient::abortRequested() {
  if (!_shouldAbort || !_shouldAbort()) return false;
  _aborted = true;
  return true;
}

int SecureClient::connect(const char* host, uint16_t port) {
  _aborted = false;
  _outOfMemory = false;
  _readFailed = false;
  stop();
  if (abortRequested() || !hostResolves(host)) return 0;
  // Negotiate the highest mutually supported version rather than pinning TLS 1.3:
  // self-hosted / Let's Encrypt nginx often tops out at TLS 1.2, and a 1.3-only
  // client fails those handshakes outright. v23 still selects 1.3 when the peer
  // offers it (WOLFSSL_TLS13 is enabled) and falls back to 1.2 otherwise.
  if (connectWithMethod(host, port, wolfSSLv23_client_method(), "auto")) return 1;
  // Only a failed handshake can be a TLS version problem; don't retry a dead host.
  if (_aborted || !_tcpConnected) return 0;

  // Some TLS 1.2-only servers are intolerant of a TLS 1.3-capable ClientHello
  // and abort with a fatal handshake_failure alert. Retry with an explicit
  // TLS 1.2 ClientHello before giving up.
  LOG_INF("TLS", "retrying with TLS 1.2-only handshake");
  return connectWithMethod(host, port, wolfTLSv1_2_client_method(), "tls1.2");
}

int SecureClient::connect(IPAddress ip, uint16_t port) {
  char host[16];
  snprintf(host, sizeof(host), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  return connect(host, port);
}

size_t SecureClient::write(const uint8_t* buf, size_t size) {
  if (!_connected) return 0;
  const int n = wolfSSL_write(static_cast<WOLFSSL*>(_ssl), buf, size);
  return n > 0 ? static_cast<size_t>(n) : 0;
}

int SecureClient::read(uint8_t* buf, size_t size) {
  if (!_connected) return -1;
  auto* ssl = static_cast<WOLFSSL*>(_ssl);
  const int n = wolfSSL_read(ssl, buf, size);
  if (n > 0) return n;

  const int err = wolfSSL_get_error(ssl, n);
  if (isWantIo(err)) return 0;
  // wolfSSL_read returns 0 for close_notify and for the transport closing
  // under us: both are how a close-delimited body ends, so neither counts as
  // a failed read.
  if (n == 0 || err == WOLFSSL_ERROR_ZERO_RETURN) {
    _connected = false;
    return 0;
  }
  if (isOutOfMemory(err)) _outOfMemory = true;
  // A mid-stream failure is invisible to callers (they just see the connection
  // die); the error code distinguishes an OOM (MEMORY_E -125) from a peer
  // drop or MAC failure.
  LOG_ERR("TLS", "read failed: %d, free heap %u, max block %u", err, (unsigned)ESP.getFreeHeap(),
          (unsigned)ESP.getMaxAllocHeap());
  _connected = false;
  _readFailed = true;
  return -1;
}

int SecureClient::available() {
  if (!_connected) return 0;
  return wolfSSL_pending(static_cast<WOLFSSL*>(_ssl)) + _transport.available();
}

void SecureClient::stop() {
  if (_ssl && _handshakeOk && !_readFailed && _host[0] != '\0') {
    // Taken at close so a TLS 1.3 ticket that arrived after the handshake is in it.
    auto* ssl = static_cast<WOLFSSL*>(_ssl);
    WOLFSSL_SESSION* session = wolfSSL_get1_session(ssl);
    if (session && wolfSSL_SessionIsSetup(session)) {
      putResumable(session, _host, _port);
    } else if (session) {
      wolfSSL_SESSION_free(session);
    }
  }
  _handshakeOk = false;
  if (_ssl) { wolfSSL_free(static_cast<WOLFSSL*>(_ssl)); _ssl = nullptr; }
#if defined(FREEINK_WOLFSSL_RETAIN_INPUT_BUFFER)
  // Release admission only after wolfSSL has freed its connection-owned memory.
  SecureClient* expected = this;
  recordReservationOwner.compare_exchange_strong(expected, nullptr);
#endif
  if (_ctx) { wolfSSL_CTX_free(static_cast<WOLFSSL_CTX*>(_ctx)); _ctx = nullptr; }
  _transport.stop();
  _connected = false;
}

uint8_t SecureClient::connected() { return _connected && _transport.connected(); }

#else  // !FREEINK_NET_WOLFSSL — inert stub so the SDK builds without wolfSSL.

int SecureClient::connect(const char* host, uint16_t port) {
  (void)host; (void)port;
  LOG_ERR("TLS", "TLS 1.3 unavailable: build with -DFREEINK_NET_WOLFSSL=1");
  return 0;
}
int SecureClient::connect(IPAddress ip, uint16_t port) { (void)ip; (void)port; return 0; }
size_t SecureClient::write(const uint8_t* buf, size_t size) { (void)buf; (void)size; return 0; }
int SecureClient::read(uint8_t* buf, size_t size) { (void)buf; (void)size; return -1; }
int SecureClient::available() { return 0; }
void SecureClient::stop() { _transport.stop(); _connected = false; }
uint8_t SecureClient::connected() { return 0; }

#endif

bool hostResolves(const char* host) {
  IPAddress ip;
  if (Network.hostByName(host, ip) == 1) return true;
  LOG_ERR("NET", "DNS lookup failed: %s", host);
  return false;
}

// --- transport-agnostic single-byte helpers (shared) ---
size_t SecureClient::write(uint8_t b) { return write(&b, 1); }
int SecureClient::read() {
  uint8_t b;
  return read(&b, 1) == 1 ? b : -1;
}
int SecureClient::peek() { return -1; }
void SecureClient::flush() {}

}  // namespace freeink
