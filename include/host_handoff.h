// SquachWatch-CYD — Sailfish host handoff.
//
// The SM8975 phone (Sailfish OS) pulls captures off the pod over a UART,
// or over USB if that flag is on. Same bytes either way. List, fetch,
// delete, stream. The catalog is a handful of function pointers so the
// tests can use a RAM catalog and the pod can use the microSD card.
//
// Frame, little-endian lengths and CRC:
//   0..1   magic  'S' 'Q'
//   2      VER    0x01
//   3      OP
//   4      FLAGS  bit0 response, bit1 error, bit2 more follows
//   5..6   SEQ    echoed by the response
//   7..8   LEN    payload length
//   9      PAYLOAD[LEN]
//   9+LEN  CRC16-CCITT-FALSE over bytes [0, 9+LEN), low byte first
//
// OP
//   1 LIST     request: empty, or uint16 start index.
//              response: records of
//                uint8 kind, uint32 size, uint32 mtime, uint8 namelen, name
//              FLAGS.more when another LIST from the next index would
//              return more.
//   2 FETCH    request: uint8 namelen, name.
//              response: uint8 kind, uint32 size, uint32 mtime, uint16 n, data[n]
//              When the file is larger than the chunk, n is 0 and more is
//              set: the phone streams it.
//   3 DELETE   request: uint8 namelen, name. response: empty, or an error.
//   4 STREAM   request: uint8 namelen, name, uint32 offset, uint16 max.
//              response: uint32 offset, uint16 n, data[n], more if bytes remain.
//
// An error response has FLAGS error set and a one-byte code:
//   1 bad CRC is not answered (the frame is dropped)
//   2 unknown op
//   3 bad name (empty, too long, or not [A-Za-z0-9._-])
//   4 no such file
//   5 offset past the end
//
// Names are a single path component. The pod stores them under /sig27/
// and will not follow a slash.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace Handoff {

static const uint8_t VER = 0x01;
static const uint8_t OP_LIST   = 1;
static const uint8_t OP_FETCH  = 2;
static const uint8_t OP_DELETE = 3;
static const uint8_t OP_STREAM = 4;

static const uint8_t FL_RESP = 1u << 0;
static const uint8_t FL_ERR  = 1u << 1;
static const uint8_t FL_MORE = 1u << 2;

static const uint8_t ERR_OP    = 2;
static const uint8_t ERR_NAME  = 3;
static const uint8_t ERR_FILE  = 4;
static const uint8_t ERR_RANGE = 5;

static const uint16_t PAY_MAX = 1024;
static const size_t   FRAME_MAX = 11 + PAY_MAX;

struct CatEntry {
    char     name[65];
    uint8_t  kind;
    uint32_t size;
    uint32_t mtime;
};

struct Catalog {
    void* ctx;
    int  (*count)(void* ctx);
    bool (*at)(void* ctx, int index, CatEntry* out);
    // Bytes copied, 0 at EOF, -1 if the name is not there.
    int  (*read)(void* ctx, const char* name, uint32_t offset, uint8_t* dst, uint16_t max);
    bool (*remove)(void* ctx, const char* name);
};

size_t encode(uint8_t* dst, size_t cap, uint8_t op, uint8_t flags, uint16_t seq,
              const uint8_t* payload, uint16_t len);
// False on a short buffer, bad magic, bad version, length mismatch or bad CRC.
bool decode(const uint8_t* frame, size_t n, uint8_t* op, uint8_t* flags, uint16_t* seq,
            const uint8_t** payload, uint16_t* len);

bool nameOk(const char* s);

// Writes one response frame into resp. False only when `req` is not a frame
// (no response is owed). `maxPayload` caps a LIST/FETCH/STREAM body so a
// test can force the more-flag without a huge file; the pod passes
// SIG27_HANDOFF_CHUNK.
bool handle(const uint8_t* req, size_t n, uint8_t* resp, size_t cap, size_t* respLen,
            const Catalog& cat, uint16_t maxPayload);

// RAM catalog for the tests, and for a pod whose card did not mount.
// Six files, 16 KB each. append grows a file; a new name takes a free slot.
class MemCatalog {
public:
    static const int      kSlots = 6;
    static const uint32_t kBytes = 16384;
    MemCatalog();
    ~MemCatalog();
    MemCatalog(const MemCatalog&) = delete;
    MemCatalog& operator=(const MemCatalog&) = delete;
    bool append(const char* name, uint8_t kind, const uint8_t* data, size_t n, uint32_t mtime);
    void bind(Catalog& out);
    int count() const;
private:
    struct Slot {
        CatEntry e;
        uint8_t* data;
        bool     used;
    };
    Slot _s[kSlots];
    static int  countFn(void* ctx);
    static bool atFn(void* ctx, int index, CatEntry* out);
    static int  readFn(void* ctx, const char* name, uint32_t offset, uint8_t* dst, uint16_t max);
    static bool removeFn(void* ctx, const char* name);
    Slot* find(const char* name);
};

class Parser {
public:
    bool feed(uint8_t b);
    const uint8_t* frame() const { return _buf; }
    size_t frameLen() const { return _need; }
    void reset() { _have = 0; _need = 0; }
private:
    uint8_t  _buf[FRAME_MAX];
    uint16_t _have = 0;
    uint16_t _need = 0;
};

}  // namespace Handoff
