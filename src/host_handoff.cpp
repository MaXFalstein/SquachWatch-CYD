#include "host_handoff.h"
#include "sig27_crc.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

namespace Handoff {
namespace {

void put16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}
void put32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}
uint16_t get16(const uint8_t* p) {
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}
uint32_t get32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

bool takeName(const uint8_t* p, uint16_t len, uint16_t* used, char* name, size_t nameCap) {
    if (!p || !used || !name || !nameCap || len < 1) return false;
    const uint8_t n = p[0];
    if ((uint16_t)n + 1u > len || n == 0 || (size_t)n + 1u > nameCap) return false;
    memcpy(name, p + 1, n);
    name[n] = 0;
    *used = (uint16_t)(n + 1u);
    return nameOk(name);
}

size_t errFrame(uint8_t* resp, size_t cap, uint8_t op, uint16_t seq, uint8_t code) {
    const uint8_t b = code;
    return encode(resp, cap, op, (uint8_t)(FL_RESP | FL_ERR), seq, &b, 1);
}

}  // namespace

size_t encode(uint8_t* dst, size_t cap, uint8_t op, uint8_t flags, uint16_t seq,
              const uint8_t* payload, uint16_t len) {
    if (!dst || len > PAY_MAX || cap < (size_t)len + 11) return 0;
    if (len && !payload) return 0;
    dst[0] = 'S';
    dst[1] = 'Q';
    dst[2] = VER;
    dst[3] = op;
    dst[4] = flags;
    put16(dst + 5, seq);
    put16(dst + 7, len);
    if (len) memcpy(dst + 9, payload, len);
    const uint16_t c = sig27Crc16(dst, (size_t)9 + len);
    put16(dst + 9 + len, c);
    return (size_t)len + 11;
}

bool decode(const uint8_t* frame, size_t n, uint8_t* op, uint8_t* flags, uint16_t* seq,
            const uint8_t** payload, uint16_t* len) {
    if (!frame || n < 11 || n > FRAME_MAX) return false;
    if (frame[0] != 'S' || frame[1] != 'Q' || frame[2] != VER) return false;
    const uint16_t L = get16(frame + 7);
    if (L > PAY_MAX || n != (size_t)L + 11) return false;
    const uint16_t got = get16(frame + 9 + L);
    const uint16_t want = sig27Crc16(frame, (size_t)9 + L);
    if (got != want) return false;
    if (op) *op = frame[3];
    if (flags) *flags = frame[4];
    if (seq) *seq = get16(frame + 5);
    if (len) *len = L;
    if (payload) *payload = L ? frame + 9 : nullptr;
    return true;
}

bool nameOk(const char* s) {
    if (!s || !s[0] || strcmp(s, ".") == 0 || strcmp(s, "..") == 0) return false;
    size_t n = 0;
    for (const char* p = s; *p; p++, n++) {
        if (n >= 64) return false;
        const char c = *p;
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                        (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-';
        if (!ok) return false;
    }
    return true;
}

bool handle(const uint8_t* req, size_t n, uint8_t* resp, size_t cap, size_t* respLen,
            const Catalog& cat, uint16_t maxPayload) {
    if (respLen) *respLen = 0;
    uint8_t op = 0, flags = 0;
    uint16_t seq = 0, len = 0;
    const uint8_t* pay = nullptr;
    if (!decode(req, n, &op, &flags, &seq, &pay, &len)) return false;
    if (!resp || !respLen) return false;
    if (maxPayload < 16) maxPayload = 16;
    if (maxPayload > PAY_MAX) maxPayload = PAY_MAX;

    if (op == OP_LIST) {
        uint16_t start = 0;
        if (len == 2 && pay) start = get16(pay);
        else if (len != 0) {
            *respLen = errFrame(resp, cap, op, seq, ERR_OP);
            return true;
        }
        uint8_t body[PAY_MAX];
        uint16_t used = 0;
        const int total = cat.count ? cat.count(cat.ctx) : 0;
        int i = start;
        bool more = false;
        for (; i < total; i++) {
            CatEntry e;
            memset(&e, 0, sizeof e);
            if (!cat.at || !cat.at(cat.ctx, i, &e)) break;
            const size_t nl = strlen(e.name);
            if (nl == 0 || nl > 64) continue;
            const uint16_t rec = (uint16_t)(1 + 4 + 4 + 1 + nl);
            if ((uint32_t)used + rec > maxPayload) { more = true; break; }
            body[used] = e.kind;
            put32(body + used + 1, e.size);
            put32(body + used + 5, e.mtime);
            body[used + 9] = (uint8_t)nl;
            memcpy(body + used + 10, e.name, nl);
            used = (uint16_t)(used + rec);
        }
        if (i < total) more = true;
        const uint8_t fl = (uint8_t)(FL_RESP | (more ? FL_MORE : 0));
        *respLen = encode(resp, cap, op, fl, seq, used ? body : nullptr, used);
        return true;
    }

    char name[65];
    uint16_t used = 0;
    if (op == OP_FETCH || op == OP_DELETE || op == OP_STREAM) {
        if (!takeName(pay, len, &used, name, sizeof name)) {
            *respLen = errFrame(resp, cap, op, seq, ERR_NAME);
            return true;
        }
    } else {
        *respLen = errFrame(resp, cap, op, seq, ERR_OP);
        return true;
    }

    if (op == OP_DELETE) {
        if (used != len) {
            *respLen = errFrame(resp, cap, op, seq, ERR_NAME);
            return true;
        }
        if (!cat.remove || !cat.remove(cat.ctx, name)) {
            *respLen = errFrame(resp, cap, op, seq, ERR_FILE);
            return true;
        }
        *respLen = encode(resp, cap, op, FL_RESP, seq, nullptr, 0);
        return true;
    }

    CatEntry ent;
    memset(&ent, 0, sizeof ent);
    bool found = false;
    const int total = cat.count ? cat.count(cat.ctx) : 0;
    for (int i = 0; i < total; i++) {
        CatEntry e;
        if (!cat.at || !cat.at(cat.ctx, i, &e)) break;
        if (strcmp(e.name, name) == 0) { ent = e; found = true; break; }
    }
    if (!found) {
        *respLen = errFrame(resp, cap, op, seq, ERR_FILE);
        return true;
    }

    if (op == OP_FETCH) {
        uint8_t body[PAY_MAX];
        body[0] = ent.kind;
        put32(body + 1, ent.size);
        put32(body + 5, ent.mtime);
        const uint16_t room = (uint16_t)(maxPayload > 11 ? maxPayload - 11 : 0);
        uint16_t nread = 0;
        bool more = false;
        if (ent.size > 0 && room > 0 && ent.size <= room && cat.read) {
            const int got = cat.read(cat.ctx, name, 0, body + 11, room);
            if (got < 0) {
                *respLen = errFrame(resp, cap, op, seq, ERR_FILE);
                return true;
            }
            nread = (uint16_t)got;
            more = (uint32_t)nread < ent.size;
        } else if (ent.size > room) {
            more = true;
        }
        put16(body + 9, nread);
        const uint8_t fl = (uint8_t)(FL_RESP | (more ? FL_MORE : 0));
        *respLen = encode(resp, cap, op, fl, seq, body, (uint16_t)(11 + nread));
        return true;
    }

    // STREAM
    if (len < used + 6) {
        *respLen = errFrame(resp, cap, op, seq, ERR_OP);
        return true;
    }
    const uint32_t offset = get32(pay + used);
    uint16_t want = get16(pay + used + 4);
    if (offset > ent.size) {
        *respLen = errFrame(resp, cap, op, seq, ERR_RANGE);
        return true;
    }
    const uint16_t room = (uint16_t)(maxPayload > 6 ? maxPayload - 6 : 0);
    if (want > room) want = room;
    const uint32_t remain = ent.size - offset;
    if (want > remain) want = (uint16_t)remain;
    uint8_t body[PAY_MAX];
    put32(body, offset);
    int got = 0;
    if (want && cat.read) got = cat.read(cat.ctx, name, offset, body + 6, want);
    if (got < 0) {
        *respLen = errFrame(resp, cap, op, seq, ERR_FILE);
        return true;
    }
    put16(body + 4, (uint16_t)got);
    const bool more = (uint32_t)offset + (uint32_t)got < ent.size;
    const uint8_t fl = (uint8_t)(FL_RESP | (more ? FL_MORE : 0));
    *respLen = encode(resp, cap, op, fl, seq, body, (uint16_t)(6 + got));
    return true;
}

MemCatalog::MemCatalog() {
    memset(_s, 0, sizeof _s);
}
MemCatalog::~MemCatalog() {
    for (int i = 0; i < kSlots; i++) free(_s[i].data);
}

Handoff::MemCatalog::Slot* MemCatalog::find(const char* name) {
    if (!name) return nullptr;
    for (int i = 0; i < kSlots; i++) {
        if (_s[i].used && strcmp(_s[i].e.name, name) == 0) return &_s[i];
    }
    return nullptr;
}

bool MemCatalog::append(const char* name, uint8_t kind, const uint8_t* data, size_t n, uint32_t mtime) {
    if (!nameOk(name) || (n && !data)) return false;
    Slot* s = find(name);
    if (!s) {
        for (int i = 0; i < kSlots; i++) if (!_s[i].used) { s = &_s[i]; break; }
        if (!s) return false;
        memset(s, 0, sizeof *s);
        snprintf(s->e.name, sizeof s->e.name, "%s", name);
        s->e.kind = kind;
        s->data = (uint8_t*)malloc(kBytes);
        if (!s->data) return false;
        s->used = true;
    }
    if ((uint64_t)s->e.size + n > kBytes) return false;
    if (n) memcpy(s->data + s->e.size, data, n);
    s->e.size += (uint32_t)n;
    if (mtime) s->e.mtime = mtime;
    return true;
}

int MemCatalog::count() const {
    int n = 0;
    for (int i = 0; i < kSlots; i++) if (_s[i].used) n++;
    return n;
}

int MemCatalog::countFn(void* ctx) { return ((MemCatalog*)ctx)->count(); }

bool MemCatalog::atFn(void* ctx, int index, CatEntry* out) {
    MemCatalog* m = (MemCatalog*)ctx;
    int seen = 0;
    for (int i = 0; i < kSlots; i++) {
        if (!m->_s[i].used) continue;
        if (seen == index) { *out = m->_s[i].e; return true; }
        seen++;
    }
    return false;
}

int MemCatalog::readFn(void* ctx, const char* name, uint32_t offset, uint8_t* dst, uint16_t max) {
    Slot* s = ((MemCatalog*)ctx)->find(name);
    if (!s || !s->data) return -1;
    if (offset > s->e.size) return -1;
    uint32_t n = s->e.size - offset;
    if (n > max) n = max;
    if (n && dst) memcpy(dst, s->data + offset, n);
    return (int)n;
}

bool MemCatalog::removeFn(void* ctx, const char* name) {
    MemCatalog* m = (MemCatalog*)ctx;
    Slot* s = m->find(name);
    if (!s) return false;
    free(s->data);
    memset(s, 0, sizeof *s);
    return true;
}

void MemCatalog::bind(Catalog& out) {
    out.ctx = this;
    out.count = countFn;
    out.at = atFn;
    out.read = readFn;
    out.remove = removeFn;
}

bool Parser::feed(uint8_t b) {
    if (_need && _have >= _need) reset();
    if (_have == 0) {
        if (b != 'S') return false;
        _buf[0] = b;
        _have = 1;
        _need = 0;
        return false;
    }
    if (_have >= FRAME_MAX) { reset(); return feed(b); }
    _buf[_have++] = b;
    if (_have == 2 && _buf[1] != 'Q') {
        const uint8_t keep = _buf[1];
        reset();
        if (keep == 'S') return feed(keep);
        return false;
    }
    if (_have == 9) {
        if (_buf[2] != VER) { reset(); return false; }
        const uint16_t L = (uint16_t)(_buf[7] | ((uint16_t)_buf[8] << 8));
        if (L > PAY_MAX) { reset(); return false; }
        _need = (uint16_t)(L + 11);
    }
    if (!_need || _have < _need) return false;
    uint8_t op, flags;
    uint16_t seq, len;
    const uint8_t* pay;
    const bool ok = decode(_buf, _need, &op, &flags, &seq, &pay, &len);
    (void)op; (void)flags; (void)seq; (void)pay; (void)len;
    if (!ok) { reset(); return false; }
    return true;
}

}  // namespace Handoff
