#ifndef BYTE_CODEC_H
#define BYTE_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/*
 * [Layer 0 / 基础原语] 零拷贝小端序字节流读写游标与编解码器：
 * - 显式处理未对齐访存与边界长度校验；
 * - 强制内联确保常量偏移/容量在 -Oz 下完全常量折叠为零额外指令开销；
 * - 统一供协议层与存储兼容层使用，消除手写 "+20U / +36U" 魔数偏移。
 */

#if defined(__clang__) || defined(__GNUC__)
#define BYTE_CODEC_INLINE static inline __attribute__((always_inline))
#else
#define BYTE_CODEC_INLINE static inline
#endif

BYTE_CODEC_INLINE uint16_t ByteCodec_ReadU16Le(const uint8_t *p)
{
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
    uint16_t v = 0U;
    memcpy(&v, p, sizeof(v));
    return v;
#else
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
#endif
}

BYTE_CODEC_INLINE int16_t ByteCodec_ReadI16Le(const uint8_t *p)
{
    return (int16_t)ByteCodec_ReadU16Le(p);
}

BYTE_CODEC_INLINE uint32_t ByteCodec_ReadU32Le(const uint8_t *p)
{
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
    uint32_t v = 0U;
    memcpy(&v, p, sizeof(v));
    return v;
#else
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8U) | ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
#endif
}

BYTE_CODEC_INLINE int32_t ByteCodec_ReadI32Le(const uint8_t *p)
{
    return (int32_t)ByteCodec_ReadU32Le(p);
}

BYTE_CODEC_INLINE float ByteCodec_ReadF32Le(const uint8_t *p)
{
    uint32_t bits = ByteCodec_ReadU32Le(p);
    float value = 0.0f;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

BYTE_CODEC_INLINE void ByteCodec_WriteU16Le(uint8_t *p, uint16_t v)
{
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
    memcpy(p, &v, sizeof(v));
#else
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
#endif
}

BYTE_CODEC_INLINE void ByteCodec_WriteI16Le(uint8_t *p, int16_t v)
{
    ByteCodec_WriteU16Le(p, (uint16_t)v);
}

BYTE_CODEC_INLINE void ByteCodec_WriteU32Le(uint8_t *p, uint32_t v)
{
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
    memcpy(p, &v, sizeof(v));
#else
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
    p[2] = (uint8_t)((v >> 16U) & 0xFFU);
    p[3] = (uint8_t)((v >> 24U) & 0xFFU);
#endif
}

BYTE_CODEC_INLINE void ByteCodec_WriteI32Le(uint8_t *p, int32_t v)
{
    ByteCodec_WriteU32Le(p, (uint32_t)v);
}

BYTE_CODEC_INLINE void ByteCodec_WriteF32Le(uint8_t *p, float v)
{
    uint32_t bits = 0U;
    memcpy(&bits, &v, sizeof(bits));
    ByteCodec_WriteU32Le(p, bits);
}

typedef struct
{
    uint8_t *buf;
    size_t cap;
    size_t pos;
    bool overflow;
} ByteWriter;

typedef struct
{
    const uint8_t *buf;
    size_t len;
    size_t pos;
    bool underflow;
} ByteReader;

BYTE_CODEC_INLINE ByteWriter ByteWriter_Init(uint8_t *buf, size_t cap)
{
    ByteWriter w = {buf, cap, 0U, false};
    return w;
}

BYTE_CODEC_INLINE ByteReader ByteReader_Init(const uint8_t *buf, size_t len)
{
    ByteReader r = {buf, len, 0U, false};
    return r;
}

BYTE_CODEC_INLINE void ByteWriter_PutU8(ByteWriter *w, uint8_t v)
{
    if (w->pos + 1U > w->cap)
    {
        w->overflow = true;
        return;
    }
    w->buf[w->pos++] = v;
}

BYTE_CODEC_INLINE void ByteWriter_PutU16(ByteWriter *w, uint16_t v)
{
    if (w->pos + 2U > w->cap)
    {
        w->overflow = true;
        return;
    }
    ByteCodec_WriteU16Le(w->buf + w->pos, v);
    w->pos += 2U;
}

BYTE_CODEC_INLINE void ByteWriter_PutI16(ByteWriter *w, int16_t v)
{
    ByteWriter_PutU16(w, (uint16_t)v);
}

BYTE_CODEC_INLINE void ByteWriter_PutU32(ByteWriter *w, uint32_t v)
{
    if (w->pos + 4U > w->cap)
    {
        w->overflow = true;
        return;
    }
    ByteCodec_WriteU32Le(w->buf + w->pos, v);
    w->pos += 4U;
}

BYTE_CODEC_INLINE void ByteWriter_PutI32(ByteWriter *w, int32_t v)
{
    ByteWriter_PutU32(w, (uint32_t)v);
}

BYTE_CODEC_INLINE void ByteWriter_PutF32(ByteWriter *w, float v)
{
    if (w->pos + 4U > w->cap)
    {
        w->overflow = true;
        return;
    }
    ByteCodec_WriteF32Le(w->buf + w->pos, v);
    w->pos += 4U;
}

BYTE_CODEC_INLINE void ByteWriter_PutBytes(ByteWriter *w, const void *src, size_t n)
{
    if (w->pos + n > w->cap)
    {
        w->overflow = true;
        return;
    }
    if (n > 0U)
    {
        memcpy(w->buf + w->pos, src, n);
        w->pos += n;
    }
}

BYTE_CODEC_INLINE uint8_t ByteReader_GetU8(ByteReader *r)
{
    if (r->pos + 1U > r->len)
    {
        r->underflow = true;
        return 0U;
    }
    return r->buf[r->pos++];
}

BYTE_CODEC_INLINE uint16_t ByteReader_GetU16(ByteReader *r)
{
    if (r->pos + 2U > r->len)
    {
        r->underflow = true;
        return 0U;
    }
    uint16_t v = ByteCodec_ReadU16Le(r->buf + r->pos);
    r->pos += 2U;
    return v;
}

BYTE_CODEC_INLINE int16_t ByteReader_GetI16(ByteReader *r)
{
    return (int16_t)ByteReader_GetU16(r);
}

BYTE_CODEC_INLINE uint32_t ByteReader_GetU32(ByteReader *r)
{
    if (r->pos + 4U > r->len)
    {
        r->underflow = true;
        return 0U;
    }
    uint32_t v = ByteCodec_ReadU32Le(r->buf + r->pos);
    r->pos += 4U;
    return v;
}

BYTE_CODEC_INLINE int32_t ByteReader_GetI32(ByteReader *r)
{
    return (int32_t)ByteReader_GetU32(r);
}

BYTE_CODEC_INLINE float ByteReader_GetF32(ByteReader *r)
{
    if (r->pos + 4U > r->len)
    {
        r->underflow = true;
        return 0.0f;
    }
    float v = ByteCodec_ReadF32Le(r->buf + r->pos);
    r->pos += 4U;
    return v;
}

#endif /* BYTE_CODEC_H */
