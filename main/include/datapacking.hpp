#pragma once

/*
 * 这个头文件只负责“主控/调试工具 -> 视觉模块”的旧式调试命令帧。
 * 视觉模块发给电控的识别结果，在 main.cpp 中直接组成
 * AA + 类别 + 信息 + 0D 的四字节帧，不经过本文件的 CRC 打包。
 * 修改比赛输出协议时，请改 main.cpp，不要只改这里。
 */

#include <stdint.h>
#include <string.h>

#define FRAME_HDR0      0xAA
#define FRAME_HDR1      0x55
#define FRAME_TAIL      0x0D
#define FRAME_ESC       0x1B

#define FRAME_MAX_PLEN  255u                 /* 长度字段为 1 字节 */
#define FRAME_RAW_MAX   (1u + FRAME_MAX_PLEN + 2u)              /* 258: len + payload + crc */
#define FRAME_ESC_MAX   (2u * FRAME_RAW_MAX)                    /* 516: 全部字节都转义 */
#define FRAME_MIN_LEN   (2u + 3u + 1u)                          /* 6:  头2 + len1+crc2 + 尾1，无数据且无转义 */
#define FRAME_MAX_LEN   (2u + FRAME_ESC_MAX + 1u)               /* 519 */
#define UNPACK_ERR      ((uint16_t)0xFFFF)                      /* 失败哨兵；合法长度仅 0..255 */

/* =========================================================
 *   CRC16-IBM/Modbus（原 crc16_ccitt 名不副实，已更名）
 *   初值 0xFFFF，多项式 0xA001，按位反射
 *   注意：这不是 CCITT（0x1021 非反射）
 * ========================================================= */
static uint16_t crc16_modbus(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;

    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001u)
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            else
                crc = (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

/* =========================================================
 *   转义：AA->1B A1, 55->1B 56, 0D->1B 0E, 1B->1B 1B
 * ========================================================= */
static uint16_t escape_data(const uint8_t *data, uint16_t len,
                            uint8_t *out, uint16_t out_cap)
{
    uint16_t pos = 0;

    for (uint16_t i = 0; i < len; i++) {
        uint8_t b = data[i];
        uint8_t hi = 0;
        uint8_t lo = b;
        int need_esc = 1;

        switch (b) {
        case 0xAA: hi = FRAME_ESC; lo = 0xA1; break;
        case 0x55: hi = FRAME_ESC; lo = 0x56; break;
        case 0x0D: hi = FRAME_ESC; lo = 0x0E; break;
        case 0x1B: hi = FRAME_ESC; lo = 0x1B; break;
        default:   need_esc = 0; break;
        }

        if (need_esc) {
            if (pos + 2 > out_cap) return 0;     /* 容量不足，视为失败 */
            out[pos++] = hi;
            out[pos++] = lo;
        } else {
            if (pos + 1 > out_cap) return 0;
            out[pos++] = b;
        }
    }
    return pos;
}

/* =========================================================
 *   去转义：增加 out_cap；末尾孤立 0x1B 视为非法
 *   返回 0 表示失败（合法去转义结果至少含 len+crc = 3 字节，
 *   调用处再单独校验，故此处 0 作失败不歧义）
 * ========================================================= */
static uint16_t unescape_data(const uint8_t *data, uint16_t len,
                              uint8_t *out, uint16_t out_cap)
{
    uint16_t pos = 0;

    for (uint16_t i = 0; i < len; i++) {
        if (data[i] == FRAME_ESC) {
            if (i + 1 >= len) return 0;          /* 末尾孤立 ESC：非法 */

            uint8_t e = data[++i];
            uint8_t b;
            switch (e) {
            case 0xA1: b = 0xAA; break;
            case 0x56: b = 0x55; break;
            case 0x0E: b = 0x0D; break;
            case 0x1B: b = 0x1B; break;
            default:   return 0;                 /* 非法转义序列 */
            }

            if (pos >= out_cap) return 0;
            out[pos++] = b;
        } else {
            if (pos >= out_cap) return 0;
            out[pos++] = data[i];
        }
    }
    return pos;
}

/* =========================================================
 *   组帧：AA 55 | escaped(len + payload + crc16_le) | 0D
 *   payload ≤ 255；失败返回 0（成功帧长最小为 6，故 0 可作失败）
 *   frame 容量须 ≥ FRAME_MAX_LEN(519)
 * ========================================================= */
inline uint16_t pack_frame(const uint8_t *payload, uint16_t plen, uint8_t *frame)
{
    if (frame == NULL) return 0;
    if (payload == NULL && plen != 0) return 0;
    if (plen > FRAME_MAX_PLEN) return 0;

    uint8_t raw[FRAME_RAW_MAX];              /* 258 */
    uint16_t rpos = 0;

    raw[rpos++] = (uint8_t)plen;             /* 长度，1 字节 */
    if (plen != 0) {
        memcpy(&raw[rpos], payload, plen);
        rpos = (uint16_t)(rpos + plen);
    }

    /* CRC 覆盖 len+payload；低字节在前 */
    uint16_t crc = crc16_modbus(raw, rpos);
    raw[rpos++] = (uint8_t)(crc & 0xFFu);
    raw[rpos++] = (uint8_t)((crc >> 8) & 0xFFu);

    uint8_t escaped[FRAME_ESC_MAX];          /* 516 */
    uint16_t elen = escape_data(raw, rpos, escaped, FRAME_ESC_MAX);
    if (elen == 0) return 0;                 /* 理论上在 plen≤255 时不会发生，保留防御 */

    uint16_t fpos = 0;
    frame[fpos++] = FRAME_HDR0;
    frame[fpos++] = FRAME_HDR1;
    memcpy(&frame[fpos], escaped, elen);
    fpos = (uint16_t)(fpos + elen);
    frame[fpos++] = FRAME_TAIL;

    return fpos;
}

/* =========================================================
 *   解帧
 *   成功：返回业务数据长度 0..255（空数据返回 0）
 *   失败：返回 UNPACK_ERR(0xFFFF)
 *   out 容量须 ≥ 255
 * ========================================================= */
inline uint16_t unpack_frame(const uint8_t *frame, uint16_t flen, uint8_t *out)
{
    if (frame == NULL || out == NULL) return UNPACK_ERR;
    if (flen < FRAME_MIN_LEN || flen > FRAME_MAX_LEN) return UNPACK_ERR;
    if (frame[0] != FRAME_HDR0 || frame[1] != FRAME_HDR1 || frame[flen - 1] != FRAME_TAIL)
        return UNPACK_ERR;

    /* 去掉头 2 字节与尾 1 字节后去转义；输出上限 FRAME_RAW_MAX 足够 */
    uint8_t raw[FRAME_RAW_MAX];              /* 258 */
    uint16_t rlen = unescape_data(frame + 2, (uint16_t)(flen - 3), raw, FRAME_RAW_MAX);
    if (rlen < 3) return UNPACK_ERR;         /* 至少 len(1) + crc(2) */

    uint8_t len = raw[0];
    if ((uint16_t)len + 3u != rlen) return UNPACK_ERR;

    uint16_t recv_crc = (uint16_t)(((uint16_t)raw[rlen - 1] << 8) | raw[rlen - 2]); /* 小端：低字节在前 */
    uint16_t calc_crc = crc16_modbus(raw, (uint16_t)(rlen - 2));
    if (recv_crc != calc_crc) return UNPACK_ERR;

    if (len != 0) {
        memcpy(out, &raw[1], len);
    }
    return len;
}
