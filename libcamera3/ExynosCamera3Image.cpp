/*
**
** Copyright 2026, The Android Open Source Project
**
** Licensed under the Apache License, Version 2.0 (the "License");
** you may not use this file except in compliance with the License.
** You may obtain a copy of the License at
**
**     http://www.apache.org/licenses/LICENSE-2.0
**
** Unless required by applicable law or agreed to in writing, software
** distributed under the License is distributed on an "AS IS" BASIS,
** WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
** See the License for the specific language governing permissions and
** limitations under the License.
*/

/*!
 * \file      ExynosCamera3Image.cpp
 * \brief     Frame copy, scaling and software JPEG encoding for the HAL 3.3 adapter
 *
 * The hardware JPEG path of the HAL 2.0 module does not work on this
 * platform any more, so stills are encoded here with libjpeg from the
 * module's full-resolution YUYV frame.
 */

//#define LOG_NDEBUG 0
#define LOG_TAG "ExynosCamera3Image"
#include <log/log.h>

#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <cutils/properties.h>

extern "C" {
#include <jpeglib.h>
}

#include "ExynosCamera3Image.h"

namespace android {

/*
 * The HAL 2.0 module's buffers are mapped uncached, where byte-by-byte
 * reads are very slow. Each source row is therefore copied once into
 * cached memory with memcpy(), and the per-pixel work reads from there.
 */
#define MAX_ROW_BYTES   (2560 * 2)

/* Plane copy with nearest-neighbour scaling. Used for preview, where
 * source and destination are normally the same size and this is a copy. */
void ExynosCamera3ScalePlane(const uint8_t *src, int srcStride, int srcW, int srcH,
                             uint8_t *dst, int dstStride, int dstW, int dstH)
{
    if (srcW == dstW && srcH == dstH) {
        for (int y = 0; y < dstH; y++)
            memcpy(dst + y * dstStride, src + y * srcStride, dstW);
        return;
    }
    if (srcW > MAX_ROW_BYTES)
        return;
    uint8_t row[MAX_ROW_BYTES];
    int *xmap = new int[dstW];
    for (int x = 0; x < dstW; x++)
        xmap[x] = x * srcW / dstW;
    int lastSy = -1;
    for (int y = 0; y < dstH; y++) {
        int sy = y * srcH / dstH;
        if (sy != lastSy) {
            memcpy(row, src + sy * srcStride, srcW);
            lastSy = sy;
        }
        uint8_t *d = dst + y * dstStride;
        for (int x = 0; x < dstW; x++)
            d[x] = row[xmap[x]];
    }
    delete[] xmap;
}

/* Interleaves two chroma planes into one (NV12 order: first, second). */
void ExynosCamera3InterleavePlanes(const uint8_t *srcA, const uint8_t *srcB, int srcStride,
                                   int srcW, int srcH, uint8_t *dst, int dstStride,
                                   int dstW, int dstH)
{
    if (srcW > MAX_ROW_BYTES)
        return;
    uint8_t rowA[MAX_ROW_BYTES], rowB[MAX_ROW_BYTES];
    uint8_t *out = new uint8_t[dstW * 2];
    int lastSy = -1;
    for (int y = 0; y < dstH; y++) {
        int sy = y * srcH / dstH;
        if (sy != lastSy) {
            memcpy(rowA, srcA + sy * srcStride, srcW);
            memcpy(rowB, srcB + sy * srcStride, srcW);
            lastSy = sy;
        }
        for (int x = 0; x < dstW; x++) {
            int sx = (srcW == dstW) ? x : x * srcW / dstW;
            out[x * 2] = rowA[sx];
            out[x * 2 + 1] = rowB[sx];
        }
        /* destination buffers are uncached too: write whole rows */
        memcpy(dst + y * dstStride, out, dstW * 2);
    }
    delete[] out;
}

/* ---- EXIF ------------------------------------------------------------- */

class ExifWriter {
public:
    ExifWriter(uint8_t *buf, size_t cap) : m_buf(buf), m_cap(cap), m_len(0), m_ok(true) {}
    void u8(uint8_t v) { if (m_len < m_cap) m_buf[m_len++] = v; else m_ok = false; }
    void u16(uint16_t v) { u8(v & 0xff); u8(v >> 8); }        /* little endian */
    void u32(uint32_t v) { u16(v & 0xffff); u16(v >> 16); }
    void bytes(const void *p, size_t n) { for (size_t i = 0; i < n; i++) u8(((const uint8_t *)p)[i]); }
    void put16(size_t at, uint16_t v) { if (at + 1 < m_cap) { m_buf[at] = v & 0xff; m_buf[at + 1] = v >> 8; } }
    void put32(size_t at, uint32_t v) { put16(at, v & 0xffff); put16(at + 2, v >> 16); }
    size_t len() const { return m_len; }
    bool ok() const { return m_ok; }
private:
    uint8_t *m_buf;
    size_t m_cap;
    size_t m_len;
    bool m_ok;
};

#define EXIF_TYPE_SHORT     (3)
#define EXIF_TYPE_LONG      (4)
#define EXIF_TYPE_ASCII     (2)
#define EXIF_TYPE_UNDEFINED (7)

typedef struct exif_entry {
    uint16_t    tag;
    uint16_t    type;
    uint32_t    count;
    const void *data;   /* for values longer than 4 bytes, or strings */
    uint32_t    value;  /* for SHORT and LONG */
} exif_entry_t;

/* Writes one IFD at the writer's current position (relative to the TIFF
 * header at tiffStart). Values longer than four bytes follow the IFD. */
static void writeIfd(ExifWriter &w, size_t tiffStart, const exif_entry_t *entries, int n,
                     size_t *pointerFixup, size_t *nextIfdFixup)
{
    size_t ifdStart = w.len();
    size_t dataStart = ifdStart + 2 + n * 12 + 4;
    size_t dataLen = 0;

    w.u16(n);
    for (int i = 0; i < n; i++) {
        const exif_entry_t &e = entries[i];
        w.u16(e.tag);
        w.u16(e.type);
        w.u32(e.count);
        size_t size = (e.type == EXIF_TYPE_SHORT) ? 2 * e.count :
                      (e.type == EXIF_TYPE_LONG) ? 4 * e.count : e.count;
        if (e.data == NULL) {
            if (e.type == EXIF_TYPE_SHORT) {
                w.u16(e.value);
                w.u16(0);
            } else {
                if (pointerFixup && e.tag == 0x8769)
                    *pointerFixup = w.len();
                w.u32(e.value);
            }
        } else if (size <= 4) {
            uint8_t v[4] = {0, 0, 0, 0};
            memcpy(v, e.data, size);
            w.bytes(v, 4);
        } else {
            w.u32(dataStart + dataLen - tiffStart);
            dataLen += (size + 1) & ~1;
        }
    }
    if (nextIfdFixup)
        *nextIfdFixup = w.len();
    w.u32(0);   /* no next IFD, unless patched later */
    for (int i = 0; i < n; i++) {
        const exif_entry_t &e = entries[i];
        size_t size = (e.type == EXIF_TYPE_SHORT) ? 2 * e.count :
                      (e.type == EXIF_TYPE_LONG) ? 4 * e.count : e.count;
        if (e.data != NULL && size > 4) {
            w.bytes(e.data, size);
            if (size & 1)
                w.u8(0);
        }
    }
}

/* Builds an APP1 EXIF payload (without the marker and length). */
static size_t buildExif(uint8_t *buf, size_t cap, int width, int height, int orientation,
                        const uint8_t *thumbnail, size_t thumbnailLen)
{
    ExifWriter w(buf, cap);
    char make[PROPERTY_VALUE_MAX], model[PROPERTY_VALUE_MAX], date[20];
    time_t now = time(NULL);
    struct tm tm;
    uint16_t exifOrientation;

    property_get("ro.product.manufacturer", make, "Samsung");
    property_get("ro.product.model", model, "Nexus 10");
    localtime_r(&now, &tm);
    strftime(date, sizeof(date), "%Y:%m:%d %H:%M:%S", &tm);

    switch (orientation) {
    case 90:  exifOrientation = 6; break;
    case 180: exifOrientation = 3; break;
    case 270: exifOrientation = 8; break;
    default:  exifOrientation = 1; break;
    }

    w.bytes("Exif\0\0", 6);
    size_t tiffStart = w.len();
    w.bytes("II", 2);
    w.u16(42);
    w.u32(8);

    size_t exifPointer = 0;
    const exif_entry_t ifd0[] = {
        { 0x010f, EXIF_TYPE_ASCII, (uint32_t)strlen(make) + 1, make, 0 },       /* Make */
        { 0x0110, EXIF_TYPE_ASCII, (uint32_t)strlen(model) + 1, model, 0 },     /* Model */
        { 0x0112, EXIF_TYPE_SHORT, 1, NULL, exifOrientation },                  /* Orientation */
        { 0x0132, EXIF_TYPE_ASCII, 20, date, 0 },                               /* DateTime */
        { 0x8769, EXIF_TYPE_LONG, 1, NULL, 0 },                                 /* ExifIFD */
    };
    size_t ifd1Pointer = 0;
    writeIfd(w, tiffStart, ifd0, sizeof(ifd0) / sizeof(ifd0[0]), &exifPointer, &ifd1Pointer);

    w.put32(exifPointer, w.len() - tiffStart);
    const exif_entry_t exifIfd[] = {
        { 0x9000, EXIF_TYPE_UNDEFINED, 4, "0220", 0 },                          /* ExifVersion */
        { 0x9003, EXIF_TYPE_ASCII, 20, date, 0 },                               /* DateTimeOriginal */
        { 0xa002, EXIF_TYPE_LONG, 1, NULL, (uint32_t)width },                   /* PixelXDimension */
        { 0xa003, EXIF_TYPE_LONG, 1, NULL, (uint32_t)height },                  /* PixelYDimension */
    };
    writeIfd(w, tiffStart, exifIfd, sizeof(exifIfd) / sizeof(exifIfd[0]), NULL, NULL);

    /* IFD1: the thumbnail, a small JPEG stored right after this IFD */
    if (thumbnail && thumbnailLen > 0) {
        w.put32(ifd1Pointer, w.len() - tiffStart);
        const int ifd1Entries = 3;
        uint32_t thumbnailOffset = w.len() + 2 + ifd1Entries * 12 + 4 - tiffStart;
        const exif_entry_t ifd1[ifd1Entries] = {
            { 0x0103, EXIF_TYPE_SHORT, 1, NULL, 6 },                            /* Compression: JPEG */
            { 0x0201, EXIF_TYPE_LONG, 1, NULL, thumbnailOffset },               /* JPEGInterchangeFormat */
            { 0x0202, EXIF_TYPE_LONG, 1, NULL, (uint32_t)thumbnailLen },        /* JPEGInterchangeFormatLength */
        };
        writeIfd(w, tiffStart, ifd1, ifd1Entries, NULL, NULL);
        w.bytes(thumbnail, thumbnailLen);
    }

    return w.ok() ? w.len() : 0;
}

/* ---- JPEG ------------------------------------------------------------- */

typedef struct jpeg_error_handler {
    struct jpeg_error_mgr   pub;
    jmp_buf                 jump;
} jpeg_error_handler_t;

static void jpegErrorExit(j_common_ptr cinfo)
{
    jpeg_error_handler_t *err = (jpeg_error_handler_t *)cinfo->err;
    char message[JMSG_LENGTH_MAX];
    (*cinfo->err->format_message)(cinfo, message);
    ALOGE("(%s): %s", __FUNCTION__, message);
    longjmp(err->jump, 1);
}

static void jpegOutputMessage(j_common_ptr /*cinfo*/)
{
}

static int encodeJpeg(const uint8_t *yuyv, int srcStride, int srcW, int srcH,
                      int dstW, int dstH, int quality, const uint8_t *app1, size_t app1Len,
                      uint8_t *out, size_t outCapacity, size_t *outSize)
{
    struct jpeg_compress_struct cinfo;
    jpeg_error_handler_t jerr;
    unsigned char *dest = out;
    unsigned long destSize = outCapacity;
    int paddedW = (dstW + 15) & ~15;
    uint8_t *rows = NULL;
    int *xmap = NULL;

    *outSize = 0;
    if (quality < 1 || quality > 100)
        quality = 95;

    rows = (uint8_t *)malloc(paddedW * 8 * 2);
    xmap = new int[paddedW];
    if (!rows || !xmap) {
        free(rows);
        delete[] xmap;
        return -1;
    }
    for (int x = 0; x < paddedW; x++) {
        int dx = (x < dstW) ? x : dstW - 1;
        xmap[x] = dx * srcW / dstW;
    }

    cinfo.err = jpeg_std_error(&jerr.pub);
    jerr.pub.error_exit = jpegErrorExit;
    jerr.pub.output_message = jpegOutputMessage;
    if (setjmp(jerr.jump)) {
        jpeg_destroy_compress(&cinfo);
        if (dest != out)
            free(dest);
        free(rows);
        delete[] xmap;
        return -1;
    }

    jpeg_create_compress(&cinfo);
    jpeg_mem_dest(&cinfo, &dest, &destSize);
    cinfo.image_width = dstW;
    cinfo.image_height = dstH;
    cinfo.input_components = 3;
    cinfo.in_color_space = JCS_YCbCr;
    jpeg_set_defaults(&cinfo);
    jpeg_set_quality(&cinfo, quality, TRUE);
    cinfo.write_JFIF_header = FALSE;
    cinfo.raw_data_in = TRUE;
    cinfo.dct_method = JDCT_IFAST;
    /* 4:2:2, as delivered by the sensor path */
    cinfo.comp_info[0].h_samp_factor = 2;
    cinfo.comp_info[0].v_samp_factor = 1;
    cinfo.comp_info[1].h_samp_factor = 1;
    cinfo.comp_info[1].v_samp_factor = 1;
    cinfo.comp_info[2].h_samp_factor = 1;
    cinfo.comp_info[2].v_samp_factor = 1;
    jpeg_start_compress(&cinfo, TRUE);

    if (app1 && app1Len > 0)
        jpeg_write_marker(&cinfo, JPEG_APP0 + 1, app1, app1Len);

    uint8_t *yRows = rows;
    uint8_t *uRows = rows + paddedW * 8;
    uint8_t *vRows = uRows + paddedW / 2 * 8;
    JSAMPROW yPtr[8], uPtr[8], vPtr[8];
    JSAMPARRAY planes[3] = { yPtr, uPtr, vPtr };
    for (int i = 0; i < 8; i++) {
        yPtr[i] = yRows + i * paddedW;
        uPtr[i] = uRows + i * paddedW / 2;
        vPtr[i] = vRows + i * paddedW / 2;
    }

    uint8_t *srcRow = (uint8_t *)malloc(srcW * 2);
    int lastSy = -1;
    while (cinfo.next_scanline < cinfo.image_height) {
        for (int i = 0; i < 8; i++) {
            int y = cinfo.next_scanline + i;
            if (y >= dstH)
                y = dstH - 1;
            int sy = y * srcH / dstH;
            if (sy != lastSy) {
                memcpy(srcRow, yuyv + sy * srcStride, srcW * 2);
                lastSy = sy;
            }
            const uint8_t *s = srcRow;
            for (int x = 0; x < paddedW; x++)
                yPtr[i][x] = s[xmap[x] * 2];
            for (int x = 0; x < paddedW / 2; x++) {
                int sx = xmap[x * 2] & ~1;
                uPtr[i][x] = s[sx * 2 + 1];
                vPtr[i][x] = s[sx * 2 + 3];
            }
        }
        jpeg_write_raw_data(&cinfo, planes, 8);
    }
    free(srcRow);
    jpeg_finish_compress(&cinfo);

    if (dest != out) {
        /* libjpeg had to grow the buffer: the picture does not fit */
        ALOGE("(%s): JPEG of %lu bytes exceeds buffer of %zu", __FUNCTION__, destSize, outCapacity);
        free(dest);
        jpeg_destroy_compress(&cinfo);
        free(rows);
        delete[] xmap;
        return -1;
    }
    *outSize = destSize;
    jpeg_destroy_compress(&cinfo);
    free(rows);
    delete[] xmap;
    return 0;
}

#define THUMBNAIL_MAX_SIZE  (60000)     /* the EXIF segment is limited to 64 KB */

int ExynosCamera3EncodeJpeg(const uint8_t *yuyv, int srcStride, int srcW, int srcH,
                            int dstW, int dstH, int quality, int orientation,
                            int thumbW, int thumbH, int thumbQuality,
                            uint8_t *out, size_t outCapacity, size_t *outSize)
{
    uint8_t *thumbnail = NULL;
    size_t thumbnailLen = 0;
    int res;

    if (thumbW > 0 && thumbH > 0) {
        thumbnail = (uint8_t *)malloc(THUMBNAIL_MAX_SIZE);
        if (thumbnail && encodeJpeg(yuyv, srcStride, srcW, srcH, thumbW, thumbH, thumbQuality,
                                    NULL, 0, thumbnail, THUMBNAIL_MAX_SIZE, &thumbnailLen) != 0) {
            ALOGE("(%s): thumbnail %dx%d failed, writing none", __FUNCTION__, thumbW, thumbH);
            thumbnailLen = 0;
        }
    }

    size_t exifCap = 1024 + thumbnailLen;
    uint8_t *exif = (uint8_t *)malloc(exifCap);
    size_t exifLen = exif ? buildExif(exif, exifCap, dstW, dstH, orientation, thumbnail, thumbnailLen) : 0;

    res = encodeJpeg(yuyv, srcStride, srcW, srcH, dstW, dstH, quality, exif, exifLen,
                     out, outCapacity, outSize);
    free(exif);
    free(thumbnail);
    return res;
}

}; // namespace android
