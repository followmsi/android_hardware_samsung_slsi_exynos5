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
 * \file      ExynosCamera3Image.h
 * \brief     Frame copy, scaling and software JPEG encoding for the HAL 3.3 adapter
 */

#ifndef EXYNOS_CAMERA3_IMAGE_H
#define EXYNOS_CAMERA3_IMAGE_H

#include <stddef.h>
#include <stdint.h>

namespace android {

void ExynosCamera3ScalePlane(const uint8_t *src, int srcStride, int srcW, int srcH,
                             uint8_t *dst, int dstStride, int dstW, int dstH);

void ExynosCamera3InterleavePlanes(const uint8_t *srcA, const uint8_t *srcB, int srcStride,
                                   int srcW, int srcH, uint8_t *dst, int dstStride,
                                   int dstW, int dstH);

/* Encodes a YUYV frame, scaled to dstW x dstH, as a JPEG with an EXIF
 * header, and a thumbnail when thumbW and thumbH are not 0. Returns 0 and
 * the encoded size, or -1 if it does not fit. */
int ExynosCamera3EncodeJpeg(const uint8_t *yuyv, int srcStride, int srcW, int srcH,
                            int dstW, int dstH, int quality, int orientation,
                            int thumbW, int thumbH, int thumbQuality,
                            uint8_t *out, size_t outCapacity, size_t *outSize);

}; // namespace android

#endif
