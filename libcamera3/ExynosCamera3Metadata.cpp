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
 * \file      ExynosCamera3Metadata.cpp
 * \brief     Static characteristics and request templates for the HAL 3.3 adapter
 *
 * The HAL 2.0 module's own characteristics predate camera HAL 3, so they are
 * rebuilt here for the LEGACY hardware level. The lens and sensor
 * description is taken from the HAL 2.0 module; the capabilities are those
 * the adapter implements.
 */

//#define LOG_NDEBUG 0
#define LOG_TAG "ExynosCamera3Metadata"
#include <log/log.h>

#include <stdlib.h>
#include <string.h>

#include "ExynosCamera3.h"

namespace android {

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

/* Output sizes offered to apps, in 4:3, 16:9 (the video profiles) and 3:2
 * (480p). The HAL 2.0 module crops its full-resolution stream to the
 * preview's shape; a still of another shape is cropped again from that. */
static const int32_t kPreviewSizesBack[] = {
    1920, 1080,
    1280,  720,
     960,  720,
     720,  480,
     640,  480,
     320,  240,
};

static const int32_t kPreviewSizesFront[] = {
    1280,  720,
     960,  720,
     720,  480,
     640,  480,
     320,  240,
};

static const int32_t kJpegSizesBack[] = {
    2560, 1920,
    2560, 1440,
    2160, 1440,
    1920, 1080,
    1600, 1200,
    1280,  960,
     640,  480,
};

static const int32_t kJpegSizesFront[] = {
    1392, 1044,
    1392,  928,
    1392,  784,
     640,  480,
};

#define PREVIEW_MIN_FRAME_DURATION  (33333333LL)
#define JPEG_MIN_FRAME_DURATION     (66666666LL)
#define JPEG_STALL_DURATION         (1000000000LL)

void ExynosCamera3GetStillSize(int sensorW, int sensorH, int *stillW, int *stillH)
{
    *stillW = sensorW;
    *stillH = (sensorW * 3 / 4 < sensorH) ? sensorW * 3 / 4 : sensorH;
}

class MetadataBuilder {
public:
    MetadataBuilder() : m_meta(allocate_camera_metadata(128, 4096)), m_failed(false) {}
    ~MetadataBuilder() { if (m_meta) free_camera_metadata(m_meta); }

    void update(uint32_t tag, const void *data, size_t count) {
        camera_metadata_entry_t entry;
        int res;
        if (!m_meta)
            return;
        if (find_camera_metadata_entry(m_meta, tag, &entry) == 0) {
            res = update_camera_metadata_entry(m_meta, entry.index, data, count, NULL);
            if (res == 0)
                return;
            delete_camera_metadata_entry(m_meta, entry.index);
        }
        if (add_camera_metadata_entry(m_meta, tag, data, count) != 0) {
            /* grow and retry */
            size_t entries = get_camera_metadata_entry_capacity(m_meta) * 2;
            size_t bytes = get_camera_metadata_data_capacity(m_meta) * 2 + count * 8;
            camera_metadata_t *bigger = allocate_camera_metadata(entries, bytes);
            if (!bigger || append_camera_metadata(bigger, m_meta) != 0 ||
                add_camera_metadata_entry(bigger, tag, data, count) != 0) {
                ALOGE("(%s): cannot add tag 0x%x", __FUNCTION__, tag);
                if (bigger)
                    free_camera_metadata(bigger);
                m_failed = true;
                return;
            }
            free_camera_metadata(m_meta);
            m_meta = bigger;
        }
    }
    void u8(uint32_t tag, uint8_t v) { update(tag, &v, 1); }
    void i32(uint32_t tag, int32_t v) { update(tag, &v, 1); }
    void i64(uint32_t tag, int64_t v) { update(tag, &v, 1); }
    void f(uint32_t tag, float v) { update(tag, &v, 1); }

    /* Copies a tag from another buffer if it is present there. */
    bool copy(const camera_metadata_t *src, uint32_t tag) {
        camera_metadata_ro_entry_t entry;
        if (find_camera_metadata_ro_entry(src, tag, &entry) != 0 || entry.count == 0)
            return false;
        update(tag, entry.data.u8, entry.count);
        return true;
    }

    camera_metadata_t *release() {
        camera_metadata_t *m = m_failed ? NULL : m_meta;
        if (m_failed && m_meta)
            free_camera_metadata(m_meta);
        m_meta = NULL;
        if (m)
            sort_camera_metadata(m);
        return m;
    }
    const camera_metadata_t *get() { return m_meta; }

private:
    camera_metadata_t *m_meta;
    bool m_failed;
};

camera_metadata_t *ExynosCamera3BuildStaticInfo(int cameraId, const camera_metadata_t *hal2Info)
{
    MetadataBuilder m;
    camera_metadata_ro_entry_t entry;
    int sensorW = 0, sensorH = 0, stillW, stillH;
    bool back;
    bool hasAutoFocus = false;

    if (find_camera_metadata_ro_entry(hal2Info, ANDROID_SENSOR_INFO_PIXEL_ARRAY_SIZE, &entry) == 0
            && entry.count >= 2) {
        sensorW = entry.data.i32[0];
        sensorH = entry.data.i32[1];
    }
    if (sensorW == 0 || sensorH == 0) {
        ALOGE("(%s): camera %d has no sensor size", __FUNCTION__, cameraId);
        return NULL;
    }
    ExynosCamera3GetStillSize(sensorW, sensorH, &stillW, &stillH);
    back = !(find_camera_metadata_ro_entry(hal2Info, ANDROID_LENS_FACING, &entry) == 0
            && entry.count == 1 && entry.data.u8[0] == ANDROID_LENS_FACING_FRONT);
    if (find_camera_metadata_ro_entry(hal2Info, ANDROID_CONTROL_AF_AVAILABLE_MODES, &entry) == 0) {
        for (size_t i = 0; i < entry.count; i++)
            if (entry.data.u8[i] == ANDROID_CONTROL_AF_MODE_AUTO)
                hasAutoFocus = true;
    }

    /* lens and sensor, as described by the HAL 2.0 module */
    m.copy(hal2Info, ANDROID_LENS_FACING);
    m.copy(hal2Info, ANDROID_LENS_INFO_AVAILABLE_APERTURES);
    m.copy(hal2Info, ANDROID_LENS_INFO_AVAILABLE_FILTER_DENSITIES);
    m.copy(hal2Info, ANDROID_LENS_INFO_AVAILABLE_FOCAL_LENGTHS);
    m.copy(hal2Info, ANDROID_LENS_INFO_HYPERFOCAL_DISTANCE);
    m.copy(hal2Info, ANDROID_LENS_INFO_MINIMUM_FOCUS_DISTANCE);
    m.copy(hal2Info, ANDROID_SENSOR_INFO_PHYSICAL_SIZE);
    m.copy(hal2Info, ANDROID_SENSOR_INFO_PIXEL_ARRAY_SIZE);
    m.copy(hal2Info, ANDROID_SENSOR_INFO_MAX_FRAME_DURATION);
    m.copy(hal2Info, ANDROID_SENSOR_ORIENTATION);

    const int32_t activeArray[] = { 0, 0, sensorW, sensorH };
    m.update(ANDROID_SENSOR_INFO_ACTIVE_ARRAY_SIZE, activeArray, 4);
    m.update(ANDROID_SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE, activeArray, 4);
    m.u8(ANDROID_SENSOR_INFO_TIMESTAMP_SOURCE, ANDROID_SENSOR_INFO_TIMESTAMP_SOURCE_UNKNOWN);
    const int32_t testPatternModes[] = { ANDROID_SENSOR_TEST_PATTERN_MODE_OFF };
    m.update(ANDROID_SENSOR_AVAILABLE_TEST_PATTERN_MODES, testPatternModes, 1);
    m.u8(ANDROID_LENS_INFO_FOCUS_DISTANCE_CALIBRATION,
        ANDROID_LENS_INFO_FOCUS_DISTANCE_CALIBRATION_UNCALIBRATED);
    m.u8(ANDROID_LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION, ANDROID_LENS_OPTICAL_STABILIZATION_MODE_OFF);

    /* device level */
    /* LEGACY: no per-frame control, no 3A locks, and no YUV_420_888 output
     * (the gralloc cannot allocate it). Apps then capture through JPEG. */
    m.u8(ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL, ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL_LEGACY);
    m.u8(ANDROID_REQUEST_AVAILABLE_CAPABILITIES, ANDROID_REQUEST_AVAILABLE_CAPABILITIES_BACKWARD_COMPATIBLE);
    m.i32(ANDROID_REQUEST_PARTIAL_RESULT_COUNT, 1);
    m.u8(ANDROID_REQUEST_PIPELINE_MAX_DEPTH, NUM_MAX_INFLIGHT_REQUESTS + 2);
    const int32_t maxOutputStreams[] = { 0 /* raw */, 2 /* processed */, 1 /* stalling */ };
    m.update(ANDROID_REQUEST_MAX_NUM_OUTPUT_STREAMS, maxOutputStreams, 3);
    m.i32(ANDROID_REQUEST_MAX_NUM_INPUT_STREAMS, 0);
    m.i32(ANDROID_SYNC_MAX_LATENCY, ANDROID_SYNC_MAX_LATENCY_UNKNOWN);

    /* 3A */
    const uint8_t controlModes[] = { ANDROID_CONTROL_MODE_AUTO, ANDROID_CONTROL_MODE_USE_SCENE_MODE };
    m.update(ANDROID_CONTROL_AVAILABLE_MODES, controlModes, ARRAY_SIZE(controlModes));
    bool hasFlash = find_camera_metadata_ro_entry(hal2Info, ANDROID_FLASH_INFO_AVAILABLE, &entry) == 0
            && entry.count == 1 && entry.data.u8[0] == ANDROID_FLASH_INFO_AVAILABLE_TRUE;
    if (hasFlash) {
        const uint8_t aeModes[] = {
            ANDROID_CONTROL_AE_MODE_ON,
            ANDROID_CONTROL_AE_MODE_ON_AUTO_FLASH,
            ANDROID_CONTROL_AE_MODE_ON_ALWAYS_FLASH,
        };
        m.update(ANDROID_CONTROL_AE_AVAILABLE_MODES, aeModes, ARRAY_SIZE(aeModes));
    } else {
        m.u8(ANDROID_CONTROL_AE_AVAILABLE_MODES, ANDROID_CONTROL_AE_MODE_ON);
    }
    m.u8(ANDROID_CONTROL_AE_AVAILABLE_ANTIBANDING_MODES, ANDROID_CONTROL_AE_ANTIBANDING_MODE_AUTO);
    /* The HAL 2.0 module takes -3..+3; each step is about half a stop. */
    const int32_t aeCompensationRange[] = { -3, 3 };
    m.update(ANDROID_CONTROL_AE_COMPENSATION_RANGE, aeCompensationRange, 2);
    const camera_metadata_rational_t aeCompensationStep = { 1, 2 };
    m.update(ANDROID_CONTROL_AE_COMPENSATION_STEP, &aeCompensationStep, 1);
    const int32_t fpsRanges[] = { 15, 30, 30, 30 };
    m.update(ANDROID_CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES, fpsRanges, ARRAY_SIZE(fpsRanges));
    m.u8(ANDROID_CONTROL_AE_LOCK_AVAILABLE, ANDROID_CONTROL_AE_LOCK_AVAILABLE_FALSE);
    const uint8_t awbModes[] = {
        ANDROID_CONTROL_AWB_MODE_AUTO,
        ANDROID_CONTROL_AWB_MODE_INCANDESCENT,
        ANDROID_CONTROL_AWB_MODE_FLUORESCENT,
        ANDROID_CONTROL_AWB_MODE_DAYLIGHT,
        ANDROID_CONTROL_AWB_MODE_CLOUDY_DAYLIGHT,
    };
    m.update(ANDROID_CONTROL_AWB_AVAILABLE_MODES, awbModes, ARRAY_SIZE(awbModes));
    m.u8(ANDROID_CONTROL_AWB_LOCK_AVAILABLE, ANDROID_CONTROL_AWB_LOCK_AVAILABLE_FALSE);
    if (hasAutoFocus) {
        const uint8_t afModes[] = {
            ANDROID_CONTROL_AF_MODE_AUTO,
            ANDROID_CONTROL_AF_MODE_MACRO,
            ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO,
            ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE,
        };
        m.update(ANDROID_CONTROL_AF_AVAILABLE_MODES, afModes, ARRAY_SIZE(afModes));
    } else {
        m.u8(ANDROID_CONTROL_AF_AVAILABLE_MODES, ANDROID_CONTROL_AF_MODE_OFF);
    }
    /* one autofocus region (tap to focus) where there is autofocus */
    const int32_t maxRegions[] = { 0, 0, hasAutoFocus ? 1 : 0 };
    m.update(ANDROID_CONTROL_MAX_REGIONS, maxRegions, 3);
    m.u8(ANDROID_CONTROL_AVAILABLE_EFFECTS, ANDROID_CONTROL_EFFECT_MODE_OFF);
    /* The HAL 2.0 module's scene modes, and face priority when it can
     * detect faces. Overrides are (AE mode, AWB mode, AF mode) per scene. */
    const uint8_t afOverride = hasAutoFocus ? ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE
                                            : ANDROID_CONTROL_AF_MODE_OFF;
    const uint8_t sceneModes[] = {
        ANDROID_CONTROL_SCENE_MODE_FACE_PRIORITY,
        ANDROID_CONTROL_SCENE_MODE_ACTION,
        ANDROID_CONTROL_SCENE_MODE_NIGHT,
        ANDROID_CONTROL_SCENE_MODE_SUNSET,
        ANDROID_CONTROL_SCENE_MODE_PARTY,
    };
    const uint8_t sceneOverrides[] = {
        ANDROID_CONTROL_AE_MODE_ON, ANDROID_CONTROL_AWB_MODE_AUTO, afOverride,
        ANDROID_CONTROL_AE_MODE_ON, ANDROID_CONTROL_AWB_MODE_AUTO, afOverride,
        ANDROID_CONTROL_AE_MODE_ON, ANDROID_CONTROL_AWB_MODE_AUTO, afOverride,
        ANDROID_CONTROL_AE_MODE_ON, ANDROID_CONTROL_AWB_MODE_DAYLIGHT, afOverride,
        ANDROID_CONTROL_AE_MODE_ON, ANDROID_CONTROL_AWB_MODE_AUTO, afOverride,
    };
    m.update(ANDROID_CONTROL_AVAILABLE_SCENE_MODES, sceneModes, ARRAY_SIZE(sceneModes));
    m.update(ANDROID_CONTROL_SCENE_MODE_OVERRIDES, sceneOverrides, ARRAY_SIZE(sceneOverrides));
    m.u8(ANDROID_CONTROL_AVAILABLE_VIDEO_STABILIZATION_MODES, ANDROID_CONTROL_VIDEO_STABILIZATION_MODE_OFF);

    /* processing blocks the adapter does not offer */
    m.u8(ANDROID_COLOR_CORRECTION_AVAILABLE_ABERRATION_MODES, ANDROID_COLOR_CORRECTION_ABERRATION_MODE_OFF);
    m.u8(ANDROID_EDGE_AVAILABLE_EDGE_MODES, ANDROID_EDGE_MODE_OFF);
    m.u8(ANDROID_NOISE_REDUCTION_AVAILABLE_NOISE_REDUCTION_MODES, ANDROID_NOISE_REDUCTION_MODE_OFF);
    m.u8(ANDROID_HOT_PIXEL_AVAILABLE_HOT_PIXEL_MODES, ANDROID_HOT_PIXEL_MODE_OFF);
    m.u8(ANDROID_SHADING_AVAILABLE_MODES, ANDROID_SHADING_MODE_OFF);
    m.u8(ANDROID_FLASH_INFO_AVAILABLE, hasFlash ? ANDROID_FLASH_INFO_AVAILABLE_TRUE
                                                : ANDROID_FLASH_INFO_AVAILABLE_FALSE);
    const uint8_t faceModes[] = {
        ANDROID_STATISTICS_FACE_DETECT_MODE_OFF,
        ANDROID_STATISTICS_FACE_DETECT_MODE_SIMPLE,
    };
    m.update(ANDROID_STATISTICS_INFO_AVAILABLE_FACE_DETECT_MODES, faceModes, ARRAY_SIZE(faceModes));
    m.i32(ANDROID_STATISTICS_INFO_MAX_FACE_COUNT, MAX_FACES);
    m.u8(ANDROID_STATISTICS_INFO_AVAILABLE_HOT_PIXEL_MAP_MODES, ANDROID_STATISTICS_HOT_PIXEL_MAP_MODE_OFF);
    m.u8(ANDROID_STATISTICS_INFO_AVAILABLE_LENS_SHADING_MAP_MODES,
        ANDROID_STATISTICS_LENS_SHADING_MAP_MODE_OFF);

    /* outputs */
    const int32_t *jpegSizes = back ? kJpegSizesBack : kJpegSizesFront;
    size_t numJpegSizes = (back ? ARRAY_SIZE(kJpegSizesBack) : ARRAY_SIZE(kJpegSizesFront)) / 2;
    const int32_t *kPreviewSizes = back ? kPreviewSizesBack : kPreviewSizesFront;
    size_t numPreviewSizes = (back ? ARRAY_SIZE(kPreviewSizesBack) : ARRAY_SIZE(kPreviewSizesFront)) / 2;
    size_t numConfigs = numJpegSizes + numPreviewSizes * 2;
    int32_t *configs = new int32_t[numConfigs * 4];
    int64_t *durations = new int64_t[numConfigs * 4];
    int64_t *stalls = new int64_t[numJpegSizes * 4];
    size_t n = 0;
    for (size_t i = 0; i < numPreviewSizes; i++, n++) {
        configs[n * 4 + 0] = HAL_PIXEL_FORMAT_IMPLEMENTATION_DEFINED;
        configs[n * 4 + 1] = kPreviewSizes[i * 2];
        configs[n * 4 + 2] = kPreviewSizes[i * 2 + 1];
        configs[n * 4 + 3] = ANDROID_SCALER_AVAILABLE_STREAM_CONFIGURATIONS_OUTPUT;
        durations[n * 4 + 0] = HAL_PIXEL_FORMAT_IMPLEMENTATION_DEFINED;
        durations[n * 4 + 1] = kPreviewSizes[i * 2];
        durations[n * 4 + 2] = kPreviewSizes[i * 2 + 1];
        durations[n * 4 + 3] = PREVIEW_MIN_FRAME_DURATION;
    }
    for (size_t i = 0; i < numPreviewSizes; i++, n++) {
        configs[n * 4 + 0] = HAL_PIXEL_FORMAT_YCbCr_420_888;
        configs[n * 4 + 1] = kPreviewSizes[i * 2];
        configs[n * 4 + 2] = kPreviewSizes[i * 2 + 1];
        configs[n * 4 + 3] = ANDROID_SCALER_AVAILABLE_STREAM_CONFIGURATIONS_OUTPUT;
        durations[n * 4 + 0] = HAL_PIXEL_FORMAT_YCbCr_420_888;
        durations[n * 4 + 1] = kPreviewSizes[i * 2];
        durations[n * 4 + 2] = kPreviewSizes[i * 2 + 1];
        durations[n * 4 + 3] = PREVIEW_MIN_FRAME_DURATION;
    }
    for (size_t i = 0; i < numJpegSizes; i++, n++) {
        configs[n * 4 + 0] = HAL_PIXEL_FORMAT_BLOB;
        configs[n * 4 + 1] = jpegSizes[i * 2];
        configs[n * 4 + 2] = jpegSizes[i * 2 + 1];
        configs[n * 4 + 3] = ANDROID_SCALER_AVAILABLE_STREAM_CONFIGURATIONS_OUTPUT;
        durations[n * 4 + 0] = HAL_PIXEL_FORMAT_BLOB;
        durations[n * 4 + 1] = jpegSizes[i * 2];
        durations[n * 4 + 2] = jpegSizes[i * 2 + 1];
        durations[n * 4 + 3] = JPEG_MIN_FRAME_DURATION;
        stalls[i * 4 + 0] = HAL_PIXEL_FORMAT_BLOB;
        stalls[i * 4 + 1] = jpegSizes[i * 2];
        stalls[i * 4 + 2] = jpegSizes[i * 2 + 1];
        stalls[i * 4 + 3] = JPEG_STALL_DURATION;
    }
    m.update(ANDROID_SCALER_AVAILABLE_STREAM_CONFIGURATIONS, configs, numConfigs * 4);
    m.update(ANDROID_SCALER_AVAILABLE_MIN_FRAME_DURATIONS, durations, numConfigs * 4);
    m.update(ANDROID_SCALER_AVAILABLE_STALL_DURATIONS, stalls, numJpegSizes * 4);
    delete[] configs;
    delete[] durations;
    delete[] stalls;
    m.f(ANDROID_SCALER_AVAILABLE_MAX_DIGITAL_ZOOM, (float)MAX_DIGITAL_ZOOM);
    m.u8(ANDROID_SCALER_CROPPING_TYPE, ANDROID_SCALER_CROPPING_TYPE_CENTER_ONLY);

    const int32_t thumbnailSizes[] = { 0, 0, 160, 120, 320, 240 };
    m.update(ANDROID_JPEG_AVAILABLE_THUMBNAIL_SIZES, thumbnailSizes, ARRAY_SIZE(thumbnailSizes));
    m.i32(ANDROID_JPEG_MAX_SIZE, stillW * stillH * 3 / 2 + (int32_t)sizeof(camera3_jpeg_blob_t));

    const int32_t requestKeys[] = {
        ANDROID_COLOR_CORRECTION_ABERRATION_MODE,
        ANDROID_CONTROL_AE_ANTIBANDING_MODE,
        ANDROID_CONTROL_AE_EXPOSURE_COMPENSATION,
        ANDROID_CONTROL_AE_LOCK,
        ANDROID_CONTROL_AE_MODE,
        ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER,
        ANDROID_CONTROL_AE_TARGET_FPS_RANGE,
        ANDROID_CONTROL_AF_MODE,
        ANDROID_CONTROL_AF_REGIONS,
        ANDROID_CONTROL_AF_TRIGGER,
        ANDROID_CONTROL_AWB_LOCK,
        ANDROID_CONTROL_AWB_MODE,
        ANDROID_CONTROL_CAPTURE_INTENT,
        ANDROID_CONTROL_EFFECT_MODE,
        ANDROID_CONTROL_MODE,
        ANDROID_CONTROL_SCENE_MODE,
        ANDROID_CONTROL_VIDEO_STABILIZATION_MODE,
        ANDROID_FLASH_MODE,
        ANDROID_JPEG_ORIENTATION,
        ANDROID_JPEG_QUALITY,
        ANDROID_JPEG_THUMBNAIL_QUALITY,
        ANDROID_JPEG_THUMBNAIL_SIZE,
        ANDROID_LENS_OPTICAL_STABILIZATION_MODE,
        ANDROID_NOISE_REDUCTION_MODE,
        ANDROID_SCALER_CROP_REGION,
        ANDROID_SENSOR_TEST_PATTERN_MODE,
        ANDROID_STATISTICS_FACE_DETECT_MODE,
        ANDROID_STATISTICS_HOT_PIXEL_MAP_MODE,
    };
    m.update(ANDROID_REQUEST_AVAILABLE_REQUEST_KEYS, requestKeys, ARRAY_SIZE(requestKeys));

    const int32_t resultKeys[] = {
        ANDROID_COLOR_CORRECTION_ABERRATION_MODE,
        ANDROID_CONTROL_AE_ANTIBANDING_MODE,
        ANDROID_CONTROL_AE_EXPOSURE_COMPENSATION,
        ANDROID_CONTROL_AE_LOCK,
        ANDROID_CONTROL_AE_MODE,
        ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER,
        ANDROID_CONTROL_AE_STATE,
        ANDROID_CONTROL_AE_TARGET_FPS_RANGE,
        ANDROID_CONTROL_AF_MODE,
        ANDROID_CONTROL_AF_REGIONS,
        ANDROID_CONTROL_AF_STATE,
        ANDROID_CONTROL_AF_TRIGGER,
        ANDROID_CONTROL_AWB_LOCK,
        ANDROID_CONTROL_AWB_MODE,
        ANDROID_CONTROL_AWB_STATE,
        ANDROID_CONTROL_CAPTURE_INTENT,
        ANDROID_CONTROL_EFFECT_MODE,
        ANDROID_CONTROL_MODE,
        ANDROID_CONTROL_SCENE_MODE,
        ANDROID_CONTROL_VIDEO_STABILIZATION_MODE,
        ANDROID_FLASH_MODE,
        ANDROID_FLASH_STATE,
        ANDROID_JPEG_ORIENTATION,
        ANDROID_JPEG_QUALITY,
        ANDROID_JPEG_THUMBNAIL_QUALITY,
        ANDROID_JPEG_THUMBNAIL_SIZE,
        ANDROID_LENS_OPTICAL_STABILIZATION_MODE,
        ANDROID_NOISE_REDUCTION_MODE,
        ANDROID_REQUEST_PIPELINE_DEPTH,
        ANDROID_SCALER_CROP_REGION,
        ANDROID_SENSOR_TIMESTAMP,
        ANDROID_STATISTICS_FACE_DETECT_MODE,
        ANDROID_STATISTICS_FACE_RECTANGLES,
        ANDROID_STATISTICS_FACE_SCORES,
        ANDROID_STATISTICS_HOT_PIXEL_MAP_MODE,
        ANDROID_STATISTICS_LENS_SHADING_MAP_MODE,
        ANDROID_STATISTICS_SCENE_FLICKER,
    };
    m.update(ANDROID_REQUEST_AVAILABLE_RESULT_KEYS, resultKeys, ARRAY_SIZE(resultKeys));

    /* Every key present so far, plus this list itself. */
    const camera_metadata_t *built = m.get();
    if (!built)
        return NULL;
    size_t count = get_camera_metadata_entry_count(built);
    int32_t *charKeys = new int32_t[count + 1];
    for (size_t i = 0; i < count; i++) {
        camera_metadata_ro_entry_t e;
        get_camera_metadata_ro_entry(built, i, &e);
        charKeys[i] = e.tag;
    }
    charKeys[count] = ANDROID_REQUEST_AVAILABLE_CHARACTERISTICS_KEYS;
    m.update(ANDROID_REQUEST_AVAILABLE_CHARACTERISTICS_KEYS, charKeys, count + 1);
    delete[] charKeys;

    ALOGD("(%s): camera %d (%s), sensor %dx%d, still %dx%d, autofocus %d", __FUNCTION__,
        cameraId, back ? "back" : "front", sensorW, sensorH, stillW, stillH, hasAutoFocus);
    return m.release();
}

camera_metadata_t *ExynosCamera3BuildDefaultRequest(const camera_metadata_t *staticInfo, int type)
{
    MetadataBuilder m;
    camera_metadata_ro_entry_t entry;
    bool hasAutoFocus = false;
    uint8_t intent, afMode;

    if (find_camera_metadata_ro_entry(staticInfo, ANDROID_CONTROL_AF_AVAILABLE_MODES, &entry) == 0) {
        for (size_t i = 0; i < entry.count; i++)
            if (entry.data.u8[i] == ANDROID_CONTROL_AF_MODE_AUTO)
                hasAutoFocus = true;
    }

    switch (type) {
    case CAMERA3_TEMPLATE_PREVIEW:
        intent = ANDROID_CONTROL_CAPTURE_INTENT_PREVIEW;
        afMode = ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE;
        break;
    case CAMERA3_TEMPLATE_STILL_CAPTURE:
        intent = ANDROID_CONTROL_CAPTURE_INTENT_STILL_CAPTURE;
        afMode = ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE;
        break;
    case CAMERA3_TEMPLATE_VIDEO_RECORD:
        intent = ANDROID_CONTROL_CAPTURE_INTENT_VIDEO_RECORD;
        afMode = ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO;
        break;
    case CAMERA3_TEMPLATE_VIDEO_SNAPSHOT:
        intent = ANDROID_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT;
        afMode = ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO;
        break;
    case CAMERA3_TEMPLATE_ZERO_SHUTTER_LAG:
        intent = ANDROID_CONTROL_CAPTURE_INTENT_ZERO_SHUTTER_LAG;
        afMode = ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE;
        break;
    default:
        /* MANUAL needs the MANUAL_SENSOR capability, which is not offered */
        return NULL;
    }
    if (!hasAutoFocus)
        afMode = ANDROID_CONTROL_AF_MODE_OFF;

    m.u8(ANDROID_CONTROL_CAPTURE_INTENT, intent);
    m.u8(ANDROID_CONTROL_MODE, ANDROID_CONTROL_MODE_AUTO);
    m.u8(ANDROID_CONTROL_AE_MODE, ANDROID_CONTROL_AE_MODE_ON);
    m.u8(ANDROID_CONTROL_AE_LOCK, ANDROID_CONTROL_AE_LOCK_OFF);
    m.u8(ANDROID_CONTROL_AE_ANTIBANDING_MODE, ANDROID_CONTROL_AE_ANTIBANDING_MODE_AUTO);
    m.i32(ANDROID_CONTROL_AE_EXPOSURE_COMPENSATION, 0);
    m.u8(ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER, ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER_IDLE);
    /* video at a steady 30 fps; preview and stills may slow to 15 in dim light */
    const bool video = type == CAMERA3_TEMPLATE_VIDEO_RECORD || type == CAMERA3_TEMPLATE_VIDEO_SNAPSHOT;
    const int32_t fpsRange[] = { video ? 30 : 15, 30 };
    m.update(ANDROID_CONTROL_AE_TARGET_FPS_RANGE, fpsRange, 2);
    m.u8(ANDROID_CONTROL_AF_MODE, afMode);
    m.u8(ANDROID_CONTROL_AF_TRIGGER, ANDROID_CONTROL_AF_TRIGGER_IDLE);
    m.u8(ANDROID_CONTROL_AWB_MODE, ANDROID_CONTROL_AWB_MODE_AUTO);
    m.u8(ANDROID_CONTROL_AWB_LOCK, ANDROID_CONTROL_AWB_LOCK_OFF);
    m.u8(ANDROID_CONTROL_EFFECT_MODE, ANDROID_CONTROL_EFFECT_MODE_OFF);
    m.u8(ANDROID_CONTROL_SCENE_MODE, ANDROID_CONTROL_SCENE_MODE_DISABLED);
    m.u8(ANDROID_CONTROL_VIDEO_STABILIZATION_MODE, ANDROID_CONTROL_VIDEO_STABILIZATION_MODE_OFF);
    m.u8(ANDROID_COLOR_CORRECTION_ABERRATION_MODE, ANDROID_COLOR_CORRECTION_ABERRATION_MODE_OFF);
    m.u8(ANDROID_FLASH_MODE, ANDROID_FLASH_MODE_OFF);
    m.i32(ANDROID_JPEG_ORIENTATION, 0);
    m.u8(ANDROID_JPEG_QUALITY, 95);
    m.u8(ANDROID_JPEG_THUMBNAIL_QUALITY, 90);
    const int32_t thumbnailSize[] = { 160, 120 };
    m.update(ANDROID_JPEG_THUMBNAIL_SIZE, thumbnailSize, 2);
    m.u8(ANDROID_LENS_OPTICAL_STABILIZATION_MODE, ANDROID_LENS_OPTICAL_STABILIZATION_MODE_OFF);
    m.u8(ANDROID_NOISE_REDUCTION_MODE, ANDROID_NOISE_REDUCTION_MODE_OFF);
    m.i32(ANDROID_SENSOR_TEST_PATTERN_MODE, ANDROID_SENSOR_TEST_PATTERN_MODE_OFF);
    m.u8(ANDROID_STATISTICS_FACE_DETECT_MODE, ANDROID_STATISTICS_FACE_DETECT_MODE_OFF);
    m.u8(ANDROID_STATISTICS_HOT_PIXEL_MAP_MODE, ANDROID_STATISTICS_HOT_PIXEL_MAP_MODE_OFF);
    if (find_camera_metadata_ro_entry(staticInfo, ANDROID_SENSOR_INFO_ACTIVE_ARRAY_SIZE, &entry) == 0
            && entry.count == 4)
        m.update(ANDROID_SCALER_CROP_REGION, entry.data.i32, 4);

    return m.release();
}

}; // namespace android
