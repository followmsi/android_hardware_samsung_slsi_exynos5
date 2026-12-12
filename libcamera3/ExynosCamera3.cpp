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
 * \file      ExynosCamera3.cpp
 * \brief     Camera HAL 3.3 device on top of the Exynos5 camera HAL 2.0 module
 *
 * The HAL 2.0 module runs freely once started: the adapter feeds it a
 * preview request for every frame and it delivers frames into the
 * adapter's own buffers. A worker thread completes each HAL 3 request with
 * the next preview frame to arrive, and with a full-resolution frame from
 * the module's ZSL stream when the request includes a JPEG output.
 * 3A runs inside the HAL 2.0 module; the adapter passes on the autofocus
 * mode and triggers, and reports the states it is notified of.
 */

//#define LOG_NDEBUG 0
#define LOG_TAG "ExynosCamera3"
#include <log/log.h>

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

#include <sync/sync.h>

#include "ExynosCamera3.h"
#include "ExynosCamera3Image.h"
#include "gralloc_priv.h"
#include "exynos_gscaler.h"

namespace android {

#define ALIGN_UP(x, a)              (((x) + (a) - 1) & ~((a) - 1))

#define FENCE_TIMEOUT_MS            (1000)
#define PREVIEW_FRAME_TIMEOUT_MS    (2000)
#define STILL_FRAME_TIMEOUT_MS      (3000)
#define HAL2_DRAIN_TIMEOUT_MS       (3000)
#define AE_CONVERGE_FRAMES          (10)
#define AE_PRECAPTURE_FRAMES        (3)
#define AF_SETTLE_TIMEOUT_MS        (1500)
#define FLASH_SETTLE_FRAMES         (10)
#define DARK_EXPOSURE_NS            (50000000LL)
#define STALLS_BEFORE_RESTART       (2)         /* consecutive preview timeouts */
#define WATCHDOG_STOP_MS            (6000)
#define WATCHDOG_START_MS           (20000)     /* the first open after boot loads firmware */

static int64_t monotonicNs()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static void deadlineAfterMs(struct timespec *ts, int ms)
{
    clock_gettime(CLOCK_MONOTONIC, ts);
    ts->tv_sec += ms / 1000;
    ts->tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_sec++;
        ts->tv_nsec -= 1000000000L;
    }
}

/* ---- layout of the gralloc formats used here -------------------------- */

typedef struct plane_layout {
    int     numPlanes;
    int     fd[3];
    size_t  offset[3];
    size_t  mapSize[3];
    int     stride[3];
} plane_layout_t;

/* Describes where each plane of a gralloc buffer lives, following the
 * allocation rules of the Exynos5 gralloc (exynos_gralloc.h). */
static int getPlaneLayout(const private_handle_t *h, plane_layout_t *l)
{
    int w = h->width, ht = h->height;

    memset(l, 0, sizeof(*l));
    switch (h->format) {
    case HAL_PIXEL_FORMAT_EXYNOS_YV12: {
        int stride = ALIGN_UP(w, 32);
        int vstride = ALIGN_UP(ht, 16);
        int cstride = ALIGN_UP(stride / 2, 16);
        l->numPlanes = 3;
        l->fd[0] = h->fd;  l->stride[0] = stride;  l->mapSize[0] = stride * vstride;
        l->fd[1] = h->fd1; l->stride[1] = cstride; l->mapSize[1] = cstride * (vstride / 2);
        l->fd[2] = h->fd2; l->stride[2] = cstride; l->mapSize[2] = cstride * (vstride / 2);
        return 0;
    }
    case HAL_PIXEL_FORMAT_YCbCr_420_SP: {
        int stride = ALIGN_UP(w, 16);
        l->numPlanes = 2;
        l->fd[0] = h->fd;  l->stride[0] = stride; l->mapSize[0] = stride * ALIGN_UP(ht, 32);
        l->fd[1] = h->fd1; l->stride[1] = stride; l->mapSize[1] = stride * ALIGN_UP(ht / 2, 32);
        return 0;
    }
    case HAL_PIXEL_FORMAT_YV12: {
        int stride = ALIGN_UP(w, 16);
        int cstride = ALIGN_UP(stride / 2, 16);
        size_t ySize = stride * ht, cSize = cstride * (ht / 2);
        l->numPlanes = 3;
        /* one allocation: Y, then Cr, then Cb */
        l->fd[0] = h->fd; l->stride[0] = stride;  l->offset[0] = 0;
        l->fd[1] = h->fd; l->stride[1] = cstride; l->offset[1] = ySize;
        l->fd[2] = h->fd; l->stride[2] = cstride; l->offset[2] = ySize + cSize;
        l->mapSize[0] = ySize + 2 * cSize;
        return 0;
    }
    case HAL_PIXEL_FORMAT_YCbCr_420_888:
        /* flexible YUV: one allocation laid out as NV21 by this gralloc */
        l->numPlanes = 2;
        l->fd[0] = h->fd; l->stride[0] = h->stride; l->offset[0] = 0;
        l->fd[1] = h->fd; l->stride[1] = h->stride; l->offset[1] = (size_t)h->stride * ht;
        l->mapSize[0] = h->size;
        return 0;
    case HAL_PIXEL_FORMAT_YCbCr_422_I:
        l->numPlanes = 1;
        l->fd[0] = h->fd; l->stride[0] = ALIGN_UP(w, 16) * 2; l->mapSize[0] = h->size;
        return 0;
    case HAL_PIXEL_FORMAT_BLOB:
        l->numPlanes = 1;
        l->fd[0] = h->fd; l->stride[0] = w; l->mapSize[0] = (size_t)w * ht;
        return 0;
    default:
        return -EINVAL;
    }
}

/* ---- C entry points ---------------------------------------------------- */

static ExynosCamera3 *getCam(const camera3_device_t *dev)
{
    return (ExynosCamera3 *)dev->priv;
}

static int HAL3_initialize(const camera3_device_t *dev, const camera3_callback_ops_t *callbackOps)
{
    return getCam(dev)->initialize(callbackOps);
}

static int HAL3_configureStreams(const camera3_device_t *dev, camera3_stream_configuration_t *streamList)
{
    return getCam(dev)->configureStreams(streamList);
}

static const camera_metadata_t *HAL3_constructDefaultRequestSettings(const camera3_device_t *dev, int type)
{
    return getCam(dev)->constructDefaultRequestSettings(type);
}

static int HAL3_processCaptureRequest(const camera3_device_t *dev, camera3_capture_request_t *request)
{
    return getCam(dev)->processCaptureRequest(request);
}

static void HAL3_dump(const camera3_device_t *dev, int fd)
{
    getCam(dev)->dump(fd);
}

static int HAL3_flush(const camera3_device_t *dev)
{
    return getCam(dev)->flush();
}

static camera3_device_ops_t camera3_ops = {
    .initialize                         = HAL3_initialize,
    .configure_streams                  = HAL3_configureStreams,
    .register_stream_buffers            = NULL,
    .construct_default_request_settings = HAL3_constructDefaultRequestSettings,
    .process_capture_request            = HAL3_processCaptureRequest,
    .get_metadata_vendor_tag_ops        = NULL,
    .dump                               = HAL3_dump,
    .flush                              = HAL3_flush,
    .signal_stream_flush                = NULL,
    .is_reconfiguration_required        = NULL,
    .reserved                           = {0},
};

/* HAL 2.0 callbacks: the ops structures are the first member of the
 * adapter's per-stream and per-queue records. */

static int HAL2_dequeueBuffer(const camera2_stream_ops_t *ops, buffer_handle_t **buffer)
{
    hal2_buffer_pool_t *pool = (hal2_buffer_pool_t *)ops;
    return pool->owner->hal2Dequeue(pool, buffer);
}

static int HAL2_enqueueBuffer(const camera2_stream_ops_t *ops, int64_t timestamp, buffer_handle_t *buffer)
{
    hal2_buffer_pool_t *pool = (hal2_buffer_pool_t *)ops;
    return pool->owner->hal2Enqueue(pool, timestamp, buffer);
}

static int HAL2_cancelBuffer(const camera2_stream_ops_t *ops, buffer_handle_t *buffer)
{
    hal2_buffer_pool_t *pool = (hal2_buffer_pool_t *)ops;
    return pool->owner->hal2Cancel(pool, buffer);
}

static int HAL2_setCrop(const camera2_stream_ops_t *, int, int, int, int)
{
    return 0;
}

static int HAL2_requestCount(const camera2_request_queue_src_ops_t *ops)
{
    return ((hal2_request_src_t *)ops)->owner->hal2RequestCount();
}

static int HAL2_dequeueRequest(const camera2_request_queue_src_ops_t *ops, camera_metadata_t **request)
{
    return ((hal2_request_src_t *)ops)->owner->hal2DequeueRequest(request);
}

static int HAL2_freeRequest(const camera2_request_queue_src_ops_t *ops, camera_metadata_t *request)
{
    return ((hal2_request_src_t *)ops)->owner->hal2FreeRequest(request);
}

static int HAL2_dequeueFrame(const camera2_frame_queue_dst_ops_t *ops, size_t entries, size_t bytes,
                             camera_metadata_t **frame)
{
    return ((hal2_frame_dst_t *)ops)->owner->hal2DequeueFrame(entries, bytes, frame);
}

static int HAL2_cancelFrame(const camera2_frame_queue_dst_ops_t *ops, camera_metadata_t *frame)
{
    return ((hal2_frame_dst_t *)ops)->owner->hal2CancelFrame(frame);
}

static int HAL2_enqueueFrame(const camera2_frame_queue_dst_ops_t *ops, camera_metadata_t *frame)
{
    return ((hal2_frame_dst_t *)ops)->owner->hal2EnqueueFrame(frame);
}

static void HAL2_notify(int32_t msgType, int32_t ext1, int32_t ext2, int32_t ext3, void *user)
{
    ((ExynosCamera3 *)user)->hal2Notify(msgType, ext1, ext2, ext3);
}

/* ---- construction ------------------------------------------------------ */

ExynosCamera3::ExynosCamera3(int cameraId, camera_module_t *hal2Module,
                             const camera_metadata_t *staticInfo, const hw_module_t *module) :
    m_cameraId(cameraId),
    m_hal2Module(hal2Module),
    m_staticInfo(staticInfo),
    m_callbackOps(NULL),
    m_sensorW(0),
    m_sensorH(0),
    m_hasAutoFocus(false),
    m_grallocModule(NULL),
    m_allocDevice(NULL),
    m_numStreams(0),
    m_needStillStream(false),
    m_previewW(640),
    m_previewH(480),
    m_hal2(NULL),
    m_hal2Template(NULL),
    m_hal2Running(false),
    m_stopHal2Requests(false),
    m_hal2FrameCount(0),
    m_stillWanted(false),
    m_requestsInFlight(0),
    m_afMode(ANDROID_CONTROL_AF_MODE_OFF),
    m_afState(ANDROID_CONTROL_AF_STATE_INACTIVE),
    m_videoAfHeld(false),
    m_videoAfScanSeen(false),
    m_videoAfFreeSince(0),
    m_videoAfFrame(0),
    m_videoAfSamples(0),
    m_videoAfOff(0),
    m_videoAfSharp(0),
    m_videoAfLuma(0),
    m_videoAfHeldSince(0),
    m_afTriggerId(0),
    m_aeState(ANDROID_CONTROL_AE_STATE_INACTIVE),
    m_hal2AeState(ANDROID_CONTROL_AE_STATE_INACTIVE),
    m_precaptureFrames(0),
    m_convergeFrames(AE_CONVERGE_FRAMES),
    m_lastSettings(NULL),
    m_queueHead(NULL),
    m_queueTail(NULL),
    m_queueLength(0),
    m_busy(false),
    m_flushing(false),
    m_exitWorker(false),
    m_workerStarted(false),
    m_lastShutterTimestamp(0),
    m_jpegHead(NULL),
    m_jpegTail(NULL),
    m_jpegBusy(false),
    m_exitJpeg(false),
    m_jpegStarted(false),
    m_stalls(0),
    m_watchdogDeadline(0),
    m_watchdogWhat(NULL),
    m_exitWatchdog(false),
    m_watchdogStarted(false)
{
    camera_metadata_ro_entry_t entry;
    pthread_condattr_t attr;

    memset(&m_device, 0, sizeof(m_device));
    m_device.common.tag     = HARDWARE_DEVICE_TAG;
    m_device.common.version = CAMERA_DEVICE_API_VERSION_3_3;
    m_device.common.module  = const_cast<hw_module_t *>(module);
    m_device.ops            = &camera3_ops;
    m_device.priv           = this;

    memset(m_templates, 0, sizeof(m_templates));
    memset(m_afRegion, 0, sizeof(m_afRegion));
    m_aeCompensation = 0;
    m_cropWidth = 0;
    m_aeMode = ANDROID_CONTROL_AE_MODE_ON;
    m_torchMode = false;
    m_flashForStill = false;
    m_flashRequired = false;
    m_flashFired = false;
    m_lastExposureNs = 0;
    m_controlMode = ANDROID_CONTROL_MODE_AUTO;
    m_sceneMode = ANDROID_CONTROL_SCENE_MODE_DISABLED;
    m_awbMode = ANDROID_CONTROL_AWB_MODE_AUTO;
    m_faceDetect = false;
    m_numFaces = 0;
    m_fpsRange[0] = 15;
    m_fpsRange[1] = 30;
    m_hasFlash = find_camera_metadata_ro_entry(staticInfo, ANDROID_FLASH_INFO_AVAILABLE, &entry) == 0
            && entry.data.u8[0] == ANDROID_FLASH_INFO_AVAILABLE_TRUE;
    memset(m_streams, 0, sizeof(m_streams));
    memset(&m_previewPool, 0, sizeof(m_previewPool));
    memset(&m_stillPool, 0, sizeof(m_stillPool));
    memset(m_planeMaps, 0, sizeof(m_planeMaps));
    m_nextPlaneMap = 0;
    m_frameCopy = NULL;
    m_frameCopySize = 0;
    memset(m_gscUnits, 0, sizeof(m_gscUnits));
    m_gscDisabled = false;

    if (find_camera_metadata_ro_entry(staticInfo, ANDROID_SENSOR_INFO_PIXEL_ARRAY_SIZE, &entry) == 0) {
        m_sensorW = entry.data.i32[0];
        m_sensorH = entry.data.i32[1];
    }
    ExynosCamera3GetStillSize(m_sensorW, m_sensorH, &m_stillW, &m_stillH);
    m_cropWidth = m_sensorW;
    if (find_camera_metadata_ro_entry(staticInfo, ANDROID_CONTROL_AF_AVAILABLE_MODES, &entry) == 0) {
        for (size_t i = 0; i < entry.count; i++)
            if (entry.data.u8[i] == ANDROID_CONTROL_AF_MODE_AUTO)
                m_hasAutoFocus = true;
    }

    m_requestSrc.ops.request_count   = HAL2_requestCount;
    m_requestSrc.ops.dequeue_request = HAL2_dequeueRequest;
    m_requestSrc.ops.free_request    = HAL2_freeRequest;
    m_requestSrc.owner               = this;
    m_frameDst.ops.dequeue_frame     = HAL2_dequeueFrame;
    m_frameDst.ops.cancel_frame      = HAL2_cancelFrame;
    m_frameDst.ops.enqueue_frame     = HAL2_enqueueFrame;
    m_frameDst.owner                 = this;

    pthread_mutex_init(&m_lock, NULL);
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&m_queueCond, &attr);
    pthread_cond_init(&m_frameCond, &attr);
    pthread_cond_init(&m_jpegCond, &attr);
    pthread_mutex_init(&m_watchdogLock, NULL);
    pthread_mutex_init(&m_planeMapLock, NULL);
    pthread_cond_init(&m_watchdogCond, &attr);
    pthread_condattr_destroy(&attr);

    if (hw_get_module(GRALLOC_HARDWARE_MODULE_ID, (const hw_module_t **)&m_grallocModule) != 0) {
        ALOGE("(%s): cannot load gralloc", __FUNCTION__);
        m_grallocModule = NULL;
    } else if (gralloc_open(&m_grallocModule->common, &m_allocDevice) != 0) {
        ALOGE("(%s): cannot open gralloc allocator", __FUNCTION__);
        m_allocDevice = NULL;
    }
    ALOGD("(%s): camera %d, sensor %dx%d, still %dx%d", __FUNCTION__,
        m_cameraId, m_sensorW, m_sensorH, m_stillW, m_stillH);
}

ExynosCamera3::~ExynosCamera3()
{
    for (int i = 0; i < CAMERA3_TEMPLATE_COUNT; i++)
        if (m_templates[i])
            free_camera_metadata(m_templates[i]);
    if (m_lastSettings)
        free_camera_metadata(m_lastSettings);
    m_clearPlaneMaps();
    free(m_frameCopy);
    if (m_allocDevice)
        gralloc_close(m_allocDevice);
    pthread_cond_destroy(&m_queueCond);
    pthread_cond_destroy(&m_frameCond);
    pthread_cond_destroy(&m_jpegCond);
    pthread_cond_destroy(&m_watchdogCond);
    pthread_mutex_destroy(&m_watchdogLock);
    pthread_mutex_destroy(&m_planeMapLock);
    pthread_mutex_destroy(&m_lock);
}

/* ---- camera3_device_ops_t ---------------------------------------------- */

int ExynosCamera3::initialize(const camera3_callback_ops_t *callbackOps)
{
    ALOGV("(%s)", __FUNCTION__);
    if (!callbackOps || !m_allocDevice)
        return -ENODEV;
    m_callbackOps = callbackOps;
    if (!m_workerStarted) {
        if (pthread_create(&m_workerThread, NULL, m_workerThreadFunc, this) != 0) {
            ALOGE("(%s): cannot start worker thread", __FUNCTION__);
            return -ENODEV;
        }
        m_workerStarted = true;
    }
    if (!m_watchdogStarted) {
        if (pthread_create(&m_watchdogThread, NULL, m_watchdogThreadFunc, this) != 0) {
            ALOGE("(%s): cannot start watchdog thread", __FUNCTION__);
            return -ENODEV;
        }
        m_watchdogStarted = true;
    }
    if (!m_jpegStarted) {
        if (pthread_create(&m_jpegThread, NULL, m_jpegThreadFunc, this) != 0) {
            ALOGE("(%s): cannot start JPEG thread", __FUNCTION__);
            return -ENODEV;
        }
        m_jpegStarted = true;
    }
    return 0;
}

static bool isSupportedOutput(const camera_metadata_t *info, int format, uint32_t w, uint32_t h)
{
    camera_metadata_ro_entry_t entry;
    if (find_camera_metadata_ro_entry(info, ANDROID_SCALER_AVAILABLE_STREAM_CONFIGURATIONS, &entry) != 0)
        return false;
    for (size_t i = 0; i + 3 < entry.count; i += 4) {
        if (entry.data.i32[i] == format && entry.data.i32[i + 1] == (int32_t)w
                && entry.data.i32[i + 2] == (int32_t)h
                && entry.data.i32[i + 3] == ANDROID_SCALER_AVAILABLE_STREAM_CONFIGURATIONS_OUTPUT)
            return true;
    }
    return false;
}

int ExynosCamera3::configureStreams(camera3_stream_configuration_t *streamList)
{
    int numBlob = 0, numProcessed = 0;
    int previewW = 0, previewH = 0;

    if (!streamList || !streamList->streams || streamList->num_streams == 0)
        return -EINVAL;
    ALOGD("(%s): %d streams", __FUNCTION__, streamList->num_streams);
    m_clearPlaneMaps();
    if (streamList->num_streams > NUM_MAX_HAL3_STREAMS)
        return -EINVAL;

    for (uint32_t i = 0; i < streamList->num_streams; i++) {
        camera3_stream_t *s = streamList->streams[i];
        ALOGD("(%s): stream %d: type %d format 0x%x %dx%d usage 0x%x rotation %d", __FUNCTION__,
            i, s->stream_type, s->format, s->width, s->height, s->usage, s->rotation);
        if (s->stream_type != CAMERA3_STREAM_OUTPUT || s->rotation != CAMERA3_STREAM_ROTATION_0)
            return -EINVAL;
        if (!isSupportedOutput(m_staticInfo, s->format, s->width, s->height))
            return -EINVAL;
        if (s->format == HAL_PIXEL_FORMAT_BLOB) {
            numBlob++;
        } else {
            numProcessed++;
            if ((int)(s->width * s->height) > previewW * previewH) {
                previewW = s->width;
                previewH = s->height;
            }
        }
    }
    if (numBlob > 1 || numProcessed > 2)
        return -EINVAL;

    pthread_mutex_lock(&m_lock);
    while (m_busy || m_queueHead)
        pthread_cond_wait(&m_queueCond, &m_lock);
    pthread_mutex_unlock(&m_lock);
    m_waitJpegIdle();

    /* New sizes need new HAL 2.0 streams: restart it on the next request.
     * Restarting takes about a second, so a module already running at the
     * same preview size is kept, with its full-resolution stream if it has
     * one: starting a video recording swaps the JPEG stream for the
     * encoder's, and a restart then would hold the first frame of every
     * recording. The full-resolution buffers stay allocated meanwhile. */
    bool needStill = (numBlob > 0);
    if (!previewW) {
        previewW = 640;
        previewH = 480;
    }
    bool keep = m_hal2Running && previewW == m_previewW && previewH == m_previewH
            && (!needStill || m_needStillStream);
    if (m_hal2Running && !keep)
        m_stopHal2();

    for (uint32_t i = 0; i < streamList->num_streams; i++) {
        camera3_stream_t *s = streamList->streams[i];
        if (s->format == HAL_PIXEL_FORMAT_BLOB) {
            s->usage = GRALLOC_USAGE_SW_WRITE_OFTEN;
            s->max_buffers = 2;
        } else {
            /* The gralloc chooses the Exynos planar YUV format, the one the
             * HAL 2.0 module produces, for buffers a texture will read. */
            uint32_t consumerUsage = s->usage;
            s->usage = GRALLOC_USAGE_SW_WRITE_OFTEN;
            if (s->format == HAL_PIXEL_FORMAT_IMPLEMENTATION_DEFINED
                    && !(consumerUsage & GRALLOC_USAGE_HW_VIDEO_ENCODER))
                s->usage |= GRALLOC_USAGE_HW_TEXTURE;
            s->max_buffers = NUM_MAX_INFLIGHT_REQUESTS;
        }
        s->priv = NULL;
        m_streams[i] = s;
    }
    m_numStreams = streamList->num_streams;
    if (!keep)
        m_needStillStream = needStill;
    m_previewW = previewW;
    m_previewH = previewH;
    /* The full-resolution frame is the sensor cropped to the preview's
     * shape, full width, in the top rows of the buffer (the module's
     * m_getRatioSize(); the height comes out even). */
    m_stillW = m_sensorW;
    m_stillH = ((int)((float)m_sensorW / ((float)m_previewW / (float)m_previewH)) + 1) & ~1;
    if (m_stillH > m_sensorH) {
        m_stillH = m_sensorH;
        m_stillW = (int)((float)m_sensorH * ((float)m_previewW / (float)m_previewH));
    }
    ALOGD("(%s): HAL2 preview %dx%d, still stream %d (%dx%d)%s", __FUNCTION__, m_previewW, m_previewH,
        m_needStillStream, m_stillW, m_stillH, keep ? ", kept running" : "");
    return 0;
}

const camera_metadata_t *ExynosCamera3::constructDefaultRequestSettings(int type)
{
    if (type < 1 || type >= CAMERA3_TEMPLATE_COUNT)
        return NULL;
    pthread_mutex_lock(&m_lock);
    if (!m_templates[type])
        m_templates[type] = ExynosCamera3BuildDefaultRequest(m_staticInfo, type);
    pthread_mutex_unlock(&m_lock);
    return m_templates[type];
}

int ExynosCamera3::processCaptureRequest(camera3_capture_request_t *request)
{
    pending_request_t *req;

    if (!request || request->num_output_buffers == 0 || !request->output_buffers
            || request->input_buffer || request->num_output_buffers > NUM_MAX_HAL3_STREAMS)
        return -EINVAL;

    pthread_mutex_lock(&m_lock);
    if (request->settings) {
        if (m_lastSettings)
            free_camera_metadata(m_lastSettings);
        m_lastSettings = clone_camera_metadata(request->settings);
    }
    if (!m_lastSettings) {
        pthread_mutex_unlock(&m_lock);
        ALOGE("(%s): first request has no settings", __FUNCTION__);
        return -EINVAL;
    }
    req = new pending_request_t;
    memset(req, 0, sizeof(*req));
    req->frameNumber = request->frame_number;
    req->settings = clone_camera_metadata(m_lastSettings);
    req->numBuffers = request->num_output_buffers;
    for (uint32_t i = 0; i < req->numBuffers; i++)
        req->buffers[i] = request->output_buffers[i];

    while (m_queueLength >= NUM_MAX_INFLIGHT_REQUESTS && !m_flushing && !m_exitWorker)
        pthread_cond_wait(&m_queueCond, &m_lock);
    if (m_queueTail)
        m_queueTail->next = req;
    else
        m_queueHead = req;
    m_queueTail = req;
    m_queueLength++;
    pthread_cond_broadcast(&m_queueCond);
    pthread_mutex_unlock(&m_lock);
    return 0;
}

void ExynosCamera3::dump(int fd)
{
    pthread_mutex_lock(&m_lock);
    dprintf(fd, "Exynos camera HAL3 adapter, camera %d\n", m_cameraId);
    dprintf(fd, "  HAL2 running %d, frames requested %d, in flight %d\n",
        m_hal2Running, m_hal2FrameCount, m_requestsInFlight);
    dprintf(fd, "  preview %dx%d frames %u, still stream %d frames %u\n",
        m_previewW, m_previewH, m_previewPool.seq, m_needStillStream, m_stillPool.seq);
    dprintf(fd, "  queue %d, AF mode %d state %d, AE state %d\n",
        m_queueLength, m_afMode, m_afState, m_aeState);
    pthread_mutex_unlock(&m_lock);
}

int ExynosCamera3::flush()
{
    pending_request_t *list;

    ALOGD("(%s)", __FUNCTION__);
    pthread_mutex_lock(&m_lock);
    m_flushing = true;
    list = m_queueHead;
    m_queueHead = m_queueTail = NULL;
    m_queueLength = 0;
    pthread_cond_broadcast(&m_queueCond);
    pthread_mutex_unlock(&m_lock);

    while (list) {
        pending_request_t *next = list->next;
        m_failRequest(list, true);
        list = next;
    }

    pthread_mutex_lock(&m_lock);
    while (m_busy)
        pthread_cond_wait(&m_queueCond, &m_lock);
    pthread_mutex_unlock(&m_lock);
    m_waitJpegIdle();

    pthread_mutex_lock(&m_lock);
    m_flushing = false;
    pthread_cond_broadcast(&m_queueCond);
    pthread_mutex_unlock(&m_lock);
    return 0;
}

int ExynosCamera3::closeDevice()
{
    ALOGD("(%s)", __FUNCTION__);
    flush();
    pthread_mutex_lock(&m_lock);
    m_exitWorker = true;
    pthread_cond_broadcast(&m_queueCond);
    pthread_mutex_unlock(&m_lock);
    if (m_workerStarted) {
        pthread_join(m_workerThread, NULL);
        m_workerStarted = false;
    }
    pthread_mutex_lock(&m_lock);
    m_exitJpeg = true;
    pthread_cond_broadcast(&m_jpegCond);
    pthread_mutex_unlock(&m_lock);
    if (m_jpegStarted) {
        pthread_join(m_jpegThread, NULL);
        m_jpegStarted = false;
    }
    if (m_hal2Running)
        m_stopHal2();
    m_gscClose();
    m_clearPlaneMaps();
    pthread_mutex_lock(&m_watchdogLock);
    m_exitWatchdog = true;
    pthread_cond_broadcast(&m_watchdogCond);
    pthread_mutex_unlock(&m_watchdogLock);
    if (m_watchdogStarted) {
        pthread_join(m_watchdogThread, NULL);
        m_watchdogStarted = false;
    }
    return 0;
}

/* ---- worker ------------------------------------------------------------ */

void *ExynosCamera3::m_workerThreadFunc(void *self)
{
    /* Every frame is copied on this thread. At normal priority, the
     * recorder's and the encoder's threads (video priority) delay it
     * enough during a 1080p recording that frames are missed. */
    pthread_setname_np(pthread_self(), "Cam3Worker");
    setpriority(PRIO_PROCESS, 0, -10);  /* ANDROID_PRIORITY_VIDEO */
    ((ExynosCamera3 *)self)->m_workerLoop();
    return NULL;
}

void ExynosCamera3::m_workerLoop()
{
    pthread_mutex_lock(&m_lock);
    while (!m_exitWorker) {
        if (!m_queueHead) {
            pthread_cond_wait(&m_queueCond, &m_lock);
            continue;
        }
        pending_request_t *req = m_queueHead;
        m_queueHead = req->next;
        if (!m_queueHead)
            m_queueTail = NULL;
        m_queueLength--;
        m_busy = true;
        pthread_cond_broadcast(&m_queueCond);
        pthread_mutex_unlock(&m_lock);

        m_handleRequest(req);

        pthread_mutex_lock(&m_lock);
        m_busy = false;
        pthread_cond_broadcast(&m_queueCond);
    }
    pthread_mutex_unlock(&m_lock);
}

void ExynosCamera3::m_failRequest(pending_request_t *req, bool notifyError)
{
    camera3_capture_result_t result;
    camera3_notify_msg_t msg;

    if (notifyError) {
        memset(&msg, 0, sizeof(msg));
        msg.type = CAMERA3_MSG_ERROR;
        msg.message.error.frame_number = req->frameNumber;
        msg.message.error.error_stream = NULL;
        msg.message.error.error_code = CAMERA3_MSG_ERROR_REQUEST;
        m_callbackOps->notify(m_callbackOps, &msg);
    }
    for (uint32_t i = 0; i < req->numBuffers; i++) {
        req->buffers[i].status = CAMERA3_BUFFER_STATUS_ERROR;
        req->buffers[i].release_fence = req->buffers[i].acquire_fence;
        req->buffers[i].acquire_fence = -1;
    }
    memset(&result, 0, sizeof(result));
    result.frame_number = req->frameNumber;
    result.result = NULL;
    result.num_output_buffers = req->numBuffers;
    result.output_buffers = req->buffers;
    result.partial_result = 0;
    m_callbackOps->process_capture_result(m_callbackOps, &result);
    free_camera_metadata(req->settings);
    delete req;
}

void ExynosCamera3::m_applySettings(const camera_metadata_t *settings)
{
    camera_metadata_ro_entry_t entry;
    uint8_t afMode = m_afMode;
    uint8_t afTrigger = ANDROID_CONTROL_AF_TRIGGER_IDLE;
    uint8_t precapture = ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER_IDLE;

    if (find_camera_metadata_ro_entry(settings, ANDROID_CONTROL_AF_MODE, &entry) == 0 && entry.count)
        afMode = entry.data.u8[0];
    if (!m_hasAutoFocus)
        afMode = ANDROID_CONTROL_AF_MODE_OFF;
    if (find_camera_metadata_ro_entry(settings, ANDROID_CONTROL_AF_TRIGGER, &entry) == 0 && entry.count)
        afTrigger = entry.data.u8[0];
    if (find_camera_metadata_ro_entry(settings, ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER, &entry) == 0
            && entry.count)
        precapture = entry.data.u8[0];
    int32_t region[5] = { 0, 0, 0, 0, 0 };
    if (m_hasAutoFocus && find_camera_metadata_ro_entry(settings, ANDROID_CONTROL_AF_REGIONS, &entry) == 0
            && entry.count >= 5 && entry.data.i32[4] > 0)
        memcpy(region, entry.data.i32, sizeof(region));

    int32_t aeCompensation = 0;
    if (find_camera_metadata_ro_entry(settings, ANDROID_CONTROL_AE_EXPOSURE_COMPENSATION, &entry) == 0
            && entry.count)
        aeCompensation = entry.data.i32[0] < -3 ? -3 : (entry.data.i32[0] > 3 ? 3 : entry.data.i32[0]);
    int32_t cropWidth = m_cropWidthFor(settings);
    int32_t fpsRange[2] = { 15, 30 };
    if (find_camera_metadata_ro_entry(settings, ANDROID_CONTROL_AE_TARGET_FPS_RANGE, &entry) == 0
            && entry.count >= 2 && entry.data.i32[0] > 0 && entry.data.i32[0] <= entry.data.i32[1]) {
        fpsRange[0] = entry.data.i32[0];
        fpsRange[1] = entry.data.i32[1];
    }
    uint8_t aeMode = ANDROID_CONTROL_AE_MODE_ON;
    if (find_camera_metadata_ro_entry(settings, ANDROID_CONTROL_AE_MODE, &entry) == 0 && entry.count)
        aeMode = entry.data.u8[0];
    bool torch = m_hasFlash && find_camera_metadata_ro_entry(settings, ANDROID_FLASH_MODE, &entry) == 0
            && entry.count && entry.data.u8[0] == ANDROID_FLASH_MODE_TORCH;
    uint8_t controlMode = ANDROID_CONTROL_MODE_AUTO, sceneMode = ANDROID_CONTROL_SCENE_MODE_DISABLED;
    uint8_t awbMode = ANDROID_CONTROL_AWB_MODE_AUTO;
    if (find_camera_metadata_ro_entry(settings, ANDROID_CONTROL_MODE, &entry) == 0 && entry.count)
        controlMode = entry.data.u8[0];
    if (find_camera_metadata_ro_entry(settings, ANDROID_CONTROL_SCENE_MODE, &entry) == 0 && entry.count)
        sceneMode = entry.data.u8[0];
    if (find_camera_metadata_ro_entry(settings, ANDROID_CONTROL_AWB_MODE, &entry) == 0 && entry.count)
        awbMode = entry.data.u8[0];
    bool faceDetect = find_camera_metadata_ro_entry(settings, ANDROID_STATISTICS_FACE_DETECT_MODE, &entry) == 0
            && entry.count && entry.data.u8[0] != ANDROID_STATISTICS_FACE_DETECT_MODE_OFF;

    bool changed = false;
    pthread_mutex_lock(&m_lock);
    m_aeCompensation = aeCompensation;
    m_cropWidth = cropWidth;
    m_aeMode = aeMode;
    m_torchMode = torch;
    m_fpsRange[0] = fpsRange[0];
    m_fpsRange[1] = fpsRange[1];
    m_controlMode = controlMode;
    m_sceneMode = sceneMode;
    m_awbMode = awbMode;
    if (faceDetect != m_faceDetect)
        m_numFaces = 0;
    m_faceDetect = faceDetect;
    if (afMode != m_afMode) {
        ALOGV("(%s): AF mode %d -> %d", __FUNCTION__, m_afMode, afMode);
        /* Continuous video after a focus the app asked for (a tap): the
         * lens stays where that focus put it until the scene changes. */
        bool keep = afMode == ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO
                && (m_afMode == ANDROID_CONTROL_AF_MODE_AUTO || m_afMode == ANDROID_CONTROL_AF_MODE_MACRO)
                && m_afState == ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED;
        m_afMode = afMode;
        m_afState = keep ? ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED : ANDROID_CONTROL_AF_STATE_INACTIVE;
        m_videoAfHeld = keep;
        m_videoAfScanSeen = false;
        m_videoAfFreeSince = monotonicNs();
        changed = true;
    }
    if (memcmp(region, m_afRegion, sizeof(region)) != 0) {
        memcpy(m_afRegion, region, sizeof(region));
        changed = true;
    }
    int32_t changedAtFrame = m_hal2FrameCount;
    pthread_mutex_unlock(&m_lock);

    /* Precapture: decide now whether the photo will need the flash, and
     * report it through the AE state (FLASH_REQUIRED) as apps expect. */
    if (precapture == ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER_START) {
        bool required = m_hasFlash && (aeMode == ANDROID_CONTROL_AE_MODE_ON_ALWAYS_FLASH
            || (aeMode == ANDROID_CONTROL_AE_MODE_ON_AUTO_FLASH && m_sceneIsDark()));
        pthread_mutex_lock(&m_lock);
        m_precaptureFrames = AE_PRECAPTURE_FRAMES;
        m_flashRequired = required;
        pthread_mutex_unlock(&m_lock);
        ALOGD("(%s): precapture, AE mode %d, flash %s", __FUNCTION__, aeMode, required ? "needed" : "not needed");
    }

    pthread_mutex_lock(&m_lock);
    bool held = m_videoAfHeld && m_afMode == ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO;
    if (held && afTrigger == ANDROID_CONTROL_AF_TRIGGER_START)
        m_afState = ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED;
    else if (held && afTrigger == ANDROID_CONTROL_AF_TRIGGER_CANCEL)
        m_afState = ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED;
    pthread_mutex_unlock(&m_lock);

    if (held) {
        /* the lens is already held in focus: nothing for the module to do */
    } else if (m_hasAutoFocus && afTrigger == ANDROID_CONTROL_AF_TRIGGER_START && m_hal2) {
        /* Apps change the mode and region in the same request as the
         * trigger. The HAL 2.0 module takes mode and region from the
         * requests it pulls, so let it pull two with the new values before
         * triggering, or the trigger acts on the old mode. */
        for (int waited = 0; changed && waited < 500; waited += 10) {
            pthread_mutex_lock(&m_lock);
            bool seen = m_hal2FrameCount >= changedAtFrame + 2;
            pthread_mutex_unlock(&m_lock);
            if (seen)
                break;
            usleep(10000);
        }
        pthread_mutex_lock(&m_lock);
        int id = ++m_afTriggerId;
        if (m_afMode == ANDROID_CONTROL_AF_MODE_AUTO || m_afMode == ANDROID_CONTROL_AF_MODE_MACRO)
            m_afState = ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN;
        pthread_mutex_unlock(&m_lock);
        ALOGD("(%s): autofocus trigger %d (mode %d, region %d,%d-%d,%d)", __FUNCTION__, id, m_afMode,
            m_afRegion[0], m_afRegion[1], m_afRegion[2], m_afRegion[3]);
        m_hal2->ops->trigger_action(m_hal2, CAMERA2_TRIGGER_AUTOFOCUS, id, 0);
    } else if (m_hasAutoFocus && afTrigger == ANDROID_CONTROL_AF_TRIGGER_CANCEL && m_hal2) {
        pthread_mutex_lock(&m_lock);
        int id = m_afTriggerId;
        m_afState = ANDROID_CONTROL_AF_STATE_INACTIVE;
        pthread_mutex_unlock(&m_lock);
        ALOGD("(%s): autofocus cancel %d", __FUNCTION__, id);
        m_hal2->ops->trigger_action(m_hal2, CAMERA2_TRIGGER_CANCEL_AUTOFOCUS, id, 0);
    }
}

camera_metadata_t *ExynosCamera3::m_buildResult(const camera_metadata_t *settings, int64_t timestamp)
{
    camera_metadata_t *result = allocate_camera_metadata(
        get_camera_metadata_entry_count(settings) + 20,
        get_camera_metadata_data_count(settings) + 128 + MAX_FACES * 5 * 4);
    if (!result)
        return NULL;
    append_camera_metadata(result, settings);

    pthread_mutex_lock(&m_lock);
    if (m_precaptureFrames > 0) {
        m_aeState = ANDROID_CONTROL_AE_STATE_PRECAPTURE;
        m_precaptureFrames--;
    } else if (m_flashRequired && m_aeMode == ANDROID_CONTROL_AE_MODE_ON_AUTO_FLASH) {
        m_aeState = ANDROID_CONTROL_AE_STATE_FLASH_REQUIRED;
    } else if (m_convergeFrames > 0) {
        m_aeState = ANDROID_CONTROL_AE_STATE_SEARCHING;
        m_convergeFrames--;
    } else {
        m_aeState = ANDROID_CONTROL_AE_STATE_CONVERGED;
    }
    uint8_t aeState = m_aeState;
    uint8_t afState = m_afState;
    uint8_t afMode = m_afMode;
    uint8_t flashState = !m_hasFlash ? ANDROID_FLASH_STATE_UNAVAILABLE
        : (m_flashFired || m_torchMode) ? ANDROID_FLASH_STATE_FIRED : ANDROID_FLASH_STATE_READY;
    m_flashFired = false;
    pthread_mutex_unlock(&m_lock);

    const uint8_t awbState = ANDROID_CONTROL_AWB_STATE_CONVERGED;
    const uint8_t pipelineDepth = 2;
    const uint8_t flicker = ANDROID_STATISTICS_SCENE_FLICKER_NONE;
    const uint8_t shadingMapMode = ANDROID_STATISTICS_LENS_SHADING_MAP_MODE_OFF;
    int32_t crop[4];
    m_centeredCrop(m_cropWidthFor(settings), crop);

    struct { uint32_t tag; const void *data; size_t count; } updates[] = {
        { ANDROID_SENSOR_TIMESTAMP,                 &timestamp,     1 },
        { ANDROID_CONTROL_AE_STATE,                 &aeState,       1 },
        { ANDROID_CONTROL_AF_STATE,                 &afState,       1 },
        { ANDROID_CONTROL_AF_MODE,                  &afMode,        1 },
        { ANDROID_CONTROL_AWB_STATE,                &awbState,      1 },
        { ANDROID_FLASH_STATE,                      &flashState,    1 },
        { ANDROID_REQUEST_PIPELINE_DEPTH,           &pipelineDepth, 1 },
        { ANDROID_STATISTICS_SCENE_FLICKER,         &flicker,       1 },
        { ANDROID_STATISTICS_LENS_SHADING_MAP_MODE, &shadingMapMode, 1 },
        { ANDROID_SCALER_CROP_REGION,               crop,           4 },
    };
    pthread_mutex_lock(&m_lock);
    int numFaces = m_faceDetect ? m_numFaces : 0;
    int32_t faceRects[MAX_FACES * 4];
    uint8_t faceScores[MAX_FACES];
    memcpy(faceRects, m_faceRects, sizeof(faceRects));
    memcpy(faceScores, m_faceScores, sizeof(faceScores));
    pthread_mutex_unlock(&m_lock);
    if (numFaces > 0) {
        add_camera_metadata_entry(result, ANDROID_STATISTICS_FACE_RECTANGLES, faceRects, numFaces * 4);
        add_camera_metadata_entry(result, ANDROID_STATISTICS_FACE_SCORES, faceScores, numFaces);
    }

    for (size_t i = 0; i < sizeof(updates) / sizeof(updates[0]); i++) {
        camera_metadata_entry_t e;
        if (find_camera_metadata_entry(result, updates[i].tag, &e) == 0)
            delete_camera_metadata_entry(result, e.index);
        if (add_camera_metadata_entry(result, updates[i].tag, updates[i].data, updates[i].count) != 0)
            ALOGE("(%s): cannot add result tag 0x%x", __FUNCTION__, updates[i].tag);
    }
    return result;
}

void ExynosCamera3::m_handleRequest(pending_request_t *req)
{
    camera3_notify_msg_t msg;
    camera3_capture_result_t result;
    bool needStill = false, needPreview = false;
    int previewIndex = -1, stillIndex = -1;
    int64_t timestamp = 0;

    for (uint32_t i = 0; i < req->numBuffers; i++) {
        if (req->buffers[i].stream->format == HAL_PIXEL_FORMAT_BLOB)
            needStill = true;
        else
            needPreview = true;
    }
    if (needStill && !m_needStillStream) {
        ALOGE("(%s): frame %u wants a JPEG but no JPEG stream was configured", __FUNCTION__,
            req->frameNumber);
        m_failRequest(req, true);
        return;
    }

    if (!m_hal2Running) {
        /* The module pulls its first requests while it starts. Have the
         * app's modes in place by then: started on the previous focus mode
         * and then given a continuous one, it sometimes never focuses.
         * (Triggers wait for the second call: there is no module yet.) */
        m_applySettings(req->settings);
        if (m_startHal2() != 0) {
            m_failRequest(req, true);
            return;
        }
    }
    m_applySettings(req->settings);

    for (uint32_t i = 0; i < req->numBuffers; i++) {
        int fence = req->buffers[i].acquire_fence;
        if (fence != -1) {
            if (sync_wait(fence, FENCE_TIMEOUT_MS) != 0) {
                ALOGE("(%s): frame %u: acquire fence timed out", __FUNCTION__, req->frameNumber);
                m_failRequest(req, true);
                return;
            }
            close(fence);
            req->buffers[i].acquire_fence = -1;
        }
    }

    /* Flash photos use the LED in torch mode, which the HAL 2.0 module
     * handles cleanly, and give auto exposure a few frames to adjust. Its
     * own flash sequence only completes through the JPEG stream. */
    bool flash = false;
    if (needStill && m_hasFlash) {
        pthread_mutex_lock(&m_lock);
        bool torch = m_torchMode;
        uint8_t aeMode = m_aeMode;
        bool required = m_flashRequired;
        pthread_mutex_unlock(&m_lock);
        flash = !torch && (aeMode == ANDROID_CONTROL_AE_MODE_ON_ALWAYS_FLASH
            || (aeMode == ANDROID_CONTROL_AE_MODE_ON_AUTO_FLASH && (required || m_sceneIsDark())));
    }
    if (flash) {
        pthread_mutex_lock(&m_lock);
        m_flashForStill = true;
        pthread_mutex_unlock(&m_lock);
        m_waitPreviewFrames(FLASH_SETTLE_FRAMES, 2000);
        ALOGD("(%s): frame %u: flash on", __FUNCTION__, req->frameNumber);
    }

    if (needStill)
        m_waitForPassiveFocus();

    if (needStill) {
        pthread_mutex_lock(&m_lock);
        m_stillWanted = true;
        pthread_mutex_unlock(&m_lock);
        stillIndex = m_waitFrame(&m_stillPool, STILL_FRAME_TIMEOUT_MS);
        if (stillIndex < 0)
            ALOGE("(%s): frame %u: no full-resolution frame from HAL2", __FUNCTION__, req->frameNumber);
        else
            timestamp = m_stillPool.readingTimestamp;
    }
    if (flash) {
        pthread_mutex_lock(&m_lock);
        m_flashForStill = false;
        m_flashRequired = false;
        m_flashFired = true;
        pthread_mutex_unlock(&m_lock);
    }
    previewIndex = m_waitFrame(&m_previewPool, PREVIEW_FRAME_TIMEOUT_MS);
    if (previewIndex >= 0) {
        int64_t ts = m_previewPool.readingTimestamp;
        if (ts > timestamp)
            timestamp = ts;
        m_stalls = 0;
        m_watchVideoFocus(previewIndex);
    } else {
        ALOGE("(%s): frame %u: no preview frame from HAL2", __FUNCTION__, req->frameNumber);
        if (++m_stalls >= STALLS_BEFORE_RESTART) {
            /* The module has stopped delivering frames. Restart it; the
             * watchdog ends the process if it hangs on the way down. */
            ALOGE("(%s): HAL2 stalled, restarting it", __FUNCTION__);
            m_stalls = 0;
            if (stillIndex >= 0) {
                m_releaseFrame(&m_stillPool, stillIndex);
                stillIndex = -1;
            }
            m_stopHal2();
            if (m_startHal2() != 0)
                ALOGE("(%s): HAL2 restart failed", __FUNCTION__);
        }
    }
    if ((needPreview && previewIndex < 0) || (needStill && stillIndex < 0 && previewIndex < 0)) {
        if (previewIndex >= 0)
            m_releaseFrame(&m_previewPool, previewIndex);
        if (stillIndex >= 0)
            m_releaseFrame(&m_stillPool, stillIndex);
        m_failRequest(req, true);
        return;
    }

    if (timestamp <= m_lastShutterTimestamp)
        timestamp = m_lastShutterTimestamp + 1;
    m_lastShutterTimestamp = timestamp;

    memset(&msg, 0, sizeof(msg));
    msg.type = CAMERA3_MSG_SHUTTER;
    msg.message.shutter.frame_number = req->frameNumber;
    msg.message.shutter.timestamp = timestamp;
    m_callbackOps->notify(m_callbackOps, &msg);

    /* Preview outputs are filled now. A JPEG output goes to the JPEG
     * thread with the full-resolution frame, and its buffer is returned on
     * its own when encoded, so preview keeps running meanwhile. */
    camera3_stream_buffer_t done[NUM_MAX_HAL3_STREAMS];
    uint32_t numDone = 0;
    /* Outputs in the module's own format and the video encoder's are
     * copied by the GScaler, by DMA and all at once. The rest are copied
     * here meanwhile: the module's buffers are uncached and slow to read,
     * so when the frame goes to more than one of those it is read once
     * into ordinary memory. */
    int gscUnit[NUM_MAX_HAL3_STREAMS];
    int res[NUM_MAX_HAL3_STREAMS];
    int numGsc = 0, numFilled = 0;
    for (uint32_t i = 0; i < req->numBuffers; i++) {
        camera3_stream_buffer_t *out = &req->buffers[i];
        gscUnit[i] = -1;
        res[i] = -1;
        if (out->stream->format == HAL_PIXEL_FORMAT_BLOB)
            continue;
        if (previewIndex >= 0 && numGsc < NUM_GSC_UNITS && m_gscStart(numGsc, previewIndex, out))
            gscUnit[i] = numGsc++;
        else
            numFilled++;
    }
    const uint8_t *planes[3] = { NULL, NULL, NULL };
    const uint8_t *const *previewPlanes = NULL;
    if (numFilled > 1 && previewIndex >= 0 && m_copyPreviewFrame(previewIndex, planes))
        previewPlanes = planes;
    for (uint32_t i = 0; i < req->numBuffers; i++) {
        camera3_stream_buffer_t *out = &req->buffers[i];
        if (out->stream->format != HAL_PIXEL_FORMAT_BLOB && gscUnit[i] < 0)
            res[i] = m_fillOutput(out, previewIndex, -1, req->settings, previewPlanes);
    }
    for (uint32_t i = 0; i < req->numBuffers; i++) {
        camera3_stream_buffer_t *out = &req->buffers[i];
        if (gscUnit[i] < 0)
            continue;
        /* a copy that fails is done again the slow way */
        res[i] = m_gscFinish(gscUnit[i]) ? 0 : m_fillOutput(out, previewIndex, -1, req->settings, NULL);
    }
    for (uint32_t i = 0; i < req->numBuffers; i++) {
        camera3_stream_buffer_t *out = &req->buffers[i];
        if (out->stream->format == HAL_PIXEL_FORMAT_BLOB && stillIndex >= 0) {
            m_queueJpeg(req->frameNumber, out, stillIndex, req->settings);
            stillIndex = -1;    /* now owned by the JPEG thread */
            continue;
        }
        if (out->stream->format == HAL_PIXEL_FORMAT_BLOB)
            res[i] = m_fillOutput(out, previewIndex, -1, req->settings, NULL);
        out->status = (res[i] == 0) ? CAMERA3_BUFFER_STATUS_OK : CAMERA3_BUFFER_STATUS_ERROR;
        out->release_fence = -1;
        if (res[i] != 0)
            m_notifyBufferError(req->frameNumber, out->stream);
        done[numDone++] = *out;
    }
    if (previewIndex >= 0)
        m_releaseFrame(&m_previewPool, previewIndex);
    if (stillIndex >= 0)
        m_releaseFrame(&m_stillPool, stillIndex);

    memset(&result, 0, sizeof(result));
    result.frame_number = req->frameNumber;
    result.result = m_buildResult(req->settings, timestamp);
    result.num_output_buffers = numDone;
    result.output_buffers = numDone ? done : NULL;
    result.input_buffer = NULL;
    result.partial_result = 1;
    m_callbackOps->process_capture_result(m_callbackOps, &result);

    if (result.result)
        free_camera_metadata((camera_metadata_t *)result.result);
    free_camera_metadata(req->settings);
    delete req;
}

void ExynosCamera3::m_notifyBufferError(uint32_t frameNumber, camera3_stream_t *stream)
{
    camera3_notify_msg_t msg;

    memset(&msg, 0, sizeof(msg));
    msg.type = CAMERA3_MSG_ERROR;
    msg.message.error.frame_number = frameNumber;
    msg.message.error.error_stream = stream;
    msg.message.error.error_code = CAMERA3_MSG_ERROR_BUFFER;
    m_callbackOps->notify(m_callbackOps, &msg);
}

void ExynosCamera3::m_queueJpeg(uint32_t frameNumber, const camera3_stream_buffer_t *buffer,
                                int stillIndex, const camera_metadata_t *settings)
{
    jpeg_job_t *job = new jpeg_job_t;

    job->frameNumber = frameNumber;
    job->buffer = *buffer;
    job->stillIndex = stillIndex;
    job->settings = clone_camera_metadata(settings);
    job->next = NULL;

    pthread_mutex_lock(&m_lock);
    if (m_jpegTail)
        m_jpegTail->next = job;
    else
        m_jpegHead = job;
    m_jpegTail = job;
    pthread_cond_broadcast(&m_jpegCond);
    pthread_mutex_unlock(&m_lock);
}

void *ExynosCamera3::m_jpegThreadFunc(void *self)
{
    pthread_setname_np(pthread_self(), "Cam3Jpeg");
    ((ExynosCamera3 *)self)->m_jpegLoop();
    return NULL;
}

void ExynosCamera3::m_jpegLoop()
{
    pthread_mutex_lock(&m_lock);
    while (!m_exitJpeg || m_jpegHead) {
        if (!m_jpegHead) {
            pthread_cond_wait(&m_jpegCond, &m_lock);
            continue;
        }
        jpeg_job_t *job = m_jpegHead;
        m_jpegHead = job->next;
        if (!m_jpegHead)
            m_jpegTail = NULL;
        m_jpegBusy = true;
        pthread_mutex_unlock(&m_lock);

        int res = m_fillOutput(&job->buffer, -1, job->stillIndex, job->settings);
        m_releaseFrame(&m_stillPool, job->stillIndex);
        job->buffer.status = (res == 0) ? CAMERA3_BUFFER_STATUS_OK : CAMERA3_BUFFER_STATUS_ERROR;
        job->buffer.acquire_fence = -1;
        job->buffer.release_fence = -1;
        if (res != 0)
            m_notifyBufferError(job->frameNumber, job->buffer.stream);

        camera3_capture_result_t result;
        memset(&result, 0, sizeof(result));
        result.frame_number = job->frameNumber;
        result.result = NULL;
        result.num_output_buffers = 1;
        result.output_buffers = &job->buffer;
        result.partial_result = 0;
        m_callbackOps->process_capture_result(m_callbackOps, &result);
        free_camera_metadata(job->settings);
        delete job;

        pthread_mutex_lock(&m_lock);
        m_jpegBusy = false;
        pthread_cond_broadcast(&m_jpegCond);
    }
    pthread_mutex_unlock(&m_lock);
}

/* Waits until every queued JPEG has been returned. */
void ExynosCamera3::m_waitJpegIdle()
{
    pthread_mutex_lock(&m_lock);
    while (m_jpegHead || m_jpegBusy)
        pthread_cond_wait(&m_jpegCond, &m_lock);
    pthread_mutex_unlock(&m_lock);
}

/* Zoom: the HAL 2.0 module takes only the width of the crop region and
 * centres a crop of the preview's shape itself (CENTER_ONLY). */
int32_t ExynosCamera3::m_cropWidthFor(const camera_metadata_t *settings)
{
    camera_metadata_ro_entry_t entry;
    int32_t width = m_sensorW;

    if (find_camera_metadata_ro_entry(settings, ANDROID_SCALER_CROP_REGION, &entry) == 0
            && entry.count >= 4 && entry.data.i32[2] > 0)
        width = entry.data.i32[2];
    if (width < m_sensorW / MAX_DIGITAL_ZOOM)
        width = m_sensorW / MAX_DIGITAL_ZOOM;
    if (width > m_sensorW)
        width = m_sensorW;
    return width & ~1;
}

void ExynosCamera3::m_centeredCrop(int32_t cropWidth, int32_t crop[4])
{
    /* the picture is 4:3 (the still's shape), also on the square front sensor */
    int32_t height = (int32_t)((int64_t)cropWidth * m_stillH / m_stillW) & ~1;
    crop[0] = ((m_sensorW - cropWidth) / 2) & ~1;
    crop[1] = ((m_sensorH - height) / 2) & ~1;
    crop[2] = cropWidth;
    crop[3] = height;
}

/* The scene counts as dark when auto exposure has run out of exposure
 * time (the HAL 2.0 module caps it at 1/15 s). */
bool ExynosCamera3::m_sceneIsDark()
{
    pthread_mutex_lock(&m_lock);
    bool dark = m_lastExposureNs >= DARK_EXPOSURE_NS;
    pthread_mutex_unlock(&m_lock);
    return dark;
}

void ExynosCamera3::m_waitPreviewFrames(int count, int timeoutMs)
{
    pthread_mutex_lock(&m_lock);
    uint32_t target = m_previewPool.seq + count;
    pthread_mutex_unlock(&m_lock);
    for (int waited = 0; waited < timeoutMs; waited += 10) {
        pthread_mutex_lock(&m_lock);
        bool done = m_previewPool.seq >= target;
        pthread_mutex_unlock(&m_lock);
        if (done)
            return;
        usleep(10000);
    }
}

/* Apps that leave continuous autofocus running often take a picture without
 * an AF trigger. A picture taken while the lens is still moving is soft, so
 * give a scan in progress a short time to settle first. */
void ExynosCamera3::m_waitForPassiveFocus()
{
    int waited = 0;

    pthread_mutex_lock(&m_lock);
    bool continuous = (m_afMode == ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE
                    || m_afMode == ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO);
    while (continuous && m_afState == ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN
            && waited < AF_SETTLE_TIMEOUT_MS) {
        pthread_mutex_unlock(&m_lock);
        usleep(20000);
        waited += 20;
        pthread_mutex_lock(&m_lock);
    }
    uint8_t afState = m_afState;
    pthread_mutex_unlock(&m_lock);
    if (waited > 0)
        ALOGD("(%s): waited %d ms for autofocus, state %d", __FUNCTION__, waited, afState);
}

/* Copies the preview frame, or encodes the still, into one HAL 3 buffer. */
int ExynosCamera3::m_fillOutput(camera3_stream_buffer_t *out, int previewIndex, int stillIndex,
                                const camera_metadata_t *settings, const uint8_t *const *previewPlanes)
{
    const private_handle_t *h = (const private_handle_t *)*out->buffer;
    plane_layout_t layout;
    void *map[3] = { NULL, NULL, NULL };
    bool ownMap[3] = { false, false, false };
    int res = -1;

    if (getPlaneLayout(h, &layout) != 0) {
        ALOGE("(%s): unsupported buffer format 0x%x", __FUNCTION__, h->format);
        return -1;
    }
    /* Mapping a buffer for every frame costs more than the copy, so plane
     * 0 comes from gralloc, which maps a buffer once and keeps it mapped
     * until the buffer is freed, and further planes from m_planeMaps.
     * gralloc leaves base unset until the first lock of a buffer: a buffer
     * seen for the first time may reuse the handle of a freed one. */
    if (m_grallocModule) {
        bool fresh = (h->base == NULL);
        void *vaddr = NULL;
        if (m_grallocModule->lock(m_grallocModule, *out->buffer, GRALLOC_USAGE_SW_WRITE_OFTEN,
                0, 0, out->stream->width, out->stream->height, &vaddr) == 0) {
            if (vaddr && layout.mapSize[0] <= (size_t)h->size)
                map[0] = vaddr;
        }
        if (layout.numPlanes > 1 && (layout.mapSize[1] || layout.mapSize[2]))
            m_mapExtraPlanes(*out->buffer, layout.fd, layout.mapSize, fresh, map);
    }
    for (int p = 0; p < layout.numPlanes; p++) {
        if (layout.mapSize[p] == 0 || map[p])
            continue;
        map[p] = mmap(NULL, layout.mapSize[p], PROT_READ | PROT_WRITE, MAP_SHARED, layout.fd[p], 0);
        if (map[p] == MAP_FAILED) {
            ALOGE("(%s): cannot map plane %d: %s", __FUNCTION__, p, strerror(errno));
            map[p] = NULL;
            goto done;
        }
        ownMap[p] = true;
    }

    if (out->stream->format == HAL_PIXEL_FORMAT_BLOB) {
        camera_metadata_ro_entry_t entry;
        int quality = 95, orientation = 0;
        size_t capacity = layout.mapSize[0];
        size_t jpegSize = 0;
        uint8_t *dst = (uint8_t *)map[0];

        if (stillIndex < 0)
            goto done;
        if (find_camera_metadata_ro_entry(settings, ANDROID_JPEG_QUALITY, &entry) == 0 && entry.count)
            quality = entry.data.u8[0];
        if (find_camera_metadata_ro_entry(settings, ANDROID_JPEG_ORIENTATION, &entry) == 0 && entry.count)
            orientation = entry.data.i32[0];
        int thumbW = 0, thumbH = 0, thumbQuality = 90;
        if (find_camera_metadata_ro_entry(settings, ANDROID_JPEG_THUMBNAIL_SIZE, &entry) == 0 && entry.count >= 2) {
            thumbW = entry.data.i32[0];
            thumbH = entry.data.i32[1];
        }
        if (find_camera_metadata_ro_entry(settings, ANDROID_JPEG_THUMBNAIL_QUALITY, &entry) == 0 && entry.count)
            thumbQuality = entry.data.u8[0];

        int64_t start = monotonicNs();
        /* The full-resolution stream is not zoomed: crop it here. */
        int32_t cropWidth = m_cropWidthFor(settings);
        int cw = ((int64_t)m_stillW * cropWidth / m_sensorW) & ~1;
        int ch = ((int64_t)m_stillH * cropWidth / m_sensorW) & ~1;
        /* a still of another shape than the preview: crop to its shape */
        int dw = out->stream->width, dh = out->stream->height;
        if ((int64_t)dw * ch > (int64_t)dh * cw)
            ch = (int)((int64_t)cw * dh / dw) & ~1;
        else if ((int64_t)dw * ch < (int64_t)dh * cw)
            cw = (int)((int64_t)ch * dw / dh) & ~1;
        int cx = ((m_stillW - cw) / 2) & ~1;
        int cy = (m_stillH - ch) / 2;
        int stride = m_stillPool.width * 2;
        const uint8_t *src = (const uint8_t *)m_stillPool.virt[stillIndex][0] + cy * stride + cx * 2;
        res = ExynosCamera3EncodeJpeg(src, stride, cw, ch, out->stream->width, out->stream->height,
            quality, orientation, thumbW, thumbH, thumbQuality,
            dst, capacity - sizeof(camera3_jpeg_blob_t), &jpegSize);
        if (res == 0) {
            camera3_jpeg_blob_t *blob = (camera3_jpeg_blob_t *)(dst + capacity - sizeof(camera3_jpeg_blob_t));
            blob->jpeg_blob_id = CAMERA3_JPEG_BLOB_ID;
            blob->jpeg_size = jpegSize;
            ALOGD("(%s): JPEG %dx%d from %dx%d, %zu bytes, quality %d, orientation %d, %lld ms", __FUNCTION__,
                out->stream->width, out->stream->height, cw, ch, jpegSize, quality, orientation,
                (long long)((monotonicNs() - start) / 1000000));
        }
    } else {
        if (previewIndex < 0)
            goto done;
        const hal2_buffer_pool_t *src = &m_previewPool;
        const uint8_t *sy = (const uint8_t *)src->virt[previewIndex][0];
        const uint8_t *su = (const uint8_t *)src->virt[previewIndex][1];   /* Cb */
        const uint8_t *sv = (const uint8_t *)src->virt[previewIndex][2];   /* Cr */
        if (previewPlanes) {
            sy = previewPlanes[0];
            su = previewPlanes[1];
            sv = previewPlanes[2];
        }
        int sStride = ALIGN_UP(src->width, 32);
        int sCStride = ALIGN_UP(sStride / 2, 16);
        int sw = src->width, sh = src->height;
        int dw = out->stream->width, dh = out->stream->height;

        switch (h->format) {
        case HAL_PIXEL_FORMAT_EXYNOS_YV12:
            ExynosCamera3ScalePlane(sy, sStride, sw, sh, (uint8_t *)map[0], layout.stride[0], dw, dh);
            ExynosCamera3ScalePlane(su, sCStride, sw / 2, sh / 2, (uint8_t *)map[1], layout.stride[1], dw / 2, dh / 2);
            ExynosCamera3ScalePlane(sv, sCStride, sw / 2, sh / 2, (uint8_t *)map[2], layout.stride[2], dw / 2, dh / 2);
            res = 0;
            break;
        case HAL_PIXEL_FORMAT_YV12: {
            uint8_t *base = (uint8_t *)map[0];
            ExynosCamera3ScalePlane(sy, sStride, sw, sh, base, layout.stride[0], dw, dh);
            ExynosCamera3ScalePlane(sv, sCStride, sw / 2, sh / 2, base + layout.offset[1], layout.stride[1], dw / 2, dh / 2);
            ExynosCamera3ScalePlane(su, sCStride, sw / 2, sh / 2, base + layout.offset[2], layout.stride[2], dw / 2, dh / 2);
            res = 0;
            break;
        }
        case HAL_PIXEL_FORMAT_YCbCr_420_888: {
            uint8_t *base = (uint8_t *)map[0];
            ExynosCamera3ScalePlane(sy, sStride, sw, sh, base, layout.stride[0], dw, dh);
            ExynosCamera3InterleavePlanes(sv, su, sCStride, sw / 2, sh / 2, base + layout.offset[1],
                layout.stride[1], dw / 2, dh / 2);
            res = 0;
            break;
        }
        case HAL_PIXEL_FORMAT_YCbCr_420_SP:
            ExynosCamera3ScalePlane(sy, sStride, sw, sh, (uint8_t *)map[0], layout.stride[0], dw, dh);
            ExynosCamera3InterleavePlanes(su, sv, sCStride, sw / 2, sh / 2, (uint8_t *)map[1], layout.stride[1], dw / 2, dh / 2);
            res = 0;
            break;
        default:
            ALOGE("(%s): cannot fill format 0x%x", __FUNCTION__, h->format);
            break;
        }
    }

done:
    for (int p = 0; p < layout.numPlanes; p++)
        if (ownMap[p])
            munmap(map[p], layout.mapSize[p]);
    /* gralloc unlock flushes the CPU's writes for the next user */
    if (m_grallocModule)
        m_grallocModule->unlock(m_grallocModule, *out->buffer);
    return res;
}

/* Finds or makes the mappings of planes 1 and 2 of an output buffer whose
 * planes are separate allocations. Called from the worker thread; the maps
 * are dropped when streams are configured and when the device closes. */
bool ExynosCamera3::m_mapExtraPlanes(buffer_handle_t handle, const int *fd, const size_t *size,
                                     bool fresh, void **map)
{
    plane_map_t *e = NULL;

    pthread_mutex_lock(&m_planeMapLock);
    for (int i = 0; i < NUM_PLANE_MAPS; i++) {
        plane_map_t *c = &m_planeMaps[i];
        if (c->handle == handle && c->fd[1] == fd[1] && c->fd[2] == fd[2]
                && c->size[1] == size[1] && c->size[2] == size[2]) {
            e = c;
            break;
        }
    }
    if (e && fresh) {
        /* the same handle and descriptors, but a new buffer */
        for (int p = 1; p < 3; p++)
            if (e->map[p])
                munmap(e->map[p], e->size[p]);
        memset(e, 0, sizeof(*e));
        e = NULL;
    }
    if (!e) {
        e = &m_planeMaps[m_nextPlaneMap];
        m_nextPlaneMap = (m_nextPlaneMap + 1) % NUM_PLANE_MAPS;
        for (int p = 1; p < 3; p++)
            if (e->map[p])
                munmap(e->map[p], e->size[p]);
        memset(e, 0, sizeof(*e));
        for (int p = 1; p < 3; p++) {
            if (size[p] == 0)
                continue;
            void *m = mmap(NULL, size[p], PROT_READ | PROT_WRITE, MAP_SHARED, fd[p], 0);
            if (m == MAP_FAILED) {
                ALOGE("(%s): cannot map plane %d: %s", __FUNCTION__, p, strerror(errno));
                for (int q = 1; q < p; q++)
                    if (e->map[q])
                        munmap(e->map[q], e->size[q]);
                memset(e, 0, sizeof(*e));
                pthread_mutex_unlock(&m_planeMapLock);
                return false;
            }
            e->map[p] = m;
            e->size[p] = size[p];
            e->fd[p] = fd[p];
        }
        e->handle = handle;
    }
    map[1] = e->map[1];
    map[2] = e->map[2];
    pthread_mutex_unlock(&m_planeMapLock);
    return true;
}

void ExynosCamera3::m_clearPlaneMaps()
{
    pthread_mutex_lock(&m_planeMapLock);
    for (int i = 0; i < NUM_PLANE_MAPS; i++) {
        for (int p = 1; p < 3; p++)
            if (m_planeMaps[i].map[p])
                munmap(m_planeMaps[i].map[p], m_planeMaps[i].size[p]);
    }
    memset(m_planeMaps, 0, sizeof(m_planeMaps));
    m_nextPlaneMap = 0;
    pthread_mutex_unlock(&m_planeMapLock);
}

/* ---- continuous video focus -------------------------------------------- */

#define VIDEO_AF_INTERVAL       6       /* frames between samples */
#define VIDEO_AF_SETTLE         2       /* samples skipped after the lens stops */
#define VIDEO_AF_REFERENCE      5       /* samples averaged as the reference */
#define VIDEO_AF_CHANGED        6       /* samples in a row that differ: over a second */
#define VIDEO_AF_ROWS           24
#define VIDEO_AF_MIN_HOLD_NS    2000000000LL
#define VIDEO_AF_NO_SCAN_NS     1500000000LL

/* While the lens is held for continuous video, compares the detail and
 * brightness of a few rows of the frame with what they were when the lens
 * stopped. A lasting change is a new scene or a subject that has moved:
 * the module is then given continuous focus again until it reports focus. */
void ExynosCamera3::m_watchVideoFocus(int previewIndex)
{
    pthread_mutex_lock(&m_lock);
    /* no scan since the lens was let go: the module finds it in focus */
    if (!m_videoAfHeld && m_afMode == ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO
            && m_afState == ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED
            && monotonicNs() - m_videoAfFreeSince > VIDEO_AF_NO_SCAN_NS)
        m_videoAfHeld = true;
    bool held = m_videoAfHeld && m_afMode == ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO;
    pthread_mutex_unlock(&m_lock);
    if (!held) {
        m_videoAfSamples = 0;
        m_videoAfHeldSince = 0;
        return;
    }
    if (m_videoAfSamples == 0 && m_videoAfHeldSince == 0)
        m_videoAfHeldSince = monotonicNs();
    if (++m_videoAfFrame < VIDEO_AF_INTERVAL)
        return;
    m_videoAfFrame = 0;

    const hal2_buffer_pool_t *pool = &m_previewPool;
    const uint8_t *y = (const uint8_t *)pool->virt[previewIndex][0];
    int w = pool->width, h = pool->height;
    int stride = ALIGN_UP(w, 32);
    uint8_t row[1920];
    uint64_t sharp = 0, luma = 0;
    if (!y || w > (int)sizeof(row))
        return;
    for (int r = 0; r < VIDEO_AF_ROWS; r++) {
        /* the module's buffers are uncached: read each row once */
        memcpy(row, y + (size_t)(h * (r + 1) / (VIDEO_AF_ROWS + 1)) * stride, w);
        for (int x = 0; x + 2 < w; x += 2) {
            int d = row[x] - row[x + 2];
            sharp += d < 0 ? -d : d;
            luma += row[x];
        }
    }

    int n = m_videoAfSamples++;
    if (n < VIDEO_AF_SETTLE) {
        m_videoAfSharp = m_videoAfLuma = 0;
        m_videoAfOff = 0;
        return;
    }
    if (n < VIDEO_AF_SETTLE + VIDEO_AF_REFERENCE) {
        m_videoAfSharp += sharp;
        m_videoAfLuma += luma;
        if (n == VIDEO_AF_SETTLE + VIDEO_AF_REFERENCE - 1) {
            m_videoAfSharp /= VIDEO_AF_REFERENCE;
            m_videoAfLuma /= VIDEO_AF_REFERENCE;
        }
        return;
    }
    /* by 30% either way */
    bool changed = sharp * 10 < m_videoAfSharp * 7 || sharp * 10 > m_videoAfSharp * 13
                || luma * 10 < m_videoAfLuma * 7 || luma * 10 > m_videoAfLuma * 13;
    m_videoAfOff = changed ? m_videoAfOff + 1 : 0;
    if (m_videoAfOff < VIDEO_AF_CHANGED || monotonicNs() - m_videoAfHeldSince < VIDEO_AF_MIN_HOLD_NS)
        return;

    ALOGD("(%s): scene changed (detail %llu%%, brightness %llu%% of when focused): focusing again", __FUNCTION__,
        (unsigned long long)(m_videoAfSharp ? sharp * 100 / m_videoAfSharp : 0),
        (unsigned long long)(m_videoAfLuma ? luma * 100 / m_videoAfLuma : 0));
    pthread_mutex_lock(&m_lock);
    if (m_videoAfHeld && m_afMode == ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO) {
        m_videoAfHeld = false;
        m_videoAfScanSeen = false;
        m_videoAfFreeSince = monotonicNs();
        m_afState = ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN;
    }
    pthread_mutex_unlock(&m_lock);
    m_videoAfSamples = 0;
}

/* ---- copying by GScaler ------------------------------------------------ */

static const int kGscUnits[NUM_GSC_UNITS] = { 1, 2 };
#define GSC_TIMEOUT_MS  3000

static void describeGscImage(const private_handle_t *h, int w, int ht, exynos_gsc_img *img)
{
    memset(img, 0, sizeof(*img));
    img->w = w;
    img->h = ht;
    img->fw = h->stride;
    img->fh = h->vstride;
    img->format = h->format;
    img->yaddr = h->fd;
    if (h->format == HAL_PIXEL_FORMAT_EXYNOS_YV12) {
        /* V4L2's YVU420M: Y, Cr, Cb */
        img->uaddr = h->fd2;
        img->vaddr = h->fd1;
    } else {
        img->uaddr = h->fd1;
        img->vaddr = h->fd2;
    }
    /* the GScaler syncs the CPU cache for buffers an app will read */
    img->cacheable = ((h->flags & GRALLOC_USAGE_SW_READ_MASK) == GRALLOC_USAGE_SW_READ_OFTEN);
    img->acquireFenceFd = -1;
    img->releaseFenceFd = -1;
}

void ExynosCamera3::m_gscDisable(const char *why)
{
    ALOGW("(%s): %s: copying frames on the CPU instead", __FUNCTION__, why);
    m_gscDisabled = true;
    m_gscClose();
}

void ExynosCamera3::m_gscClose()
{
    for (int i = 0; i < NUM_GSC_UNITS; i++) {
        if (m_gscUnits[i].gsc) {
            exynos_gsc_stop_exclusive(m_gscUnits[i].gsc);
            exynos_gsc_destroy(m_gscUnits[i].gsc);
        }
    }
    memset(m_gscUnits, 0, sizeof(m_gscUnits));
}

/* Starts the copy of a preview frame into an output buffer on one GScaler
 * unit. Returns false if this output has to be copied on the CPU. */
bool ExynosCamera3::m_gscStart(int unit, int previewIndex, const camera3_stream_buffer_t *out)
{
    const private_handle_t *src = (const private_handle_t *)m_previewPool.handles[previewIndex];
    const private_handle_t *dst = (const private_handle_t *)*out->buffer;
    gsc_unit_t *u = &m_gscUnits[unit];
    exynos_gsc_img s, d;

    if (m_gscDisabled)
        return false;
    if (dst->format != HAL_PIXEL_FORMAT_EXYNOS_YV12 && dst->format != HAL_PIXEL_FORMAT_YCbCr_420_SP)
        return false;
    if (!u->gsc) {
        u->gsc = exynos_gsc_create_exclusive(kGscUnits[unit], GSC_M2M_MODE, GSC_DUMMY, false);
        if (!u->gsc) {
            m_gscDisable("cannot open the GScaler");
            return false;
        }
        u->configured = false;
    }
    describeGscImage(src, m_previewPool.width, m_previewPool.height, &s);
    describeGscImage(dst, out->stream->width, out->stream->height, &d);

    int key[10] = { (int)s.w, (int)s.h, (int)s.fw, (int)s.fh, (int)d.w, (int)d.h, (int)d.fw, (int)d.fh,
                    (int)d.format, (int)d.cacheable };
    if (!u->configured || memcmp(key, u->key, sizeof(key)) != 0) {
        if (exynos_gsc_stop_exclusive(u->gsc) < 0 || exynos_gsc_config_exclusive(u->gsc, &s, &d) < 0) {
            m_gscDisable("cannot configure the GScaler");
            return false;
        }
        memcpy(u->key, key, sizeof(key));
        u->configured = true;
        ALOGD("(%s): unit %d: %dx%d to %dx%d format 0x%x", __FUNCTION__, kGscUnits[unit],
            s.w, s.h, d.w, d.h, d.format);
    }
    if (exynos_gsc_run_exclusive(u->gsc, &s, &d) < 0) {
        m_gscDisable("cannot run the GScaler");
        return false;
    }
    /* the copy is waited for in m_gscFinish(), not through these */
    if (s.releaseFenceFd >= 0)
        close(s.releaseFenceFd);
    if (d.releaseFenceFd >= 0)
        close(d.releaseFenceFd);
    return true;
}

bool ExynosCamera3::m_gscFinish(int unit)
{
    m_armWatchdog("GScaler", GSC_TIMEOUT_MS);
    int res = exynos_gsc_wait_frame_done_exclusive(m_gscUnits[unit].gsc);
    m_disarmWatchdog();
    if (res < 0) {
        m_gscDisable("the GScaler did not finish a frame");
        return false;
    }
    return true;
}

/* Copies a preview frame out of the module's uncached buffer in one pass. */
bool ExynosCamera3::m_copyPreviewFrame(int index, const uint8_t *planes[3])
{
    const hal2_buffer_pool_t *pool = &m_previewPool;
    size_t total = 0;

    for (int p = 0; p < 3; p++)
        total += pool->virtSize[index][p];
    if (total > m_frameCopySize) {
        uint8_t *buf = (uint8_t *)realloc(m_frameCopy, total);
        if (!buf)
            return false;
        m_frameCopy = buf;
        m_frameCopySize = total;
    }
    uint8_t *dst = m_frameCopy;
    for (int p = 0; p < 3; p++) {
        if (!pool->virt[index][p])
            return false;
        memcpy(dst, pool->virt[index][p], pool->virtSize[index][p]);
        planes[p] = dst;
        dst += pool->virtSize[index][p];
    }
    return true;
}

/* ---- HAL 2.0 module control ----------------------------------------- */

int ExynosCamera3::m_allocPool(hal2_buffer_pool_t *pool, const char *name, int width, int height, int format)
{
    memset(pool, 0, sizeof(*pool));
    pool->ops.dequeue_buffer = HAL2_dequeueBuffer;
    pool->ops.enqueue_buffer = HAL2_enqueueBuffer;
    pool->ops.cancel_buffer  = HAL2_cancelBuffer;
    pool->ops.set_crop       = HAL2_setCrop;
    pool->owner   = this;
    pool->name    = name;
    pool->width   = width;
    pool->height  = height;
    pool->format  = format;
    pool->latest  = -1;
    pool->reading = -1;

    for (int i = 0; i < NUM_HAL2_BUFFERS; i++) {
        int stride = 0;
        plane_layout_t layout;
        int res = m_allocDevice->alloc(m_allocDevice, width, height, format,
                                       GRALLOC_USAGE_SW_WRITE_OFTEN, &pool->handles[i], &stride);
        if (res != 0) {
            ALOGE("(%s): %s: cannot allocate buffer %d (%dx%d format 0x%x): %d", __FUNCTION__,
                name, i, width, height, format, res);
            m_freePool(pool);
            return -ENOMEM;
        }
        pool->count++;
        getPlaneLayout((const private_handle_t *)pool->handles[i], &layout);
        for (int p = 0; p < layout.numPlanes; p++) {
            pool->virtSize[i][p] = layout.mapSize[p];
            pool->virt[i][p] = mmap(NULL, layout.mapSize[p], PROT_READ | PROT_WRITE, MAP_SHARED,
                                    layout.fd[p], 0);
            if (pool->virt[i][p] == MAP_FAILED) {
                ALOGE("(%s): %s: cannot map buffer %d plane %d", __FUNCTION__, name, i, p);
                pool->virt[i][p] = NULL;
                m_freePool(pool);
                return -ENOMEM;
            }
        }
        pool->isFree[i] = true;
    }
    ALOGD("(%s): %s: %d buffers of %dx%d format 0x%x", __FUNCTION__, name, pool->count,
        width, height, format);
    return 0;
}

void ExynosCamera3::m_freePool(hal2_buffer_pool_t *pool)
{
    for (int i = 0; i < pool->count; i++) {
        for (int p = 0; p < 3; p++) {
            if (pool->virt[i][p])
                munmap(pool->virt[i][p], pool->virtSize[i][p]);
            pool->virt[i][p] = NULL;
        }
        if (pool->handles[i])
            m_allocDevice->free(m_allocDevice, pool->handles[i]);
        pool->handles[i] = NULL;
    }
    pool->count = 0;
}

/* The HAL 2.0 module's stop and start paths wait without timeouts. If
 * one hangs, the camera can only be recovered by restarting the process
 * that hosts it (cameraserver, which init restarts), so the watchdog
 * ends the process when an armed deadline passes. */
void *ExynosCamera3::m_watchdogThreadFunc(void *self)
{
    ((ExynosCamera3 *)self)->m_watchdogLoop();
    return NULL;
}

void ExynosCamera3::m_watchdogLoop()
{
    pthread_mutex_lock(&m_watchdogLock);
    while (!m_exitWatchdog) {
        struct timespec deadline;
        deadlineAfterMs(&deadline, 500);
        pthread_cond_timedwait(&m_watchdogCond, &m_watchdogLock, &deadline);
        if (m_watchdogDeadline && monotonicNs() > m_watchdogDeadline)
            LOG_ALWAYS_FATAL("(%s): HAL2 %s hung; restarting the camera process",
                __FUNCTION__, m_watchdogWhat ? m_watchdogWhat : "call");
    }
    pthread_mutex_unlock(&m_watchdogLock);
}

void ExynosCamera3::m_armWatchdog(const char *what, int timeoutMs)
{
    pthread_mutex_lock(&m_watchdogLock);
    m_watchdogWhat = what;
    m_watchdogDeadline = monotonicNs() + (int64_t)timeoutMs * 1000000LL;
    pthread_mutex_unlock(&m_watchdogLock);
}

void ExynosCamera3::m_disarmWatchdog()
{
    pthread_mutex_lock(&m_watchdogLock);
    m_watchdogDeadline = 0;
    m_watchdogWhat = NULL;
    pthread_mutex_unlock(&m_watchdogLock);
}

int ExynosCamera3::m_startHal2()
{
    m_armWatchdog("start", WATCHDOG_START_MS);
    int res = m_startHal2Locked();
    m_disarmWatchdog();
    return res;
}

void ExynosCamera3::m_stopHal2()
{
    m_armWatchdog("stop", WATCHDOG_STOP_MS);
    m_stopHal2Locked();
    m_disarmWatchdog();
}

int ExynosCamera3::m_startHal2Locked()
{
    char id[4];
    hw_device_t *dev = NULL;
    uint32_t streamId, formatActual, usage, maxBuffers;
    int res;

    ALOGD("(%s): camera %d, preview %dx%d, still %d", __FUNCTION__, m_cameraId,
        m_previewW, m_previewH, m_needStillStream);

    snprintf(id, sizeof(id), "%d", m_cameraId);
    res = m_hal2Module->common.methods->open(&m_hal2Module->common, id, &dev);
    if (res != 0 || !dev) {
        ALOGE("(%s): HAL2 open failed: %d", __FUNCTION__, res);
        return -ENODEV;
    }
    m_hal2 = (camera2_device_t *)dev;

    pthread_mutex_lock(&m_lock);
    m_hal2FrameCount = 0;
#ifdef EXYNOS_CAMERA3_TEST_HOOKS
    m_testStalled = false;
#endif
    m_requestsInFlight = 0;
    m_stopHal2Requests = false;
    m_stillWanted = false;
    m_convergeFrames = AE_CONVERGE_FRAMES;
    m_afState = ANDROID_CONTROL_AF_STATE_INACTIVE;
    m_videoAfHeld = false;
    m_videoAfScanSeen = false;
    m_videoAfFreeSince = monotonicNs();
    pthread_mutex_unlock(&m_lock);

    m_hal2->ops->set_notify_callback(m_hal2, HAL2_notify, this);
    m_hal2->ops->set_request_queue_src_ops(m_hal2, &m_requestSrc.ops);
    m_hal2->ops->set_frame_queue_dst_ops(m_hal2, &m_frameDst.ops);
    res = m_hal2->ops->construct_default_request(m_hal2, CAMERA2_TEMPLATE_PREVIEW, &m_hal2Template);
    if (res != 0 || !m_hal2Template) {
        ALOGE("(%s): HAL2 default request failed: %d", __FUNCTION__, res);
        goto fail_close;
    }

    if (m_allocPool(&m_previewPool, "preview", m_previewW, m_previewH, HAL_PIXEL_FORMAT_EXYNOS_YV12) != 0)
        goto fail_close;
    res = m_hal2->ops->allocate_stream(m_hal2, m_previewW, m_previewH, HAL_PIXEL_FORMAT_IMPLEMENTATION_DEFINED,
        &m_previewPool.ops, &streamId, &formatActual, &usage, &maxBuffers);
    if (res != 0 || streamId != HAL2_STREAM_ID_PREVIEW) {
        ALOGE("(%s): HAL2 preview stream failed: %d (id %u)", __FUNCTION__, res, streamId);
        goto fail_close;
    }
    m_previewPool.streamId = streamId;
    res = m_hal2->ops->register_stream_buffers(m_hal2, streamId, m_previewPool.count, m_previewPool.handles);
    if (res != 0) {
        ALOGE("(%s): HAL2 preview buffers rejected: %d", __FUNCTION__, res);
        goto fail_close;
    }

    if (m_needStillStream) {
        if (m_allocPool(&m_stillPool, "still", m_sensorW, m_sensorH, HAL_PIXEL_FORMAT_YCbCr_422_I) != 0)
            goto fail_close;
        res = m_hal2->ops->allocate_stream(m_hal2, m_sensorW, m_sensorH, CAMERA2_HAL_PIXEL_FORMAT_ZSL,
            &m_stillPool.ops, &streamId, &formatActual, &usage, &maxBuffers);
        if (res != 0 || streamId != HAL2_STREAM_ID_ZSL) {
            ALOGE("(%s): HAL2 ZSL stream failed: %d (id %u)", __FUNCTION__, res, streamId);
            goto fail_close;
        }
        m_stillPool.streamId = streamId;
        res = m_hal2->ops->register_stream_buffers(m_hal2, streamId, m_stillPool.count, m_stillPool.handles);
        if (res != 0) {
            ALOGE("(%s): HAL2 ZSL buffers rejected: %d", __FUNCTION__, res);
            goto fail_close;
        }
    }

    m_hal2Running = true;
    m_hal2->ops->notify_request_queue_not_empty(m_hal2);
    return 0;

fail_close:
    /* No request has been queued, so the module's streams must not be
     * released (it crashes); closing the device tears them down. */
    m_hal2->common.close(&m_hal2->common);
    m_hal2 = NULL;
    if (m_hal2Template) {
        free_camera_metadata(m_hal2Template);
        m_hal2Template = NULL;
    }
    m_freePool(&m_previewPool);
    m_freePool(&m_stillPool);
    return -ENODEV;
}

void ExynosCamera3::m_stopHal2Locked()
{
    int waited = 0;

    ALOGD("(%s)", __FUNCTION__);
    /* The module crashes if a stream is released before any request. */
    while (waited < HAL2_DRAIN_TIMEOUT_MS) {
        pthread_mutex_lock(&m_lock);
        int started = m_hal2FrameCount;
        pthread_mutex_unlock(&m_lock);
        if (started > 0)
            break;
        usleep(10000);
        waited += 10;
    }
    pthread_mutex_lock(&m_lock);
    m_stopHal2Requests = true;
    m_stillWanted = false;
    pthread_mutex_unlock(&m_lock);
    while (waited < HAL2_DRAIN_TIMEOUT_MS && m_hal2->ops->get_in_progress_count(m_hal2) > 0) {
        usleep(10000);
        waited += 10;
    }
    if (waited >= HAL2_DRAIN_TIMEOUT_MS)
        ALOGE("(%s): HAL2 did not drain", __FUNCTION__);

    if (m_stillPool.count)
        m_hal2->ops->release_stream(m_hal2, m_stillPool.streamId);
    m_hal2->ops->release_stream(m_hal2, m_previewPool.streamId);
    m_hal2->common.close(&m_hal2->common);
    m_hal2 = NULL;

    pthread_mutex_lock(&m_lock);
    m_hal2Running = false;
    pthread_mutex_unlock(&m_lock);
    if (m_hal2Template) {
        free_camera_metadata(m_hal2Template);
        m_hal2Template = NULL;
    }
    m_freePool(&m_previewPool);
    m_freePool(&m_stillPool);
}

/* Takes the newest delivered frame of a pool, waiting for one if needed. */
int ExynosCamera3::m_waitFrame(hal2_buffer_pool_t *pool, int timeoutMs)
{
    struct timespec deadline;
    int index = -1;

    deadlineAfterMs(&deadline, timeoutMs);
    pthread_mutex_lock(&m_lock);
    while (pool->latest < 0) {
        if (pthread_cond_timedwait(&m_frameCond, &m_lock, &deadline) == ETIMEDOUT)
            break;
    }
    if (pool->latest >= 0) {
        index = pool->latest;
        pool->latest = -1;
        pool->reading = index;
        /* read with the frame: a newer frame may arrive once unlocked */
        pool->readingTimestamp = pool->latestTimestamp;
    }
    pthread_mutex_unlock(&m_lock);
    return index;
}

void ExynosCamera3::m_releaseFrame(hal2_buffer_pool_t *pool, int index)
{
    pthread_mutex_lock(&m_lock);
    pool->isFree[index] = true;
    if (pool->reading == index)
        pool->reading = -1;
    pthread_mutex_unlock(&m_lock);
}

/* ---- HAL 2.0 callbacks ------------------------------------------------- */

int ExynosCamera3::hal2Dequeue(hal2_buffer_pool_t *pool, buffer_handle_t **buffer)
{
    int found = -1;

    pthread_mutex_lock(&m_lock);
    for (int i = 0; i < pool->count; i++) {
        if (pool->isFree[i]) {
            pool->isFree[i] = false;
            found = i;
            break;
        }
    }
    pthread_mutex_unlock(&m_lock);
    if (found < 0) {
        *buffer = NULL;
        return -ENOMEM;
    }
    *buffer = &pool->handles[found];
    return 0;
}

static int poolIndexOf(const hal2_buffer_pool_t *pool, const buffer_handle_t *buffer)
{
    for (int i = 0; i < pool->count; i++)
        if (&pool->handles[i] == buffer || pool->handles[i] == *buffer)
            return i;
    return -1;
}

int ExynosCamera3::hal2Enqueue(hal2_buffer_pool_t *pool, int64_t timestamp, buffer_handle_t *buffer)
{
    pthread_mutex_lock(&m_lock);
    int i = poolIndexOf(pool, buffer);
    if (i >= 0) {
        if (pool->latest >= 0)
            pool->isFree[pool->latest] = true;
        pool->latest = i;
        pool->latestTimestamp = timestamp;
        pool->seq++;
        pthread_cond_broadcast(&m_frameCond);
    }
    pthread_mutex_unlock(&m_lock);
    ALOGV("(%s): %s frame %u in buffer %d", __FUNCTION__, pool->name, pool->seq, i);
    return i >= 0 ? 0 : -EINVAL;
}

int ExynosCamera3::hal2Cancel(hal2_buffer_pool_t *pool, buffer_handle_t *buffer)
{
    pthread_mutex_lock(&m_lock);
    int i = poolIndexOf(pool, buffer);
    if (i >= 0)
        pool->isFree[i] = true;
    pthread_mutex_unlock(&m_lock);
    return i >= 0 ? 0 : -EINVAL;
}

int ExynosCamera3::hal2RequestCount()
{
    pthread_mutex_lock(&m_lock);
    int n = m_stopHal2Requests ? 0 : 1;
    pthread_mutex_unlock(&m_lock);
    return n;
}

static void setI32(camera_metadata_t *m, uint32_t tag, const int32_t *v, size_t n)
{
    camera_metadata_entry_t e;
    if (find_camera_metadata_entry(m, tag, &e) == 0)
        delete_camera_metadata_entry(m, e.index);
    add_camera_metadata_entry(m, tag, v, n);
}

static void setU8(camera_metadata_t *m, uint32_t tag, uint8_t v)
{
    camera_metadata_entry_t e;
    if (find_camera_metadata_entry(m, tag, &e) == 0)
        delete_camera_metadata_entry(m, e.index);
    add_camera_metadata_entry(m, tag, &v, 1);
}

/* The HAL 2.0 module pulls one request per frame. Each asks for a preview
 * frame, and for a full-resolution frame when a still is wanted. Frame
 * counts must run 0, 1, 2, ... without gaps, and the default crop region
 * must be replaced by a four-value one. */
int ExynosCamera3::hal2DequeueRequest(camera_metadata_t **request)
{
    camera_metadata_t *m;
    int32_t frameCount;
    bool still;
    uint8_t afMode;

    pthread_mutex_lock(&m_lock);
    if (m_stopHal2Requests || !m_hal2Template) {
        pthread_mutex_unlock(&m_lock);
        *request = NULL;
        return 0;
    }
#ifdef EXYNOS_CAMERA3_TEST_HOOKS
    /* Test builds: stop feeding the module once, at the frame given in
     * EXYNOS_CAMERA3_TEST_STALL_AT, to exercise stall recovery. */
    static int stallAt = getenv("EXYNOS_CAMERA3_TEST_STALL_AT") ? atoi(getenv("EXYNOS_CAMERA3_TEST_STALL_AT")) : -1;
    if (stallAt >= 0 && m_hal2FrameCount >= stallAt) {
        stallAt = -1;
        m_testStalled = true;
    }
    if (m_testStalled) {
        pthread_mutex_unlock(&m_lock);
        *request = NULL;
        return 0;
    }
#endif
    frameCount = m_hal2FrameCount++;
    still = m_stillWanted;
    m_stillWanted = false;
    afMode = m_afMode;
    /* The image processor's continuous modes never settle while recording:
     * the lens moves back and forth about once a second. For continuous
     * video, let it focus once and then hold the lens; m_watchVideoFocus()
     * lets it focus again when the scene changes. */
    if (afMode == ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO)
        afMode = m_videoAfHeld ? ANDROID_CONTROL_AF_MODE_OFF : ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE;
    int32_t aeCompensation = m_aeCompensation;
    int32_t cropWidth = m_cropWidth;
    bool torch = m_torchMode || m_flashForStill;
    bool useScene = m_controlMode == ANDROID_CONTROL_MODE_USE_SCENE_MODE
            && m_sceneMode != ANDROID_CONTROL_SCENE_MODE_DISABLED;
    uint8_t sceneMode = useScene ? m_sceneMode : ANDROID_CONTROL_SCENE_MODE_DISABLED;
    uint8_t awbMode = m_awbMode;
    bool faceDetect = m_faceDetect;
    int32_t fpsRange[2] = { m_fpsRange[0], m_fpsRange[1] };
    int32_t afRegion[5];
    memcpy(afRegion, m_afRegion, sizeof(afRegion));
    m_requestsInFlight++;
    pthread_mutex_unlock(&m_lock);

    m = allocate_camera_metadata(get_camera_metadata_entry_count(m_hal2Template) + 16,
                                 get_camera_metadata_data_count(m_hal2Template) + 256);
    if (!m) {
        *request = NULL;
        return -ENOMEM;
    }
    append_camera_metadata(m, m_hal2Template);

    const int32_t outputs[] = { HAL2_STREAM_ID_PREVIEW, HAL2_STREAM_ID_ZSL };
    int32_t crop[4];
    m_centeredCrop(cropWidth, crop);
    const int32_t requestId = still ? 2 : 1;
    setI32(m, ANDROID_REQUEST_OUTPUT_STREAMS, outputs, still ? 2 : 1);
    setI32(m, ANDROID_REQUEST_FRAME_COUNT, &frameCount, 1);
    setI32(m, ANDROID_REQUEST_ID, &requestId, 1);
    setI32(m, ANDROID_SCALER_CROP_REGION, crop, 4);
    setU8(m, ANDROID_REQUEST_METADATA_MODE, ANDROID_REQUEST_METADATA_MODE_FULL);
    setU8(m, ANDROID_CONTROL_AF_MODE, afMode);
    setI32(m, ANDROID_CONTROL_AE_EXPOSURE_COMPENSATION, &aeCompensation, 1);
    if (m_hasFlash)
        setU8(m, ANDROID_FLASH_MODE, torch ? ANDROID_FLASH_MODE_TORCH : ANDROID_FLASH_MODE_OFF);
    if (afRegion[4] > 0)
        setI32(m, ANDROID_CONTROL_AF_REGIONS, afRegion, 5);
    setU8(m, ANDROID_CONTROL_MODE, useScene ? ANDROID_CONTROL_MODE_USE_SCENE_MODE : ANDROID_CONTROL_MODE_AUTO);
    setU8(m, ANDROID_CONTROL_SCENE_MODE, sceneMode);
    setU8(m, ANDROID_CONTROL_AWB_MODE, awbMode);
    /* the module sets the frame duration from the upper bound */
    setI32(m, ANDROID_CONTROL_AE_TARGET_FPS_RANGE, fpsRange, 2);
    /* The module only implements FULL face detection; SIMPLE results are a
     * subset of it. */
    setU8(m, ANDROID_STATISTICS_FACE_DETECT_MODE, faceDetect ? ANDROID_STATISTICS_FACE_DETECT_MODE_FULL
                                                             : ANDROID_STATISTICS_FACE_DETECT_MODE_OFF);
    /* In night mode a still-capture request starts the module's own
     * multi-frame night sequence, which, like its flash sequence, only
     * completes through the JPEG stream. Night stills are taken as ordinary
     * frames with the night exposure settings. */
    if (still && sceneMode != ANDROID_CONTROL_SCENE_MODE_NIGHT)
        setU8(m, ANDROID_CONTROL_CAPTURE_INTENT, ANDROID_CONTROL_CAPTURE_INTENT_STILL_CAPTURE);
    *request = m;
    return 0;
}

int ExynosCamera3::hal2FreeRequest(camera_metadata_t *request)
{
    if (request) {
        free_camera_metadata(request);
        pthread_mutex_lock(&m_lock);
        m_requestsInFlight--;
        pthread_mutex_unlock(&m_lock);
    }
    return 0;
}

int ExynosCamera3::hal2DequeueFrame(size_t entries, size_t bytes, camera_metadata_t **frame)
{
    *frame = allocate_camera_metadata(entries + 4, bytes + 64);
    return *frame ? 0 : -ENOMEM;
}

int ExynosCamera3::hal2CancelFrame(camera_metadata_t *frame)
{
    if (frame)
        free_camera_metadata(frame);
    return 0;
}

int ExynosCamera3::hal2EnqueueFrame(camera_metadata_t *frame)
{
    camera_metadata_entry_t entry;

    if (!frame)
        return 0;
    if (find_camera_metadata_entry(frame, ANDROID_CONTROL_AE_STATE, &entry) == 0 && entry.count) {
        pthread_mutex_lock(&m_lock);
        m_hal2AeState = entry.data.u8[0];
        pthread_mutex_unlock(&m_lock);
    }
    camera_metadata_entry_t rects, scores;
    bool haveRects = find_camera_metadata_entry(frame, ANDROID_STATISTICS_FACE_RECTANGLES, &rects) == 0;
    bool haveScores = find_camera_metadata_entry(frame, ANDROID_STATISTICS_FACE_SCORES, &scores) == 0;
    pthread_mutex_lock(&m_lock);
    if (m_faceDetect) {
        int n = 0;
        if (haveRects && haveScores) {
            n = rects.count / 4;
            if (n > (int)scores.count)
                n = scores.count;
            if (n > MAX_FACES)
                n = MAX_FACES;
            /* The module scales face positions from the preview to the
             * whole sensor, ignoring zoom and, on the square front sensor,
             * the 4:3 crop. Map them through the crop actually used. */
            int32_t crop[4];
            m_centeredCrop(m_cropWidth, crop);
            for (int i = 0; i < n * 4; i += 2) {
                m_faceRects[i] = crop[0] + (int32_t)((int64_t)rects.data.i32[i] * crop[2] / m_sensorW);
                m_faceRects[i + 1] = crop[1] + (int32_t)((int64_t)rects.data.i32[i + 1] * crop[3] / m_sensorH);
            }
            for (int i = 0; i < n; i++)
                m_faceScores[i] = scores.data.u8[i] < 1 ? 1 : scores.data.u8[i];
        }
        m_numFaces = n;
    }
    pthread_mutex_unlock(&m_lock);
    if (find_camera_metadata_entry(frame, ANDROID_SENSOR_EXPOSURE_TIME, &entry) == 0 && entry.count) {
        pthread_mutex_lock(&m_lock);
        m_lastExposureNs = entry.data.i64[0];
        pthread_mutex_unlock(&m_lock);
    }
    free_camera_metadata(frame);
    return 0;
}

void ExynosCamera3::hal2Notify(int32_t msgType, int32_t ext1, int32_t ext2, int32_t ext3)
{
    switch (msgType) {
    case CAMERA2_MSG_AUTOFOCUS:
        pthread_mutex_lock(&m_lock);
        if (m_videoAfHeld) {
            /* the lens is held: the module's state is no longer the app's */
            pthread_mutex_unlock(&m_lock);
            break;
        }
        if (m_afState != (uint8_t)ext1)
            ALOGD("(%s): AF state %d -> %d (mode %d, trigger %d)", __FUNCTION__, m_afState, ext1, m_afMode, ext2);
        m_afState = (uint8_t)ext1;
        if (m_afState == ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN)
            m_videoAfScanSeen = true;
        /* "focused" with no scan before it may be the state from before
         * the lens was let go: m_watchVideoFocus() holds it after a wait */
        if (m_afMode == ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO && m_videoAfScanSeen
                && m_afState == ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED) {
            ALOGV("(%s): continuous video focused: holding the lens", __FUNCTION__);
            m_videoAfHeld = true;
        }
        pthread_mutex_unlock(&m_lock);
        break;
    case CAMERA2_MSG_ERROR:
        ALOGE("(%s): HAL2 error %d (%d, %d)", __FUNCTION__, ext1, ext2, ext3);
        break;
    default:
        ALOGV("(%s): message %d (%d, %d, %d)", __FUNCTION__, msgType, ext1, ext2, ext3);
        break;
    }
}

}; // namespace android
