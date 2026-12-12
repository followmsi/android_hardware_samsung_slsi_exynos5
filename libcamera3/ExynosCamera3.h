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
 * \file      ExynosCamera3.h
 * \brief     Camera HAL 3.3 adapter over the Exynos5 camera HAL 2.0 module
 *
 * Android 10 no longer loads camera HAL 2.0 modules. This module presents
 * camera HAL 3.3 (LEGACY hardware level) to the camera provider and drives the unmodified
 * HAL 2.0 module (camera.exynos5.so) underneath, as the camera service of
 * Android 4.2 did. The HAL 2.0 module streams into buffers owned by this
 * module; each frame is copied (and for stills, JPEG encoded) into the
 * buffers of the HAL 3 request it completes.
 */

#ifndef EXYNOS_CAMERA3_H
#define EXYNOS_CAMERA3_H

#include <pthread.h>
#include <stdint.h>

#include <hardware/camera3.h>
#include <hardware/camera2.h>
#include <hardware/gralloc.h>
#include <system/camera_metadata.h>

#include "exynos_format.h"

namespace android {

#ifndef HAL2_MODULE_PATH
#define HAL2_MODULE_PATH            "/vendor/lib/hw/camera.exynos5.so"
#endif

#define NUM_HAL2_BUFFERS            (8)
#define NUM_MAX_HAL3_STREAMS        (3)
#define NUM_MAX_INFLIGHT_REQUESTS   (4)
#define MAX_DIGITAL_ZOOM            (4)
#define MAX_FACES                   (16)

/* HAL 2.0 stream ids used by camera.exynos5 */
#define HAL2_STREAM_ID_PREVIEW      (0)
#define HAL2_STREAM_ID_ZSL          (5)

/* Size of the frame the HAL 2.0 module delivers on its full-resolution
 * stream: the sensor width, and the height for a 4:3 picture. */
void ExynosCamera3GetStillSize(int sensorW, int sensorH, int *stillW, int *stillH);

/* Static characteristics and request templates (ExynosCamera3Metadata.cpp) */
camera_metadata_t *ExynosCamera3BuildStaticInfo(int cameraId, const camera_metadata_t *hal2Info);
camera_metadata_t *ExynosCamera3BuildDefaultRequest(const camera_metadata_t *staticInfo, int type);

class ExynosCamera3;

/* A set of buffers owned by the adapter and registered with one HAL 2.0
 * stream. The HAL 2.0 module dequeues and enqueues them through ops. */
typedef struct hal2_buffer_pool {
    camera2_stream_ops_t    ops;            /* must be first */
    ExynosCamera3          *owner;
    const char             *name;
    uint32_t                streamId;
    int                     width;
    int                     height;
    int                     format;
    int                     count;
    buffer_handle_t         handles[NUM_HAL2_BUFFERS];
    bool                    isFree[NUM_HAL2_BUFFERS];
    void                   *virt[NUM_HAL2_BUFFERS][3];
    size_t                  virtSize[NUM_HAL2_BUFFERS][3];
    int                     latest;         /* newest delivered frame, or -1 */
    int                     reading;        /* frame being copied out, or -1 */
    uint32_t                seq;            /* frames delivered so far */
    int64_t                 latestTimestamp;
    int64_t                 readingTimestamp; /* of the frame being copied out */
} hal2_buffer_pool_t;

/* Mappings of the extra planes of a HAL 3 output buffer whose planes are
 * separate allocations. Plane 0 is mapped by gralloc's lock(). */
#define NUM_PLANE_MAPS          16
typedef struct plane_map {
    buffer_handle_t         handle;
    int                     fd[3];
    void                   *map[3];
    size_t                  size[3];
} plane_map_t;

/* One GScaler unit, used to copy the preview frame into an output buffer by
 * DMA. The hardware composer has units 0 and 3; 1 and 2 are free. */
#define NUM_GSC_UNITS           2
typedef struct gsc_unit {
    void                   *gsc;            /* libexynosgscaler handle */
    int                     key[10];        /* the configuration it was given */
    bool                    configured;
} gsc_unit_t;

typedef struct hal2_request_src {
    camera2_request_queue_src_ops_t ops;    /* must be first */
    ExynosCamera3          *owner;
} hal2_request_src_t;

typedef struct hal2_frame_dst {
    camera2_frame_queue_dst_ops_t   ops;    /* must be first */
    ExynosCamera3          *owner;
} hal2_frame_dst_t;

typedef struct pending_request {
    uint32_t                frameNumber;
    camera_metadata_t      *settings;
    uint32_t                numBuffers;
    camera3_stream_buffer_t buffers[NUM_MAX_HAL3_STREAMS];
    struct pending_request *next;
} pending_request_t;

typedef struct jpeg_job {
    uint32_t                frameNumber;
    camera3_stream_buffer_t buffer;
    int                     stillIndex;
    camera_metadata_t      *settings;
    struct jpeg_job        *next;
} jpeg_job_t;

class ExynosCamera3 {
public:
    ExynosCamera3(int cameraId, camera_module_t *hal2Module,
                  const camera_metadata_t *staticInfo, const hw_module_t *module);
    ~ExynosCamera3();

    camera3_device_t       *getDevice() { return &m_device; }

    /* camera3_device_ops_t */
    int                     initialize(const camera3_callback_ops_t *callbackOps);
    int                     configureStreams(camera3_stream_configuration_t *streamList);
    const camera_metadata_t *constructDefaultRequestSettings(int type);
    int                     processCaptureRequest(camera3_capture_request_t *request);
    void                    dump(int fd);
    int                     flush();
    int                     closeDevice();

    /* HAL 2.0 callbacks */
    int                     hal2Dequeue(hal2_buffer_pool_t *pool, buffer_handle_t **buffer);
    int                     hal2Enqueue(hal2_buffer_pool_t *pool, int64_t timestamp, buffer_handle_t *buffer);
    int                     hal2Cancel(hal2_buffer_pool_t *pool, buffer_handle_t *buffer);
    int                     hal2RequestCount();
    int                     hal2DequeueRequest(camera_metadata_t **request);
    int                     hal2FreeRequest(camera_metadata_t *request);
    int                     hal2DequeueFrame(size_t entries, size_t bytes, camera_metadata_t **frame);
    int                     hal2CancelFrame(camera_metadata_t *frame);
    int                     hal2EnqueueFrame(camera_metadata_t *frame);
    void                    hal2Notify(int32_t msgType, int32_t ext1, int32_t ext2, int32_t ext3);

private:
    static void            *m_workerThreadFunc(void *self);
    void                    m_workerLoop();
    void                    m_handleRequest(pending_request_t *req);
    void                    m_failRequest(pending_request_t *req, bool notifyError);
    void                    m_applySettings(const camera_metadata_t *settings);
    void                    m_waitForPassiveFocus();
    bool                    m_sceneIsDark();
    void                    m_waitPreviewFrames(int count, int timeoutMs);
    int32_t                 m_cropWidthFor(const camera_metadata_t *settings);
    void                    m_centeredCrop(int32_t cropWidth, int32_t crop[4]);
    void                    m_notifyBufferError(uint32_t frameNumber, camera3_stream_t *stream);
    void                    m_queueJpeg(uint32_t frameNumber, const camera3_stream_buffer_t *buffer,
                                        int stillIndex, const camera_metadata_t *settings);
    static void            *m_jpegThreadFunc(void *self);
    void                    m_jpegLoop();
    void                    m_waitJpegIdle();
    camera_metadata_t      *m_buildResult(const camera_metadata_t *settings, int64_t timestamp);

    int                     m_startHal2();
    void                    m_stopHal2();
    int                     m_startHal2Locked();
    void                    m_stopHal2Locked();
    static void            *m_watchdogThreadFunc(void *self);
    void                    m_watchdogLoop();
    void                    m_armWatchdog(const char *what, int timeoutMs);
    void                    m_disarmWatchdog();
    int                     m_allocPool(hal2_buffer_pool_t *pool, const char *name,
                                        int width, int height, int format);
    void                    m_freePool(hal2_buffer_pool_t *pool);
    int                     m_waitFrame(hal2_buffer_pool_t *pool, int timeoutMs);
    void                    m_releaseFrame(hal2_buffer_pool_t *pool, int index);

    int                     m_fillOutput(camera3_stream_buffer_t *out, int previewIndex,
                                         int stillIndex, const camera_metadata_t *settings,
                                         const uint8_t *const *previewPlanes = NULL);
    bool                    m_mapExtraPlanes(buffer_handle_t handle, const int *fd,
                                             const size_t *size, bool fresh, void **map);
    void                    m_clearPlaneMaps();
    bool                    m_copyPreviewFrame(int index, const uint8_t *planes[3]);
    bool                    m_gscStart(int unit, int previewIndex, const camera3_stream_buffer_t *out);
    bool                    m_gscFinish(int unit);
    void                    m_watchVideoFocus(int previewIndex);
    void                    m_gscDisable(const char *why);
    void                    m_gscClose();

    camera3_device_t        m_device;
    int                     m_cameraId;
    camera_module_t        *m_hal2Module;
    const camera_metadata_t *m_staticInfo;
    const camera3_callback_ops_t *m_callbackOps;
    camera_metadata_t      *m_templates[CAMERA3_TEMPLATE_COUNT];

    int                     m_sensorW;
    int                     m_sensorH;
    int                     m_stillW;
    int                     m_stillH;
    bool                    m_hasAutoFocus;

    const gralloc_module_t *m_grallocModule;
    alloc_device_t         *m_allocDevice;

    /* configured HAL 3 streams */
    camera3_stream_t       *m_streams[NUM_MAX_HAL3_STREAMS];
    int                     m_numStreams;
    bool                    m_needStillStream;
    int                     m_previewW;
    int                     m_previewH;

    /* HAL 2.0 side */
    camera2_device_t       *m_hal2;
    camera_metadata_t      *m_hal2Template;
    hal2_buffer_pool_t      m_previewPool;
    hal2_buffer_pool_t      m_stillPool;
    hal2_request_src_t      m_requestSrc;
    hal2_frame_dst_t        m_frameDst;
    bool                    m_hal2Running;
    bool                    m_stopHal2Requests;
    int32_t                 m_hal2FrameCount;
    bool                    m_stillWanted;
    int32_t                 m_requestsInFlight;

    /* 3A state, updated from requests and from HAL 2.0 notifications */
    uint8_t                 m_afMode;
    uint8_t                 m_afState;
    bool                    m_videoAfHeld;      /* continuous-video: focused, lens held */
    bool                    m_videoAfScanSeen;  /* the module has scanned since it was let go */
    int64_t                 m_videoAfFreeSince;
    /* scene watch while the lens is held (worker thread only) */
    int                     m_videoAfFrame;
    int                     m_videoAfSamples;
    int                     m_videoAfOff;
    uint64_t                m_videoAfSharp;
    uint64_t                m_videoAfLuma;
    int64_t                 m_videoAfHeldSince;
    int32_t                 m_afTriggerId;
    int32_t                 m_afRegion[5];      /* xmin, ymin, xmax, ymax, weight; weight 0 = none */
    int32_t                 m_aeCompensation;
    int32_t                 m_cropWidth;        /* width of the zoom crop on the sensor */
    bool                    m_hasFlash;
    uint8_t                 m_aeMode;
    bool                    m_torchMode;        /* app asked for the torch */
    bool                    m_flashForStill;    /* LED on while a flash photo is taken */
    bool                    m_flashRequired;    /* precapture decided a flash is needed */
    bool                    m_flashFired;       /* report FIRED in the next result */
    int64_t                 m_lastExposureNs;
    uint8_t                 m_controlMode;
    uint8_t                 m_sceneMode;
    uint8_t                 m_awbMode;
    bool                    m_faceDetect;
    int32_t                 m_fpsRange[2];
    int                     m_numFaces;
    int32_t                 m_faceRects[MAX_FACES * 4];
    uint8_t                 m_faceScores[MAX_FACES];
    uint8_t                 m_aeState;
    uint8_t                 m_hal2AeState;
    int                     m_precaptureFrames;
    int                     m_convergeFrames;

    /* request queue between processCaptureRequest and the worker thread */
    camera_metadata_t      *m_lastSettings;
    pending_request_t      *m_queueHead;
    pending_request_t      *m_queueTail;
    int                     m_queueLength;
    bool                    m_busy;
    bool                    m_flushing;
    bool                    m_exitWorker;
    pthread_t               m_workerThread;
    bool                    m_workerStarted;
    int64_t                 m_lastShutterTimestamp;

    /* JPEG encoding, off the request thread */
    jpeg_job_t             *m_jpegHead;
    jpeg_job_t             *m_jpegTail;
    bool                    m_jpegBusy;
    bool                    m_exitJpeg;
    bool                    m_jpegStarted;
    pthread_t               m_jpegThread;

    /* output buffer mappings, and a cached copy of the preview frame for
     * requests that read it more than once */
    plane_map_t             m_planeMaps[NUM_PLANE_MAPS];
    int                     m_nextPlaneMap;
    pthread_mutex_t         m_planeMapLock;
    uint8_t                *m_frameCopy;
    size_t                  m_frameCopySize;
    gsc_unit_t              m_gscUnits[NUM_GSC_UNITS];
    bool                    m_gscDisabled;

    /* recovery from a HAL 2.0 module that stops or hangs */
    int                     m_stalls;
    int64_t                 m_watchdogDeadline;
    const char             *m_watchdogWhat;
    bool                    m_exitWatchdog;
    bool                    m_watchdogStarted;
    pthread_t               m_watchdogThread;
    pthread_mutex_t         m_watchdogLock;
    pthread_cond_t          m_watchdogCond;
#ifdef EXYNOS_CAMERA3_TEST_HOOKS
    bool                    m_testStalled = false;
#endif

    pthread_mutex_t         m_lock;
    pthread_cond_t          m_queueCond;
    pthread_cond_t          m_frameCond;
    pthread_cond_t          m_jpegCond;
};

}; // namespace android

#endif
