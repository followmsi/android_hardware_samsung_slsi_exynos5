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
 * \file      ExynosCamera3Module.cpp
 * \brief     Camera module entry points for the HAL 3.3 adapter
 */

//#define LOG_NDEBUG 0
#define LOG_TAG "ExynosCamera3"
#include <log/log.h>

#include <dlfcn.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include "ExynosCamera3.h"

namespace android {

#define NUM_MAX_CAMERAS (2)

static pthread_mutex_t      g_moduleLock = PTHREAD_MUTEX_INITIALIZER;
static void                *g_hal2Handle = NULL;
static camera_module_t     *g_hal2Module = NULL;
static int                  g_numCameras = 0;
static camera_metadata_t   *g_staticInfo[NUM_MAX_CAMERAS];
static camera_info          g_hal2Info[NUM_MAX_CAMERAS];
static ExynosCamera3       *g_openDevice = NULL;

/* Loads the HAL 2.0 module once. Called with g_moduleLock held. */
static int loadHal2Module()
{
    if (g_hal2Module)
        return 0;

    g_hal2Handle = dlopen(HAL2_MODULE_PATH, RTLD_NOW | RTLD_LOCAL);
    if (!g_hal2Handle) {
        ALOGE("(%s): cannot load %s: %s", __FUNCTION__, HAL2_MODULE_PATH, dlerror());
        return -ENODEV;
    }
    g_hal2Module = (camera_module_t *)dlsym(g_hal2Handle, HAL_MODULE_INFO_SYM_AS_STR);
    if (!g_hal2Module) {
        ALOGE("(%s): %s has no module info", __FUNCTION__, HAL2_MODULE_PATH);
        dlclose(g_hal2Handle);
        g_hal2Handle = NULL;
        return -ENODEV;
    }
    if (g_hal2Module->common.module_api_version != CAMERA_MODULE_API_VERSION_2_0) {
        ALOGE("(%s): unexpected module version 0x%x", __FUNCTION__,
            g_hal2Module->common.module_api_version);
    }

    g_numCameras = g_hal2Module->get_number_of_cameras();
    if (g_numCameras > NUM_MAX_CAMERAS)
        g_numCameras = NUM_MAX_CAMERAS;
    ALOGD("(%s): loaded %s, %d cameras", __FUNCTION__, HAL2_MODULE_PATH, g_numCameras);
    return 0;
}

/* Builds the HAL 3 characteristics of one camera. The HAL 2.0 module needs
 * get_camera_info() for a camera before that camera is opened, so this also
 * serves as that call. Called with g_moduleLock held. */
static int loadCameraInfo(int cameraId)
{
    if (g_staticInfo[cameraId])
        return 0;

    memset(&g_hal2Info[cameraId], 0, sizeof(camera_info));
    int res = g_hal2Module->get_camera_info(cameraId, &g_hal2Info[cameraId]);
    if (res != 0 || !g_hal2Info[cameraId].static_camera_characteristics) {
        ALOGE("(%s): HAL2 get_camera_info(%d) failed: %d", __FUNCTION__, cameraId, res);
        return -EINVAL;
    }
    g_staticInfo[cameraId] = ExynosCamera3BuildStaticInfo(cameraId,
        g_hal2Info[cameraId].static_camera_characteristics);
    if (!g_staticInfo[cameraId]) {
        ALOGE("(%s): cannot build characteristics for camera %d", __FUNCTION__, cameraId);
        return -EINVAL;
    }
    return 0;
}

static int HAL3_getNumberOfCameras()
{
    pthread_mutex_lock(&g_moduleLock);
    int n = (loadHal2Module() == 0) ? g_numCameras : 0;
    pthread_mutex_unlock(&g_moduleLock);
    return n;
}

static int HAL3_getCameraInfo(int cameraId, struct camera_info *info)
{
    int res;

    if (!info)
        return -EINVAL;
    pthread_mutex_lock(&g_moduleLock);
    res = loadHal2Module();
    if (res == 0 && (cameraId < 0 || cameraId >= g_numCameras))
        res = -ENODEV;
    if (res == 0)
        res = loadCameraInfo(cameraId);
    if (res == 0) {
        info->facing                        = g_hal2Info[cameraId].facing;
        info->orientation                   = g_hal2Info[cameraId].orientation;
        info->device_version                = CAMERA_DEVICE_API_VERSION_3_3;
        info->static_camera_characteristics = g_staticInfo[cameraId];
        info->resource_cost                 = 100;
        info->conflicting_devices           = NULL;
        info->conflicting_devices_length    = 0;
    }
    pthread_mutex_unlock(&g_moduleLock);
    return res;
}

static int HAL3_setCallbacks(const camera_module_callbacks_t * /*callbacks*/)
{
    return 0;
}

static int HAL3_closeDevice(struct hw_device_t *device)
{
    camera3_device_t *dev = (camera3_device_t *)device;
    ExynosCamera3 *cam = (ExynosCamera3 *)dev->priv;

    ALOGD("(%s): closing camera device", __FUNCTION__);
    cam->closeDevice();
    pthread_mutex_lock(&g_moduleLock);
    if (g_openDevice == cam)
        g_openDevice = NULL;
    pthread_mutex_unlock(&g_moduleLock);
    delete cam;
    return 0;
}

static int HAL3_openDevice(const struct hw_module_t *module, const char *id,
                           struct hw_device_t **device)
{
    int cameraId = atoi(id);
    int res;

    ALOGD("(%s): camera %d", __FUNCTION__, cameraId);
    pthread_mutex_lock(&g_moduleLock);
    res = loadHal2Module();
    if (res == 0 && (cameraId < 0 || cameraId >= g_numCameras))
        res = -EINVAL;
    if (res == 0)
        res = loadCameraInfo(cameraId);
    /* The HAL 2.0 module drives one camera at a time. */
    if (res == 0 && g_openDevice) {
        ALOGE("(%s): a camera is already open", __FUNCTION__);
        res = -EUSERS;
    }
    if (res == 0) {
        g_openDevice = new ExynosCamera3(cameraId, g_hal2Module, g_staticInfo[cameraId], module);
        camera3_device_t *dev = g_openDevice->getDevice();
        dev->common.close = HAL3_closeDevice;
        *device = &dev->common;
    }
    pthread_mutex_unlock(&g_moduleLock);
    return res;
}

static hw_module_methods_t camera_module_methods = {
    .open = HAL3_openDevice
};

extern "C" {
    camera_module_t HAL_MODULE_INFO_SYM = {
        .common = {
            .tag                = HARDWARE_MODULE_TAG,
            .module_api_version = CAMERA_MODULE_API_VERSION_2_4,
            .hal_api_version    = HARDWARE_HAL_API_VERSION,
            .id                 = CAMERA_HARDWARE_MODULE_ID,
            .name               = "Exynos Camera HAL3 adapter",
            .author             = "The Android Open Source Project",
            .methods            = &camera_module_methods,
            .dso                = NULL,
            .reserved           = {0},
        },
        .get_number_of_cameras  = HAL3_getNumberOfCameras,
        .get_camera_info        = HAL3_getCameraInfo,
        .set_callbacks          = HAL3_setCallbacks,
        .get_vendor_tag_ops     = NULL,
        .open_legacy            = NULL,
        .set_torch_mode         = NULL,
        .init                   = NULL,
        .get_physical_camera_info = NULL,
        .is_stream_combination_supported = NULL,
        .notify_device_state_change = NULL,
        .reserved               = {0},
    };
}

}; // namespace android
