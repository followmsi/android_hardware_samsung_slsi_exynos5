# Copyright (C) 2026 The Android Open Source Project
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

LOCAL_PATH:= $(call my-dir)
include $(CLEAR_VARS)

# Camera HAL 3.3 adapter over the HAL 2.0 module (camera.exynos5), which
# Android 10 cannot load directly.
# HAL module implemenation stored in
# hw/<CAMERA_HARDWARE_MODULE_ID>.<ro.hardware>.so
LOCAL_MODULE_PATH := $(TARGET_OUT_VENDOR_SHARED_LIBRARIES)/hw

LOCAL_C_INCLUDES += \
	hardware/samsung_slsi/exynos5/include \
	hardware/samsung_slsi/exynos5/libexynosutils \
	system/media/camera/include \
	external/libjpeg-turbo

LOCAL_SRC_FILES:= \
	ExynosCamera3Module.cpp \
	ExynosCamera3.cpp \
	ExynosCamera3Metadata.cpp \
	ExynosCamera3Image.cpp

LOCAL_SHARED_LIBRARIES:= libcutils liblog libhardware libcamera_metadata libjpeg libsync libexynosgscaler

LOCAL_MODULE := camera.$(TARGET_BOOTLOADER_BOARD_NAME)

LOCAL_MODULE_TAGS := optional

include $(BUILD_SHARED_LIBRARY)
