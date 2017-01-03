LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)
LOCAL_SRC_FILES := DriverInterface.cpp \
                   driver/PathFinding.cpp \
                   driver/Initialization.cpp \
                   driver/GetCorrectedDoorOrientation.cpp\
                   driver/PathFinding2.cpp \

LOCAL_LDLIBS += -llog
LOCAL_MODULE := Asusdriver
LOCAL_CFLAGS :=
include $(BUILD_SHARED_LIBRARY)