LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)
LOCAL_SRC_FILES := DriverInterface.cpp \
                   driver/Line.cpp \
                   driver/Node.cpp \
                   driver/Utilities.cpp \
                   driver/PathFinding.cpp \

LOCAL_LDLIBS += -llog
LOCAL_MODULE := Asusdriver
LOCAL_CFLAGS :=
include $(BUILD_SHARED_LIBRARY)