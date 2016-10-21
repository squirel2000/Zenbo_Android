#!/bin/sh
# Before starting the process, change the permission of the device

adb kill-server

adb push SpecificAction.txt /sdcard/
adb push BaseSpecificAction.txt /sdcard/
adb push map.txt /sdcard/
adb push map.bmp /sdcard/
adb push sensor.txt /sdcard/

adb shell "chmod 777 /dev/ttyACM0"
adb shell "setenforce 0"


PORT=5555

if [ $# -ne 0  ]; then
    while [ $# != 0 ]
    do
        PORT=$1
        shift
    done
fi

echo "Ask ADB to listen to Port $PORT"
adb tcpip $PORT

adb wait-for-device

device_ip=$(adb shell netcfg | egrep -i 'wlan' | awk -F' ' '{print $3}' | awk -F'/' '{print $1}')
echo "Android device IP is $device_ip"

echo "$device_ip:$PORT"
adb connect "$device_ip"

