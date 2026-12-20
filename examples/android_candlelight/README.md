# Android candleLight test app

A one-screen app that opens a candleLight/gs_usb USB-CAN adapter on an Android phone, without root, and shows the frames it receives. It uses `AndroidCandleLightPlugin` through `CANHardwareInterface`, like a real app would.

The screen has a bitrate selector (125 to 1000 kbit/s, 250 by default) and shows the attached USB devices (VID:PID), the connection state, the plugin's last error, frames per second, the bus load of the received frames and the last 100 received frames: time in seconds since the first frame, ID, DLC and data. The time comes from the adapter's clock when it has one. The stack's log goes to logcat with the tag `AgIsoStack`.

## Building

Needs JDK 17 and the Android SDK with NDK 28.1.13356709 and CMake 3.31.6.

```bash
cd examples/android_candlelight
./gradlew assembleDebug
adb install build/outputs/apk/debug/*.apk
```

CI builds the same APK and uploads it as the "Android candleLight test APK" artifact.

## How it uses the adapter

1. The app starts when the adapter is plugged in (VID 0x1D50, PID 0x606F, see `src/main/res/xml/device_filter.xml`), or from the launcher. It then picks the first device with VID 0x1D50.
2. It asks for USB permission, opens the device with `UsbManager`, and claims interface 0.
3. It passes the connection's file descriptor to the plugin and opens it at 250 kbit/s.
4. Disconnect, unplug and closing the app stop the native code first, then close the connection.

## Licence

The APK contains `libusb-1.0.so`, which is LGPL-2.1. If you ship an app built on this, include the libusb licence and offer its source. This is not legal advice.

## On-device checklist

- [ ] Enumerate: with the adapter plugged in, the device list shows `1D50:606F` (note the real PID if it differs).
- [ ] Permission: the permission dialog appears; after allowing it the state changes.
- [ ] Open: the state shows "open at 250 kbit/s" and the last error is empty. `adb logcat -s AgIsoStack` shows "Opened the adapter at 250000 bit/s".
- [ ] Receive: on a live 250 kbit/s bus the frame list fills and frames/s matches the bus load.
- [ ] Unplug: the state shows disconnected and the last error says the adapter was disconnected or lost, without a crash or hang.
- [ ] Replug: the app comes to the front (or tap Connect) and receives again.
- [ ] Background: press Home for a minute, come back; the frame total kept counting. Swipe the app away and check logcat for a clean close.
