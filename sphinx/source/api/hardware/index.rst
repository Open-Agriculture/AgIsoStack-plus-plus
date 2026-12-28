.. _API HardwareInterface:

HardwareInterface API
=====================

This guide covers how to connect the library to your hardware in more depth.

.. contents:: Contents
   :depth: 2
   :local:

How the Hardware Interface Works
---------------------------------

The :code:`CANHardwareInterface` class was created to provide a common queuing and thread layer for running the CAN stack and all CAN drivers to simplify integration and crucially to provide a consistent, safe order of operations for all the function calls needed to properly drive the stack.

For example, although receiving and sending CAN messages is multi-threaded, the stack avoids a lot of complexity by making the consumption of the receive message queue and update of protocols effectively single threaded so no expensive mutexing is needed in the core of the stack.

The CANHardwareInterface also is designed to deal with the generic base class for a CAN driver, called :code:`CANHardwarePlugin`, so that it too is completely hardware agnostic.

The hardware interface works as follows at a high level:

* The hardware interface runs a thread that fills a receive queue. This ensures that messages are taken from the hardware or socket in a timely manor, and are saved for processing.
* The hardware interface runs the network manager's main, periodic thread.
	This thread operates in three steps.

	1. The periodic thread drains the receive queue. Messages are processed on this thread by the network manager. Many callbacks to the application happen on this thread.
	2. The main update routine of the network manager is run. This executes all main protocol logic.
	3. The periodic thread tries to send messages out of the transmit queue until a transmit fails.

	The thread then repeats the same steps a few milliseconds later.

.. _choosing-a-can-driver:

Choosing a CAN Driver with CMake
--------------------------------

The library contains built-in hardware integrations for popular CAN interfaces, such as SocketCAN and PEAK.

When compiling with CMake, a default CAN driver plug-in will be selected for you based on your OS, but when compiling you can explicitly choose to use one of the natively supported CAN drivers by supplying the :code:`CAN_DRIVER`` variable.

- :code:`-DCAN_DRIVER=SocketCAN` for Socket CAN support (This is the default for Linux)
- :code:`-DCAN_DRIVER=WindowsPCANBasic` for the windows PEAK PCAN drivers (This is the default for Windows)
- :code:`-DCAN_DRIVER=MacCANPCAN` for the MacCAN PEAK PCAN driver (This is the default for Mac OS)
- :code:`-DCAN_DRIVER=TWAI` for the ESP TWAI driver (This is the preferred ESP32 driver)
- :code:`-DCAN_DRIVER=MCP2515` for the MCP2515 CAN controller
- :code:`-DCAN_DRIVER=WindowsInnoMakerUSB2CAN` for the InnoMaker USB2CAN adapter (Windows)
- :code:`-DCAN_DRIVER=WindowsCandleLight` for candleLight/gs_usb adapters using WinUSB, including WeAct USB2CAN (Windows)
- :code:`-DCAN_DRIVER=AndroidCandleLight` for candleLight/gs_usb adapters (Android)
- :code:`-DCAN_DRIVER=TouCAN` for the Rusoku TouCAN (Windows)
- :code:`-DCAN_DRIVER=SYS_TEC` for a SYS TEC sysWORXX USB CAN adapter (Windows)
- :code:`-DCAN_DRIVER=NTCAN` for the NTCAN driver (Windows)
- :code:`-DCAN_DRIVER=WindowsKvaserCANlib` for Kvaser devices using Kvaser's CANlib, which is installed with the Kvaser driver (Windows)
- :code:`-DCAN_DRIVER=CANsub` for the CSS Electronics CANsub over USB or Ethernet (Windows and Linux)
- :code:`-DCAN_DRIVER=ProemionCANlink` for Proemion CANlink WiFi-CAN devices over TCP (Windows and Linux)
- :code:`-DCAN_DRIVER=AX141150` for the Axiomatic AX141150 Bluetooth CAN converter (Linux, Windows and Mac OS)

Or specify multiple using a semicolon separated list: :code:`-DCAN_DRIVER="<driver1>;<driver2>"`

If your target hardware is not listed above, you can easily integrate your own hardware by :ref:`implementing a few simple functions <writing-your-own-can-driver>`.

You can include the header file :code:`isobus/hardware_integration/available_can_drivers.hpp` to get access to the CAN drivers that have been included via your CMake configuration.

candleLight / gs_usb on Windows
-------------------------------

Select :code:`-DCAN_DRIVER=WindowsCandleLight` and construct
:code:`isobus::CandleLightWindowsPlugin(0, 250000, 0)` for USB device index 0,
250 kbit/s and device CAN channel 0. The default constructor uses those values.
The plugin implements the same :code:`CANHardwarePlugin` interface as the other
drivers and is exported through :code:`available_can_drivers.hpp` when enabled.

The adapter must run candleLight/gs_usb firmware and use the WinUSB driver. The plugin
first looks for the device interface GUID
:code:`{c15b4308-04d3-11e6-b3ea-6057189e6443}`. If the driver was installed by hand,
Windows can have registered another GUID, so the plugin then also adds the WinUSB
devices with USB vendor ID 1D50 and product ID 606F. They follow the others in the
device index. If such an adapter is attached but can't be used, for example because it
doesn't have the WinUSB driver, :code:`get_last_error()` says why. SLCAN firmware uses a
serial port and is incompatible. The hardware used during development was a
WeActStudio USB2CANFD v1 running the candleLight variant of
`Elmue's CANable firmware <https://github.com/Elmue/CANable-2.5-firmware-Slcan-and-Candlelight>`_.
The tester identified the installed image as
:code:`STM32G0B1-Candlelight2.5-WeActSudioV1.dfu` (candleLight 2.5).
Other firmware builds and adapters exposing this interface require separate
validation. This driver does not bundle or flash firmware.
Only classic CAN data frames (up to eight bytes) are supported. Transmit echoes,
CAN controller error reports, remote frames and CAN FD frames are filtered.

The plugin uses Windows SetupAPI/WinUSB system libraries and opens the adapter
exclusively. Close other programs using the adapter first. It discovers bulk
endpoints and calculates exact bit timing from the device's advertised limits,
preferring an 87.5 percent sample point. Failures are reported through
:code:`get_last_error()` and the stack logger. Setting the environment variable
:code:`CANDLELIGHT_RAW_DUMP=1` sends raw USB receive traffic to the stack's debug
logger; configure the logger to include debug messages when using this option.
Receive polling leaves one overlapped USB read pending across idle timeouts.
The read is cancelled and reaped when the plugin is closed, before its buffer
and event are released. The CAN channel is reset before initialization so a
previous process leaving it started does not prevent bit-timing configuration.

candleLight / gs_usb on Android
-------------------------------

Select :code:`-DCAN_DRIVER=AndroidCandleLight` in an Android NDK build and construct
:code:`isobus::AndroidCandleLightPlugin(fileDescriptor, 250000, 0)`. Android apps can't
reach USB devices without root, so the app opens the adapter itself with
:code:`UsbManager.openDevice()`, claims its interface with
:code:`claimInterface(intf, true)`, which detaches a kernel driver if there is one, and
passes :code:`UsbDeviceConnection.getFileDescriptor()`. The app keeps owning the descriptor:
keep the connection open while the plugin is open, close the plugin first (for example
with :code:`CANHardwareInterface::stop()`), and only then close the connection.
The plugin never closes the descriptor.

The plugin talks to the adapter through the kernel's USB interface (usbfs) on that descriptor,
so it needs no USB library. Don't use :code:`UsbRequest` on the same connection while the plugin is
open, because both would take each other's finished transfers.

The protocol and the bit timing are the same as for the Windows driver. Frames that the
adapter queued before :code:`open()`, for example while the app was disconnected, are dropped,
because they are too old for ISOBUS timing. When the adapter
is unplugged, :code:`get_is_valid()` returns :code:`false` and :code:`get_last_error()`
says why; after plugging it in again, the app needs a new connection and a new plugin.

CSS Electronics CANsub
----------------------

Select :code:`-DCAN_DRIVER=CANsub` and construct
:code:`isobus::CANsubPlugin("1a2b3c4d-eth.local", 1, 250000)` for CAN channel 1
of the CANsub with device ID 1a2b3c4d at 250 kbit/s. The host can also be the
device's :code:`-usb.local` name or its IPv4 address. With an IPv4 address,
pass the device ID as the fourth argument so the device certificate is checked
against it. In the examples, use :code:`--driver cansub --interface <host>@<channel>`.

CMake downloads the `CANsub C/C++ SDK <https://github.com/CSS-Electronics/c-cpp-sdk-cansub>`_
for this driver, which needs CMake 3.28 or newer. The SDK is MIT licensed and
bundles Mbed TLS (Apache-2.0) and other third-party code, see its
:code:`THIRD_PARTY_NOTICES.md`. When the plugin
opens a channel, it sets the bit rate and leaves the channel's receive filters
and periodic transmit entries as they are on the device (by default, all IDs
are received). Only classic CAN frames are passed to the stack.

Proemion CANlink
----------------

Select :code:`-DCAN_DRIVER=ProemionCANlink` and construct
:code:`isobus::ProemionCANLinkInterface("192.168.1.10")` with the device's IP address or
host name, optionally followed by :code:`:<port>`. The port defaults to 30000. In the
examples, use :code:`--driver proemion --interface <IP>[:<port>]`. The driver talks to the
device with the `Proemion Byte Command protocol <https://docs.proemion.com/docs/byte_command/>`_.

When the interface is opened, the driver sets the device's CAN bitrate to 250 kbit/s if it is
not set to that already. The device stores this setting permanently, so it is kept after the
device restarts, also when the device is used with other software later.

A lost connection is made again in the background, and :code:`get_is_valid()` stays true
meanwhile. When nothing arrives from the device for a second, the driver asks it for its
bitrate, and treats no answer as a lost connection, so a WiFi link that goes away is noticed
even on a quiet bus. Frames not sent yet when the connection is lost are dropped, and so are
the frames the stack sends until it is back, so none reach the bus late. If the device can't be
reached or set up when the interface is opened, :code:`get_is_valid()` is false and the driver
does not try again by itself: the application has to call :code:`open()` again.

Axiomatic AX141150
------------------

Pair the converter with the computer first. Then select :code:`-DCAN_DRIVER=AX141150` and construct
:code:`isobus::AX141150Plugin` with the serial port the operating system made for it, like
:code:`"COM5"` on Windows, :code:`"/dev/cu.CAN2BT"` on macOS or :code:`"/dev/rfcomm0"` on Linux. On Linux
the converter's Bluetooth address, like :code:`"00:11:22:33:44:55"`, works too and needs no serial port.
An app that makes the Bluetooth connection itself, as on Android, can pass it as :code:`"fd:<N>"`, where
N is an open file descriptor. In the examples, use :code:`--driver ax141150 --interface <port or address>`.

When the driver opens, it puts the converter in bridge mode, so that every frame on the bus is
forwarded. This needs the converter's configuration PIN, which is the third constructor argument if it
is not the default :code:`"000000"`. The driver leaves the CAN baud rate of the converter as it is.

If the converter rejects the PIN, the connection stays open and the converter keeps the mode it had.
:code:`get_last_error()` then tells that the PIN was rejected.

If the connection is lost, or the converter can't be reached or set up when the interface is started,
:code:`get_is_valid()` is false and the driver does not try again by itself. To connect again, restart the
hardware interface:

1. Call :code:`isobus::CANHardwareInterface::stop()`. This drops the frames not sent yet, unassigns the
   drivers of all channels and removes all listeners from the interface's event dispatchers.
2. Assign a driver to each channel again with :code:`assign_can_channel_frame_handler()`, and add the listeners again.
3. Call :code:`isobus::CANHardwareInterface::start()`.

Calling only the driver's :code:`open()` is not enough: frames from before the connection was lost would reach
the bus late, and no frames would be received if the converter was not connected when the interface was started.

Listing the Attached CAN Adapters
---------------------------------

Plugins that can find the CAN adapters attached to the system list them with a static
:code:`get_available_devices()` function, so an application can let the user pick an adapter
before creating the plugin. Each entry is a :code:`isobus::CANDeviceInfo` with:

- :code:`name`: what to pass to the plugin to open the channel, like :code:`"can0"` for SocketCAN
- :code:`serial`: identifies the adapter, and if the plugin can tell, the channel, across restarts; empty if unknown
- :code:`description`: a human readable description, like the USB product name, or empty

The format of :code:`name` and :code:`serial` is plugin-specific, and each plugin's
:code:`get_available_devices()` documents it. To find the same adapter again after a restart, save
:code:`serial` and :code:`name` and look up the entry whose :code:`serial` matches, since :code:`name`
can change when adapters are plugged in in another order. If a plugin can't tell the channels of a
multi-channel adapter apart, they share a serial, so match on :code:`serial` together with :code:`name` then.

Plugins that can't list adapters don't provide the function. Currently it is provided by:

- :code:`SocketCANInterface`: lists the interfaces in :code:`/sys/class/net` whose type is CAN
  (:code:`ARPHRD_CAN`), physical and virtual, whether they are up or not. :code:`name` is the interface
  name. For USB adapters, :code:`serial` and :code:`description` are the serial number and product name
  of the USB device; for every channel but the first of a multi-channel adapter, the channel number the
  driver reports (:code:`dev_port`, or :code:`dev_id` for older drivers) is appended, like
  :code:`"0042003A:1"`. Otherwise :code:`description` is the kernel driver name, if any.
- :code:`CANsubPlugin`: finds CSS Electronics CANsub devices on the local networks with mDNS and lists
  each of their CAN channels. :code:`name` is :code:`<host>@<channel>`, like :code:`"1a2b3c4d-eth.local@1"`,
  and :code:`serial` is the device ID, with the channel appended for every channel but the first, like
  :code:`"1a2b3c4d:2"`. Takes about one second.
- :code:`AX141150Plugin`: lists the serial ports a paired converter can be behind, so other Bluetooth serial
  devices are listed too, and a listed port can be out of range or off. On Windows these are the outgoing
  Bluetooth COM ports: :code:`name` is the port (:code:`"COM5"`), :code:`serial` the Bluetooth address and
  :code:`description` the Bluetooth name. On macOS they are the :code:`/dev/cu.*` ports, which include other
  serial adapters. On Linux they are the :code:`/dev/rfcomm*` ports, so bind the converter with
  :code:`rfcomm bind` first. On macOS and Linux only :code:`name` is filled in.

.. code-block:: c++

	const std::vector<isobus::CANDeviceInfo> devices = isobus::SocketCANInterface::get_available_devices();
	for (const isobus::CANDeviceInfo &device : devices)
	{
		std::cout << device.name << ": " << device.description << " (serial " << device.serial << ")" << std::endl;
	}

	if (!devices.empty())
	{
		std::shared_ptr<isobus::CANHardwarePlugin> canDriver = std::make_shared<isobus::SocketCANInterface>(devices.front().name);
	}

Using the Hardware Interface
----------------------------

To use the :code:`CANHardwareInterface`, simply create at least one CAN plugin, set the number of CAN channels to be at least 1, assign your driver(s) it to a CAN channel index, and call :code:`start`.

.. code-block:: c++

	std::shared_ptr<isobus::CANHardwarePlugin> canDriver = std::make_shared<isobus::SocketCANInterface>("can0");

	isobus::CANHardwareInterface::set_number_of_can_channels(1);
	isobus::CANHardwareInterface::assign_can_channel_frame_handler(0, canDriver);

	isobus::CANHardwareInterface::start();

You may also want to check the return value of :code:`start` and check the return value of :code:`canDriver->get_is_valid()` to know if everything is working.

You can see this done within our examples `located here. <https://github.com/Open-Agriculture/AgIsoStack-plus-plus/tree/main/examples>`_

.. _writing-your-own-can-driver:

Writing Your Own CAN Driver
----------------------------

If the library does not support your specific CAN hardware, you can easily add support for your hardware by implementing a few functions.

A new CAN driver just needs to inherit from :code:`CANHardwarePlugin` and implement all the functions defined in it (don't worry, there's only 5).

`Here is the class you'll want to inherit from. <https://github.com/Open-Agriculture/AgIsoStack-plus-plus/blob/main/hardware_integration/include/isobus/hardware_integration/can_hardware_plugin.hpp>`_

Then, you can add it to your application and use it just like the built-in plugins.
