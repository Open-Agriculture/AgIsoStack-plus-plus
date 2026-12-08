//================================================================================================
/// @file kvaser_canlib_windows_plugin.cpp
///
/// @brief An interface for using Kvaser CAN devices through Kvaser's CANlib.
/// @attention Use of the Kvaser driver is governed in part by their license, and requires you
/// to install their driver first, which in-turn requires you to agree to their terms and conditions.
/// The plugin loads canlib32.dll at runtime, so the CANlib SDK is not needed to build it.
/// @author AhmedWasmi
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================

#include "isobus/hardware_integration/kvaser_canlib_windows_plugin.hpp"
#include "isobus/isobus/can_stack_logger.hpp"

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <thread>

namespace
{
	// The few definitions needed from Kvaser's canlib.h and canstat.h, so that the CANlib SDK is not needed to build
	typedef int CanlibHandle;
	typedef int CanlibStatus;

	constexpr CanlibStatus CANLIB_OK = 0;
	constexpr CanlibStatus CANLIB_ERR_NOMSG = -2;
	constexpr int CANLIB_OPEN_ACCEPT_VIRTUAL = 0x0020;
	constexpr int CANLIB_CHANNELDATA_CHANNEL_CAP = 1;
	constexpr int CANLIB_CHANNELDATA_CHAN_NO_ON_CARD = 6;
	constexpr int CANLIB_CHANNELDATA_CARD_SERIAL_NO = 7;
	constexpr int CANLIB_CHANNELDATA_CARD_UPC_NO = 11;
	constexpr int CANLIB_CHANNELDATA_CHANNEL_NAME = 13;
	constexpr DWORD CANLIB_CHANNEL_CAP_VIRTUAL = 0x00010000;
	constexpr unsigned int CANLIB_MSG_RTR = 0x0001;
	constexpr unsigned int CANLIB_MSG_STD = 0x0002;
	constexpr unsigned int CANLIB_MSG_EXT = 0x0004;
	constexpr unsigned int CANLIB_MSG_ERROR_FRAME = 0x0020;
	constexpr unsigned int CANLIB_MSG_TXACK = 0x0040;
	constexpr unsigned int CANLIB_MSG_TXRQ = 0x0080;
	constexpr unsigned int CANLIB_FDMSG_FDF = 0x010000;
	constexpr unsigned int CANLIB_IOCTL_SET_TIMER_SCALE = 6;
	constexpr unsigned int CANLIB_IOCTL_GET_EVENTHANDLE = 14;
	constexpr unsigned int CANLIB_IOCTL_SET_LOCAL_TXECHO = 32;

	constexpr DWORD READ_TIMEOUT_MS = 10; ///< How long read_frame waits for a frame before giving the caller its thread back
	constexpr std::size_t MAX_CLASSIC_CAN_DATA_LENGTH = 8;
	constexpr std::size_t CANLIB_MAX_DATA_LENGTH = 64; ///< CANlib may write up to a CAN FD frame's worth of data into the read buffer

	/// @brief The functions used from canlib32.dll, which is loaded the first time it is needed
	struct CanlibFunctions
	{
		bool loaded = false;
		void(__stdcall *canInitializeLibrary)() = nullptr;
		CanlibStatus(__stdcall *canGetNumberOfChannels)(int *) = nullptr;
		CanlibStatus(__stdcall *canEnumHardwareEx)(int *) = nullptr; ///< Optional, only in newer versions of CANlib
		CanlibStatus(__stdcall *canGetChannelData)(int, int, void *, std::size_t) = nullptr;
		CanlibHandle(__stdcall *canOpenChannel)(int, int) = nullptr;
		CanlibStatus(__stdcall *canClose)(CanlibHandle) = nullptr;
		CanlibStatus(__stdcall *canSetBusParams)(CanlibHandle, long, unsigned int, unsigned int, unsigned int, unsigned int, unsigned int) = nullptr;
		CanlibStatus(__stdcall *canBusOn)(CanlibHandle) = nullptr;
		CanlibStatus(__stdcall *canBusOff)(CanlibHandle) = nullptr;
		CanlibStatus(__stdcall *canRead)(CanlibHandle, long *, void *, unsigned int *, unsigned int *, unsigned long *) = nullptr;
		CanlibStatus(__stdcall *canWrite)(CanlibHandle, long, void *, unsigned int, unsigned int) = nullptr;
		CanlibStatus(__stdcall *canIoCtl)(CanlibHandle, unsigned int, void *, unsigned int) = nullptr;
		CanlibStatus(__stdcall *canGetErrorText)(CanlibStatus, char *, unsigned int) = nullptr;
	};

	template<typename FunctionType>
	bool load_function(HMODULE module, const char *name, FunctionType &function)
	{
		// Going through a plain function pointer type avoids warnings about casting between incompatible function types
		function = reinterpret_cast<FunctionType>(reinterpret_cast<void (*)()>(GetProcAddress(module, name)));
		return nullptr != function;
	}

	CanlibFunctions load_canlib()
	{
		CanlibFunctions canlib;
		// Only look in the application's folder and the system folders, not in the current working directory
		HMODULE module = LoadLibraryExA("canlib32.dll", nullptr, LOAD_LIBRARY_SEARCH_DEFAULT_DIRS);

		if (nullptr == module)
		{
			LOG_WARNING("[Kvaser]: canlib32.dll could not be loaded. Install the Kvaser driver to use Kvaser devices.");
			return canlib;
		}

		bool allFound = load_function(module, "canInitializeLibrary", canlib.canInitializeLibrary);
		allFound = load_function(module, "canGetNumberOfChannels", canlib.canGetNumberOfChannels) && allFound;
		allFound = load_function(module, "canGetChannelData", canlib.canGetChannelData) && allFound;
		allFound = load_function(module, "canOpenChannel", canlib.canOpenChannel) && allFound;
		allFound = load_function(module, "canClose", canlib.canClose) && allFound;
		allFound = load_function(module, "canSetBusParams", canlib.canSetBusParams) && allFound;
		allFound = load_function(module, "canBusOn", canlib.canBusOn) && allFound;
		allFound = load_function(module, "canBusOff", canlib.canBusOff) && allFound;
		allFound = load_function(module, "canRead", canlib.canRead) && allFound;
		allFound = load_function(module, "canWrite", canlib.canWrite) && allFound;
		allFound = load_function(module, "canIoCtl", canlib.canIoCtl) && allFound;
		allFound = load_function(module, "canGetErrorText", canlib.canGetErrorText) && allFound;
		load_function(module, "canEnumHardwareEx", canlib.canEnumHardwareEx);

		if (allFound)
		{
			canlib.canInitializeLibrary();
			canlib.loaded = true;
		}
		else
		{
			LOG_ERROR("[Kvaser]: canlib32.dll was loaded, but it is missing functions this plugin needs. Try updating the Kvaser driver.");
			FreeLibrary(module);
			canlib = CanlibFunctions();
		}
		return canlib;
	}

	const CanlibFunctions &get_canlib()
	{
		// The library stays loaded until the program exits
		static const CanlibFunctions canlib = load_canlib();
		return canlib;
	}

	std::string get_error_text(CanlibStatus status)
	{
		std::string retVal;
		const CanlibFunctions &canlib = get_canlib();

		if (canlib.loaded)
		{
			char errorText[256] = {};
			if (CANLIB_OK == canlib.canGetErrorText(status, errorText, sizeof(errorText)))
			{
				retVal = errorText;
			}
		}
		return retVal;
	}

	std::string get_channel_text(int channel, int item)
	{
		char text[256] = {};
		if (CANLIB_OK == get_canlib().canGetChannelData(channel, item, text, sizeof(text)))
		{
			text[sizeof(text) - 1] = '\0';
			return text;
		}
		return {};
	}

	/// @brief Formats an EAN the way Kvaser prints it on its devices, like "73-30130-01536-8"
	/// @details CANlib gives the EAN as BCD, so its hexadecimal digits are the digits of the EAN
	std::string format_ean(std::uint64_t ean)
	{
		char digits[17] = {};
		snprintf(digits, sizeof(digits), "%llx", static_cast<unsigned long long>(ean));
		std::string retVal = digits;

		if (13 == retVal.size())
		{
			retVal.insert(12, "-");
			retVal.insert(7, "-");
			retVal.insert(2, "-");
		}
		return retVal;
	}

	/// @brief Converts a bitrate in bits per second to one of CANlib's predefined bus parameter sets
	bool get_canlib_bitrate(std::uint32_t bitrate, long &canlibBitrate)
	{
		struct BitrateMapping
		{
			std::uint32_t bitrate;
			long canlibBitrate;
		};
		static const BitrateMapping MAPPINGS[] = {
			{ 1000000, -1 },
			{ 500000, -2 },
			{ 250000, -3 },
			{ 125000, -4 },
			{ 100000, -5 },
			{ 62500, -6 },
			{ 50000, -7 },
			{ 83333, -8 },
			{ 10000, -9 }
		};

		for (const BitrateMapping &mapping : MAPPINGS)
		{
			if (mapping.bitrate == bitrate)
			{
				canlibBitrate = mapping.canlibBitrate;
				return true;
			}
		}
		return false;
	}
}

namespace isobus
{
	KvaserCANlibWindowsPlugin::KvaserCANlibWindowsPlugin(int channel, std::uint32_t bitrate) :
	  channel(channel),
	  bitrate(bitrate)
	{
	}

	KvaserCANlibWindowsPlugin::~KvaserCANlibWindowsPlugin()
	{
		close();
	}

	std::string KvaserCANlibWindowsPlugin::get_name() const
	{
		return "Kvaser CANlib";
	}

	bool KvaserCANlibWindowsPlugin::get_is_valid() const
	{
		return isOpen && !readFailed;
	}

	void KvaserCANlibWindowsPlugin::close()
	{
		isOpen = false;
		close_handles();
	}

	void KvaserCANlibWindowsPlugin::open()
	{
		lastError.clear();

		if (isOpen)
		{
			if (!readFailed)
			{
				return;
			}
			// The handles belong to a device that is gone, typically unplugged, so the channel is opened again.
			// The hardware interface doesn't read or write while get_is_valid() is false.
			close();
		}

		const CanlibFunctions &canlib = get_canlib();
		if (!canlib.loaded)
		{
			set_open_error("canlib32.dll could not be loaded. Is the Kvaser driver installed?", CANLIB_OK);
			return;
		}

		long canlibBitrate = 0;
		if (!get_canlib_bitrate(bitrate, canlibBitrate))
		{
			set_open_error("Bitrate " + std::to_string(bitrate) + " is not supported", CANLIB_OK);
			return;
		}

		// CANlib handles may not be shared between threads, and frames are read and written from different threads, so each gets its own
		readHandle = canlib.canOpenChannel(channel, CANLIB_OPEN_ACCEPT_VIRTUAL);
		if (readHandle < 0)
		{
			CanlibStatus status = readHandle;
			readHandle = -1;
			set_open_error("Unable to open Kvaser channel " + std::to_string(channel), status);
			return;
		}

		writeHandle = canlib.canOpenChannel(channel, CANLIB_OPEN_ACCEPT_VIRTUAL);
		if (writeHandle < 0)
		{
			CanlibStatus status = writeHandle;
			writeHandle = -1;
			close_handles();
			set_open_error("Unable to open a second handle on Kvaser channel " + std::to_string(channel), status);
			return;
		}

		CanlibStatus status = canlib.canSetBusParams(readHandle, canlibBitrate, 0, 0, 0, 0, 0);
		if (CANLIB_OK != status)
		{
			close_handles();
			set_open_error("Unable to set the bitrate of Kvaser channel " + std::to_string(channel), status);
			return;
		}

		// Timestamps in microseconds rather than the default of milliseconds
		DWORD timerScale = 1;
		canlib.canIoCtl(readHandle, CANLIB_IOCTL_SET_TIMER_SCALE, &timerScale, sizeof(timerScale));

		// By default a handle receives the frames written with other handles on the same channel, so without this
		// every frame written would also be read back as if another node had sent it. This also hides frames
		// written by other programs sharing the channel on this computer, which the bus never carries to us either.
		unsigned char localTransmitEcho = 0;
		canlib.canIoCtl(readHandle, CANLIB_IOCTL_SET_LOCAL_TXECHO, &localTransmitEcho, sizeof(localTransmitEcho));

		status = canlib.canBusOn(readHandle);
		if (CANLIB_OK == status)
		{
			status = canlib.canBusOn(writeHandle);
		}

		if (CANLIB_OK != status)
		{
			close_handles();
			set_open_error("Unable to go on bus with Kvaser channel " + std::to_string(channel), status);
			return;
		}

		// Signaled by the driver when a frame arrives, so read_frame() can sleep instead of polling
		HANDLE event = nullptr;
		if (CANLIB_OK == canlib.canIoCtl(readHandle, CANLIB_IOCTL_GET_EVENTHANDLE, &event, sizeof(event)))
		{
			readEvent = event;
		}

		lastTimestamp = 0;
		timestampWraps = 0;
		readFailed = false;
		isOpen = true;
		LOG_INFO("[Kvaser]: Opened channel " + std::to_string(channel) + " (" + get_channel_text(channel, CANLIB_CHANNELDATA_CHANNEL_NAME) + ") at " + std::to_string(bitrate) + " bit/s");
	}

	std::string KvaserCANlibWindowsPlugin::get_last_error() const
	{
		return lastError;
	}

	bool KvaserCANlibWindowsPlugin::read_frame(isobus::CANMessageFrame &canFrame)
	{
		if (!isOpen)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
			return false;
		}

		const CanlibFunctions &canlib = get_canlib();
		long identifier = 0;
		unsigned char data[CANLIB_MAX_DATA_LENGTH] = {};
		unsigned int dataLength = 0;
		unsigned int flags = 0;
		unsigned long timestamp = 0;
		CanlibStatus status = canlib.canRead(readHandle, &identifier, data, &dataLength, &flags, &timestamp);

		if (CANLIB_ERR_NOMSG == status)
		{
			// Sleep until the driver signals that something arrived. canReadWait() would do the same, but it keeps a CPU core noticeably busy while waiting
			if (nullptr != readEvent)
			{
				WaitForSingleObject(static_cast<HANDLE>(readEvent), READ_TIMEOUT_MS);
			}
			else
			{
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			}
			status = canlib.canRead(readHandle, &identifier, data, &dataLength, &flags, &timestamp);
		}

		if (CANLIB_OK != status)
		{
			if (CANLIB_ERR_NOMSG != status)
			{
				// Typically the device was unplugged. Reporting the driver as invalid lets the application notice it and
				// reopen the channel, and the hardware interface stops calling read_frame() in a tight loop.
				LOG_ERROR("[Kvaser]: Unable to read from channel " + std::to_string(channel) + ": " + get_error_text(status));
				readFailed = true;
			}
			return false;
		}

		// Error frames, remote frames and transmit acknowledgements are not frames the stack can use
		if (0 != (flags & (CANLIB_MSG_ERROR_FRAME | CANLIB_MSG_RTR | CANLIB_MSG_TXACK | CANLIB_MSG_TXRQ | CANLIB_FDMSG_FDF)))
		{
			return false;
		}

		// The timestamp is 32 bits of microseconds, which wraps after about 71 minutes
		std::uint32_t timestamp32 = static_cast<std::uint32_t>(timestamp);
		if (timestamp32 < lastTimestamp)
		{
			timestampWraps++;
		}
		lastTimestamp = timestamp32;

		// Classic CAN allows data length codes above 8, which still mean 8 bytes
		std::size_t length = (dataLength > MAX_CLASSIC_CAN_DATA_LENGTH) ? MAX_CLASSIC_CAN_DATA_LENGTH : dataLength;
		canFrame.identifier = static_cast<std::uint32_t>(identifier);
		canFrame.isExtendedFrame = (0 != (flags & CANLIB_MSG_EXT));
		canFrame.dataLength = static_cast<std::uint8_t>(length);
		memcpy(canFrame.data, data, length);
		canFrame.timestamp_us = (timestampWraps << 32) | timestamp32;
		return true;
	}

	bool KvaserCANlibWindowsPlugin::write_frame(const isobus::CANMessageFrame &canFrame)
	{
		if (!isOpen)
		{
			return false;
		}

		std::uint8_t data[MAX_CLASSIC_CAN_DATA_LENGTH] = {};
		std::size_t length = (canFrame.dataLength > MAX_CLASSIC_CAN_DATA_LENGTH) ? MAX_CLASSIC_CAN_DATA_LENGTH : canFrame.dataLength;
		memcpy(data, canFrame.data, length);

		unsigned int flags = canFrame.isExtendedFrame ? CANLIB_MSG_EXT : CANLIB_MSG_STD;
		CanlibStatus status = get_canlib().canWrite(writeHandle, static_cast<long>(canFrame.identifier), data, static_cast<unsigned int>(length), flags);
		return (CANLIB_OK == status);
	}

	bool KvaserCANlibWindowsPlugin::reconfigure(int channel, std::uint32_t bitrate)
	{
		bool retVal = false;

		if (!get_is_valid())
		{
			this->channel = channel;
			this->bitrate = bitrate;
			retVal = true;
		}
		return retVal;
	}

	int KvaserCANlibWindowsPlugin::get_channel() const
	{
		return channel;
	}

	std::uint32_t KvaserCANlibWindowsPlugin::get_bitrate() const
	{
		return bitrate;
	}

	bool KvaserCANlibWindowsPlugin::is_canlib_available()
	{
		return get_canlib().loaded;
	}

	std::vector<CANDeviceInfo> KvaserCANlibWindowsPlugin::get_available_devices()
	{
		std::vector<CANDeviceInfo> retVal;
		const CanlibFunctions &canlib = get_canlib();

		if (!canlib.loaded)
		{
			return retVal;
		}

		int numberOfChannels = 0;
		CanlibStatus status;

		// Re-enumerating finds devices plugged in since the library was initialized, without affecting open handles
		if (nullptr != canlib.canEnumHardwareEx)
		{
			status = canlib.canEnumHardwareEx(&numberOfChannels);
		}
		else
		{
			status = canlib.canGetNumberOfChannels(&numberOfChannels);
		}

		if (CANLIB_OK != status)
		{
			LOG_ERROR("[Kvaser]: Unable to get the number of channels: " + get_error_text(status));
			return retVal;
		}

		for (int i = 0; i < numberOfChannels; i++)
		{
			CANDeviceInfo info;
			DWORD capabilities = 0;
			DWORD channelOnCard = 0;
			std::uint64_t ean = 0;
			std::uint64_t serialNumber = 0;

			info.name = std::to_string(i);
			info.description = get_channel_text(i, CANLIB_CHANNELDATA_CHANNEL_NAME);

			const bool isVirtual = (CANLIB_OK == canlib.canGetChannelData(i, CANLIB_CHANNELDATA_CHANNEL_CAP, &capabilities, sizeof(capabilities))) &&
			  (0 != (capabilities & CANLIB_CHANNEL_CAP_VIRTUAL));

			if ((!isVirtual) &&
			    (CANLIB_OK == canlib.canGetChannelData(i, CANLIB_CHANNELDATA_CARD_UPC_NO, &ean, sizeof(ean))) &&
			    (CANLIB_OK == canlib.canGetChannelData(i, CANLIB_CHANNELDATA_CARD_SERIAL_NO, &serialNumber, sizeof(serialNumber))))
			{
				info.serial = format_ean(ean) + "/" + std::to_string(serialNumber);

				if ((CANLIB_OK == canlib.canGetChannelData(i, CANLIB_CHANNELDATA_CHAN_NO_ON_CARD, &channelOnCard, sizeof(channelOnCard))) &&
				    (0 != channelOnCard))
				{
					info.serial += ":" + std::to_string(channelOnCard);
				}
			}
			retVal.push_back(info);
		}
		return retVal;
	}

	void KvaserCANlibWindowsPlugin::close_handles()
	{
		const CanlibFunctions &canlib = get_canlib();

		// Owned by CANlib, which closes it with the handle
		readEvent = nullptr;

		if (readHandle >= 0)
		{
			canlib.canBusOff(readHandle);
			canlib.canClose(readHandle);
			readHandle = -1;
		}
		if (writeHandle >= 0)
		{
			canlib.canBusOff(writeHandle);
			canlib.canClose(writeHandle);
			writeHandle = -1;
		}
	}

	void KvaserCANlibWindowsPlugin::set_open_error(const std::string &message, int status)
	{
		std::ostringstream text;
		text << message;

		if (CANLIB_OK != status)
		{
			text << ", " << get_error_text(status) << " (error " << status << ")";
		}
		lastError = text.str();
		LOG_CRITICAL("[Kvaser]: " + lastError);
	}
}
