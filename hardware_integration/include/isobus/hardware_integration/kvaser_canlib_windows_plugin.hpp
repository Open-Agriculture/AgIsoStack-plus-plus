//================================================================================================
/// @file kvaser_canlib_windows_plugin.hpp
///
/// @brief An interface for using Kvaser CAN devices through Kvaser's CANlib.
/// @attention Use of the Kvaser driver is governed in part by their license, and requires you
/// to install their driver first, which in-turn requires you to agree to their terms and conditions.
/// The plugin loads canlib32.dll at runtime, so the CANlib SDK is not needed to build it.
/// @author AhmedWasmi
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#ifndef KVASER_CANLIB_WINDOWS_PLUGIN_HPP
#define KVASER_CANLIB_WINDOWS_PLUGIN_HPP

#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

#include "isobus/hardware_integration/can_hardware_plugin.hpp"
#include "isobus/isobus/can_hardware_abstraction.hpp"
#include "isobus/isobus/can_message_frame.hpp"

namespace isobus
{
	//================================================================================================
	/// @class KvaserCANlibWindowsPlugin
	///
	/// @brief A Windows CAN driver for Kvaser devices, using Kvaser's CANlib (canlib32.dll)
	/// @details CANlib numbers every CAN channel of every Kvaser device it knows about, starting
	/// at 0, including Kvaser's virtual channels. Use get_available_devices() to find out which
	/// channel number belongs to which device.
	//================================================================================================
	class KvaserCANlibWindowsPlugin : public CANHardwarePlugin
	{
	public:
		/// @brief Constructor for the Kvaser CANlib CAN driver
		/// @param[in] channel The CANlib channel number to use, see get_available_devices()
		/// @param[in] bitrate The bitrate in bits per second, typically 250000. Supported values are
		/// 10000, 50000, 62500, 83333, 100000, 125000, 250000, 500000 and 1000000
		explicit KvaserCANlibWindowsPlugin(int channel = 0, std::uint32_t bitrate = 250000);

		/// @brief The destructor for KvaserCANlibWindowsPlugin
		virtual ~KvaserCANlibWindowsPlugin();

		/// @brief Returns the displayable name of the plugin
		/// @returns Kvaser CANlib
		std::string get_name() const override;

		/// @brief Returns if the connection with the hardware is valid
		/// @returns `true` if connected, `false` if not connected or if reading failed since open(), typically because the device was unplugged
		bool get_is_valid() const override;

		/// @brief Closes the connection to the hardware
		void close() override;

		/// @brief Connects to the channel you specified in the constructor or with reconfigure()
		/// @details Does nothing if the channel is already open, unless reading failed since, typically because the
		/// device was unplugged: then the old handles are closed and the channel is opened again, without close() first.
		void open() override;

		/// @brief Returns why the last call to open() failed
		/// @returns A description of the failure, or an empty string if the last open() succeeded
		std::string get_last_error() const override;

		/// @brief Returns a frame from the hardware (synchronous), or `false` if no frame can be read.
		/// @param[in, out] canFrame The CAN frame that was read
		/// @returns `true` if a CAN frame was read, otherwise `false`
		bool read_frame(isobus::CANMessageFrame &canFrame) override;

		/// @brief Writes a frame to the bus (synchronous)
		/// @param[in] canFrame The frame to write to the bus
		/// @returns `true` if the frame was written, otherwise `false`
		bool write_frame(const isobus::CANMessageFrame &canFrame) override;

		/// @brief Changes the channel and bitrate to use. Only works if the device is not open.
		/// @param[in] channel The CANlib channel number to use, see get_available_devices()
		/// @param[in] bitrate The bitrate in bits per second, typically 250000
		/// @returns `true` if the configuration was changed, otherwise `false` (if the device is open `false` will be returned)
		bool reconfigure(int channel, std::uint32_t bitrate = 250000);

		/// @brief Returns the CANlib channel number the plugin is configured to use
		/// @returns The CANlib channel number
		int get_channel() const;

		/// @brief Returns the bitrate the plugin is configured to use
		/// @returns The bitrate in bits per second
		std::uint32_t get_bitrate() const;

		/// @brief Returns if canlib32.dll could be loaded, which means the Kvaser driver is installed
		/// @returns `true` if CANlib can be used, otherwise `false`
		static bool is_canlib_available();

		/// @brief Lists the CAN channels CANlib currently knows about, including Kvaser's virtual channels
		/// @details `name` is the CANlib channel number as text, like "0". It can change when devices are
		/// plugged in or removed, so do not keep it: to open a saved device, look its `serial` up in a fresh
		/// listing and pass that entry's `name` right before open(). `serial` is the EAN and the serial
		/// number of the device, like "73-30130-01536-8/26840". The channels of a device share them, so for every channel but the
		/// first the channel on the device is appended, like "73-30130-01536-8/26840:1" for the second one.
		/// Virtual channels have `isVirtual` set and an empty `serial`. A real channel whose serial can't be read
		/// has an empty `serial` too, but never `isVirtual`. `description` is the name CANlib gives to the channel,
		/// like "Kvaser Leaf Light v2 #0 (Channel 0)".
		/// CANlib is asked to look for newly connected devices first, so this can be called again after
		/// plugging in a device. Returns an empty list if CANlib is not available.
		/// @returns The channels in CANlib channel number order, whose `name` can be passed to std::stoi() for the constructor or reconfigure()
		static std::vector<CANDeviceInfo> get_available_devices();

	private:
		/// @brief Closes both CANlib handles, if they are open
		void close_handles();

		/// @brief Records why open() failed, and logs it
		/// @param[in] message The description of the failure
		/// @param[in] status The CANlib status code returned by the call that failed
		void set_open_error(const std::string &message, int status);

		int channel; ///< The CANlib channel number to use
		std::uint32_t bitrate; ///< The bitrate in bits per second
		int readHandle = -1; ///< The CANlib handle used by read_frame, CANlib handles may not be shared between threads
		int writeHandle = -1; ///< The CANlib handle used by write_frame
		void *readEvent = nullptr; ///< The Windows event CANlib signals when something arrives on readHandle, owned by CANlib
		std::atomic_bool isOpen{ false }; ///< `true` while the channel is open and on bus
		std::uint32_t lastTimestamp = 0; ///< The last 32 bit microsecond timestamp read, to detect when it wraps
		std::uint64_t timestampWraps = 0; ///< How many times the 32 bit timestamp has wrapped
		std::atomic_bool readFailed{ false }; ///< `true` once reading failed, typically because the device was unplugged
		std::string lastError; ///< Why the last open() failed
	};
}
#endif // KVASER_CANLIB_WINDOWS_PLUGIN_HPP
