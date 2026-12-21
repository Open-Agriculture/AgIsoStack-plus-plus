//================================================================================================
/// @file pcan_basic_windows_plugin.hpp
///
/// @brief An interface for using a PEAK PCAN device.
/// @attention Use of the PEAK driver is governed in part by their license, and requires you
/// to install their driver first, which in-turn requires you to agree to their terms and conditions.
/// @author Adrian Del Grosso
///
/// @copyright 2022 The Open-Agriculture Developers
//================================================================================================
#ifndef PCAN_BASIC_WINDOWS_PLUGIN_HPP
#define PCAN_BASIC_WINDOWS_PLUGIN_HPP

#include <string>
#include <vector>

// This needs to be included before PCANBasic for definitions of
// anachronistic windows C types like WORD, DWORD etc
#include <Windows.h>

#include "isobus/hardware_integration/PCANBasic.h"
#include "isobus/hardware_integration/can_hardware_plugin.hpp"
#include "isobus/isobus/can_hardware_abstraction.hpp"
#include "isobus/isobus/can_message_frame.hpp"

namespace isobus
{
	//================================================================================================
	/// @class PCANBasicWindowsPlugin
	///
	/// @brief A Windows CAN Driver for PEAK PCAN Devices
	//================================================================================================
	class PCANBasicWindowsPlugin : public CANHardwarePlugin
	{
	public:
		/// @brief Constructor for the Windows version of the PEAK PCAN Basic CAN driver
		/// @param[in] channel The channel to use. See definitions in PCANBasic.g such as `PCAN_USBBUS1`
		explicit PCANBasicWindowsPlugin(WORD channel);

		/// @brief The destructor for PCANBasicWindowsPlugin
		virtual ~PCANBasicWindowsPlugin();

		/// @brief Returns the displayable name of the plugin
		/// @returns PEAK CAN
		std::string get_name() const override;

		/// @brief Returns if the connection with the hardware is valid
		/// @returns `true` if connected, `false` if not connected
		bool get_is_valid() const override;

		/// @brief Closes the connection to the hardware
		void close() override;

		/// @brief Connects to the hardware you specified in the constructor's channel argument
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

		/// @brief Lists the PCAN channels attached to the system
		/// @details `name` is the PCAN channel handle in decimal, like "81" for `PCAN_USBBUS1`, to pass to the
		/// constructor. To open the same adapter again, keep `name`: PCAN adapters are chosen by channel, so with
		/// several adapters each program uses its own channel. `serial` is the device type and the device ID, like
		/// "PCAN-USB/255", to help the user tell the channels apart. Identical adapters share a device ID until it is
		/// changed with PCAN-View, so `serial` doesn't identify an adapter. The channels of a device share it, so
		/// for every channel but the first the channel on the device is appended, like "PCAN-USB Pro FD/1:1" for the
		/// second one. `description` is the
		/// device name and the channel, like "PCAN-USB (ID 255), channel 1", followed by " (in use)" when a program,
		/// this one included, has the channel open. PCAN-View shares the channel, so it doesn't count.
		/// The PCAN driver is asked each time, so this can be called again after plugging in a device.
		/// Returns an empty list if the PCAN driver is not available.
		/// @returns The attached channels, whose `name` can be passed to std::stoi() for the constructor
		static std::vector<CANDeviceInfo> get_available_devices();

	private:
		TPCANHandle handle; ///< The handle as defined in the PCAN driver API
		TPCANStatus openResult; ///< Stores the result of the call to begin CAN communication. Used for is_valid check later.
		std::string lastError; ///< Why the last open() failed
	};
}
#endif // PCAN_BASIC_WINDOWS_PLUGIN_HPP
