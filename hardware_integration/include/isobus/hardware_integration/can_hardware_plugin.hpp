//================================================================================================
/// @file can_hardware_plugin.hpp
///
/// @brief A base class for a CAN driver. Can be derived into your platform's required interface.
/// @author Adrian Del Grosso
///
/// @copyright 2022 The Open-Agriculture Developers
//================================================================================================
#ifndef CAN_HARDEWARE_PLUGIN_HPP
#define CAN_HARDEWARE_PLUGIN_HPP

#include <string>
#include "isobus/isobus/can_message_frame.hpp"

namespace isobus
{
	/// @brief Describes a CAN adapter attached to the system
	/// @details Plugins that can find the adapters attached to the system list them with a static
	/// function, `static std::vector<CANDeviceInfo> get_available_devices()`, for example
	/// SocketCANInterface::get_available_devices(). Plugins that can't list adapters don't provide it.
	///
	/// The format of `name` and `serial` is plugin-specific; each plugin's `get_available_devices()`
	/// documents it. A plugin that opens its adapters by number, for example, gives the number as text.
	///
	/// To find the same adapter again after a restart, save `serial` and `name` and look up the entry
	/// whose `serial` matches. `name` alone can change, for example when adapters are plugged in in
	/// another order. If a plugin can't tell the channels of a multi-channel adapter apart, they share a
	/// serial, so match on `serial` together with `name` then.
	///
	/// A virtual channel, like Kvaser's, has no serial, and a real channel whose serial can't be read
	/// has none either. Check `isVirtual` to tell them apart, so that a saved virtual channel is only
	/// ever matched with a virtual channel and never opens a real bus.
	struct CANDeviceInfo
	{
		std::string name; ///< What to pass to the plugin to open the channel, like "can0" for SocketCAN. Plugin-specific.
		std::string serial; ///< Identifies the adapter, and if the plugin can tell, the channel, across restarts. Empty if unknown.
		std::string description; ///< Human readable description, like the USB product name, or empty if unknown
		bool isVirtual = false; ///< `true` if the plugin knows the channel is virtual, not connected to a real bus
	};

	//================================================================================================
	/// @class CANHardwarePlugin
	///
	/// @brief An abstract base class for a CAN driver
	//================================================================================================
	class CANHardwarePlugin
	{
	public:
		virtual ~CANHardwarePlugin() = default;

		/// @brief Returns with the name of the plugin in a format which is suitable to be displayed
		/// to the user for e.g. on a ComboBox
		/// @returns the name of the plugin
		virtual std::string get_name() const = 0;

		/// @brief Returns if the driver is ready and in a good state
		/// @details This should return `false` until `open` is called, and after `close` is called, or
		/// if anything happens that causes the driver to be invalid, like the hardware is disconnected.
		/// @returns `true` if the driver is good/connected, `false` if the driver is not usable
		virtual bool get_is_valid() const = 0;

		/// @brief Disconnects the driver from the hardware.
		virtual void close() = 0;

		/// @brief Connects the driver to the hardware. This will be called to initialize the driver
		/// and connect it to the hardware.
		virtual void open() = 0;

		/// @brief Reads one frame from the bus synchronously
		/// @param[in, out] canFrame The CAN frame that was read
		/// @returns `true` if a CAN frame was read, otherwise `false`
		virtual bool read_frame(isobus::CANMessageFrame &canFrame) = 0;

		/// @brief Writes a frame to the bus (synchronous)
		/// @param[in] canFrame The frame to write to the bus
		/// @returns `true` if the frame was written, otherwise `false`
		virtual bool write_frame(const isobus::CANMessageFrame &canFrame) = 0;

		/// @brief Returns why the driver last failed, in a format which is suitable to be displayed to the user
		/// @returns A description of the last failure, or an empty string if there is none
		/// @details The default implementation always returns an empty string, for drivers which don't report failure reasons
		virtual std::string get_last_error() const
		{
			return {};
		}
	};
}
#endif // CAN_HARDEWARE_PLUGIN_HPP
