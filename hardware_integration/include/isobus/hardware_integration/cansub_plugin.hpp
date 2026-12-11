//================================================================================================
/// @file cansub_plugin.hpp
///
/// @brief An interface for using a CSS Electronics CANsub (CANsub.2, CANsub.4) CAN interface.
/// @details The CANsub connects over USB or Ethernet. Both appear as a network interface, and the
/// plugin talks to the device over TCP. The CANsub C/C++ SDK
/// (https://github.com/CSS-Electronics/c-cpp-sdk-cansub) handles the connection, and this plugin
/// converts the frames.
/// @author CSS Electronics
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#ifndef CANSUB_PLUGIN_HPP
#define CANSUB_PLUGIN_HPP

#include "isobus/hardware_integration/can_hardware_plugin.hpp"
#include "isobus/isobus/can_message_frame.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace isobus
{
	/// @brief A CAN driver for a CSS Electronics CANsub channel
	/// @details Classic CAN frames only. CAN FD and remote frames received from the bus are skipped.
	class CANsubPlugin : public CANHardwarePlugin
	{
	public:
		/// @brief Constructor for the CANsub CAN driver
		/// @param[in] host The device's host name, e.g. "1a2b3c4d-usb.local" or "1a2b3c4d-eth.local", or its IPv4 address
		/// @param[in] channel The CAN channel on the device, starting at 1
		/// @param[in] bitrate The CAN bit rate in bit/s. ISOBUS uses 250000.
		/// @param[in] deviceId The 8 hex digit device ID that the device's certificate must match. If empty, the
		/// host name is checked instead, or for an IPv4 address only that the device is a genuine CANsub.
		explicit CANsubPlugin(const std::string &host, std::uint8_t channel = 1, std::uint32_t bitrate = 250000, const std::string &deviceId = "");

		/// @brief The destructor for CANsubPlugin, closes the connection if it is open
		~CANsubPlugin() override;

		/// @brief Returns the displayable name of the plugin
		/// @returns CSS Electronics CANsub
		std::string get_name() const override;

		/// @brief Returns if the connection with the hardware is valid
		/// @returns `true` if connected, `false` if not connected
		bool get_is_valid() const override;

		/// @brief Closes the connection to the hardware, which stops the CAN channel on the device
		void close() override;

		/// @brief Connects to the device, configures the CAN channel and starts it
		void open() override;

		/// @brief Returns a frame from the hardware (synchronous), or `false` if no frame can be read.
		/// @param[in, out] canFrame The CAN frame that was read
		/// @returns `true` if a CAN frame was read, otherwise `false`
		bool read_frame(isobus::CANMessageFrame &canFrame) override;

		/// @brief Writes a frame to the bus (synchronous)
		/// @param[in] canFrame The frame to write to the bus
		/// @returns `true` if the frame was written, otherwise `false`
		bool write_frame(const isobus::CANMessageFrame &canFrame) override;

		/// @brief Returns why the driver last failed
		/// @returns A description of the last failure, or an empty string if there is none
		std::string get_last_error() const override;

		/// @brief Returns the device's host name or IPv4 address
		/// @returns The host set in the constructor or with reconfigure()
		std::string get_host() const;

		/// @brief Returns the CAN channel on the device
		/// @returns The channel, starting at 1
		std::uint8_t get_channel() const;

		/// @brief Finds the CANsub devices on the local networks and lists their CAN channels
		/// @details The devices are found with the CANsub SDK's mDNS scan, which waits about one second for answers.
		/// Devices that multicast doesn't reach, e.g. behind a router or VPN, are not listed; open those by host name
		/// or address. `name` is `<host>@<channel>`, like "1a2b3c4d-eth.local@1", as the examples take it for
		/// `--interface`: split it at the last '@' for the constructor. `serial` is the device ID, and for every
		/// channel but the first the channel is appended, like "1a2b3c4d:2". A device connected over both USB and
		/// Ethernet is listed for each, with the same `serial`. `description` is like
		/// "CANsub 1a2b3c4d, channel 1 (Ethernet, 192.168.1.57)".
		/// @returns The channels of the devices found, sorted by host name
		static std::vector<CANDeviceInfo> get_available_devices();

		/// @brief Changes previously set configuration parameters. Only works if the device is not open.
		/// @param[in] host The device's host name or IPv4 address
		/// @param[in] channel The CAN channel on the device, starting at 1
		/// @param[in] bitrate The CAN bit rate in bit/s
		/// @param[in] deviceId The 8 hex digit device ID, or empty
		/// @returns True if the configuration was changed, otherwise false (if the device is open false will be returned)
		bool reconfigure(const std::string &host, std::uint8_t channel, std::uint32_t bitrate = 250000, const std::string &deviceId = "");

	private:
		struct Impl; ///< Holds the SDK connection, so its header stays out of this one

		std::string host; ///< The device's host name or IPv4 address
		std::string deviceId; ///< The device ID to verify the certificate against, or empty
		std::uint32_t bitrate; ///< The CAN bit rate in bit/s
		std::uint8_t channel; ///< The CAN channel on the device, starting at 1
		std::atomic_bool valid; ///< True while the CAN channel is open
		std::unique_ptr<Impl> impl; ///< The connection state
	};
}

#endif // CANSUB_PLUGIN_HPP
