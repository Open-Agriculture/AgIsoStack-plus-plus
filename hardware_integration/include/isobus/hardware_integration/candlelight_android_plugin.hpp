//================================================================================================
/// @file candlelight_android_plugin.hpp
///
/// @brief AgIsoStack++ CAN driver for candleLight/gs_usb adapters on Android, through libusb
/// on a USB file descriptor which the app opened with UsbManager.
///
/// @attention This is not legal advice. This driver links to libusb, which is LGPL-2.1.
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#ifndef CANDLELIGHT_ANDROID_PLUGIN_HPP
#define CANDLELIGHT_ANDROID_PLUGIN_HPP

#include "isobus/hardware_integration/can_hardware_plugin.hpp"
#include "isobus/isobus/can_message_frame.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

namespace isobus
{
	/// @brief Classic CAN on a candleLight/gs_usb adapter on Android, without root
	/// @details The app opens the adapter with UsbManager, claims its interface with
	/// `claimInterface(intf, true)` and passes the connection's file descriptor. The app keeps
	/// owning the descriptor: keep the connection open while the plugin is open, and close the
	/// plugin first.
	class AndroidCandleLightPlugin : public CANHardwarePlugin
	{
	public:
		/// @brief Creates a closed plugin
		/// @param[in] fileDescriptor From UsbDeviceConnection.getFileDescriptor()
		/// @param[in] bitrate CAN bitrate in bit/s
		/// @param[in] channel CAN channel on the adapter
		explicit AndroidCandleLightPlugin(int fileDescriptor, std::uint32_t bitrate = 250000, std::uint8_t channel = 0);

		/// @brief Closes the plugin
		~AndroidCandleLightPlugin() override;

		/// @brief Returns the displayable driver name
		/// @returns The driver name
		std::string get_name() const override;

		/// @brief Returns if the adapter is open and still connected
		/// @returns `true` if the adapter is ready for CAN I/O
		bool get_is_valid() const override;

		/// @brief Stops the CAN channel and releases libusb; never closes the file descriptor
		void close() override;

		/// @brief Opens the adapter and starts its CAN channel
		/// @details On failure the plugin stays invalid and get_last_error() says why.
		void open() override;

		/// @brief Reads one classic data frame, waiting up to 20 ms
		/// @param[out] canFrame The received frame; unchanged if none was read
		/// @returns `true` if a frame was read
		bool read_frame(isobus::CANMessageFrame &canFrame) override;

		/// @brief Writes one classic data frame, waiting up to 100 ms
		/// @param[in] canFrame The frame to send
		/// @returns `true` if the adapter took the frame
		bool write_frame(const isobus::CANMessageFrame &canFrame) override;

		/// @brief Returns why open() failed or the adapter stopped, like an unplug
		/// @returns The reason, or an empty string while the adapter works
		std::string get_last_error() const override;

	private:
		struct Impl; ///< Holds the libusb state so libusb.h stays out of this header

		/// @brief Stores the error, logs it and makes the plugin invalid
		/// @param[in] error The reason
		void fail(const std::string &error);

		const int fileDescriptor; ///< Owned by the app
		const std::uint32_t bitrate; ///< CAN bitrate in bit/s
		const std::uint8_t channel; ///< CAN channel on the adapter
		std::atomic_bool valid; ///< Open and connected
		std::unique_ptr<Impl> impl; ///< libusb state while open
		mutable std::mutex lastErrorMutex; ///< Guards lastError across the stack and app threads
		std::string lastError; ///< Survives close(), unlike impl
	};
} // namespace isobus

#endif // CANDLELIGHT_ANDROID_PLUGIN_HPP
