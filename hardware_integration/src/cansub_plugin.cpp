//================================================================================================
/// @file cansub_plugin.cpp
///
/// @brief An interface for using a CSS Electronics CANsub (CANsub.2, CANsub.4) CAN interface.
/// @details The CANsub C/C++ SDK's socket glue owns the sockets and an I/O thread, and its helpers
/// check the device's API version, set the bit rate, open and close. This file converts frames.
/// @author CSS Electronics
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================

#include "isobus/hardware_integration/cansub_plugin.hpp"
#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/utility/thread_synchronization.hpp"
#include "isobus/utility/to_string.hpp"

#include "cansub/cansub_socket_glue_helpers.h"

#include <algorithm>
#include <cstring>

/// @cond INTERNAL_CANSUB
namespace isobus
{
	constexpr std::uint32_t OPEN_TIMEOUT_MS = 5000; ///< Version check, PHY and data stream
	constexpr std::uint32_t CLOSE_TIMEOUT_MS = 2000; ///< Close, then abort queued frames, then drop
	constexpr std::uint32_t WAIT_MS = 10; ///< How long read_frame() and write_frame() wait at most
	constexpr std::uint32_t SCAN_TIMEOUT_MS = 1000; ///< How long get_available_devices() collects answers
	constexpr std::size_t SCAN_MAX_DEVICES = 32; ///< The most devices the SDK's scan reports

	struct CANsubPlugin::Impl
	{
		/// @brief Closes and destroys the glue context when the last user releases it
		struct GlueDeleter
		{
			void operator()(cansub_socket_glue_ctx *glue) const
			{
				cansub_socket_glue_close(glue, 0, CLOSE_TIMEOUT_MS);
				cansub_socket_glue_destroy(glue);
			}
		};

		/// @brief True for a dotted IPv4 address, which is not in the device certificate
		static bool is_ipv4(const std::string &host)
		{
			return !host.empty() && (host.find_first_not_of("0123456789.") == std::string::npos);
		}

		/// @brief Shared, so a close() from another thread never destroys it during a read or write
		std::shared_ptr<cansub_socket_glue_ctx> glue;
		std::string lastError;
		Mutex mutex; ///< Guards glue and lastError

		std::shared_ptr<cansub_socket_glue_ctx> get()
		{
			LOCK_GUARD(Mutex, mutex);
			return glue;
		}

		void set(const std::shared_ptr<cansub_socket_glue_ctx> &newGlue)
		{
			LOCK_GUARD(Mutex, mutex);
			glue = newGlue;
			lastError.clear();
		}

		std::shared_ptr<cansub_socket_glue_ctx> take()
		{
			LOCK_GUARD(Mutex, mutex);
			std::shared_ptr<cansub_socket_glue_ctx> taken;
			taken.swap(glue);
			return taken;
		}

		void set_error(const std::string &error)
		{
			LOG_ERROR("[CANsub]: " + error);
			LOCK_GUARD(Mutex, mutex);
			lastError = error;
		}

		std::string get_error()
		{
			LOCK_GUARD(Mutex, mutex);
			return lastError;
		}
	};

	CANsubPlugin::CANsubPlugin(const std::string &host, std::uint8_t channel, std::uint32_t bitrate, const std::string &deviceId) :
	  host(host),
	  deviceId(deviceId),
	  bitrate(bitrate),
	  channel(channel),
	  valid(false),
	  impl(new Impl())
	{
	}

	CANsubPlugin::~CANsubPlugin()
	{
		close();
	}

	std::string CANsubPlugin::get_name() const
	{
		return "CSS Electronics CANsub";
	}

	bool CANsubPlugin::get_is_valid() const
	{
		return valid;
	}

	void CANsubPlugin::close()
	{
		valid = false;
		// Closes now, or when a running read or write releases it
		impl->take();
	}

	void CANsubPlugin::open()
	{
		if (valid)
		{
			LOG_ERROR("[CANsub]: Attempting to open a connection that is already open");
			return;
		}
		close();

		cansub_context_options options;
		std::memset(&options, 0, sizeof(options));
		options.struct_size = sizeof(options);
		options.host = host.c_str();
		options.device_id = deviceId.empty() ? nullptr : deviceId.c_str();
		options.channel = channel;
		options.accept_any_device = (deviceId.empty() && Impl::is_ipv4(host)) ? 1 : 0;

		char error[256] = "";
		cansub_socket_glue_ctx *const created = cansub_socket_glue_create(&options, 1, error, sizeof(error));
		if (nullptr == created)
		{
			impl->set_error(error);
			return;
		}
		std::shared_ptr<cansub_socket_glue_ctx> glue(created, Impl::GlueDeleter());

		cansub_socket_glue_phy phy;
		std::memset(&phy, 0, sizeof(phy));
		phy.bitrate = bitrate;

		if (CANSUB_RESULT_OK != cansub_socket_glue_open(glue.get(), 0, &phy, OPEN_TIMEOUT_MS, nullptr, error, sizeof(error)))
		{
			impl->set_error(error);
			return;
		}

		impl->set(glue);
		valid = true;
	}

	bool CANsubPlugin::read_frame(isobus::CANMessageFrame &canFrame)
	{
		const std::shared_ptr<cansub_socket_glue_ctx> glue = impl->get();
		if ((nullptr == glue) || !valid)
		{
			return false;
		}

		// The stack calls this in a loop from its receive thread, so wait a little for frames
		cansub_socket_glue_wait(glue.get(), 0, CANSUB_READY_CAN_RX, WAIT_MS);

		bool received = false;
		bool ended = false;
		char message[128] = "";
		CANSUB_SOCKET_GLUE_WITH(glue.get(), 0, api)
		{
			cansub_frame frame;
			while (!received && (CANSUB_RESULT_OK == cansub_frame_recv(api, &frame)))
			{
				// Classic CAN data frames only
				const std::uint8_t skipped = CANSUB_FRAME_FLAG_RTR | CANSUB_FRAME_FLAG_ERROR | CANSUB_FRAME_FLAG_FDF | CANSUB_FRAME_FLAG_TX;
				if ((0 == (frame.flags & skipped)) && (frame.length <= sizeof(canFrame.data)))
				{
					canFrame.timestamp_us = frame.timestamp_us;
					canFrame.identifier = frame.arbitration_id;
					canFrame.isExtendedFrame = (0 != (frame.flags & CANSUB_FRAME_FLAG_IDE));
					canFrame.dataLength = frame.length;
					std::memcpy(canFrame.data, frame.data, frame.length);
					received = true;
				}
			}
			if (!received && (CANSUB_STATE_OPEN != cansub_get_state(api)))
			{
				ended = true;
				cansub_error(api, message, sizeof(message), nullptr);
			}
		}

		if (ended && valid.exchange(false))
		{
			impl->set_error(std::string("The connection to the device ended: ") + message);
		}
		return received;
	}

	bool CANsubPlugin::write_frame(const isobus::CANMessageFrame &canFrame)
	{
		const std::shared_ptr<cansub_socket_glue_ctx> glue = impl->get();
		if ((nullptr == glue) || !valid || (canFrame.dataLength > sizeof(canFrame.data)))
		{
			return false;
		}

		cansub_frame frame;
		std::memset(&frame, 0, sizeof(frame));
		frame.arbitration_id = canFrame.identifier;
		frame.length = canFrame.dataLength;
		frame.dlc = canFrame.dataLength;
		frame.flags = canFrame.isExtendedFrame ? CANSUB_FRAME_FLAG_IDE : 0;
		std::memcpy(frame.data, canFrame.data, canFrame.dataLength);

		cansub_result result = CANSUB_RESULT_AGAIN;
		for (int attempt = 0; (attempt < 2) && (CANSUB_RESULT_AGAIN == result); attempt++)
		{
			if (attempt > 0)
			{
				// Queue full: wait for the glue to move bytes to the socket, then try once more
				cansub_socket_glue_wait(glue.get(), 0, CANSUB_READY_CAN_TX, WAIT_MS);
			}
			CANSUB_SOCKET_GLUE_WITH(glue.get(), 0, api)
			{
				result = cansub_frame_send(api, &frame);
			}
		}
		return CANSUB_RESULT_OK == result;
	}

	std::string CANsubPlugin::get_last_error() const
	{
		return impl->get_error();
	}

	std::string CANsubPlugin::get_host() const
	{
		return host;
	}

	std::uint8_t CANsubPlugin::get_channel() const
	{
		return channel;
	}

	std::vector<CANDeviceInfo> CANsubPlugin::get_available_devices()
	{
		std::vector<CANDeviceInfo> retVal;
		std::vector<cansub_socket_glue_device> devices(SCAN_MAX_DEVICES);
		const cansub_result found = cansub_socket_glue_scan(devices.data(), devices.size(), SCAN_TIMEOUT_MS, nullptr);

		if (0 > found)
		{
			// No network interface to scan on is not an error, there is just nothing attached
			if (CANSUB_RESULT_NOT_FOUND != found)
			{
				LOG_ERROR("[CANsub]: Unable to scan for devices (error " + isobus::to_string(found) + ")");
			}
			return retVal;
		}

		devices.resize(std::min(static_cast<std::size_t>(found), devices.size()));
		std::sort(devices.begin(), devices.end(), [](const cansub_socket_glue_device &a, const cansub_socket_glue_device &b) { return std::strcmp(a.host, b.host) < 0; });

		for (const cansub_socket_glue_device &device : devices)
		{
			const std::string host(device.host);
			const std::string link = (std::string::npos != host.find("-usb.")) ? "USB" : "Ethernet";
			// If the device doesn't say how many channels it has, list the first, which every device has
			const std::uint32_t channels = (0 != device.channels) ? device.channels : 1;

			for (std::uint32_t deviceChannel = 1; deviceChannel <= channels; deviceChannel++)
			{
				CANDeviceInfo info;
				info.name = host + "@" + isobus::to_string(deviceChannel);
				info.serial = device.device_id;
				if (1 != deviceChannel)
				{
					info.serial += ":" + isobus::to_string(deviceChannel);
				}
				info.description = "CANsub " + std::string(device.device_id) + ", channel " + isobus::to_string(deviceChannel) + " (" + link;
				if ('\0' != device.address[0])
				{
					info.description += ", " + std::string(device.address);
				}
				info.description += ")";
				retVal.push_back(info);
			}
		}
		return retVal;
	}

	bool CANsubPlugin::reconfigure(const std::string &host, std::uint8_t channel, std::uint32_t bitrate, const std::string &deviceId)
	{
		bool retVal = false;

		if (!get_is_valid())
		{
			this->host = host;
			this->channel = channel;
			this->bitrate = bitrate;
			this->deviceId = deviceId;
			retVal = true;
		}
		return retVal;
	}
} // namespace isobus
/// @endcond
