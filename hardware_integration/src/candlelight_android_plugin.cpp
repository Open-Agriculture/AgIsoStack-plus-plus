//================================================================================================
/// @file candlelight_android_plugin.cpp
///
/// @brief Android/libusb transport for the candleLight/gs_usb protocol.
///
/// @details Two bulk IN transfers stay queued all the time, so no frame is lost to a timeout.
/// read_frame() handles libusb events for a bounded time and returns the frames they queued.
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include "isobus/hardware_integration/candlelight_android_plugin.hpp"
#include "candlelight_bittiming.hpp"
#include "candlelight_protocol.hpp"

#include "isobus/isobus/can_stack_logger.hpp"

#include <libusb.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <deque>

#if !defined(LIBUSB_API_VERSION) || (LIBUSB_API_VERSION < 0x0100010A)
#error "AndroidCandleLight needs libusb 1.0.27 or newer for libusb_init_context()"
#endif

/// @cond INTERNAL_CANDLELIGHT_TRANSPORT
namespace isobus
{
	constexpr unsigned int READ_TIMEOUT_MS = 20;
	constexpr unsigned int WRITE_TIMEOUT_MS = 100;
	constexpr unsigned int CONTROL_TIMEOUT_MS = 1000;
	constexpr unsigned int CLOSE_TIMEOUT_MS = 1000;
	constexpr unsigned int DRAIN_READ_TIMEOUT_MS = 20;
	constexpr unsigned int DRAIN_TIMEOUT_MS = 200;
	constexpr std::size_t RX_TRANSFER_COUNT = 2;
	constexpr std::size_t RX_BUFFER_SIZE = 512; // Several frames, a multiple of the packet size
	constexpr std::size_t RX_QUEUE_LIMIT = 1024;

	using detail::BitTiming;
	using detail::BitTimingConst;
	using detail::DeviceMode;
	using detail::HostFrame;
	using detail::HostFrameKind;

	struct AndroidCandleLightPlugin::Impl
	{
		explicit Impl(std::uint8_t channel) :
		  channel(channel)
		{
		}

		~Impl()
		{
			release();
		}

		/// @brief Formats a libusb error code
		static std::string describe(const std::string &what, int result)
		{
			return what + " (" + libusb_error_name(result) + ")";
		}

		/// @brief Forwards a libusb transfer callback to its Impl
		static void LIBUSB_CALL receive_callback(libusb_transfer *transfer)
		{
			static_cast<Impl *>(transfer->user_data)->on_receive(transfer);
		}

		bool open(int fileDescriptor, std::uint32_t bitrate, std::string &error)
		{
			if (fileDescriptor < 0)
			{
				error = "No USB file descriptor; open the adapter with UsbManager first";
				return false;
			}

			libusb_init_option option = {};
			option.option = LIBUSB_OPTION_NO_DEVICE_DISCOVERY; // Android apps may not scan the USB bus
			int result = libusb_init_context(&context, &option, 1);
			if (LIBUSB_SUCCESS != result)
			{
				context = nullptr;
				error = describe("Could not start libusb", result);
				return false;
			}

			result = libusb_wrap_sys_device(context, static_cast<intptr_t>(fileDescriptor), &handle);
			if (LIBUSB_SUCCESS != result)
			{
				handle = nullptr;
				error = describe("libusb could not use the USB file descriptor", result);
				return false;
			}
			return find_bulk_endpoints(error) && claim_interface(error) && configure_channel(bitrate, error) && start_receiving(error);
		}

		bool find_bulk_endpoints(std::string &error)
		{
			libusb_device *device = libusb_get_device(handle);
			libusb_config_descriptor *config = nullptr;
			int result = libusb_get_active_config_descriptor(device, &config);
			if (LIBUSB_SUCCESS != result)
			{
				result = libusb_get_config_descriptor(device, 0, &config);
			}
			if (LIBUSB_SUCCESS != result)
			{
				error = describe("Could not read the USB configuration descriptor", result);
				return false;
			}

			for (std::uint8_t i = 0; (i < config->bNumInterfaces) && (interfaceNumber < 0); i++)
			{
				if (config->interface[i].num_altsetting > 0)
				{
					check_interface(config->interface[i].altsetting[0]);
				}
			}
			libusb_free_config_descriptor(config);

			if (interfaceNumber < 0)
			{
				error = "The adapter has no interface with a bulk IN and a bulk OUT endpoint";
				return false;
			}
			return true;
		}

		/// @brief Takes the interface if it has a bulk IN and a bulk OUT endpoint
		void check_interface(const libusb_interface_descriptor &descriptor)
		{
			std::uint8_t in = 0;
			std::uint8_t out = 0;

			for (std::uint8_t i = 0; i < descriptor.bNumEndpoints; i++)
			{
				const libusb_endpoint_descriptor &endpoint = descriptor.endpoint[i];

				if (LIBUSB_TRANSFER_TYPE_BULK != (endpoint.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK))
				{
					continue;
				}
				if (LIBUSB_ENDPOINT_IN == (endpoint.bEndpointAddress & LIBUSB_ENDPOINT_DIR_MASK))
				{
					in = (0 == in) ? endpoint.bEndpointAddress : in;
				}
				else
				{
					out = (0 == out) ? endpoint.bEndpointAddress : out;
				}
			}
			if ((0 != in) && (0 != out))
			{
				interfaceNumber = descriptor.bInterfaceNumber;
				endpointIn = in;
				endpointOut = out;
			}
		}

		bool claim_interface(std::string &error)
		{
			// No auto-detach: it fails with BUSY once the app claimed the interface on this fd
			const int result = libusb_claim_interface(handle, interfaceNumber);
			if (LIBUSB_SUCCESS != result)
			{
				error = describe("Could not claim USB interface " + std::to_string(interfaceNumber) + "; claim it with UsbDeviceConnection.claimInterface(intf, true) first", result);
				return false;
			}
			interfaceClaimed = true;
			return true;
		}

		bool control_transfer(std::uint8_t requestType, std::uint8_t request, std::uint16_t value, void *data, std::uint16_t length, std::string &error)
		{
			const int result = libusb_control_transfer(handle,
			                                           requestType,
			                                           request,
			                                           value,
			                                           static_cast<std::uint16_t>(interfaceNumber),
			                                           static_cast<unsigned char *>(data),
			                                           length,
			                                           CONTROL_TIMEOUT_MS);
			if (result < 0)
			{
				error = describe("Control request " + std::to_string(request) + " failed", result);
				return false;
			}
			if (result != length)
			{
				error = "Control request " + std::to_string(request) + " returned " + std::to_string(result) + " of " + std::to_string(length) + " bytes";
				return false;
			}
			return true;
		}

		/// @brief The handshake of the Windows driver: reset, host format, bit timing, start
		bool configure_channel(std::uint32_t bitrate, std::string &error)
		{
			// A previous user may have left the channel running
			DeviceMode resetMode = { detail::MODE_RESET, 0 };
			if (!control_transfer(detail::BM_REQUEST_OUT, detail::BREQ_MODE, channel, &resetMode, sizeof(resetMode), error))
			{
				error = "Resetting the CAN channel failed: " + error;
				return false;
			}
			drain_stale_frames();

			detail::HostConfig hostConfig = { detail::HOST_FORMAT_LITTLE_ENDIAN };
			if (!control_transfer(detail::BM_REQUEST_OUT, detail::BREQ_HOST_FORMAT, 1, &hostConfig, sizeof(hostConfig), error))
			{
				error = "Host format handshake failed: " + error;
				return false;
			}

			BitTimingConst btConst = {};
			if (!control_transfer(detail::BM_REQUEST_IN, detail::BREQ_BT_CONST, channel, &btConst, sizeof(btConst), error))
			{
				error = "Reading bit-timing capabilities failed: " + error;
				return false;
			}

			BitTiming bitTiming = {};
			if (!detail::calculate_bit_timing(btConst, bitrate, bitTiming))
			{
				error = "No exact CAN bit timing for " + std::to_string(bitrate) + " bit/s with a " + std::to_string(btConst.fclkCan) + " Hz CAN clock";
				return false;
			}
			if (!control_transfer(detail::BM_REQUEST_OUT, detail::BREQ_BITTIMING, channel, &bitTiming, sizeof(bitTiming), error))
			{
				error = "Setting bit timing failed: " + error;
				return false;
			}

			const bool hasTimestamps = (0 != (btConst.feature & detail::FEATURE_HW_TIMESTAMP));
			DeviceMode startMode = { detail::MODE_START, hasTimestamps ? detail::MODE_FLAG_HW_TIMESTAMP : 0u };
			if (!control_transfer(detail::BM_REQUEST_OUT, detail::BREQ_MODE, channel, &startMode, sizeof(startMode), error))
			{
				error = "Starting the CAN channel failed: " + error;
				return false;
			}
			frameSize = hasTimestamps ? sizeof(HostFrame) : detail::HOST_FRAME_SIZE_NO_TIMESTAMP;
			brp = bitTiming.brp;
			return true;
		}

		/// @brief Drops what the adapter queued before this open, too old for ISOBUS timing
		void drain_stale_frames()
		{
			const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(DRAIN_TIMEOUT_MS);
			std::array<std::uint8_t, RX_BUFFER_SIZE> buffer;
			std::size_t dropped = 0;
			int transferred = 0;

			while ((std::chrono::steady_clock::now() < deadline) &&
			       (LIBUSB_SUCCESS == libusb_bulk_transfer(handle, endpointIn, buffer.data(), static_cast<int>(buffer.size()), &transferred, DRAIN_READ_TIMEOUT_MS)))
			{
				dropped += static_cast<std::size_t>(transferred);
			}
			if (dropped > 0)
			{
				LOG_INFO("[candleLight] Dropped " + std::to_string(dropped) + " bytes the adapter queued before opening");
			}
		}

		bool start_receiving(std::string &error)
		{
			for (std::size_t i = 0; i < RX_TRANSFER_COUNT; i++)
			{
				transfers[i] = libusb_alloc_transfer(0);
				if (nullptr == transfers[i])
				{
					error = "Could not allocate a USB transfer";
					return false;
				}
				libusb_fill_bulk_transfer(transfers[i], handle, endpointIn, buffers[i].data(), static_cast<int>(RX_BUFFER_SIZE), &Impl::receive_callback, this, 0);

				const int result = libusb_submit_transfer(transfers[i]);
				if (LIBUSB_SUCCESS != result)
				{
					error = describe("Could not start reading from the adapter", result);
					return false;
				}
				activeTransfers++;
			}
			return true;
		}

		void on_receive(libusb_transfer *transfer)
		{
			if (LIBUSB_TRANSFER_COMPLETED == transfer->status)
			{
				queue_frames(transfer->buffer, static_cast<std::size_t>(transfer->actual_length));

				if (!stopping)
				{
					const int result = libusb_submit_transfer(transfer);
					if (LIBUSB_SUCCESS == result)
					{
						return;
					}
					set_error(describe("Could not keep reading from the adapter", result));
				}
			}
			else if (LIBUSB_TRANSFER_NO_DEVICE == transfer->status)
			{
				set_error("The adapter was disconnected");
			}
			else if (LIBUSB_TRANSFER_CANCELLED != transfer->status)
			{
				// Some phones end the read with TRANSFER_ERROR, not NO_DEVICE, on unplug
				set_error(describe("Lost the adapter; was it unplugged?", static_cast<int>(transfer->status)));
			}
			activeTransfers--;
		}

		/// @brief Decodes the frames of one transfer and queues the data frames
		void queue_frames(const std::uint8_t *data, std::size_t size)
		{
			const std::size_t step = (size <= sizeof(HostFrame)) ? size : frameSize; // One frame, maybe without timestamp
			std::lock_guard<std::mutex> lock(mutex);

			for (std::size_t offset = 0; (step > 0) && (offset + step <= size); offset += step)
			{
				HostFrame hostFrame;
				CANMessageFrame frame;

				if (detail::read_host_frame(data + offset, step, hostFrame) &&
				    (HostFrameKind::Data == detail::decode_host_frame(hostFrame, channel, frame)))
				{
					if (received.size() < RX_QUEUE_LIMIT)
					{
						received.push_back(frame);
					}
				}
			}
		}

		bool pop_frame(CANMessageFrame &frame)
		{
			std::lock_guard<std::mutex> lock(mutex);
			if (received.empty())
			{
				return false;
			}
			frame = received.front();
			received.pop_front();
			return true;
		}

		void set_error(const std::string &text)
		{
			std::lock_guard<std::mutex> lock(mutex);
			if (!failed)
			{
				error = text;
				failed = true;
			}
		}

		std::string get_error()
		{
			std::lock_guard<std::mutex> lock(mutex);
			return failed ? error : std::string();
		}

		/// @brief Cancels the reads and waits for them, so their buffers can be freed
		/// @returns `false` if a read is still pending after the timeout
		bool stop_receiving()
		{
			const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(CLOSE_TIMEOUT_MS);
			stopping = true;

			while ((activeTransfers > 0) && (std::chrono::steady_clock::now() < deadline))
			{
				cancel_transfers();
				timeval timeout = { 0, 50000 };
				libusb_handle_events_timeout_completed(context, &timeout, nullptr);
			}
			if (activeTransfers > 0)
			{
				return false;
			}
			for (libusb_transfer *&transfer : transfers)
			{
				libusb_free_transfer(transfer);
				transfer = nullptr;
			}
			return true;
		}

		void cancel_transfers()
		{
			for (libusb_transfer *transfer : transfers)
			{
				if (nullptr != transfer)
				{
					libusb_cancel_transfer(transfer); // Again on every pass, in case one was resubmitted
				}
			}
		}

		void release()
		{
			if ((nullptr != context) && !stop_receiving())
			{
				LOG_ERROR("[candleLight] A USB read did not stop, leaking the libusb context rather than freeing its buffer");
				return;
			}
			if (interfaceClaimed)
			{
				libusb_release_interface(handle, interfaceNumber);
				interfaceClaimed = false;
			}
			if (nullptr != handle)
			{
				libusb_close(handle); // Leaves the file descriptor open
				handle = nullptr;
			}
			if (nullptr != context)
			{
				libusb_exit(context);
				context = nullptr;
			}
		}

		const std::uint8_t channel; ///< CAN channel on the adapter
		libusb_context *context = nullptr; ///< Our own libusb session
		libusb_device_handle *handle = nullptr; ///< Wraps the app's file descriptor
		int interfaceNumber = -1; ///< The gs_usb interface
		bool interfaceClaimed = false; ///< Release on close
		std::uint8_t endpointIn = 0; ///< Bulk IN address
		std::uint8_t endpointOut = 0; ///< Bulk OUT address
		std::size_t frameSize = detail::HOST_FRAME_SIZE_NO_TIMESTAMP; ///< Received frame size
		std::uint32_t brp = 0; ///< Prescaler in use, for the log
		std::array<libusb_transfer *, RX_TRANSFER_COUNT> transfers = {}; ///< Queued reads
		std::array<std::array<std::uint8_t, RX_BUFFER_SIZE>, RX_TRANSFER_COUNT> buffers = {}; ///< Read buffers
		std::atomic<std::size_t> activeTransfers = { 0 }; ///< Reads libusb still owns
		std::atomic_bool stopping = { false }; ///< Stop resubmitting reads
		std::atomic<std::uint32_t> nextEchoId = { 0 }; ///< For written frames
		std::mutex mutex; ///< Guards received, error and failed across the libusb callback threads
		std::deque<CANMessageFrame> received; ///< Data frames not read yet
		std::string error; ///< First fatal error
		bool failed = false; ///< A fatal error happened
	};

	AndroidCandleLightPlugin::AndroidCandleLightPlugin(int fileDescriptor, std::uint32_t bitrate, std::uint8_t channel) :
	  fileDescriptor(fileDescriptor),
	  bitrate(bitrate),
	  channel(channel),
	  valid(false)
	{
	}

	AndroidCandleLightPlugin::~AndroidCandleLightPlugin()
	{
		close();
	}

	std::string AndroidCandleLightPlugin::get_name() const
	{
		return "candleLight/gs_usb (Android)";
	}

	bool AndroidCandleLightPlugin::get_is_valid() const
	{
		return valid;
	}

	std::string AndroidCandleLightPlugin::get_last_error() const
	{
		std::lock_guard<std::mutex> lock(lastErrorMutex);
		return lastError;
	}

	void AndroidCandleLightPlugin::fail(const std::string &error)
	{
		{
			std::lock_guard<std::mutex> lock(lastErrorMutex);
			lastError = error;
		}
		valid = false;
		LOG_ERROR("[candleLight] " + error);
	}

	void AndroidCandleLightPlugin::close()
	{
		if ((nullptr != impl) && valid && impl->get_error().empty())
		{
			DeviceMode stopMode = { detail::MODE_RESET, 0 };
			std::string ignored;
			impl->control_transfer(detail::BM_REQUEST_OUT, detail::BREQ_MODE, channel, &stopMode, sizeof(stopMode), ignored);
		}
		valid = false;
		impl.reset();
	}

	void AndroidCandleLightPlugin::open()
	{
		if (valid)
		{
			return;
		}
		impl.reset(new Impl(channel));

		std::string error;
		if (!impl->open(fileDescriptor, bitrate, error))
		{
			impl.reset();
			fail(error);
			return;
		}
		{
			std::lock_guard<std::mutex> lock(lastErrorMutex);
			lastError.clear();
		}
		valid = true;
		LOG_INFO("[candleLight] Opened the adapter at " + std::to_string(bitrate) + " bit/s (brp=" + std::to_string(impl->brp) + ")");
	}

	bool AndroidCandleLightPlugin::read_frame(isobus::CANMessageFrame &canFrame)
	{
		if (!valid || (nullptr == impl))
		{
			return false;
		}
		if (impl->pop_frame(canFrame))
		{
			return true;
		}

		timeval timeout = { 0, READ_TIMEOUT_MS * 1000 };
		const int result = libusb_handle_events_timeout_completed(impl->context, &timeout, nullptr);
		if ((LIBUSB_SUCCESS != result) && (LIBUSB_ERROR_INTERRUPTED != result))
		{
			impl->set_error(Impl::describe("Handling USB events failed", result));
		}

		const std::string error = impl->get_error();
		if (!error.empty())
		{
			fail(error);
			return false;
		}
		return impl->pop_frame(canFrame);
	}

	bool AndroidCandleLightPlugin::write_frame(const isobus::CANMessageFrame &canFrame)
	{
		if (!valid || (nullptr == impl))
		{
			return false;
		}

		HostFrame frame;
		if (!detail::encode_host_frame(canFrame, channel, frame))
		{
			return false;
		}
		frame.echoID = impl->nextEchoId.fetch_add(1);
		if (detail::RX_ECHO_ID == frame.echoID)
		{
			frame.echoID = impl->nextEchoId.fetch_add(1); // Skip the one reserved value
		}

		int transferred = 0;
		const int result = libusb_bulk_transfer(impl->handle,
		                                        impl->endpointOut,
		                                        reinterpret_cast<unsigned char *>(&frame),
		                                        static_cast<int>(detail::HOST_FRAME_SIZE_NO_TIMESTAMP),
		                                        &transferred,
		                                        WRITE_TIMEOUT_MS);
		if (LIBUSB_ERROR_TIMEOUT == result)
		{
			return false; // The adapter is busy, for example with no other node to ACK
		}
		if (LIBUSB_SUCCESS != result)
		{
			const std::string error = (LIBUSB_ERROR_NO_DEVICE == result) ? std::string("The adapter was disconnected") : Impl::describe("Writing to the adapter failed", result);
			impl->set_error(error);
			fail(error);
			return false;
		}
		return static_cast<std::size_t>(transferred) == detail::HOST_FRAME_SIZE_NO_TIMESTAMP;
	}
} // namespace isobus
/// @endcond
