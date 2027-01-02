//================================================================================================
/// @file candlelight_android_plugin.cpp
///
/// @brief Android transport for the candleLight/gs_usb protocol, on the kernel's usbfs.
///
/// @details Two bulk IN requests (URBs) stay queued all the time, so no frame is lost to a
/// timeout. read_frame() waits for them for a bounded time and returns the frames they brought.
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include "isobus/hardware_integration/candlelight_android_plugin.hpp"
#include "candlelight_bittiming.hpp"
#include "candlelight_protocol.hpp"
#include "candlelight_usb_descriptors.hpp"

#include "isobus/isobus/can_stack_logger.hpp"

#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <deque>

/// @cond INTERNAL_CANDLELIGHT_TRANSPORT
namespace isobus
{
	constexpr int READ_TIMEOUT_MS = 20;
	constexpr unsigned int WRITE_TIMEOUT_MS = 100;
	constexpr unsigned int CONTROL_TIMEOUT_MS = 1000;
	constexpr unsigned int DRAIN_READ_TIMEOUT_MS = 20;
	constexpr unsigned int DRAIN_TIMEOUT_MS = 200;
	constexpr std::size_t DESCRIPTORS_SIZE_LIMIT = 4096;
	constexpr std::size_t RX_REQUEST_COUNT = 2;
	constexpr std::size_t RX_BUFFER_SIZE = 512; // Several frames, a multiple of the packet size

	using detail::BitTiming;
	using detail::BitTimingConst;
	using detail::DeviceMode;
	using detail::HostFrame;
	using detail::HostFrameKind;

	struct AndroidCandleLightPlugin::Impl
	{
		/// @brief A bulk IN request, which the kernel owns while it is pending
		struct ReadRequest
		{
			std::array<std::uint8_t, RX_BUFFER_SIZE> buffer; ///< Filled when the request is reaped
			bool pending; ///< Submitted and not reaped yet
			std::unique_ptr<usbdevfs_urb> urb; ///< What the kernel identifies the request by
		};

		Impl(int fileDescriptor, std::uint8_t channel) :
		  fileDescriptor(fileDescriptor),
		  channel(channel)
		{
		}

		~Impl()
		{
			stop_receiving();
		}

		/// @brief Adds the text of an errno value
		static std::string describe(const std::string &what, int errorNumber)
		{
			return what + " (" + std::strerror(errorNumber) + ")";
		}

		bool open(std::uint32_t bitrate, std::string &error)
		{
			if (fileDescriptor < 0)
			{
				error = "No USB file descriptor; open the adapter with UsbManager first";
				return false;
			}
			return find_interface(error) && claim_interface(error) && configure_channel(bitrate, error) && start_receiving(error);
		}

		bool find_interface(std::string &error)
		{
			std::array<std::uint8_t, DESCRIPTORS_SIZE_LIMIT> descriptors;
			std::size_t size = 0;

			while (size < descriptors.size())
			{
				const ssize_t result = pread(fileDescriptor, descriptors.data() + size, descriptors.size() - size, static_cast<off_t>(size));
				if (result < 0)
				{
					if (EINTR == errno)
					{
						continue;
					}
					error = describe("Could not read the USB descriptors", errno);
					return false;
				}
				if (0 == result)
				{
					break;
				}
				size += static_cast<std::size_t>(result);
			}
			if (!detail::find_bulk_interface(descriptors.data(), size, usbInterface))
			{
				error = "The adapter has no interface with a bulk IN and a bulk OUT endpoint";
				return false;
			}
			return true;
		}

		/// @brief Claims the interface, which does nothing if the app did so on this descriptor
		/// @details It stays claimed until the app releases it or closes the descriptor.
		bool claim_interface(std::string &error)
		{
			unsigned int number = usbInterface.number;
			if (ioctl(fileDescriptor, USBDEVFS_CLAIMINTERFACE, &number) < 0)
			{
				error = describe("Could not claim USB interface " + std::to_string(number) + "; claim it with UsbDeviceConnection.claimInterface(intf, true) first", errno);
				return false;
			}
			return true;
		}

		bool control_transfer(std::uint8_t requestType, std::uint8_t request, std::uint16_t value, void *data, std::uint16_t length, std::string &error)
		{
			usbdevfs_ctrltransfer transfer = {};
			transfer.bRequestType = requestType;
			transfer.bRequest = request;
			transfer.wValue = value;
			transfer.wIndex = usbInterface.number;
			transfer.wLength = length;
			transfer.timeout = CONTROL_TIMEOUT_MS;
			transfer.data = data;

			int result;
			do
			{
				result = ioctl(fileDescriptor, USBDEVFS_CONTROL, &transfer);
			} while ((result < 0) && (EINTR == errno));

			if (result < 0)
			{
				error = describe("Control request " + std::to_string(request) + " failed", errno);
				return false;
			}
			if (result != length)
			{
				error = "Control request " + std::to_string(request) + " returned " + std::to_string(result) + " of " + std::to_string(length) + " bytes";
				return false;
			}
			return true;
		}

		/// @brief Does one bulk transfer and waits for it
		/// @returns The number of bytes, or -1 with the reason in errno
		int bulk_transfer(std::uint8_t endpoint, void *data, std::size_t size, unsigned int timeoutMs) const
		{
			usbdevfs_bulktransfer transfer = {};
			transfer.ep = endpoint;
			transfer.len = static_cast<unsigned int>(size);
			transfer.timeout = timeoutMs;
			transfer.data = data;
			return ioctl(fileDescriptor, USBDEVFS_BULK, &transfer);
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
		void drain_stale_frames() const
		{
			const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(DRAIN_TIMEOUT_MS);
			std::array<std::uint8_t, RX_BUFFER_SIZE> buffer;
			std::size_t dropped = 0;

			while (std::chrono::steady_clock::now() < deadline)
			{
				const int result = bulk_transfer(usbInterface.endpointIn, buffer.data(), buffer.size(), DRAIN_READ_TIMEOUT_MS);
				if (result < 0)
				{
					break; // Normally a timeout, because nothing is left
				}
				dropped += static_cast<std::size_t>(result);
			}
			if (dropped > 0)
			{
				LOG_INFO("[candleLight] Dropped " + std::to_string(dropped) + " bytes the adapter queued before opening");
			}
		}

		bool submit(ReadRequest &request, std::string &error) const
		{
			std::memset(request.urb.get(), 0, sizeof(usbdevfs_urb));
			request.urb->type = USBDEVFS_URB_TYPE_BULK;
			request.urb->endpoint = usbInterface.endpointIn;
			request.urb->buffer = request.buffer.data();
			request.urb->buffer_length = static_cast<int>(request.buffer.size());

			if (ioctl(fileDescriptor, USBDEVFS_SUBMITURB, request.urb.get()) < 0)
			{
				error = describe("Could not read from the adapter; was it unplugged?", errno);
				return false;
			}
			request.pending = true;
			return true;
		}

		bool start_receiving(std::string &error)
		{
			for (std::unique_ptr<ReadRequest> &request : requests)
			{
				request.reset(new ReadRequest());
				request->urb.reset(new usbdevfs_urb);
				if (!submit(*request, error))
				{
					return false;
				}
			}
			return true;
		}

		/// @brief Takes one finished read from the kernel, without waiting
		/// @param[out] finished The read, or `nullptr` if none of ours finished
		/// @returns 0, or the errno value; EAGAIN if no read finished
		int reap(ReadRequest *&finished)
		{
			void *urb = nullptr;
			finished = nullptr;
			if (ioctl(fileDescriptor, USBDEVFS_REAPURBNDELAY, &urb) < 0)
			{
				return errno;
			}
			for (const std::unique_ptr<ReadRequest> &request : requests)
			{
				if ((nullptr != request) && (urb == request->urb.get()))
				{
					request->pending = false;
					finished = request.get();
				}
			}
			return 0;
		}

		/// @brief Waits for finished reads, queues their frames and submits them again
		/// @returns `false` if the adapter is gone
		bool receive(std::string &error)
		{
			pollfd descriptor = { fileDescriptor, POLLOUT, 0 }; // usbfs reports finished requests as writable
			if ((poll(&descriptor, 1, READ_TIMEOUT_MS) < 0) && (EINTR != errno))
			{
				error = describe("Waiting for the adapter failed", errno);
				return false;
			}

			for (std::size_t i = 0; i < RX_REQUEST_COUNT; i++)
			{
				ReadRequest *finished = nullptr;
				const int result = reap(finished);
				if ((EAGAIN == result) || (EINTR == result))
				{
					break;
				}
				if (0 != result)
				{
					error = describe("The adapter was disconnected", result);
					return false;
				}
				if (nullptr == finished)
				{
					continue;
				}
				if (0 != finished->urb->status)
				{
					// The status on unplug depends on the phone's USB controller
					error = describe("Lost the adapter; was it unplugged?", -finished->urb->status);
					return false;
				}
				queue_frames(finished->buffer.data(), static_cast<std::size_t>(finished->urb->actual_length));
				if (!submit(*finished, error))
				{
					return false;
				}
			}
			return true;
		}

		/// @brief Decodes the frames of one read and queues the data frames
		void queue_frames(const std::uint8_t *data, std::size_t size)
		{
			const std::size_t step = (size <= sizeof(HostFrame)) ? size : frameSize; // One frame, maybe without timestamp

			for (std::size_t offset = 0; (step > 0) && (offset + step <= size); offset += step)
			{
				HostFrame hostFrame;
				CANMessageFrame frame;

				if (detail::read_host_frame(data + offset, step, hostFrame) &&
				    (HostFrameKind::Data == detail::decode_host_frame(hostFrame, channel, frame)))
				{
					received.push_back(frame);
				}
			}
		}

		bool pop_frame(CANMessageFrame &frame)
		{
			if (received.empty())
			{
				return false;
			}
			frame = received.front();
			received.pop_front();
			return true;
		}

		/// @brief Cancels the reads and reaps them
		/// @details The kernel writes to a request when it is reaped, so one left behind would be
		/// written to by the next open on this descriptor, after it was freed.
		void stop_receiving()
		{
			for (const std::unique_ptr<ReadRequest> &request : requests)
			{
				if ((nullptr != request) && request->pending)
				{
					ioctl(fileDescriptor, USBDEVFS_DISCARDURB, request->urb.get()); // Waits; fails if it finished already
				}
			}

			int result = 0;
			while (is_receiving() && ((0 == result) || (EINTR == result)))
			{
				ReadRequest *finished = nullptr;
				result = reap(finished);
			}
			if (is_receiving())
			{
				LOG_WARNING("[candleLight] " + describe("A USB read could not be reaped; was the connection closed before the plugin?", result));
			}
		}

		bool is_receiving() const
		{
			for (const std::unique_ptr<ReadRequest> &request : requests)
			{
				if ((nullptr != request) && request->pending)
				{
					return true;
				}
			}
			return false;
		}

		const int fileDescriptor; ///< Owned by the app
		const std::uint8_t channel; ///< CAN channel on the adapter
		detail::BulkInterface usbInterface = {}; ///< The gs_usb interface
		std::size_t frameSize = detail::HOST_FRAME_SIZE_NO_TIMESTAMP; ///< Received frame size
		std::uint32_t brp = 0; ///< Prescaler in use, for the log
		std::array<std::unique_ptr<ReadRequest>, RX_REQUEST_COUNT> requests; ///< Queued reads
		std::atomic<std::uint32_t> nextEchoId = { 0 }; ///< For written frames
		std::atomic<std::uint32_t> writeTimeouts = { 0 }; ///< Writes in a row that timed out
		std::deque<CANMessageFrame> received; ///< Data frames not read yet; only read_frame() uses it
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
		valid = false;
		{
			std::lock_guard<std::mutex> lock(lastErrorMutex);
			if (!lastError.empty())
			{
				return; // An unplug fails both the read and the write thread
			}
			lastError = error;
		}
		LOG_ERROR("[candleLight] " + error);
	}

	void AndroidCandleLightPlugin::close()
	{
		if ((nullptr != impl) && valid)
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
		impl.reset(); // Reaps the reads of an earlier open on this descriptor before the new ones start
		impl.reset(new Impl(fileDescriptor, channel));
		{
			std::lock_guard<std::mutex> lock(lastErrorMutex);
			lastError.clear();
		}

		std::string error;
		if (!impl->open(bitrate, error))
		{
			impl.reset();
			fail(error);
			return;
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

		std::string error;
		if (!impl->receive(error))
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

		const int result = impl->bulk_transfer(impl->usbInterface.endpointOut, &frame, detail::HOST_FRAME_SIZE_NO_TIMESTAMP, WRITE_TIMEOUT_MS);
		if (result < 0)
		{
			const int errorNumber = errno;
			if ((ETIMEDOUT != errorNumber) && (EINTR != errorNumber)) // The adapter may be busy, for example with no other node to ACK
			{
				fail(Impl::describe("Writing to the adapter failed; was it unplugged?", errorNumber));
			}
			else if ((ETIMEDOUT == errorNumber) && (0 == impl->writeTimeouts.fetch_add(1)))
			{
				LOG_WARNING("[candleLight] Writes to the adapter time out: no other node may acknowledge them, or the adapter is stuck and needs to be unplugged");
			}
			return false;
		}
		const std::uint32_t timedOut = impl->writeTimeouts.exchange(0);
		if (0 != timedOut)
		{
			LOG_INFO("[candleLight] Writes go through again after " + std::to_string(timedOut) + " timed out");
		}
		return static_cast<std::size_t>(result) == detail::HOST_FRAME_SIZE_NO_TIMESTAMP;
	}
} // namespace isobus
/// @endcond
