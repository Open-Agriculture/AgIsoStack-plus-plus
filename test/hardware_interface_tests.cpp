#include <gtest/gtest.h>

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/vector_asc_logger.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/utility/system_timing.hpp"

#ifdef ISOBUS_SOCKETCAN_AVAILABLE
#include "isobus/hardware_integration/socket_can_interface.hpp"
#endif

#include <atomic>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <future>
#include <thread>
#include <vector>

using namespace isobus;

TEST(HARDWARE_INTERFACE_TESTS, SendMessageToHardware)
{
	auto sender = std::make_shared<VirtualCANPlugin>();
	auto receiver = std::make_shared<VirtualCANPlugin>();
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, sender);
	CANHardwareInterface::start();

	CANMessageFrame fakeFrame;
	memset(&fakeFrame, 0, sizeof(CANMessageFrame));
	fakeFrame.identifier = 0x613;
	fakeFrame.isExtendedFrame = false;
	fakeFrame.dataLength = 1;
	fakeFrame.data[0] = 0x01;
	fakeFrame.channel = 0;

	CANMessageFrame receiveFrame;
	memset(&receiveFrame, 0, sizeof(CANMessageFrame));
	auto future = std::async(std::launch::async, [&] { receiver->read_frame(receiveFrame); });

	isobus::send_can_message_frame_to_hardware(fakeFrame);

	EXPECT_TRUE(future.wait_for(std::chrono::seconds(5)) != std::future_status::timeout);

	EXPECT_EQ(fakeFrame.identifier, 0x613);
	EXPECT_EQ(fakeFrame.isExtendedFrame, false);
	EXPECT_EQ(fakeFrame.dataLength, 1);
	EXPECT_EQ(fakeFrame.data[0], 0x01);

	CANHardwareInterface::stop();
}

#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
TEST(HARDWARE_INTERFACE_TESTS, MultipleThreadsCanTransmitWithoutLosingFrames)
{
	constexpr std::uint32_t PRODUCER_COUNT = 4;
	constexpr std::uint32_t FRAMES_PER_PRODUCER = 2000;

	auto sender = std::make_shared<VirtualCANPlugin>();
	auto receiver = std::make_shared<VirtualCANPlugin>();
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, sender);
	ASSERT_TRUE(CANHardwareInterface::start());

	const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);

	// Every producer sends numbered frames, using its index as the identifier
	std::vector<std::thread> producers;
	for (std::uint32_t producer = 0; producer < PRODUCER_COUNT; producer++)
	{
		producers.emplace_back([producer, FRAMES_PER_PRODUCER, deadline]() {
			for (std::uint32_t sequence = 0; sequence < FRAMES_PER_PRODUCER; sequence++)
			{
				CANMessageFrame frame;
				memset(&frame, 0, sizeof(CANMessageFrame));
				frame.identifier = producer;
				frame.isExtendedFrame = true;
				frame.dataLength = 4;
				memcpy(frame.data, &sequence, sizeof(sequence));
				frame.channel = 0;

				// The queue is bounded, so a full queue is expected. Wait for the hardware thread to drain it.
				while (!send_can_message_frame_to_hardware(frame))
				{
					if (std::chrono::steady_clock::now() > deadline)
					{
						return;
					}
					std::this_thread::yield();
				}
			}
		});
	}

	// The queue keeps the order of each producer, so the sequence numbers must arrive one by one
	std::vector<std::uint32_t> expectedSequence(PRODUCER_COUNT, 0);
	std::uint32_t received = 0;
	bool framesArrivedIntact = true;
	while ((received < PRODUCER_COUNT * FRAMES_PER_PRODUCER) && (std::chrono::steady_clock::now() < deadline))
	{
		CANMessageFrame frame;
		if (receiver->read_frame(frame, 100))
		{
			std::uint32_t sequence = 0;
			memcpy(&sequence, frame.data, sizeof(sequence));
			if ((frame.identifier >= PRODUCER_COUNT) || (4 != frame.dataLength) || (sequence != expectedSequence[frame.identifier]))
			{
				framesArrivedIntact = false;
				break;
			}
			expectedSequence[frame.identifier]++;
			received++;
		}
	}

	for (auto &producer : producers)
	{
		producer.join();
	}
	CANHardwareInterface::stop();

	EXPECT_TRUE(framesArrivedIntact);
	EXPECT_EQ(received, PRODUCER_COUNT * FRAMES_PER_PRODUCER);
}
#endif

TEST(HARDWARE_INTERFACE_TESTS, ReceiveMessageFromHardware)
{
	auto device = std::make_shared<VirtualCANPlugin>();
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, device);
	CANHardwareInterface::start();

	CANMessageFrame fakeFrame;
	memset(&fakeFrame, 0, sizeof(CANMessageFrame));
	fakeFrame.identifier = 0x613;
	fakeFrame.isExtendedFrame = false;
	fakeFrame.dataLength = 1;
	fakeFrame.data[0] = 0x01;
	fakeFrame.channel = 0;

	std::atomic_int messageCount = { 0 };
	std::function<void(const CANMessageFrame &)> receivedCallback = [&messageCount](const CANMessageFrame &frame) {
		messageCount += 1;

		EXPECT_EQ(frame.identifier, 0x613);
		EXPECT_EQ(frame.isExtendedFrame, false);
		EXPECT_EQ(frame.dataLength, 1);
		EXPECT_EQ(frame.data[0], 0x01);
	};

	CANHardwareInterface::get_can_frame_received_event_dispatcher().add_listener(receivedCallback);

	device->write_frame_as_if_received(fakeFrame);

	auto future = std::async(std::launch::async, [&messageCount] { while (messageCount == 0 && CANHardwareInterface::is_running()); });
	EXPECT_TRUE(future.wait_for(std::chrono::seconds(5)) != std::future_status::timeout);

	CANHardwareInterface::stop();
}

TEST(HARDWARE_INTERFACE_TESTS, FrameListenerCanCallTheInterface)
{
	auto device = std::make_shared<VirtualCANPlugin>();
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, device);
	CANHardwareInterface::start(false);

	auto received = std::make_shared<std::atomic_bool>(false);
	CANHardwareInterface::get_can_frame_received_event_dispatcher().add_listener([received](const CANMessageFrame &) {
		// Refused while the interface runs, but it takes the interface's lock to check that
		CANHardwareInterface::set_number_of_can_channels(1);
		*received = true;
	});

	CANMessageFrame frame = {};
	frame.identifier = 0x613;
	frame.dataLength = 1;
	device->write_frame_as_if_received(frame);

	// A listener that deadlocks never returns, so update() runs on a thread the test can abandon
	auto finished = std::make_shared<std::promise<void>>();
	std::future<void> result = finished->get_future();
	std::thread([received, finished]() {
		while (!*received)
		{
			CANHardwareInterface::update();
			std::this_thread::yield();
		}
		finished->set_value();
	}).detach();
	ASSERT_EQ(std::future_status::ready, result.wait_for(std::chrono::seconds(1)));

	CANHardwareInterface::stop();
	CANHardwareInterface::set_number_of_can_channels(0);
}

#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
/// @brief A driver that receives frames back to back for as long as the test lets it
class StreamingPlugin : public CANHardwarePlugin
{
public:
	std::string get_name() const override
	{
		return "Streaming";
	}
	bool get_is_valid() const override
	{
		return isOpen;
	}
	void close() override
	{
		isOpen = false;
	}
	void open() override
	{
		isOpen = true;
	}
	bool read_frame(CANMessageFrame &frame) override
	{
		if (!streaming)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
			return false;
		}
		frame = {};
		frame.identifier = 0x613;
		frame.dataLength = 1;
		framesRead++;
		return true;
	}

	/// @brief Waits until the driver has read the given number of frames, or stopped streaming
	/// @param[in] count The number of frames to wait for
	void wait_for_frames_read(std::size_t count) const
	{
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
		while (streaming && (framesRead < count) && (std::chrono::steady_clock::now() < deadline))
		{
			std::this_thread::yield();
		}
	}
	bool write_frame(const CANMessageFrame &) override
	{
		return true;
	}
	std::string get_last_error() const override
	{
		return "";
	}

	std::atomic_bool streaming = { true };
	std::atomic_size_t framesRead = { 0 }; ///< Every frame read is pushed to the receive queue, so this counts the pushes

private:
	std::atomic_bool isOpen = { false };
};

TEST(HARDWARE_INTERFACE_TESTS, UpdateReturnsWhileTheDriverKeepsReceiving)
{
	static constexpr std::size_t QUEUE_CAPACITY = 40;
	auto device = std::make_shared<StreamingPlugin>();
	CANHardwareInterface::set_number_of_can_channels(1, QUEUE_CAPACITY);
	CANHardwareInterface::assign_can_channel_frame_handler(0, device);
	CANHardwareInterface::start(false);

	// The queue holds QUEUE_CAPACITY - 1 frames. Handing on a frame waits until the receive thread has
	// filled the queue again, so it never runs empty, whatever the scheduler does.
	static constexpr std::size_t QUEUE_FILL = QUEUE_CAPACITY - 1;
	auto framesHandedOn = std::make_shared<std::atomic_size_t>(0);
	CANHardwareInterface::get_can_frame_received_event_dispatcher().add_listener([framesHandedOn, device](const CANMessageFrame &) {
		const std::size_t handedOn = ++(*framesHandedOn);
		device->wait_for_frames_read(handedOn + QUEUE_FILL);
	});
	device->wait_for_frames_read(QUEUE_FILL);

	auto finished = std::make_shared<std::promise<bool>>();
	std::future<bool> result = finished->get_future();
	std::thread([finished]() {
		finished->set_value(CANHardwareInterface::update());
	}).detach();
	EXPECT_EQ(std::future_status::ready, result.wait_for(std::chrono::seconds(10)));
	EXPECT_LE(framesHandedOn->load(), QUEUE_CAPACITY);

	// Lets an update() that never returned finish, so the interface can be stopped
	device->streaming = false;
	EXPECT_TRUE(result.get()) << "update() stopped at its limit, so it reports frames left queued";

	// Once the driver stops receiving, the queue drains and update() reports nothing left
	bool framesLeftQueued = true;
	for (std::size_t i = 0; (i < 10) && framesLeftQueued; i++)
	{
		framesLeftQueued = CANHardwareInterface::update();
	}
	EXPECT_FALSE(framesLeftQueued);
	EXPECT_FALSE(CANHardwareInterface::update());
	CANHardwareInterface::stop();
	CANHardwareInterface::set_number_of_can_channels(0);
}
#endif

TEST(HARDWARE_INTERFACE_TESTS, MessageFrameSentEventListener)
{
	auto receiver = std::make_shared<VirtualCANPlugin>();
	auto sender = std::make_shared<VirtualCANPlugin>();
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, sender);
	CANHardwareInterface::start();

	CANMessageFrame fakeFrame;
	memset(&fakeFrame, 0, sizeof(CANMessageFrame));
	fakeFrame.identifier = 0x613;
	fakeFrame.isExtendedFrame = false;
	fakeFrame.dataLength = 1;
	fakeFrame.data[0] = 0x01;
	fakeFrame.channel = 0;

	CANMessageFrame receiveFrame;
	memset(&receiveFrame, 0, sizeof(CANMessageFrame));

	std::atomic_int messageCount = { 0 };
	std::function<void(const CANMessageFrame &)> sendCallback = [&messageCount](const CANMessageFrame &frame) {
		messageCount += 1;

		EXPECT_EQ(frame.identifier, 0x613);
		EXPECT_EQ(frame.isExtendedFrame, false);
		EXPECT_EQ(frame.dataLength, 1);
		EXPECT_EQ(frame.data[0], 0x01);
	};

	CANHardwareInterface::get_can_frame_transmitted_event_dispatcher().add_listener(sendCallback);

	isobus::send_can_message_frame_to_hardware(fakeFrame);

	auto future = std::async(std::launch::async, [&messageCount] { while (messageCount == 0 && CANHardwareInterface::is_running()); });
	EXPECT_TRUE(future.wait_for(std::chrono::seconds(5)) != std::future_status::timeout);

	CANHardwareInterface::stop();
}

TEST(HARDWARE_INTERFACE_TESTS, PeriodicUpdateEventListener)
{
	CANHardwareInterface::start();

	std::atomic_int updateCount = { 0 };
	std::function<void()> periodicCallback = [&updateCount]() {
		updateCount += 1;
	};

	CANHardwareInterface::get_periodic_update_event_dispatcher().add_listener(periodicCallback);

	auto future = std::async(std::launch::async, [&updateCount] { while (updateCount == 0 && CANHardwareInterface::is_running()); });
	EXPECT_TRUE(future.wait_for(std::chrono::seconds(5)) != std::future_status::timeout);

	CANHardwareInterface::stop();
}

TEST(HARDWARE_INTERFACE_TESTS, AddRemoveHardwareFrameHandler)
{
	//! @todo Implement this test
	// We probably want CANNetworkManager to not use the singleton pattern first
}

TEST(HARDWARE_INTERFACE_TESTS, PeriodicUpdateIntervalSetting)
{
	std::uint32_t lastUpdateTime = 0;
	std::uint32_t intervalTime = 0;
	std::function<void()> periodicCallback = [&]() {
		if (lastUpdateTime != 0)
		{
			intervalTime = isobus::SystemTiming::get_time_elapsed_ms(lastUpdateTime);
		}
		lastUpdateTime = isobus::SystemTiming::get_timestamp_ms();
	};

	CANHardwareInterface::get_periodic_update_event_dispatcher().add_listener(periodicCallback);

	const std::uint32_t originalInterval = CANHardwareInterface::get_periodic_update_interval();
	CANHardwareInterface::set_periodic_update_interval(10);
	EXPECT_EQ(CANHardwareInterface::get_periodic_update_interval(), 10);

	CANHardwareInterface::start();
	std::future<void> future = std::async(std::launch::async, [&]() {
		while ((intervalTime == 0) &&
		       (intervalTime - CANHardwareInterface::get_periodic_update_interval() < 5) &&
		       (CANHardwareInterface::is_running()))
			;
	});
	EXPECT_TRUE(future.wait_for(std::chrono::seconds(5)) != std::future_status::timeout);

	CANHardwareInterface::set_periodic_update_interval(50);
	EXPECT_EQ(CANHardwareInterface::get_periodic_update_interval(), 50);

	EXPECT_TRUE(future.wait_for(std::chrono::seconds(5)) != std::future_status::timeout);

	CANHardwareInterface::stop();
	CANHardwareInterface::set_periodic_update_interval(originalInterval);
}

TEST(HARDWARE_INTERFACE_TESTS, StopSetsStartedFalseInNonThreadingMode)
{
	// This test verifies that the started flag is properly set to false
	// when stop() is called, even when threading is disabled.
	// This addresses the bug where started remained true when CAN_STACK_DISABLE_THREADS is defined.

	auto device = std::make_shared<VirtualCANPlugin>();

	// Set up the hardware interface
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, device);

	// Verify initial state
	EXPECT_FALSE(CANHardwareInterface::is_running());

	// Start the interface
	CANHardwareInterface::start();
	EXPECT_TRUE(CANHardwareInterface::is_running());

	// Test that we CANNOT unassign frame handlers while running (this should fail)
	bool unassignWhileRunning = CANHardwareInterface::unassign_can_channel_frame_handler(0);
	EXPECT_FALSE(unassignWhileRunning); // Should fail because interface is running

	// Stop the interface - this should set started = false regardless of threading mode
	CANHardwareInterface::stop();

	EXPECT_FALSE(CANHardwareInterface::is_running());

	// Now we should be able to unassign frame handlers after stopping
	// (The frame handler was automatically unassigned during stop(), so this should return false
	// but NOT because of the started check - that was the original bug)
	bool unassignAfterStop = CANHardwareInterface::unassign_can_channel_frame_handler(0);

	// The frame handler was already unassigned during stop(), so this should return false
	// but NOT because of the started check (which was the original bug)
	EXPECT_FALSE(unassignAfterStop);

	// Verify the frame handler was actually unassigned
	EXPECT_EQ(nullptr, CANHardwareInterface::get_assigned_can_channel_frame_handler(0));

	// Test reinitialization - this should work properly now
	CANHardwareInterface::assign_can_channel_frame_handler(0, device);
	EXPECT_NE(nullptr, CANHardwareInterface::get_assigned_can_channel_frame_handler(0));

	// Start again to verify the system can be brought up and down multiple times
	CANHardwareInterface::start();
	EXPECT_TRUE(CANHardwareInterface::is_running());

	CANHardwareInterface::stop();
	EXPECT_FALSE(CANHardwareInterface::is_running());
}

#ifndef DISABLE_CAN_STACK_LOGGER
namespace
{
	class TransmitErrorCounter : public CANStackLogger
	{
	public:
		void sink_CAN_stack_log(LoggingLevel, const std::string &text) override
		{
			if (std::string::npos != text.find("Cannot transmit message before interface is started"))
			{
				count++;
			}
		}

		int count = 0;
	};
}

TEST(HARDWARE_INTERFACE_TESTS, TransmitBeforeStartIsLoggedOncePerStop)
{
	TransmitErrorCounter logger;
	CANStackLogger::set_can_stack_logger_sink(&logger);
	CANStackLogger::set_log_level(CANStackLogger::LoggingLevel::Error);

	auto device = std::make_shared<VirtualCANPlugin>();
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, device);
	CANHardwareInterface::start();
	CANHardwareInterface::stop();

	CANMessageFrame frame = {};
	frame.channel = 0;

	// Applications keep sending periodic messages after the interface stopped, for example when the adapter was unplugged
	for (int i = 0; i < 3; i++)
	{
		EXPECT_FALSE(CANHardwareInterface::transmit_can_frame(frame));
	}
	EXPECT_EQ(1, logger.count);

	// After the next start and stop, it is logged again
	CANHardwareInterface::assign_can_channel_frame_handler(0, device);
	CANHardwareInterface::start();
	CANHardwareInterface::stop();
	EXPECT_FALSE(CANHardwareInterface::transmit_can_frame(frame));
	EXPECT_FALSE(CANHardwareInterface::transmit_can_frame(frame));
	EXPECT_EQ(2, logger.count);

	CANStackLogger::set_can_stack_logger_sink(nullptr);
	CANStackLogger::set_log_level(CANStackLogger::LoggingLevel::Info);
}
#endif

TEST(HARDWARE_INTERFACE_TESTS, VerifyStartedFlagBehaviorInNonThreadingMode)
{
	// This test specifically verifies the started flag behavior
	// and can be used to demonstrate the fix works in non-threading mode

	auto device = std::make_shared<VirtualCANPlugin>();

	// Set up the hardware interface
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, device);

	// Verify initial state - started should be false
	EXPECT_FALSE(CANHardwareInterface::is_running());

	// Start the interface - started should become true
	CANHardwareInterface::start();
	EXPECT_TRUE(CANHardwareInterface::is_running());

	// This is the critical test: when threading is disabled,
	// the original bug would leave started = true after stop()
	// because stop_threads() is not called, and stop_threads()
	// was the only place that set started = false
	CANHardwareInterface::stop();

	// With the fix, started should be false regardless of threading mode
	EXPECT_FALSE(CANHardwareInterface::is_running());

	// The key test: unassign_can_channel_frame_handler checks if started is true
	// and returns false if it is. With the original bug, this would fail
	// in non-threading mode because started would still be true
	// Note: The frame handler was automatically unassigned during stop(), so this should return false
	// but NOT because of the started check (which was the original bug)
	EXPECT_FALSE(CANHardwareInterface::unassign_can_channel_frame_handler(0));

	// Clean up
	CANHardwareInterface::stop();
}

TEST(HARDWARE_INTERFACE_TESTS, StopClosesTheDriver)
{
	auto device = std::make_shared<VirtualCANPlugin>();
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, device);
	CANHardwareInterface::start();
	CANHardwareInterface::stop();

	EXPECT_FALSE(device->get_is_valid());

	// Closing on stop is what lets a user switch hardware or recover a bad connection without restarting the application
	CANHardwareInterface::assign_can_channel_frame_handler(0, device);
	CANHardwareInterface::start();

	EXPECT_TRUE(device->get_is_valid());

	CANHardwareInterface::stop();
}

TEST(HARDWARE_INTERFACE_TESTS, OneDriverCannotBeAssignedToTwoChannels)
{
	auto device = std::make_shared<VirtualCANPlugin>();
	CANHardwareInterface::set_number_of_can_channels(2);

	// Both channels would close it, so stopping channel 0 would take down the hardware channel 1 is still reading
	EXPECT_TRUE(CANHardwareInterface::assign_can_channel_frame_handler(0, device));
	EXPECT_FALSE(CANHardwareInterface::assign_can_channel_frame_handler(1, device));

	CANHardwareInterface::unassign_can_channel_frame_handler(0);
	CANHardwareInterface::set_number_of_can_channels(1);
}

class NeverValidPlugin : public CANHardwarePlugin
{
public:
	std::string get_name() const override
	{
		return "NeverValid";
	}
	bool get_is_valid() const override
	{
		return false;
	}
	void close() override
	{
	}
	void open() override
	{
	}
	bool read_frame(CANMessageFrame &) override
	{
		return false;
	}
	bool write_frame(const CANMessageFrame &) override
	{
		return false;
	}
	std::string get_last_error() const override
	{
		return "";
	}
};

TEST(HARDWARE_INTERFACE_TESTS, StartFailsWhenADriverDoesNotOpen)
{
	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<NeverValidPlugin>());

	EXPECT_FALSE(CANHardwareInterface::start());

	// Nothing is rolled back, the caller decides whether to stop
	EXPECT_TRUE(CANHardwareInterface::is_running());

	CANHardwareInterface::stop();
}

TEST(HARDWARE_INTERFACE_TESTS, OpenChannelKeepsWorkingWhenAnotherFailsToStart)
{
	auto device = std::make_shared<VirtualCANPlugin>("partial-start");
	auto peer = std::make_shared<VirtualCANPlugin>("partial-start");
	peer->open();
	CANHardwareInterface::set_number_of_can_channels(2);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<NeverValidPlugin>());
	CANHardwareInterface::assign_can_channel_frame_handler(1, device);

	EXPECT_FALSE(CANHardwareInterface::start());
	EXPECT_TRUE(device->get_is_valid());

	CANMessageFrame frame;
	memset(&frame, 0, sizeof(CANMessageFrame));
	frame.identifier = 0x612;
	frame.dataLength = 1;
	frame.channel = 1;
	EXPECT_TRUE(isobus::send_can_message_frame_to_hardware(frame));

	CANMessageFrame peerFrame;
	memset(&peerFrame, 0, sizeof(CANMessageFrame));
	EXPECT_TRUE(peer->read_frame(peerFrame, 1000));
	EXPECT_EQ(0x612u, peerFrame.identifier);

	CANHardwareInterface::stop();
	CANHardwareInterface::set_number_of_can_channels(1);
}

TEST(HARDWARE_INTERFACE_TESTS, ChannelWithoutADriverIsNotAStartFailure)
{
	CANHardwareInterface::set_number_of_can_channels(2);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());

	EXPECT_TRUE(CANHardwareInterface::start());

	CANHardwareInterface::stop();
	CANHardwareInterface::set_number_of_can_channels(1);
}

#ifdef ISOBUS_SOCKETCAN_AVAILABLE
TEST(HARDWARE_INTERFACE_TESTS, SocketCANMissingInterfaceIsNotValid)
{
	SocketCANInterface missing("agisonotreal0");
	missing.open();

	EXPECT_FALSE(missing.get_is_valid());
	EXPECT_NE(std::string::npos, missing.get_last_error().find("agisonotreal0"));
}

TEST(HARDWARE_INTERFACE_TESTS, SocketCANNameOver15CharactersIsRefused)
{
	SocketCANInterface tooLong("agisonotreal0123");
	tooLong.open();

	EXPECT_FALSE(tooLong.get_is_valid());
	EXPECT_NE(std::string::npos, tooLong.get_last_error().find("longer than 15 characters"));
}
#endif

TEST(HARDWARE_INTERFACE_TESTS, VectorASCLoggerRemovesItsListenersOnDestruction)
{
	const std::string fileName = "vector_asc_logger_listener_test.asc";
	auto receivedListeners = CANHardwareInterface::get_can_frame_received_event_dispatcher().get_listener_count();
	auto transmittedListeners = CANHardwareInterface::get_can_frame_transmitted_event_dispatcher().get_listener_count();

	{
		VectorASCLogger logger(fileName);
		EXPECT_EQ(CANHardwareInterface::get_can_frame_received_event_dispatcher().get_listener_count(), receivedListeners + 1);
		EXPECT_EQ(CANHardwareInterface::get_can_frame_transmitted_event_dispatcher().get_listener_count(), transmittedListeners + 1);
	}

	EXPECT_EQ(CANHardwareInterface::get_can_frame_received_event_dispatcher().get_listener_count(), receivedListeners);
	EXPECT_EQ(CANHardwareInterface::get_can_frame_transmitted_event_dispatcher().get_listener_count(), transmittedListeners);
	EXPECT_EQ(std::remove(fileName.c_str()), 0);
}

/// @brief Returns the abbreviated weekday of a time, as std::strftime writes it in the C locale
static std::string get_weekday_abbreviation(std::time_t time)
{
	char weekday[8] = {};
	std::strftime(weekday, sizeof(weekday), "%a", std::localtime(&time));
	return weekday;
}

TEST(HARDWARE_INTERFACE_TESTS, VectorASCLoggerWritesOneDateKeywordAndTheRightWeekday)
{
	const std::string fileName = "vector_asc_logger_date_test.asc";
	const std::string weekdayBefore = get_weekday_abbreviation(std::time(nullptr));
	{
		VectorASCLogger logger(fileName);
	}
	const std::string weekdayAfter = get_weekday_abbreviation(std::time(nullptr));

	std::string dateLine;
	{
		std::ifstream logFile(fileName);
		std::getline(logFile, dateLine);
	}
	EXPECT_EQ(std::remove(fileName.c_str()), 0);

	// "date <weekday> <month> <day> <time> <am or pm> <year>"
	ASSERT_GE(dateLine.size(), 8U) << dateLine;
	EXPECT_EQ("date ", dateLine.substr(0, 5)) << dateLine;
	EXPECT_EQ(std::string::npos, dateLine.find("date date")) << dateLine;
	// Either weekday, in case the day changed while the file was written
	const std::string weekday = dateLine.substr(5, 3);
	EXPECT_TRUE((weekdayBefore == weekday) || (weekdayAfter == weekday)) << dateLine << ", expected " << weekdayBefore;
}
