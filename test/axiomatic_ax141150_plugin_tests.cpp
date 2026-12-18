//================================================================================================
/// @file axiomatic_ax141150_plugin_tests.cpp
///
/// @brief Unit tests for the Axiomatic AX141150 CAN driver.
/// @author Sujan Dumaru
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include <gtest/gtest.h>

#include "isobus/hardware_integration/axiomatic_ax141150_plugin.hpp"

#include "axiomatic_ax141150_device_list.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#ifndef _WIN32
#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#endif

#ifdef __linux__
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
#endif

using namespace isobus;

class AX141150PluginTest : public testing::Test
{
protected:
	std::vector<std::uint8_t> device_message(AX141150Plugin::MessageType type, const std::vector<std::uint8_t> &payload) const
	{
		return AX141150Plugin::encode_message(static_cast<std::uint8_t>(type), payload);
	}

	std::vector<CANMessageFrame> decode(std::vector<std::uint8_t> &buffer, std::vector<std::vector<std::uint8_t>> *responses = nullptr) const
	{
		std::deque<CANMessageFrame> frames;
		std::vector<std::vector<std::uint8_t>> ignored;
		AX141150Plugin::decode_messages(buffer, frames, (nullptr != responses) ? *responses : ignored);
		return std::vector<CANMessageFrame>(frames.begin(), frames.end());
	}
};

TEST_F(AX141150PluginTest, Crc32MatchesZlibCheckValue)
{
	const char *check = "123456789";
	EXPECT_EQ(0xCBF43926u, AX141150Plugin::crc32(reinterpret_cast<const std::uint8_t *>(check), std::strlen(check)));
}

TEST_F(AX141150PluginTest, EncodesExtendedFrame)
{
	CANMessageFrame frame = {};
	frame.identifier = 0x18EFFF80;
	frame.isExtendedFrame = true;
	frame.dataLength = 3;
	frame.data[0] = 0xAA;
	frame.data[1] = 0xBB;
	frame.data[2] = 0xCC;

	const std::vector<std::uint8_t> expectedStart = { 0x13, 10, 0x80, 0xFF, 0xEF, 0x18, 3, 0xAA, 0xBB, 0xCC };
	const std::vector<std::uint8_t> message = AX141150Plugin::encode_can_frame(frame);
	ASSERT_EQ(14u, message.size());
	EXPECT_TRUE(std::equal(expectedStart.begin(), expectedStart.end(), message.begin()));

	const std::uint32_t crc = AX141150Plugin::crc32(message.data(), expectedStart.size());
	EXPECT_EQ(static_cast<std::uint8_t>(crc), message[10]);
	EXPECT_EQ(static_cast<std::uint8_t>(crc >> 24), message[13]);
}

TEST_F(AX141150PluginTest, EncodesStandardFrame)
{
	CANMessageFrame frame = {};
	frame.identifier = 0x123;
	frame.dataLength = 0;

	const std::vector<std::uint8_t> message = AX141150Plugin::encode_can_frame(frame);
	ASSERT_EQ(9u, message.size());
	EXPECT_EQ(0x12, message[0]);
	EXPECT_EQ(5, message[1]);
	EXPECT_EQ(0x23, message[2]);
	EXPECT_EQ(0x01, message[3]);
	EXPECT_EQ(0, message[4]);
}

TEST_F(AX141150PluginTest, RejectsTooLongData)
{
	CANMessageFrame frame = {};
	frame.dataLength = 9;
	EXPECT_TRUE(AX141150Plugin::encode_can_frame(frame).empty());
	EXPECT_TRUE(AX141150Plugin::encode_message(0x67, std::vector<std::uint8_t>(254)).empty());
}

TEST_F(AX141150PluginTest, DecodesStandardAndExtendedFrames)
{
	std::vector<std::uint8_t> buffer = device_message(AX141150Plugin::MessageType::CANDataExtendedFromDevice, { 0x80, 0xFF, 0xEF, 0x18, 2, 0x01, 0x02 });
	const std::vector<std::uint8_t> standard = device_message(AX141150Plugin::MessageType::CANDataStandardFromDevice, { 0x23, 0x01, 1, 0x55 });
	buffer.insert(buffer.end(), standard.begin(), standard.end());

	const std::vector<CANMessageFrame> frames = decode(buffer);
	ASSERT_EQ(2u, frames.size());
	EXPECT_TRUE(frames[0].isExtendedFrame);
	EXPECT_EQ(0x18EFFF80u, frames[0].identifier);
	EXPECT_EQ(2, frames[0].dataLength);
	EXPECT_EQ(0x02, frames[0].data[1]);
	EXPECT_FALSE(frames[1].isExtendedFrame);
	EXPECT_EQ(0x123u, frames[1].identifier);
	EXPECT_EQ(0x55, frames[1].data[0]);
	EXPECT_TRUE(buffer.empty());
}

TEST_F(AX141150PluginTest, ResynchronisesAfterGarbage)
{
	std::vector<std::uint8_t> buffer = { 0x00, 0x21, 0xFF, 0x31, 0x01, 0x76 };
	const std::vector<std::uint8_t> message = device_message(AX141150Plugin::MessageType::CANDataStandardFromDevice, { 0x23, 0x01, 0 });
	buffer.insert(buffer.end(), message.begin(), message.end());

	EXPECT_EQ(1u, decode(buffer).size());
	EXPECT_TRUE(buffer.empty());
}

TEST_F(AX141150PluginTest, WaitsForTheRestOfAMessage)
{
	const std::vector<std::uint8_t> message = device_message(AX141150Plugin::MessageType::CANDataExtendedFromDevice, { 0x80, 0xFF, 0xEF, 0x18, 8, 1, 2, 3, 4, 5, 6, 7, 8 });
	std::vector<std::uint8_t> buffer(message.begin(), message.begin() + 9);

	EXPECT_TRUE(decode(buffer).empty());
	EXPECT_EQ(9u, buffer.size());

	buffer.insert(buffer.end(), message.begin() + 9, message.end());
	const std::vector<CANMessageFrame> frames = decode(buffer);
	ASSERT_EQ(1u, frames.size());
	EXPECT_EQ(8, frames[0].data[7]);
}

TEST_F(AX141150PluginTest, DropsMessageWithBadCrc)
{
	std::vector<std::uint8_t> buffer = device_message(AX141150Plugin::MessageType::CANDataStandardFromDevice, { 0x23, 0x01, 1, 0x55 });
	buffer.back() ^= 0xFF;

	EXPECT_TRUE(decode(buffer).empty());
}

TEST_F(AX141150PluginTest, DropsRemoteFrames)
{
	std::vector<std::uint8_t> buffer = device_message(AX141150Plugin::MessageType::CANDataExtendedFromDevice, { 0x80, 0xFF, 0xEF, 0x98, 0 });
	const std::vector<std::uint8_t> standard = device_message(AX141150Plugin::MessageType::CANDataStandardFromDevice, { 0x23, 0x09, 0 });
	buffer.insert(buffer.end(), standard.begin(), standard.end());

	EXPECT_TRUE(decode(buffer).empty());
	EXPECT_TRUE(buffer.empty());
}

TEST_F(AX141150PluginTest, DecodesMultipleFramesMessage)
{
	std::vector<std::uint8_t> buffer = device_message(AX141150Plugin::MessageType::MultipleCANFramesFromDevice,
	                                                  { 0x31, 0x80, 0xFF, 0xEF, 0x18, 1, 0x11, 0x21, 0x23, 0x01, 2, 0x22, 0x33 });

	const std::vector<CANMessageFrame> frames = decode(buffer);
	ASSERT_EQ(2u, frames.size());
	EXPECT_EQ(0x18EFFF80u, frames[0].identifier);
	EXPECT_EQ(0x11, frames[0].data[0]);
	EXPECT_EQ(0x123u, frames[1].identifier);
	EXPECT_EQ(0x33, frames[1].data[1]);
}

TEST_F(AX141150PluginTest, MatchesTheExampleMessagesOfAxiomatic)
{
	CANMessageFrame frame = {};
	frame.identifier = 0x18FF0002;
	frame.isExtendedFrame = true;
	frame.dataLength = 8;
	const std::uint8_t data[8] = { 0x11, 0xFF, 0x34, 0x22, 0x56, 0xEE, 0xAB, 0x09 };
	std::memcpy(frame.data, data, sizeof(data));
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x13, 0x0F, 0x02, 0x00, 0xFF, 0x18, 0x08, 0x11, 0xFF, 0x34, 0x22, 0x56, 0xEE, 0xAB, 0x09, 0xCA, 0x35, 0x66, 0x5E }), AX141150Plugin::encode_can_frame(frame));

	frame.identifier = 0x1F0;
	frame.isExtendedFrame = false;
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x12, 0x0D, 0xF0, 0x01, 0x08, 0x11, 0xFF, 0x34, 0x22, 0x56, 0xEE, 0xAB, 0x09, 0xBF, 0xC8, 0xA1, 0xE7 }), AX141150Plugin::encode_can_frame(frame));

	std::vector<std::uint8_t> buffer = { 0x31, 0x0F, 0xF8, 0x01, 0xFF, 0x18, 0x08, 0x11, 0x22, 0x34, 0xAA, 0xBB, 0xCC, 0x01, 0x02, 0x49, 0xD6, 0x25, 0x52 };
	std::vector<CANMessageFrame> frames = decode(buffer);
	ASSERT_EQ(1u, frames.size());
	EXPECT_TRUE(frames[0].isExtendedFrame);
	EXPECT_EQ(0x18FF01F8u, frames[0].identifier);
	EXPECT_EQ(8, frames[0].dataLength);
	EXPECT_EQ(0x11, frames[0].data[0]);
	EXPECT_EQ(0x02, frames[0].data[7]);

	buffer = { 0x21, 0x0D, 0x87, 0x01, 0x08, 0x11, 0x22, 0x34, 0xAA, 0xBB, 0xCC, 0x01, 0x02, 0x78, 0x11, 0x6F, 0x1D };
	frames = decode(buffer);
	ASSERT_EQ(1u, frames.size());
	EXPECT_FALSE(frames[0].isExtendedFrame);
	EXPECT_EQ(0x187u, frames[0].identifier);
	EXPECT_EQ(8, frames[0].dataLength);
}

TEST_F(AX141150PluginTest, DecodesConfigurationResponse)
{
	std::vector<std::uint8_t> buffer = device_message(AX141150Plugin::MessageType::ChangeConfigurationResponse, { 0x03, 0x00 });
	std::vector<std::vector<std::uint8_t>> responses;

	EXPECT_TRUE(decode(buffer, &responses).empty());
	ASSERT_EQ(1u, responses.size());
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x03, 0x00 }), responses[0]);
}

TEST_F(AX141150PluginTest, ValidatesPinsAndAddresses)
{
	EXPECT_TRUE(AX141150Plugin::is_valid_pin("000000"));
	EXPECT_FALSE(AX141150Plugin::is_valid_pin("12345"));
	EXPECT_FALSE(AX141150Plugin::is_valid_pin("12345a"));

	EXPECT_TRUE(AX141150Plugin::is_bluetooth_address("00:11:22:aa:BB:ff"));
	EXPECT_FALSE(AX141150Plugin::is_bluetooth_address("00-11-22-AA-BB-FF"));
	EXPECT_FALSE(AX141150Plugin::is_bluetooth_address("00:11:22:AA:BB:FG"));
	EXPECT_FALSE(AX141150Plugin::is_bluetooth_address("/dev/rfcomm0"));
}

TEST_F(AX141150PluginTest, ReadsTheBluetoothAddressOfAnOutgoingPort)
{
	EXPECT_EQ("049D05CA5E32", detail::read_bluetooth_address("BTHENUM\\{00001101-0000-1000-8000-00805F9B34FB}_VID&0001004C_PID&2009\\7&36A48A70&0&049D05CA5E32_C00000000"));
}

TEST_F(AX141150PluginTest, ReadsNoBluetoothAddressFromAnIncomingPortOrABadId)
{
	EXPECT_EQ("", detail::read_bluetooth_address("BTHENUM\\{00001101-0000-1000-8000-00805F9B34FB}_LOCALMFG&0000\\7&36A48A70&0&000000000000_00000000"));
	EXPECT_EQ("", detail::read_bluetooth_address("COM5"));
	EXPECT_EQ("", detail::read_bluetooth_address("BTHENUM\\7&36A48A70&0&049D05CA5E_C00000000"));
	EXPECT_EQ("", detail::read_bluetooth_address("BTHENUM\\7&36A48A70&0&049D05CA5E3G_C00000000"));
}

#ifdef __linux__
/// Acts as the converter on the master side of a pseudo terminal: answers every configuration command
/// and records what the driver sent.
class FakeConverter
{
public:
	FakeConverter()
	{
		master = posix_openpt(O_RDWR | O_NOCTTY);
		if ((-1 != master) && (0 == grantpt(master)) && (0 == unlockpt(master)))
		{
			slavePath = ptsname(master);
			worker = std::thread([this]() { run(); });
		}
	}

	~FakeConverter()
	{
		disconnect();
	}

	void disconnect()
	{
		running = false;
		if (worker.joinable())
		{
			worker.join();
		}
		if (-1 != master)
		{
			close(master);
			master = -1;
		}
	}

	void send(const std::vector<std::uint8_t> &message) const
	{
		EXPECT_EQ(static_cast<ssize_t>(message.size()), write(master, message.data(), message.size()));
	}

	std::vector<std::vector<std::uint8_t>> received_messages()
	{
		std::lock_guard<std::mutex> lock(receivedMutex);
		return received;
	}

	int master = -1;
	std::string slavePath;
	std::atomic<std::uint8_t> rejectedCommand = { 0 };
	std::atomic<std::uint8_t> lostCommand = { 0 };

private:
	void run()
	{
		std::vector<std::uint8_t> buffer;
		while (running)
		{
			struct pollfd descriptor = { master, POLLIN, 0 };
			std::uint8_t chunk[256];
			if ((poll(&descriptor, 1, 10) > 0) && (0 != (descriptor.revents & POLLIN)))
			{
				const ssize_t count = read(master, chunk, sizeof(chunk));
				if (count > 0)
				{
					buffer.insert(buffer.end(), chunk, chunk + count);
				}
			}

			while ((buffer.size() >= 2) && (buffer.size() >= (buffer[1] + 4u)))
			{
				const std::vector<std::uint8_t> message(buffer.begin(), buffer.begin() + buffer[1] + 4);
				buffer.erase(buffer.begin(), buffer.begin() + buffer[1] + 4);
				{
					std::lock_guard<std::mutex> lock(receivedMutex);
					received.push_back(message);
				}
				if (static_cast<std::uint8_t>(AX141150Plugin::MessageType::ChangeConfiguration) == message[0])
				{
					if (message[2] == lostCommand)
					{
						close(master);
						master = -1;
						return;
					}
					const std::uint8_t status = (message[2] == rejectedCommand) ? 0x01 : 0x00;
					send(AX141150Plugin::encode_message(static_cast<std::uint8_t>(AX141150Plugin::MessageType::ChangeConfigurationResponse), { message[2], status }));
				}
			}
		}
	}

	std::thread worker;
	std::atomic_bool running = { true };
	std::mutex receivedMutex;
	std::vector<std::vector<std::uint8_t>> received;
};

class AX141150ConverterTest : public AX141150PluginTest
{
protected:
	void SetUp() override
	{
		ASSERT_FALSE(converter.slavePath.empty());
	}

	template<typename Condition>
	bool wait_until(Condition condition) const
	{
		for (int elapsedMs = 0; (!condition()) && (elapsedMs < 1000); elapsedMs++)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
		return condition();
	}

	FakeConverter converter;
};

TEST_F(AX141150ConverterTest, OpensConfiguresAndExchangesFrames)
{
	AX141150Plugin plugin(converter.slavePath, AX141150Plugin::Mode::Bridge, "123456");
	plugin.open();
	ASSERT_TRUE(plugin.get_is_valid());
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xC1, 0x00 }), plugin.get_last_configuration_response());
	EXPECT_EQ("", plugin.get_last_error());

	const std::vector<std::vector<std::uint8_t>> configuration = converter.received_messages();
	ASSERT_EQ(3u, configuration.size());
	EXPECT_EQ(AX141150Plugin::encode_message(0x67, { 0xC0, '1', '2', '3', '4', '5', '6' }), configuration[0]);
	EXPECT_EQ(AX141150Plugin::encode_message(0x67, { 0x03 }), configuration[1]);
	EXPECT_EQ(AX141150Plugin::encode_message(0x67, { 0xC1 }), configuration[2]);

	CANMessageFrame frame = {};
	frame.identifier = 0x18EFFF80;
	frame.isExtendedFrame = true;
	frame.dataLength = 1;
	frame.data[0] = 0x42;
	EXPECT_TRUE(plugin.write_frame(frame));

	converter.send(device_message(AX141150Plugin::MessageType::CANDataExtendedFromDevice, { 0x81, 0xFF, 0xEF, 0x18, 1, 0x24 }));
	CANMessageFrame received = {};
	bool gotFrame = false;
	for (int attempt = 0; (!gotFrame) && (attempt < 10); attempt++)
	{
		gotFrame = plugin.read_frame(received);
	}
	ASSERT_TRUE(gotFrame);
	EXPECT_EQ(0x18EFFF81u, received.identifier);
	EXPECT_EQ(0x24, received.data[0]);

	ASSERT_TRUE(wait_until([this]() { return 4u == converter.received_messages().size(); }));
	EXPECT_EQ(AX141150Plugin::encode_can_frame(frame), converter.received_messages()[3]);

	plugin.close();
	EXPECT_FALSE(plugin.get_is_valid());
	EXPECT_FALSE(plugin.write_frame(frame));
}

TEST_F(AX141150ConverterTest, UsesTheDefaultPinInsteadOfAnInvalidOne)
{
	AX141150Plugin plugin(converter.slavePath, AX141150Plugin::Mode::Bridge, "bad");
	plugin.open();

	const std::vector<std::vector<std::uint8_t>> configuration = converter.received_messages();
	ASSERT_EQ(3u, configuration.size());
	EXPECT_EQ(AX141150Plugin::encode_message(0x67, { 0xC0, '0', '0', '0', '0', '0', '0' }), configuration[0]);
}

TEST_F(AX141150ConverterTest, OpensAnInheritedFileDescriptor)
{
	const int inherited = open(converter.slavePath.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
	ASSERT_NE(-1, inherited);
	const int flagsBefore = fcntl(inherited, F_GETFL);

	AX141150Plugin plugin("fd:" + std::to_string(inherited));
	plugin.open();
	ASSERT_TRUE(plugin.get_is_valid());
	EXPECT_EQ(3u, converter.received_messages().size());

	plugin.close();
	EXPECT_FALSE(plugin.get_is_valid());
	EXPECT_NE(-1, fcntl(inherited, F_GETFD));
	EXPECT_EQ(flagsBefore, fcntl(inherited, F_GETFL));
	close(inherited);
}

TEST_F(AX141150ConverterTest, RejectsABadDescriptorNumber)
{
	const int inherited = open(converter.slavePath.c_str(), O_RDWR | O_NOCTTY);
	ASSERT_NE(-1, inherited);

	for (const std::string &number : { std::string("x"), std::string(""), std::string("-1"), std::to_string(4294967296LL + inherited) })
	{
		AX141150Plugin plugin("fd:" + number);
		plugin.open();
		EXPECT_FALSE(plugin.get_is_valid()) << "fd:" << number;
	}
	close(inherited);
}

TEST_F(AX141150ConverterTest, ReportsARejectedPinAndStaysOpen)
{
	converter.rejectedCommand = 0xC0;
	AX141150Plugin plugin(converter.slavePath, AX141150Plugin::Mode::Bridge, "123456");
	plugin.open();

	EXPECT_TRUE(plugin.get_is_valid());
	EXPECT_NE(std::string::npos, plugin.get_last_error().find("PIN"));
	EXPECT_EQ(1u, converter.received_messages().size());
}

TEST_F(AX141150ConverterTest, ReportsARejectedModeAndLeavesConfigurationMode)
{
	converter.rejectedCommand = 0x03;
	AX141150Plugin plugin(converter.slavePath, AX141150Plugin::Mode::Bridge, "123456");
	plugin.open();

	EXPECT_TRUE(plugin.get_is_valid());
	EXPECT_FALSE(plugin.get_last_error().empty());
	const std::vector<std::vector<std::uint8_t>> configuration = converter.received_messages();
	ASSERT_EQ(3u, configuration.size());
	EXPECT_EQ(AX141150Plugin::encode_message(0x67, { 0xC1 }), configuration[2]);
}

TEST_F(AX141150ConverterTest, FailsToOpenIfTheConverterIsLostAfterRejectingTheMode)
{
	converter.rejectedCommand = 0x03;
	converter.lostCommand = 0xC1;
	AX141150Plugin plugin(converter.slavePath);
	plugin.open();

	EXPECT_FALSE(plugin.get_is_valid());
	EXPECT_FALSE(plugin.get_last_error().empty());
}

TEST_F(AX141150ConverterTest, ReopensWhileAnotherThreadReads)
{
	const int inherited = open(converter.slavePath.c_str(), O_RDWR | O_NOCTTY);
	ASSERT_NE(-1, inherited);
	AX141150Plugin plugin("fd:" + std::to_string(inherited));
	plugin.open();
	ASSERT_TRUE(plugin.get_is_valid());

	std::atomic_bool stop = { false };
	std::atomic_int framesRead = { 0 };
	std::thread reader([&]() {
		while (!stop)
		{
			if (plugin.get_is_valid())
			{
				CANMessageFrame frame = {};
				if (plugin.read_frame(frame))
				{
					++framesRead;
				}
			}
			else
			{
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			}
		}
	});

	converter.disconnect();
	const bool closed = wait_until([&plugin]() { return !plugin.get_is_valid(); });

	FakeConverter secondConverter;
	bool reopened = false;
	bool frameArrived = false;
	if (closed && (!secondConverter.slavePath.empty()))
	{
		const int extra = open(secondConverter.slavePath.c_str(), O_RDWR | O_NOCTTY);
		if (-1 != extra)
		{
			dup2(extra, inherited);
			close(extra);
			plugin.open();
			reopened = plugin.get_is_valid();
		}
	}
	if (reopened)
	{
		secondConverter.send(device_message(AX141150Plugin::MessageType::CANDataStandardFromDevice, { 0x23, 0x01, 1, 0x55 }));
		frameArrived = wait_until([&framesRead]() { return 1 == framesRead; });
	}
	stop = true;
	reader.join();

	EXPECT_TRUE(closed);
	ASSERT_TRUE(reopened);
	EXPECT_TRUE(frameArrived);
	EXPECT_EQ(1, framesRead);
	plugin.close();
	close(inherited);
}

TEST_F(AX141150ConverterTest, ClosesWhenTheConverterIsLost)
{
	AX141150Plugin plugin(converter.slavePath, AX141150Plugin::Mode::Bridge, "123456");
	plugin.open();
	ASSERT_TRUE(plugin.get_is_valid());

	converter.disconnect();
	CANMessageFrame frame = {};
	EXPECT_FALSE(plugin.read_frame(frame));
	EXPECT_FALSE(plugin.get_is_valid());
	EXPECT_FALSE(plugin.get_last_error().empty());
	EXPECT_FALSE(plugin.write_frame(frame));
}

class AX141150SocketTest : public AX141150PluginTest
{
protected:
	void SetUp() override
	{
		int sockets[2] = { -1, -1 };
		ASSERT_EQ(0, socketpair(AF_UNIX, SOCK_STREAM, 0, sockets));
		driverSide = sockets[0];
		converterSide = sockets[1];
	}

	void TearDown() override
	{
		if (-1 != driverSide)
		{
			close(driverSide);
		}
		if (-1 != converterSide)
		{
			close(converterSide);
		}
	}

	int driverSide = -1;
	int converterSide = -1;
};

TEST_F(AX141150SocketTest, OpeningAClosedSocketFails)
{
	close(converterSide);
	converterSide = -1;

	AX141150Plugin plugin("fd:" + std::to_string(driverSide));
	plugin.open();
	EXPECT_FALSE(plugin.get_is_valid());
	EXPECT_FALSE(plugin.get_last_error().empty());
}

TEST_F(AX141150SocketTest, WritingGivesUpWhenTheConverterStopsReading)
{
	AX141150Plugin plugin("fd:" + std::to_string(driverSide));
	plugin.open();
	ASSERT_TRUE(plugin.get_is_valid());

	CANMessageFrame frame = {};
	frame.identifier = 0x18EFFF80;
	frame.isExtendedFrame = true;
	frame.dataLength = 8;
	int written = 0;
	while ((written < 100000) && plugin.write_frame(frame))
	{
		written++;
	}

	EXPECT_LT(written, 100000);
	EXPECT_FALSE(plugin.get_last_error().empty());
	EXPECT_TRUE(plugin.get_is_valid());
	plugin.close();
	EXPECT_FALSE(plugin.get_is_valid());
}
#endif

#ifndef _WIN32
class AX141150SerialPortListTest : public testing::Test
{
protected:
	void SetUp() override
	{
		directory = (std::filesystem::temp_directory_path() / "agisostack_ax141150_XXXXXX").string();
		ASSERT_NE(nullptr, mkdtemp(&directory[0]));
	}

	void TearDown() override
	{
		std::filesystem::remove_all(directory);
	}

	void create_files(const std::vector<std::string> &names) const
	{
		for (const std::string &name : names)
		{
			std::ofstream(directory + "/" + name).put('\n');
		}
	}

	std::vector<std::string> list_names(const std::string &prefix) const
	{
		std::vector<std::string> names;
		for (const CANDeviceInfo &device : detail::list_serial_ports(directory, prefix))
		{
			names.push_back(device.name);
		}
		return names;
	}

	std::string directory;
};

TEST_F(AX141150SerialPortListTest, ListsThePortsWithThePrefixSortedByName)
{
	create_files({ "rfcomm1", "rfcomm0", "ttyS0" });

	EXPECT_EQ((std::vector<std::string>{ directory + "/rfcomm0", directory + "/rfcomm1" }), list_names("rfcomm"));
}

TEST_F(AX141150SerialPortListTest, SkipsTheBuiltInMacPorts)
{
	create_files({ "cu.CAN2BT", "cu.Bluetooth-Incoming-Port", "cu.debug-console", "cu.wlan-debug", "tty.CAN2BT" });

	EXPECT_EQ((std::vector<std::string>{ directory + "/cu.CAN2BT" }), list_names("cu."));
}

TEST_F(AX141150SerialPortListTest, ListsNoPortsOfAMissingDirectory)
{
	EXPECT_TRUE(detail::list_serial_ports(directory + "/missing", "rfcomm").empty());
}
#endif
