#include <gtest/gtest.h>
#include "candlelight_protocol.hpp"

#include <cstring>

using isobus::detail::HostFrame;
using isobus::detail::HostFrameKind;

namespace
{
	HostFrame make_received_frame(std::uint32_t canID, std::uint8_t dlc)
	{
		HostFrame frame{};
		frame.echoID = isobus::detail::RX_ECHO_ID;
		frame.canID = canID;
		frame.canDLC = dlc;
		for (std::uint8_t i = 0; i < 8; i++)
		{
			frame.data[i] = static_cast<std::uint8_t>(0x10 + i);
		}
		frame.timestampUs = 123456;
		return frame;
	}
}

TEST(CANDLELIGHT_PROTOCOL, WireLayout)
{
	HostFrame frame = make_received_frame(isobus::detail::ID_FLAG_EXTENDED | 0x18EFFF80u, 8);
	const auto *bytes = reinterpret_cast<const std::uint8_t *>(&frame);
	EXPECT_EQ(24u, sizeof(HostFrame));
	EXPECT_EQ(20u, isobus::detail::HOST_FRAME_SIZE_NO_TIMESTAMP);
	EXPECT_EQ(0xFF, bytes[0]); // echo ID
	EXPECT_EQ(0x80, bytes[4]); // little endian CAN ID
	EXPECT_EQ(0x98, bytes[7]); // extended flag in the top bit
	EXPECT_EQ(8, bytes[8]); // DLC
	EXPECT_EQ(0x10, bytes[12]); // first data byte
	EXPECT_EQ(0x40, bytes[20]); // timestamp
}

TEST(CANDLELIGHT_PROTOCOL, DecodeExtendedDataFrame)
{
	isobus::CANMessageFrame canFrame{};
	const HostFrame frame = make_received_frame(isobus::detail::ID_FLAG_EXTENDED | 0x18EFFF80u, 8);
	ASSERT_EQ(HostFrameKind::Data, isobus::detail::decode_host_frame(frame, 0, canFrame));
	EXPECT_EQ(0x18EFFF80u, canFrame.identifier);
	EXPECT_TRUE(canFrame.isExtendedFrame);
	EXPECT_EQ(8, canFrame.dataLength);
	EXPECT_EQ(0, std::memcmp(frame.data, canFrame.data, 8));
	EXPECT_EQ(0, canFrame.channel);
	EXPECT_EQ(123456u, canFrame.timestamp_us);
}

TEST(CANDLELIGHT_PROTOCOL, DecodeStandardShortFrame)
{
	isobus::CANMessageFrame canFrame{};
	const HostFrame frame = make_received_frame(0x123u, 3);
	ASSERT_EQ(HostFrameKind::Data, isobus::detail::decode_host_frame(frame, 0, canFrame));
	EXPECT_EQ(0x123u, canFrame.identifier);
	EXPECT_FALSE(canFrame.isExtendedFrame);
	EXPECT_EQ(3, canFrame.dataLength);
	EXPECT_EQ(0x12, canFrame.data[2]);
	EXPECT_EQ(0, canFrame.data[3]);
}

TEST(CANDLELIGHT_PROTOCOL, DecodeSkipsNonDataFrames)
{
	isobus::CANMessageFrame canFrame{};
	canFrame.identifier = 0xABC;

	HostFrame frame = make_received_frame(0x123u, 8);
	frame.echoID = 7;
	EXPECT_EQ(HostFrameKind::Echo, isobus::detail::decode_host_frame(frame, 0, canFrame));

	frame = make_received_frame(isobus::detail::ID_FLAG_ERR | 0x20u, 8);
	EXPECT_EQ(HostFrameKind::Error, isobus::detail::decode_host_frame(frame, 0, canFrame));

	frame = make_received_frame(isobus::detail::ID_FLAG_RTR | 0x123u, 0);
	EXPECT_EQ(HostFrameKind::Ignored, isobus::detail::decode_host_frame(frame, 0, canFrame));

	frame = make_received_frame(0x123u, 8);
	frame.flags = isobus::detail::GS_CAN_FLAG_FD;
	EXPECT_EQ(HostFrameKind::Ignored, isobus::detail::decode_host_frame(frame, 0, canFrame));

	frame = make_received_frame(0x123u, 9);
	EXPECT_EQ(HostFrameKind::Ignored, isobus::detail::decode_host_frame(frame, 0, canFrame));

	frame = make_received_frame(0x123u, 8);
	frame.channel = 1;
	EXPECT_EQ(HostFrameKind::Ignored, isobus::detail::decode_host_frame(frame, 0, canFrame));

	EXPECT_EQ(0xABCu, canFrame.identifier); // Only data frames are written
}

TEST(CANDLELIGHT_PROTOCOL, EncodeRoundTrip)
{
	isobus::CANMessageFrame canFrame{};
	canFrame.identifier = 0x0CFE6CEEu;
	canFrame.isExtendedFrame = true;
	canFrame.dataLength = 5;
	for (std::uint8_t i = 0; i < 8; i++)
	{
		canFrame.data[i] = static_cast<std::uint8_t>(0xA0 + i);
	}

	HostFrame frame;
	ASSERT_TRUE(isobus::detail::encode_host_frame(canFrame, 1, frame));
	EXPECT_EQ(isobus::detail::ID_FLAG_EXTENDED | 0x0CFE6CEEu, frame.canID);
	EXPECT_EQ(5, frame.canDLC);
	EXPECT_EQ(1, frame.channel);
	EXPECT_EQ(0, frame.flags);
	EXPECT_EQ(0xA4, frame.data[4]);
	EXPECT_EQ(0, frame.data[5]); // Bytes past the DLC are not sent

	frame.echoID = isobus::detail::RX_ECHO_ID;
	isobus::CANMessageFrame decoded{};
	ASSERT_EQ(HostFrameKind::Data, isobus::detail::decode_host_frame(frame, 1, decoded));
	EXPECT_EQ(canFrame.identifier, decoded.identifier);
	EXPECT_TRUE(decoded.isExtendedFrame);
	EXPECT_EQ(0, std::memcmp(canFrame.data, decoded.data, 5));
}

TEST(CANDLELIGHT_PROTOCOL, EncodeRejectsOutOfRange)
{
	isobus::CANMessageFrame canFrame{};
	HostFrame frame;
	canFrame.identifier = 0x800;
	EXPECT_FALSE(isobus::detail::encode_host_frame(canFrame, 0, frame));
	canFrame.isExtendedFrame = true;
	EXPECT_TRUE(isobus::detail::encode_host_frame(canFrame, 0, frame));
	canFrame.identifier = 0x20000000u;
	EXPECT_FALSE(isobus::detail::encode_host_frame(canFrame, 0, frame));
	canFrame.identifier = 0x123;
	canFrame.dataLength = 9;
	EXPECT_FALSE(isobus::detail::encode_host_frame(canFrame, 0, frame));
}

TEST(CANDLELIGHT_PROTOCOL, ReadHostFrameSizes)
{
	const HostFrame sent = make_received_frame(0x123u, 8);
	const auto *bytes = reinterpret_cast<const std::uint8_t *>(&sent);
	HostFrame frame;

	ASSERT_TRUE(isobus::detail::read_host_frame(bytes, 24, frame));
	EXPECT_EQ(123456u, frame.timestampUs);

	ASSERT_TRUE(isobus::detail::read_host_frame(bytes, 20, frame));
	EXPECT_EQ(0u, frame.timestampUs); // A missing timestamp reads as 0
	EXPECT_EQ(sent.canID, frame.canID);

	EXPECT_FALSE(isobus::detail::read_host_frame(bytes, 19, frame));
	EXPECT_FALSE(isobus::detail::read_host_frame(bytes, 0, frame));
}
