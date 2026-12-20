//================================================================================================
/// @file candlelight_protocol.hpp
///
/// @brief The candleLight/gs_usb wire format, kept free of platform headers so every transport
/// can share it and it can be unit tested.
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
/// @cond INTERNAL_CANDLELIGHT_PROTOCOL
#ifndef CANDLELIGHT_PROTOCOL_HPP
#define CANDLELIGHT_PROTOCOL_HPP

#include "candlelight_bittiming.hpp"
#include "isobus/isobus/can_message_frame.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace isobus
{
	namespace detail
	{
		// Vendor control request numbers (candle_api's candle_ctrl_req.c)
		enum : std::uint8_t
		{
			BREQ_HOST_FORMAT = 0,
			BREQ_BITTIMING = 1,
			BREQ_MODE = 2,
			BREQ_BT_CONST = 4,
			BREQ_DEVICE_CONFIG = 5,
		};
		constexpr std::uint8_t BM_REQUEST_OUT = 0x41; // OUT | VENDOR | INTERFACE
		constexpr std::uint8_t BM_REQUEST_IN = 0xC1; // IN  | VENDOR | INTERFACE

		enum : std::uint32_t
		{
			MODE_RESET = 0,
			MODE_START = 1
		};
		constexpr std::uint32_t MODE_FLAG_HW_TIMESTAMP = (1u << 4);
		constexpr std::uint32_t FEATURE_HW_TIMESTAMP = (1u << 4);
		constexpr std::uint8_t GS_CAN_FLAG_FD = (1u << 1);
		constexpr std::uint32_t HOST_FORMAT_LITTLE_ENDIAN = 0x0000beefu;

		constexpr std::uint32_t RX_ECHO_ID = 0xFFFFFFFFu; ///< Marks a frame as received, not a TX echo
		constexpr std::uint32_t ID_FLAG_EXTENDED = 0x80000000u;
		constexpr std::uint32_t ID_FLAG_RTR = 0x40000000u;
		constexpr std::uint32_t ID_FLAG_ERR = 0x20000000u;

#pragma pack(push, 1)
		struct HostConfig
		{
			std::uint32_t byteOrder;
		};
		struct DeviceMode
		{
			std::uint32_t mode;
			std::uint32_t flags;
		};
		struct DeviceConfig
		{
			std::uint8_t reserved1;
			std::uint8_t reserved2;
			std::uint8_t reserved3;
			std::uint8_t interfaceCount; ///< The number of CAN channels minus one
			std::uint32_t softwareVersion;
			std::uint32_t hardwareVersion;
		};
		/// The 24 byte frame on the bulk endpoints (20 byte host frame + 4 byte hardware timestamp)
		struct HostFrame
		{
			std::uint32_t echoID;
			std::uint32_t canID;
			std::uint8_t canDLC;
			std::uint8_t channel;
			std::uint8_t flags;
			std::uint8_t reserved;
			std::uint8_t data[8];
			std::uint32_t timestampUs;
		};
#pragma pack(pop)
		static_assert(sizeof(HostFrame) == 24, "HostFrame must match the wire layout exactly");

		constexpr std::size_t HOST_FRAME_SIZE_NO_TIMESTAMP = sizeof(HostFrame) - sizeof(std::uint32_t);

		/// @brief What a received host frame turned out to be
		enum class HostFrameKind
		{
			Data, ///< A classic data frame for the stack
			Echo, ///< The device confirming one of our own writes
			Error, ///< A CAN controller error report
			Ignored ///< RTR, CAN FD, another channel or a bad DLC
		};

		/// @brief Copies one host frame out of received bytes
		/// @param[in] buffer The received bytes
		/// @param[in] size The number of bytes, 20 to 24 for one frame
		/// @param[out] frame The frame, with a missing timestamp read as 0
		/// @returns `false` if there are too few bytes for a frame
		inline bool read_host_frame(const std::uint8_t *buffer, std::size_t size, HostFrame &frame)
		{
			if (size < HOST_FRAME_SIZE_NO_TIMESTAMP)
			{
				return false;
			}
			frame = HostFrame{};
			std::memcpy(&frame, buffer, (size < sizeof(HostFrame)) ? size : sizeof(HostFrame));
			return true;
		}

		/// @brief Sorts a received host frame and converts it if it is data
		/// @param[in] frame The received frame
		/// @param[in] channel The CAN channel the plugin uses
		/// @param[out] canFrame The data frame; only written for HostFrameKind::Data
		/// @returns What the frame is
		inline HostFrameKind decode_host_frame(const HostFrame &frame, std::uint8_t channel, CANMessageFrame &canFrame)
		{
			if (RX_ECHO_ID != frame.echoID)
			{
				return HostFrameKind::Echo;
			}
			if (0 != (frame.canID & ID_FLAG_ERR))
			{
				return HostFrameKind::Error;
			}
			if ((frame.channel != channel) || (frame.canID & ID_FLAG_RTR) ||
			    (frame.flags & GS_CAN_FLAG_FD) || (frame.canDLC > 8))
			{
				return HostFrameKind::Ignored;
			}
			canFrame = {};
			canFrame.identifier = frame.canID & 0x1FFFFFFFu;
			canFrame.isExtendedFrame = (0 != (frame.canID & ID_FLAG_EXTENDED));
			canFrame.dataLength = frame.canDLC;
			std::memcpy(canFrame.data, frame.data, canFrame.dataLength);
			canFrame.channel = frame.channel;
			canFrame.timestamp_us = frame.timestampUs;
			return HostFrameKind::Data;
		}

		/// @brief Builds the host frame to send for a classic data frame
		/// @param[in] canFrame The frame to send
		/// @param[in] channel The CAN channel the plugin uses
		/// @param[out] frame The host frame, without its echo ID
		/// @returns `false` if the DLC or identifier is out of range
		inline bool encode_host_frame(const CANMessageFrame &canFrame, std::uint8_t channel, HostFrame &frame)
		{
			if ((canFrame.dataLength > 8) ||
			    (canFrame.identifier > (canFrame.isExtendedFrame ? 0x1FFFFFFFu : 0x7FFu)))
			{
				return false;
			}
			frame = HostFrame{};
			frame.canID = (canFrame.identifier & 0x1FFFFFFFu) | (canFrame.isExtendedFrame ? ID_FLAG_EXTENDED : 0u);
			frame.canDLC = canFrame.dataLength;
			frame.channel = channel;
			std::memcpy(frame.data, canFrame.data, frame.canDLC);
			return true;
		}
	} // namespace detail
} // namespace isobus

#endif // CANDLELIGHT_PROTOCOL_HPP
/// @endcond
