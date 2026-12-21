//================================================================================================
/// @file axiomatic_ax141150_plugin.cpp
///
/// @brief A CAN driver for the Axiomatic AX141150 CAN-Bluetooth converter (CAN2BT).
/// @author David Garrelts
/// @author Sujan Dumaru
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include "isobus/hardware_integration/axiomatic_ax141150_plugin.hpp"
#include "axiomatic_ax141150_device_list.hpp"
#include "isobus/isobus/can_constants.hpp"
#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/utility/system_timing.hpp"
#include "isobus/utility/to_string.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <limits>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <setupapi.h>
#else
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace isobus
{
	constexpr std::size_t CRC_LENGTH = 4; ///< Bytes of CRC32 at the end of each SPP message
	constexpr std::size_t HEADER_LENGTH = 2; ///< Type byte and length byte
	constexpr std::size_t MAX_MESSAGE_LENGTH = std::numeric_limits<std::uint8_t>::max(); ///< The length field is one byte
	constexpr std::size_t READ_CHUNK_SIZE = 512; ///< Bytes read from the converter per call
	constexpr std::size_t STANDARD_IDENTIFIER_LENGTH = 2; ///< Bytes of identifier in a standard frame record
	constexpr std::size_t EXTENDED_IDENTIFIER_LENGTH = 4; ///< Bytes of identifier in an extended frame record
	constexpr std::size_t MAX_FRAME_RECORD_LENGTH = 1 + EXTENDED_IDENTIFIER_LENGTH + 1 + CAN_DATA_LENGTH; ///< Type, identifier, data length and data of one record
	constexpr std::size_t MAX_FRAMES_PER_MULTIPLE_FRAMES_MESSAGE = 6; ///< Frame records in one MultipleCANFramesFromDevice message
	constexpr std::uint32_t STANDARD_IDENTIFIER_MASK = 0x7FF; ///< The 11 identifier bits of a standard frame
	constexpr std::uint32_t EXTENDED_IDENTIFIER_MASK = 0x1FFFFFFF; ///< The 29 identifier bits of an extended frame
	constexpr std::uint32_t STANDARD_RTR_FLAG = 0x0800; ///< Bit 11 of a standard identifier field
	constexpr std::uint32_t EXTENDED_RTR_FLAG = 0x80000000; ///< Bit 31 of an extended identifier field
	constexpr std::uint32_t BITS_PER_BYTE = std::numeric_limits<std::uint8_t>::digits; ///< Shift per byte of a little endian field
	constexpr std::uint32_t CRC32_INITIAL_VALUE = 0xFFFFFFFF; ///< The zlib CRC32 initial value
	constexpr std::uint32_t CRC32_POLYNOMIAL = 0xEDB88320; ///< The reflected zlib CRC32 polynomial
	constexpr std::uint32_t RECEIVE_TIMEOUT_MS = 100; ///< How long one read waits for data
	constexpr std::uint32_t WRITE_TIMEOUT_MS = 1000; ///< How long one write may block
	constexpr std::uint32_t ACKNOWLEDGEMENT_POLL_INTERVAL_MS = 50; ///< How long one read waits while waiting for a configuration acknowledgement
	constexpr std::size_t BLUETOOTH_ADDRESS_LENGTH = 6; ///< Bytes in a Bluetooth address
	constexpr std::size_t BLUETOOTH_ADDRESS_TEXT_STRIDE = 3; ///< Two hex digits and a colon per byte in the text form
	constexpr std::size_t BLUETOOTH_ADDRESS_TEXT_LENGTH = (BLUETOOTH_ADDRESS_LENGTH * BLUETOOTH_ADDRESS_TEXT_STRIDE) - 1; ///< "XX:XX:XX:XX:XX:XX"
	constexpr std::uint8_t BITS_PER_NIBBLE = 4; ///< Bits per hex digit
	constexpr std::uint8_t NIBBLE_MASK = 0x0F; ///< The low hex digit of a byte

	/// @brief Returns true for message types the converter sends to the host, so the decoder can resynchronise quickly
	/// @param[in] type The message type byte
	/// @returns `true` if the converter sends this message type
	static bool is_known_device_message_type(std::uint8_t type)
	{
		bool known = false;
		switch (static_cast<AX141150Plugin::MessageType>(type))
		{
			case AX141150Plugin::MessageType::CANDataStandardFromDevice:
			case AX141150Plugin::MessageType::CANDataExtendedFromDevice:
			case AX141150Plugin::MessageType::MapWriteResponse:
			case AX141150Plugin::MessageType::MapReadResponse:
			case AX141150Plugin::MessageType::DownloadFlashResponse:
			case AX141150Plugin::MessageType::DownloadFlashAcknowledgeResponse:
			case AX141150Plugin::MessageType::ChangeConfigurationResponse:
			case AX141150Plugin::MessageType::LEDStateResponse:
			case AX141150Plugin::MessageType::RequestPGNResponse:
			case AX141150Plugin::MessageType::MultipleCANFramesFromDevice:
			{
				known = true;
			}
			break;

			default:
				break;
		}
		return known;
	}

	/// @brief Returns the identifier length of a CAN frame record type
	/// @param[in] recordType The message or record type byte
	/// @returns The identifier length in bytes, or 0 if the type is not a CAN frame
	static std::size_t get_identifier_length(std::uint8_t recordType)
	{
		std::size_t identifierLength = 0;
		if (static_cast<std::uint8_t>(AX141150Plugin::MessageType::CANDataStandardFromDevice) == recordType)
		{
			identifierLength = STANDARD_IDENTIFIER_LENGTH;
		}
		else if (static_cast<std::uint8_t>(AX141150Plugin::MessageType::CANDataExtendedFromDevice) == recordType)
		{
			identifierLength = EXTENDED_IDENTIFIER_LENGTH;
		}
		return identifierLength;
	}

	/// @brief Checks if a length byte is possible for a message type, so a false start doesn't stall the decoder
	/// waiting for bytes that will never arrive
	/// @param[in] message The buffer at the candidate start, at least HEADER_LENGTH bytes
	/// @param[in] available Number of bytes available at `message`
	/// @returns `true` if the length is possible
	static bool is_plausible_length(const std::uint8_t *message, std::size_t available)
	{
		const std::uint8_t type = message[0];
		const std::size_t length = message[1];
		const std::size_t identifierLength = get_identifier_length(type);
		bool plausible = (length >= HEADER_LENGTH);

		if (plausible && (static_cast<std::uint8_t>(AX141150Plugin::MessageType::MultipleCANFramesFromDevice) == type))
		{
			plausible = (length <= (HEADER_LENGTH + (MAX_FRAMES_PER_MULTIPLE_FRAMES_MESSAGE * MAX_FRAME_RECORD_LENGTH)));
		}
		else if (plausible && (0 != identifierLength))
		{
			// A single frame's length is fully determined by its data length byte
			const std::size_t dataLengthIndex = HEADER_LENGTH + identifierLength;
			plausible = (length > dataLengthIndex) &&
			  (length <= (dataLengthIndex + 1 + CAN_DATA_LENGTH)) &&
			  ((available <= dataLengthIndex) || (length == (dataLengthIndex + 1 + message[dataLengthIndex])));
		}
		return plausible;
	}

	/// @brief Checks if a complete message with a valid CRC starts at `message`
	/// @param[in] message The candidate start, at least HEADER_LENGTH bytes
	/// @param[in] available Number of bytes available at `message`
	/// @returns `true` if a complete message with a valid CRC is there
	static bool is_complete_message(const std::uint8_t *message, std::size_t available)
	{
		const std::size_t length = message[1];
		bool complete = (length >= HEADER_LENGTH) && (available >= (length + CRC_LENGTH));

		if (complete)
		{
			std::uint32_t receivedCrc = 0;
			for (std::size_t i = 0; i < CRC_LENGTH; i++)
			{
				receivedCrc |= (static_cast<std::uint32_t>(message[length + i]) << (BITS_PER_BYTE * i));
			}
			complete = (receivedCrc == AX141150Plugin::crc32(message, length));
		}
		return complete;
	}

	/// @brief Decodes one CAN frame record (the frame after its type byte) starting at `data`
	/// @param[in] recordType The type byte of the record
	/// @param[in] data The record after its type byte
	/// @param[in] length Number of bytes available at `data`
	/// @param[out] frame The decoded frame
	/// @param[out] isRemoteFrame Set if the record is a remote frame
	/// @returns The number of bytes consumed, or 0 if the record is malformed
	static std::size_t decode_frame_record(std::uint8_t recordType, const std::uint8_t *data, std::size_t length, CANMessageFrame &frame, bool &isRemoteFrame)
	{
		const std::size_t identifierLength = get_identifier_length(recordType);
		std::size_t consumed = 0;

		if ((0 != identifierLength) && (length > identifierLength))
		{
			const std::uint8_t dataLength = data[identifierLength];

			if ((dataLength <= CAN_DATA_LENGTH) && (length >= (identifierLength + 1 + dataLength)))
			{
				std::uint32_t identifier = 0;
				for (std::size_t i = 0; i < identifierLength; i++)
				{
					identifier |= (static_cast<std::uint32_t>(data[i]) << (BITS_PER_BYTE * i));
				}

				if (EXTENDED_IDENTIFIER_LENGTH == identifierLength)
				{
					isRemoteFrame = (0 != (identifier & EXTENDED_RTR_FLAG));
					frame.identifier = identifier & EXTENDED_IDENTIFIER_MASK;
					frame.isExtendedFrame = true;
				}
				else
				{
					isRemoteFrame = (0 != (identifier & STANDARD_RTR_FLAG));
					frame.identifier = identifier & STANDARD_IDENTIFIER_MASK;
					frame.isExtendedFrame = false;
				}
				frame.channel = 0;
				frame.dataLength = dataLength;
				std::memset(frame.data, 0, sizeof(frame.data));
				std::memcpy(frame.data, data + identifierLength + 1, dataLength);
				frame.timestamp_us = SystemTiming::get_timestamp_us();
				consumed = identifierLength + 1 + dataLength;
			}
		}
		return consumed;
	}

	/// @brief Formats bytes as hex for logging
	/// @param[in] data The bytes to format
	/// @returns The bytes as space separated hex
	static std::string to_hex(const std::vector<std::uint8_t> &data)
	{
		static const char DIGITS[] = "0123456789ABCDEF";
		std::string text;
		for (std::uint8_t byte : data)
		{
			if (!text.empty())
			{
				text += ' ';
			}
			text += DIGITS[byte >> BITS_PER_NIBBLE];
			text += DIGITS[byte & NIBBLE_MASK];
		}
		return text;
	}

	/// @brief Checks the status byte that follows the command byte of a configuration acknowledgement
	/// @param[in] response The acknowledgement payload
	/// @returns `true` if the converter rejected the command
	static bool is_rejection(const std::vector<std::uint8_t> &response)
	{
		return (response.size() > 1) && (0 != response[1]);
	}

#ifdef _WIN32
	/// @brief Reads the COM port name of a Bluetooth serial port from its device registry key
	/// @param[in] deviceSet The device information set the device belongs to
	/// @param[in] deviceInfo The device
	/// @param[out] portName The port, like "COM5"
	/// @returns `true` if the port name could be read, otherwise `false`
	static bool read_port_name(HDEVINFO deviceSet, SP_DEVINFO_DATA &deviceInfo, std::string &portName)
	{
		bool success = false;
		const HKEY key = SetupDiOpenDevRegKey(deviceSet, &deviceInfo, DICS_FLAG_GLOBAL, 0, DIREG_DEV, KEY_READ);

		if (INVALID_HANDLE_VALUE != key)
		{
			char buffer[256] = {};
			DWORD size = sizeof(buffer);

			if (ERROR_SUCCESS == RegGetValueA(key, nullptr, "PortName", RRF_RT_REG_SZ, nullptr, buffer, &size))
			{
				portName = buffer;
				success = true;
			}
			RegCloseKey(key);
		}
		return success;
	}

	/// @brief Reads the name Windows stored for a paired Bluetooth device
	/// @param[in] address The 12 hex digit Bluetooth address of the device
	/// @returns The name, or an empty string if it can't be read
	static std::string read_bluetooth_name(const std::string &address)
	{
		char buffer[256] = {};
		DWORD size = sizeof(buffer) - 1; // Leave the last byte alone so the name stays terminated

		if (ERROR_SUCCESS != RegGetValueA(HKEY_LOCAL_MACHINE, ("SYSTEM\\CurrentControlSet\\Services\\BTHPORT\\Parameters\\Devices\\" + address).c_str(), "Name", RRF_RT_REG_BINARY, nullptr, buffer, &size))
		{
			return std::string();
		}
		return buffer;
	}
#else
	/// @brief Writes as much as fits right now. A closed socket gives an error instead of the SIGPIPE that write() raises.
	/// @param[in] descriptor The socket or serial port
	/// @param[in] data The bytes to write
	/// @param[in] length The number of bytes
	/// @returns The number of bytes written, or -1 with errno set
	static ssize_t write_available(int descriptor, const std::uint8_t *data, std::size_t length)
	{
#ifdef MSG_NOSIGNAL
		constexpr int FLAGS = MSG_DONTWAIT | MSG_NOSIGNAL;
#else
		constexpr int FLAGS = MSG_DONTWAIT; // SO_NOSIGPIPE is set when the descriptor is opened
#endif
		const ssize_t result = ::send(descriptor, data, length, FLAGS);
		return ((-1 == result) && (ENOTSOCK == errno)) ? ::write(descriptor, data, length) : result;
	}
#endif

	AX141150Plugin::AX141150Plugin(const std::string &portOrAddress, Mode mode, const std::string &configurationPin) :
	  portOrAddress(portOrAddress),
	  pin(is_valid_pin(configurationPin) ? configurationPin : DEFAULT_PIN),
	  mode(mode)
	{
		if (!is_valid_pin(configurationPin))
		{
			LOG_ERROR("[AX141150] The PIN must be exactly 6 digits, using the default PIN " + std::string(DEFAULT_PIN) + " instead.");
		}
	}

	AX141150Plugin::~AX141150Plugin()
	{
		AX141150Plugin::close();
	}

	std::string AX141150Plugin::get_name() const
	{
		return "Axiomatic AX141150";
	}

	std::vector<CANDeviceInfo> AX141150Plugin::get_available_devices()
	{
#if defined(_WIN32)
		std::vector<CANDeviceInfo> devices;
		const GUID PORTS_CLASS = { 0x4D36E978, 0xE325, 0x11CE, { 0xBF, 0xC1, 0x08, 0x00, 0x2B, 0xE1, 0x03, 0x18 } };
		const HDEVINFO deviceSet = SetupDiGetClassDevsA(&PORTS_CLASS, "BTHENUM", nullptr, DIGCF_PRESENT);

		if (INVALID_HANDLE_VALUE == deviceSet)
		{
			LOG_ERROR("[AX141150] SetupDiGetClassDevs failed with error " + isobus::to_string(GetLastError()) + ".");
			return devices;
		}

		SP_DEVINFO_DATA deviceInfo;
		std::memset(&deviceInfo, 0, sizeof(deviceInfo));
		deviceInfo.cbSize = sizeof(deviceInfo);

		for (DWORD index = 0; SetupDiEnumDeviceInfo(deviceSet, index, &deviceInfo); index++)
		{
			char instanceId[256] = {};
			CANDeviceInfo device;

			if (SetupDiGetDeviceInstanceIdA(deviceSet, &deviceInfo, instanceId, sizeof(instanceId), nullptr))
			{
				device.serial = detail::read_bluetooth_address(instanceId);
			}

			if ((!device.serial.empty()) && read_port_name(deviceSet, deviceInfo, device.name))
			{
				device.description = read_bluetooth_name(device.serial);
				devices.push_back(device);
			}
		}
		SetupDiDestroyDeviceInfoList(deviceSet);
		return devices;
#elif defined(__linux__)
		return detail::list_serial_ports("/dev", "rfcomm");
#elif defined(__APPLE__)
		return detail::list_serial_ports("/dev", "cu.");
#else
		return std::vector<CANDeviceInfo>();
#endif
	}

	bool AX141150Plugin::get_is_valid() const
	{
		return connected;
	}

	void AX141150Plugin::close()
	{
		connected = false; // The receive thread stops reading, so it doesn't keep taking the mutex first
		LOCK_GUARD(Mutex, receiveMutex);
		close_connection();
	}

	void AX141150Plugin::open()
	{
		connected = false;
		LOCK_GUARD(Mutex, receiveMutex);
		close_connection();
		receiveBuffer.clear();
		receivedFrames.clear();
		{
			LOCK_GUARD(Mutex, settingsMutex);
			lastError.clear();
			lastConfigurationResponse.clear();
		}

		bool opened = false;
		if (is_bluetooth_address(portOrAddress))
		{
#ifdef __linux__
			opened = open_rfcomm_socket();
#else
			fail_open("connecting by Bluetooth address is only supported on Linux. Pair the device and use its serial port instead.");
#endif
		}
		else
		{
			opened = open_serial_port();
		}

		if (opened)
		{
			if (CommandResult::Failed == apply_configuration())
			{
				fail_open("could not send the configuration to the converter.");
			}
			else
			{
				connected = true;
				LOG_INFO("[AX141150] Connected to " + portOrAddress + ".");
			}
		}
	}

	bool AX141150Plugin::read_frame(isobus::CANMessageFrame &canFrame)
	{
		LOCK_GUARD(Mutex, receiveMutex);
		if (receivedFrames.empty() && get_is_valid())
		{
			receive_and_decode(RECEIVE_TIMEOUT_MS);
		}

		if (receivedFrames.empty())
		{
			return false;
		}

		canFrame = receivedFrames.front();
		receivedFrames.pop_front();
		return true;
	}

	bool AX141150Plugin::write_frame(const isobus::CANMessageFrame &canFrame)
	{
		const std::vector<std::uint8_t> message = encode_can_frame(canFrame);
		LOCK_GUARD(Mutex, connectionMutex);
		return connected && write_bytes(message); // Checked under the lock, as the driver may have been reopened while waiting for it
	}

	std::string AX141150Plugin::get_last_error() const
	{
		LOCK_GUARD(Mutex, settingsMutex);
		return lastError;
	}

	std::vector<std::uint8_t> AX141150Plugin::get_last_configuration_response() const
	{
		LOCK_GUARD(Mutex, settingsMutex);
		return lastConfigurationResponse;
	}

	bool AX141150Plugin::is_valid_pin(const std::string &pinToCheck)
	{
		return (PIN_LENGTH == pinToCheck.size()) &&
		  std::all_of(pinToCheck.begin(), pinToCheck.end(), [](char c) { return (c >= '0') && (c <= '9'); });
	}

	bool AX141150Plugin::is_bluetooth_address(const std::string &text)
	{
		if (BLUETOOTH_ADDRESS_TEXT_LENGTH != text.size())
		{
			return false;
		}
		for (std::size_t i = 0; i < text.size(); i++)
		{
			if ((BLUETOOTH_ADDRESS_TEXT_STRIDE - 1) == (i % BLUETOOTH_ADDRESS_TEXT_STRIDE))
			{
				if (':' != text[i])
				{
					return false;
				}
			}
			else if (0 == std::isxdigit(static_cast<unsigned char>(text[i])))
			{
				return false;
			}
		}
		return true;
	}

	std::uint32_t AX141150Plugin::crc32(const std::uint8_t *data, std::size_t length)
	{
		std::uint32_t crc = CRC32_INITIAL_VALUE;
		for (std::size_t i = 0; i < length; i++)
		{
			crc ^= data[i];
			for (std::uint32_t bit = 0; bit < BITS_PER_BYTE; bit++)
			{
				crc = (crc >> 1) ^ (CRC32_POLYNOMIAL & (0 - (crc & 1)));
			}
		}
		return ~crc;
	}

	std::vector<std::uint8_t> AX141150Plugin::encode_message(std::uint8_t type, const std::vector<std::uint8_t> &payload)
	{
		std::vector<std::uint8_t> message;

		if ((HEADER_LENGTH + payload.size()) > MAX_MESSAGE_LENGTH)
		{
			return message;
		}

		message.reserve(HEADER_LENGTH + payload.size() + CRC_LENGTH);
		message.push_back(type);
		message.push_back(static_cast<std::uint8_t>(HEADER_LENGTH + payload.size()));
		message.insert(message.end(), payload.begin(), payload.end());

		const std::uint32_t crc = crc32(message.data(), message.size());
		for (std::size_t i = 0; i < CRC_LENGTH; i++)
		{
			message.push_back(static_cast<std::uint8_t>(crc >> (BITS_PER_BYTE * i)));
		}
		return message;
	}

	std::vector<std::uint8_t> AX141150Plugin::encode_can_frame(const CANMessageFrame &canFrame)
	{
		std::vector<std::uint8_t> message;

		if (canFrame.dataLength <= CAN_DATA_LENGTH)
		{
			const bool extended = canFrame.isExtendedFrame;
			const std::uint32_t identifier = canFrame.identifier & (extended ? EXTENDED_IDENTIFIER_MASK : STANDARD_IDENTIFIER_MASK);
			const std::size_t identifierLength = extended ? EXTENDED_IDENTIFIER_LENGTH : STANDARD_IDENTIFIER_LENGTH;
			const MessageType type = extended ? MessageType::CANDataExtendedToDevice : MessageType::CANDataStandardToDevice;
			std::vector<std::uint8_t> payload;

			for (std::size_t i = 0; i < identifierLength; i++)
			{
				payload.push_back(static_cast<std::uint8_t>(identifier >> (BITS_PER_BYTE * i)));
			}
			payload.push_back(canFrame.dataLength);
			payload.insert(payload.end(), canFrame.data, canFrame.data + canFrame.dataLength);
			message = encode_message(static_cast<std::uint8_t>(type), payload);
		}
		return message;
	}

	void AX141150Plugin::decode_messages(std::vector<std::uint8_t> &buffer,
	                                     std::deque<CANMessageFrame> &frames,
	                                     std::vector<std::vector<std::uint8_t>> &configurationResponses)
	{
		std::size_t position = 0;

		while ((buffer.size() - position) >= (HEADER_LENGTH + CRC_LENGTH))
		{
			const std::uint8_t type = buffer[position];
			const std::size_t length = buffer[position + 1];

			if ((!is_known_device_message_type(type)) || (!is_plausible_length(buffer.data() + position, buffer.size() - position)))
			{
				position++; // Not the start of a message, resynchronise
				continue;
			}

			if ((buffer.size() - position) < (length + CRC_LENGTH))
			{
				// Either the rest of the message hasn't arrived yet, or this is a false start.
				// If a complete valid message follows, it's a false start, so skip it instead of waiting.
				bool laterMessageFound = false;
				for (std::size_t candidate = position + 1; (!laterMessageFound) && ((buffer.size() - candidate) >= (HEADER_LENGTH + CRC_LENGTH)); candidate++)
				{
					laterMessageFound = is_known_device_message_type(buffer[candidate]) &&
					  is_plausible_length(buffer.data() + candidate, buffer.size() - candidate) &&
					  is_complete_message(buffer.data() + candidate, buffer.size() - candidate);
				}

				if (laterMessageFound)
				{
					position++;
					continue;
				}
				break; // Wait for the rest of the message
			}

			const std::uint8_t *message = buffer.data() + position;

			if (!is_complete_message(message, buffer.size() - position))
			{
				position++; // Corrupted or false start, resynchronise
				continue;
			}

			const std::uint8_t *payload = message + HEADER_LENGTH;
			const std::size_t payloadLength = length - HEADER_LENGTH;

			switch (type)
			{
				case static_cast<std::uint8_t>(MessageType::CANDataStandardFromDevice):
				case static_cast<std::uint8_t>(MessageType::CANDataExtendedFromDevice):
				{
					CANMessageFrame frame;
					bool isRemoteFrame = false;
					if ((0 != decode_frame_record(type, payload, payloadLength, frame, isRemoteFrame)) && (!isRemoteFrame))
					{
						frames.push_back(frame);
					}
				}
				break;

				case static_cast<std::uint8_t>(MessageType::MultipleCANFramesFromDevice):
				{
					std::size_t offset = 0;
					while (offset < payloadLength)
					{
						CANMessageFrame frame;
						bool isRemoteFrame = false;
						const std::size_t consumed = decode_frame_record(payload[offset], payload + offset + 1, payloadLength - offset - 1, frame, isRemoteFrame);
						if (0 == consumed)
						{
							break;
						}
						if (!isRemoteFrame)
						{
							frames.push_back(frame);
						}
						offset += consumed + 1;
					}
				}
				break;

				case static_cast<std::uint8_t>(MessageType::ChangeConfigurationResponse):
				{
					configurationResponses.emplace_back(payload, payload + payloadLength);
				}
				break;

				default:
				{
					// Valid message that this driver doesn't use (MAP responses, LED state, ...)
				}
				break;
			}
			position += length + CRC_LENGTH;
		}

		buffer.erase(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(position));
	}

	bool AX141150Plugin::is_connection_open() const
	{
		LOCK_GUARD(Mutex, connectionMutex);
#ifdef _WIN32
		return (nullptr != handle);
#else
		return (-1 != fileDescriptor);
#endif
	}

	void AX141150Plugin::close_connection()
	{
		connected = false;
		LOCK_GUARD(Mutex, connectionMutex);
#ifdef _WIN32
		if (nullptr != handle)
		{
			CloseHandle(static_cast<HANDLE>(handle));
			handle = nullptr;
		}
#else
		if (-1 != fileDescriptor)
		{
			::close(fileDescriptor);
			fileDescriptor = -1;
		}
#endif
	}

	bool AX141150Plugin::open_serial_port()
	{
#ifdef _WIN32
		std::string path = portOrAddress;
		if (0 != path.compare(0, 4, "\\\\.\\"))
		{
			path = "\\\\.\\" + path; // Required for COM10 and above
		}

		const HANDLE portHandle = CreateFileA(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
		if (INVALID_HANDLE_VALUE == portHandle)
		{
			fail_open("CreateFile failed with error " + isobus::to_string(GetLastError()) + ".");
			return false;
		}
		{
			LOCK_GUARD(Mutex, connectionMutex);
			handle = portHandle;
		}

		DCB settings;
		std::memset(&settings, 0, sizeof(settings));
		settings.DCBlength = sizeof(settings);
		if (!GetCommState(portHandle, &settings))
		{
			fail_open("GetCommState failed with error " + isobus::to_string(GetLastError()) + ".");
			return false;
		}
		settings.BaudRate = CBR_115200; // Ignored by Bluetooth virtual COM ports, but must be valid
		settings.ByteSize = 8;
		settings.Parity = NOPARITY;
		settings.StopBits = ONESTOPBIT;
		settings.fBinary = TRUE;
		settings.fParity = FALSE;
		settings.fOutxCtsFlow = FALSE;
		settings.fOutxDsrFlow = FALSE;
		settings.fDtrControl = DTR_CONTROL_ENABLE;
		settings.fRtsControl = RTS_CONTROL_ENABLE;
		settings.fOutX = FALSE;
		settings.fInX = FALSE;
		if (!SetCommState(portHandle, &settings))
		{
			fail_open("SetCommState failed with error " + isobus::to_string(GetLastError()) + ".");
			return false;
		}

		// Make ReadFile return at once with the bytes that already arrived, receive_and_decode() does the waiting
		COMMTIMEOUTS timeouts;
		std::memset(&timeouts, 0, sizeof(timeouts));
		timeouts.ReadIntervalTimeout = MAXDWORD;
		timeouts.WriteTotalTimeoutConstant = WRITE_TIMEOUT_MS;
		if (!SetCommTimeouts(portHandle, &timeouts))
		{
			fail_open("SetCommTimeouts failed with error " + isobus::to_string(GetLastError()) + ".");
			return false;
		}
		PurgeComm(portHandle, PURGE_RXCLEAR | PURGE_TXCLEAR);
		return true;
#else
		{
			LOCK_GUARD(Mutex, connectionMutex);
			if (0 == portOrAddress.compare(0, 3, "fd:"))
			{
				// A descriptor the host app already connected, like the Android one bridged from a Java BluetoothSocket.
				// Duplicated so close() and a later open() leave the caller's descriptor alone.
				const char *number = portOrAddress.c_str() + 3;
				char *end = nullptr;
				const long inheritedDescriptor = std::strtol(number, &end, 10);
				errno = EBADF;
				const bool isDescriptor = ('\0' == *end) && (end != number) && (inheritedDescriptor >= 0) && (inheritedDescriptor <= std::numeric_limits<int>::max());
				fileDescriptor = isDescriptor ? fcntl(static_cast<int>(inheritedDescriptor), F_DUPFD_CLOEXEC, 0) : -1;
			}
			else
			{
				fileDescriptor = ::open(portOrAddress.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
			}
		}
		if (-1 == fileDescriptor)
		{
			fail_open("open() failed: " + std::string(std::strerror(errno)));
			return false;
		}

		struct termios settings;
		if (0 == tcgetattr(fileDescriptor, &settings))
		{
			cfmakeraw(&settings);
			cfsetispeed(&settings, B115200); // Ignored by RFCOMM TTYs, but must be valid
			cfsetospeed(&settings, B115200);
			settings.c_cflag |= (CLOCAL | CREAD);
			settings.c_cc[VMIN] = 0;
			settings.c_cc[VTIME] = 0;
			if (0 != tcsetattr(fileDescriptor, TCSANOW, &settings))
			{
				fail_open("tcsetattr() failed: " + std::string(std::strerror(errno)));
				return false;
			}
			tcflush(fileDescriptor, TCIOFLUSH);
		}
		// else: not a TTY (for example a socket the app connected), use it as a plain byte stream
#ifdef SO_NOSIGPIPE
		else
		{
			const int enabled = 1;
			setsockopt(fileDescriptor, SOL_SOCKET, SO_NOSIGPIPE, &enabled, sizeof(enabled));
		}
#endif
		return true;
#endif
	}

#ifdef __linux__
	bool AX141150Plugin::open_rfcomm_socket()
	{
		// Mirrors struct sockaddr_rc from BlueZ, so there's no dependency on libbluetooth headers
		struct RfcommSocketAddress
		{
			sa_family_t family;
			std::array<std::uint8_t, BLUETOOTH_ADDRESS_LENGTH> address;
			std::uint8_t channel;
		};
		static_assert(2 == offsetof(RfcommSocketAddress, address), "Unexpected sockaddr_rc layout");
		static_assert(8 == offsetof(RfcommSocketAddress, channel), "Unexpected sockaddr_rc layout");

		constexpr int ADDRESS_FAMILY_BLUETOOTH = 31; // AF_BLUETOOTH
		constexpr int PROTOCOL_RFCOMM = 3; // BTPROTO_RFCOMM
		constexpr int CONNECT_TIMEOUT_MS = 10000; // A blocking connect() holds open() until BlueZ gives up on a converter that is off or out of range

		RfcommSocketAddress socketAddress;
		std::memset(&socketAddress, 0, sizeof(socketAddress));
		socketAddress.family = ADDRESS_FAMILY_BLUETOOTH;
		socketAddress.channel = DEFAULT_RFCOMM_CHANNEL;
		for (std::size_t i = 0; i < BLUETOOTH_ADDRESS_LENGTH; i++)
		{
			// BlueZ stores the address least significant byte first, the text form is most significant first
			socketAddress.address[BLUETOOTH_ADDRESS_LENGTH - 1 - i] = static_cast<std::uint8_t>(std::stoul(portOrAddress.substr(i * BLUETOOTH_ADDRESS_TEXT_STRIDE, BLUETOOTH_ADDRESS_TEXT_STRIDE - 1), nullptr, 16));
		}

		{
			LOCK_GUARD(Mutex, connectionMutex);
			fileDescriptor = socket(ADDRESS_FAMILY_BLUETOOTH, SOCK_STREAM | SOCK_NONBLOCK, PROTOCOL_RFCOMM);
		}
		if (-1 == fileDescriptor)
		{
			fail_open("socket() failed: " + std::string(std::strerror(errno)) + ". Is Bluetooth available on this system?");
			return false;
		}

		int connectError = 0;
		if (0 != connect(fileDescriptor, reinterpret_cast<struct sockaddr *>(&socketAddress), sizeof(socketAddress)))
		{
			connectError = errno;
		}

		if (EINPROGRESS == connectError)
		{
			struct pollfd pollingFileDescriptor;
			pollingFileDescriptor.fd = fileDescriptor;
			pollingFileDescriptor.events = POLLOUT;
			pollingFileDescriptor.revents = 0;
			socklen_t errorLength = sizeof(connectError);

			const int pollResult = poll(&pollingFileDescriptor, 1, CONNECT_TIMEOUT_MS);
			if (0 == pollResult)
			{
				connectError = ETIMEDOUT;
			}
			else if ((-1 == pollResult) || (0 != getsockopt(fileDescriptor, SOL_SOCKET, SO_ERROR, &connectError, &errorLength)))
			{
				connectError = errno;
			}
		}

		if (0 != connectError)
		{
			fail_open("connect() on RFCOMM channel " + isobus::to_string(static_cast<int>(DEFAULT_RFCOMM_CHANNEL)) + " failed: " + std::string(std::strerror(connectError)) + ". Make sure the converter is powered, in range and paired.");
			return false;
		}
		return true;
	}
#endif

	AX141150Plugin::CommandResult AX141150Plugin::apply_configuration()
	{
		CommandResult result = send_configuration_command(build_enter_configuration_payload());
		if (CommandResult::Sent == result)
		{
			const ConfigurationCommand modeCommand = (Mode::Bridge == mode) ? ConfigurationCommand::UseBridgeMode : ConfigurationCommand::UseInterfaceMode;
			result = send_configuration_command({ static_cast<std::uint8_t>(modeCommand) });

			// Leave configuration mode even if the operating mode was refused
			const CommandResult exitResult = send_configuration_command({ static_cast<std::uint8_t>(ConfigurationCommand::ExitConfigurationMode) });
			if ((CommandResult::Sent == result) || (CommandResult::Failed == exitResult))
			{
				result = exitResult;
			}
		}
		return result;
	}

	AX141150Plugin::CommandResult AX141150Plugin::send_configuration_command(const std::vector<std::uint8_t> &payload)
	{
		{
			LOCK_GUARD(Mutex, settingsMutex);
			lastConfigurationResponse.clear();
		}

		bool written = false;
		{
			LOCK_GUARD(Mutex, connectionMutex);
			written = write_bytes(encode_message(static_cast<std::uint8_t>(MessageType::ChangeConfiguration), payload));
		}
		if (!written)
		{
			return CommandResult::Failed;
		}

		const std::uint32_t startTime = SystemTiming::get_timestamp_ms();
		std::vector<std::uint8_t> response;
		bool acknowledged = false;
		while ((!acknowledged) && is_connection_open() && (!SystemTiming::time_expired_ms(startTime, DEFAULT_CONFIGURATION_TIMEOUT_MS)))
		{
			receive_and_decode(ACKNOWLEDGEMENT_POLL_INTERVAL_MS);
			response = get_last_configuration_response();
			acknowledged = (!response.empty()) && (payload.front() == response.front());
		}

		if (!is_connection_open())
		{
			return CommandResult::Failed;
		}
		if (!acknowledged)
		{
			LOG_WARNING("[AX141150] No acknowledgement for configuration command 0x" + to_hex({ payload.front() }) + ". Check the PIN if the mode doesn't change.");
			return CommandResult::Sent;
		}
		return is_rejection(response) ? CommandResult::Rejected : CommandResult::Sent;
	}

	std::vector<std::uint8_t> AX141150Plugin::build_enter_configuration_payload() const
	{
		std::vector<std::uint8_t> payload;
		payload.push_back(static_cast<std::uint8_t>(ConfigurationCommand::EnterConfigurationMode));

		// PIN digits are sent as ASCII characters, one per byte ("000000" -> 0x30 x 6), as in Axiomatic's AN404 example
		payload.insert(payload.end(), pin.begin(), pin.end());
		return payload;
	}

	bool AX141150Plugin::write_bytes(const std::vector<std::uint8_t> &data)
	{
#ifdef _WIN32
		DWORD written = 0;
		return (!data.empty()) &&
		  (nullptr != handle) &&
		  (TRUE == WriteFile(static_cast<HANDLE>(handle), data.data(), static_cast<DWORD>(data.size()), &written, nullptr)) &&
		  (written == data.size());
#else
		if (data.empty() || (-1 == fileDescriptor))
		{
			return false;
		}

		const std::uint32_t startTime = SystemTiming::get_timestamp_ms();
		std::size_t total = 0;
		std::string error;
		while (error.empty() && (total < data.size()))
		{
			const std::uint32_t remainingMs = WRITE_TIMEOUT_MS - std::min(SystemTiming::get_time_elapsed_ms(startTime), WRITE_TIMEOUT_MS);
			struct pollfd pollingFileDescriptor = { fileDescriptor, POLLOUT, 0 };
			if (poll(&pollingFileDescriptor, 1, static_cast<int>(remainingMs)) > 0)
			{
				const ssize_t result = write_available(fileDescriptor, data.data() + total, data.size() - total);
				if (result >= 0)
				{
					total += static_cast<std::size_t>(result);
				}
				else if ((EINTR != errno) && (EAGAIN != errno))
				{
					error = std::strerror(errno);
				}
			}
			if (error.empty() && (total < data.size()) && SystemTiming::time_expired_ms(startTime, WRITE_TIMEOUT_MS))
			{
				error = "the converter stopped accepting data";
			}
		}

		if (!error.empty())
		{
			set_last_error("Writing to the converter failed: " + error);
		}
		return error.empty();
#endif
	}

	bool AX141150Plugin::receive_and_decode(std::uint32_t timeoutMs)
	{
		std::array<std::uint8_t, READ_CHUNK_SIZE> chunk;
		std::size_t bytesRead = 0;

#ifdef _WIN32
		// Windows runs one call at a time on this handle, so waiting inside ReadFile would hold up every write
		const std::uint32_t startTime = SystemTiming::get_timestamp_ms();
		DWORD commErrors = 0;
		COMSTAT status;
		std::memset(&status, 0, sizeof(status));
		bool portReady = (FALSE != ClearCommError(static_cast<HANDLE>(handle), &commErrors, &status));
		while (portReady && (0 == status.cbInQue) && (!SystemTiming::time_expired_ms(startTime, timeoutMs)))
		{
			Sleep(1);
			portReady = (FALSE != ClearCommError(static_cast<HANDLE>(handle), &commErrors, &status));
		}

		DWORD count = 0;
		if ((!portReady) || (!ReadFile(static_cast<HANDLE>(handle), chunk.data(), static_cast<DWORD>(chunk.size()), &count, nullptr)))
		{
			set_last_error("Reading the port failed with error " + isobus::to_string(GetLastError()) + ", closing the connection.");
			close_connection();
			return false;
		}
		bytesRead = count;
#else
		struct pollfd pollingFileDescriptor;
		pollingFileDescriptor.fd = fileDescriptor;
		pollingFileDescriptor.events = POLLIN;
		pollingFileDescriptor.revents = 0;

		const int pollResult = poll(&pollingFileDescriptor, 1, static_cast<int>(timeoutMs));
		if (pollResult <= 0)
		{
			return false;
		}

		if (0 != (pollingFileDescriptor.revents & POLLIN))
		{
			const ssize_t result = ::read(fileDescriptor, chunk.data(), chunk.size());
			if (result > 0)
			{
				bytesRead = static_cast<std::size_t>(result);
			}
			else if ((0 == result) || ((EINTR != errno) && (EAGAIN != errno)))
			{
				set_last_error("The connection to the converter was lost, closing it.");
				close_connection();
				return false;
			}
		}
		else if (0 != (pollingFileDescriptor.revents & (POLLERR | POLLHUP | POLLNVAL)))
		{
			set_last_error("The connection to the converter was lost, closing it.");
			close_connection();
			return false;
		}
#endif

		if (0 == bytesRead)
		{
			return false;
		}

		receiveBuffer.insert(receiveBuffer.end(), chunk.data(), chunk.data() + bytesRead);

		std::vector<std::vector<std::uint8_t>> responses;
		decode_messages(receiveBuffer, receivedFrames, responses);

		if (!responses.empty())
		{
			for (const auto &response : responses)
			{
				LOG_DEBUG("[AX141150] Configuration response: " + to_hex(response));
				if (is_rejection(response))
				{
					const bool pinRejected = (static_cast<std::uint8_t>(ConfigurationCommand::EnterConfigurationMode) == response[0]);
					set_last_error("The converter rejected configuration command 0x" + to_hex({ response[0] }) + " with status 0x" + to_hex({ response[1] }) +
					               (pinRejected ? ". Check the PIN, the operating mode was not changed." : "."));
				}
			}
			LOCK_GUARD(Mutex, settingsMutex);
			lastConfigurationResponse = responses.back();
		}
		return true;
	}

	void AX141150Plugin::set_last_error(const std::string &error)
	{
		{
			LOCK_GUARD(Mutex, settingsMutex);
			lastError = error;
		}
		LOG_ERROR("[AX141150] " + error);
	}

	void AX141150Plugin::fail_open(const std::string &reason)
	{
		close_connection();
		set_last_error("Unable to open " + portOrAddress + ", " + reason);
	}
}
