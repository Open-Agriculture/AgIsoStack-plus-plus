//================================================================================================
/// @file candlelight_device_list.hpp
///
/// @brief Helpers for listing candleLight adapters, kept free of Windows headers so they can be unit tested.
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
/// @cond INTERNAL_CANDLELIGHT_DEVICE_LIST
#ifndef CANDLELIGHT_DEVICE_LIST_HPP
#define CANDLELIGHT_DEVICE_LIST_HPP

#include <cstdint>
#include <cstdlib>
#include <string>

namespace isobus
{
	namespace detail
	{
		/// @brief Returns the USB serial number from a Windows device instance ID
		/// @details The instance ID of a USB device that has a serial number ends with it, like
		/// "USB\VID_1D50&PID_606F\0042003A". Windows makes one up for a device without a serial number,
		/// and those always contain '&', like "USB\VID_1D50&PID_606F\5&2B3C4D5E&0&1".
		/// @param[in] instanceId The device instance ID of the USB device, not of one of its interfaces
		/// @returns The serial number, or an empty string if the device has none
		inline std::string serial_from_instance_id(const std::string &instanceId)
		{
			const std::size_t separator = instanceId.find_last_of('\\');

			if (std::string::npos == separator)
			{
				return std::string();
			}

			const std::string last = instanceId.substr(separator + 1);
			return (std::string::npos == last.find('&')) ? last : std::string();
		}

		/// @brief Makes the `name` of a candleLight channel in the device listing
		/// @param[in] deviceIndex The index of the device, as the constructor takes it
		/// @param[in] channel The channel on the device
		/// @returns The index, like "0", followed by ":" and the channel for every channel but the first, like "0:1"
		inline std::string make_candlelight_name(std::uint8_t deviceIndex, std::uint8_t channel)
		{
			std::string name = std::to_string(static_cast<unsigned>(deviceIndex));

			if (0 != channel)
			{
				name += ":" + std::to_string(static_cast<unsigned>(channel));
			}
			return name;
		}

		/// @brief Reads a number from 0 to 255 that fills the whole text
		/// @param[in] text The text to read
		/// @param[out] value The number read
		/// @returns `true` if the text is such a number, otherwise `false`
		inline bool parse_byte(const std::string &text, std::uint8_t &value)
		{
			if (text.empty() || (text.size() > 3) || (std::string::npos != text.find_first_not_of("0123456789")))
			{
				return false;
			}

			const unsigned long number = std::strtoul(text.c_str(), nullptr, 10);

			if (number > 255)
			{
				return false;
			}
			value = static_cast<std::uint8_t>(number);
			return true;
		}
	} // namespace detail
} // namespace isobus

#endif // CANDLELIGHT_DEVICE_LIST_HPP
/// @endcond
