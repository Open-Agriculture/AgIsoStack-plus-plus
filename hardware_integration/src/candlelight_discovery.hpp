//================================================================================================
/// @file candlelight_discovery.hpp
///
/// @brief Helpers for finding candleLight adapters on Windows, kept free of Windows headers so they can be unit tested.
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
/// @cond INTERNAL_CANDLELIGHT_DISCOVERY
#ifndef CANDLELIGHT_DISCOVERY_HPP
#define CANDLELIGHT_DISCOVERY_HPP

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace isobus
{
	namespace detail
	{
		/// @brief The parts of a GUID, laid out like the Windows GUID structure
		struct GuidParts
		{
			std::uint32_t data1; ///< The first 8 hexadecimal digits
			std::uint16_t data2; ///< The first group of 4 digits
			std::uint16_t data3; ///< The second group of 4 digits
			std::uint8_t data4[8]; ///< The third group of 4 digits, and the last 12 digits
		};

		/// @brief What Windows knows about a USB device that may be a candleLight adapter
		struct UsbDeviceProperties
		{
			std::string instanceId; ///< The device instance ID, like "USB\VID_1D50&PID_606F&MI_00\6&399064C&0&0000"
			std::string service; ///< The driver service, like "WinUSB", or empty without a driver
			std::vector<std::string> compatibleIds; ///< The compatible IDs, which have the USB interface class
		};

		/// @brief What a USB device means for finding candleLight adapters
		enum class DeviceMatch
		{
			Ignored, ///< Another device, or a part of an adapter which doesn't do CAN
			NotWinUSB, ///< The CAN interface of an adapter, without the WinUSB driver
			Candidate ///< The CAN interface of an adapter, with the WinUSB driver
		};

		/// @brief A candleLight adapter that was found
		struct DiscoveredAdapter
		{
			std::string instanceId; ///< The device instance ID, empty if Windows didn't tell it
			std::string path; ///< The device interface path to open, empty if it could not be read
			std::string error; ///< Why the path is empty
			bool isFallback; ///< `true` if the adapter doesn't have the candleLight interface GUID
		};

		/// @brief Returns a text with its ASCII letters in upper case
		/// @param[in] text The text to convert
		/// @returns The converted text
		inline std::string to_upper_ascii(std::string text)
		{
			for (char &character : text)
			{
				if ((character >= 'a') && (character <= 'z'))
				{
					character = static_cast<char>(character - 'a' + 'A');
				}
			}
			return text;
		}

		/// @brief Reads a GUID in the registry format, like "{c15b4308-04d3-11e6-b3ea-6057189e6443}"
		/// @param[in] text The text to read
		/// @param[out] guid The GUID read; unchanged if the text is malformed
		/// @returns `true` if the whole text is a GUID, otherwise `false`
		inline bool parse_guid(const std::string &text, GuidParts &guid)
		{
			static const std::string PATTERN = "{xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx}";
			std::uint8_t digits[32] = {};
			std::size_t digitCount = 0;

			if (PATTERN.size() != text.size())
			{
				return false;
			}
			for (std::size_t i = 0; i < text.size(); i++)
			{
				const char character = text[i];

				if ('x' != PATTERN[i])
				{
					if (PATTERN[i] != character)
					{
						return false;
					}
				}
				else if ((character >= '0') && (character <= '9'))
				{
					digits[digitCount++] = static_cast<std::uint8_t>(character - '0');
				}
				else if ((character >= 'a') && (character <= 'f'))
				{
					digits[digitCount++] = static_cast<std::uint8_t>(character - 'a' + 10);
				}
				else if ((character >= 'A') && (character <= 'F'))
				{
					digits[digitCount++] = static_cast<std::uint8_t>(character - 'A' + 10);
				}
				else
				{
					return false;
				}
			}

			std::uint8_t bytes[16] = {};
			for (std::size_t i = 0; i < sizeof(bytes); i++)
			{
				bytes[i] = static_cast<std::uint8_t>((digits[2 * i] << 4) | digits[(2 * i) + 1]);
			}
			guid.data1 = (static_cast<std::uint32_t>(bytes[0]) << 24) | (static_cast<std::uint32_t>(bytes[1]) << 16) |
			  (static_cast<std::uint32_t>(bytes[2]) << 8) | static_cast<std::uint32_t>(bytes[3]);
			guid.data2 = static_cast<std::uint16_t>((bytes[4] << 8) | bytes[5]);
			guid.data3 = static_cast<std::uint16_t>((bytes[6] << 8) | bytes[7]);
			std::copy(bytes + 8, bytes + 16, guid.data4);
			return true;
		}

		/// @brief Splits a list of null terminated strings, which ends with an empty string (REG_MULTI_SZ)
		/// @details Any program can write the registry, so the terminators can be missing. A single string (REG_SZ)
		/// is read as a list with one entry.
		/// @param[in] data The characters, which may be nullptr if the size is 0
		/// @param[in] size The number of characters, with the terminators that are there
		/// @returns The strings up to the first empty one or the end of the data
		inline std::vector<std::string> parse_multi_string(const char *data, std::size_t size)
		{
			std::vector<std::string> retVal;
			std::size_t start = 0;

			while ((start < size) && ('\0' != data[start]))
			{
				const char *end = std::find(data + start, data + size, '\0');
				retVal.emplace_back(data + start, end);
				start = static_cast<std::size_t>(end - data) + 1;
			}
			return retVal;
		}

		/// @brief Checks if a hardware ID or device instance ID has the USB vendor and product ID of candleLight
		/// @param[in] id The ID, like "USB\VID_1D50&PID_606F&MI_00", in any case
		/// @returns `true` if it is a candleLight adapter or one of its interfaces
		inline bool is_candlelight_id(const std::string &id)
		{
			static const std::string PREFIX = "USB\\VID_1D50&PID_606F";
			const std::string upper = to_upper_ascii(id);

			return (0 == upper.compare(0, PREFIX.size(), PREFIX)) &&
			  ((PREFIX.size() == upper.size()) || ('&' == upper[PREFIX.size()]) || ('\\' == upper[PREFIX.size()]));
		}

		/// @brief Checks if an ID belongs to one interface of a composite USB device
		/// @param[in] id The hardware ID or device instance ID, in any case
		/// @returns `true` if the ID has an interface number, like "&MI_00"
		inline bool is_composite_interface_id(const std::string &id)
		{
			return std::string::npos != to_upper_ascii(id).find("&MI_");
		}

		/// @brief Reads the USB interface class from the compatible IDs of a device
		/// @param[in] compatibleIds The compatible IDs, with one like "USB\Class_ff&SubClass_ff&Prot_ff"
		/// @returns The two digits of the class in upper case, like "FF", or an empty string if Windows doesn't tell it
		inline std::string get_usb_interface_class(const std::vector<std::string> &compatibleIds)
		{
			static const std::string PREFIX = "USB\\CLASS_";

			for (const std::string &id : compatibleIds)
			{
				const std::string upper = to_upper_ascii(id);

				if ((0 == upper.compare(0, PREFIX.size(), PREFIX)) && (upper.size() >= (PREFIX.size() + 2)))
				{
					return upper.substr(PREFIX.size(), 2);
				}
			}
			return std::string();
		}

		/// @brief Decides if a USB device is the CAN interface of a candleLight adapter that WinUSB can open
		/// @details The CAN interface has the vendor specific class. The DFU interface, for updating the firmware,
		/// has another one, and can have the WinUSB driver too. If the driver was installed for a whole composite
		/// device, Windows doesn't tell the class of the interface, so it is accepted without one.
		/// @param[in] device What Windows knows about the device
		/// @returns What to do with the device
		inline DeviceMatch match_device(const UsbDeviceProperties &device)
		{
			const std::string service = to_upper_ascii(device.service);
			const std::string interfaceClass = get_usb_interface_class(device.compatibleIds);

			// USBCCGP only splits a composite device into its interfaces, which are devices of their own
			if ((!is_candlelight_id(device.instanceId)) || ("USBCCGP" == service))
			{
				return DeviceMatch::Ignored;
			}
			if (("FF" != interfaceClass) && ((!interfaceClass.empty()) || is_composite_interface_id(device.instanceId)))
			{
				return DeviceMatch::Ignored;
			}
			return ("WINUSB" == service) ? DeviceMatch::Candidate : DeviceMatch::NotWinUSB;
		}

		/// @brief Checks if a list has an adapter with the given device instance ID, in any case
		/// @param[in] adapters The list to search
		/// @param[in] instanceId The device instance ID to look for
		/// @returns `true` if the adapter is in the list; always `false` for an empty ID
		inline bool contains_adapter(const std::vector<DiscoveredAdapter> &adapters, const std::string &instanceId)
		{
			const std::string upper = to_upper_ascii(instanceId);

			return (!upper.empty()) &&
			  std::any_of(adapters.begin(), adapters.end(), [&upper](const DiscoveredAdapter &adapter) { return upper == to_upper_ascii(adapter.instanceId); });
		}

		/// @brief Makes the list of adapters whose positions are the device indexes
		/// @param[in] standard The adapters with the candleLight interface GUID, whose order is kept
		/// @param[in] fallback The other adapters, which follow in the order of their device instance IDs
		/// @returns The adapters, each device instance ID once
		inline std::vector<DiscoveredAdapter> merge_adapters(const std::vector<DiscoveredAdapter> &standard, std::vector<DiscoveredAdapter> fallback)
		{
			std::vector<DiscoveredAdapter> retVal;

			std::stable_sort(fallback.begin(), fallback.end(), [](const DiscoveredAdapter &left, const DiscoveredAdapter &right) {
				return to_upper_ascii(left.instanceId) < to_upper_ascii(right.instanceId);
			});
			for (const std::vector<DiscoveredAdapter> *adapters : { &standard, static_cast<const std::vector<DiscoveredAdapter> *>(&fallback) })
			{
				for (const DiscoveredAdapter &adapter : *adapters)
				{
					if (!contains_adapter(retVal, adapter.instanceId))
					{
						retVal.push_back(adapter);
					}
				}
			}
			return retVal;
		}
	} // namespace detail
} // namespace isobus

#endif // CANDLELIGHT_DISCOVERY_HPP
/// @endcond
