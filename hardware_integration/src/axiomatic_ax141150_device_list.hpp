//================================================================================================
/// @file axiomatic_ax141150_device_list.hpp
///
/// @brief Helpers that list the Bluetooth serial ports a paired AX141150 converter can be behind.
/// @details Uses only the standard library and POSIX (none on Windows), so it can be unit tested
/// on any system against a fake directory.
/// @author Sujan Dumaru
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
/// @cond INTERNAL_AX141150_DEVICE_LIST
#ifndef AXIOMATIC_AX141150_DEVICE_LIST_HPP
#define AXIOMATIC_AX141150_DEVICE_LIST_HPP

#include "isobus/hardware_integration/can_hardware_plugin.hpp"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <string>
#include <vector>

#ifndef _WIN32
#include <dirent.h>
#endif

namespace isobus
{
	namespace detail
	{
		/// @brief Reads the Bluetooth address from the device instance ID of a Windows Bluetooth serial port
		/// @details The address is the text after the last `&`, up to the `_` that follows it. An all-zero
		/// address belongs to an incoming port, which waits for a device to connect and can't reach one,
		/// so it is not returned.
		/// @param[in] instanceId The device instance ID, like `BTHENUM\{00001101-...}_VID&0001004C_PID&2009\7&36A48A70&0&049D05CA5E32_C00000000`
		/// @returns The 12 hex digit address as written in the ID, or an empty string if there is none or it is all zeros
		inline std::string read_bluetooth_address(const std::string &instanceId)
		{
			constexpr std::size_t ADDRESS_DIGITS = 12;
			const std::size_t ampersand = instanceId.rfind('&');

			if (std::string::npos == ampersand)
			{
				return std::string();
			}

			const std::size_t start = ampersand + 1;
			const std::size_t end = instanceId.find('_', start);
			const std::string address = instanceId.substr(start, (std::string::npos == end) ? std::string::npos : (end - start));

			if ((ADDRESS_DIGITS != address.size()) ||
			    (!std::all_of(address.begin(), address.end(), [](char c) { return 0 != std::isxdigit(static_cast<unsigned char>(c)); })) ||
			    (std::string(ADDRESS_DIGITS, '0') == address))
			{
				return std::string();
			}
			return address;
		}

#ifndef _WIN32
		/// @brief Lists the serial ports in a directory whose names start with a prefix
		/// @details Skips the built-in ports of macOS that never lead to a converter.
		/// @param[in] directoryPath The directory to read, normally "/dev"
		/// @param[in] prefix The start of the names to keep, like "rfcomm" or "cu."
		/// @returns The ports sorted by name, with `name` the full path, or an empty list if the directory can't be read
		inline std::vector<CANDeviceInfo> list_serial_ports(const std::string &directoryPath, const std::string &prefix)
		{
			std::vector<CANDeviceInfo> devices;
			DIR *directory = opendir(directoryPath.c_str());

			if (nullptr == directory)
			{
				return devices;
			}

			for (const dirent *entry = readdir(directory); nullptr != entry; entry = readdir(directory))
			{
				const std::string entryName(entry->d_name);

				if ((0 != entryName.compare(0, prefix.size(), prefix)) ||
				    ("cu.Bluetooth-Incoming-Port" == entryName) ||
				    ("cu.debug-console" == entryName) ||
				    ("cu.wlan-debug" == entryName))
				{
					continue;
				}

				CANDeviceInfo device;
				device.name = directoryPath + "/" + entryName;
				devices.push_back(device);
			}
			closedir(directory);

			std::sort(devices.begin(), devices.end(), [](const CANDeviceInfo &a, const CANDeviceInfo &b) { return a.name < b.name; });
			return devices;
		}
#endif
	} // namespace detail
} // namespace isobus

#endif // AXIOMATIC_AX141150_DEVICE_LIST_HPP
/// @endcond
