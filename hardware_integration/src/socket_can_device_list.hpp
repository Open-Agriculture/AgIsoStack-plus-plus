//================================================================================================
/// @file socket_can_device_list.hpp
///
/// @brief Lists the SocketCAN network interfaces of a Linux system by reading sysfs.
/// @details Uses only POSIX and the standard library (no Linux headers), so it can be unit tested
/// on any POSIX system against a fake sysfs tree.
/// @author PhysicalFleet
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
/// @cond INTERNAL_SOCKET_CAN_DEVICE_LIST
#ifndef SOCKET_CAN_DEVICE_LIST_HPP
#define SOCKET_CAN_DEVICE_LIST_HPP

#include "isobus/hardware_integration/can_hardware_plugin.hpp"

#include <dirent.h>
#include <unistd.h>
#include <algorithm>
#include <array>
#include <fstream>
#include <string>
#include <vector>

namespace isobus
{
	namespace detail
	{
		/// @brief Reads the first line of a sysfs attribute, without surrounding whitespace
		/// @param[in] path The path of the attribute file
		/// @param[out] value The first line of the file
		/// @returns `true` if the file could be read, otherwise `false`
		inline bool read_sysfs_attribute(const std::string &path, std::string &value)
		{
			std::ifstream file(path);
			if (!file.is_open())
			{
				return false;
			}
			std::string line;
			std::getline(file, line);
			const std::size_t begin = line.find_first_not_of(" \t\r\n");
			const std::size_t end = line.find_last_not_of(" \t\r\n");
			value = (std::string::npos == begin) ? std::string() : line.substr(begin, end - begin + 1);
			return true;
		}

		/// @brief Returns the last path component of the target of a symbolic link
		/// @param[in] path The path of the symbolic link
		/// @returns The name the link points to, or an empty string if it is not a link
		inline std::string read_link_name(const std::string &path)
		{
			std::array<char, 4096> target;
			const ssize_t length = readlink(path.c_str(), target.data(), target.size() - 1);
			if (length <= 0)
			{
				return std::string();
			}
			const std::string link(target.data(), static_cast<std::size_t>(length));
			const std::size_t slash = link.find_last_of('/');
			return (std::string::npos == slash) ? link : link.substr(slash + 1);
		}

		/// @brief Lists the CAN interfaces found in a sysfs `class/net` directory
		/// @details An interface is a CAN interface if its `type` attribute is 280 (ARPHRD_CAN).
		/// For USB adapters the serial number and product name are read from the USB device
		/// the interface belongs to. Otherwise the description is the kernel driver name, if any.
		/// @param[in] sysClassNetPath The sysfs directory of the network interfaces, normally "/sys/class/net"
		/// @returns The CAN interfaces sorted by name, or an empty list if the directory can't be read
		inline std::vector<CANDeviceInfo> list_socket_can_devices(const std::string &sysClassNetPath)
		{
			std::vector<CANDeviceInfo> devices;
			DIR *directory = opendir(sysClassNetPath.c_str());

			if (nullptr == directory)
			{
				return devices;
			}

			for (const dirent *entry = readdir(directory); nullptr != entry; entry = readdir(directory))
			{
				const std::string interfaceName(entry->d_name);
				const std::string interfacePath = sysClassNetPath + "/" + interfaceName;
				std::string type;

				if (interfaceName.empty() ||
				    ('.' == interfaceName[0]) ||
				    (!read_sysfs_attribute(interfacePath + "/type", type)) ||
				    ("280" != type)) // ARPHRD_CAN
				{
					continue;
				}

				CANDeviceInfo device;
				device.name = interfaceName;
				// For a USB adapter, "device" is the USB interface and its parent the USB device
				read_sysfs_attribute(interfacePath + "/device/../serial", device.serial);
				if ((!read_sysfs_attribute(interfacePath + "/device/../product", device.description)) ||
				    device.description.empty())
				{
					device.description = read_link_name(interfacePath + "/device/driver");
				}
				devices.push_back(device);
			}
			closedir(directory);

			std::sort(devices.begin(), devices.end(), [](const CANDeviceInfo &a, const CANDeviceInfo &b) { return a.name < b.name; });
			return devices;
		}
	} // namespace detail
} // namespace isobus

#endif // SOCKET_CAN_DEVICE_LIST_HPP
/// @endcond
