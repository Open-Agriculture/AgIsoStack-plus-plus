//================================================================================================
/// @file socket_can_device_list_tests.cpp
///
/// @brief Tests the listing of SocketCAN interfaces against fake sysfs trees.
/// @author PhysicalFleet
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include <gtest/gtest.h>

#include "isobus/hardware_integration/available_can_drivers.hpp"

#ifndef _WIN32
#include "socket_can_device_list.hpp"

#include <unistd.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>

namespace
{
	/// A temporary directory standing in for /sys/class/net, removed by the destructor
	class FakeSysClassNet
	{
	public:
		FakeSysClassNet() :
		  root(std::filesystem::temp_directory_path() /
		       ("agisostack_sysfs_" + std::to_string(getpid()) + "_" +
		        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())))
		{
			std::filesystem::create_directories(root / "class" / "net");
		}

		~FakeSysClassNet()
		{
			std::error_code error;
			std::filesystem::remove_all(root, error);
		}

		std::string net_path() const
		{
			return (root / "class" / "net").string();
		}

		/// Writes a file below the fake sysfs root, creating its directories
		void write(const std::filesystem::path &relativePath, const std::string &content) const
		{
			std::filesystem::create_directories((root / relativePath).parent_path());
			std::ofstream(root / relativePath) << content;
		}

		/// Adds class/net/<name> with the given type, as a link into devices/ like the kernel does
		void add_interface(const std::string &name, const std::string &type, const std::string &devicePath = "") const
		{
			const std::filesystem::path interfaceDirectory = root / "devices" / "virtual" / "net" / name;
			std::filesystem::create_directories(interfaceDirectory);
			std::ofstream(interfaceDirectory / "type") << type;
			if (!devicePath.empty())
			{
				std::filesystem::create_directories(root / devicePath);
				std::filesystem::create_directory_symlink(root / devicePath, interfaceDirectory / "device");
			}
			std::filesystem::create_directory_symlink(interfaceDirectory, root / "class" / "net" / name);
		}

		/// Points <devicePath>/driver to a driver directory, like the kernel does
		void set_driver(const std::string &devicePath, const std::string &driverName) const
		{
			const std::filesystem::path driverDirectory = root / "bus" / "drivers" / driverName;
			std::filesystem::create_directories(driverDirectory);
			std::filesystem::create_directory_symlink(driverDirectory, root / devicePath / "driver");
		}

		const std::filesystem::path root;
	};
}

TEST(SOCKET_CAN_DEVICE_LIST_TESTS, ListsOnlyCANInterfaces)
{
	FakeSysClassNet sysfs;
	// A USB adapter: the interface's device is a USB interface, whose parent is the USB device
	sysfs.write("devices/usb1/1-1/serial", "0042003A5743500920373639\n");
	sysfs.write("devices/usb1/1-1/product", "candleLight USB to CAN adapter\n");
	sysfs.add_interface("can0", "280\n", "devices/usb1/1-1/1-1:1.0");
	sysfs.set_driver("devices/usb1/1-1/1-1:1.0", "gs_usb");
	// An SPI controller: no serial or product, but a driver
	sysfs.add_interface("can1", "280\n", "devices/platform/spi0/spi0.0");
	sysfs.set_driver("devices/platform/spi0/spi0.0", "mcp251x");
	// A virtual CAN interface has no device
	sysfs.add_interface("vcan0", "280\n");
	// Other network interfaces are left out
	sysfs.add_interface("eth0", "1\n", "devices/pci0000:00/0000:00:1f.6");
	sysfs.add_interface("lo", "772\n");
	sysfs.add_interface("sit0", "776\n");

	const std::vector<isobus::CANDeviceInfo> devices = isobus::detail::list_socket_can_devices(sysfs.net_path());

	ASSERT_EQ(3u, devices.size());
	EXPECT_EQ("can0", devices[0].name);
	EXPECT_EQ("0042003A5743500920373639", devices[0].serial);
	EXPECT_EQ("candleLight USB to CAN adapter", devices[0].description);
	EXPECT_EQ("can1", devices[1].name);
	EXPECT_EQ("", devices[1].serial);
	EXPECT_EQ("mcp251x", devices[1].description);
	EXPECT_EQ("vcan0", devices[2].name);
	EXPECT_EQ("", devices[2].serial);
	EXPECT_EQ("", devices[2].description);
}

TEST(SOCKET_CAN_DEVICE_LIST_TESTS, UsesTheDriverWhenTheUSBProductIsEmpty)
{
	FakeSysClassNet sysfs;
	sysfs.write("devices/usb1/1-2/serial", "ABC123");
	sysfs.write("devices/usb1/1-2/product", "\n");
	sysfs.add_interface("can0", "280", "devices/usb1/1-2/1-2:1.0");
	sysfs.set_driver("devices/usb1/1-2/1-2:1.0", "peak_usb");

	const std::vector<isobus::CANDeviceInfo> devices = isobus::detail::list_socket_can_devices(sysfs.net_path());

	ASSERT_EQ(1u, devices.size());
	EXPECT_EQ("can0", devices[0].name);
	EXPECT_EQ("ABC123", devices[0].serial);
	EXPECT_EQ("peak_usb", devices[0].description);
}

TEST(SOCKET_CAN_DEVICE_LIST_TESTS, NumbersTheChannelsOfAMultiChannelAdapter)
{
	FakeSysClassNet sysfs;
	// A dual-channel candleLight: both interfaces belong to one USB interface, numbered in dev_port
	sysfs.write("devices/usb1/1-1/serial", "0042003A5743500920373639\n");
	sysfs.write("devices/usb1/1-1/product", "candleLight USB to CAN adapter\n");
	sysfs.add_interface("can0", "280\n", "devices/usb1/1-1/1-1:1.0");
	sysfs.add_interface("can1", "280\n", "devices/usb1/1-1/1-1:1.0");
	sysfs.write("devices/virtual/net/can0/dev_port", "0\n");
	sysfs.write("devices/virtual/net/can1/dev_port", "1\n");
	sysfs.write("devices/virtual/net/can0/dev_id", "0x0\n");
	sysfs.write("devices/virtual/net/can1/dev_id", "0x0\n");
	// A PCAN-USB Pro: peak_usb numbers its channels in dev_id (hexadecimal), dev_port stays 0
	sysfs.write("devices/usb1/1-2/serial", "PEAK0001\n");
	sysfs.add_interface("can2", "280\n", "devices/usb1/1-2/1-2:1.0");
	sysfs.add_interface("can3", "280\n", "devices/usb1/1-2/1-2:1.0");
	sysfs.write("devices/virtual/net/can2/dev_port", "0\n");
	sysfs.write("devices/virtual/net/can3/dev_port", "0\n");
	sysfs.write("devices/virtual/net/can2/dev_id", "0x0\n");
	sysfs.write("devices/virtual/net/can3/dev_id", "0x1\n");
	// A driver that doesn't number its channels, and one whose attributes can't be parsed
	sysfs.write("devices/usb1/1-3/serial", "PLAIN\n");
	sysfs.add_interface("can4", "280\n", "devices/usb1/1-3/1-3:1.0");
	sysfs.add_interface("can5", "280\n", "devices/usb1/1-3/1-3:1.0");
	sysfs.write("devices/virtual/net/can5/dev_port", "1x\n");
	// Channel numbers of interfaces without a serial number are not used
	sysfs.add_interface("can6", "280\n", "devices/platform/spi0/spi0.1");
	sysfs.write("devices/virtual/net/can6/dev_port", "1\n");

	const std::vector<isobus::CANDeviceInfo> devices = isobus::detail::list_socket_can_devices(sysfs.net_path());

	ASSERT_EQ(7u, devices.size());
	EXPECT_EQ("0042003A5743500920373639", devices[0].serial);
	EXPECT_EQ("0042003A5743500920373639:1", devices[1].serial);
	EXPECT_EQ("candleLight USB to CAN adapter", devices[1].description);
	EXPECT_EQ("PEAK0001", devices[2].serial);
	EXPECT_EQ("PEAK0001:1", devices[3].serial);
	EXPECT_EQ("PLAIN", devices[4].serial);
	EXPECT_EQ("PLAIN", devices[5].serial);
	EXPECT_EQ("", devices[6].serial);
}

TEST(SOCKET_CAN_DEVICE_LIST_TESTS, SortsByNameAndSkipsUnreadableTypes)
{
	FakeSysClassNet sysfs;
	sysfs.add_interface("vcan1", "280\n");
	sysfs.add_interface("can0", " 280 \r\n");
	sysfs.add_interface("vcan0", "280");
	sysfs.add_interface("can9", "2800\n");
	sysfs.add_interface("can8", "\n");
	// An entry without a type attribute
	std::filesystem::create_directories(sysfs.root / "class" / "net" / "bonding_masters_dir");
	sysfs.write("class/net/bonding_masters", "\n");

	const std::vector<isobus::CANDeviceInfo> devices = isobus::detail::list_socket_can_devices(sysfs.net_path());

	ASSERT_EQ(3u, devices.size());
	EXPECT_EQ("can0", devices[0].name);
	EXPECT_EQ("vcan0", devices[1].name);
	EXPECT_EQ("vcan1", devices[2].name);
}

TEST(SOCKET_CAN_DEVICE_LIST_TESTS, MissingOrEmptyDirectoryGivesNoDevices)
{
	FakeSysClassNet sysfs;
	EXPECT_TRUE(isobus::detail::list_socket_can_devices(sysfs.net_path()).empty());
	EXPECT_TRUE(isobus::detail::list_socket_can_devices(sysfs.net_path() + "/missing").empty());
	EXPECT_TRUE(isobus::detail::list_socket_can_devices("").empty());
}
#endif

#ifdef ISOBUS_SOCKETCAN_AVAILABLE
// Reads the real /sys/class/net. A test machine may have no CAN interface, so only check the results are well formed.
TEST(SOCKET_CAN_DEVICE_LIST_TESTS, ListsTheSystemInterfaces)
{
	for (const isobus::CANDeviceInfo &device : isobus::SocketCANInterface::get_available_devices())
	{
		EXPECT_FALSE(device.name.empty());
		isobus::SocketCANInterface plugin(device.name);
		EXPECT_EQ(device.name, plugin.get_device_name());
	}
}
#endif
