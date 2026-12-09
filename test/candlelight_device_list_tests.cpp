#include <gtest/gtest.h>
#include "candlelight_device_list.hpp"
#include "isobus/hardware_integration/available_can_drivers.hpp"

TEST(CANDLELIGHT_DEVICE_LIST, SerialFromInstanceId)
{
	EXPECT_EQ("0042003A", isobus::detail::serial_from_instance_id("USB\\VID_1D50&PID_606F\\0042003A"));
	// Windows makes up an ID with '&' for a device without a serial number
	EXPECT_EQ("", isobus::detail::serial_from_instance_id("USB\\VID_1D50&PID_606F\\5&2B3C4D5E&0&1"));
	EXPECT_EQ("", isobus::detail::serial_from_instance_id("USB\\VID_1D50&PID_606F\\"));
	EXPECT_EQ("", isobus::detail::serial_from_instance_id("no separator"));
	EXPECT_EQ("", isobus::detail::serial_from_instance_id(""));
}

TEST(CANDLELIGHT_DEVICE_LIST, MakeName)
{
	EXPECT_EQ("0", isobus::detail::make_candlelight_name(0, 0));
	EXPECT_EQ("0:1", isobus::detail::make_candlelight_name(0, 1));
	EXPECT_EQ("12:3", isobus::detail::make_candlelight_name(12, 3));
	EXPECT_EQ("255", isobus::detail::make_candlelight_name(255, 0));
}

TEST(CANDLELIGHT_DEVICE_LIST, ParseByte)
{
	std::uint8_t value = 7;
	EXPECT_TRUE(isobus::detail::parse_byte("0", value));
	EXPECT_EQ(0, value);
	EXPECT_TRUE(isobus::detail::parse_byte("255", value));
	EXPECT_EQ(255, value);
	EXPECT_FALSE(isobus::detail::parse_byte("256", value));
	EXPECT_FALSE(isobus::detail::parse_byte("", value));
	EXPECT_FALSE(isobus::detail::parse_byte("-1", value));
	EXPECT_FALSE(isobus::detail::parse_byte("1a", value));
	EXPECT_FALSE(isobus::detail::parse_byte("0001", value));
	EXPECT_EQ(255, value);
}

#ifdef ISOBUS_WINDOWSCANDLELIGHT_AVAILABLE
TEST(CANDLELIGHT_DEVICE_LIST, ParseDeviceName)
{
	std::uint8_t deviceIndex = 9;
	std::uint8_t channel = 9;

	EXPECT_TRUE(isobus::CandleLightWindowsPlugin::parse_device_name("0", deviceIndex, channel));
	EXPECT_EQ(0, deviceIndex);
	EXPECT_EQ(0, channel);
	EXPECT_TRUE(isobus::CandleLightWindowsPlugin::parse_device_name("2:1", deviceIndex, channel));
	EXPECT_EQ(2, deviceIndex);
	EXPECT_EQ(1, channel);

	// Every name the listing makes reads back to the same index and channel
	for (unsigned index = 0; index < 256; index += 51)
	{
		for (unsigned onDevice = 0; onDevice < 3; onDevice++)
		{
			const std::string name = isobus::detail::make_candlelight_name(static_cast<std::uint8_t>(index), static_cast<std::uint8_t>(onDevice));
			ASSERT_TRUE(isobus::CandleLightWindowsPlugin::parse_device_name(name, deviceIndex, channel)) << name;
			EXPECT_EQ(index, deviceIndex);
			EXPECT_EQ(onDevice, channel);
		}
	}

	// Rejected names leave the outputs alone
	deviceIndex = 9;
	channel = 9;
	EXPECT_FALSE(isobus::CandleLightWindowsPlugin::parse_device_name("", deviceIndex, channel));
	EXPECT_FALSE(isobus::CandleLightWindowsPlugin::parse_device_name(":1", deviceIndex, channel));
	EXPECT_FALSE(isobus::CandleLightWindowsPlugin::parse_device_name("0:", deviceIndex, channel));
	EXPECT_FALSE(isobus::CandleLightWindowsPlugin::parse_device_name("0:0", deviceIndex, channel));
	EXPECT_FALSE(isobus::CandleLightWindowsPlugin::parse_device_name("256", deviceIndex, channel));
	EXPECT_FALSE(isobus::CandleLightWindowsPlugin::parse_device_name("0:1:2", deviceIndex, channel));
	EXPECT_EQ(9, deviceIndex);
	EXPECT_EQ(9, channel);
}

TEST(CANDLELIGHT_DEVICE_LIST, ListingWorksWithoutAdapters)
{
	// Without hardware this only checks that listing doesn't fail; with adapters attached, every entry must be usable
	for (const isobus::CANDeviceInfo &device : isobus::CandleLightWindowsPlugin::get_available_devices())
	{
		std::uint8_t deviceIndex = 0;
		std::uint8_t channel = 0;
		EXPECT_TRUE(isobus::CandleLightWindowsPlugin::parse_device_name(device.name, deviceIndex, channel)) << device.name;
		EXPECT_FALSE(device.description.empty());
	}
}
#endif
