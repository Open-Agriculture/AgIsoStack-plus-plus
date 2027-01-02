#include <gtest/gtest.h>
#include "candlelight_discovery.hpp"

#include <string>
#include <vector>

using isobus::detail::DeviceMatch;
using isobus::detail::DiscoveredAdapter;
using isobus::detail::GuidParts;
using isobus::detail::UsbDeviceProperties;

namespace
{
	const std::vector<std::string> CAN_INTERFACE_IDS = { "USB\\MS_COMP_WINUSB", "USB\\COMPAT_VID_1d50&Class_ff&SubClass_ff&Prot_ff", "USB\\Class_ff&SubClass_ff&Prot_ff", "USB\\Class_ff" };
	const std::vector<std::string> DFU_INTERFACE_IDS = { "USB\\MS_COMP_WINUSB", "USB\\COMPAT_VID_1d50&Class_fe&SubClass_01&Prot_01", "USB\\Class_fe&SubClass_01&Prot_01", "USB\\Class_fe" };
	const std::vector<std::string> COMPOSITE_DEVICE_IDS = { "USB\\DevClass_00&SubClass_00&Prot_00", "USB\\DevClass_00", "USB\\COMPOSITE" };

	/// Splits a literal with embedded nulls, without the null that the compiler adds
	template<std::size_t N>
	std::vector<std::string> split(const char (&data)[N])
	{
		return isobus::detail::parse_multi_string(data, N - 1);
	}

	std::vector<std::string> paths_of(const std::vector<DiscoveredAdapter> &adapters)
	{
		std::vector<std::string> retVal;
		for (const DiscoveredAdapter &adapter : adapters)
		{
			retVal.push_back(adapter.path);
		}
		return retVal;
	}
}

TEST(CANDLELIGHT_DISCOVERY, ParseGuid)
{
	GuidParts guid{};
	ASSERT_TRUE(isobus::detail::parse_guid("{c15b4308-04d3-11e6-b3ea-6057189e6443}", guid));
	EXPECT_EQ(0xc15b4308u, guid.data1);
	EXPECT_EQ(0x04d3u, guid.data2);
	EXPECT_EQ(0x11e6u, guid.data3);
	const std::uint8_t expected[8] = { 0xb3, 0xea, 0x60, 0x57, 0x18, 0x9e, 0x64, 0x43 };
	for (std::size_t i = 0; i < 8; i++)
	{
		EXPECT_EQ(expected[i], guid.data4[i]) << i;
	}

	ASSERT_TRUE(isobus::detail::parse_guid("{EF33AAE4-A7E0-45F3-87B0-B9D9B40C78F3}", guid));
	EXPECT_EQ(0xEF33AAE4u, guid.data1);
	EXPECT_EQ(0xF3u, guid.data4[7]);
}

TEST(CANDLELIGHT_DISCOVERY, ParseGuidRejectsMalformedText)
{
	GuidParts guid{};
	guid.data1 = 0x12345678;
	for (const char *text : { "",
	                          "{}",
	                          "c15b4308-04d3-11e6-b3ea-6057189e6443", // No braces
	                          "{c15b4308-04d3-11e6-b3ea-6057189e6443", // No closing brace
	                          "{c15b4308-04d3-11e6-b3ea-6057189e644}", // Too short
	                          "{c15b4308-04d3-11e6-b3ea-6057189e64433}", // Too long
	                          "{c15b4308-04d3-11e6-b3ea-6057189e644g}", // Not hexadecimal
	                          "{c15b430804-d3-11e6-b3ea-6057189e6443}", // Misplaced dash
	                          "{c15b4308-04d3-11e6-b3ea-6057189e6443} " })
	{
		EXPECT_FALSE(isobus::detail::parse_guid(text, guid)) << text;
	}
	EXPECT_EQ(0x12345678u, guid.data1);
}

TEST(CANDLELIGHT_DISCOVERY, ParseMultiString)
{
	using Strings = std::vector<std::string>;

	EXPECT_EQ(Strings(), isobus::detail::parse_multi_string(nullptr, 0));
	EXPECT_EQ(Strings(), split("\0"));
	EXPECT_EQ(Strings(), split("\0\0"));
	EXPECT_EQ(Strings({ "one" }), split("one\0\0"));
	EXPECT_EQ(Strings({ "one", "two", "three" }), split("one\0two\0three\0\0"));
	EXPECT_EQ(Strings({ "one" }), split("one\0\0after the end\0"));

	// Without the terminators
	EXPECT_EQ(Strings({ "one", "two" }), split("one\0two\0"));
	EXPECT_EQ(Strings({ "one", "two" }), split("one\0two"));
	EXPECT_EQ(Strings({ "one" }), split("one"));
}

TEST(CANDLELIGHT_DISCOVERY, CandleLightIds)
{
	EXPECT_TRUE(isobus::detail::is_candlelight_id("USB\\VID_1D50&PID_606F"));
	EXPECT_TRUE(isobus::detail::is_candlelight_id("USB\\VID_1D50&PID_606F\\0042003A"));
	EXPECT_TRUE(isobus::detail::is_candlelight_id("USB\\VID_1D50&PID_606F&MI_00\\6&399064C&0&0000"));
	EXPECT_TRUE(isobus::detail::is_candlelight_id("usb\\Vid_1d50&Pid_606f&Rev_0000&Mi_00"));

	EXPECT_FALSE(isobus::detail::is_candlelight_id(""));
	EXPECT_FALSE(isobus::detail::is_candlelight_id("USB\\VID_1D50&PID_606E\\0042003A"));
	EXPECT_FALSE(isobus::detail::is_candlelight_id("USB\\VID_1D51&PID_606F\\0042003A"));
	EXPECT_FALSE(isobus::detail::is_candlelight_id("USB\\VID_1D50&PID_606F0\\0042003A"));
	EXPECT_FALSE(isobus::detail::is_candlelight_id("HID\\VID_1D50&PID_606F\\0042003A"));

	EXPECT_TRUE(isobus::detail::is_composite_interface_id("USB\\VID_1D50&PID_606F&MI_01\\6&399064C&0&0001"));
	EXPECT_TRUE(isobus::detail::is_composite_interface_id("usb\\vid_1d50&pid_606f&mi_01\\6&399064c&0&0001"));
	EXPECT_FALSE(isobus::detail::is_composite_interface_id("USB\\VID_1D50&PID_606F\\0042003A"));
}

TEST(CANDLELIGHT_DISCOVERY, UsbInterfaceClass)
{
	EXPECT_EQ("FF", isobus::detail::get_usb_interface_class(CAN_INTERFACE_IDS));
	EXPECT_EQ("FE", isobus::detail::get_usb_interface_class(DFU_INTERFACE_IDS));
	EXPECT_EQ("", isobus::detail::get_usb_interface_class(COMPOSITE_DEVICE_IDS));
	EXPECT_EQ("", isobus::detail::get_usb_interface_class({ "USB\\Class_", "USB\\Class_f" }));
	EXPECT_EQ("", isobus::detail::get_usb_interface_class({}));
}

TEST(CANDLELIGHT_DISCOVERY, MatchCompositeDevices)
{
	const std::string parent = "USB\\VID_1D50&PID_606F\\0042003A";
	const std::string canInterface = "USB\\VID_1D50&PID_606F&MI_00\\6&399064C&0&0000";
	const std::string dfuInterface = "USB\\VID_1D50&PID_606F&MI_01\\6&399064C&0&0001";

	EXPECT_EQ(DeviceMatch::Ignored, isobus::detail::match_device({ parent, "usbccgp", COMPOSITE_DEVICE_IDS }));
	EXPECT_EQ(DeviceMatch::Candidate, isobus::detail::match_device({ canInterface, "WinUSB", CAN_INTERFACE_IDS }));
	EXPECT_EQ(DeviceMatch::Candidate, isobus::detail::match_device({ canInterface, "WINUSB", CAN_INTERFACE_IDS }));
	EXPECT_EQ(DeviceMatch::NotWinUSB, isobus::detail::match_device({ canInterface, "", CAN_INTERFACE_IDS }));
	EXPECT_EQ(DeviceMatch::NotWinUSB, isobus::detail::match_device({ canInterface, "libusbK", CAN_INTERFACE_IDS }));

	// The DFU interface is never an adapter, whatever its driver and number are
	EXPECT_EQ(DeviceMatch::Ignored, isobus::detail::match_device({ dfuInterface, "WinUSB", DFU_INTERFACE_IDS }));
	EXPECT_EQ(DeviceMatch::Ignored, isobus::detail::match_device({ dfuInterface, "", DFU_INTERFACE_IDS }));
	EXPECT_EQ(DeviceMatch::Ignored, isobus::detail::match_device({ canInterface, "WinUSB", DFU_INTERFACE_IDS }));
	EXPECT_EQ(DeviceMatch::Candidate, isobus::detail::match_device({ dfuInterface, "WinUSB", CAN_INTERFACE_IDS }));

	// An interface must tell its class
	EXPECT_EQ(DeviceMatch::Ignored, isobus::detail::match_device({ canInterface, "WinUSB", {} }));

	// WinUSB for the whole composite device
	EXPECT_EQ(DeviceMatch::Candidate, isobus::detail::match_device({ parent, "WinUSB", COMPOSITE_DEVICE_IDS }));
}

TEST(CANDLELIGHT_DISCOVERY, MatchNonCompositeDevices)
{
	const std::string device = "USB\\VID_1D50&PID_606F\\0042003A";

	EXPECT_EQ(DeviceMatch::Candidate, isobus::detail::match_device({ device, "WinUSB", CAN_INTERFACE_IDS }));
	EXPECT_EQ(DeviceMatch::NotWinUSB, isobus::detail::match_device({ device, "", CAN_INTERFACE_IDS }));
	EXPECT_EQ(DeviceMatch::Ignored, isobus::detail::match_device({ device, "WinUSB", DFU_INTERFACE_IDS }));
	EXPECT_EQ(DeviceMatch::Ignored, isobus::detail::match_device({ "USB\\VID_0483&PID_DF11\\0042003A", "WinUSB", CAN_INTERFACE_IDS }));
}

TEST(CANDLELIGHT_DISCOVERY, MergeKeepsTheStandardOrderAndSortsTheFallback)
{
	const std::vector<DiscoveredAdapter> standard = { { "USB\\Z", "z", "", false }, { "USB\\M", "", "unreadable", false }, { "USB\\A", "a", "", false } };
	const std::vector<DiscoveredAdapter> fallback = { { "USB\\d", "d", "", true }, { "USB\\C", "c", "", true }, { "USB\\B", "b", "", true } };
	const std::vector<std::string> expected = { "z", "", "a", "b", "c", "d" };

	EXPECT_EQ(expected, paths_of(isobus::detail::merge_adapters(standard, fallback)));
	// The order in which Windows lists the fallback adapters doesn't matter
	EXPECT_EQ(expected, paths_of(isobus::detail::merge_adapters(standard, { fallback[2], fallback[0], fallback[1] })));
}

TEST(CANDLELIGHT_DISCOVERY, MergeListsEachDeviceOnce)
{
	const std::vector<DiscoveredAdapter> standard = { { "USB\\VID_1D50&PID_606F&MI_00\\6&ABC", "standard", "", false } };
	const std::vector<DiscoveredAdapter> fallback = { { "usb\\vid_1d50&pid_606f&mi_00\\6&abc", "same device", "", true },
		                                                { "USB\\VID_1D50&PID_606F&MI_00\\6&DEF", "other", "", true },
		                                                { "USB\\VID_1D50&PID_606F&MI_00\\6&def", "other again", "", true } };
	const std::vector<DiscoveredAdapter> merged = isobus::detail::merge_adapters(standard, fallback);

	EXPECT_EQ(std::vector<std::string>({ "standard", "other" }), paths_of(merged));
	EXPECT_FALSE(merged[0].isFallback);
	EXPECT_TRUE(merged[1].isFallback);

	// An adapter whose path could not be read keeps its index, and isn't listed again under another one
	const std::vector<DiscoveredAdapter> unreadable = isobus::detail::merge_adapters({ { "USB\\A", "", "unreadable", false } }, { { "usb\\a", "path", "", true } });
	ASSERT_EQ(1u, unreadable.size());
	EXPECT_EQ("unreadable", unreadable[0].error);

	// Without an ID there is no telling if two adapters are the same, so both keep their index
	EXPECT_EQ(2u, isobus::detail::merge_adapters({ { "", "one", "", false }, { "", "two", "", false } }, {}).size());
}
