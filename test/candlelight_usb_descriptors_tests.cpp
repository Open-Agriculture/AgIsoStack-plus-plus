#include <gtest/gtest.h>
#include "candlelight_usb_descriptors.hpp"

#include <vector>

using isobus::detail::BulkInterface;
using isobus::detail::find_bulk_interface;

namespace
{
	using Bytes = std::vector<std::uint8_t>;

	Bytes join(const std::vector<Bytes> &parts)
	{
		Bytes result;
		for (const Bytes &part : parts)
		{
			result.insert(result.end(), part.begin(), part.end());
		}
		return result;
	}

	const Bytes DEVICE = { 18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x50, 0x1D, 0x6F, 0x60, 0, 0, 1, 2, 3, 1 };
	const Bytes CONFIGURATION = { 9, 2, 50, 0, 2, 1, 0, 0x80, 75 };
	const Bytes DFU_FUNCTIONAL = { 9, 0x21, 0x0B, 0xFF, 0, 0, 8, 0x1A, 0x01 };

	Bytes make_interface(std::uint8_t number, std::uint8_t alternate, std::uint8_t endpoints)
	{
		return { 9, 4, number, alternate, endpoints, 0xFF, 0xFF, 0xFF, 0 };
	}

	Bytes make_endpoint(std::uint8_t address, std::uint8_t attributes)
	{
		return { 7, 5, address, attributes, 64, 0, 0 };
	}
}

TEST(CANDLELIGHT_USB_DESCRIPTORS, FindsTheGsUsbInterface)
{
	const Bytes data = join({ DEVICE, CONFIGURATION, make_interface(0, 0, 2), make_endpoint(0x81, 2), make_endpoint(0x02, 2), make_interface(1, 0, 0), DFU_FUNCTIONAL });
	BulkInterface result{};
	ASSERT_TRUE(find_bulk_interface(data.data(), data.size(), result));
	EXPECT_EQ(0, result.number);
	EXPECT_EQ(0x81, result.endpointIn);
	EXPECT_EQ(0x02, result.endpointOut);
}

TEST(CANDLELIGHT_USB_DESCRIPTORS, SkipsOtherInterfacesAndEndpoints)
{
	const Bytes data = join({ DEVICE,
	                          CONFIGURATION,
	                          make_interface(0, 0, 0),
	                          DFU_FUNCTIONAL,
	                          make_interface(1, 0, 1),
	                          make_endpoint(0x81, 2), // Bulk IN only
	                          make_interface(2, 1, 2), // Not the default alternate setting
	                          make_endpoint(0x82, 2),
	                          make_endpoint(0x02, 2),
	                          make_interface(3, 0, 4),
	                          make_endpoint(0x83, 3), // Interrupt
	                          make_endpoint(0x04, 2),
	                          make_endpoint(0x05, 2),
	                          make_endpoint(0x84, 2) });
	BulkInterface result{};
	ASSERT_TRUE(find_bulk_interface(data.data(), data.size(), result));
	EXPECT_EQ(3, result.number);
	EXPECT_EQ(0x84, result.endpointIn);
	EXPECT_EQ(0x04, result.endpointOut);
}

TEST(CANDLELIGHT_USB_DESCRIPTORS, OnlyUsesTheFirstConfiguration)
{
	const Bytes data = join({ DEVICE, CONFIGURATION, make_interface(0, 0, 0), CONFIGURATION, make_interface(0, 0, 2), make_endpoint(0x81, 2), make_endpoint(0x02, 2) });
	BulkInterface result{};
	EXPECT_FALSE(find_bulk_interface(data.data(), data.size(), result));
}

TEST(CANDLELIGHT_USB_DESCRIPTORS, RejectsTruncatedOrInvalidDescriptors)
{
	const Bytes valid = join({ DEVICE, CONFIGURATION, make_interface(0, 0, 2), make_endpoint(0x81, 2), make_endpoint(0x02, 2) });
	BulkInterface result{};

	EXPECT_FALSE(find_bulk_interface(nullptr, 0, result));
	for (std::size_t size = 0; size < valid.size(); size++)
	{
		const Bytes truncated(valid.begin(), valid.begin() + static_cast<std::ptrdiff_t>(size));
		EXPECT_FALSE(find_bulk_interface(truncated.data(), truncated.size(), result)) << size;
	}

	const Bytes zeroLength = join({ DEVICE, { 0, 0 }, valid });
	EXPECT_FALSE(find_bulk_interface(zeroLength.data(), zeroLength.size(), result));
}
