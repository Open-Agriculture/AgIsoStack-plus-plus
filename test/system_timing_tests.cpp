//================================================================================================
/// @file system_timing_tests.cpp
///
/// @brief Unit tests for the SystemTiming class
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include <gtest/gtest.h>

#include "helpers/test_fixture.hpp"
#include "isobus/utility/system_timing.hpp"

using namespace isobus;

class SystemTimingTest : public AgIsoStackTestFixture
{
};

TEST_F(SystemTimingTest, NextPeriodStartsWhenThePreviousMessageWasDueAndNotWhenItWasSent)
{
	time_source.set_time_ms(10000);
	// Due at 10000 and sent on time
	EXPECT_EQ(10000U, SystemTiming::get_next_period_start_ms(9000, 1000));
	// Due at 9001 and sent 999 ms late: the next message is still due at 10001
	EXPECT_EQ(9001U, SystemTiming::get_next_period_start_ms(8001, 1000));
}

TEST_F(SystemTimingTest, NextPeriodStartsNowAfterTwoPeriodsWithoutAMessage)
{
	time_source.set_time_ms(10000);
	EXPECT_EQ(10000U, SystemTiming::get_next_period_start_ms(8000, 1000));
	EXPECT_EQ(10000U, SystemTiming::get_next_period_start_ms(7000, 1000));
	// A period of 0 has no grid, so it always starts now
	EXPECT_EQ(10000U, SystemTiming::get_next_period_start_ms(10000, 0));
}

TEST_F(SystemTimingTest, NextPeriodStartHandlesTimestampRolloverAndLongPeriods)
{
	time_source.set_time_ms(100);
	// Due 150 ms before the timestamp rolled over, the next period starts 50 ms after it
	EXPECT_EQ(50U, SystemTiming::get_next_period_start_ms(0xFFFFFFFFU - 149U, 200));
	// Twice this period does not fit in 32 bits, and it must not wrap around to a short one
	EXPECT_EQ(0x80000000U, SystemTiming::get_next_period_start_ms(0, 0x80000000U));
}
