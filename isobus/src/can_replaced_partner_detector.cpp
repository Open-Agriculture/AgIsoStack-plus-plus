//================================================================================================
/// @file can_replaced_partner_detector.cpp
///
/// @brief Finds out when another device took the place of a partner that went silent
/// @author The Open-Agriculture Developers
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include "isobus/isobus/can_replaced_partner_detector.hpp"

#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/utility/system_timing.hpp"

namespace isobus
{
	void ReplacedPartnerDetector::update(const std::shared_ptr<PartneredControlFunction> &partner, bool isSilent)
	{
		if ((!isSilent) || (nullptr == partner))
		{
			isWaiting = false;
		}
		else if (!isWaiting)
		{
			isWaiting = true;
			requestTimestamp_ms = SystemTiming::get_timestamp_ms();
		}
		else if (SystemTiming::time_expired_ms(requestTimestamp_ms, REQUEST_INTERVAL_MS) &&
		         CANNetworkManager::CANNetwork.send_request_for_address_claim(partner->get_can_port()))
		{
			requestTimestamp_ms = SystemTiming::get_timestamp_ms();
		}
	}
} // namespace isobus
