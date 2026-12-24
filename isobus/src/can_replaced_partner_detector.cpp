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
#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/utility/system_timing.hpp"

#include <algorithm>

namespace isobus
{
	void ReplacedPartnerDetector::update(const std::shared_ptr<PartneredControlFunction> &partner, bool isSilent)
	{
		if ((!isSilent) || (nullptr == partner) || (!get_is_replacement_online(partner)))
		{
			isWaiting = false;
			return;
		}

		if (!isWaiting)
		{
			isWaiting = true;
			requestTimestamp_ms = SystemTiming::get_timestamp_ms();
			requestInterval_ms = MIN_REQUEST_INTERVAL_MS;
			requestsSent = 0;
		}
		else if (SystemTiming::time_expired_ms(requestTimestamp_ms, requestInterval_ms) &&
		         CANNetworkManager::CANNetwork.send_request_for_address_claim(partner->get_can_port()))
		{
			LOG_INFO("[NM]: Partner %s on channel %u is silent while another device matches it. Requesting address claims.",
			         NAMEHexString(partner->get_NAME().get_full_name()).c_str(),
			         partner->get_can_port());
			requestTimestamp_ms = SystemTiming::get_timestamp_ms();
			if (requestsSent < REQUESTS_AT_MIN_INTERVAL)
			{
				requestsSent++;
			}
			if (requestsSent >= REQUESTS_AT_MIN_INTERVAL)
			{
				// The partner may still answer the requests and just not send its cyclic message, so ask less often
				const std::uint32_t doubledInterval_ms = 2 * requestInterval_ms;
				requestInterval_ms = (doubledInterval_ms < MAX_REQUEST_INTERVAL_MS) ? doubledInterval_ms : static_cast<std::uint32_t>(MAX_REQUEST_INTERVAL_MS);
			}
		}
	}

	bool ReplacedPartnerDetector::get_is_replacement_online(const std::shared_ptr<PartneredControlFunction> &partner)
	{
		const auto controlFunctions = CANNetworkManager::CANNetwork.get_control_functions(false);
		return std::any_of(controlFunctions.begin(), controlFunctions.end(), [&partner](const std::shared_ptr<ControlFunction> &controlFunction) {
			return (ControlFunction::Type::External == controlFunction->get_type()) &&
			  (controlFunction->get_can_port() == partner->get_can_port()) &&
			  (controlFunction->get_address_valid()) &&
			  (partner->check_matches_name(controlFunction->get_NAME()));
		});
	}
} // namespace isobus
