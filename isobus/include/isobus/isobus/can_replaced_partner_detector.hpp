//================================================================================================
/// @file can_replaced_partner_detector.hpp
///
/// @brief Finds out when another device took the place of a partner that went silent
/// @author The Open-Agriculture Developers
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#ifndef CAN_REPLACED_PARTNER_DETECTOR_HPP
#define CAN_REPLACED_PARTNER_DETECTOR_HPP

#include "isobus/isobus/can_partnered_control_function.hpp"

#include <cstdint>
#include <memory>

namespace isobus
{
	/// @brief Requests address claims when a partner went silent while another device that matches its NAME filters is online
	/// @details A partner that left the bus without a word only goes offline, and only takes over another
	/// matching device, once requests for address claim are sent. Nothing on the bus has to send those,
	/// so an interface that expects cyclic messages from its partner uses this to send them.
	/// Nothing is sent while no other device matches, as there is nothing to take over then.
	class ReplacedPartnerDetector
	{
	public:
		/// @brief Checks the partner, and requests address claims if it may have been replaced. Call this cyclically.
		/// @param[in] partner The partner to check
		/// @param[in] isSilent true if the cyclic message of the partner timed out or was never received
		void update(const std::shared_ptr<PartneredControlFunction> &partner, bool isSilent);

	private:
		/// @brief Checks if a device that the partner could take over is online
		/// @param[in] partner The partner to check
		/// @returns true if another online device matches the NAME filters of the partner
		static bool get_is_replacement_online(const std::shared_ptr<PartneredControlFunction> &partner);

		static constexpr std::uint32_t MIN_REQUEST_INTERVAL_MS = 3000; ///< Time before each of the first requests
		static constexpr std::uint32_t MAX_REQUEST_INTERVAL_MS = 60000; ///< The longest time between two requests
		static constexpr std::uint8_t REQUESTS_AT_MIN_INTERVAL = 2; ///< The partner goes offline after it missed this many requests

		std::uint32_t requestTimestamp_ms = 0; ///< When the last request was sent, or when the wait for the first one started
		std::uint32_t requestInterval_ms = MIN_REQUEST_INTERVAL_MS; ///< Time to wait before the next request
		std::uint8_t requestsSent = 0; ///< Number of requests sent at the minimum interval
		bool isWaiting = false; ///< true while the partner is silent and a replacement is online
	};
} // namespace isobus

#endif // CAN_REPLACED_PARTNER_DETECTOR_HPP
