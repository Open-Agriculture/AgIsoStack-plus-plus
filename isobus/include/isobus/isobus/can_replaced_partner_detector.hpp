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
	/// @brief Requests address claims at a fixed interval while a partner is silent
	/// @details A partner that left the bus without a word only goes offline, and only takes over another
	/// matching device, once requests for address claim are sent. Nothing on the bus has to send those,
	/// so an interface that expects cyclic messages from its partner uses this to send them.
	/// The answers also reveal a device whose address claim was missed, for example while the CAN connection was down.
	/// Nothing is sent while the partner is heard, as each request can take a device that misses it offline.
	class ReplacedPartnerDetector
	{
	public:
		/// @brief Requests address claims if the partner has been silent for long enough. Call this cyclically.
		/// @param[in] partner The partner to check
		/// @param[in] isSilent true if the cyclic message of the partner timed out or was never received
		void update(const std::shared_ptr<PartneredControlFunction> &partner, bool isSilent);

	private:
		static constexpr std::uint32_t REQUEST_INTERVAL_MS = 5000; ///< Time between two requests, and before the first one

		std::uint32_t requestTimestamp_ms = 0; ///< When the last request was sent, or when the partner went silent
		bool isWaiting = false; ///< true while the partner is silent
	};
} // namespace isobus

#endif // CAN_REPLACED_PARTNER_DETECTOR_HPP
