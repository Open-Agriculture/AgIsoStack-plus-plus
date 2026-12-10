//================================================================================================
/// @file can_network_configuration.hpp
///
/// @brief This is a class for changing stack settings.
/// @author Adrian Del Grosso
///
/// @copyright 2022 The Open-Agriculture Developers
//================================================================================================

#ifndef CAN_NETWORK_CONFIGURATION_HPP
#define CAN_NETWORK_CONFIGURATION_HPP

#include <atomic>
#include <cstdint>

namespace isobus
{
	//================================================================================================
	/// @class CANNetworkConfiguration
	///
	/// @brief A class that defines stack-wide configuration data. You can set the values in there
	/// to suit your specific memory constraints.
	//================================================================================================
	class CANNetworkConfiguration
	{
	public:
		static constexpr std::uint32_t MAX_EXTENDED_TRANSPORT_PROTOCOL_MESSAGE_SIZE = 117440505; ///< The most ETP can carry (ISO 11783-3:2026, 5.10.5.2)

		/// @brief The constructor for the configuration object
		CANNetworkConfiguration() = default;

		/// @brief The destructor for the configuration object
		~CANNetworkConfiguration() = default;

		/// @brief Configures the max number of concurrent TP sessions to provide a RAM limit for TP sessions
		/// @param[in] value The max allowable number of TP sessions
		void set_max_number_transport_protocol_sessions(std::uint32_t value);

		/// @brief Returns the max number of concurrent TP sessions
		/// @returns The max number of concurrent TP sessions
		std::uint32_t get_max_number_transport_protocol_sessions() const;

		/// @brief Sets the minimum time to wait between sending BAM frames
		/// (default is 50 ms for maximum J1939 compatibility)
		/// @details The acceptable range as defined by ISO-11783 is 10 to 200 ms.
		/// This is a minimum time, so if you set it to some value, like 10 ms, the
		/// stack will attempt to transmit it as close to that time as it can, but it is
		/// not possible to 100% ensure it.
		/// @param[in] value The minimum time to wait between sending BAM frames
		void set_minimum_time_between_transport_protocol_bam_frames(std::uint32_t value);

		/// @brief Returns the minimum time to wait between sending BAM frames
		/// @returns The minimum time to wait between sending BAM frames
		std::uint32_t get_minimum_time_between_transport_protocol_bam_frames() const;

		/// @brief Sets the max number of data frames the stack will send after each
		/// DPO when it sends an ETP message. The default is 255, so the stack sends as many
		/// frames as the receiver's CTS allows. Some VTs reject an object pool sent with
		/// fewer frames per DPO than their CTS allowed.
		/// @param[in] numberFrames The max number of data frames to send per DPO
		void set_number_of_packets_per_dpo_message(std::uint8_t numberFrames);

		/// @brief Returns the max number of data frames the stack will send after each
		/// DPO when it sends an ETP message. The default is 255.
		/// @returns The max number of data frames the stack will send per DPO
		std::uint8_t get_number_of_packets_per_dpo_message() const;

		/// @brief Sets the number of packets per CTS message for ETP sessions the stack
		/// receives. The default is 16. Note that the sending control function may choose
		/// to use a lower number of packets.
		/// @param[in] numberPackets The number of packets per CTS packet for received ETP sessions
		void set_number_of_packets_per_etp_cts_message(std::uint8_t numberPackets);

		/// @brief Get the number of packets per CTS packet for ETP sessions the stack receives.
		/// @returns The number of packets per CTS packet for received ETP sessions
		std::uint8_t get_number_of_packets_per_etp_cts_message() const;

		/// @brief Sets the max number of data frames the stack will send from each
		/// transport layer protocol, per update. The default is 255,
		/// but decreasing it may reduce bus load at the expense of transfer time.
		/// @param[in] numberFrames The max number of frames to use
		void set_max_number_of_network_manager_protocol_frames_per_update(std::uint8_t numberFrames);

		/// @brief Returns the max number of data frames the stack will send from each
		/// transport layer protocol, per update. The default is 255,
		/// but decreasing it may reduce bus load at the expense of transfer time.
		/// @returns The max number of frames to use in transport protocols in each network manager update
		std::uint8_t get_max_number_of_network_manager_protocol_frames_per_update() const;

		/// @brief Set the number of packets per CTS message for TP sessions. The default
		/// is 16. Note that the receiving control function may not support this limitation, or choose
		/// to ignore it and use a different number of packets per CTS packet.
		/// @param[in] numberPackets The number of packets per CTS packet for TP sessions.
		void set_number_of_packets_per_cts_message(std::uint8_t numberPackets);

		/// @brief Get the number of packets per CTS packet for TP sessions.
		/// @returns The number of packets per CTS packet for TP sessions.
		std::uint8_t get_number_of_packets_per_cts_message() const;

		/// @brief Sets the largest message the network manager accepts over the extended transport protocol (ETP)
		/// @details The receiver allocates the whole message when the Request To Send arrives, before any data,
		/// so a larger RTS is aborted. The default is the most ETP can carry, 117 440 505 bytes. On a target with
		/// little memory, set the largest message the application expects, for example the object pool size of a VT server.
		/// The limit is per message: with several ETP sessions at once (see set_max_number_transport_protocol_sessions()),
		/// the receiver can allocate up to that many times this size.
		/// @param[in] bytes The largest message size in bytes, at most 117 440 505
		void set_max_extended_transport_protocol_receive_size(std::uint32_t bytes);

		/// @brief Returns the largest message the network manager accepts over the extended transport protocol (ETP)
		/// @returns The largest message size in bytes
		std::uint32_t get_max_extended_transport_protocol_receive_size() const;

		/// @brief Sets the max number of received messages the network manager processes per update.
		/// The default is 0, which means no limit.
		/// @details Messages over the limit stay queued for the next update. A limit keeps a long burst of
		/// received frames, like an ETP transfer, from delaying the rest of the update, such as transport
		/// protocol timing and transmitting, on a slow target.
		/// It may be changed while the stack runs, the next update uses the new value.
		/// @param[in] numberMessages The max number of received messages to process per update, or 0 for no limit
		void set_max_number_of_received_messages_per_update(std::uint32_t numberMessages);

		/// @brief Returns the max number of received messages the network manager processes per update
		/// @returns The max number of received messages to process per update, 0 means no limit
		std::uint32_t get_max_number_of_received_messages_per_update() const;

	private:
		static constexpr std::uint8_t DEFAULT_BAM_PACKET_DELAY_TIME_MS = 50; ///< The default time between BAM frames, as defined by J1939

		std::uint32_t maxNumberTransportProtocolSessions = 4; ///< The max number of TP sessions allowed
		std::uint32_t minimumTimeBetweenTransportProtocolBAMFrames = DEFAULT_BAM_PACKET_DELAY_TIME_MS; ///< The configurable time between BAM frames
		std::uint8_t networkManagerMaxFramesToSendPerUpdate = 0xFF; ///< Used to control the max number of transport layer frames added to the driver queue per network manager update
		std::uint8_t numberOfPacketsPerDPOMessage = 0xFF; ///< The max number of packets per DPO message for ETP sessions we send
		std::uint8_t numberOfPacketsPerCTSMessage = 16; ///< The number of packets per CTS message for TP sessions
		std::uint32_t maxExtendedTransportProtocolReceiveSize = MAX_EXTENDED_TRANSPORT_PROTOCOL_MESSAGE_SIZE; ///< The largest message accepted over ETP
		std::uint8_t numberOfPacketsPerETPCTSMessage = 16; ///< The number of packets per CTS message for ETP sessions we receive
		std::atomic<std::uint32_t> maxReceivedMessagesPerUpdate = { 0 }; ///< The max number of received messages processed per network manager update, 0 for no limit
	};
} // namespace isobus

#endif // CAN_NETWORK_CONFIGURATION_HPP
