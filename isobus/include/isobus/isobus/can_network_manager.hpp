//================================================================================================
/// @file can_network_manager.hpp
///
/// @brief The main class that manages the ISOBUS stack including: callbacks, Name to Address
/// management, making control functions, and driving the various protocols.
/// @author Adrian Del Grosso
/// @author Daan Steenbergen
///
/// @copyright 2022 The Open-Agriculture Developers
//================================================================================================

#ifndef CAN_NETWORK_MANAGER_HPP
#define CAN_NETWORK_MANAGER_HPP

#include "isobus/isobus/can_badge.hpp"
#include "isobus/isobus/can_callbacks.hpp"
#include "isobus/isobus/can_constants.hpp"
#include "isobus/isobus/can_control_function.hpp"
#include "isobus/isobus/can_extended_transport_protocol.hpp"
#include "isobus/isobus/can_identifier.hpp"
#include "isobus/isobus/can_internal_control_function.hpp"
#include "isobus/isobus/can_message.hpp"
#include "isobus/isobus/can_message_frame.hpp"
#include "isobus/isobus/can_network_configuration.hpp"
#include "isobus/isobus/can_partnered_control_function.hpp"
#include "isobus/isobus/can_transport_protocol.hpp"
#include "isobus/isobus/can_transport_protocol_sniffer.hpp"
#include "isobus/isobus/isobus_heartbeat.hpp"
#include "isobus/isobus/nmea2000_fast_packet_protocol.hpp"
#include "isobus/utility/event_dispatcher.hpp"
#include "isobus/utility/thread_synchronization.hpp"

#include <array>
#include <deque>
#include <list>
#include <memory>
#include <queue>
#include <tuple>

/// @brief This namespace encompasses all of the ISO11783 stack's functionality to reduce global namespace pollution
namespace isobus
{

	//================================================================================================
	/// @class CANNetworkManager
	///
	/// @brief The main CAN network manager object, handles protocol management and updating other
	/// stack components. Provides an interface for sending CAN messages.
	//================================================================================================
	class CANNetworkManager
	{
	public:
		static CANNetworkManager CANNetwork; ///< Static singleton of the one network manager. Use this to access stack functionality.

		/// @brief Initializer function for the network manager
		void initialize();

		/// @brief The factory function to construct an internal control function, also automatically initializes it to be functional
		/// @param[in] desiredName The NAME for this control function to claim as
		/// @param[in] CANPort The CAN channel index for this control function to use
		/// @param[in] preferredAddress Optionally, the preferred address for this control function to claim as, if not provided or NULL address,
		/// it will fallback onto a random preferred address somewhere in the arbitrary address range, which means your NAME must have the arbitrary address bit set.
		/// @returns A shared pointer to an InternalControlFunction object created with the parameters passed in
		std::shared_ptr<InternalControlFunction> create_internal_control_function(NAME desiredName, std::uint8_t CANPort, std::uint8_t preferredAddress = NULL_CAN_ADDRESS);

		/// @brief The factory function to construct a partnered control function, also automatically initializes it to be functional
		/// @param[in] CANPort The CAN channel associated with this control function definition
		/// @param[in] NAMEFilters A list of filters that describe the identity of the CF based on NAME components
		/// @returns A shared pointer to a PartneredControlFunction object created with the parameters passed in
		std::shared_ptr<PartneredControlFunction> create_partnered_control_function(std::uint8_t CANPort, const std::vector<NAMEFilter> &NAMEFilters);

		/// @brief Removes an internal control function from the network manager, making it inactive
		/// @param[in] controlFunction The control function to deactivate
		/// @details It may be called from one of the control function's own PGN request callbacks. Call it on the thread
		/// that calls update(), or once that thread is stopped, as a PGN request being handled there uses what it destroys.
		void deactivate_control_function(std::shared_ptr<InternalControlFunction> controlFunction);

		/// @brief Removes a partnered control function from the network manager, making it inactive
		/// @param[in] controlFunction The control function to deactivate
		void deactivate_control_function(std::shared_ptr<PartneredControlFunction> controlFunction);

		/// @brief Getter for a control function based on certain port and address, normally only used internaly.
		/// You should try to refrain from using addresses directly, instead try keeping a reference to the control function.
		/// @param[in] channelIndex CAN Channel index of the control function
		/// @param[in] address Address of the control function
		/// @returns A control function that matches the parameters, or nullptr if no match was found
		std::shared_ptr<ControlFunction> get_control_function(std::uint8_t channelIndex, std::uint8_t address) const;

		/// @brief This is how you register a callback for any PGN destined for the global address (0xFF)
		/// @param[in] parameterGroupNumber The PGN you want to register for
		/// @param[in] callback The callback that will be called when parameterGroupNumber is received from the global address (0xFF)
		/// @param[in] parent A generic context variable that helps identify what object the callback is destined for. Can be nullptr if you don't want to use it.
		void add_global_parameter_group_number_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parent);

		/// @brief This is how you remove a callback for any PGN destined for the global address (0xFF)
		/// @param[in] parameterGroupNumber The PGN of the callback to remove
		/// @param[in] callback The callback that will be removed
		/// @param[in] parent A generic context variable that helps identify what object the callback was destined for
		/// @details This stops future calls only. A call on another thread can still start or finish after this returns,
		/// so only destroy what the callback uses once it is removed on the thread that calls update(), or once that thread is stopped.
		/// A callback may remove itself.
		void remove_global_parameter_group_number_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parent);

		/// @brief Registers a callback for ANY control function sending the associated PGN
		/// @param[in] parameterGroupNumber The PGN you want to register for
		/// @param[in] callback The callback that will be called when parameterGroupNumber is received from any control function
		/// @param[in] parent A generic context variable that helps identify what object the callback is destined for. Can be nullptr if you don't want to use it.
		void add_any_control_function_parameter_group_number_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parent);

		/// @brief This is how you remove a callback added with add_any_control_function_parameter_group_number_callback
		/// @param[in] parameterGroupNumber The PGN of the callback to remove
		/// @param[in] callback The callback that will be removed
		/// @param[in] parent A generic context variable that helps identify what object the callback was destined for
		/// @details This stops future calls only. A call on another thread can still start or finish after this returns,
		/// so only destroy what the callback uses once it is removed on the thread that calls update(), or once that thread is stopped.
		/// A callback may remove itself.
		void remove_any_control_function_parameter_group_number_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parent);

		/// @brief Returns the network manager's event dispatcher for notifying consumers whenever a
		/// message is transmitted by our application
		/// @returns An event dispatcher which can be used to get notified about transmitted messages
		EventDispatcher<CANMessage> &get_transmitted_message_event_dispatcher();

		/// @brief Registers a callback for sniffing the associated PGN, regardless of who the message was addressed to
		/// @details Unlike add_any_control_function_parameter_group_number_callback, this callback is not filtered
		/// by destination, so it also reports traffic exchanged between two external control functions.
		/// @note A transport protocol message between two other control functions is reported on its last data
		/// packet, before the receiver acknowledges it, so the receiver may still abort it.
		/// @note Such a message is only reassembled when we have seen the address claims of both control functions.
		/// Each channel follows up to get_max_number_transport_protocol_sessions() of them at once, on top of our own
		/// sessions, and each one buffers up to 1785 bytes.
		/// @param[in] parameterGroupNumber The PGN you want to register for
		/// @param[in] callback The callback that will be called when parameterGroupNumber is observed on the bus
		/// @param[in] parent A generic context variable that helps identify what object the callback is destined for. Can be nullptr if you don't want to use it.
		void add_sniffed_message_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parent);

		/// @brief This is how you remove a callback added with add_sniffed_message_callback
		/// @param[in] parameterGroupNumber The PGN of the callback to remove
		/// @param[in] callback The callback that will be removed
		/// @param[in] parent A generic context variable that helps identify what object the callback was destined for
		void remove_sniffed_message_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parent);

		/// @brief Returns if any sniffing callback has been registered for the specified PGN
		/// @param[in] parameterGroupNumber The PGN to check for
		/// @returns true if at least one sniffing callback wants the specified PGN
		bool is_sniffed_parameter_group_number_of_interest(std::uint32_t parameterGroupNumber);

		/// @brief Returns an internal control function if the passed-in control function is an internal type
		/// @param[in] controlFunction The control function to get the internal control function from
		/// @returns An internal control function casted from the passed in control function
		std::shared_ptr<InternalControlFunction> get_internal_control_function(std::shared_ptr<ControlFunction> controlFunction) const;

		/// @brief Returns an estimated busload between 0.0f and 100.0f
		/// @details This calculates busload over a 1 second window.
		/// @note This function averages between best and worst case bit-stuffing.
		/// This may be more or less aggressive than the actual amount of bit stuffing. Knowing
		/// the actual amount of bit stuffing is impossible, so this should only be used as an estimate.
		/// @param[in] canChannel The channel to estimate the bus load for
		/// @returns Estimated busload over the last 1 second
		float get_estimated_busload(std::uint8_t canChannel);

		/// @brief This is the main way to send a CAN message of any length.
		/// @details This function will automatically choose an appropriate transport protocol if needed.
		/// If you don't specify a destination (or use nullptr) you message will be sent as a broadcast
		/// if it is valid to do so.
		/// You can also get a callback on success or failure of the transmit.
		/// While the source is in the silence after claiming its address (see
		/// InternalControlFunction::is_in_post_claim_quiet_period()), the message is copied and sent after the silence.
		/// A single frame is also held back while an older one of the same PGN, source and destination still waits, so they keep their order.
		/// @param[in] parameterGroupNumber The PGN to use when sending the message
		/// @param[in] dataBuffer A pointer to the data buffer to send from
		/// @param[in] dataLength The size of the message to send
		/// @param[in] sourceControlFunction The control function that is sending the message
		/// @param[in] destinationControlFunction The control function that the message is destined for or nullptr if broadcast
		/// @param[in] priority The CAN priority of the message being sent
		/// @param[in] txCompleteCallback A callback to be called when the message is sent or fails to send
		/// @param[in] parentPointer A generic context variable that helps identify what object the callback is destined for
		/// @param[in] frameChunkCallback A callback which can be supplied to have the tack call you back to get chunks of the message as they are sent
		/// @returns `true` if the message was sent or held back to be sent later, otherwise `false`
		bool send_can_message(std::uint32_t parameterGroupNumber,
		                      const std::uint8_t *dataBuffer,
		                      std::uint32_t dataLength,
		                      std::shared_ptr<InternalControlFunction> sourceControlFunction,
		                      std::shared_ptr<ControlFunction> destinationControlFunction = nullptr,
		                      CANIdentifier::CANPriority priority = CANIdentifier::CANPriority::PriorityDefault6,
		                      TransmitCompleteCallback txCompleteCallback = nullptr,
		                      void *parentPointer = nullptr,
		                      DataChunkCallback frameChunkCallback = nullptr);

		/// @brief The main update function for the network manager. Updates all protocols.
		void update();

		/// @brief Used to tell the network manager when frames are received on the bus.
		/// @param[in] rxFrame Frame to process
		void process_receive_can_message_frame(const CANMessageFrame &rxFrame);

		/// @brief Used to tell the network manager when frames are emitted on the bus.
		/// @param[in] txFrame The frame that was just emitted onto the bus
		void process_transmitted_can_message_frame(const CANMessageFrame &txFrame);

		/// @brief Use this to get a callback when a control function goes online or offline.
		/// This could be useful if you want event driven notifications for when your partners are disconnected from the bus.
		/// @param[in] callback The callback you want to be called when the any control function changes state
		void add_control_function_status_change_callback(ControlFunctionStateCallback callback);

		/// @brief Used to remove callbacks added with add_control_function_status_change_callback
		/// @param[in] callback The callback you want to remove
		/// @details This stops future calls only. A call on another thread can still start or finish after this returns,
		/// so only destroy what the callback uses once it is removed on the thread that calls update(), or once that thread is stopped.
		/// The same goes for the thread that calls process_receive_can_message_frame(), which also makes these calls.
		/// CANHardwareInterface calls both on one thread. A callback may remove itself.
		void remove_control_function_status_change_callback(ControlFunctionStateCallback callback);

		/// @brief Gets all the internal control functions that are currently registered in the network manager
		/// @returns A list of all the internal control functions
		std::list<std::shared_ptr<InternalControlFunction>> get_internal_control_functions() const;

		/// @brief Gets all the partnered control functions that are currently registered in the network manager
		/// @returns A list of all the partnered control functions
		std::list<std::shared_ptr<PartneredControlFunction>> get_partnered_control_functions() const;

		/// @brief Gets all the control functions that are known to the network manager
		/// @param[in] includingOffline If true, all control functions are returned, otherwise only online control functions are returned
		/// @returns A list of all the control functions
		std::list<std::shared_ptr<ControlFunction>> get_control_functions(bool includingOffline) const;

		/// @brief Gets all the active transport protocol sessions that are currently active
		/// @note The list returns pointers to the transport protocol sessions, but they can disappear at any time
		/// @param[in] canPortIndex The CAN channel index to get the transport protocol sessions for
		/// @returns A list of all the active transport protocol sessions
		std::list<std::shared_ptr<TransportProtocolSessionBase>> get_active_transport_protocol_sessions(std::uint8_t canPortIndex) const;

		/// @brief Returns the class instance of the NMEA2k fast packet protocol.
		/// Use this to register for FP multipacket messages
		/// @param[in] canPortIndex The CAN channel index to get the fast packet protocol for
		/// @returns The class instance of the NMEA2k fast packet protocol.
		std::unique_ptr<FastPacketProtocol> &get_fast_packet_protocol(std::uint8_t canPortIndex);

		/// @brief Returns an interface which can be used to manage ISO11783-7 heartbeat messages.
		/// @param[in] canPortIndex The index of the CAN channel associated to the interface you're requesting
		/// @returns ISO11783-7 heartbeat interface
		HeartbeatInterface &get_heartbeat_interface(std::uint8_t canPortIndex);

		/// @brief Returns the configuration of this network manager
		/// @returns The configuration class for this network manager
		CANNetworkConfiguration &get_configuration();

		/// @brief Returns the network manager's event dispatcher for notifying consumers whenever an
		/// address violation occurs involving an internal control function.
		/// @returns An event dispatcher which can be used to get notified about address violations
		EventDispatcher<std::shared_ptr<InternalControlFunction>> &get_address_violation_event_dispatcher();

		/// @brief Transmits a request for the address claim PGN on the specified channel.
		/// @attention This is not to be used for normal address claiming. The Internal Control Functions handle this automatically.
		/// This function is only for special cases where you need to request an address claim to forcefully reconstruct the address table.
		/// Use this function with caution and sparingly.
		/// @param[in] canPortIndex The CAN channel index to send the request on
		/// @returns `true` if the request was sent, otherwise `false`
		bool send_request_for_address_claim(std::uint8_t canPortIndex) const;

	protected:
		// Using protected region to allow protocols use of special functions from the network manager
		friend class InternalControlFunction; ///< Allows the network manager to work closely with the address claiming process
		friend class ExtendedTransportProtocolManager; ///< Allows the network manager to access the ETP manager
		friend class TransportProtocolManager; ///< Allows the network manager to work closely with the transport protocol manager object
		friend class DiagnosticProtocol; ///< Allows the diagnostic protocol to access the protected functions on the network manager
		friend class ParameterGroupNumberRequestProtocol; ///< Allows the PGN request protocol to access the network manager protected functions
		friend class FastPacketProtocol; ///< Allows the FP protocol to access the network manager protected functions

		/// @brief Adds a PGN callback for a protocol class
		/// @param[in] parameterGroupNumber The PGN to register for
		/// @param[in] callback The callback to call when the PGN is received
		/// @param[in] parentPointer A generic context variable that helps identify what object the callback was destined for
		/// @returns `true` if the callback was added, otherwise `false`
		bool add_protocol_parameter_group_number_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parentPointer);

		/// @brief Removes a PGN callback for a protocol class
		/// @param[in] parameterGroupNumber The PGN to register for
		/// @param[in] callback The callback to call when the PGN is received
		/// @param[in] parentPointer A generic context variable that helps identify what object the callback was destined for
		/// @returns `true` if the callback was removed, otherwise `false`
		bool remove_protocol_parameter_group_number_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parentPointer);

		/// @brief Sends a CAN message using raw addresses. Used only by the stack.
		/// @param[in] portIndex The CAN channel index to send the message from
		/// @param[in] sourceAddress The source address to send the CAN message from
		/// @param[in] destAddress The destination address to send the message to
		/// @param[in] parameterGroupNumber The PGN to use when sending the message
		/// @param[in] priority The CAN priority of the message being sent
		/// @param[in] data A pointer to the data buffer to send from
		/// @param[in] size The size of the message to send
		/// @returns `true` if the message was sent, otherwise `false`
		bool send_can_message_raw(std::uint32_t portIndex,
		                          std::uint8_t sourceAddress,
		                          std::uint8_t destAddress,
		                          std::uint32_t parameterGroupNumber,
		                          std::uint8_t priority,
		                          const void *data,
		                          std::uint32_t size,
		                          CANLibBadge<InternalControlFunction>) const;

		/// @brief Processes completed protocol messages. Causes PGN callbacks to trigger.
		/// @param[in] message The completed protocol message
		void protocol_message_callback(const CANMessage &message);

	private:
		/// @brief Constructor for the network manager. Sets default values for members
		CANNetworkManager();

		/// @brief Unregisters every internal control function's PGN request protocol while the callback list still exists, since a protocol can outlive this object
		~CANNetworkManager();

		/// @brief Factory function to create an external control function, also automatically assigns it to the lookup table.
		/// @param[in] desiredName The NAME of the control function
		/// @param[in] address The address of the control function
		/// @param[in] CANPort The CAN channel index of the control function
		/// @returns A shared pointer to the control function created
		std::shared_ptr<ControlFunction> create_external_control_function(NAME desiredName, std::uint8_t address, std::uint8_t CANPort);

		/// @brief Removes a control function from the network manager, making it inactive
		/// @param[in] controlFunction The control function to remove
		void deactivate_control_function(std::shared_ptr<ControlFunction> controlFunction);

		/// @brief Updates the internal address table based on a received CAN message
		/// @param[in] message A message being received by the stack
		void update_address_table(const CANMessage &message);

		/// @brief Updates the internal address table based on updates to internal cfs addresses
		void update_internal_cfs();

		/// @brief Processes a message for each internal control function for address claiming
		/// @param[in] message The message to process
		void process_rx_message_for_address_claiming(const CANMessage &message) const;

		/// @brief Processes a CAN message's contribution to the current busload
		/// @param[in] channelIndex The CAN channel index associated to the message being processed
		/// @param[in] numberOfBitsProcessed The number of bits to add to the busload calculation
		void update_busload(std::uint8_t channelIndex, std::uint32_t numberOfBitsProcessed);

		/// @brief Updates the stored bit accumulators for calculating the bus load over a multiple sample windows
		void update_busload_history();

		/// @brief Creates new control function classes based on the frames coming in from the bus
		/// @param[in] rxFrame Raw frames coming in from the bus
		void update_control_functions(const CANMessageFrame &rxFrame);

		/// @brief Takes a known control function offline when it sends a Cannot Claim (an address claim from the null address)
		/// @details ISO 11783-5:2019 4.5.3: a CF that has communicated with another CF shall detect that the other CF
		/// was disabled by monitoring its cannot-claim-source-address message.
		/// @param[in] rxFrame The address claim frame from the null address
		void process_cannot_claim(const CANMessageFrame &rxFrame);

		/// @brief Checks if new partners have been created and matches them to existing control functions
		void update_new_partners();

		/// @brief Builds a CAN frame from a frame's discrete components
		/// @param[in] portIndex The CAN channel index of the CAN message being processed
		/// @param[in] sourceAddress The source address to send the CAN message from
		/// @param[in] destAddress The destination address to send the message to
		/// @param[in] parameterGroupNumber The PGN to use when sending the message
		/// @param[in] priority The CAN priority of the message being sent
		/// @param[in] data A pointer to the data buffer to send from
		/// @param[in] size The size of the message to send
		/// @returns The constructed frame based on the inputs
		CANMessageFrame construct_frame(std::uint32_t portIndex,
		                                std::uint8_t sourceAddress,
		                                std::uint8_t destAddress,
		                                std::uint32_t parameterGroupNumber,
		                                std::uint8_t priority,
		                                const void *data,
		                                std::uint32_t size) const;

		/// @brief Processes a can message for callbacks added with add_any_control_function_parameter_group_number_callback
		/// @param[in] currentMessage The message to process
		void process_any_control_function_pgn_callbacks(const CANMessage &currentMessage);

		/// @brief Processes a can message for callbacks added with add_sniffed_message_callback
		/// @param[in] currentMessage The message to process
		void process_sniffed_message_callbacks(const CANMessage &currentMessage);

		/// @brief Validates that a CAN message has not caused an address violation.
		/// If a violation is found, the network manager will notify the affected address claim state machine
		/// to re-claim as is required by ISO 11783-5, and will attempt to activate a DTC that is defined in ISO 11783-5.
		/// @note Address violation occurs when two CFs are using the same source address.
		/// @param[in] currentMessage The message to process
		void process_can_message_for_address_violations(const CANMessage &currentMessage);

		/// @brief Checks the control function state callback list to see if we need to call
		/// a control function state callback.
		/// @param[in] controlFunction The controlFunction whose state has changed
		/// @param[in] state The new state of the control function
		void process_control_function_state_change_callback(std::shared_ptr<ControlFunction> controlFunction, ControlFunctionState state);

		/// @brief Processes a can message for callbacks added with add_protocol_parameter_group_number_callback
		/// @param[in] currentMessage The message to process
		void process_protocol_pgn_callbacks(const CANMessage &currentMessage);

		/// @brief Matches a CAN message to any matching PGN callback, and calls that callback
		/// @param[in] message A pointer to a CAN message to be processed
		void process_can_message_for_global_and_partner_callbacks(const CANMessage &message) const;

		/// @brief Processes the internal received message queue
		void process_rx_messages();

		/// @brief Processes the internal transmitted message queue
		void process_tx_messages();

		/// @brief Sends a CAN message at once, choosing a transport protocol if needed, without holding it back
		/// @param[in] parameterGroupNumber The PGN to use when sending the message
		/// @param[in] dataBuffer A pointer to the data buffer to send from
		/// @param[in] dataLength The size of the message to send
		/// @param[in] sourceControlFunction The control function that is sending the message
		/// @param[in] destinationControlFunction The control function that the message is destined for or nullptr if broadcast
		/// @param[in] priority The CAN priority of the message being sent
		/// @param[in] transmitCompleteCallback A callback to be called when the message is sent or fails to send
		/// @param[in] parentPointer The context of the callbacks
		/// @param[in] frameChunkCallback A callback that provides the message in chunks, or nullptr
		/// @returns `true` if the message was sent, otherwise `false`
		bool transmit_can_message(std::uint32_t parameterGroupNumber,
		                          const std::uint8_t *dataBuffer,
		                          std::uint32_t dataLength,
		                          std::shared_ptr<InternalControlFunction> sourceControlFunction,
		                          std::shared_ptr<ControlFunction> destinationControlFunction,
		                          CANIdentifier::CANPriority priority,
		                          TransmitCompleteCallback transmitCompleteCallback,
		                          void *parentPointer,
		                          DataChunkCallback frameChunkCallback);

		/// @brief Sends the messages held back during the silence after an address claim, once their source may send again
		void send_deferred_messages();

		/// @brief Checks to see if any control function didn't claim during a round of
		/// address claiming and removes it if needed.
		void prune_inactive_control_functions();

		/// @brief Lets an offline partner take over an online external CF that matches its NAME filters
		/// @note Call with controlFunctionsMutex held. The caller makes the partner's Online callback.
		/// @param[in] partner The partner that just went offline
		/// @param[in] channelIndex The CAN channel to look on
		/// @returns true if the partner took over a CF and is online again
		bool take_over_online_external_control_function(std::shared_ptr<PartneredControlFunction> partner, std::uint8_t channelIndex);

		/// @brief Sends a CAN message using raw addresses. Used only by the stack.
		/// @param[in] portIndex The CAN channel index to send the message from
		/// @param[in] sourceAddress The source address to send the CAN message from
		/// @param[in] destAddress The destination address to send the message to
		/// @param[in] parameterGroupNumber The PGN to use when sending the message
		/// @param[in] priority The CAN priority of the message being sent
		/// @param[in] data A pointer to the data buffer to send from
		/// @param[in] size The size of the message to send
		/// @returns `true` if the message was sent, otherwise `false`
		bool send_can_message_raw(std::uint32_t portIndex,
		                          std::uint8_t sourceAddress,
		                          std::uint8_t destAddress,
		                          std::uint32_t parameterGroupNumber,
		                          std::uint8_t priority,
		                          const void *data,
		                          std::uint32_t size) const;

		static constexpr std::uint32_t BUSLOAD_SAMPLE_WINDOW_MS = 1000; ///< Using a 1s window to average the bus load, otherwise it's very erratic
		static constexpr std::uint32_t BUSLOAD_UPDATE_FREQUENCY_MS = 100; ///< Bus load bit accumulation happens over a 100ms window

		CANNetworkConfiguration configuration; ///< The configuration for this network manager
		std::array<std::unique_ptr<TransportProtocolManager>, CAN_PORT_MAXIMUM> transportProtocols; ///< One instance of the transport protocol manager for each channel
		std::array<std::unique_ptr<ExtendedTransportProtocolManager>, CAN_PORT_MAXIMUM> extendedTransportProtocols; ///< One instance of the extended transport protocol manager for each channel
		std::array<std::unique_ptr<TransportProtocolSniffer>, CAN_PORT_MAXIMUM> transportProtocolSniffers; ///< Reassembles transport protocol messages between other control functions, one per channel
		std::array<std::unique_ptr<FastPacketProtocol>, CAN_PORT_MAXIMUM> fastPacketProtocol; ///< One instance of the fast packet protocol for each channel
		std::array<std::unique_ptr<HeartbeatInterface>, CAN_PORT_MAXIMUM> heartBeatInterfaces; ///< Manages ISOBUS heartbeat requests, one per channel

		std::array<std::deque<std::uint32_t>, CAN_PORT_MAXIMUM> busloadMessageBitsHistory; ///< Stores the approximate number of bits processed on each channel over multiple previous time windows
		std::array<std::uint32_t, CAN_PORT_MAXIMUM> currentBusloadBitAccumulator; ///< Accumulates the approximate number of bits processed on each channel during the current time window
		std::array<std::uint32_t, CAN_PORT_MAXIMUM> lastAddressClaimRequestTimestamp_ms; ///< Stores timestamps for when the last request for the address claim PGN was received. Used to prune stale CFs.

		std::array<std::array<std::shared_ptr<ControlFunction>, NULL_CAN_ADDRESS>, CAN_PORT_MAXIMUM> controlFunctionTable; ///< Table to maintain address to NAME mappings
		std::list<std::shared_ptr<ControlFunction>> inactiveControlFunctions; ///< A list of the control function that currently don't have a valid address
		std::list<std::shared_ptr<InternalControlFunction>> internalControlFunctions; ///< A list of the internal control functions
		std::list<std::shared_ptr<PartneredControlFunction>> partneredControlFunctions; ///< A list of the partnered control functions
		std::vector<std::shared_ptr<PartneredControlFunction>> partnersComingOnline; ///< Partners that came online since the last update(), whose state callbacks it still has to make
		mutable RecursiveMutex controlFunctionsMutex; ///< Mutex to protect access to controlFunctionTable, internalControlFunctions, and partneredControlFunctions. Recursive, because the address claiming that runs under it looks up the table through get_control_function().

		/// @brief A message held back while its source stays silent after claiming its address
		struct DeferredMessage
		{
			std::uint32_t parameterGroupNumber; ///< The PGN of the message
			std::vector<std::uint8_t> data; ///< A copy of the payload
			std::shared_ptr<InternalControlFunction> source; ///< The control function that sends the message
			std::shared_ptr<ControlFunction> destination; ///< The destination, or nullptr for a broadcast
			CANIdentifier::CANPriority priority; ///< The CAN priority of the message
			TransmitCompleteCallback transmitCompleteCallback; ///< The callback for when the message is sent or fails to send
			void *parentPointer; ///< The context of the callback
			std::uint32_t firstFailedSendTimestamp_ms; ///< When sending it failed first while no transport session of its source blocked it, 0 if not yet
		};
		static constexpr std::size_t MAX_DEFERRED_MESSAGES = 64; ///< The number of messages that can be held back, sending more fails
		static constexpr std::uint32_t DEFERRED_MESSAGE_RETRY_MS = 1000; ///< How long a held back message that could not be sent after the silence is tried again, counted while no transport session of its source blocks it
		std::vector<DeferredMessage> deferredMessages; ///< Messages held back during the silence after an address claim
		std::vector<std::tuple<std::shared_ptr<InternalControlFunction>, std::shared_ptr<ControlFunction>, std::uint32_t>> singleFramesBeingSent; ///< Source, destination and PGN of the held back single frames that send_deferred_messages() took out and is sending
		Mutex deferredMessagesMutex; ///< Protects deferredMessages and singleFramesBeingSent

		/// @brief Checks whether a transport session of the message's source to its destination is still active,
		/// which keeps a multi-packet message from starting (one BAM per source, one RTS/CTS session per pair)
		/// @param[in] message The held back message
		/// @returns true if the TP or ETP has a session from the message's source to its destination
		bool has_blocking_transport_session(const DeferredMessage &message);

		/// @brief Checks whether a held back single frame of this source, destination and PGN is still to be sent, or is being sent
		/// @param[in] parameterGroupNumber The PGN of the new message
		/// @param[in] dataLength The size of the new message, a multi-packet message never has to wait
		/// @param[in] source The control function that sends the new message
		/// @param[in] destination The destination of the new message, or nullptr for a broadcast
		/// @returns true if the new message has to wait behind an older single frame
		bool has_waiting_single_frame(std::uint32_t parameterGroupNumber, std::uint32_t dataLength, const std::shared_ptr<InternalControlFunction> &source, const std::shared_ptr<ControlFunction> &destination);

		std::list<ParameterGroupNumberCallbackData> protocolPGNCallbacks; ///< A list of PGN callback registered by CAN protocols
		Queue<std::shared_ptr<CANMessage>> receivedMessageQueue; ///< A queue of received messages to process
		Queue<std::shared_ptr<CANMessage>> transmittedMessageQueue; ///< A queue of transmitted messages to process (already sent, so changes to the message won't affect the bus)
		std::list<ControlFunctionStateCallback> controlFunctionStateCallbacks; ///< List of all control function state callbacks
		std::vector<ParameterGroupNumberCallbackData> globalParameterGroupNumberCallbacks; ///< A list of all global PGN callbacks
		std::vector<ParameterGroupNumberCallbackData> anyControlFunctionParameterGroupNumberCallbacks; ///< A list of all global PGN callbacks
		std::vector<ParameterGroupNumberCallbackData> sniffedMessageCallbacks; ///< A list of all sniffing PGN callbacks, which are not filtered by destination
		EventDispatcher<CANMessage> messageTransmittedEventDispatcher; ///< An event dispatcher for notifying consumers about transmitted messages by our application
		EventDispatcher<std::shared_ptr<InternalControlFunction>> addressViolationEventDispatcher; ///< An event dispatcher for notifying consumers about address violations
		Mutex protocolPGNCallbacksMutex; ///< A mutex for PGN callback thread safety
		mutable Mutex globalPGNCallbacksMutex; ///< Mutex to protect the global PGN callbacks
		Mutex anyControlFunctionCallbacksMutex; ///< Mutex to protect the "any CF" callbacks
		Mutex sniffedMessageCallbacksMutex; ///< Mutex to protect the sniffing callbacks
		Mutex busloadUpdateMutex; ///< A mutex that protects the busload metrics since we calculate it on our own thread
		Mutex controlFunctionStatusCallbacksMutex; ///< A Mutex that protects access to the control function status callback list
		std::uint32_t busloadUpdateTimestamp_ms = 0; ///< Tracks a time window for determining approximate busload
		std::uint32_t updateTimestamp_ms = 0; ///< Keeps track of the last time the CAN stack was update in milliseconds
		bool initialized = false; ///< True if the network manager has been initialized by the update function
	};

} // namespace isobus

#endif // CAN_NETWORK_MANAGER_HPP
