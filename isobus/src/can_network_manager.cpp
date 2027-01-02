//================================================================================================
/// @file can_network_manager.cpp
///
/// @brief The main class that manages the ISOBUS stack including: callbacks, Name to Address
/// management, making control functions, and driving the various protocols.
/// @author Adrian Del Grosso
/// @author Daan Steenbergen
///
/// @copyright 2022 The Open-Agriculture Developers
//================================================================================================

#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/can_constants.hpp"
#include "isobus/isobus/can_general_parameter_group_numbers.hpp"
#include "isobus/isobus/can_hardware_abstraction.hpp"
#include "isobus/isobus/can_message.hpp"
#include "isobus/isobus/can_parameter_group_number_request_protocol.hpp"
#include "isobus/isobus/can_partnered_control_function.hpp"
#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/utility/system_timing.hpp"
#include "isobus/utility/to_string.hpp"

#include <algorithm>
#include <cassert>
#include <cstring>
#include <iterator>
#include <numeric>
#include <utility>
#include <vector>

namespace isobus
{
	CANNetworkManager CANNetworkManager::CANNetwork;

	void CANNetworkManager::initialize()
	{
		// Clear queues
		receivedMessageQueue.clear();
		transmittedMessageQueue.clear();
		initialized = true;
	}

	std::shared_ptr<InternalControlFunction> CANNetworkManager::create_internal_control_function(NAME desiredName, std::uint8_t CANPort, std::uint8_t preferredAddress)
	{
		LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
		auto controlFunction = std::make_shared<InternalControlFunction>(desiredName, preferredAddress, CANPort);
		controlFunction->pgnRequestProtocol.reset(new ParameterGroupNumberRequestProtocol(controlFunction));
		internalControlFunctions.push_back(controlFunction);
		heartBeatInterfaces.at(CANPort)->on_new_internal_control_function(controlFunction);
		return controlFunction;
	}

	std::shared_ptr<PartneredControlFunction> CANNetworkManager::create_partnered_control_function(std::uint8_t CANPort, const std::vector<NAMEFilter> &NAMEFilters)
	{
		auto controlFunction = std::shared_ptr<PartneredControlFunction>{};
		{
			LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
			controlFunction = std::make_shared<PartneredControlFunction>(CANPort, NAMEFilters);
			partneredControlFunctions.push_back(controlFunction);
		}
		update_new_partners();
		return controlFunction;
	}

	void CANNetworkManager::deactivate_control_function(std::shared_ptr<InternalControlFunction> controlFunction)
	{
		LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
		// We need to unregister the control function from the interfaces managed by the network manager first.
		if (nullptr != controlFunction->pgnRequestProtocol)
		{
			// Someone else may still hold the protocol, and the destructor's sweep only reaches listed ICFs
			controlFunction->pgnRequestProtocol->unregister_from_network();
		}
		controlFunction->pgnRequestProtocol.reset();
		heartBeatInterfaces.at(controlFunction->get_can_port())->on_destroyed_internal_control_function(controlFunction);
		internalControlFunctions.erase(std::remove(internalControlFunctions.begin(), internalControlFunctions.end(), controlFunction), internalControlFunctions.end());
		{
			LOCK_GUARD(Mutex, deferredMessagesMutex);
			deferredMessages.erase(std::remove_if(deferredMessages.begin(),
			                                      deferredMessages.end(),
			                                      [&controlFunction](const DeferredMessage &message) { return message.source == controlFunction; }),
			                       deferredMessages.end());
		}
		deactivate_control_function(std::static_pointer_cast<ControlFunction>(controlFunction));
	}

	void CANNetworkManager::deactivate_control_function(std::shared_ptr<PartneredControlFunction> controlFunction)
	{
		LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
		partneredControlFunctions.erase(std::remove(partneredControlFunctions.begin(), partneredControlFunctions.end(), controlFunction), partneredControlFunctions.end());
		partnersComingOnline.erase(std::remove(partnersComingOnline.begin(), partnersComingOnline.end(), controlFunction), partnersComingOnline.end());
		deactivate_control_function(std::static_pointer_cast<ControlFunction>(controlFunction));
	}

	void CANNetworkManager::add_global_parameter_group_number_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parent)
	{
		LOCK_GUARD(Mutex, globalPGNCallbacksMutex);
		globalParameterGroupNumberCallbacks.emplace_back(parameterGroupNumber, callback, parent, nullptr);
	}

	void CANNetworkManager::remove_global_parameter_group_number_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parent)
	{
		LOCK_GUARD(Mutex, globalPGNCallbacksMutex);
		ParameterGroupNumberCallbackData tempObject(parameterGroupNumber, callback, parent, nullptr);
		auto callbackLocation = std::find(globalParameterGroupNumberCallbacks.begin(), globalParameterGroupNumberCallbacks.end(), tempObject);
		if (globalParameterGroupNumberCallbacks.end() != callbackLocation)
		{
			globalParameterGroupNumberCallbacks.erase(callbackLocation);
		}
	}

	void CANNetworkManager::add_any_control_function_parameter_group_number_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parent)
	{
		LOCK_GUARD(Mutex, anyControlFunctionCallbacksMutex);
		anyControlFunctionParameterGroupNumberCallbacks.emplace_back(parameterGroupNumber, callback, parent, nullptr);
	}

	void CANNetworkManager::remove_any_control_function_parameter_group_number_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parent)
	{
		ParameterGroupNumberCallbackData tempObject(parameterGroupNumber, callback, parent, nullptr);
		LOCK_GUARD(Mutex, anyControlFunctionCallbacksMutex);
		auto callbackLocation = std::find(anyControlFunctionParameterGroupNumberCallbacks.begin(), anyControlFunctionParameterGroupNumberCallbacks.end(), tempObject);
		if (anyControlFunctionParameterGroupNumberCallbacks.end() != callbackLocation)
		{
			anyControlFunctionParameterGroupNumberCallbacks.erase(callbackLocation);
		}
	}

	EventDispatcher<CANMessage> &CANNetworkManager::get_transmitted_message_event_dispatcher()
	{
		return messageTransmittedEventDispatcher;
	}

	void CANNetworkManager::add_sniffed_message_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parent)
	{
		LOCK_GUARD(Mutex, sniffedMessageCallbacksMutex);
		sniffedMessageCallbacks.emplace_back(parameterGroupNumber, callback, parent, nullptr);
	}

	void CANNetworkManager::remove_sniffed_message_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parent)
	{
		ParameterGroupNumberCallbackData tempObject(parameterGroupNumber, callback, parent, nullptr);
		LOCK_GUARD(Mutex, sniffedMessageCallbacksMutex);
		auto callbackLocation = std::find(sniffedMessageCallbacks.begin(), sniffedMessageCallbacks.end(), tempObject);
		if (sniffedMessageCallbacks.end() != callbackLocation)
		{
			sniffedMessageCallbacks.erase(callbackLocation);
		}
	}

	bool CANNetworkManager::is_sniffed_parameter_group_number_of_interest(std::uint32_t parameterGroupNumber)
	{
		LOCK_GUARD(Mutex, sniffedMessageCallbacksMutex);
		return std::any_of(sniffedMessageCallbacks.begin(), sniffedMessageCallbacks.end(), [parameterGroupNumber](const ParameterGroupNumberCallbackData &currentCallback) {
			return currentCallback.get_parameter_group_number() == parameterGroupNumber;
		});
	}

	std::shared_ptr<InternalControlFunction> CANNetworkManager::get_internal_control_function(std::shared_ptr<ControlFunction> controlFunction) const
	{
		std::shared_ptr<InternalControlFunction> retVal = nullptr;

		if ((nullptr != controlFunction) &&
		    (ControlFunction::Type::Internal == controlFunction->get_type()))
		{
			retVal = std::static_pointer_cast<InternalControlFunction>(controlFunction);
		}
		return retVal;
	}

	float CANNetworkManager::get_estimated_busload(std::uint8_t canChannel)
	{
#ifndef DISABLE_BUSLOAD_MONITORING
		LOCK_GUARD(Mutex, busloadUpdateMutex);
		constexpr float ISOBUS_BAUD_RATE_BPS = 250000.0f;
		float retVal = 0.0f;

		if (canChannel < CAN_PORT_MAXIMUM)
		{
			float totalTimeInAccumulatorWindow = (busloadMessageBitsHistory.at(canChannel).size() * BUSLOAD_UPDATE_FREQUENCY_MS) / 1000.0f;
			std::uint32_t totalBitCount = std::accumulate(busloadMessageBitsHistory.at(canChannel).begin(), busloadMessageBitsHistory.at(canChannel).end(), 0);
			retVal = (0 != totalTimeInAccumulatorWindow) ? ((totalBitCount / (totalTimeInAccumulatorWindow * ISOBUS_BAUD_RATE_BPS)) * 100.0f) : 0.0f;
		}
		return retVal;
#else
		LOG_WARNING("[NM]: get_estimated_busload() called but DISABLE_BUSLOAD_MONITORING is defined. Returning 0.0f.");
		(void)canChannel; // Suppress unused parameter warning
		return 0.0f;
#endif
	}

	bool CANNetworkManager::send_can_message(std::uint32_t parameterGroupNumber,
	                                         const std::uint8_t *dataBuffer,
	                                         std::uint32_t dataLength,
	                                         std::shared_ptr<InternalControlFunction> sourceControlFunction,
	                                         std::shared_ptr<ControlFunction> destinationControlFunction,
	                                         CANIdentifier::CANPriority priority,
	                                         TransmitCompleteCallback transmitCompleteCallback,
	                                         void *parentPointer,
	                                         DataChunkCallback frameChunkCallback)
	{
		bool retVal = false;

		if ((nullptr != sourceControlFunction) &&
		    (parameterGroupNumber != static_cast<std::uint32_t>(CANLibParameterGroupNumber::AddressClaim)) &&
		    (sourceControlFunction->is_in_post_claim_quiet_period() ||
		     has_waiting_single_frame(parameterGroupNumber, dataLength, sourceControlFunction, destinationControlFunction)))
		{
			// Hold the message back until the source may send again, so that a response to a request is not lost
			if ((nullptr != dataBuffer) &&
			    (nullptr == frameChunkCallback) &&
			    (dataLength > 0) &&
			    (dataLength <= CANMessage::ABSOLUTE_MAX_MESSAGE_LENGTH))
			{
				LOCK_GUARD(Mutex, deferredMessagesMutex);
				if (deferredMessages.size() < MAX_DEFERRED_MESSAGES)
				{
					deferredMessages.push_back({ parameterGroupNumber,
					                             std::vector<std::uint8_t>(dataBuffer, dataBuffer + dataLength),
					                             sourceControlFunction,
					                             destinationControlFunction,
					                             priority,
					                             transmitCompleteCallback,
					                             parentPointer,
					                             0 });
					retVal = true;
				}
			}
		}
		else
		{
			retVal = transmit_can_message(parameterGroupNumber, dataBuffer, dataLength, sourceControlFunction, destinationControlFunction, priority, transmitCompleteCallback, parentPointer, frameChunkCallback);
		}
		return retVal;
	}

	bool CANNetworkManager::transmit_can_message(std::uint32_t parameterGroupNumber,
	                                             const std::uint8_t *dataBuffer,
	                                             std::uint32_t dataLength,
	                                             std::shared_ptr<InternalControlFunction> sourceControlFunction,
	                                             std::shared_ptr<ControlFunction> destinationControlFunction,
	                                             CANIdentifier::CANPriority priority,
	                                             TransmitCompleteCallback transmitCompleteCallback,
	                                             void *parentPointer,
	                                             DataChunkCallback frameChunkCallback)
	{
		bool retVal = false;

		if (((nullptr != dataBuffer) ||
		     (nullptr != frameChunkCallback)) &&
		    (dataLength > 0) &&
		    (dataLength <= CANMessage::ABSOLUTE_MAX_MESSAGE_LENGTH) &&
		    (nullptr != sourceControlFunction) &&
		    ((parameterGroupNumber == static_cast<std::uint32_t>(CANLibParameterGroupNumber::AddressClaim)) ||
		     (sourceControlFunction->get_address_valid())))
		{
			std::unique_ptr<CANMessageData> messageData;
			if (nullptr != frameChunkCallback)
			{
				messageData.reset(new CANMessageDataCallback(dataLength, frameChunkCallback, parentPointer));
			}
			else
			{
				messageData.reset(new CANMessageDataView(dataBuffer, dataLength));
			}
			if (transportProtocols[sourceControlFunction->get_can_port()]->protocol_transmit_message(parameterGroupNumber,
			                                                                                         messageData,
			                                                                                         sourceControlFunction,
			                                                                                         destinationControlFunction,
			                                                                                         transmitCompleteCallback,
			                                                                                         parentPointer))
			{
				// Successfully sent via the transport protocol
				retVal = true;
			}
			else if (extendedTransportProtocols[sourceControlFunction->get_can_port()]->protocol_transmit_message(parameterGroupNumber,
			                                                                                                      messageData,
			                                                                                                      sourceControlFunction,
			                                                                                                      destinationControlFunction,
			                                                                                                      transmitCompleteCallback,
			                                                                                                      parentPointer))
			{
				// Successfully sent via the extended transport protocol
				retVal = true;
			}

			//! @todo Allow sending 8 byte message with the frameChunkCallback
			if ((!retVal) &&
			    (nullptr != dataBuffer))
			{
				if (nullptr == destinationControlFunction)
				{
					// Todo move binding of dest address to hardware layer
					retVal = send_can_message_raw(sourceControlFunction->get_can_port(), sourceControlFunction->get_address(), 0xFF, parameterGroupNumber, static_cast<std::uint8_t>(priority), dataBuffer, dataLength);
				}
				else if (destinationControlFunction->get_address_valid())
				{
					retVal = send_can_message_raw(sourceControlFunction->get_can_port(), sourceControlFunction->get_address(), destinationControlFunction->get_address(), parameterGroupNumber, static_cast<std::uint8_t>(priority), dataBuffer, dataLength);
				}

				if (retVal &&
				    (nullptr != transmitCompleteCallback))
				{
					// Message was not sent via a protocol, so handle the tx callback now
					transmitCompleteCallback(parameterGroupNumber, dataLength, sourceControlFunction, destinationControlFunction, retVal, parentPointer);
				}
			}
		}
		return retVal;
	}

	void CANNetworkManager::send_deferred_messages()
	{
		std::vector<DeferredMessage> messagesToSend;
		{
			LOCK_GUARD(Mutex, deferredMessagesMutex);
			for (auto message = deferredMessages.begin(); message != deferredMessages.end();)
			{
				if (!message->source->is_in_post_claim_quiet_period())
				{
					if (message->data.size() <= CAN_DATA_LENGTH)
					{
						singleFramesBeingSent.emplace_back(message->source, message->destination, message->parameterGroupNumber);
					}
					messagesToSend.push_back(std::move(*message));
					message = deferredMessages.erase(message);
				}
				else
				{
					++message;
				}
			}
		}
		if (messagesToSend.empty())
		{
			return;
		}

		// Sent unlocked, as sending can call the transmit complete callback.
		// Once a message has to be tried again, the later ones of its source wait behind it, but only those to the same
		// destination and of the same kind: a single frame never waits for a transport session.
		std::vector<DeferredMessage> messagesToRetry;
		std::vector<std::tuple<std::shared_ptr<InternalControlFunction>, std::shared_ptr<ControlFunction>, bool>> waitingKeys;
		// Once a single frame is given up, the newer ones of its PGN that wait behind it fail too. Each of them would
		// otherwise get its own retry time, so they would pile up and go out much too late.
		std::vector<std::tuple<std::shared_ptr<InternalControlFunction>, std::shared_ptr<ControlFunction>, std::uint32_t>> givenUpSingleFrames;
		for (auto &message : messagesToSend)
		{
			const bool isSingleFrame = message.data.size() <= CAN_DATA_LENGTH;
			const auto singleFrameKey = std::make_tuple(message.source, message.destination, message.parameterGroupNumber);
			bool failed = isSingleFrame && (givenUpSingleFrames.end() != std::find(givenUpSingleFrames.begin(), givenUpSingleFrames.end(), singleFrameKey));
			const auto waitingKey = std::make_tuple(message.source, message.destination, !isSingleFrame);
			if ((!failed) && (waitingKeys.end() != std::find(waitingKeys.begin(), waitingKeys.end(), waitingKey)))
			{
				if (isSingleFrame && (0 == message.firstFailedSendTimestamp_ms))
				{
					// Its time starts while it waits, or each PGN would only be given up long after the one in front of it
					message.firstFailedSendTimestamp_ms = SystemTiming::get_timestamp_ms();
				}
				messagesToRetry.push_back(std::move(message));
				continue;
			}

			if ((!failed) &&
			    (!transmit_can_message(message.parameterGroupNumber,
			                           message.data.data(),
			                           static_cast<std::uint32_t>(message.data.size()),
			                           message.source,
			                           message.destination,
			                           message.priority,
			                           message.transmitCompleteCallback,
			                           message.parentPointer,
			                           nullptr)))
			{
				if (!message.source->holds_address())
				{
					failed = true;
				}
				else if ((!isSingleFrame) && has_blocking_transport_session(message))
				{
					// A BAM of the same source, or an RTS/CTS session to the same destination, is still
					// running (ISO 11783-3): wait for it, however long it takes, and count from its end.
					message.firstFailedSendTimestamp_ms = 0;
				}
				else if (0 == message.firstFailedSendTimestamp_ms)
				{
					message.firstFailedSendTimestamp_ms = SystemTiming::get_timestamp_ms();
				}
				else if (SystemTiming::time_expired_ms(message.firstFailedSendTimestamp_ms, DEFERRED_MESSAGE_RETRY_MS))
				{
					failed = true;
					if (isSingleFrame)
					{
						givenUpSingleFrames.push_back(singleFrameKey);
					}
				}

				if (!failed)
				{
					waitingKeys.push_back(waitingKey);
					messagesToRetry.push_back(std::move(message));
				}
			}

			if (failed && (nullptr != message.transmitCompleteCallback))
			{
				message.transmitCompleteCallback(message.parameterGroupNumber,
				                                 static_cast<std::uint32_t>(message.data.size()),
				                                 message.source,
				                                 message.destination,
				                                 false,
				                                 message.parentPointer);
			}
		}

		// In front of the messages held back since, so the order of the messages is kept
		LOCK_GUARD(Mutex, deferredMessagesMutex);
		singleFramesBeingSent.clear();
		deferredMessages.insert(deferredMessages.begin(),
		                        std::make_move_iterator(messagesToRetry.begin()),
		                        std::make_move_iterator(messagesToRetry.end()));
	}

	bool CANNetworkManager::has_blocking_transport_session(const DeferredMessage &message)
	{
		const auto port = message.source->get_can_port();
		return transportProtocols[port]->has_session(message.source, message.destination) ||
		  extendedTransportProtocols[port]->has_session(message.source, message.destination);
	}

	bool CANNetworkManager::has_waiting_single_frame(std::uint32_t parameterGroupNumber,
	                                                 std::uint32_t dataLength,
	                                                 const std::shared_ptr<InternalControlFunction> &source,
	                                                 const std::shared_ptr<ControlFunction> &destination)
	{
		if (dataLength > CAN_DATA_LENGTH)
		{
			return false;
		}

		LOCK_GUARD(Mutex, deferredMessagesMutex);
		return std::any_of(deferredMessages.begin(), deferredMessages.end(), [&](const DeferredMessage &message) {
			       return (message.source == source) && (message.destination == destination) && (message.parameterGroupNumber == parameterGroupNumber) && (message.data.size() <= CAN_DATA_LENGTH);
		       }) ||
		  (singleFramesBeingSent.end() != std::find(singleFramesBeingSent.begin(), singleFramesBeingSent.end(), std::make_tuple(source, destination, parameterGroupNumber)));
	}

	void CANNetworkManager::update()
	{
		if (!initialized)
		{
			initialize();
		}

		update_new_partners();

		// A partner can also come online in create_partnered_control_function(), on the application's thread, so its
		// callback is made here instead. Taken one at a time, so that a partner deactivated by an earlier callback is skipped.
		bool partnerCameOnline = true;
		while (partnerCameOnline)
		{
			std::shared_ptr<PartneredControlFunction> partner;
			{
				LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
				partnerCameOnline = !partnersComingOnline.empty();
				if (partnerCameOnline)
				{
					partner = partnersComingOnline.front();
					partnersComingOnline.erase(partnersComingOnline.begin());
				}
			}
			if (partnerCameOnline)
			{
				process_control_function_state_change_callback(partner, ControlFunctionState::Online);
			}
		}

		process_rx_messages();

		// Update ISOBUS heartbeats (should be done before process_tx_messages
		// to minimize latency in safety critical paths)
		for (std::uint32_t i = 0; i < CAN_PORT_MAXIMUM; i++)
		{
			heartBeatInterfaces.at(i)->update();
		}

		send_deferred_messages();

		process_tx_messages();

		update_internal_cfs();

		prune_inactive_control_functions();

		// Update transport protocols
		for (std::uint32_t i = 0; i < CAN_PORT_MAXIMUM; i++)
		{
			transportProtocols[i]->update();
			extendedTransportProtocols[i]->update();
			transportProtocolSniffers[i]->update();
			fastPacketProtocol[i]->update();
		}
		update_busload_history();
		updateTimestamp_ms = SystemTiming::get_timestamp_ms();
	}

	bool CANNetworkManager::send_can_message_raw(std::uint32_t portIndex,
	                                             std::uint8_t sourceAddress,
	                                             std::uint8_t destAddress,
	                                             std::uint32_t parameterGroupNumber,
	                                             std::uint8_t priority,
	                                             const void *data,
	                                             std::uint32_t size,
	                                             CANLibBadge<InternalControlFunction>) const
	{
		return send_can_message_raw(portIndex, sourceAddress, destAddress, parameterGroupNumber, priority, data, size);
	}

	void receive_can_message_frame_from_hardware(const CANMessageFrame &rxFrame)
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(rxFrame);
	}

	void on_transmit_can_message_frame_from_hardware(const CANMessageFrame &txFrame)
	{
		CANNetworkManager::CANNetwork.process_transmitted_can_message_frame(txFrame);
	}

	void periodic_update_from_hardware()
	{
		CANNetworkManager::CANNetwork.update();
	}

	void CANNetworkManager::process_receive_can_message_frame(const CANMessageFrame &rxFrame)
	{
		update_control_functions(rxFrame);

		CANIdentifier identifier(rxFrame.identifier);
		auto message = std::make_shared<CANMessage>(CANMessage::Type::Receive,
		                                            identifier,
		                                            rxFrame.data,
		                                            rxFrame.dataLength,
		                                            get_control_function(rxFrame.channel, identifier.get_source_address()),
		                                            get_control_function(rxFrame.channel, identifier.get_destination_address()),
		                                            rxFrame.channel,
		                                            rxFrame.timestamp_us);

		update_busload(rxFrame.channel, rxFrame.get_number_bits_in_message());

		if (initialized)
		{
			receivedMessageQueue.push(std::move(message));
		}
	}

	void CANNetworkManager::process_transmitted_can_message_frame(const CANMessageFrame &txFrame)
	{
		update_busload(txFrame.channel, txFrame.get_number_bits_in_message());

		CANIdentifier identifier(txFrame.identifier);
		auto message = std::make_shared<CANMessage>(CANMessage::Type::Transmit,
		                                            identifier,
		                                            txFrame.data,
		                                            txFrame.dataLength,
		                                            get_control_function(txFrame.channel, identifier.get_source_address()),
		                                            get_control_function(txFrame.channel, identifier.get_destination_address()),
		                                            txFrame.channel,
		                                            txFrame.timestamp_us);

		if (initialized)
		{
			{
				transmittedMessageQueue.push(message);
			}

			// We need to receive manual requests for the address claim PGN.
			if ((CANIdentifier::Type::Extended == message->get_identifier().get_identifier_type()) &&
			    (static_cast<std::uint32_t>(CANLibParameterGroupNumber::ParameterGroupNumberRequest) == message->get_identifier().get_parameter_group_number()) &&
			    (3 == message->get_data_length()) &&
			    (static_cast<std::uint32_t>(CANLibParameterGroupNumber::AddressClaim) == message->get_data_custom_length(0, 24)))
			{
				receivedMessageQueue.push(std::move(message));
			}
		}
	}

	void CANNetworkManager::deactivate_control_function(std::shared_ptr<ControlFunction> controlFunction)
	{
		inactiveControlFunctions.remove(controlFunction);

		const auto channelIndex = controlFunction->get_can_port();
		for (std::uint8_t address = 0; address < NULL_CAN_ADDRESS; address++)
		{
			if (controlFunctionTable[channelIndex][address] == controlFunction)
			{
				if (address != controlFunction->get_address())
				{
					LOG_WARNING("[NM]: %s control function with address '%d' was at incorrect address '%d' in the lookup table prior to deactivation.",
					            controlFunction->get_type_string().c_str(),
					            controlFunction->get_address(),
					            address);
				}

				controlFunctionTable[channelIndex][address] = nullptr;

				if (controlFunction->get_address_valid() && ControlFunction::Type::Partnered == controlFunction->get_type())
				{
					// The control function was an active partner when deleted, so we replace it with an new external control function instead
					create_external_control_function(controlFunction->get_NAME(), controlFunction->get_address(), controlFunction->get_can_port());
				}
			}
		}
		LOG_DEBUG("[NM]: %s control function at address '%d' is deactivated.",
		          controlFunction->get_type_string().c_str(),
		          controlFunction->get_address());

		// The application and open sessions can still hold it, and sending only checks the address
		controlFunction->address = NULL_CAN_ADDRESS;
	}

	void CANNetworkManager::add_control_function_status_change_callback(ControlFunctionStateCallback callback)
	{
		if (nullptr != callback)
		{
			LOCK_GUARD(Mutex, controlFunctionStatusCallbacksMutex);
			controlFunctionStateCallbacks.emplace_back(callback);
		}
	}

	void CANNetworkManager::remove_control_function_status_change_callback(ControlFunctionStateCallback callback)
	{
		if (nullptr != callback)
		{
			LOCK_GUARD(Mutex, controlFunctionStatusCallbacksMutex);
			ControlFunctionStateCallback targetCallback(callback);
			auto callbackLocation = std::find(controlFunctionStateCallbacks.begin(), controlFunctionStateCallbacks.end(), targetCallback);

			if (controlFunctionStateCallbacks.end() != callbackLocation)
			{
				controlFunctionStateCallbacks.erase(callbackLocation);
			}
		}
	}

	std::list<std::shared_ptr<InternalControlFunction>> CANNetworkManager::get_internal_control_functions() const
	{
		LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
		return internalControlFunctions;
	}

	std::list<std::shared_ptr<PartneredControlFunction>> CANNetworkManager::get_partnered_control_functions() const
	{
		LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
		return partneredControlFunctions;
	}

	std::list<std::shared_ptr<ControlFunction>> isobus::CANNetworkManager::get_control_functions(bool includingOffline) const
	{
		LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
		std::list<std::shared_ptr<ControlFunction>> retVal;

		for (std::uint8_t channelIndex = 0; channelIndex < CAN_PORT_MAXIMUM; channelIndex++)
		{
			for (std::uint8_t address = 0; address < NULL_CAN_ADDRESS; address++)
			{
				if (nullptr != controlFunctionTable[channelIndex][address])
				{
					retVal.push_back(controlFunctionTable[channelIndex][address]);
				}
			}
		}

		if (includingOffline)
		{
			retVal.insert(retVal.end(), inactiveControlFunctions.begin(), inactiveControlFunctions.end());
		}

		return retVal;
	}

	std::list<std::shared_ptr<TransportProtocolSessionBase>> isobus::CANNetworkManager::get_active_transport_protocol_sessions(std::uint8_t canPortIndex) const
	{
		std::list<std::shared_ptr<TransportProtocolSessionBase>> retVal;

		{
			auto sessions = transportProtocols[canPortIndex]->get_sessions();
			retVal.insert(retVal.end(), std::make_move_iterator(sessions.begin()), std::make_move_iterator(sessions.end()));
		}

		{
			auto sessions = extendedTransportProtocols[canPortIndex]->get_sessions();
			retVal.insert(retVal.end(), std::make_move_iterator(sessions.begin()), std::make_move_iterator(sessions.end()));
		}
		return retVal;
	}

	std::unique_ptr<FastPacketProtocol> &CANNetworkManager::get_fast_packet_protocol(std::uint8_t canPortIndex)
	{
		return fastPacketProtocol[canPortIndex];
	}

	HeartbeatInterface &CANNetworkManager::get_heartbeat_interface(std::uint8_t canPortIndex)
	{
		assert(canPortIndex < CAN_PORT_MAXIMUM); // You passed in an out of range index!
		return *heartBeatInterfaces.at(canPortIndex);
	}

	CANNetworkConfiguration &CANNetworkManager::get_configuration()
	{
		return configuration;
	}

	EventDispatcher<std::shared_ptr<InternalControlFunction>> &CANNetworkManager::get_address_violation_event_dispatcher()
	{
		return addressViolationEventDispatcher;
	}

	bool CANNetworkManager::send_request_for_address_claim(std::uint8_t canPortIndex) const
	{
		const auto parameterGroupNumber = static_cast<std::uint32_t>(CANLibParameterGroupNumber::AddressClaim);
		static const std::array<std::uint8_t, 3> dataBuffer{
			static_cast<std::uint8_t>(parameterGroupNumber),
			static_cast<std::uint8_t>(parameterGroupNumber >> 8),
			static_cast<std::uint8_t>(parameterGroupNumber >> 16)
		};
		const bool retVal = CANNetworkManager::CANNetwork.send_can_message_raw(canPortIndex,
		                                                                       NULL_CAN_ADDRESS,
		                                                                       BROADCAST_CAN_ADDRESS,
		                                                                       static_cast<std::uint32_t>(CANLibParameterGroupNumber::ParameterGroupNumberRequest),
		                                                                       static_cast<std::uint8_t>(CANIdentifier::CANPriority::PriorityDefault6),
		                                                                       dataBuffer.data(),
		                                                                       dataBuffer.size());
		if (retVal)
		{
			LOG_DEBUG("[NM]: Sending a forced request for address claim on channel '%d'.", canPortIndex);
		}
		return retVal;
	}

	bool CANNetworkManager::add_protocol_parameter_group_number_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parentPointer)
	{
		bool retVal = false;
		ParameterGroupNumberCallbackData callbackInfo(parameterGroupNumber, callback, parentPointer, nullptr);
		LOCK_GUARD(Mutex, protocolPGNCallbacksMutex);
		if ((nullptr != callback) && (protocolPGNCallbacks.end() == find(protocolPGNCallbacks.begin(), protocolPGNCallbacks.end(), callbackInfo)))
		{
			protocolPGNCallbacks.push_back(callbackInfo);
			retVal = true;
		}
		return retVal;
	}

	bool CANNetworkManager::remove_protocol_parameter_group_number_callback(std::uint32_t parameterGroupNumber, CANLibCallback callback, void *parentPointer)
	{
		bool retVal = false;
		ParameterGroupNumberCallbackData callbackInfo(parameterGroupNumber, callback, parentPointer, nullptr);
		LOCK_GUARD(Mutex, protocolPGNCallbacksMutex);
		if (nullptr != callback)
		{
			std::list<ParameterGroupNumberCallbackData>::iterator callbackLocation;
			callbackLocation = find(protocolPGNCallbacks.begin(), protocolPGNCallbacks.end(), callbackInfo);

			if (protocolPGNCallbacks.end() != callbackLocation)
			{
				protocolPGNCallbacks.erase(callbackLocation);
				retVal = true;
			}
		}
		return retVal;
	}

	CANNetworkManager::CANNetworkManager()
	{
		currentBusloadBitAccumulator.fill(0);
		lastAddressClaimRequestTimestamp_ms.fill(0);
		controlFunctionTable.fill({ nullptr });

		auto send_frame_callback = [this](std::uint32_t parameterGroupNumber,
		                                  CANDataSpan data,
		                                  std::shared_ptr<InternalControlFunction> sourceControlFunction,
		                                  std::shared_ptr<ControlFunction> destinationControlFunction,
		                                  CANIdentifier::CANPriority priority) { return this->send_can_message(parameterGroupNumber, data.begin(), data.size(), sourceControlFunction, destinationControlFunction, priority); };

		for (std::uint8_t i = 0; i < CAN_PORT_MAXIMUM; i++)
		{
			auto receive_message_callback = [this](const CANMessage &message) { this->protocol_message_callback(message); };
			transportProtocols.at(i).reset(new TransportProtocolManager(send_frame_callback, receive_message_callback, &configuration));
			extendedTransportProtocols.at(i).reset(new ExtendedTransportProtocolManager(send_frame_callback, receive_message_callback, &configuration));
			fastPacketProtocol.at(i).reset(new FastPacketProtocol(send_frame_callback));
			heartBeatInterfaces.at(i).reset(new HeartbeatInterface(send_frame_callback));

			auto sniffed_parameter_group_number_filter = [this](std::uint32_t parameterGroupNumber) {
				return this->is_sniffed_parameter_group_number_of_interest(parameterGroupNumber);
			};

			auto sniffed_message_callback = [this](const CANMessage &message) {
				this->process_sniffed_message_callbacks(message);
			};
			transportProtocolSniffers.at(i).reset(new TransportProtocolSniffer(sniffed_parameter_group_number_filter, sniffed_message_callback, &configuration));
		}
	}

	CANNetworkManager::~CANNetworkManager()
	{
		LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
		for (const auto &internalControlFunction : internalControlFunctions)
		{
			internalControlFunction->pgnRequestProtocol->unregister_from_network();
		}
	}

	std::shared_ptr<ControlFunction> CANNetworkManager::create_external_control_function(NAME desiredName, std::uint8_t address, std::uint8_t CANPort)
	{
		auto controlFunction = std::make_shared<ControlFunction>(desiredName, address, CANPort, ControlFunction::Type::External);
		if ((CANPort < CAN_PORT_MAXIMUM) && (address < NULL_CAN_ADDRESS))
		{
			controlFunctionTable[CANPort][address] = controlFunction;
		}
		return controlFunction;
	}

	void CANNetworkManager::update_address_table(const CANMessage &message)
	{
		std::shared_ptr<ControlFunction> onlineControlFunction;
		std::uint8_t channelIndex = message.get_can_port_index();

		if ((static_cast<std::uint32_t>(CANLibParameterGroupNumber::AddressClaim) == message.get_identifier().get_parameter_group_number()) &&
		    (channelIndex < CAN_PORT_MAXIMUM) &&
		    (message.get_identifier().get_source_address() < NULL_CAN_ADDRESS))
		{
			LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
			std::uint8_t claimedAddress = message.get_identifier().get_source_address();
			auto &targetControlFunction = controlFunctionTable[channelIndex][claimedAddress];

			if (targetControlFunction != nullptr && CANIdentifier::NULL_ADDRESS == targetControlFunction->get_address())
			{
				// Someone is at that spot in the table, but their address was stolen
				// Need to evict them from the table and move them to the inactive list
				targetControlFunction->address = NULL_CAN_ADDRESS;
				inactiveControlFunctions.push_back(targetControlFunction);
				LOG_INFO("[NM]: %s CF '%s' is evicted from address '%d' on channel '%d', as their address is probably stolen.",
				         targetControlFunction->get_type_string().c_str(),
				         NAMEHexString(targetControlFunction->get_NAME().get_full_name()).c_str(),
				         claimedAddress,
				         channelIndex);
				targetControlFunction = nullptr;
			}

			if (targetControlFunction != nullptr)
			{
				targetControlFunction->claimedAddressSinceLastAddressClaimRequest = true;
				targetControlFunction->missedAddressClaimRequests = 0;
			}
			else
			{
				// Look through all inactive CFs, maybe one of them has freshly claimed the address
				const auto result = std::find_if(inactiveControlFunctions.cbegin(),
				                                 inactiveControlFunctions.cend(),
				                                 [claimedAddress, channelIndex](const std::shared_ptr<ControlFunction> &cf) {
					                                 return (cf != nullptr) && (cf->get_address() == claimedAddress) && (cf->get_can_port() == channelIndex);
				                                 });

				if (result != inactiveControlFunctions.end())
				{
					targetControlFunction = *result;
					// This CF is being restored to the table precisely because it just announced its
					// address, so credit it for this roll-call. Without this it re-enters the table with
					// the flag still false and is eligible for pruning again on the very next roll-call,
					// which turns a single eviction into an unbroken offline/online cycle.
					targetControlFunction->claimedAddressSinceLastAddressClaimRequest = true;
					targetControlFunction->missedAddressClaimRequests = 0;

					LOG_DEBUG("[NM]: %s CF '%s' is now active at address '%d' on channel '%d'.",
					          targetControlFunction->get_type_string().c_str(),
					          NAMEHexString(targetControlFunction->get_NAME().get_full_name()).c_str(),
					          claimedAddress,
					          channelIndex);
					onlineControlFunction = targetControlFunction;
				}
			}
			inactiveControlFunctions.remove(targetControlFunction);
		}
		else if ((static_cast<std::uint32_t>(CANLibParameterGroupNumber::ParameterGroupNumberRequest) == message.get_identifier().get_parameter_group_number()) &&
		         (channelIndex < CAN_PORT_MAXIMUM))
		{
			// The requested PGN is in the first 3 bytes (ISO 11783-3), so a shorter request is ignored
			if ((message.get_data_length() >= 3) &&
			    (static_cast<std::uint32_t>(CANLibParameterGroupNumber::AddressClaim) == message.get_uint24_at(0)) &&
			    (CANIdentifier::GLOBAL_ADDRESS == message.get_identifier().get_destination_address()))
			{
				lastAddressClaimRequestTimestamp_ms.at(channelIndex) = SystemTiming::get_timestamp_ms();

				// Reset the claimedAddressSinceLastAddressClaimRequest flag for all control functions in the table on the port.
				// Inactive CFs are left alone: the prune only looks at the table, and an inactive CF is credited when
				// its own address claim restores it to the table.
				std::for_each(controlFunctionTable[channelIndex].begin(), controlFunctionTable[channelIndex].end(), [](std::shared_ptr<ControlFunction> controlFunction) {
					if (nullptr != controlFunction)
					{
						controlFunction->claimedAddressSinceLastAddressClaimRequest = false;
					}
				});
			}
		}

		if (nullptr != onlineControlFunction)
		{
			process_control_function_state_change_callback(onlineControlFunction, ControlFunctionState::Online);
		}
	}

	void CANNetworkManager::update_internal_cfs()
	{
		std::vector<std::pair<std::shared_ptr<InternalControlFunction>, std::uint8_t>> claimedControlFunctions;
		{
			LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
			for (const auto &currentInternalControlFunction : internalControlFunctions)
			{
				if (currentInternalControlFunction->update_address_claiming())
				{
					std::uint8_t channelIndex = currentInternalControlFunction->get_can_port();
					std::uint8_t claimedAddress = currentInternalControlFunction->get_address();

					// Check if the internal control function switched addresses, and therefore needs to be moved in the table
					auto result = std::find(controlFunctionTable[channelIndex].begin(),
					                        controlFunctionTable[channelIndex].end(),
					                        currentInternalControlFunction);
					const bool addressChanged = (controlFunctionTable[channelIndex].end() == result) ||
					  (claimedAddress != std::distance(controlFunctionTable[channelIndex].begin(), result));
					if (result != controlFunctionTable[channelIndex].end())
					{
						*result = nullptr;
					}

					if (claimedAddress < NULL_CAN_ADDRESS)
					{
						auto &targetControlFunction = controlFunctionTable[channelIndex][claimedAddress];
						std::shared_ptr<InternalControlFunction> localOccupant;
						if ((nullptr != targetControlFunction) && (ControlFunction::Type::Internal == targetControlFunction->get_type()))
						{
							localOccupant = std::static_pointer_cast<InternalControlFunction>(targetControlFunction);
						}

						// Our own claims never pass through the receive contention check, so local CFs contend here
						if ((nullptr != localOccupant) &&
						    localOccupant->holds_address() &&
						    (localOccupant->get_NAME().get_full_name() < currentInternalControlFunction->get_NAME().get_full_name()))
						{
							localOccupant->set_current_state(InternalControlFunction::State::SendReclaimAddressOnRequest);
							currentInternalControlFunction->address = NULL_CAN_ADDRESS;
							currentInternalControlFunction->set_current_state(InternalControlFunction::State::WaitForRequestContentionPeriod);
						}
						else
						{
							if (nullptr != targetControlFunction)
							{
								// Someone is at that spot in the table, but their address was stolen by an internal control function
								// Need to evict them from the table
								targetControlFunction->address = NULL_CAN_ADDRESS;

								if (nullptr == localOccupant)
								{
									// Keeps the CF object and its NAME together for when it claims a new address
									inactiveControlFunctions.push_back(targetControlFunction);
								}
								else if (localOccupant->holds_address())
								{
									localOccupant->set_current_state(InternalControlFunction::State::WaitForRequestContentionPeriod);
								}
							}

							// ECU has claimed since the last update, add it to the table
							targetControlFunction = currentInternalControlFunction;
							inactiveControlFunctions.remove(targetControlFunction);
							if (addressChanged)
							{
								claimedControlFunctions.emplace_back(currentInternalControlFunction, claimedAddress);
							}
						}
					}
				}
			}
		}

		// Listeners run without the lock so they may deactivate their control function
		for (const auto &entry : claimedControlFunctions)
		{
			bool stillActive = false;
			{
				LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
				stillActive = (internalControlFunctions.end() != std::find(internalControlFunctions.begin(), internalControlFunctions.end(), entry.first));
			}

			// An earlier listener may have deactivated this control function
			if (stillActive)
			{
				entry.first->addressClaimedDispatcher.call(entry.second);
			}
		}
	}

	void CANNetworkManager::process_rx_message_for_address_claiming(const CANMessage &message) const
	{
		LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
		for (const auto &internalCF : internalControlFunctions)
		{
			internalCF->process_rx_message_for_address_claiming(message);
		}
	}

	void CANNetworkManager::update_busload(std::uint8_t channelIndex, std::uint32_t numberOfBitsProcessed)
	{
#ifndef DISABLE_BUSLOAD_MONITORING
		LOCK_GUARD(Mutex, busloadUpdateMutex);
		currentBusloadBitAccumulator.at(channelIndex) += numberOfBitsProcessed;
#endif
	}

	void CANNetworkManager::update_busload_history()
	{
#ifndef DISABLE_BUSLOAD_MONITORING
		LOCK_GUARD(Mutex, busloadUpdateMutex);
		if (SystemTiming::time_expired_ms(busloadUpdateTimestamp_ms, BUSLOAD_UPDATE_FREQUENCY_MS))
		{
			for (std::size_t i = 0; i < busloadMessageBitsHistory.size(); i++)
			{
				busloadMessageBitsHistory.at(i).push_back(currentBusloadBitAccumulator.at(i));

				while (busloadMessageBitsHistory.at(i).size() > (BUSLOAD_SAMPLE_WINDOW_MS / BUSLOAD_UPDATE_FREQUENCY_MS))
				{
					busloadMessageBitsHistory.at(i).pop_front();
				}
				currentBusloadBitAccumulator.at(i) = 0;
			}
			busloadUpdateTimestamp_ms = SystemTiming::get_timestamp_ms();
		}
#endif
	}

	void CANNetworkManager::update_control_functions(const CANMessageFrame &rxFrame)
	{
		std::shared_ptr<ControlFunction> onlineControlFunction;
		std::vector<std::shared_ptr<ControlFunction>> evictedControlFunctions;
		if ((static_cast<std::uint32_t>(CANLibParameterGroupNumber::AddressClaim) == CANIdentifier(rxFrame.identifier).get_parameter_group_number()) &&
		    (CAN_DATA_LENGTH == rxFrame.dataLength) &&
		    (rxFrame.channel < CAN_PORT_MAXIMUM) &&
		    (NULL_CAN_ADDRESS == CANIdentifier(rxFrame.identifier).get_source_address()))
		{
			process_cannot_claim(rxFrame);
		}
		else if ((static_cast<std::uint32_t>(CANLibParameterGroupNumber::AddressClaim) == CANIdentifier(rxFrame.identifier).get_parameter_group_number()) &&
		         (CAN_DATA_LENGTH == rxFrame.dataLength) &&
		         (rxFrame.channel < CAN_PORT_MAXIMUM) &&
		         (CANIdentifier(rxFrame.identifier).get_source_address() < NULL_CAN_ADDRESS))
		{
			LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);

			std::uint64_t claimedNAME;
			std::shared_ptr<ControlFunction> foundControlFunction = nullptr;
			std::uint8_t claimedAddress = CANIdentifier(rxFrame.identifier).get_source_address();

			claimedNAME = rxFrame.data[0];
			claimedNAME |= (static_cast<std::uint64_t>(rxFrame.data[1]) << 8);
			claimedNAME |= (static_cast<std::uint64_t>(rxFrame.data[2]) << 16);
			claimedNAME |= (static_cast<std::uint64_t>(rxFrame.data[3]) << 24);
			claimedNAME |= (static_cast<std::uint64_t>(rxFrame.data[4]) << 32);
			claimedNAME |= (static_cast<std::uint64_t>(rxFrame.data[5]) << 40);
			claimedNAME |= (static_cast<std::uint64_t>(rxFrame.data[6]) << 48);
			claimedNAME |= (static_cast<std::uint64_t>(rxFrame.data[7]) << 56);

			// Check if the claimed NAME is someone we already know about
			auto activeResult = std::find_if(controlFunctionTable[rxFrame.channel].begin(),
			                                 controlFunctionTable[rxFrame.channel].end(),
			                                 [claimedNAME](const std::shared_ptr<ControlFunction> &cf) {
				                                 return (nullptr != cf) && (cf->get_NAME().get_full_name() == claimedNAME);
			                                 });
			if (activeResult != controlFunctionTable[rxFrame.channel].end())
			{
				foundControlFunction = *activeResult;
			}
			else
			{
				auto inActiveResult = std::find_if(inactiveControlFunctions.begin(),
				                                   inactiveControlFunctions.end(),
				                                   [claimedNAME, &rxFrame](const std::shared_ptr<ControlFunction> &cf) {
					                                   return (cf->get_NAME().get_full_name() == claimedNAME) && (cf->get_can_port() == rxFrame.channel);
				                                   });
				if (inActiveResult != inactiveControlFunctions.end())
				{
					foundControlFunction = *inActiveResult;
				}
			}

			// An offline partner takes the next matching NAME, even one known as an external CF
			if ((nullptr == foundControlFunction) || (ControlFunction::Type::External == foundControlFunction->get_type()))
			{
				// If we still haven't found it, it might be a partner. Check the list of partners.
				for (const auto &partner : partneredControlFunctions)
				{
					if ((partner->get_can_port() == rxFrame.channel) &&
					    (partner->check_matches_name(NAME(claimedNAME))) &&
					    ((0 == partner->get_NAME().get_full_name()) || (!partner->get_address_valid())))
					{
						if (nullptr != foundControlFunction)
						{
							inactiveControlFunctions.remove(foundControlFunction);
							for (auto &tableEntry : controlFunctionTable[rxFrame.channel])
							{
								if (tableEntry == foundControlFunction)
								{
									tableEntry = nullptr;
								}
							}
							foundControlFunction->address = NULL_CAN_ADDRESS;
						}
						if (0 != partner->get_NAME().get_full_name())
						{
							LOG_INFO("[NM]: Offline partner %s replaced by %s on channel %u.",
							         NAMEHexString(partner->get_NAME().get_full_name()).c_str(),
							         NAMEHexString(claimedNAME).c_str(),
							         rxFrame.channel);
						}
						partner->controlFunctionNAME = NAME(claimedNAME);
						foundControlFunction = partner;
						controlFunctionTable[rxFrame.channel][claimedAddress] = foundControlFunction;
						break;
					}
				}
			}

			// Remove any CF that has the same address as the one claiming
			std::for_each(controlFunctionTable[rxFrame.channel].begin(),
			              controlFunctionTable[rxFrame.channel].end(),
			              [&foundControlFunction, &claimedAddress, &claimedNAME, &evictedControlFunctions](const std::shared_ptr<ControlFunction> &cf) {
				              bool wonContention = false;

				              if ((nullptr != cf) && (foundControlFunction != cf) && (cf->get_address() == claimedAddress))
				              {
					              if (ControlFunction::Type::Internal == cf->controlFunctionType)
					              {
						              // If an internal control function had its address stolen from it,
						              // it might need to re-do some of the address claim procedure.

						              if (cf->address == claimedAddress)
						              {
							              // Check to see if another ECU is hijacking our address
							              // This is not really a needed check, as we can be pretty sure that our address
							              // has been stolen if we're running this logic. But, you never know, someone could be
							              // spoofing us I guess, or we could be getting an echo? CAN Bridge from another channel?
							              // Seemed safest to just confirm.
							              if (claimedNAME != cf->get_NAME().get_full_name())
							              {
								              // Since this is likely a J1939 style address claim if they're evicting us, we need to
								              // check our ISO NAME versus the claimed NAME. If ours is lower, we win the
								              // arbitration and can keep our address. If not, we need to
								              // re-arbitrate our address.
								              if ((claimedNAME > cf->get_NAME().get_full_name()) && std::static_pointer_cast<InternalControlFunction>(cf)->holds_address())
								              {
									              LOG_DEBUG("[AC]: Internal control function %s on channel %u won address contention against an ECU with NAME %s.",
									                        NAMEHexString(cf->get_NAME().get_full_name()).c_str(),
									                        cf->get_can_port(),
									                        NAMEHexString(claimedNAME).c_str());
									              std::static_pointer_cast<InternalControlFunction>(cf)->set_current_state(InternalControlFunction::State::SendReclaimAddressOnRequest);
									              wonContention = true;
								              }
								              else
								              {
									              LOG_WARNING("[AC]: Internal control function %s on channel %u must re-arbitrate its address because it was stolen by another ECU with NAME %s.",
									                          NAMEHexString(cf->get_NAME().get_full_name()).c_str(),
									                          cf->get_can_port(),
									                          NAMEHexString(claimedNAME).c_str());

									              // This check is not strictly needed, but sanity check the state of the address claim state machine
									              // to ensure we're not advancing it. We don't want to go from an unclaimed state to the contention state.
									              if (std::static_pointer_cast<InternalControlFunction>(cf)->holds_address())
									              {
										              std::static_pointer_cast<InternalControlFunction>(cf)->set_current_state(InternalControlFunction::State::WaitForRequestContentionPeriod);
									              }
								              }
							              }
						              }
					              }

					              if (!wonContention)
					              {
						              cf->address = CANIdentifier::NULL_ADDRESS;
						              if (ControlFunction::Type::Internal != cf->controlFunctionType)
						              {
							              evictedControlFunctions.push_back(cf);
						              }
					              }
				              }
			              });

			std::for_each(inactiveControlFunctions.begin(),
			              inactiveControlFunctions.end(),
			              [&rxFrame, &foundControlFunction, &claimedAddress](const std::shared_ptr<ControlFunction> &cf) {
				              if ((foundControlFunction != cf) && (cf->get_address() == claimedAddress) && (cf->get_can_port() == rxFrame.channel))
					              cf->address = CANIdentifier::NULL_ADDRESS;
			              });

			if (nullptr == foundControlFunction)
			{
				// New device, need to start keeping track of it
				foundControlFunction = create_external_control_function(NAME(claimedNAME), claimedAddress, rxFrame.channel);
				LOG_DEBUG("[NM]: A control function claimed address %u on channel %u", foundControlFunction->get_address(), foundControlFunction->get_can_port());
				onlineControlFunction = foundControlFunction;
			}
			else if ((foundControlFunction->get_address() != claimedAddress) && (claimedAddress < NULL_CAN_ADDRESS))
			{
				if (foundControlFunction->get_address_valid())
				{
					controlFunctionTable[rxFrame.channel][claimedAddress] = foundControlFunction;
					controlFunctionTable[rxFrame.channel][foundControlFunction->get_address()] = nullptr;
					LOG_INFO("[NM]: The %s control function at address %d changed it's address to %d on channel %u.",
					         foundControlFunction->get_type_string().c_str(),
					         foundControlFunction->get_address(),
					         claimedAddress,
					         foundControlFunction->get_can_port());
					foundControlFunction->address = claimedAddress;
					onlineControlFunction = foundControlFunction;
				}
				else
				{
					LOG_INFO("[NM]: %s control function with name %s has claimed address %u on channel %u.",
					         foundControlFunction->get_type_string().c_str(),
					         NAMEHexString(foundControlFunction->get_NAME().get_full_name()).c_str(),
					         claimedAddress,
					         foundControlFunction->get_can_port());
					foundControlFunction->address = claimedAddress;
					onlineControlFunction = foundControlFunction;
				}
			}
		}

		for (const auto &evictedControlFunction : evictedControlFunctions)
		{
			process_control_function_state_change_callback(evictedControlFunction, ControlFunctionState::Offline);
		}
		if (nullptr != onlineControlFunction)
		{
			process_control_function_state_change_callback(onlineControlFunction, ControlFunctionState::Online);
		}
	}

	void CANNetworkManager::process_cannot_claim(const CANMessageFrame &rxFrame)
	{
		std::uint64_t cannotClaimNAME = 0;
		for (std::uint8_t byteIndex = 0; byteIndex < CAN_DATA_LENGTH; byteIndex++)
		{
			cannotClaimNAME |= (static_cast<std::uint64_t>(rxFrame.data[byteIndex]) << (8 * byteIndex));
		}

		std::shared_ptr<ControlFunction> offlineControlFunction;
		bool partnerTookOver = false;
		{
			LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);

			// Only a CF in the table is online. The null address is never used as an index, and our own CFs handle their claims themselves.
			for (auto &tableEntry : controlFunctionTable[rxFrame.channel])
			{
				if ((nullptr != tableEntry) &&
				    (ControlFunction::Type::Internal != tableEntry->get_type()) &&
				    (tableEntry->get_NAME().get_full_name() == cannotClaimNAME))
				{
					offlineControlFunction = tableEntry;
					LOG_INFO("[NM]: Control function with address %u and NAME %s could not claim an address and is now offline on channel %u.",
					         offlineControlFunction->get_address(),
					         NAMEHexString(cannotClaimNAME).c_str(),
					         rxFrame.channel);
					inactiveControlFunctions.push_back(offlineControlFunction);
					tableEntry = nullptr;
					offlineControlFunction->address = NULL_CAN_ADDRESS;
					break;
				}
			}

			// The same as for a partner that stops answering requests for address claim
			if ((nullptr != offlineControlFunction) && (ControlFunction::Type::Partnered == offlineControlFunction->get_type()))
			{
				partnerTookOver = take_over_online_external_control_function(std::static_pointer_cast<PartneredControlFunction>(offlineControlFunction), rxFrame.channel);
			}
		}

		if (nullptr != offlineControlFunction)
		{
			process_control_function_state_change_callback(offlineControlFunction, ControlFunctionState::Offline);
		}
		if (partnerTookOver)
		{
			process_control_function_state_change_callback(offlineControlFunction, ControlFunctionState::Online);
		}
	}

	void CANNetworkManager::update_new_partners()
	{
		LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
		for (const auto &partner : partneredControlFunctions)
		{
			if (!partner->initialized)
			{
				// Remove every inactive CF that matches, as an inactive CF is restored ahead of a partner when it claims again
				inactiveControlFunctions.remove_if([&partner](const std::shared_ptr<ControlFunction> &inactiveControlFunction) {
					return (partner->check_matches_name(inactiveControlFunction->get_NAME())) &&
					  (partner->get_can_port() == inactiveControlFunction->get_can_port()) &&
					  (ControlFunction::Type::External == inactiveControlFunction->get_type());
				});

				for (const auto &currentActiveControlFunction : controlFunctionTable[partner->get_can_port()])
				{
					if ((nullptr != currentActiveControlFunction) &&
					    (partner->check_matches_name(currentActiveControlFunction->get_NAME())) &&
					    (ControlFunction::Type::External == currentActiveControlFunction->get_type()))
					{
						// This CF matches the filter and is not an internal or already partnered CF
						// Populate the partner's data
						partner->address = currentActiveControlFunction->get_address();
						partner->controlFunctionNAME = currentActiveControlFunction->get_NAME();
						partner->initialized = true;
						// The partner replaces this CF in the table, so it must not lose credit for a claim the CF already made
						partner->claimedAddressSinceLastAddressClaimRequest = currentActiveControlFunction->claimedAddressSinceLastAddressClaimRequest;
						partner->missedAddressClaimRequests = currentActiveControlFunction->missedAddressClaimRequests;
						controlFunctionTable[partner->get_can_port()][partner->address] = std::shared_ptr<ControlFunction>(partner);
						partnersComingOnline.push_back(partner);

						LOG_INFO("[NM]: A partner with name %s has claimed address %u on channel %u.",
						         NAMEHexString(partner->get_NAME().get_full_name()).c_str(),
						         partner->get_address(),
						         partner->get_can_port());
						break;
					}
				}
				partner->initialized = true;
			}
		}
	}

	CANMessageFrame CANNetworkManager::construct_frame(std::uint32_t portIndex,
	                                                   std::uint8_t sourceAddress,
	                                                   std::uint8_t destAddress,
	                                                   std::uint32_t parameterGroupNumber,
	                                                   std::uint8_t priority,
	                                                   const void *data,
	                                                   std::uint32_t size) const
	{
		CANMessageFrame txFrame;
		txFrame.identifier = DEFAULT_IDENTIFIER;

		if ((NULL_CAN_ADDRESS != destAddress) && (priority <= static_cast<std::uint8_t>(CANIdentifier::CANPriority::PriorityLowest7)) && (size <= CAN_DATA_LENGTH) && (nullptr != data))
		{
			std::uint32_t identifier = 0;

			// Manually encode an identifier
			identifier |= ((priority & 0x07) << 26);
			identifier |= (sourceAddress & 0xFF);

			if (BROADCAST_CAN_ADDRESS == destAddress)
			{
				if ((parameterGroupNumber & 0xF000) >= 0xF000)
				{
					identifier |= ((parameterGroupNumber & 0x3FFFF) << 8);
				}
				else
				{
					identifier |= (destAddress << 8);
					identifier |= ((parameterGroupNumber & 0x3FF00) << 8);
				}
			}
			else
			{
				if ((parameterGroupNumber & 0xF000) < 0xF000)
				{
					identifier |= (destAddress << 8);
					identifier |= ((parameterGroupNumber & 0x3FF00) << 8);
				}
				else
				{
					LOG_WARNING("[NM]: Cannot send a message with PGN " +
					            isobus::to_string(static_cast<int>(parameterGroupNumber)) +
					            " as a destination specific message. " +
					            "Try resending it using nullptr as your destination control function.");
					identifier = DEFAULT_IDENTIFIER;
				}
			}

			if (DEFAULT_IDENTIFIER != identifier)
			{
				txFrame.channel = portIndex;
				memcpy(reinterpret_cast<void *>(txFrame.data), data, size);
				txFrame.dataLength = size;
				txFrame.isExtendedFrame = true;
				txFrame.identifier = identifier & 0x1FFFFFFF;
			}
		}
		return txFrame;
	}

	std::shared_ptr<ControlFunction> CANNetworkManager::get_control_function(std::uint8_t channelIndex, std::uint8_t address) const
	{
		std::shared_ptr<ControlFunction> retVal = nullptr;

		if ((address < NULL_CAN_ADDRESS) && (channelIndex < CAN_PORT_MAXIMUM))
		{
			// Under the lock: copying a shared_ptr while deactivate_control_function() assigns the same
			// slot on another thread is a data race.
			LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
			retVal = controlFunctionTable[channelIndex][address];
		}
		return retVal;
	}

	void CANNetworkManager::process_any_control_function_pgn_callbacks(const CANMessage &currentMessage)
	{
		// Called on a copy, unlocked, so that a callback can add or remove callbacks without deadlocking.
		std::vector<ParameterGroupNumberCallbackData> callbacksCopy;
		{
			LOCK_GUARD(Mutex, anyControlFunctionCallbacksMutex);
			callbacksCopy = anyControlFunctionParameterGroupNumberCallbacks;
		}
		for (const auto &currentCallback : callbacksCopy)
		{
			if ((currentCallback.get_parameter_group_number() == currentMessage.get_identifier().get_parameter_group_number()) &&
			    (currentMessage.is_broadcast() || currentMessage.is_destination_our_device()) &&
			    is_registered(anyControlFunctionCallbacksMutex, anyControlFunctionParameterGroupNumberCallbacks, currentCallback))
			{
				currentCallback.get_callback()(currentMessage, currentCallback.get_parent());
			}
		}
	}

	void CANNetworkManager::process_sniffed_message_callbacks(const CANMessage &currentMessage)
	{
		std::vector<ParameterGroupNumberCallbackData> matchingCallbacks;

		{
			// Call a copy so a callback can add or remove callbacks without deadlocking; copying only the
			// matches keeps unsniffed frames allocation free
			LOCK_GUARD(Mutex, sniffedMessageCallbacksMutex);
			for (const auto &currentCallback : sniffedMessageCallbacks)
			{
				if ((currentCallback.get_parameter_group_number() == currentMessage.get_identifier().get_parameter_group_number()) &&
				    (nullptr != currentCallback.get_callback()))
				{
					matchingCallbacks.push_back(currentCallback);
				}
			}
		}

		for (const auto &currentCallback : matchingCallbacks)
		{
			currentCallback.get_callback()(currentMessage, currentCallback.get_parent());
		}
	}

	void CANNetworkManager::process_can_message_for_address_violations(const CANMessage &currentMessage)
	{
		// A copy, as for the global PGN callbacks: deactivate_control_function() erases from the list
		// under controlFunctionsMutex, possibly on another thread, and a node this loop stands on may go.
		// The copy is deliberate: it costs an allocation per received message, which is small for the
		// handful of control functions an application has, and it keeps the lock out of the callbacks.
		std::list<std::shared_ptr<InternalControlFunction>> internalControlFunctionsCopy;
		{
			LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
			internalControlFunctionsCopy = internalControlFunctions;
		}
		for (const auto &internalCF : internalControlFunctionsCopy)
		{
			if ((nullptr != internalCF) &&
			    internalCF->process_rx_message_for_address_violation(currentMessage))
			{
				addressViolationEventDispatcher.call(internalCF);
			}
		}
	}

	void CANNetworkManager::process_control_function_state_change_callback(std::shared_ptr<ControlFunction> controlFunction, ControlFunctionState state)
	{
		std::vector<ControlFunctionStateCallback> callbacksCopy;
		{
			LOCK_GUARD(Mutex, controlFunctionStatusCallbacksMutex);
			callbacksCopy.assign(controlFunctionStateCallbacks.begin(), controlFunctionStateCallbacks.end());
		}
		for (const auto &callback : callbacksCopy)
		{
			if (is_registered(controlFunctionStatusCallbacksMutex, controlFunctionStateCallbacks, callback))
			{
				callback(controlFunction, state);
			}
		}
	}

	void CANNetworkManager::process_protocol_pgn_callbacks(const CANMessage &currentMessage)
	{
		std::vector<ParameterGroupNumberCallbackData> callbacksCopy;
		{
			LOCK_GUARD(Mutex, protocolPGNCallbacksMutex);
			callbacksCopy.assign(protocolPGNCallbacks.begin(), protocolPGNCallbacks.end());
		}
		for (const auto &currentCallback : callbacksCopy)
		{
			if ((currentCallback.get_parameter_group_number() == currentMessage.get_identifier().get_parameter_group_number()) &&
			    is_registered(protocolPGNCallbacksMutex, protocolPGNCallbacks, currentCallback))
			{
				currentCallback.get_callback()(currentMessage, currentCallback.get_parent());
			}
		}
	}

	void CANNetworkManager::process_can_message_for_global_and_partner_callbacks(const CANMessage &message) const
	{
		std::shared_ptr<ControlFunction> messageDestination = message.get_destination_control_function();
		std::shared_ptr<ControlFunction> messageSource = message.get_source_control_function();
		const auto message_parameter_group_number = message.get_identifier().get_parameter_group_number();

		if (message.is_broadcast() &&
		    ((nullptr != messageSource) ||
		     ((static_cast<std::uint32_t>(CANLibParameterGroupNumber::ParameterGroupNumberRequest) == message_parameter_group_number) &&
		      (NULL_CAN_ADDRESS == message.get_identifier().get_source_address()))))
		{
			std::vector<ParameterGroupNumberCallbackData> callbacksCopy;

			{
				LOCK_GUARD(Mutex, globalPGNCallbacksMutex);
				callbacksCopy = globalParameterGroupNumberCallbacks;
			}

			// Message destined to global
			for (const auto &callback : callbacksCopy)
			{
				if (message_parameter_group_number == callback.get_parameter_group_number() &&
				    nullptr != callback.get_callback() &&
				    is_registered(globalPGNCallbacksMutex, globalParameterGroupNumberCallbacks, callback))
				{
					// We have a callback that matches this PGN
					callback.get_callback()(message, callback.get_parent());
				}
			}
		}
		else if ((messageDestination != nullptr) && (messageDestination->get_type() == ControlFunction::Type::Internal))
		{
			// Message is destined to us. A copy, as above: deactivate_control_function() erases from the
			// list under controlFunctionsMutex, possibly on another thread, while this loop walks it.
			std::list<std::shared_ptr<PartneredControlFunction>> partnersCopy;
			{
				LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
				partnersCopy = partneredControlFunctions;
			}
			for (const auto &partner : partnersCopy)
			{
				if ((nullptr != partner) &&
				    (partner->get_can_port() == message.get_can_port_index()) &&
				    (partner == messageSource))
				{
					// Message matches CAN port for a partnered control function
					partner->dispatch_parameter_group_number_callback(message);
				}
			}
		}
	}

	void CANNetworkManager::process_rx_messages()
	{
		std::shared_ptr<CANMessage> message = nullptr;
		const std::uint32_t maxMessages = configuration.get_max_number_of_received_messages_per_update();
		std::uint32_t processedMessages = 0;

		// We may miss a message without locking the mutex when checking if empty, but that's okay. It will be picked up on the next iteration
		while (((0 == maxMessages) || (processedMessages < maxMessages)) &&
		       receivedMessageQueue.pop(&message))
		{
			processedMessages++;
			update_address_table(*message);
			process_can_message_for_address_violations(*message);
			process_rx_message_for_address_claiming(*message);

			// Update Special Callbacks, like protocols and non-cf specific ones
			transportProtocols.at(message->get_can_port_index())->process_message(*message);
			extendedTransportProtocols.at(message->get_can_port_index())->process_message(*message);
			transportProtocolSniffers.at(message->get_can_port_index())->process_message(*message);
			fastPacketProtocol.at(message->get_can_port_index())->process_message(*message);
			heartBeatInterfaces.at(message->get_can_port_index())->process_rx_message(*message);
			process_protocol_pgn_callbacks(*message);
			process_any_control_function_pgn_callbacks(*message);

			// Update Others
			process_can_message_for_global_and_partner_callbacks(*message);
			process_sniffed_message_callbacks(*message);
		}
	}

	void CANNetworkManager::process_tx_messages()
	{
		std::shared_ptr<CANMessage> message = nullptr;

		// We may miss a message without locking the mutex when checking if empty, but that's okay. It will be picked up on the next iteration
		while (transmittedMessageQueue.pop(&message))
		{
			// Update listen-only callbacks
			messageTransmittedEventDispatcher.call(*message);
		}
	}

	void CANNetworkManager::prune_inactive_control_functions()
	{
		// ISO 11783-3 5.12.2: a CF expecting a response waits at least T3 (1.25 s) before giving up
		constexpr std::uint32_t ADDRESS_CLAIM_RESPONSE_TIMEOUT = 1250;
		// ISO 11783-5 requires a CF to answer a request for address claimed, but does not say that one
		// which stays silent has left the network, so one missed request is not enough to take it offline
		constexpr std::uint8_t MISSED_REQUESTS_BEFORE_OFFLINE = 2;

		std::vector<std::shared_ptr<ControlFunction>> offlineControlFunctions;
		std::vector<std::shared_ptr<PartneredControlFunction>> replacedPartners;
		{
			LOCK_GUARD(RecursiveMutex, controlFunctionsMutex);
			for (std::uint_fast8_t channelIndex = 0; channelIndex < CAN_PORT_MAXIMUM; channelIndex++)
			{
				auto &lastAddressClaimRequestTime = lastAddressClaimRequestTimestamp_ms[channelIndex];
				if ((0 != lastAddressClaimRequestTime) &&
				    (SystemTiming::time_expired_ms(lastAddressClaimRequestTime, ADDRESS_CLAIM_RESPONSE_TIMEOUT)))
				{
					std::vector<std::shared_ptr<PartneredControlFunction>> offlinePartners;
					for (auto &tableEntry : controlFunctionTable[channelIndex])
					{
						if ((nullptr == tableEntry) ||
						    (tableEntry->claimedAddressSinceLastAddressClaimRequest))
						{
							continue;
						}

						if ((tableEntry->missedAddressClaimRequests + 1) < MISSED_REQUESTS_BEFORE_OFFLINE)
						{
							tableEntry->missedAddressClaimRequests++;
							LOG_DEBUG("[NM]: Control function with address %u and NAME %s did not answer a request for address claim on channel %u.", tableEntry->get_address(), NAMEHexString(tableEntry->get_NAME().get_full_name()).c_str(), channelIndex);
							continue;
						}
						tableEntry->missedAddressClaimRequests = MISSED_REQUESTS_BEFORE_OFFLINE;

						auto controlFunction = tableEntry;
						if (ControlFunction::Type::Internal != controlFunction->get_type())
						{
							inactiveControlFunctions.push_back(controlFunction);
							LOG_INFO("[NM]: Control function with address %u and NAME %s is now offline on channel %u.", controlFunction->get_address(), NAMEHexString(controlFunction->get_NAME().get_full_name()).c_str(), channelIndex);
							tableEntry = nullptr;
							controlFunction->address = NULL_CAN_ADDRESS;

							if (ControlFunction::Type::Partnered == controlFunction->get_type())
							{
								offlinePartners.push_back(std::static_pointer_cast<PartneredControlFunction>(controlFunction));
							}
						}

						offlineControlFunctions.push_back(controlFunction);
					}
					lastAddressClaimRequestTime = 0;

					// A matching device may have claimed before the partner went offline, and then nothing asks it
					// to claim again. Now that the CFs that stayed online are known, the partner takes one over.
					for (const auto &partner : offlinePartners)
					{
						if (take_over_online_external_control_function(partner, channelIndex))
						{
							replacedPartners.push_back(partner);
						}
					}
				}
			}
		}

		for (const auto &controlFunction : offlineControlFunctions)
		{
			process_control_function_state_change_callback(controlFunction, ControlFunctionState::Offline);
		}
		for (const auto &partner : replacedPartners)
		{
			process_control_function_state_change_callback(partner, ControlFunctionState::Online);
		}
	}

	bool CANNetworkManager::take_over_online_external_control_function(std::shared_ptr<PartneredControlFunction> partner, std::uint8_t channelIndex)
	{
		for (auto &tableEntry : controlFunctionTable[channelIndex])
		{
			if ((nullptr != tableEntry) &&
			    (ControlFunction::Type::External == tableEntry->get_type()) &&
			    (partner->check_matches_name(tableEntry->get_NAME())))
			{
				LOG_INFO("[NM]: Offline partner %s replaced by %s at address %u on channel %u.",
				         NAMEHexString(partner->get_NAME().get_full_name()).c_str(),
				         NAMEHexString(tableEntry->get_NAME().get_full_name()).c_str(),
				         tableEntry->get_address(),
				         channelIndex);
				inactiveControlFunctions.remove(partner);
				partner->controlFunctionNAME = tableEntry->get_NAME();
				partner->address = tableEntry->get_address();
				// The partner replaces this CF in the table, so it keeps the CF's credit for its claims
				partner->claimedAddressSinceLastAddressClaimRequest = tableEntry->claimedAddressSinceLastAddressClaimRequest;
				partner->missedAddressClaimRequests = tableEntry->missedAddressClaimRequests;
				tableEntry->address = NULL_CAN_ADDRESS;
				tableEntry = partner;
				return true;
			}
		}
		return false;
	}

	bool CANNetworkManager::send_can_message_raw(std::uint32_t portIndex, std::uint8_t sourceAddress, std::uint8_t destAddress, std::uint32_t parameterGroupNumber, std::uint8_t priority, const void *data, std::uint32_t size) const
	{
		CANMessageFrame tempFrame = construct_frame(portIndex, sourceAddress, destAddress, parameterGroupNumber, priority, data, size);
		bool retVal = false;

		if ((DEFAULT_IDENTIFIER != tempFrame.identifier) &&
		    (portIndex < CAN_PORT_MAXIMUM))
		{
			retVal = send_can_message_frame_to_hardware(tempFrame);
		}
		return retVal;
	}

	void CANNetworkManager::protocol_message_callback(const CANMessage &message)
	{
		process_can_message_for_global_and_partner_callbacks(message);
		process_any_control_function_pgn_callbacks(message);
		process_rx_message_for_address_claiming(message);
		process_sniffed_message_callbacks(message);
	}

} // namespace isobus
