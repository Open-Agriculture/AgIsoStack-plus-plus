//================================================================================================
/// @file isobus_task_controller_client.cpp
///
/// @brief A class to manage a client connection to a ISOBUS field computer's task controller
/// @author Adrian Del Grosso
///
/// @copyright 2023 The Open-Agriculture Developers
//================================================================================================
#include "isobus/isobus/isobus_task_controller_client.hpp"

#include "isobus/isobus/can_general_parameter_group_numbers.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/isobus/isobus_standard_data_description_indices.hpp"
#include "isobus/utility/system_timing.hpp"
#include "isobus/utility/to_string.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdlib>
#include <cstring>
#include <limits>
#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
#include <thread>
#endif

namespace isobus
{
	constexpr std::uint8_t TASK_TOTALS_ACTIVE_BIT = 0x01; ///< In the status byte of the TC status message

	/// @brief Takes the oldest command off a queue and copies the callbacks for it under one lock, so that a callback registered while handling an earlier command sees this one.
	/// @param[in] mutex The mutex that guards the queue and the registry
	/// @param[in,out] queue The queue to take the command from
	/// @param[out] command The command that was taken off the queue
	/// @param[in] registry The list of registered callbacks
	/// @param[out] callbacks The copy of the registry
	/// @returns true if a command was taken, false if the queue was empty
	template<typename Queue, typename Container>
	static bool pop_queued_command(Mutex &mutex, Queue &queue, typename Queue::value_type &command, const Container &registry, Container &callbacks)
	{
		bool retVal = false;
		(void)mutex; // Unused when threads are disabled
		LOCK_GUARD(Mutex, mutex);
		if (!queue.empty())
		{
			command = queue.front();
			queue.pop_front();
			callbacks = registry;
			retVal = true;
		}
		return retVal;
	}

	/// @brief Finds the device object in a binary DDOP
	/// @param[in] binaryDDOP The DDOP, which does not have to be valid
	/// @returns The index of the device object, or the size of the DDOP if there is none or an object before it can't be read
	static std::uint32_t find_device_object(const CANDataSpan &binaryDDOP)
	{
		/// @brief The parts of an object's binary form that are needed to find its end
		struct ObjectLayout
		{
			std::array<std::uint8_t, 3> tableID; ///< The object's type
			std::uint8_t designatorLengthIndex; ///< Where the length of the designator is
			std::uint8_t bytesAfterDesignator; ///< The size of what follows the designator, without the list of references
			bool endsWithReferences; ///< If a list of object IDs follows, with their number in the two bytes before it
		};
		constexpr std::array<ObjectLayout, 4> OTHER_OBJECTS = { {
			{ { { 'D', 'E', 'T' } }, 6, 6, true },
			{ { { 'D', 'P', 'D' } }, 9, 2, false },
			{ { { 'D', 'P', 'T' } }, 11, 2, false },
			{ { { 'D', 'V', 'P' } }, 14, 0, false },
		} };
		constexpr std::array<std::uint8_t, 5> DEVICE_OBJECT_START = { 'D', 'V', 'C', 0, 0 }; // The table ID, then object ID 0
		const auto ddopSize = static_cast<std::uint32_t>(binaryDDOP.size());
		std::uint32_t objectStart = 0;
		std::uint32_t retVal = ddopSize;

		// Read object by object, because a designator and the number after it can look like the start of the device object.
		while ((ddopSize == retVal) && ((objectStart + DEVICE_OBJECT_START.size()) < ddopSize))
		{
			if (std::equal(DEVICE_OBJECT_START.begin(), DEVICE_OBJECT_START.end(), binaryDDOP.begin() + objectStart))
			{
				retVal = objectStart;
			}
			else
			{
				std::uint32_t nextObjectStart = ddopSize;

				for (const auto &layout : OTHER_OBJECTS)
				{
					const std::uint32_t designatorLengthIndex = objectStart + layout.designatorLengthIndex;

					if ((designatorLengthIndex < ddopSize) &&
					    std::equal(layout.tableID.begin(), layout.tableID.end(), binaryDDOP.begin() + objectStart))
					{
						nextObjectStart = designatorLengthIndex + 1 + binaryDDOP[designatorLengthIndex] + layout.bytesAfterDesignator;

						if (layout.endsWithReferences && (nextObjectStart <= ddopSize))
						{
							const std::uint32_t numberOfReferences = binaryDDOP[nextObjectStart - 2] | (static_cast<std::uint32_t>(binaryDDOP[nextObjectStart - 1]) << 8);
							nextObjectStart += 2 * numberOfReferences;
						}
					}
				}
				objectStart = nextObjectStart;
			}
		}
		return retVal;
	}

	/// @brief Finds the structure and localization labels of the device object in a binary DDOP
	/// @param[in] binaryDDOP The DDOP, which does not have to be valid
	/// @returns The index of the structure label, which the localization label follows, or the size of the DDOP if there is no readable device object
	static std::uint32_t find_device_labels(const CANDataSpan &binaryDDOP)
	{
		// We don't control the content of this DDOP, and have no assurances that the schema is even valid,
		// so every length is checked against what is left of the DDOP before it is used.
		constexpr std::uint8_t DESIGNATOR_LENGTH_INDEX = 5; // After the table ID and the object ID
		constexpr std::uint8_t CLIENT_NAME_LENGTH = 8;
		constexpr std::uint32_t LABEL_LENGTH = task_controller_object::DeviceObject::MAX_STRUCTURE_AND_LOCALIZATION_LABEL_LENGTH;
		const auto ddopSize = static_cast<std::uint32_t>(binaryDDOP.size());
		const std::uint32_t objectStart = find_device_object(binaryDDOP);
		std::uint32_t retVal = ddopSize;

		if (objectStart < ddopSize)
		{
			std::uint32_t index = objectStart + DESIGNATOR_LENGTH_INDEX;
			index += binaryDDOP[index] + 1; // Designator
			bool labelsFound = (index < ddopSize);

			if (labelsFound)
			{
				index += binaryDDOP[index] + CLIENT_NAME_LENGTH + 1; // Software version and client NAME
				labelsFound = (index < ddopSize);
			}

			if (labelsFound)
			{
				index += binaryDDOP[index] + 1; // Serial number

				if ((index + 2 * LABEL_LENGTH) <= ddopSize)
				{
					retVal = index;
				}
			}
		}
		return retVal;
	}

	/// @brief Finds which version's format a binary DDOP is in
	/// @details A version 4 device object has the length of the extended structure label, 0 to 32, after its labels.
	/// A version 3 pool ends there, or goes on with the table ID of the next object, which is a letter.
	/// @param[in] binaryDDOP The DDOP, which does not have to be valid
	/// @returns 3 or 4, and 4 if there is no readable device object
	static std::uint8_t find_binary_ddop_version(const CANDataSpan &binaryDDOP)
	{
		const auto ddopSize = static_cast<std::uint32_t>(binaryDDOP.size());
		const std::uint32_t labelsStart = find_device_labels(binaryDDOP);
		const auto extendedLabelStart = static_cast<std::uint32_t>(labelsStart + 2 * task_controller_object::DeviceObject::MAX_STRUCTURE_AND_LOCALIZATION_LABEL_LENGTH);
		auto retVal = TaskControllerClient::Version::SecondPublishedEdition;

		if ((labelsStart < ddopSize) &&
		    ((extendedLabelStart >= ddopSize) || (binaryDDOP[extendedLabelStart] > task_controller_object::DeviceObject::MAX_EXTENDED_STRUCTURE_LABEL_LENGTH)))
		{
			retVal = TaskControllerClient::Version::SecondEditionDraft;
		}
		return static_cast<std::uint8_t>(retVal);
	}

	/// @brief Generates the binary form of a pool for a version, without changing the pool
	/// @param[in] pool The pool
	/// @param[in] version The version to generate for. The pool's own level is used if this is higher.
	/// @param[out] binaryPool The generated bytes
	/// @returns true if the bytes were generated
	static bool generate_binary_ddop(DeviceDescriptorObjectPool &pool, std::uint8_t version, std::vector<std::uint8_t> &binaryPool)
	{
		const std::uint8_t poolVersion = pool.get_task_controller_compatibility_level();
		bool retVal = pool.generate_binary_object_pool(binaryPool);

		if (retVal && (find_binary_ddop_version(CANDataSpan(binaryPool.data(), binaryPool.size())) < poolVersion))
		{
			// The application turned the extended structure label off, but version 4 still needs its length
			const std::uint32_t labelsStart = find_device_labels(CANDataSpan(binaryPool.data(), binaryPool.size()));
			binaryPool.insert(binaryPool.begin() + labelsStart + 2 * task_controller_object::DeviceObject::MAX_STRUCTURE_AND_LOCALIZATION_LABEL_LENGTH, 0);
		}

		if (retVal && (version < poolVersion))
		{
			// Parsed back from the bytes, because a copy of the class would share the application's objects.
			DeviceDescriptorObjectPool loweredPool(poolVersion);
			retVal = loweredPool.deserialize_binary_object_pool(binaryPool);

			if (retVal)
			{
				loweredPool.set_task_controller_compatibility_level(version);
				retVal = loweredPool.generate_binary_object_pool(binaryPool);
			}
		}
		return retVal;
	}

#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
	/// @brief The client whose worker runs on this thread. Not get_id(): on ESP-IDF it aborts outside pthreads.
	static thread_local const TaskControllerClient *workerThreadOwner = nullptr;
#endif

	TaskControllerClient::TaskControllerClient(std::shared_ptr<PartneredControlFunction> partner, std::shared_ptr<InternalControlFunction> clientSource, std::shared_ptr<PartneredControlFunction> primaryVT) :
	  languageCommandInterface(clientSource, partner),
	  partnerControlFunction(partner),
	  myControlFunction(clientSource),
	  primaryVirtualTerminal(primaryVT)
	{
	}

	TaskControllerClient::~TaskControllerClient()
	{
		terminate();
	}

	void TaskControllerClient::initialize(bool spawnThread)
	{
		// You cannot use this interface without having valid control functions.
		assert(nullptr != myControlFunction);
		assert(nullptr != partnerControlFunction);

#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
		if (this == workerThreadOwner)
		{
			LOG_ERROR("[TC]: initialize() cannot be called from the client's own worker thread.");
			return;
		}
		LOCK_GUARD(Mutex, workerThreadMutex);
		if (shouldTerminate)
		{
			// Stopped after an error (request_termination()): the worker has been told to exit, and is
			// joined before a new one starts, so the old one cannot carry on beside it.
			join_worker_thread();
		}
#endif
		LOCK_GUARD(Mutex, runMutex);

		partnerControlFunction->add_parameter_group_number_callback(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData), store_rx_message, this);
		partnerControlFunction->add_parameter_group_number_callback(static_cast<std::uint32_t>(CANLibParameterGroupNumber::Acknowledge), store_rx_message, this);
		CANNetworkManager::CANNetwork.add_global_parameter_group_number_callback(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData), store_rx_message, this);

		if (!languageCommandInterface.get_initialized())
		{
			languageCommandInterface.initialize();
		}

		if (shouldTerminate)
		{
			shouldTerminate = false;
			initialized = false;
		}

		if (!initialized)
		{
			discard_rx_messages(); // An answer to the previous run must not stop this one
			shouldStayDisconnected = false;
#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
			if (spawnThread)
			{
				workerThread = new std::thread([this]() { worker_thread_function(); });
			}
#else
			(void)spawnThread;
#endif
			runNumber++;
			initialized = true;
		}
	}

	void TaskControllerClient::add_default_process_data_requested_callback(DefaultProcessDataRequestedCallback callback, void *parentPointer)
	{
		LOCK_GUARD(Mutex, clientMutex);

		DefaultProcessDataRequestCallbackInfo callbackData = { callback, parentPointer };
		defaultProcessDataRequestedCallbacks.push_back(callbackData);
	}

	void TaskControllerClient::add_request_value_callback(RequestValueCommandCallback callback, void *parentPointer)
	{
		LOCK_GUARD(Mutex, clientMutex);

		RequestValueCommandCallbackInfo callbackData = { callback, parentPointer };
		requestValueCallbacks.push_back(callbackData);
	}

	void TaskControllerClient::add_value_command_callback(ValueCommandCallback callback, void *parentPointer)
	{
		LOCK_GUARD(Mutex, clientMutex);

		ValueCommandCallbackInfo callbackData = { callback, parentPointer };
		valueCommandsCallbacks.push_back(callbackData);
	}

	void TaskControllerClient::remove_default_process_data_requested_callback(DefaultProcessDataRequestedCallback callback, void *parentPointer)
	{
		LOCK_GUARD(Mutex, clientMutex);

		DefaultProcessDataRequestCallbackInfo callbackData = { callback, parentPointer };
		auto callbackLocation = std::find(defaultProcessDataRequestedCallbacks.begin(), defaultProcessDataRequestedCallbacks.end(), callbackData);

		if (defaultProcessDataRequestedCallbacks.end() != callbackLocation)
		{
			defaultProcessDataRequestedCallbacks.erase(callbackLocation);
		}
	}

	void TaskControllerClient::remove_request_value_callback(RequestValueCommandCallback callback, void *parentPointer)
	{
		LOCK_GUARD(Mutex, clientMutex);

		RequestValueCommandCallbackInfo callbackData = { callback, parentPointer };
		auto callbackLocation = std::find(requestValueCallbacks.begin(), requestValueCallbacks.end(), callbackData);

		if (requestValueCallbacks.end() != callbackLocation)
		{
			requestValueCallbacks.erase(callbackLocation);
		}
	}

	void TaskControllerClient::remove_value_command_callback(ValueCommandCallback callback, void *parentPointer)
	{
		LOCK_GUARD(Mutex, clientMutex);

		ValueCommandCallbackInfo callbackData = { callback, parentPointer };
		auto callbackLocation = std::find(valueCommandsCallbacks.begin(), valueCommandsCallbacks.end(), callbackData);

		if (valueCommandsCallbacks.end() != callbackLocation)
		{
			valueCommandsCallbacks.erase(callbackLocation);
		}
	}

	void TaskControllerClient::configure(std::shared_ptr<DeviceDescriptorObjectPool> DDOP,
	                                     std::uint8_t maxNumberBoomsSupported,
	                                     std::uint8_t maxNumberSectionsSupported,
	                                     std::uint8_t maxNumberChannelsSupportedForPositionBasedControl,
	                                     bool reportToTCSupportsDocumentation,
	                                     bool reportToTCSupportsTCGEOWithoutPositionBasedControl,
	                                     bool reportToTCSupportsTCGEOWithPositionBasedControl,
	                                     bool reportToTCSupportsPeerControlAssignment,
	                                     bool reportToTCSupportsImplementSectionControl)
	{
		if (replace_ddop(StateMachineState::Disconnected, DDOPUploadType::ProgramaticallyGenerated, DDOP, nullptr, nullptr, 0))
		{
			set_common_config_items(maxNumberBoomsSupported,
			                        maxNumberSectionsSupported,
			                        maxNumberChannelsSupportedForPositionBasedControl,
			                        reportToTCSupportsDocumentation,
			                        reportToTCSupportsTCGEOWithoutPositionBasedControl,
			                        reportToTCSupportsTCGEOWithPositionBasedControl,
			                        reportToTCSupportsPeerControlAssignment,
			                        reportToTCSupportsImplementSectionControl);
		}
		else
		{
			// We don't want someone to erase our object pool or something while it is being used.
			LOG_ERROR("[TC]: Cannot reconfigure TC client while it is running!");
		}
	}

	void TaskControllerClient::configure(const std::uint8_t *binaryDDOP,
	                                     std::uint32_t DDOPSize,
	                                     std::uint8_t maxNumberBoomsSupported,
	                                     std::uint8_t maxNumberSectionsSupported,
	                                     std::uint8_t maxNumberChannelsSupportedForPositionBasedControl,
	                                     bool reportToTCSupportsDocumentation,
	                                     bool reportToTCSupportsTCGEOWithoutPositionBasedControl,
	                                     bool reportToTCSupportsTCGEOWithPositionBasedControl,
	                                     bool reportToTCSupportsPeerControlAssignment,
	                                     bool reportToTCSupportsImplementSectionControl)
	{
		if (replace_ddop(StateMachineState::Disconnected, DDOPUploadType::UserProvidedBinaryPointer, nullptr, nullptr, binaryDDOP, DDOPSize))
		{
			set_common_config_items(maxNumberBoomsSupported,
			                        maxNumberSectionsSupported,
			                        maxNumberChannelsSupportedForPositionBasedControl,
			                        reportToTCSupportsDocumentation,
			                        reportToTCSupportsTCGEOWithoutPositionBasedControl,
			                        reportToTCSupportsTCGEOWithPositionBasedControl,
			                        reportToTCSupportsPeerControlAssignment,
			                        reportToTCSupportsImplementSectionControl);
		}
		else
		{
			// We don't want someone to erase our object pool or something while it is being used.
			LOG_ERROR("[TC]: Cannot reconfigure TC client while it is running!");
		}
	}

	void TaskControllerClient::configure(std::shared_ptr<std::vector<std::uint8_t>> binaryDDOP,
	                                     std::uint8_t maxNumberBoomsSupported,
	                                     std::uint8_t maxNumberSectionsSupported,
	                                     std::uint8_t maxNumberChannelsSupportedForPositionBasedControl,
	                                     bool reportToTCSupportsDocumentation,
	                                     bool reportToTCSupportsTCGEOWithoutPositionBasedControl,
	                                     bool reportToTCSupportsTCGEOWithPositionBasedControl,
	                                     bool reportToTCSupportsPeerControlAssignment,
	                                     bool reportToTCSupportsImplementSectionControl)
	{
		if (replace_ddop(StateMachineState::Disconnected, DDOPUploadType::UserProvidedVector, nullptr, binaryDDOP, nullptr, 0))
		{
			set_common_config_items(maxNumberBoomsSupported,
			                        maxNumberSectionsSupported,
			                        maxNumberChannelsSupportedForPositionBasedControl,
			                        reportToTCSupportsDocumentation,
			                        reportToTCSupportsTCGEOWithoutPositionBasedControl,
			                        reportToTCSupportsTCGEOWithPositionBasedControl,
			                        reportToTCSupportsPeerControlAssignment,
			                        reportToTCSupportsImplementSectionControl);
		}
		else
		{
			// We don't want someone to erase our object pool or something while it is being used.
			LOG_ERROR("[TC]: Cannot reconfigure TC client while it is running!");
		}
	}

	void TaskControllerClient::restart()
	{
		if (initialized)
		{
			LOCK_GUARD(Mutex, clientMutex);
			shouldStayDisconnected = false;
			stateChangedByApplication = true;
			change_state(StateMachineState::Disconnected);
		}
	}

	bool TaskControllerClient::deactivate()
	{
		bool retVal = false;
		if (initialized && (!shouldTerminate))
		{
			LOCK_GUARD(Mutex, clientMutex);
			if (!shouldStayDisconnected)
			{
				retVal = (StateMachineState::Connected == currentState);
				shouldStayDisconnected = true;
				stateChangedByApplication = true;
				change_state(retVal ? StateMachineState::DeactivateObjectPool : StateMachineState::Disconnected);
				clear_queues();
			}
		}
		return retVal;
	}

	void TaskControllerClient::terminate()
	{
#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
		if (this == workerThreadOwner)
		{
			// From the worker itself (a callback it runs). It cannot join itself, nor wait for
			// workerThreadMutex, which an owner joining it may hold. It exits after this update, and the
			// owner's terminate() or initialize(), or the destructor, joins it.
			request_termination(runNumber);
			return;
		}
		// Held through the whole call, so a second caller waits until the first has finished: it cannot
		// return to an owner that destroys the client while the first is still inside.
		LOCK_GUARD(Mutex, workerThreadMutex);
#endif
		{
			LOCK_GUARD(Mutex, runMutex);
			if (initialized)
			{
				remove_callbacks();
				shouldTerminate = true;
				runNumber++;
			}
		}
#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
		// Also a worker that stopped after an error, while initialized stays set.
		join_worker_thread();
#endif
	}

	void TaskControllerClient::request_termination(std::uint32_t run)
	{
		LOCK_GUARD(Mutex, runMutex);
		if (initialized && (!shouldTerminate) && (run == runNumber))
		{
			remove_callbacks();
			shouldTerminate = true;
		}
	}

	void TaskControllerClient::remove_callbacks()
	{
		if (nullptr != partnerControlFunction)
		{
			partnerControlFunction->remove_parameter_group_number_callback(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData), store_rx_message, this);
			partnerControlFunction->remove_parameter_group_number_callback(static_cast<std::uint32_t>(CANLibParameterGroupNumber::Acknowledge), store_rx_message, this);
			CANNetworkManager::CANNetwork.remove_global_parameter_group_number_callback(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData), store_rx_message, this);
		}
	}

	std::uint32_t TaskControllerClient::get_run_number() const
	{
		return runNumber;
	}

	bool TaskControllerClient::get_termination_requested() const
	{
		return shouldTerminate;
	}

#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
	void TaskControllerClient::join_worker_thread()
	{
		std::thread *thread = workerThread.exchange(nullptr);
		if (nullptr != thread)
		{
			thread->join();
			delete thread;
		}
	}
#endif

	std::shared_ptr<InternalControlFunction> TaskControllerClient::get_internal_control_function() const
	{
		return myControlFunction;
	}

	std::shared_ptr<PartneredControlFunction> TaskControllerClient::get_partner_control_function() const
	{
		return partnerControlFunction;
	}

	std::uint8_t TaskControllerClient::get_number_booms_supported() const
	{
		return numberBoomsSupported;
	}

	std::uint8_t TaskControllerClient::get_number_sections_supported() const
	{
		return numberSectionsSupported;
	}

	std::uint8_t TaskControllerClient::get_number_channels_supported_for_position_based_control() const
	{
		return numberChannelsSupportedForPositionBasedControl;
	}

	bool TaskControllerClient::get_supports_documentation() const
	{
		return supportsDocumentation;
	}

	bool TaskControllerClient::get_supports_tcgeo_without_position_based_control() const
	{
		return supportsTCGEOWithoutPositionBasedControl;
	}

	bool TaskControllerClient::get_supports_tcgeo_with_position_based_control() const
	{
		return supportsTCGEOWithPositionBasedControl;
	}

	bool TaskControllerClient::get_supports_peer_control_assignment() const
	{
		return supportsPeerControlAssignment;
	}

	bool TaskControllerClient::get_supports_implement_section_control() const
	{
		return supportsImplementSectionControl;
	}

	bool TaskControllerClient::get_is_initialized() const
	{
		return initialized;
	}

	bool TaskControllerClient::get_is_connected() const
	{
		return (StateMachineState::Connected == currentState);
	}

	bool TaskControllerClient::get_is_task_active() const
	{
		return (get_is_connected() && (0 != (TASK_TOTALS_ACTIVE_BIT & tcStatusBitfield)));
	}

	bool TaskControllerClient::reupload_device_descriptor_object_pool(std::shared_ptr<std::vector<std::uint8_t>> binaryDDOP)
	{
		assert((nullptr == binaryDDOP) || (!binaryDDOP->empty()) || (StateMachineState::Connected != get_state()));
		const bool retVal = replace_ddop(StateMachineState::Connected, DDOPUploadType::UserProvidedVector, nullptr, binaryDDOP, nullptr, 0);

		if (retVal)
		{
			LOG_INFO("[TC]: Requested to change the DDOP. Object pool will be deactivated for a little while.");
		}
		return retVal;
	}

	bool TaskControllerClient::reupload_device_descriptor_object_pool(std::uint8_t const *binaryDDOP, std::uint32_t DDOPSize)
	{
		const bool retVal = replace_ddop(StateMachineState::Connected, DDOPUploadType::UserProvidedBinaryPointer, nullptr, nullptr, binaryDDOP, DDOPSize);

		if (retVal)
		{
			LOG_INFO("[TC]: Requested to change the DDOP. Object pool will be deactivated for a little while.");
		}
		return retVal;
	}

	bool TaskControllerClient::reupload_device_descriptor_object_pool(std::shared_ptr<DeviceDescriptorObjectPool> DDOP)
	{
		const bool retVal = replace_ddop(StateMachineState::Connected, DDOPUploadType::ProgramaticallyGenerated, DDOP, nullptr, nullptr, 0);

		if (retVal)
		{
			LOG_INFO("[TC]: Requested to change the DDOP. Object pool will be deactivated for a little while.");
		}
		return retVal;
	}

	EventDispatcher<TaskControllerClient::ObjectPoolUploadResult> &TaskControllerClient::get_object_pool_upload_result_event_dispatcher()
	{
		return objectPoolUploadResultEventDispatcher;
	}

	void TaskControllerClient::set_distance(std::uint32_t distance)
	{
		LOCK_GUARD(Mutex, clientMutex);
		if (distance != totalMachineDistance)
		{
			totalMachineDistance = distance;

			// Check all defined distance triggers to see if we need to send a value to the TC
			for (auto &distanceTrigger : measurementDistanceIntervalCommands)
			{
				const auto lastDistance = static_cast<std::uint32_t>(distanceTrigger.lastValue);
				const std::uint32_t distanceDriven = totalMachineDistance - lastDistance; // Also right when the distance wraps
				const bool movedBack = (totalMachineDistance < lastDistance) && (distanceDriven > static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max()));

				if (!movedBack && (distanceDriven >= static_cast<std::uint32_t>(distanceTrigger.processDataValue)))
				{
					distanceTrigger.initialValuePending = true;
					distanceTrigger.lastValue = static_cast<std::int32_t>(totalMachineDistance);
				}
			}
		}
	}

	void TaskControllerClient::set_max_rx_queue_size(std::uint32_t sizeInBytes)
	{
		LOCK_GUARD(Mutex, rxMessageQueueMutex);
		maxRxMessageQueueSize_bytes = sizeInBytes;
	}

	void TaskControllerClient::update()
	{
		const std::uint32_t run = runNumber; // An error found below stops this run only (request_termination())

		{
			LOCK_GUARD(Mutex, clientMutex);
			if (ddopReplaced)
			{
				generatedBinaryDDOP.clear();
				ddopStructureLabel.clear();
				ddopLocalizationLabel.fill(0x00);
				ddopReplaced = false;
			}
		}
		process_rx_messages();

		if (shouldProcessAllDefaultProcessDataRequests)
		{
			shouldProcessAllDefaultProcessDataRequests = false;

			bool hasDefaultData = false;
			std::vector<DefaultProcessDataRequestCallbackInfo> defaultCallbacks;
			std::shared_ptr<DeviceDescriptorObjectPool> pool;
			std::shared_ptr<std::vector<std::uint8_t>> vectorDDOP;
			{
				LOCK_GUARD(Mutex, clientMutex);
				defaultCallbacks = defaultProcessDataRequestedCallbacks;

				if (DDOPUploadType::ProgramaticallyGenerated == ddopUploadMode)
				{
					pool = clientDDOP;
				}
				else if (nullptr != userSuppliedBinaryDDOP)
				{
					vectorDDOP = std::make_shared<std::vector<std::uint8_t>>(userSuppliedBinaryDDOP, userSuppliedBinaryDDOP + userSuppliedBinaryDDOPSize_bytes); // The application can replace and free its array meanwhile
				}
				else
				{
					vectorDDOP = userSuppliedVectorDDOP;
				}
			}

			if (nullptr == pool)
			{
				// Need to parse the DDOP to know what the default process data is. This could fail if the DDOP is invalid
				// so if it fails, you need to check your DDOP for issues and the log for [DDOP] events!
				if (nullptr != vectorDDOP)
				{
					auto parsedPool = std::make_shared<DeviceDescriptorObjectPool>(find_binary_ddop_version(CANDataSpan(vectorDDOP->data(), vectorDDOP->size())));

					if (parsedPool->deserialize_binary_object_pool(vectorDDOP->data(), static_cast<std::uint32_t>(vectorDDOP->size()), myControlFunction->get_NAME()))
					{
						pool = parsedPool;
					}
				}

				if (nullptr == pool)
				{
					LOG_ERROR("[TC]: Cannot proceed with default process data request without a valid DDOP. Check log for [DDOP] events and fix any logged issues in your DDOP.");
				}
			}

			if (nullptr != pool)
			{
				for (std::size_t i = 0; i < pool->size(); i++)
				{
					auto object = pool->get_object_by_index(i);

					// Find every element, then find every DPD under it. For every DPD, check if it is a member of the default set
					// If it is, then we need to query for the trigger settings and send the initial value to the TC.

					if (task_controller_object::ObjectTypes::DeviceElement == object->get_object_type())
					{
						auto deviceElement = std::static_pointer_cast<task_controller_object::DeviceElementObject>(object);

						for (std::size_t j = 0; j < deviceElement->get_number_child_objects(); j++)
						{
							std::uint16_t childID = deviceElement->get_child_object_id(j);
							auto childObject = pool->get_object_by_id(childID);

							if ((nullptr != childObject) &&
							    (task_controller_object::ObjectTypes::DeviceProcessData == childObject->get_object_type()))
							{
								auto processData = std::static_pointer_cast<task_controller_object::DeviceProcessDataObject>(childObject);
								DefaultProcessDataSettings settings;

								if (0 == (processData->get_properties_bitfield() & static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::PropertiesBit::MemberOfDefaultSet)))
								{
									continue;
								}

								for (const auto &callback : defaultCallbacks)
								{
									if (is_registered(clientMutex, defaultProcessDataRequestedCallbacks, callback) &&
									    callback.callback(deviceElement->get_element_number(), processData->get_ddi(), settings, callback.parent))
									{
										populate_any_triggers_from_settings(processData, deviceElement->get_element_number(), processData->get_ddi(), settings);
										hasDefaultData = true;
										break;
									}
								}
							}
						}
					}
				}
			}

			if (!hasDefaultData)
			{
				refuse_default_process_data_request(0);
			}
		}

		bool stateChanged = false;
		StateMachineState state = StateMachineState::Disconnected;
		{
			LOCK_GUARD(Mutex, clientMutex);
			stateChanged = stateChangedByApplication.exchange(false); // From here on every decision is made on the state it left
			state = currentState;
		}
		if (stateChanged)
		{
			discard_rx_messages(); // They were meant for the connection that has just ended
		}

		switch (state)
		{
			case StateMachineState::Disconnected:
			{
				clear_measurements();
				enableStatusMessage = false;
				shouldReuploadAfterDDOPDeletion = false;
				reportedDDOPVersion = 0;

				// A client that has stopped waits here, the only state in which configure() takes another pool
				if ((!shouldTerminate) && (!shouldStayDisconnected) && get_was_ddop_supplied())
				{
					set_state(StateMachineState::WaitForStartUpDelay);
				}
			}
			break;

			case StateMachineState::WaitForStartUpDelay:
			{
				if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, SIX_SECOND_TIMEOUT_MS))
				{
					// Whatever arrived after the last connection ended belongs to it, not to the next one
					clear_measurements();
					{
						LOCK_GUARD(Mutex, clientMutex);
						clear_queues();
					}
					LOG_DEBUG("[TC]: Startup delay complete, waiting for TC server status message.");
					set_state(StateMachineState::WaitForServerStatusMessage);
				}
			}
			break;

			case StateMachineState::SendWorkingSetMaster:
			{
				if (send_working_set_master())
				{
					set_state(StateMachineState::SendStatusMessage);
				}
				else if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout sending working set master message. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::SendStatusMessage:
			{
				// Start sending the status message
				if (send_status())
				{
					enableStatusMessage = true;
					statusMessageTimestamp_ms = SystemTiming::get_timestamp_ms();
					statusMessageSentTimestamp_ms = statusMessageTimestamp_ms;
					set_state(StateMachineState::RequestVersion);
				}
				else if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout sending first status message. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::RequestVersion:
			{
				if (send_version_request())
				{
					set_state(StateMachineState::WaitForRequestVersionResponse);
				}
				else if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout sending version request message. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::WaitForRequestVersionResponse:
			{
				if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout waiting for version request response. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::WaitForRequestVersionFromServer:
			{
				if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, SIX_SECOND_TIMEOUT_MS))
				{
					LOG_WARNING("[TC]: Timeout waiting for version request from TC. This is not required, so proceeding anways.");
					select_language_command_partner();
					set_state(StateMachineState::RequestLanguage);
				}
			}
			break;

			case StateMachineState::SendRequestVersionResponse:
			{
				if (send_request_version_response())
				{
					reportedDDOPVersion = get_ddop_version();
					select_language_command_partner();
					set_state(StateMachineState::RequestLanguage);
				}
				else if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout sending version request response. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::RequestLanguage:
			{
				if (languageCommandInterface.send_request_language_command())
				{
					set_state(StateMachineState::WaitForLanguageResponse);
					languageCommandWaitingTimestamp_ms = SystemTiming::get_timestamp_ms();
				}
				else if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, SIX_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout trying to send request for language command message. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::WaitForLanguageResponse:
			{
				if ((SystemTiming::get_time_elapsed_ms(languageCommandInterface.get_language_command_timestamp()) < TWO_SECOND_TIMEOUT_MS) &&
				    ("" != languageCommandInterface.get_language_code()))
				{
					set_state(StateMachineState::ProcessDDOP);
				}
				else if (SystemTiming::time_expired_ms(languageCommandWaitingTimestamp_ms, SIX_SECOND_TIMEOUT_MS))
				{
					LOG_WARNING("[TC]: Timeout waiting for language response. Moving on to processing the DDOP anyways.");
					set_state(StateMachineState::ProcessDDOP);
				}
				else if ((SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS)) &&
				         (nullptr != languageCommandInterface.get_partner()))
				{
					LOG_WARNING("[TC]: No response to our request for the language command data, which is unusual.");

					if (nullptr != primaryVirtualTerminal)
					{
						LOG_WARNING("[TC]: Falling back to VT for language data.");
						languageCommandInterface.set_partner(primaryVirtualTerminal);
						languageCommandInterface.send_request_language_command();
						stateMachineTimestamp_ms = SystemTiming::get_timestamp_ms();
					}
					else
					{
						LOG_WARNING("[TC]: Since no VT was specified, falling back to a global request for language data.");
						languageCommandInterface.set_partner(nullptr);
						languageCommandInterface.send_request_language_command();
						stateMachineTimestamp_ms = SystemTiming::get_timestamp_ms();
					}
				}
			}
			break;

			case StateMachineState::ProcessDDOP:
			{
				bool poolProcessed = false;
				std::shared_ptr<DeviceDescriptorObjectPool> pool;
				{
					LOCK_GUARD(Mutex, clientMutex);
					if (DDOPUploadType::ProgramaticallyGenerated == ddopUploadMode)
					{
						pool = clientDDOP;
					}
				}

				if (!get_was_ddop_supplied())
				{
					LOG_ERROR("[TC]: Cannot proceed with connection to TC because the DDOP is null or empty. TC client will now terminate.");
					request_termination(run);
				}
				else if (nullptr != pool)
				{
					assert(0 != pool->size()); // Need to have a valid object pool!

					const std::uint8_t ddopVersion = std::min(serverVersion.load(), pool->get_task_controller_compatibility_level());
					const bool isNewPool = generatedBinaryDDOP.empty();

					if (isNewPool || (ddopVersion != generatedDDOPVersion))
					{
						std::vector<std::uint8_t> binaryPool;

						if (ddopVersion < pool->get_task_controller_compatibility_level())
						{
							LOG_INFO("[TC]: DDOP will be generated using the server's version instead of the specified version. New version: " +
							         isobus::to_string(static_cast<int>(serverVersion)));
						}

						if (generate_binary_ddop(*pool, ddopVersion, binaryPool))
						{
							{
								LOCK_GUARD(Mutex, clientMutex);
								generatedBinaryDDOP.swap(binaryPool);
								generatedDDOPVersion = ddopVersion;
							}
							process_labels_from_ddop();
							LOG_DEBUG("[TC]: DDOP Generated, size: " + isobus::to_string(static_cast<int>(generatedBinaryDDOP.size())));

							if (isNewPool && (!previousStructureLabel.empty()) && (ddopStructureLabel == previousStructureLabel))
							{
								LOG_ERROR("[TC]: You didn't properly update your new DDOP's structure label. ISO11783-10 states that an update to an object pool must include an updated structure label.");
							}
							previousStructureLabel = ddopStructureLabel;
							poolProcessed = true;
						}
						else
						{
							LOG_ERROR("[TC]: Cannot proceed with connection to TC due to invalid DDOP. Check log for [DDOP] events. TC client will now terminate.");
							request_termination(run);
						}
					}
					else
					{
						LOG_DEBUG("[TC]: Using previously generated DDOP binary");
						poolProcessed = true;
					}
				}
				else
				{
					if ((ddopLocalizationLabel == std::array<std::uint8_t, 7>{}) ||
					    (ddopStructureLabel.empty()))
					{
						LOG_DEBUG("[TC]: Beginning a search of pre-serialized DDOP for device structure and localization labels.");
						process_labels_from_ddop();

						if ((ddopLocalizationLabel == std::array<std::uint8_t, 7>{}) ||
						    (ddopStructureLabel.empty()))
						{
							LOG_ERROR("[TC]: Failed to parse the DDOP. Ensure you provided a valid device object. TC client will now terminate.");
							request_termination(run);
						}
						else
						{
							poolProcessed = true;
						}
					}
					else
					{
						LOG_DEBUG("[TC]: Reusing previously located device labels.");
						poolProcessed = true;
					}

					const std::uint8_t ddopVersion = get_ddop_version();
					if (poolProcessed && (serverVersion < ddopVersion))
					{
						LOG_ERROR("[TC]: The supplied DDOP is in version " + isobus::to_string(static_cast<int>(ddopVersion)) +
						          " format, but the TC only supports version " + isobus::to_string(static_cast<int>(serverVersion)) +
						          ". It is uploaded unchanged, and the TC may refuse it.");
					}
				}

				if (poolProcessed)
				{
					if ((0 != reportedDDOPVersion) && (get_ddop_version() != reportedDDOPVersion))
					{
						LOG_INFO("[TC]: The new DDOP is in another version than the one reported to the TC. Reconnecting to report it.");
						set_state(StateMachineState::Disconnected);
					}
					else
					{
						// A replaced pool goes straight to the upload, because the TC deleted the old one already
						set_state(shouldReuploadAfterDDOPDeletion ? StateMachineState::SendRequestTransferObjectPool : StateMachineState::RequestStructureLabel);
						shouldReuploadAfterDDOPDeletion = false;
					}
				}
				else
				{
					set_state(StateMachineState::Disconnected); // So that the application can configure another pool

					ObjectPoolUploadResult result;
					result.outcome = ObjectPoolUploadResult::Outcome::InvalidPool;
					objectPoolUploadResultEventDispatcher.call(result);
				}
			}
			break;

			case StateMachineState::RequestStructureLabel:
			{
				if (send_request_structure_label())
				{
					set_state(StateMachineState::WaitForStructureLabelResponse);
				}
				else if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout trying to send request for TC structure label. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::WaitForStructureLabelResponse:
			{
				if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout waiting for TC structure label. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::RequestLocalizationLabel:
			{
				if (send_request_localization_label())
				{
					set_state(StateMachineState::WaitForLocalizationLabelResponse);
				}
				else if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout trying to send request for TC localization label. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::WaitForLocalizationLabelResponse:
			{
				if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout waiting for TC localization label. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::SendDeleteObjectPool:
			{
				if (send_delete_object_pool())
				{
					set_state(StateMachineState::WaitForDeleteObjectPoolResponse);
				}
				else if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout trying to send delete object pool message. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::WaitForDeleteObjectPoolResponse:
			{
				if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout waiting for delete object pool response. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::SendRequestTransferObjectPool:
			{
				if (send_request_object_pool_transfer())
				{
					set_state(StateMachineState::WaitForRequestTransferObjectPoolResponse);
				}
				else if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout trying to send request to transfer object pool. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::WaitForRequestTransferObjectPoolResponse:
			{
				if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout waiting for request transfer object pool response. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::BeginTransferDDOP:
			{
				bool transmitSuccessful = false;
				const std::uint32_t dataLength = get_binary_ddop_size() + 1; // Account for Mux byte

				// Never with clientMutex held: this can already send the first packets, and the upload callback takes it
				transmitSuccessful = CANNetworkManager::CANNetwork.send_can_message(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData),
				                                                                    nullptr,
				                                                                    dataLength,
				                                                                    myControlFunction,
				                                                                    partnerControlFunction,
				                                                                    CANIdentifier::CANPriority::PriorityLowest7,
				                                                                    process_tx_callback,
				                                                                    this,
				                                                                    process_internal_object_pool_upload_callback);
				if (transmitSuccessful)
				{
					set_state(StateMachineState::WaitForDDOPTransfer);
				}
				else if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout trying to begin the object pool upload. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::WaitForDDOPTransfer:
			case StateMachineState::WaitForServerStatusMessage:
			{
				// Waiting...
			}
			break;

			case StateMachineState::WaitForObjectPoolTransferResponse:
			{
				if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout waiting for object pool transfer response. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::SendObjectPoolActivate:
			{
				if (send_object_pool_activate())
				{
					set_state(StateMachineState::WaitForObjectPoolActivateResponse);
				}
				else if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout trying to activate object pool. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::WaitForObjectPoolActivateResponse:
			{
				if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout waiting for activate object pool response. Resetting client connection.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::Connected:
			{
				if (SystemTiming::time_expired_ms(serverStatusMessageTimestamp_ms, SIX_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Server Status Message Timeout. The TC may be offline.");
					set_state(StateMachineState::Disconnected);
				}
				else
				{
					process_queued_commands();
					process_queued_threshold_commands();
				}
			}
			break;

			case StateMachineState::DeactivateObjectPool:
			{
				clear_measurements();

				if (send_object_pool_deactivate())
				{
					set_state(StateMachineState::WaitForObjectPoolDeactivateResponse);
				}
				else if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					LOG_ERROR("[TC]: Timeout sending object pool deactivate.");
					set_state(StateMachineState::Disconnected);
				}
			}
			break;

			case StateMachineState::WaitForObjectPoolDeactivateResponse:
			{
				if (SystemTiming::time_expired_ms(stateMachineTimestamp_ms, TWO_SECOND_TIMEOUT_MS))
				{
					if (shouldReuploadAfterDDOPDeletion)
					{
						LOG_WARNING("[TC]: Timeout waiting for deactivate object pool response. This is unusual, but we're just going to reconnect anyways.");
						shouldReuploadAfterDDOPDeletion = false;
						set_state(StateMachineState::ProcessDDOP);
					}
					else
					{
						LOG_WARNING("[TC]: Timeout waiting for deactivate object pool response.");
						set_state(StateMachineState::Disconnected);
					}
				}
			}
			break;

			default:
			{
				assert(false); // Unknown state? File a bug on GitHub if you see this happen.
			}
			break;
		}

		// At least 200 ms between two status messages, also when the last one was sent late (ISO 11783-10:2015 B.8.2)
		if ((enableStatusMessage) &&
		    (SystemTiming::time_expired_ms(statusMessageTimestamp_ms, TWO_SECOND_TIMEOUT_MS)) &&
		    (SystemTiming::time_expired_ms(statusMessageSentTimestamp_ms, MIN_STATUS_MESSAGE_INTERVAL_MS)) &&
		    (send_status()))
		{
			statusMessageSentTimestamp_ms = SystemTiming::get_timestamp_ms();
			// On a fixed grid, so the period does not grow by the latency of each update() call
			statusMessageTimestamp_ms = SystemTiming::get_next_period_start_ms(statusMessageTimestamp_ms, TWO_SECOND_TIMEOUT_MS);
		}
	}

	bool TaskControllerClient::DefaultProcessDataRequestCallbackInfo::operator==(const DefaultProcessDataRequestCallbackInfo &obj) const
	{
		return ((obj.callback == this->callback) && (obj.parent == this->parent));
	}

	bool TaskControllerClient::ProcessDataCallbackInfo::operator==(const ProcessDataCallbackInfo &obj) const
	{
		return ((obj.ddi == this->ddi) && (obj.elementNumber == this->elementNumber));
	}

	bool TaskControllerClient::RequestValueCommandCallbackInfo::operator==(const RequestValueCommandCallbackInfo &obj) const
	{
		return (obj.callback == this->callback) && (obj.parent == this->parent);
	}

	bool TaskControllerClient::ValueCommandCallbackInfo::operator==(const ValueCommandCallbackInfo &obj) const
	{
		return (obj.callback == this->callback) && (obj.parent == this->parent);
	}

	void TaskControllerClient::set_measurement(ProcessDataCommands command, const ProcessDataCallbackInfo &info, bool isFromTC)
	{
		std::list<ProcessDataCallbackInfo> *measurements = &measurementTimeIntervalCommands;
		std::int32_t stopValue = 0;

		switch (command)
		{
			case ProcessDataCommands::MeasurementDistanceInterval:
			{
				measurements = &measurementDistanceIntervalCommands;
			}
			break;

			case ProcessDataCommands::MeasurementMinimumWithinThreshold:
			{
				measurements = &measurementMinimumThresholdCommands;
				stopValue = std::numeric_limits<std::int32_t>::max();
			}
			break;

			case ProcessDataCommands::MeasurementMaximumWithinThreshold:
			{
				measurements = &measurementMaximumThresholdCommands;
				stopValue = -std::numeric_limits<std::int32_t>::max();
			}
			break;

			case ProcessDataCommands::MeasurementChangeThreshold:
			{
				measurements = &measurementOnChangeThresholdCommands;
			}
			break;

			default:
				break;
		}

		{
			LOCK_GUARD(Mutex, clientMutex);
			measurements->remove(info);
			if (ProcessDataCommands::MeasurementDistanceInterval == command)
			{
				// A value that could not be sent waits here, only those of a distance interval are marked as pending
				queuedValueRequests.remove_if([&info](const ProcessDataCallbackInfo &request) { return request.initialValuePending && (request == info); });
			}
			if (stopValue != info.processDataValue)
			{
				measurements->push_back(info);

				if (isFromTC && (ProcessDataCommands::MeasurementDistanceInterval == command))
				{
					measurements->back().lastValue = static_cast<std::int32_t>(totalMachineDistance);
				}
			}
		}

		LOG_DEBUG("[TC]: Measurement %s. Command: %d, element: %d, DDI: %d, value: %d",
		          (stopValue != info.processDataValue) ? "started or changed" : "stopped",
		          static_cast<int>(command),
		          static_cast<int>(info.elementNumber),
		          static_cast<int>(info.ddi),
		          static_cast<int>(info.processDataValue));
	}

	void TaskControllerClient::send_or_queue_pdack(std::uint16_t elementNumber, std::uint16_t ddi, ProcessDataCommands command, std::uint8_t errorCodes)
	{
		bool othersWaiting = false;
		{
			LOCK_GUARD(Mutex, clientMutex);
			othersWaiting = !pendingAcknowledgements.empty();
		}

		if (othersWaiting || !send_pdack(elementNumber, ddi, command, errorCodes))
		{
			LOCK_GUARD(Mutex, clientMutex);
			if (StateMachineState::Connected == currentState)
			{
				pendingAcknowledgements.push_back({ elementNumber, ddi, command, errorCodes });
			}
		}
	}

	void TaskControllerClient::process_measurement_command(ProcessDataCommands command, ProcessDataCallbackInfo &info)
	{
		if (StateMachineState::Connected != currentState)
		{
			return;
		}

		const bool isVersion4 = (get_connection_version() >= static_cast<std::uint8_t>(Version::SecondPublishedEdition));
		const std::uint8_t errorCodes = get_measurement_error_codes(command, info);

		if (isVersion4 || (0 != errorCodes))
		{
			send_or_queue_pdack(info.elementNumber, info.ddi, command, errorCodes);
		}

		if (0 == errorCodes)
		{
			info.initialValuePending = isVersion4;

			if (ProcessDataCommands::MeasurementTimeInterval == command)
			{
				info.lastValue = static_cast<std::int32_t>(SystemTiming::get_timestamp_ms());
			}
			set_measurement(command, info, true);
		}
	}

	std::uint8_t TaskControllerClient::get_measurement_error_codes(ProcessDataCommands command, const ProcessDataCallbackInfo &info) const
	{
		auto triggerMethod = static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::ThresholdLimits);

		if (ProcessDataCommands::MeasurementTimeInterval == command)
		{
			triggerMethod = static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::TimeInterval);
		}
		else if (ProcessDataCommands::MeasurementDistanceInterval == command)
		{
			triggerMethod = static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::DistanceInterval);
		}
		else if (ProcessDataCommands::MeasurementChangeThreshold == command)
		{
			triggerMethod = static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::OnChange);
		}

		// Intervals are compared unsigned, so a negative one can't be honoured
		if (((ProcessDataCommands::MeasurementTimeInterval == command) || (ProcessDataCommands::MeasurementDistanceInterval == command)) &&
		    (info.processDataValue < 0))
		{
			return static_cast<std::uint8_t>(ProcessDataErrorCodes::InvalidOrUnsupportedIntervalOrThreshold);
		}

		std::uint8_t retVal = 0;
		const auto processData = find_process_data(info.elementNumber, info.ddi, retVal);

		if ((nullptr != processData) && (0 == (processData->get_trigger_methods_bitfield() & triggerMethod)))
		{
			retVal = static_cast<std::uint8_t>(ProcessDataErrorCodes::TriggerMethodNotSupported);
		}
		return retVal;
	}

	std::uint8_t TaskControllerClient::get_value_error_codes(ProcessDataCommands command, const ProcessDataCallbackInfo &info) const
	{
		std::uint8_t retVal = 0;
		find_process_data(info.elementNumber, info.ddi, retVal);

		// Settable or not, a set value that nobody took is refused as not settable
		if (0 == retVal)
		{
			retVal = static_cast<std::uint8_t>((ProcessDataCommands::RequestValue == command) ? ProcessDataErrorCodes::DDINotSupportedByElement : ProcessDataErrorCodes::ProcessDataNotSettable);
		}
		return retVal;
	}

	void TaskControllerClient::refuse_default_process_data_request(std::uint16_t elementNumber)
	{
		if (StateMachineState::Connected == currentState)
		{
			ProcessDataCallbackInfo request = { 0, 0, 0, 0, false, false, false };

			request.elementNumber = elementNumber;
			request.ddi = static_cast<std::uint16_t>(DataDescriptionIndex::RequestDefaultProcessData);
			send_or_queue_pdack(request.elementNumber, request.ddi, ProcessDataCommands::RequestValue, get_value_error_codes(ProcessDataCommands::RequestValue, request));
		}
	}

	std::shared_ptr<task_controller_object::DeviceProcessDataObject> TaskControllerClient::find_process_data(std::uint16_t elementNumber, std::uint16_t ddi, std::uint8_t &errorCodes) const
	{
		std::shared_ptr<DeviceDescriptorObjectPool> pool;
		{
			LOCK_GUARD(Mutex, clientMutex);
			if (DDOPUploadType::ProgramaticallyGenerated == ddopUploadMode)
			{
				pool = clientDDOP;
			}
		}

		errorCodes = 0;
		if (nullptr == pool)
		{
			return nullptr;
		}

		errorCodes = static_cast<std::uint8_t>(ProcessDataErrorCodes::InvalidElementNumber);

		for (std::size_t i = 0; i < pool->size(); i++)
		{
			const auto object = pool->get_object_by_index(static_cast<std::uint16_t>(i));

			if (task_controller_object::ObjectTypes::DeviceElement == object->get_object_type())
			{
				const auto deviceElement = std::static_pointer_cast<task_controller_object::DeviceElementObject>(object);

				if (elementNumber == deviceElement->get_element_number())
				{
					errorCodes = static_cast<std::uint8_t>(ProcessDataErrorCodes::DDINotSupportedByElement);

					for (std::size_t j = 0; j < deviceElement->get_number_child_objects(); j++)
					{
						const auto childObject = pool->get_object_by_id(deviceElement->get_child_object_id(j));

						if ((nullptr != childObject) &&
						    (task_controller_object::ObjectTypes::DeviceProcessData == childObject->get_object_type()))
						{
							const auto processData = std::static_pointer_cast<task_controller_object::DeviceProcessDataObject>(childObject);

							if (ddi == processData->get_ddi())
							{
								errorCodes = 0;
								return processData;
							}
						}
					}
				}
			}
		}
		return nullptr;
	}

	void TaskControllerClient::clear_queues()
	{
		queuedValueRequests.clear();
		queuedValueCommands.clear();
		pendingAcknowledgements.clear();
		measurementDistanceIntervalCommands.clear();
	}

	void TaskControllerClient::clear_measurements()
	{
		measurementTimeIntervalCommands.clear();
		measurementMinimumThresholdCommands.clear();
		measurementMaximumThresholdCommands.clear();
		measurementOnChangeThresholdCommands.clear();

		LOCK_GUARD(Mutex, clientMutex);
		measurementDistanceIntervalCommands.clear();
		queuedValueRequests.remove_if([](const ProcessDataCallbackInfo &request) { return request.initialValuePending; });
	}

	CANDataSpan TaskControllerClient::get_binary_ddop() const
	{
		const std::uint8_t *bytes = generatedBinaryDDOP.data();
		std::size_t size = generatedBinaryDDOP.size();

		if (DDOPUploadType::UserProvidedBinaryPointer == ddopUploadMode)
		{
			bytes = userSuppliedBinaryDDOP;
			size = userSuppliedBinaryDDOPSize_bytes;
		}
		else if ((DDOPUploadType::UserProvidedVector == ddopUploadMode) && (nullptr != userSuppliedVectorDDOP))
		{
			bytes = userSuppliedVectorDDOP->data();
			size = userSuppliedVectorDDOP->size();
		}
		return CANDataSpan(bytes, size);
	}

	std::uint32_t TaskControllerClient::get_binary_ddop_size() const
	{
		LOCK_GUARD(Mutex, clientMutex);
		return static_cast<std::uint32_t>(get_binary_ddop().size());
	}

	std::uint8_t TaskControllerClient::get_ddop_version() const
	{
		std::uint8_t retVal = 0;
		LOCK_GUARD(Mutex, clientMutex);

		if ((DDOPUploadType::ProgramaticallyGenerated == ddopUploadMode) && (nullptr != clientDDOP))
		{
			// Our Version message already uses fields that came with version 3
			retVal = std::max(clientDDOP->get_task_controller_compatibility_level(), static_cast<std::uint8_t>(Version::SecondEditionDraft));
		}
		else
		{
			retVal = find_binary_ddop_version(get_binary_ddop());
		}
		return retVal;
	}

	std::uint8_t TaskControllerClient::get_connection_version() const
	{
		return std::min(serverVersion.load(), get_ddop_version());
	}

	bool TaskControllerClient::get_was_ddop_supplied() const
	{
		bool retVal = false;
		LOCK_GUARD(Mutex, clientMutex);

		switch (ddopUploadMode)
		{
			case DDOPUploadType::ProgramaticallyGenerated:
			{
				retVal = (nullptr != clientDDOP);
			}
			break;

			case DDOPUploadType::UserProvidedBinaryPointer:
			{
				retVal = (nullptr != userSuppliedBinaryDDOP) &&
				  (0 != userSuppliedBinaryDDOPSize_bytes);
			}
			break;

			case DDOPUploadType::UserProvidedVector:
			{
				retVal = (nullptr != userSuppliedVectorDDOP) &&
				  (!userSuppliedVectorDDOP->empty());
			}
			break;

			default:
				break;
		}
		return retVal;
	}

	void TaskControllerClient::populate_any_triggers_from_settings(std::shared_ptr<task_controller_object::DeviceProcessDataObject> processDataObject, std::uint16_t elementNumber, std::uint16_t DDI, const DefaultProcessDataSettings &settings)
	{
		if (nullptr != processDataObject)
		{
			if (settings.enableChangeThresholdTrigger)
			{
				if (0 != (processDataObject->get_trigger_methods_bitfield() & static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::OnChange)))
				{
					ProcessDataCallbackInfo triggerData = { 0, 0, 0, 0, false, false, false };

					triggerData.elementNumber = elementNumber;
					triggerData.ddi = DDI;
					triggerData.processDataValue = std::max<std::int32_t>(1, settings.changeThreshold); // 0, the default, would stop the measurement
					set_measurement(ProcessDataCommands::MeasurementChangeThreshold, triggerData);
				}
				else
				{
					LOG_ERROR("[TC]: You have enabled a change threshold trigger, but your DDOP does not define it for this object! Element: %d, DDI: %d. You need to edit your DDOP, or remove this trigger.", elementNumber, DDI);
				}
			}
			if (settings.enableDistanceTrigger)
			{
				if (0 != (processDataObject->get_trigger_methods_bitfield() & static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::DistanceInterval)))
				{
					ProcessDataCallbackInfo triggerData = { 0, 0, 0, 0, false, false, false };

					// Distance triggers are weird because distance needs to be handled by the consuming application, not this interface.
					// We track it anyways so that the value can be sent when the trigger is set at least.
					triggerData.elementNumber = elementNumber;
					triggerData.ddi = DDI;
					triggerData.processDataValue = settings.distanceTriggerInterval_mm;
					set_measurement(ProcessDataCommands::MeasurementDistanceInterval, triggerData);
				}
				else
				{
					LOG_ERROR("[TC]: You have enabled a distance interval trigger, but your DDOP does not define it for this object! Element: %d, DDI: %d. You need to edit your DDOP, or remove this trigger.", elementNumber, DDI);
				}
			}
			if (settings.enableMaximumWithinThresholdTrigger)
			{
				if (0 != (processDataObject->get_trigger_methods_bitfield() & static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::ThresholdLimits)))
				{
					ProcessDataCallbackInfo triggerData = { 0, 0, 0, 0, false, false, false };

					triggerData.elementNumber = elementNumber;
					triggerData.ddi = DDI;
					triggerData.processDataValue = settings.maximumWithinThreshold;
					set_measurement(ProcessDataCommands::MeasurementMaximumWithinThreshold, triggerData);
				}
				else
				{
					LOG_ERROR("[TC]: You have enabled a maximum threshold limit trigger, but your DDOP does not define it for this object! Element: %d, DDI: %d. You need to edit your DDOP, or remove this trigger.", elementNumber, DDI);
				}
			}

			if (settings.enableMinimumWithinThresholdTrigger)
			{
				if (0 != (processDataObject->get_trigger_methods_bitfield() & static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::ThresholdLimits)))
				{
					ProcessDataCallbackInfo triggerData = { 0, 0, 0, 0, false, false, false };

					triggerData.elementNumber = elementNumber;
					triggerData.ddi = DDI;
					triggerData.processDataValue = settings.minimumWithinThreshold;
					set_measurement(ProcessDataCommands::MeasurementMinimumWithinThreshold, triggerData);
				}
				else
				{
					LOG_ERROR("[TC]: You have enabled a minimum threshold limit trigger, but your DDOP does not define it for this object! Element: %d, DDI: %d. You need to edit your DDOP, or remove this trigger.", elementNumber, DDI);
				}
			}

			if (settings.enableTimeTrigger)
			{
				if (0 != (processDataObject->get_trigger_methods_bitfield() & static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::TimeInterval)))
				{
					ProcessDataCallbackInfo triggerData = { 0, 0, 0, 0, false, false, false };

					// We'll automatically send time interval triggers to the TC if we have the timestamp set to zero here, so no need to manually mess with sending the trigger.
					triggerData.elementNumber = elementNumber;
					triggerData.ddi = DDI;
					triggerData.processDataValue = settings.timeTriggerInterval_ms;
					set_measurement(ProcessDataCommands::MeasurementTimeInterval, triggerData);
				}
				else
				{
					LOG_ERROR("[TC]: You have enabled a time interval trigger, but your DDOP does not define it for this object! Element: %d, DDI: %d. You need to edit your DDOP, or remove this trigger.", elementNumber, DDI);
				}
			}
		}
	}

	void TaskControllerClient::process_labels_from_ddop()
	{
		LOCK_GUARD(Mutex, clientMutex);

		switch (ddopUploadMode)
		{
			case DDOPUploadType::ProgramaticallyGenerated:
			{
				assert(nullptr != clientDDOP); // You need a DDOP
				// Does your DDOP have a device object? Device object 0 is required by ISO11783-10
				auto deviceObject = clientDDOP->get_object_by_id(0);
				assert(nullptr != deviceObject);
				assert(task_controller_object::ObjectTypes::Device == deviceObject->get_object_type());

				ddopStructureLabel = std::static_pointer_cast<task_controller_object::DeviceObject>(deviceObject)->get_structure_label();

				while (ddopStructureLabel.size() < task_controller_object::DeviceObject::MAX_STRUCTURE_AND_LOCALIZATION_LABEL_LENGTH)
				{
					ddopStructureLabel.push_back(' ');
				}

				ddopLocalizationLabel = std::static_pointer_cast<task_controller_object::DeviceObject>(deviceObject)->get_localization_label();
			}
			break;

			case DDOPUploadType::UserProvidedBinaryPointer:
			case DDOPUploadType::UserProvidedVector:
			{
				const CANDataSpan binaryDDOP = get_binary_ddop();
				const std::uint32_t labelsStart = find_device_labels(binaryDDOP);
				constexpr std::uint32_t LABEL_LENGTH = task_controller_object::DeviceObject::MAX_STRUCTURE_AND_LOCALIZATION_LABEL_LENGTH;

				if (labelsStart < binaryDDOP.size())
				{
					ddopStructureLabel.assign(binaryDDOP.begin() + labelsStart, binaryDDOP.begin() + labelsStart + LABEL_LENGTH);
					std::copy_n(binaryDDOP.begin() + labelsStart + LABEL_LENGTH, LABEL_LENGTH, ddopLocalizationLabel.begin());
				}
			}
			break;

			default:
				break;
		}
	}

	void TaskControllerClient::process_queued_commands()
	{
		// Called on copies, unlocked, so that a callback can call back into this client without deadlocking.
		// A restart or DDOP change during a callback drops the queued commands, so an answer is only sent while still connected.
		// Sent unlocked, because a failed send is logged, and the log sink can call back into this client too.
		std::vector<RequestValueCommandCallbackInfo> requestCallbacks;
		std::vector<ValueCommandCallbackInfo> commandCallbacks;
		bool transmitSuccessful = true;
		ProcessDataCallbackInfo currentRequest = { 0, 0, 0, 0, false, false, false };

		std::list<PendingAcknowledgement> waitingAcknowledgements;
		{
			LOCK_GUARD(Mutex, clientMutex);
			waitingAcknowledgements.swap(pendingAcknowledgements);
		}

		for (const auto &pending : waitingAcknowledgements)
		{
			if (StateMachineState::Connected == currentState)
			{
				send_or_queue_pdack(pending.elementNumber, pending.ddi, pending.command, pending.errorCodes);
			}
		}

		{
			LOCK_GUARD(Mutex, clientMutex);
			if (!pendingAcknowledgements.empty())
			{
				return;
			}

			// Only queued now, so that stopping a measurement also drops the value it still had to send
			for (auto &measurement : measurementDistanceIntervalCommands)
			{
				if (measurement.initialValuePending)
				{
					queuedValueRequests.push_back(measurement);
					measurement.initialValuePending = false;
				}
			}
		}

		while (transmitSuccessful && pop_queued_command(clientMutex, queuedValueRequests, currentRequest, requestValueCallbacks, requestCallbacks))
		{
			std::int32_t newValue = 0;
			const bool hasValue = request_value(requestCallbacks, currentRequest.elementNumber, currentRequest.ddi, newValue);

			if (StateMachineState::Connected == currentState)
			{
				if (hasValue)
				{
					transmitSuccessful = send_value_command(currentRequest.elementNumber, currentRequest.ddi, newValue);
				}
				else if (currentRequest.ackRequested)
				{
					transmitSuccessful = send_pdack(currentRequest.elementNumber, currentRequest.ddi, ProcessDataCommands::RequestValue, get_value_error_codes(ProcessDataCommands::RequestValue, currentRequest));
				}
			}

			if (!transmitSuccessful)
			{
				LOCK_GUARD(Mutex, clientMutex);
				if (StateMachineState::Connected == currentState)
				{
					queuedValueRequests.push_front(currentRequest);
				}
			}
		}
		while (transmitSuccessful && pop_queued_command(clientMutex, queuedValueCommands, currentRequest, valueCommandsCallbacks, commandCallbacks))
		{
			bool accepted = false;
			for (const auto &currentCallback : commandCallbacks)
			{
				if (is_registered(clientMutex, valueCommandsCallbacks, currentCallback) &&
				    currentCallback.callback(currentRequest.elementNumber, currentRequest.ddi, currentRequest.processDataValue, currentCallback.parent))
				{
					accepted = true;
					break;
				}
			}

			if ((StateMachineState::Connected == currentState) && (currentRequest.ackRequested || !accepted))
			{
				const ProcessDataCommands command = currentRequest.ackRequested ? ProcessDataCommands::SetValueAndAcknowledge : ProcessDataCommands::Value;
				send_or_queue_pdack(currentRequest.elementNumber, currentRequest.ddi, command, accepted ? 0 : get_value_error_codes(command, currentRequest));
			}
		}
	}

	bool TaskControllerClient::request_value(const std::vector<RequestValueCommandCallbackInfo> &callbacks, std::uint16_t elementNumber, std::uint16_t DDI, std::int32_t &value)
	{
		bool retVal = false;
		for (const auto &currentCallback : callbacks)
		{
			std::int32_t newValue = 0;
			if (is_registered(clientMutex, requestValueCallbacks, currentCallback) &&
			    currentCallback.callback(elementNumber, DDI, newValue, currentCallback.parent))
			{
				value = newValue;
				retVal = true;
				break;
			}
		}
		return retVal;
	}

	bool TaskControllerClient::replace_ddop(StateMachineState requiredState, DDOPUploadType uploadMode, std::shared_ptr<DeviceDescriptorObjectPool> pool, std::shared_ptr<std::vector<std::uint8_t>> vectorDDOP, const std::uint8_t *binaryDDOP, std::uint32_t binaryDDOPSize_bytes)
	{
		bool retVal = false;
		LOCK_GUARD(Mutex, clientMutex);

		if (requiredState == currentState)
		{
			assert((nullptr != pool) || (nullptr != vectorDDOP) || ((nullptr != binaryDDOP) && (0 != binaryDDOPSize_bytes))); // Client will not work without a DDOP.
			ddopUploadMode = uploadMode;
			clientDDOP.swap(pool); // The old pools are released by the caller, after the lock
			userSuppliedVectorDDOP.swap(vectorDDOP);
			userSuppliedBinaryDDOP = binaryDDOP;
			userSuppliedBinaryDDOPSize_bytes = binaryDDOPSize_bytes;
			ddopReplaced = true;

			if (StateMachineState::Connected == requiredState)
			{
				shouldReuploadAfterDDOPDeletion = true;
				stateChangedByApplication = true;
				change_state(StateMachineState::DeactivateObjectPool);
				clear_queues();
			}
			retVal = true;
		}
		return retVal;
	}

	void TaskControllerClient::process_queued_threshold_commands()
	{
		// This runs on every update, and most clients have no measurements to dispatch.
		if (measurementTimeIntervalCommands.empty() &&
		    measurementMaximumThresholdCommands.empty() &&
		    measurementMinimumThresholdCommands.empty() &&
		    measurementOnChangeThresholdCommands.empty())
		{
			return;
		}

		std::vector<RequestValueCommandCallbackInfo> callbacks;
		{
			LOCK_GUARD(Mutex, clientMutex);
			callbacks = requestValueCallbacks;
		}

		// A callback can end the connection, also when it returns no value. The measurements then belong to the old one, so the walk stops.
		for (auto &measurementTimeCommand : measurementTimeIntervalCommands)
		{
			if (measurementTimeCommand.initialValuePending ||
			    SystemTiming::time_expired_ms(static_cast<std::uint32_t>(measurementTimeCommand.lastValue), static_cast<std::uint32_t>(measurementTimeCommand.processDataValue)))
			{
				std::int32_t newValue = 0;
				const bool hasValue = request_value(callbacks, measurementTimeCommand.elementNumber, measurementTimeCommand.ddi, newValue);

				if (StateMachineState::Connected != currentState)
				{
					return;
				}
				if (hasValue && send_value_command(measurementTimeCommand.elementNumber, measurementTimeCommand.ddi, newValue))
				{
					// On a fixed grid, so the period does not grow by the latency of each update() call.
					// A lastValue of zero or a pending first value means the command has not been sent yet, so the grid starts now.
					const auto lastDue_ms = static_cast<std::uint32_t>(measurementTimeCommand.lastValue);
					const std::uint32_t nextPeriodStart_ms = ((0 != lastDue_ms) && !measurementTimeCommand.initialValuePending) ? SystemTiming::get_next_period_start_ms(lastDue_ms, static_cast<std::uint32_t>(measurementTimeCommand.processDataValue)) : SystemTiming::get_timestamp_ms();
					measurementTimeCommand.lastValue = static_cast<std::int32_t>(nextPeriodStart_ms);
					measurementTimeCommand.initialValuePending = false;
				}
			}
		}
		for (auto &measurementMaxCommand : measurementMaximumThresholdCommands)
		{
			std::int32_t newValue = 0;
			const bool hasValue = request_value(callbacks, measurementMaxCommand.elementNumber, measurementMaxCommand.ddi, newValue);

			if (StateMachineState::Connected != currentState)
			{
				return;
			}
			if (hasValue)
			{
				if (measurementMaxCommand.initialValuePending)
				{
					if (send_value_command(measurementMaxCommand.elementNumber, measurementMaxCommand.ddi, newValue))
					{
						measurementMaxCommand.initialValuePending = false;
						measurementMaxCommand.thresholdPassed = (newValue < measurementMaxCommand.processDataValue);
					}
				}
				else if (!measurementMaxCommand.thresholdPassed)
				{
					if ((newValue < measurementMaxCommand.processDataValue) &&
					    (send_value_command(measurementMaxCommand.elementNumber, measurementMaxCommand.ddi, newValue)))
					{
						measurementMaxCommand.thresholdPassed = true;
					}
				}
				else if (newValue > measurementMaxCommand.processDataValue)
				{
					measurementMaxCommand.thresholdPassed = false;
				}
			}
		}
		for (auto &measurementMinCommand : measurementMinimumThresholdCommands)
		{
			std::int32_t newValue = 0;
			const bool hasValue = request_value(callbacks, measurementMinCommand.elementNumber, measurementMinCommand.ddi, newValue);

			if (StateMachineState::Connected != currentState)
			{
				return;
			}
			if (hasValue)
			{
				if (measurementMinCommand.initialValuePending)
				{
					if (send_value_command(measurementMinCommand.elementNumber, measurementMinCommand.ddi, newValue))
					{
						measurementMinCommand.initialValuePending = false;
						measurementMinCommand.thresholdPassed = (newValue > measurementMinCommand.processDataValue);
					}
				}
				else if (!measurementMinCommand.thresholdPassed)
				{
					if ((newValue > measurementMinCommand.processDataValue) &&
					    (send_value_command(measurementMinCommand.elementNumber, measurementMinCommand.ddi, newValue)))
					{
						measurementMinCommand.thresholdPassed = true;
					}
				}
				else if (newValue < measurementMinCommand.processDataValue)
				{
					measurementMinCommand.thresholdPassed = false;
				}
			}
		}
		for (auto &measurementChangeCommand : measurementOnChangeThresholdCommands)
		{
			std::int32_t newValue = 0;
			const bool hasValue = request_value(callbacks, measurementChangeCommand.elementNumber, measurementChangeCommand.ddi, newValue);

			if (StateMachineState::Connected != currentState)
			{
				return;
			}
			if (hasValue)
			{
				const std::int64_t distance = std::abs(static_cast<std::int64_t>(newValue) - measurementChangeCommand.lastValue);

				if ((measurementChangeCommand.initialValuePending ||
				     ((newValue != measurementChangeCommand.lastValue) && (distance >= measurementChangeCommand.processDataValue))) &&
				    (send_value_command(measurementChangeCommand.elementNumber, measurementChangeCommand.ddi, newValue)))
				{
					measurementChangeCommand.lastValue = newValue;
					measurementChangeCommand.initialValuePending = false;
				}
			}
		}
	}

	void TaskControllerClient::process_rx_messages()
	{
		const std::uint32_t run = runNumber;
		std::deque<QueuedMessage> rxMessages;
		std::uint32_t droppedMessages = 0;
		{
			LOCK_GUARD(Mutex, rxMessageQueueMutex);
			rxMessages.swap(rxMessageQueue);
			rxMessageQueueSize_bytes = 0;
			droppedMessages = droppedRxMessageCount;
			droppedRxMessageCount = 0;
		}

		if (0 != droppedMessages)
		{
			LOG_WARNING("[TC]: Dropped %u received messages, as the queue was full", droppedMessages);
		}

		for (const auto &entry : rxMessages)
		{
			// The rest was meant for the connection or the run that has just ended
			if (stateChangedByApplication || (run != runNumber))
			{
				break;
			}
			rxMessageArrivalTimestamp_ms = entry.arrivalTimestamp_ms;
			process_rx_message(entry.message, this);
		}
	}

	void TaskControllerClient::process_rx_message(const CANMessage &message, void *parentPointer)
	{
		if ((nullptr != parentPointer) &&
		    (CAN_DATA_LENGTH <= message.get_data_length()) &&
		    (nullptr != message.get_source_control_function()))
		{
			auto parentTC = static_cast<TaskControllerClient *>(parentPointer);
			const std::uint32_t run = parentTC->runNumber; // An error found below stops this run only (request_termination())
			auto &clientMutex = parentTC->clientMutex;
			(void)clientMutex;
			const auto &messageData = message.get_data();

			switch (message.get_identifier().get_parameter_group_number())
			{
				case static_cast<std::uint32_t>(CANLibParameterGroupNumber::Acknowledge):
				{
					if (AcknowledgementType::Negative == static_cast<AcknowledgementType>(message.get_uint8_at(0)))
					{
						std::uint32_t targetParameterGroupNumber = message.get_uint24_at(5);
						if (static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData) == targetParameterGroupNumber)
						{
							LOG_ERROR("[TC]: The TC Server is NACK-ing our messages. Disconnecting.");
							parentTC->set_state(StateMachineState::Disconnected);
						}
					}
				}
				break;

				case static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData):
				{
					switch (static_cast<ProcessDataCommands>(messageData[0] & 0x0F))
					{
						case ProcessDataCommands::TechnicalCapabilities:
						{
							switch (static_cast<TechnicalDataMessageCommands>(messageData[0] >> 4))
							{
								case TechnicalDataMessageCommands::ParameterRequestVersion:
								{
									if (StateMachineState::WaitForRequestVersionFromServer == parentTC->get_state())
									{
										parentTC->set_state(StateMachineState::SendRequestVersionResponse);
									}
									else
									{
										LOG_WARNING("[TC]: Server requested version information at a strange time.");
									}
								}
								break;

								case TechnicalDataMessageCommands::ParameterVersion:
								{
									parentTC->serverVersion = messageData[1];
									parentTC->maxServerBootTime_s = messageData[2];
									parentTC->serverOptionsByte1 = messageData[3];
									parentTC->serverOptionsByte2 = messageData[4];
									parentTC->serverNumberOfBoomsForSectionControl = messageData[5];
									parentTC->serverNumberOfSectionsForSectionControl = messageData[6];
									parentTC->serverNumberOfChannelsForPositionBasedControl = messageData[7];

									if (messageData[1] > static_cast<std::uint8_t>(Version::SecondPublishedEdition))
									{
										LOG_WARNING("[TC]: Server version is newer than client's maximum supported version.");
									}
									LOG_DEBUG("[TC]: TC Server supports version %u with %u booms, %u sections, and %u position based control channels.",
									          messageData[1],
									          messageData[5],
									          messageData[6],
									          messageData[7]);

									if (StateMachineState::WaitForRequestVersionResponse == parentTC->get_state())
									{
										parentTC->set_state(StateMachineState::WaitForRequestVersionFromServer);
									}
								}
								break;

								default:
								{
									LOG_WARNING("[TC]: Unsupported process data technical data message received. Message will be dropped.");
								}
								break;
							}
						}
						break;

						case ProcessDataCommands::DeviceDescriptor:
						{
							switch (static_cast<DeviceDescriptorCommands>(messageData[0] >> 4))
							{
								case DeviceDescriptorCommands::StructureLabel:
								{
									if (StateMachineState::WaitForStructureLabelResponse == parentTC->get_state())
									{
										if ((0xFF == messageData[1]) &&
										    (0xFF == messageData[2]) &&
										    (0xFF == messageData[3]) &&
										    (0xFF == messageData[4]) &&
										    (0xFF == messageData[5]) &&
										    (0xFF == messageData[6]) &&
										    (0xFF == messageData[7]) &&
										    (CAN_DATA_LENGTH == messageData.size()))
										{
											// TC has no structure label for us. Need to upload the DDOP.
											parentTC->set_state(StateMachineState::SendRequestTransferObjectPool);
										}
										else
										{
											std::string tcStructure;

											for (std::size_t i = 1; i < messageData.size(); i++)
											{
												tcStructure.push_back(messageData[i]);
											}

											if (tcStructure.size() > 40)
											{
												LOG_WARNING("[TC]: Structure Label from TC exceeds the max length allowed by ISO11783-10");
											}

											if (parentTC->ddopStructureLabel == tcStructure)
											{
												// Structure label matched. No upload needed yet.
												LOG_DEBUG("[TC]: Task controller structure labels match");
												parentTC->set_state(StateMachineState::RequestLocalizationLabel);
											}
											else
											{
												// Structure label did not match. Need to delete current DDOP and re-upload.
												LOG_INFO("[TC]: Task controller structure labels do not match. DDOP will be deleted and reuploaded.");
												parentTC->set_state(StateMachineState::SendDeleteObjectPool);
											}
										}
									}
									else
									{
										LOG_WARNING("[TC]: Structure label message received, but ignored due to current state machine state.");
									}
								}
								break;

								case DeviceDescriptorCommands::LocalizationLabel:
								{
									// Right now, we'll just reload the pool if the localization doesn't match, but
									// in the future we should permit modifications to the localization and DVP objects
									//! @todo Localization label partial pool handling
									if (StateMachineState::WaitForLocalizationLabelResponse == parentTC->get_state())
									{
										if ((0xFF == messageData[1]) &&
										    (0xFF == messageData[2]) &&
										    (0xFF == messageData[3]) &&
										    (0xFF == messageData[4]) &&
										    (0xFF == messageData[5]) &&
										    (0xFF == messageData[6]) &&
										    (0xFF == messageData[7]) &&
										    (CAN_DATA_LENGTH == messageData.size()))
										{
											// TC has no localization label for us. Need to upload the DDOP.
											parentTC->set_state(StateMachineState::SendRequestTransferObjectPool);
										}
										else
										{
											assert(7 == parentTC->ddopLocalizationLabel.size()); // Make sure the DDOP is valid before we access the label. It must be 7 bytes
											bool labelsMatch = true;

											for (std::uint_fast8_t i = 0; i < (CAN_DATA_LENGTH - 1); i++)
											{
												if (messageData[i + 1] != parentTC->ddopLocalizationLabel[i])
												{
													labelsMatch = false;
													break;
												}
											}

											if (labelsMatch)
											{
												// DDOP labels all matched
												LOG_DEBUG("[TC]: Task controller localization labels match");
												parentTC->set_state(StateMachineState::SendObjectPoolActivate);
											}
											else
											{
												// Labels didn't match. Reupload
												LOG_INFO("[TC]: Task controller localization labels do not match. DDOP will be deleted and reuploaded.");
												parentTC->set_state(StateMachineState::SendDeleteObjectPool);
											}
										}
									}
									else
									{
										LOG_WARNING("[TC]: Localization label message received, but ignored due to current state machine state.");
									}
								}
								break;

								case DeviceDescriptorCommands::RequestObjectPoolTransferResponse:
								{
									if (StateMachineState::WaitForRequestTransferObjectPoolResponse == parentTC->get_state())
									{
										if (0 == messageData[1])
										{
											// Because there is overhead associated with object storage, it is impossible to predict whether there is enough memory available, technically.
											LOG_DEBUG("[TC]: Server indicates there may be enough memory available.");
											parentTC->set_state(StateMachineState::BeginTransferDDOP);
										}
										else
										{
											LOG_ERROR("[TC]: Server states that there is not enough memory available for our DDOP. Client will terminate.");
											parentTC->set_state(StateMachineState::Disconnected);
											parentTC->request_termination(run);

											ObjectPoolUploadResult result;
											result.outcome = ObjectPoolUploadResult::Outcome::NotEnoughMemory;
											result.errorCodes = messageData[1];
											parentTC->objectPoolUploadResultEventDispatcher.call(result);
										}
									}
									else
									{
										LOG_WARNING("[TC]: Request Object-pool Transfer Response message received, but ignored due to current state machine state.");
									}
								}
								break;

								case DeviceDescriptorCommands::ObjectPoolActivateDeactivateResponse:
								{
									if (StateMachineState::WaitForObjectPoolActivateResponse == parentTC->get_state())
									{
										if (0 == messageData[1])
										{
											LOG_INFO("[TC]: DDOP Activated without error.");
											parentTC->set_state(StateMachineState::Connected);
											parentTC->objectPoolUploadResultEventDispatcher.call(ObjectPoolUploadResult());
										}
										else
										{
											ObjectPoolUploadResult result;
											result.outcome = ObjectPoolUploadResult::Outcome::ActivationRefused;
											result.errorCodes = messageData[1];
											result.objectPoolErrorCodes = messageData[6];
											result.parentObjectID = static_cast<std::uint16_t>(static_cast<std::uint16_t>(messageData[2]) | static_cast<std::uint16_t>(messageData[3] << 8));
											result.faultyObjectID = static_cast<std::uint16_t>(static_cast<std::uint16_t>(messageData[4]) | static_cast<std::uint16_t>(messageData[5] << 8));

											LOG_ERROR("[TC]: DDOP was not activated.");
											if (0x01 & messageData[1])
											{
												LOG_ERROR("[TC]: There are errors in the DDOP. Faulting parent ID: " +
												          isobus::to_string(static_cast<int>(result.parentObjectID)) +
												          " Faulting object: " +
												          isobus::to_string(static_cast<int>(result.faultyObjectID)));
												if (0x01 & messageData[6])
												{
													LOG_ERROR("[TC]: Method or attribute not supported by the TC");
												}
												if (0x02 & messageData[6])
												{
													LOG_ERROR("[TC]: Unknown object reference (missing object)");
												}
												if (0x04 & messageData[6])
												{
													LOG_ERROR("[TC]: Unknown error (Any other error)");
												}
												if (0x08 & messageData[6])
												{
													LOG_ERROR("[TC]: Device descriptor object pool was deleted from volatile memory");
												}
												if (0xF0 & messageData[6])
												{
													LOG_WARNING("[TC]: The TC sent illegal errors in the reserved bits of the response.");
												}
											}
											if (0x02 & messageData[1])
											{
												LOG_ERROR("[TC]: Task Controller ran out of memory during activation.");
											}
											if (0x04 & messageData[1])
											{
												LOG_ERROR("[TC]: Task Controller indicates an unknown error occurred.");
											}
											if (0x08 & messageData[1])
											{
												LOG_ERROR("[TC]: A different DDOP with the same structure label already exists in the TC.");
											}
											if (0xF0 & messageData[1])
											{
												LOG_WARNING("[TC]: The TC sent illegal errors in the reserved bits of the response.");
											}
											parentTC->set_state(StateMachineState::Disconnected);
											LOG_ERROR("[TC]: Client terminated.");
											parentTC->request_termination(run);
											parentTC->objectPoolUploadResultEventDispatcher.call(result);
										}
									}
									else if (StateMachineState::WaitForObjectPoolDeactivateResponse == parentTC->get_state())
									{
										if (0 == messageData[1])
										{
											LOG_INFO("[TC]: Object pool deactivated OK.");

											if (parentTC->shouldReuploadAfterDDOPDeletion)
											{
												parentTC->set_state(StateMachineState::SendDeleteObjectPool);
											}
										}
										else
										{
											LOG_ERROR("[TC]: Object pool deactivation error.");
										}

										if (!parentTC->shouldReuploadAfterDDOPDeletion)
										{
											parentTC->set_state(StateMachineState::Disconnected);
										}
									}
									else
									{
										LOG_WARNING("[TC]: Object pool activate/deactivate response received at a strange time. Message dropped.");
									}
								}
								break;

								case DeviceDescriptorCommands::ObjectPoolDeleteResponse:
								{
									// Message content of this is unreliable, the standard is ambiguous on what to even check.
									// Plus, if the delete failed, the recourse is the same, always proceed.
									if (StateMachineState::WaitForDeleteObjectPoolResponse == parentTC->get_state())
									{
										// A replacement pool has to be processed first, so its bytes and labels exist before the upload
										parentTC->set_state(parentTC->shouldReuploadAfterDDOPDeletion ? StateMachineState::ProcessDDOP : StateMachineState::SendRequestTransferObjectPool);
									}
								}
								break;

								case DeviceDescriptorCommands::ObjectPoolTransferResponse:
								{
									if (StateMachineState::WaitForObjectPoolTransferResponse == parentTC->get_state())
									{
										if (0 == messageData[1])
										{
											LOG_DEBUG("[TC]: DDOP upload completed with no errors.");
											parentTC->set_state(StateMachineState::SendObjectPoolActivate);
										}
										else
										{
											if (0x01 == messageData[1])
											{
												LOG_ERROR("[TC]: DDOP upload completed but TC ran out of memory during transfer.");
											}
											else
											{
												LOG_ERROR("[TC]: DDOP upload completed but TC had some unknown error.");
											}
											LOG_ERROR("[TC]: Client terminated.");
											parentTC->set_state(StateMachineState::Disconnected);
											parentTC->request_termination(run);

											ObjectPoolUploadResult result;
											result.outcome = ObjectPoolUploadResult::Outcome::TransferRefused;
											result.errorCodes = messageData[1];
											parentTC->objectPoolUploadResultEventDispatcher.call(result);
										}
									}
									else
									{
										LOG_WARNING("[TC]: Recieved unexpected object pool transfer response");
									}
								}
								break;

								default:
								{
									LOG_WARNING("[TC]: Unsupported device descriptor command message received. Message will be dropped.");
								}
								break;
							}
						}
						break;

						case ProcessDataCommands::StatusMessage:
						{
							// Many values in the status message were undefined in version 2 and before, so the
							// standard explicitly tells us to ignore those attributes. The only things that really
							// matter are that we got the mesesage, and bytes 5, 6 and 7.
							if (0 != ((parentTC->tcStatusBitfield ^ messageData[4]) & TASK_TOTALS_ACTIVE_BIT))
							{
								parentTC->clear_measurements();
								parentTC->shouldProcessAllDefaultProcessDataRequests = false;
							}
							parentTC->tcStatusBitfield = messageData[4];
							parentTC->sourceAddressOfCommandBeingExecuted = messageData[5];
							parentTC->commandBeingExecuted = messageData[6];
							parentTC->serverStatusMessageTimestamp_ms = parentTC->rxMessageArrivalTimestamp_ms;
							if (StateMachineState::WaitForServerStatusMessage == parentTC->currentState)
							{
								parentTC->set_state(StateMachineState::SendWorkingSetMaster);
							}
						}
						break;

						case ProcessDataCommands::ClientTask:
						{
							LOG_WARNING("[TC]: Server sent the client task message, which is not meant to be sent by servers.");
						}
						break;

						case ProcessDataCommands::RequestValue:
						{
							ProcessDataCallbackInfo requestData = { 0, 0, 0, 0, false, false, false };

							requestData.ackRequested = true;
							requestData.elementNumber = (static_cast<std::uint16_t>(messageData[0] >> 4) | (static_cast<std::uint16_t>(messageData[1]) << 4));
							requestData.ddi = static_cast<std::uint16_t>(messageData[2]) |
							  (static_cast<std::uint16_t>(messageData[3]) << 8);
							requestData.processDataValue = (static_cast<std::int32_t>(messageData[4]) |
							                                (static_cast<std::int32_t>(messageData[5]) << 8) |
							                                (static_cast<std::int32_t>(messageData[6]) << 16) |
							                                (static_cast<std::int32_t>(messageData[7]) << 24));
							// Handle requests for default process data specially. Ask the app for all the defaults and send a response.
							if (static_cast<std::uint16_t>(DataDescriptionIndex::RequestDefaultProcessData) == requestData.ddi)
							{
								// The RequestDefaultProcessData DDI may only be requested from	device element 0 of a device
								if (0 == requestData.elementNumber)
								{
									LOG_DEBUG("[TC]: Server requested default process data.");
									parentTC->shouldProcessAllDefaultProcessDataRequests = true; // Defer to the TC thread or app thread
								}
								else
								{
									LOG_WARNING("[TC]: Server requested default process data from an illegal element.");
									parentTC->refuse_default_process_data_request(requestData.elementNumber);
								}
							}
							else
							{
								LOCK_GUARD(Mutex, clientMutex);
								parentTC->queuedValueRequests.push_back(requestData);
							}
						}
						break;

						case ProcessDataCommands::Value:
						{
							ProcessDataCallbackInfo requestData = { 0, 0, 0, 0, false, false, false };

							requestData.ackRequested = false;
							requestData.elementNumber = (static_cast<std::uint16_t>(messageData[0] >> 4) | (static_cast<std::uint16_t>(messageData[1]) << 4));
							requestData.ddi = static_cast<std::uint16_t>(messageData[2]) |
							  (static_cast<std::uint16_t>(messageData[3]) << 8);
							requestData.processDataValue = (static_cast<std::int32_t>(messageData[4]) |
							                                (static_cast<std::int32_t>(messageData[5]) << 8) |
							                                (static_cast<std::int32_t>(messageData[6]) << 16) |
							                                (static_cast<std::int32_t>(messageData[7]) << 24));
							{
								LOCK_GUARD(Mutex, clientMutex);
								parentTC->queuedValueCommands.push_back(requestData);
							}
						}
						break;

						case ProcessDataCommands::SetValueAndAcknowledge:
						{
							ProcessDataCallbackInfo requestData = { 0, 0, 0, 0, false, false, false };

							requestData.ackRequested = true;
							requestData.elementNumber = (static_cast<std::uint16_t>(messageData[0] >> 4) | (static_cast<std::uint16_t>(messageData[1]) << 4));
							requestData.ddi = static_cast<std::uint16_t>(messageData[2]) |
							  (static_cast<std::uint16_t>(messageData[3]) << 8);
							requestData.processDataValue = (static_cast<std::int32_t>(messageData[4]) |
							                                (static_cast<std::int32_t>(messageData[5]) << 8) |
							                                (static_cast<std::int32_t>(messageData[6]) << 16) |
							                                (static_cast<std::int32_t>(messageData[7]) << 24));
							{
								LOCK_GUARD(Mutex, clientMutex);
								parentTC->queuedValueCommands.push_back(requestData);
							}
						}
						break;

						case ProcessDataCommands::MeasurementTimeInterval:
						case ProcessDataCommands::MeasurementDistanceInterval:
						case ProcessDataCommands::MeasurementMinimumWithinThreshold:
						case ProcessDataCommands::MeasurementMaximumWithinThreshold:
						case ProcessDataCommands::MeasurementChangeThreshold:
						{
							const auto command = static_cast<ProcessDataCommands>(messageData[0] & 0x0F);
							ProcessDataCallbackInfo commandData = { 0, 0, 0, 0, false, false, false };

							commandData.elementNumber = static_cast<std::uint16_t>(static_cast<std::uint16_t>(messageData[0] >> 4) | (static_cast<std::uint16_t>(messageData[1]) << 4));
							commandData.ddi = static_cast<std::uint16_t>(messageData[2]) |
							  (static_cast<std::uint16_t>(messageData[3]) << 8);
							commandData.processDataValue = (static_cast<std::int32_t>(messageData[4]) |
							                                (static_cast<std::int32_t>(messageData[5]) << 8) |
							                                (static_cast<std::int32_t>(messageData[6]) << 16) |
							                                (static_cast<std::int32_t>(messageData[7]) << 24));
							parentTC->process_measurement_command(command, commandData);
						}
						break;

						case ProcessDataCommands::PeerControlAssignment:
						case ProcessDataCommands::Reserved1:
						case ProcessDataCommands::Reserved2:
						{
							const auto command = static_cast<ProcessDataCommands>(messageData[0] & 0x0F);
							const auto elementNumber = static_cast<std::uint16_t>(static_cast<std::uint16_t>(messageData[0] >> 4) | (static_cast<std::uint16_t>(messageData[1]) << 4));
							const auto ddi = static_cast<std::uint16_t>(messageData[2] | (static_cast<std::uint16_t>(messageData[3]) << 8));
							const bool answeredByApplication = (ProcessDataCommands::PeerControlAssignment == command) && parentTC->get_supports_peer_control_assignment();

							if (parentTC->get_is_connected() && !answeredByApplication)
							{
								parentTC->send_or_queue_pdack(elementNumber, ddi, command, static_cast<std::uint8_t>(ProcessDataErrorCodes::CommandNotSupported));
							}
						}
						break;

						case ProcessDataCommands::ProcessDataAcknowledge:
						{
							if (0 != messageData[4])
							{
								LOG_WARNING("[TC]: TC sent us a PDNACK");
							}
						}
						break;

						default:
						{
							LOG_WARNING("[TC]: Unhandled process data message!");
						}
						break;
					}
				}
				break;

				default:
				{
				}
				break;
			}
		}
	}

	void TaskControllerClient::store_rx_message(const CANMessage &message, void *parentPointer)
	{
		if (nullptr != parentPointer)
		{
			auto parentTC = static_cast<TaskControllerClient *>(parentPointer);

			// The partner's callbacks get destination-specific messages sent to any internal control function,
			// so ignore those meant for another one. Broadcasts have no destination and still reach every client,
			// but another ECU can send those too, and only the TC's count.
			const auto destination = message.get_destination_control_function();
			if ((message.get_source_control_function() != parentTC->partnerControlFunction) ||
			    ((nullptr != destination) && (destination != parentTC->myControlFunction)))
			{
				return;
			}

			QueuedMessage queuedMessage = { message, SystemTiming::get_timestamp_ms() };
			Mutex &queueMutex = parentTC->rxMessageQueueMutex;
			(void)queueMutex;
			LOCK_GUARD(Mutex, queueMutex);

			if (parentTC->rxMessageQueueSize_bytes < parentTC->maxRxMessageQueueSize_bytes)
			{
				parentTC->rxMessageQueue.push_back(std::move(queuedMessage));
				parentTC->rxMessageQueueSize_bytes += static_cast<std::uint32_t>(sizeof(QueuedMessage)) + message.get_data_length();
			}
			else
			{
				parentTC->droppedRxMessageCount++;
			}
		}
	}

	void TaskControllerClient::discard_rx_messages()
	{
		std::deque<QueuedMessage> rxMessages; // Released after the lock
		LOCK_GUARD(Mutex, rxMessageQueueMutex);
		rxMessages.swap(rxMessageQueue);
		rxMessageQueueSize_bytes = 0;
	}

	bool TaskControllerClient::process_internal_object_pool_upload_callback(std::uint32_t,
	                                                                        std::uint32_t bytesOffset,
	                                                                        std::uint32_t numberOfBytesNeeded,
	                                                                        std::uint8_t *chunkBuffer,
	                                                                        void *parentPointer)
	{
		auto parentTCClient = static_cast<TaskControllerClient *>(parentPointer);
		bool retVal = false;

		// These assertions should never fail, but if they do, please consider reporting it on our GitHub page
		// along with a CAN trace and accompanying CANStackLogger output of the issue.
		assert(nullptr != parentTCClient);
		assert(nullptr != chunkBuffer);
		assert(0 != numberOfBytesNeeded);

		{
			Mutex &clientMutex = parentTCClient->clientMutex;
			(void)clientMutex;
			LOCK_GUARD(Mutex, clientMutex);
			const CANDataSpan binaryDDOP = parentTCClient->get_binary_ddop();

			if ((static_cast<std::uint64_t>(bytesOffset) + numberOfBytesNeeded) <= (binaryDDOP.size() + 1))
			{
				retVal = true;
				if (0 == bytesOffset)
				{
					chunkBuffer[0] = static_cast<std::uint8_t>(ProcessDataCommands::DeviceDescriptor) |
					  (static_cast<std::uint8_t>(DeviceDescriptorCommands::ObjectPoolTransfer) << 4);
					memcpy(&chunkBuffer[1], binaryDDOP.begin(), numberOfBytesNeeded - 1);
				}
				else
				{
					// Subtract off 1 to account for the mux in the first byte of the message
					memcpy(chunkBuffer, binaryDDOP.begin() + (bytesOffset - 1), numberOfBytesNeeded);
				}
			}
		}

		if (!retVal)
		{
			LOG_ERROR("[TC]: DDOP internal data callback received out of range request.");
		}
		return retVal;
	}

	void TaskControllerClient::process_tx_callback(std::uint32_t parameterGroupNumber,
	                                               std::uint32_t,
	                                               std::shared_ptr<InternalControlFunction>,
	                                               std::shared_ptr<ControlFunction> destinationControlFunction,
	                                               bool successful,
	                                               void *parentPointer)
	{
		if ((nullptr != parentPointer) &&
		    (static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData) == parameterGroupNumber) &&
		    (nullptr != destinationControlFunction))
		{
			auto parent = reinterpret_cast<TaskControllerClient *>(parentPointer);

			bool uploadFailed = false;
			{
				Mutex &clientMutex = parent->clientMutex;
				(void)clientMutex;
				LOCK_GUARD(Mutex, clientMutex);

				if (StateMachineState::WaitForDDOPTransfer == parent->get_state())
				{
					parent->change_state(successful ? StateMachineState::WaitForObjectPoolTransferResponse : StateMachineState::Disconnected);
					uploadFailed = !successful;
				}
			}

			if (uploadFailed)
			{
				LOG_ERROR("[TC]: DDOP upload did not complete. Resetting.");
			}
		}
	}

	bool TaskControllerClient::send_delete_object_pool() const
	{
		return send_generic_process_data(static_cast<std::uint8_t>(ProcessDataCommands::DeviceDescriptor) |
		                                 (static_cast<std::uint8_t>(DeviceDescriptorCommands::ObjectPoolDelete) << 4));
	}

	bool TaskControllerClient::send_generic_process_data(std::uint8_t multiplexer) const
	{
		const std::array<std::uint8_t, CAN_DATA_LENGTH> buffer = { multiplexer,
			                                                         0xFF,
			                                                         0xFF,
			                                                         0xFF,
			                                                         0xFF,
			                                                         0xFF,
			                                                         0xFF,
			                                                         0xFF };

		return CANNetworkManager::CANNetwork.send_can_message(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData),
		                                                      buffer.data(),
		                                                      CAN_DATA_LENGTH,
		                                                      myControlFunction,
		                                                      partnerControlFunction);
	}

	bool TaskControllerClient::send_object_pool_activate() const
	{
		return send_generic_process_data(static_cast<std::uint8_t>(ProcessDataCommands::DeviceDescriptor) |
		                                 (static_cast<std::uint8_t>(DeviceDescriptorCommands::ObjectPoolActivateDeactivate) << 4));
	}

	bool TaskControllerClient::send_object_pool_deactivate() const
	{
		const std::array<std::uint8_t, CAN_DATA_LENGTH> buffer = { static_cast<std::uint8_t>(ProcessDataCommands::DeviceDescriptor) |
			                                                           (static_cast<std::uint8_t>(DeviceDescriptorCommands::ObjectPoolActivateDeactivate) << 4),
			                                                         0x00,
			                                                         0xFF,
			                                                         0xFF,
			                                                         0xFF,
			                                                         0xFF,
			                                                         0xFF,
			                                                         0xFF };

		return CANNetworkManager::CANNetwork.send_can_message(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData),
		                                                      buffer.data(),
		                                                      CAN_DATA_LENGTH,
		                                                      myControlFunction,
		                                                      partnerControlFunction);
	}

	bool TaskControllerClient::send_pdack(std::uint16_t elementNumber, std::uint16_t ddi, ProcessDataCommands command, std::uint8_t errorCodes) const
	{
		const std::uint8_t acknowledgedCommand = (get_connection_version() >= static_cast<std::uint8_t>(Version::SecondPublishedEdition)) ? static_cast<std::uint8_t>(0xF0 | static_cast<std::uint8_t>(command)) : 0xFF;
		const std::array<std::uint8_t, CAN_DATA_LENGTH> buffer = { static_cast<std::uint8_t>(static_cast<std::uint8_t>(ProcessDataCommands::ProcessDataAcknowledge) |
			                                                                                   static_cast<std::uint8_t>(elementNumber & 0x0F) << 4),
			                                                         static_cast<std::uint8_t>(elementNumber >> 4),
			                                                         static_cast<std::uint8_t>(ddi & 0xFF),
			                                                         static_cast<std::uint8_t>(ddi >> 8),
			                                                         errorCodes,
			                                                         acknowledgedCommand,
			                                                         0xFF,
			                                                         0xFF };
		return CANNetworkManager::CANNetwork.send_can_message(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData),
		                                                      buffer.data(),
		                                                      CAN_DATA_LENGTH,
		                                                      myControlFunction,
		                                                      partnerControlFunction);
	}

	bool TaskControllerClient::send_request_localization_label() const
	{
		return send_generic_process_data(static_cast<std::uint8_t>(ProcessDataCommands::DeviceDescriptor) |
		                                 (static_cast<std::uint8_t>(DeviceDescriptorCommands::RequestLocalizationLabel) << 4));
	}

	bool TaskControllerClient::send_request_object_pool_transfer() const
	{
		const std::uint32_t binaryPoolSize = get_binary_ddop_size();

		const std::array<std::uint8_t, CAN_DATA_LENGTH> buffer = { static_cast<std::uint8_t>(ProcessDataCommands::DeviceDescriptor) |
			                                                           (static_cast<std::uint8_t>(DeviceDescriptorCommands::RequestObjectPoolTransfer) << 4),
			                                                         static_cast<std::uint8_t>(binaryPoolSize & 0xFF),
			                                                         static_cast<std::uint8_t>((binaryPoolSize >> 8) & 0xFF),
			                                                         static_cast<std::uint8_t>((binaryPoolSize >> 16) & 0xFF),
			                                                         static_cast<std::uint8_t>((binaryPoolSize >> 24) & 0xFF),
			                                                         0xFF,
			                                                         0xFF,
			                                                         0xFF };

		return CANNetworkManager::CANNetwork.send_can_message(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData),
		                                                      buffer.data(),
		                                                      CAN_DATA_LENGTH,
		                                                      myControlFunction,
		                                                      partnerControlFunction);
	}

	bool TaskControllerClient::send_request_structure_label() const
	{
		// When all bytes are 0xFF, the TC will tell us about the latest structure label
		return send_generic_process_data(static_cast<std::uint8_t>(ProcessDataCommands::DeviceDescriptor) |
		                                 (static_cast<std::uint8_t>(DeviceDescriptorCommands::RequestStructureLabel) << 4));
	}

	bool TaskControllerClient::send_request_version_response() const
	{
		const std::array<std::uint8_t, CAN_DATA_LENGTH> buffer = { (static_cast<std::uint8_t>(TechnicalDataMessageCommands::ParameterVersion) << 4),
			                                                         get_ddop_version(),
			                                                         0xFF, // Must be 0xFF when a client sends it (boot time)
			                                                         static_cast<std::uint8_t>(static_cast<std::uint8_t>(supportsDocumentation) |
			                                                                                   (static_cast<std::uint8_t>(supportsTCGEOWithoutPositionBasedControl) << 1) |
			                                                                                   (static_cast<std::uint8_t>(supportsTCGEOWithPositionBasedControl) << 2) |
			                                                                                   (static_cast<std::uint8_t>(supportsPeerControlAssignment) << 3) |
			                                                                                   (static_cast<std::uint8_t>(supportsImplementSectionControl) << 4)),
			                                                         0x00,
			                                                         numberBoomsSupported,
			                                                         numberSectionsSupported,
			                                                         numberChannelsSupportedForPositionBasedControl };

		return CANNetworkManager::CANNetwork.send_can_message(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData),
		                                                      buffer.data(),
		                                                      CAN_DATA_LENGTH,
		                                                      myControlFunction,
		                                                      partnerControlFunction);
	}

	bool TaskControllerClient::send_status() const
	{
		const std::array<std::uint8_t, CAN_DATA_LENGTH> buffer = { static_cast<std::uint8_t>(ProcessDataCommands::ClientTask) | 0xF0,
			                                                         0xFF, // Element number N/A
			                                                         0xFF, // DDI N/A
			                                                         0xFF, // DDI N/A
			                                                         static_cast<std::uint8_t>(tcStatusBitfield & TASK_TOTALS_ACTIVE_BIT), // Actual TC or DL status
			                                                         0x00, // Reserved (0)
			                                                         0x00, // Reserved (0)
			                                                         0x00 }; // Reserved (0)

		return CANNetworkManager::CANNetwork.send_can_message(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData),
		                                                      buffer.data(),
		                                                      CAN_DATA_LENGTH,
		                                                      myControlFunction,
		                                                      partnerControlFunction);
	}

	bool TaskControllerClient::send_value_command(std::uint16_t elementNumber, std::uint16_t ddi, std::int32_t value) const
	{
		const std::array<std::uint8_t, CAN_DATA_LENGTH> buffer = { static_cast<std::uint8_t>(static_cast<std::uint8_t>(ProcessDataCommands::Value) |
			                                                                                   (static_cast<std::uint8_t>(elementNumber & 0x0F) << 4)),
			                                                         static_cast<std::uint8_t>(elementNumber >> 4),
			                                                         static_cast<std::uint8_t>(ddi & 0xFF),
			                                                         static_cast<std::uint8_t>(ddi >> 8),
			                                                         static_cast<std::uint8_t>(value),
			                                                         static_cast<std::uint8_t>(value >> 8),
			                                                         static_cast<std::uint8_t>(value >> 16),
			                                                         static_cast<std::uint8_t>(value >> 24) };
		return CANNetworkManager::CANNetwork.send_can_message(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData),
		                                                      buffer.data(),
		                                                      CAN_DATA_LENGTH,
		                                                      myControlFunction,
		                                                      partnerControlFunction);
	}

	bool TaskControllerClient::send_version_request() const
	{
		return send_generic_process_data(static_cast<std::uint8_t>(TechnicalDataMessageCommands::ParameterRequestVersion));
	}

	bool TaskControllerClient::send_working_set_master() const
	{
		const std::array<std::uint8_t, CAN_DATA_LENGTH> buffer = { numberOfWorkingSetMembers, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

		return CANNetworkManager::CANNetwork.send_can_message(static_cast<std::uint32_t>(CANLibParameterGroupNumber::WorkingSetMaster),
		                                                      buffer.data(),
		                                                      CAN_DATA_LENGTH,
		                                                      myControlFunction,
		                                                      nullptr);
	}

	void TaskControllerClient::set_common_config_items(std::uint8_t maxNumberBoomsSupported,
	                                                   std::uint8_t maxNumberSectionsSupported,
	                                                   std::uint8_t maxNumberChannelsSupportedForPositionBasedControl,
	                                                   bool reportToTCSupportsDocumentation,
	                                                   bool reportToTCSupportsTCGEOWithoutPositionBasedControl,
	                                                   bool reportToTCSupportsTCGEOWithPositionBasedControl,
	                                                   bool reportToTCSupportsPeerControlAssignment,
	                                                   bool reportToTCSupportsImplementSectionControl)
	{
		numberBoomsSupported = maxNumberBoomsSupported;
		numberSectionsSupported = maxNumberSectionsSupported;
		numberChannelsSupportedForPositionBasedControl = maxNumberChannelsSupportedForPositionBasedControl;
		supportsDocumentation = reportToTCSupportsDocumentation;
		supportsTCGEOWithoutPositionBasedControl = reportToTCSupportsTCGEOWithoutPositionBasedControl;
		supportsTCGEOWithPositionBasedControl = reportToTCSupportsTCGEOWithPositionBasedControl;
		supportsPeerControlAssignment = reportToTCSupportsPeerControlAssignment;
		supportsImplementSectionControl = reportToTCSupportsImplementSectionControl;
	}

	void TaskControllerClient::change_state(StateMachineState newState)
	{
		if (newState != currentState)
		{
			stateMachineTimestamp_ms = SystemTiming::get_timestamp_ms();
			currentState = newState;

			if (StateMachineState::Disconnected == newState)
			{
				clear_queues();
			}
		}
	}

	void TaskControllerClient::set_state(StateMachineState newState)
	{
		LOCK_GUARD(Mutex, clientMutex);
		if (!stateChangedByApplication)
		{
			change_state(newState);
		}
	}

	void TaskControllerClient::set_state(StateMachineState newState, std::uint32_t timestamp)
	{
		LOCK_GUARD(Mutex, clientMutex);
		stateMachineTimestamp_ms = timestamp;
		currentState = newState;
	}

	void TaskControllerClient::select_language_command_partner()
	{
		if (serverVersion < static_cast<std::uint8_t>(Version::SecondPublishedEdition))
		{
			if (nullptr == primaryVirtualTerminal)
			{
				languageCommandInterface.set_partner(nullptr); // TC might not reply and no VT specified, so just see if anyone knows.
				LOG_WARNING("[TC]: The TC is < version 4 but no VT was provided. Language data will be requested globally, which might not be ideal.");
			}
			else
			{
				languageCommandInterface.set_partner(primaryVirtualTerminal);
				LOG_DEBUG("[TC]: Using VT as the partner for language data, because the TC's version is less than 4.");
			}
		}
	}

	void TaskControllerClient::worker_thread_function()
	{
#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
		workerThreadOwner = this;
		for (;;)
		{
			if (shouldTerminate)
			{
				break;
			}
			update();
			std::this_thread::sleep_for(std::chrono::milliseconds(50));
		}
#endif
	}

	TaskControllerClient::StateMachineState TaskControllerClient::get_state() const
	{
		return currentState;
	}

	std::uint8_t TaskControllerClient::get_connected_tc_number_booms_supported() const
	{
		return serverNumberOfBoomsForSectionControl;
	}

	std::uint8_t TaskControllerClient::get_connected_tc_number_sections_supported() const
	{
		return serverNumberOfSectionsForSectionControl;
	}

	std::uint8_t TaskControllerClient::get_connected_tc_number_channels_supported() const
	{
		return serverNumberOfChannelsForPositionBasedControl;
	}

	std::uint8_t TaskControllerClient::get_connected_tc_max_boot_time() const
	{
		return maxServerBootTime_s;
	}

	bool TaskControllerClient::get_connected_tc_option_supported(ServerOptions option) const
	{
		return (0 != (static_cast<std::uint8_t>(option) & serverOptionsByte1));
	}

	TaskControllerClient::Version TaskControllerClient::get_connected_tc_version() const
	{
		Version retVal = Version::Unknown;

		const std::uint8_t version = serverVersion;
		if (version <= static_cast<std::uint8_t>(Version::SecondPublishedEdition))
		{
			retVal = static_cast<Version>(version);
		}
		return retVal;
	}

	void TaskControllerClient::on_value_changed_trigger(std::uint16_t elementNumber, std::uint16_t DDI)
	{
		ProcessDataCallbackInfo requestData = { 0, 0, 0, 0, false, false, false };
		LOCK_GUARD(Mutex, clientMutex);

		requestData.ackRequested = false;
		requestData.elementNumber = elementNumber;
		requestData.ddi = DDI;
		requestData.processDataValue = 0;
		queuedValueRequests.push_back(requestData);
	}

	bool TaskControllerClient::request_task_controller_identification() const
	{
		constexpr std::array<std::uint8_t, CAN_DATA_LENGTH> buffer = { static_cast<std::uint8_t>(ProcessDataCommands::TechnicalCapabilities) |
			                                                               (static_cast<std::uint8_t>(TechnicalDataMessageCommands::IdentifyTaskController) << 4),
			                                                             0xFF,
			                                                             0xFF,
			                                                             0xFF,
			                                                             0xFF,
			                                                             0xFF,
			                                                             0xFF,
			                                                             0xFF };
		return CANNetworkManager::CANNetwork.send_can_message(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ProcessData),
		                                                      buffer.data(),
		                                                      CAN_DATA_LENGTH,
		                                                      myControlFunction,
		                                                      nullptr);
	}

} // namespace isobus
