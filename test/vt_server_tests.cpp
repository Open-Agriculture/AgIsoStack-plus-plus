//================================================================================================
/// @file vt_server_tests.cpp
///
/// @brief Unit tests for the VirtualTerminalServer class.
/// @author Open-Agriculture
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <functional>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_general_parameter_group_numbers.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/isobus/isobus_virtual_terminal_server.hpp"
#include "isobus/utility/system_timing.hpp"

#include "helpers/control_function_helpers.hpp"
#include "helpers/messaging_helpers.hpp"
#include "helpers/object_pool_helpers.hpp"
#include "helpers/test_fixture.hpp"

using namespace isobus;

/// @brief Just over the 3 second working set maintenance timeout of ISO 11783-6 4.6.9
static constexpr std::uint32_t JUST_PAST_MAINTENANCE_TIMEOUT_MS = 3001;

class DerivedTestVTServer : public VirtualTerminalServer
{
public:
	struct Suspension
	{
		std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet;
		std::uint8_t errorCodes;
		std::uint16_t parentIDOfFaultingObject;
		std::uint16_t faultingObjectID;
		std::uint8_t objectPoolErrorCodes;
	};

	explicit DerivedTestVTServer(std::shared_ptr<InternalControlFunction> controlFunctionToUse) :
	  VirtualTerminalServer(controlFunctionToUse)
	{
	}

	bool get_is_enough_memory(std::uint32_t requestedMemory) const override
	{
		return requestedMemory <= availableMemory;
	}

	bool reserve_object_pool_memory(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet) override
	{
		reservingWorkingSets.push_back(workingSet);
		objectsWhenReserving.push_back(workingSet->get_object_tree().size());
		parsesFinishedWhenReserving.push_back(parsedWorkingSets.size());
		return reserveSucceeds;
	}

	VTVersion get_version() const override
	{
		return version;
	}

	std::uint8_t get_number_of_navigation_soft_keys() const override
	{
		return 0;
	}

	std::uint8_t get_soft_key_descriptor_x_pixel_width() const override
	{
		return 0;
	}

	std::uint8_t get_soft_key_descriptor_y_pixel_height() const override
	{
		return 0;
	}

	std::uint8_t get_number_of_possible_virtual_soft_keys_in_soft_key_mask() const override
	{
		return 0;
	}

	std::uint8_t get_number_of_physical_soft_keys() const override
	{
		return 0;
	}

	std::uint16_t get_data_mask_area_size_x_pixels() const override
	{
		return 0;
	}

	std::uint16_t get_data_mask_area_size_y_pixels() const override
	{
		return 0;
	}

	void suspend_working_set(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet,
	                         std::uint8_t errorCodes,
	                         std::uint16_t parentIDOfFaultingObject,
	                         std::uint16_t faultingObjectID,
	                         std::uint8_t objectPoolErrorCodes) override
	{
		suspensions.push_back({ workingSet, errorCodes, parentIDOfFaultingObject, faultingObjectID, objectPoolErrorCodes });
		if (onSuspendWorkingSet)
		{
			onSuspendWorkingSet(workingSet);
		}
	}

	SupportedWideCharsErrorCode get_supported_wide_chars(std::uint8_t, std::uint16_t, std::uint16_t, std::uint8_t &numberOfRanges, std::vector<std::uint8_t> &wideCharRangeArray) override
	{
		numberOfRanges = wideCharRangeCount;
		wideCharRangeArray = wideCharRanges;
		return wideCharsErrorCode;
	}

	std::vector<std::array<std::uint8_t, 7>> get_versions(NAME) override
	{
		return versions;
	}

	std::vector<std::array<std::uint8_t, 32>> get_extended_versions(NAME) override
	{
		return extendedVersions;
	}

	std::vector<std::uint8_t> get_supported_objects() const override
	{
		return supportedObjects;
	}

	std::vector<std::uint8_t> load_version(const std::vector<std::uint8_t> &versionLabel, NAME) override
	{
		lastVersionLabel = versionLabel;
		return versionToLoad;
	}

	bool save_version(const std::vector<std::uint8_t> &objectPool, const std::vector<std::uint8_t> &versionLabel, NAME) override
	{
		lastVersionLabel = versionLabel;
		if (saveSucceeds)
		{
			storedVersion.push_back(objectPool);

			// A version stored again moves to the end, as get_versions() lists them in the order they were stored
			if (versionLabel.size() == VERSION_LABEL_SIZE)
			{
				std::array<std::uint8_t, VERSION_LABEL_SIZE> label;
				std::copy(versionLabel.begin(), versionLabel.end(), label.begin());
				versions.erase(std::remove(versions.begin(), versions.end(), label), versions.end());
				versions.push_back(label);
			}
		}
		return saveSucceeds;
	}

	bool delete_version(const std::vector<std::uint8_t> &versionLabel, NAME) override
	{
		lastVersionLabel = versionLabel;
		deletedVersionLabels.push_back(versionLabel);
		storedVersion.clear();
		if (deleteSucceeds)
		{
			versions.erase(std::remove_if(versions.begin(), versions.end(), [&versionLabel](const std::array<std::uint8_t, VERSION_LABEL_SIZE> &label) {
				               return std::equal(label.begin(), label.end(), versionLabel.begin(), versionLabel.end());
			               }),
			               versions.end());
		}
		return deleteSucceeds;
	}

	bool delete_all_versions(std::uint8_t versionLabelLength, NAME) override
	{
		deletedAllVersionsLabelLength = versionLabelLength;
		return deleteSucceeds;
	}

	bool delete_object_pool(NAME) override
	{
		objectPoolDeletionRequests++;
		return true;
	}

	void identify_vt() override
	{
		identifyCount++;
	}

	void handle_unexpected_working_set_shutdown(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet, UnexpectedShutdownReason reason) override
	{
		shutDownWorkingSets.push_back(workingSet);
		shutdownReasons.push_back(reason);
	}

	bool get_is_user_layout_shown() const override
	{
		return userLayoutShown;
	}

	std::uint16_t abort_input(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> ws) override
	{
		abortInputCount++;
		if (abortInputFindsNothing)
		{
			return NULL_OBJECT_ID; // Like a VT that opened no editor for the input
		}
		std::uint16_t id = ws->get_object_open_for_input();

		if (NULL_OBJECT_ID == id)
		{
			id = inputOpenOnlyInApp;
		}
		inputOpenOnlyInApp = NULL_OBJECT_ID;

		if (NULL_OBJECT_ID != id)
		{
			ws->set_object_open_for_input(NULL_OBJECT_ID);
			send_select_input_object_message(id, false, false, ws->get_control_function());
		}
		return id;
	}

	void transferred_object_pool_parse_start(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet) const override
	{
		if (onObjectPoolParseStart)
		{
			onObjectPoolParseStart(workingSet);
		}
	}

	void object_pool_parse_finished(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet, bool success) override
	{
		parsedWorkingSets.push_back(workingSet);
		parseResults.push_back(success);
		activeWorkingSetsWhenParsed.push_back(get_active_working_set());
		if (onObjectPoolParseFinished)
		{
			onObjectPoolParseFinished(workingSet);
		}
	}

	void object_pool_deleted(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet) override
	{
		deletedObjectPools.push_back(workingSet);
		activeWorkingSetsWhenDeleted.push_back(get_active_working_set());
		if (onObjectPoolDeleted)
		{
			onObjectPoolDeleted(workingSet);
		}
	}

	void select_working_set(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet) override
	{
		workingSetsOfferedForSelection.push_back(workingSet);
		if (selectOfferedWorkingSets)
		{
			VirtualTerminalServer::select_working_set(workingSet);
		}
	}

	void control_audio_signal(std::uint8_t activations, std::uint16_t frequencyHz, std::uint16_t onTimeMs, std::uint16_t offTimeMs, std::shared_ptr<ControlFunction> source) override
	{
		audioSignals.push_back({ activations, frequencyHz, onTimeMs, offTimeMs });
		audioSignalSources.push_back(source);
	}

	bool get_is_audio_device_busy(std::shared_ptr<ControlFunction>) const override
	{
		return audioDeviceBusy;
	}

	void set_audio_volume(std::uint8_t volumePercent, std::shared_ptr<ControlFunction> source) override
	{
		audioVolumes.push_back(volumePercent);
		audioVolumeSources.push_back(source);
	}

	void on_update_needed() override
	{
		updateNeededCalls++;
	}

	std::uint8_t check_preferred_assignment(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet,
	                                        const std::vector<std::uint8_t> &data,
	                                        std::uint16_t &faultyFunctionObjectID) override
	{
		preferredAssignmentWorkingSets.push_back(workingSet);
		preferredAssignmentCommands.push_back(data);
		preferredAssignmentFaultyIDsWhenCalled.push_back(faultyFunctionObjectID);
		if (!preferredAssignmentIsChecked)
		{
			return VirtualTerminalServer::check_preferred_assignment(workingSet, data, faultyFunctionObjectID);
		}
		faultyFunctionObjectID = preferredAssignmentFaultyFunctionObjectID;
		return preferredAssignmentErrorBitfield;
	}

	void run_update()
	{
		update();
	}

	void wait_for_object_pool_to_parse(std::size_t workingSetIndex = 0)
	{
		for (std::uint_fast8_t attempt = 0; attempt < 200; attempt++)
		{
			const auto state = managedWorkingSetList.at(workingSetIndex)->get_object_pool_processing_state();

			if ((VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Success == state) ||
			    (VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Fail == state))
			{
				break;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}
	}

	void add_managed_working_set(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet)
	{
		managedWorkingSetList.push_back(workingSet);
	}

	bool execute_macro_for_test(std::uint16_t objectID, std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet)
	{
		return execute_macro(objectID, workingSet);
	}

	using VirtualTerminalServer::busyCodesBitfield;
	using VirtualTerminalServer::DEFAULT_MAX_RX_QUEUE_SIZE_BYTES;
	using VirtualTerminalServer::managedWorkingSetList;
	using PreferredAssignmentErrorBit = VirtualTerminalServer::PreferredAssignmentErrorBit; // An alias, as MSVC rejects a using-declaration of a protected nested enum
	using VirtualTerminalServer::process_rx_messages;
	using VirtualTerminalServer::send_capture_screen_response;
	using VirtualTerminalServer::send_control_audio_signal_termination;
	using VirtualTerminalServer::send_status_message;
	using VirtualTerminalServer::store_rx_message;

	SupportedWideCharsErrorCode wideCharsErrorCode = static_cast<SupportedWideCharsErrorCode>(0);
	std::uint8_t wideCharRangeCount = 0;
	std::vector<std::uint8_t> wideCharRanges;
	std::vector<std::uint8_t> versionToLoad;
	VTVersion version = VTVersion::Version3;
	bool saveSucceeds = true;
	std::uint32_t availableMemory = 0xFFFFFFFF;
	bool reserveSucceeds = true;
	std::vector<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> reservingWorkingSets;
	std::vector<std::size_t> objectsWhenReserving; ///< The size of the object tree that reserve_object_pool_memory() saw
	std::vector<std::size_t> parsesFinishedWhenReserving; ///< The object_pool_parse_finished() calls before reserve_object_pool_memory()
	bool deleteSucceeds = true;
	std::uint8_t deletedAllVersionsLabelLength = 0;
	std::vector<std::array<std::uint8_t, 32>> extendedVersions;
	static constexpr std::size_t VERSION_LABEL_SIZE = 7;
	std::vector<std::uint8_t> lastVersionLabel;
	std::vector<std::vector<std::uint8_t>> storedVersion;
	std::vector<std::array<std::uint8_t, VERSION_LABEL_SIZE>> versions; ///< The 7 byte labels stored, in the order they were stored
	std::vector<std::vector<std::uint8_t>> deletedVersionLabels;
	std::vector<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> shutDownWorkingSets;
	std::vector<UnexpectedShutdownReason> shutdownReasons;
	std::vector<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> parsedWorkingSets;
	std::vector<bool> parseResults;
	std::vector<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> activeWorkingSetsWhenParsed;
	std::vector<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> workingSetsOfferedForSelection;
	bool selectOfferedWorkingSets = true;
	bool userLayoutShown = false;
	std::vector<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> deletedObjectPools;
	std::vector<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> activeWorkingSetsWhenDeleted;
	std::vector<Suspension> suspensions;
	std::uint_fast8_t abortInputCount = 0;
	bool abortInputFindsNothing = false;
	std::uint_fast8_t identifyCount = 0;
	std::uint16_t inputOpenOnlyInApp = NULL_OBJECT_ID; ///< An input the app has open without calling set_object_open_for_input(), like a VT built against an older stack
	std::function<void(std::shared_ptr<VirtualTerminalServerManagedWorkingSet>)> onObjectPoolParseStart;
	std::function<void(std::shared_ptr<VirtualTerminalServerManagedWorkingSet>)> onObjectPoolParseFinished;
	std::function<void(std::shared_ptr<VirtualTerminalServerManagedWorkingSet>)> onObjectPoolDeleted;
	std::function<void(std::shared_ptr<VirtualTerminalServerManagedWorkingSet>)> onSuspendWorkingSet;
	std::uint_fast8_t objectPoolDeletionRequests = 0;
	std::vector<std::uint8_t> supportedObjects;
	bool audioDeviceBusy = false;
	std::vector<std::array<std::uint16_t, 4>> audioSignals;
	std::vector<std::shared_ptr<ControlFunction>> audioSignalSources;
	std::vector<std::uint8_t> audioVolumes;
	std::vector<std::shared_ptr<ControlFunction>> audioVolumeSources;
	std::atomic<std::uint32_t> updateNeededCalls = { 0 };
	bool preferredAssignmentIsChecked = false; ///< False to leave check_preferred_assignment() to the base class
	std::uint8_t preferredAssignmentErrorBitfield = 0;
	std::uint16_t preferredAssignmentFaultyFunctionObjectID = NULL_OBJECT_ID;
	std::vector<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> preferredAssignmentWorkingSets;
	std::vector<std::vector<std::uint8_t>> preferredAssignmentCommands;
	std::vector<std::uint16_t> preferredAssignmentFaultyIDsWhenCalled;
};

class VirtualTerminalServerMessagingTest : public AgIsoStackTestFixture
{
protected:
	/// @brief Injects a message from the client and lets the network manager deliver it, without the server processing it
	static void receive_from_client_without_processing(std::shared_ptr<InternalControlFunction> server,
	                                                   std::shared_ptr<ControlFunction> client,
	                                                   std::initializer_list<std::uint8_t> data)
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(7,
		                                                                                                   static_cast<std::uint32_t>(CANLibParameterGroupNumber::ECUtoVirtualTerminal),
		                                                                                                   server,
		                                                                                                   client,
		                                                                                                   data));
		CANNetworkManager::CANNetwork.update();
	}

	void receive_from_client(std::shared_ptr<InternalControlFunction> server,
	                         std::shared_ptr<ControlFunction> client,
	                         std::initializer_list<std::uint8_t> data)
	{
		receive_from_client_without_processing(server, client, data);
		serverToDrain->process_rx_messages();
	}

	// Version 2 and prior clients have to send this before they can be managed
	void receive_working_set_master_from_client(std::shared_ptr<ControlFunction> client)
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(5,
		                                                                                                             static_cast<std::uint32_t>(CANLibParameterGroupNumber::WorkingSetMaster),
		                                                                                                             client,
		                                                                                                             { 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
		CANNetworkManager::CANNetwork.update();
		serverToDrain->process_rx_messages();
	}

	/// @brief Sends a payload through the transport protocol and lets the network manager deliver it, without the server processing it
	static void receive_tp_from_client_without_processing(std::shared_ptr<InternalControlFunction> server,
	                                                      std::shared_ptr<ControlFunction> client,
	                                                      const std::vector<std::uint8_t> &payload)
	{
		const auto size = static_cast<std::uint16_t>(payload.size());
		const auto numberOfPackets = static_cast<std::uint8_t>((size + 6) / 7);

		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(7,
		                                                                                                   static_cast<std::uint32_t>(CANLibParameterGroupNumber::TransportProtocolConnectionManagement),
		                                                                                                   server,
		                                                                                                   client,
		                                                                                                   { 0x10, static_cast<std::uint8_t>(size & 0xFF), static_cast<std::uint8_t>(size >> 8), numberOfPackets, 0xFF, 0x00, 0xE7, 0x00 }));
		CANNetworkManager::CANNetwork.update();

		for (std::uint8_t packet = 0; packet < numberOfPackets; packet++)
		{
			auto frame = test_helpers::create_message_frame(7,
			                                                static_cast<std::uint32_t>(CANLibParameterGroupNumber::TransportProtocolDataTransfer),
			                                                server,
			                                                client,
			                                                { static_cast<std::uint8_t>(packet + 1), 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
			for (std::size_t i = 0; (i < 7) && ((packet * 7U + i) < size); i++)
			{
				frame.data[i + 1] = payload[packet * 7U + i];
			}
			CANNetworkManager::CANNetwork.process_receive_can_message_frame(frame);
			CANNetworkManager::CANNetwork.update();
		}
	}

	void receive_tp_from_client(std::shared_ptr<InternalControlFunction> server,
	                            std::shared_ptr<ControlFunction> client,
	                            const std::vector<std::uint8_t> &payload)
	{
		receive_tp_from_client_without_processing(server, client, payload);
		serverToDrain->process_rx_messages();
	}

	static std::vector<std::uint8_t> extended_version_command(std::uint8_t function, const std::string &label)
	{
		std::vector<std::uint8_t> command(33, ' ');
		command[0] = function;
		std::copy(label.begin(), label.end(), command.begin() + 1);
		return command;
	}

	/// @brief Returns the 8 data bytes of a frame
	static std::vector<std::uint8_t> payload_of(const CANMessageFrame &frame)
	{
		return std::vector<std::uint8_t>(frame.data, frame.data + 8);
	}

	static std::uint8_t get_pdu_format(const CANMessageFrame &frame)
	{
		return static_cast<std::uint8_t>(frame.identifier >> 16);
	}

	bool read_tp_from_server(VirtualCANPlugin &plugin,
	                         std::shared_ptr<InternalControlFunction> server,
	                         std::shared_ptr<ControlFunction> client,
	                         std::vector<std::uint8_t> &payload)
	{
		CANMessageFrame frame = {};
		bool foundRequestToSend = false;
		std::uint16_t size = 0;

		for (std::uint_fast8_t attempt = 0; (attempt < 50) && (!foundRequestToSend); attempt++)
		{
			CANNetworkManager::CANNetwork.update();
			time_source.update_for_ms(5);
			while ((!foundRequestToSend) && plugin.read_frame(frame, 10))
			{
				foundRequestToSend = (0xEC == get_pdu_format(frame)) && (0x10 == frame.data[0]);
			}
		}

		if (foundRequestToSend)
		{
			const CANMessageFrame requestToSend = frame;
			size = static_cast<std::uint16_t>(requestToSend.data[1] | (requestToSend.data[2] << 8));
			CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(7,
			                                                                                                   static_cast<std::uint32_t>(CANLibParameterGroupNumber::TransportProtocolConnectionManagement),
			                                                                                                   server,
			                                                                                                   client,
			                                                                                                   { 0x11, requestToSend.data[3], 0x01, 0xFF, 0xFF, requestToSend.data[5], requestToSend.data[6], requestToSend.data[7] }));

			for (std::uint_fast8_t attempt = 0; (attempt < 50) && (payload.size() < size); attempt++)
			{
				CANNetworkManager::CANNetwork.update();
				time_source.update_for_ms(5);
				while ((payload.size() < size) && plugin.read_frame(frame, 10))
				{
					if (0xEB == get_pdu_format(frame))
					{
						payload.insert(payload.end(), frame.data + 1, frame.data + 8);
					}
				}
			}
			payload.resize(std::min<std::size_t>(payload.size(), size));
			// Without this ack the server refuses the next session
			CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(7,
			                                                                                                   static_cast<std::uint32_t>(CANLibParameterGroupNumber::TransportProtocolConnectionManagement),
			                                                                                                   server,
			                                                                                                   client,
			                                                                                                   { 0x13, requestToSend.data[1], requestToSend.data[2], requestToSend.data[3], 0xFF, requestToSend.data[5], requestToSend.data[6], requestToSend.data[7] }));
			CANNetworkManager::CANNetwork.update();
		}
		return foundRequestToSend && (payload.size() == size);
	}

	bool poll_for_response(DerivedTestVTServer &server,
	                       VirtualCANPlugin &plugin,
	                       std::uint8_t function,
	                       CANMessageFrame &responseFrame,
	                       std::uint_fast8_t attempts = 50)
	{
		bool foundResponse = false;

		// The pool is parsed on a worker thread, so the response only goes out once that thread finishes
		for (std::uint_fast8_t attempt = 0; (attempt < attempts) && (!foundResponse); attempt++)
		{
			server.run_update();
			time_source.update_for_ms(5);

			while ((!foundResponse) && plugin.read_frame(responseFrame, 10))
			{
				// Address claims are on the bus too, and a NAME can start with the function code
				foundResponse = (0xE6 == get_pdu_format(responseFrame)) && (function == responseFrame.data[0]);
			}
		}
		return foundResponse;
	}

	bool read_status_message(const DerivedTestVTServer &server, VirtualCANPlugin &plugin, CANMessageFrame &statusFrame)
	{
		bool foundStatus = false;

		plugin.clear_queue();
		server.send_status_message();
		time_source.update_for_ms(5);
		while ((!foundStatus) && plugin.read_frame(statusFrame, 10))
		{
			foundStatus = (0xFE == statusFrame.data[0]);
		}
		return foundStatus;
	}

	bool is_nacked(std::shared_ptr<InternalControlFunction> server,
	               std::shared_ptr<ControlFunction> client,
	               VirtualCANPlugin &plugin,
	               std::initializer_list<std::uint8_t> data)
	{
		CANMessageFrame frame = {};
		bool foundNack = false;

		plugin.clear_queue();
		receive_from_client(server, client, data);
		time_source.update_for_ms(5);
		while ((!foundNack) && plugin.read_frame(frame, 10))
		{
			foundNack = (0xE8 == get_pdu_format(frame)) && (0x01 == frame.data[0]);
		}
		return foundNack;
	}

	// Probes with a Change Numeric Value for the null object ID, which changes nothing in a managed working set
	bool is_managed(std::shared_ptr<InternalControlFunction> server, std::shared_ptr<ControlFunction> client, VirtualCANPlugin &plugin)
	{
		return !is_nacked(server, client, plugin, { 0xA8, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00 });
	}

	void receive_working_set_member_from_client(std::shared_ptr<ControlFunction> master, std::shared_ptr<ControlFunction> member)
	{
		const std::uint64_t memberName = member->get_NAME().get_full_name();
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(5,
		                                                                                                             static_cast<std::uint32_t>(CANLibParameterGroupNumber::WorkingSetMember),
		                                                                                                             master,
		                                                                                                             { static_cast<std::uint8_t>(memberName),
		                                                                                                               static_cast<std::uint8_t>(memberName >> 8),
		                                                                                                               static_cast<std::uint8_t>(memberName >> 16),
		                                                                                                               static_cast<std::uint8_t>(memberName >> 24),
		                                                                                                               static_cast<std::uint8_t>(memberName >> 32),
		                                                                                                               static_cast<std::uint8_t>(memberName >> 40),
		                                                                                                               static_cast<std::uint8_t>(memberName >> 48),
		                                                                                                               static_cast<std::uint8_t>(memberName >> 56) }));
		CANNetworkManager::CANNetwork.update();
		serverToDrain->process_rx_messages();
	}

	void receive_working_set_master_with_members_from_client(std::shared_ptr<ControlFunction> master, std::uint8_t workingSetSize)
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(5,
		                                                                                                             static_cast<std::uint32_t>(CANLibParameterGroupNumber::WorkingSetMaster),
		                                                                                                             master,
		                                                                                                             { workingSetSize, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
		CANNetworkManager::CANNetwork.update();
		serverToDrain->process_rx_messages();
	}

	// A master announces one member and starts its working set with the given version, then the member sends a request
	bool read_response_destination_for_member(std::uint8_t serverAddress,
	                                          VirtualTerminalBase::VTVersion vtVersion,
	                                          std::uint8_t workingSetVersion,
	                                          bool announceMember,
	                                          std::uint8_t &masterAddress,
	                                          std::uint8_t &memberAddress,
	                                          std::uint8_t &destination,
	                                          std::function<void(DerivedTestVTServer &, std::shared_ptr<ControlFunction>, std::shared_ptr<ControlFunction>)> beforeRequest,
	                                          std::initializer_list<std::uint8_t> request)
	{
		VirtualCANPlugin testPlugin;
		testPlugin.open();

		CANHardwareInterface::set_number_of_can_channels(1);
		CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
		CANHardwareInterface::start(false);

		auto internalECU = test_helpers::claim_internal_control_function(serverAddress, 0, time_source);
		auto master = test_helpers::force_claim_partnered_control_function(serverAddress + 1, 0);
		auto member = test_helpers::force_claim_partnered_control_function(serverAddress + 2, 0);
		masterAddress = master->get_address();
		memberAddress = member->get_address();

		DerivedTestVTServer serverUnderTest(internalECU);
		serverUnderTest.version = vtVersion;
		serverUnderTest.initialize();
		serverToDrain = &serverUnderTest;

		receive_working_set_master_with_members_from_client(master, 0x02);
		if (announceMember)
		{
			receive_working_set_member_from_client(master, member);
		}
		receive_from_client(internalECU, master, { 0xFF, 0x01, workingSetVersion, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		if (beforeRequest)
		{
			beforeRequest(serverUnderTest, master, member);
		}

		testPlugin.clear_queue();
		receive_from_client(internalECU, member, request);

		CANMessageFrame response = {};
		const bool foundResponse = poll_for_response(serverUnderTest, testPlugin, *request.begin(), response);
		destination = static_cast<std::uint8_t>(response.identifier >> 8);
		CANHardwareInterface::stop();
		serverToDrain = nullptr;
		return foundResponse;
	}

	// The member asks for the number of soft keys
	bool read_soft_keys_response_destination_for_member(std::uint8_t serverAddress,
	                                                    VirtualTerminalBase::VTVersion vtVersion,
	                                                    std::uint8_t workingSetVersion,
	                                                    bool announceMember,
	                                                    std::uint8_t &masterAddress,
	                                                    std::uint8_t &memberAddress,
	                                                    std::uint8_t &destination,
	                                                    std::function<void(DerivedTestVTServer &, std::shared_ptr<ControlFunction>, std::shared_ptr<ControlFunction>)> beforeRequest = nullptr)
	{
		return read_response_destination_for_member(serverAddress, vtVersion, workingSetVersion, announceMember, masterAddress, memberAddress, destination, beforeRequest, { 0xC2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	}

	bool read_status_busy_codes(const DerivedTestVTServer &server, VirtualCANPlugin &plugin, std::uint8_t &busyCodes)
	{
		CANMessageFrame statusFrame = {};
		const bool foundStatus = read_status_message(server, plugin, statusFrame);
		busyCodes = statusFrame.data[6];
		return foundStatus;
	}

	DerivedTestVTServer *serverToDrain = nullptr; ///< The server the receive helpers drain, set by fixtures that own one
};

/// @brief An object pool with a selectable Working Set
static const std::vector<std::uint8_t> SELECTABLE_OBJECT_POOL = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF };

/// @brief The selectable pool with Output Polygon 2 (100x50, points (0,0) (100,0) (33,17)), Output Line 3 (10x20, direction 0)
/// and Macro 5, which Line 3 runs On Change End Point to resize Polygon 2 to 7x8
static const std::vector<std::uint8_t> POLYGON_AND_LINE_OBJECT_POOL = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF, 0x02, 0x00, 0x10, 0x64, 0x00, 0x32, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x03, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x21, 0x00, 0x11, 0x00, 0x03, 0x00, 0x0D, 0xFF, 0xFF, 0x0A, 0x00, 0x14, 0x00, 0x00, 0x01, 0x12, 0x05, 0x05, 0x00, 0x1C, 0x08, 0x00, 0xA6, 0x02, 0x00, 0x07, 0x00, 0x08, 0x00, 0xFF };

/// @brief Working Set 0 holds Object Pointer 1; Data Mask 1000 holds disabled Input Boolean 4 and hidden Container 2 (Input Boolean 3); Input Boolean 5 is on no mask
static const std::vector<std::uint8_t> INPUT_AND_CONTAINER_OBJECT_POOL = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF, 0xE8, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x03, 0x0A, 0x00, 0x0A, 0x00, 0x01, 0x01, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x07, 0x00, 0x0A, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x01, 0x00, 0x04, 0x00, 0x07, 0x00, 0x0A, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x05, 0x00, 0x07, 0x00, 0x0A, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x01, 0x00 };

/// @brief The selectable pool with String Variable 0x55F0 ("AB"), String Variable 0x55F1 (a WideString), Object Pointer 0x20 (NULL),
/// Number Variable 0x21, Macro 0x40 (labels object 1 with designator 0x20) and Object Label Reference List 0x30,
/// which labels object 0xA029 (no text, no designator) and object 1 (String Variable 0x55F0, font type 0, designator 0x20)
static const std::vector<std::uint8_t> OBJECT_LABEL_OBJECT_POOL = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF, 0xF0, 0x55, 0x16, 0x02, 0x00, 'A', 'B', 0xF1, 0x55, 0x16, 0x04, 0x00, 0xFF, 0xFE, 0x41, 0x00, 0x20, 0x00, 0x1B, 0xFF, 0xFF, 0x21, 0x00, 0x15, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x1C, 0x08, 0x00, 0xB5, 0x01, 0x00, 0xFF, 0xFF, 0x07, 0x20, 0x00, 0x30, 0x00, 0x28, 0x02, 0x00, 0x29, 0xA0, 0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0x01, 0x00, 0xF0, 0x55, 0x00, 0x20, 0x00 };

/// @brief Polygon 2 (100x50); Input Boolean 4 (enabled) runs Macro 6 On Enable, Macro 7 On Disable and Macro 11 On ESC;
/// Font Attributes 8, Line Attributes 9 and Fill Attributes 10 run Macro 6 on their change command.
/// Macros 6, 7 and 11 change the size of Polygon 2 to 7x8, 9x10 and 11x12.
static const std::vector<std::uint8_t> MACRO_EVENT_OBJECT_POOL = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF, 0x02, 0x00, 0x10, 0x64, 0x00, 0x32, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x03, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x21, 0x00, 0x11, 0x00, 0x04, 0x00, 0x07, 0x00, 0x0A, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x01, 0x03, 0x05, 0x06, 0x06, 0x07, 0x15, 0x0B, 0x08, 0x00, 0x17, 0x00, 0x00, 0x00, 0x00, 0x01, 0x0B, 0x06, 0x09, 0x00, 0x18, 0x00, 0x01, 0xFF, 0xFF, 0x01, 0x0C, 0x06, 0x0A, 0x00, 0x19, 0x00, 0x00, 0xFF, 0xFF, 0x01, 0x0D, 0x06, 0x06, 0x00, 0x1C, 0x08, 0x00, 0xA6, 0x02, 0x00, 0x07, 0x00, 0x08, 0x00, 0xFF, 0x07, 0x00, 0x1C, 0x08, 0x00, 0xA6, 0x02, 0x00, 0x09, 0x00, 0x0A, 0x00, 0xFF, 0x0B, 0x00, 0x1C, 0x08, 0x00, 0xA6, 0x02, 0x00, 0x0B, 0x00, 0x0C, 0x00, 0xFF };

/// @brief Output String 0x9C43 (40x8, "xyz") runs Macro 3 On Change Value, Macro 6 On Change Attribute, Macro 9 On Change Size
/// and Macro 12 On Change Background Colour. Macro 3 changes its width to 50, Macro 6 its size to 78x8, Macro 9 its background
/// colour to 14 and Macro 12 sets Number Variable 0x1B58 to 1, so each macro raises the event of the next one (AEF test 11452).
static const std::vector<std::uint8_t> MACRO_CHAIN_OBJECT_POOL = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF, 0x08, 0x00, 0x17, 0x00, 0x00, 0x00, 0x00, 0x00, 0x43, 0x9C, 0x0B, 0x28, 0x00, 0x08, 0x00, 0x01, 0x08, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x03, 0x00, 0x78, 0x79, 0x7A, 0x04, 0x10, 0x03, 0x09, 0x06, 0x0F, 0x09, 0x0A, 0x0C, 0x58, 0x1B, 0x15, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x1C, 0x08, 0x00, 0xAF, 0x43, 0x9C, 0x01, 0x32, 0x00, 0x00, 0x00, 0x06, 0x00, 0x1C, 0x08, 0x00, 0xA6, 0x43, 0x9C, 0x4E, 0x00, 0x08, 0x00, 0xFF, 0x09, 0x00, 0x1C, 0x08, 0x00, 0xA7, 0x43, 0x9C, 0x0E, 0xFF, 0xFF, 0xFF, 0xFF, 0x0C, 0x00, 0x1C, 0x08, 0x00, 0xA8, 0x58, 0x1B, 0xFF, 0x01, 0x00, 0x00, 0x00 };

/// @brief A VT server on a virtual bus with one connected client
class VirtualTerminalServerBusTest : public VirtualTerminalServerMessagingTest
{
protected:
	void expect_vt_to_client_frame(const CANMessageFrame &frame) const
	{
		const CANIdentifier identifier(frame.identifier);
		EXPECT_TRUE(frame.isExtendedFrame);
		EXPECT_EQ(static_cast<std::uint32_t>(CANLibParameterGroupNumber::VirtualTerminalToECU), identifier.get_parameter_group_number());
		EXPECT_EQ(internalECU->get_address(), identifier.get_source_address());
		EXPECT_EQ(client->get_address(), identifier.get_destination_address());
	}

	void expect_select_input_object_message(bool selected, bool openForInput, const std::vector<std::uint8_t> &expected)
	{
		testPlugin.clear_queue();
		ASSERT_TRUE(server->send_select_input_object_message(0x1234, selected, openForInput, client));
		time_source.update_for_ms(5);

		CANMessageFrame frame = {};
		ASSERT_TRUE(testPlugin.read_frame(frame));
		ASSERT_EQ(CAN_DATA_LENGTH, frame.dataLength);
		expect_vt_to_client_frame(frame);
		const std::vector<std::uint8_t> actual(frame.data, frame.data + expected.size());
		EXPECT_EQ(expected, actual);
	}

	void SetUp() override
	{
		VirtualTerminalServerMessagingTest::SetUp();
		testPlugin.open();

		CANHardwareInterface::set_number_of_can_channels(1);
		CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
		CANHardwareInterface::start(false);

		internalECU = test_helpers::claim_internal_control_function(0x26, 0, time_source);
		client = test_helpers::force_claim_partnered_control_function(0x81, 0);
		server.reset(new DerivedTestVTServer(internalECU));
		server->initialize();
		serverToDrain = server.get();
		testPlugin.clear_queue();
	}

	void TearDown() override
	{
		CANHardwareInterface::stop();
		serverToDrain = nullptr;
		server->join_parsing_threads();
		server.reset();
		VirtualTerminalServerMessagingTest::TearDown();
	}

	/// @brief Connects the uploader and sends it the pool, returns true when the End of Object Pool response reports no error
	bool upload_pool(const std::vector<std::uint8_t> &pool, std::shared_ptr<ControlFunction> uploader = nullptr, std::uint8_t workingSetVersion = 3)
	{
		CANMessageFrame response = {};

		if (nullptr == uploader)
		{
			uploader = client;
		}
		receive_from_client(internalECU, uploader, { 0xFF, 0x01, workingSetVersion, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		receive_tp_from_client(internalECU, uploader, pool);
		receive_from_client(internalECU, uploader, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		testPlugin.clear_queue();
		return poll_for_response(*server, testPlugin, 0x12, response) && (0x00 == response.data[1]);
	}

	/// @brief Waits until the server's on_update_needed() was called at least expectedCalls times in total
	/// @details Waits in real time, not on the test time source, because the parsing thread calls the hook
	bool wait_for_pending_hook_calls(std::uint32_t expectedCalls)
	{
		for (std::uint_fast16_t attempt = 0; (attempt < 1000) && (server->updateNeededCalls < expectedCalls); attempt++)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
		return server->updateNeededCalls >= expectedCalls;
	}

	/// @brief Makes the server answer Load Version with the VT3 test pool
	void load_vt3_pool_into_server()
	{
		server->versionToLoad = test_helpers::read_vt3_test_pool();
		ASSERT_FALSE(server->versionToLoad.empty());
	}

	/// @brief Sends a command from the client and polls for the VT's response, by default the one carrying the command's own function code
	bool send_and_poll(std::initializer_list<std::uint8_t> command, CANMessageFrame &response, std::uint8_t responseFunction = 0)
	{
		receive_from_client(internalECU, client, command);
		return poll_for_response(*server, testPlugin, (0 == responseFunction) ? *command.begin() : responseFunction, response);
	}

	/// @brief Runs update() a few times and counts the VT to ECU frames with this function code and the NACKs the server sent
	void count_responses_and_nacks(std::uint8_t function, std::uint32_t &responses, std::uint32_t &nacks)
	{
		CANMessageFrame frame = {};

		responses = 0;
		nacks = 0;
		for (std::uint_fast8_t attempt = 0; attempt < 10; attempt++)
		{
			server->run_update();
			time_source.update_for_ms(5);
			while (testPlugin.read_frame(frame, 10))
			{
				if ((0xE6 == get_pdu_format(frame)) && (function == frame.data[0]))
				{
					responses++;
				}
				else if ((0xE8 == get_pdu_format(frame)) && (0x01 == frame.data[0]))
				{
					nacks++;
				}
			}
		}
	}

	/// @brief Connects the client and drops its object pool transfer, as if the queue was full
	void drop_object_pool_transfer()
	{
		receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		server->set_max_rx_queue_size(1);
		receive_from_client_without_processing(internalECU, client, { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF });
		receive_tp_from_client_without_processing(internalECU, client, SELECTABLE_OBJECT_POOL);
		server->process_rx_messages();
		server->set_max_rx_queue_size(DerivedTestVTServer::DEFAULT_MAX_RX_QUEUE_SIZE_BYTES);
	}

	/// @brief Checks that suspend_working_set() was called once, for the only working set, with the given response fields
	void expect_single_suspension(std::uint8_t errorCodes, std::uint16_t parentIDOfFaultingObject, std::uint16_t faultingObjectID, std::uint8_t objectPoolErrorCodes) const
	{
		ASSERT_EQ(1U, server->suspensions.size());
		EXPECT_EQ(server->managedWorkingSetList.front(), server->suspensions.front().workingSet);
		EXPECT_EQ(errorCodes, server->suspensions.front().errorCodes);
		EXPECT_EQ(parentIDOfFaultingObject, server->suspensions.front().parentIDOfFaultingObject);
		EXPECT_EQ(faultingObjectID, server->suspensions.front().faultingObjectID);
		EXPECT_EQ(objectPoolErrorCodes, server->suspensions.front().objectPoolErrorCodes);
	}

	/// @brief Names a hook call for the order log, like "deleted:82" for the working set at address 0x82
	static std::string describe_hook_call(const char *hook, const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet)
	{
		char text[32];

		std::snprintf(text, sizeof(text), "%s:%x", hook, static_cast<unsigned>(workingSet->get_control_function()->get_address()));
		return text;
	}

	VirtualCANPlugin testPlugin;
	std::shared_ptr<InternalControlFunction> internalECU;
	std::shared_ptr<PartneredControlFunction> client;
	std::unique_ptr<DerivedTestVTServer> server;
	const std::vector<std::uint8_t> selectablePoolObjects = { SELECTABLE_OBJECT_POOL.begin() + 1, SELECTABLE_OBJECT_POOL.end() }; ///< The selectable pool as it is stored, without the function code
};

TEST_F(VirtualTerminalServerBusTest, NackForUnmanagedWorkingSetIsSentToTheWorkingSetMasterNotGlobally)
{
	EXPECT_TRUE(server->get_initialized());

	// An End of Object Pool message from a client that never registered with the server should be
	// NACKed (it is connection-dependent, unlike the stateless Get Memory/Hardware/etc. messages),
	// and per ISO 11783-6:2014 4.6.9 that NACK must be sent to the working set master, not broadcast.
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	CANMessageFrame nackFrame = {};
	time_source.update_for_ms(5);
	ASSERT_TRUE(testPlugin.read_frame(nackFrame));

	const std::uint32_t expectedUnicastIdentifier = test_helpers::create_ext_can_id(static_cast<std::uint8_t>(CANIdentifier::CANPriority::PriorityDefault6),
	                                                                                static_cast<std::uint32_t>(CANLibParameterGroupNumber::Acknowledge),
	                                                                                client,
	                                                                                internalECU);
	EXPECT_EQ(expectedUnicastIdentifier, nackFrame.identifier);
	EXPECT_EQ(0x01, nackFrame.data[0]); // Negative Acknowledgement
	EXPECT_EQ(client->get_address(), nackFrame.data[4]); // Address of the CF the NACK is about
}

TEST_F(VirtualTerminalServerBusTest, BroadcastFromUnmanagedClientIsNotNacked)
{
	// An input unit broadcasts its Auxiliary Input Type 2 Maintenance message before it connects (ISO 11783-6 J.7.10).
	// A NACK makes it drop the connection it is starting.
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(3,
	                                                                                                             static_cast<std::uint32_t>(CANLibParameterGroupNumber::ECUtoVirtualTerminal),
	                                                                                                             client,
	                                                                                                             { 0x23, 0x34, 0x12, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.update();
	server->process_rx_messages();
	time_source.update_for_ms(5);

	CANMessageFrame frame = {};
	bool foundNack = false;
	while (testPlugin.read_frame(frame, 10))
	{
		foundNack = foundNack || ((0xE8 == get_pdu_format(frame)) && (0x01 == frame.data[0]));
	}
	EXPECT_FALSE(foundNack);

	// The same client is still NACKed for a message sent to the VT
	EXPECT_TRUE(is_nacked(internalECU, client, testPlugin, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
}

TEST_F(VirtualTerminalServerBusTest, LanguageCommandFromAnotherControlFunctionKeepsTheOperatorsSettings)
{
	const auto languageCommandPGN = static_cast<std::uint32_t>(CANLibParameterGroupNumber::LanguageCommand);
	auto &languageCommandInterface = server->get_language_command_interface();
	languageCommandInterface.set_language_code("en");
	languageCommandInterface.set_country_code("US");
	languageCommandInterface.set_commanded_area_units(LanguageCommandInterface::AreaUnits::ImperialUS);
	languageCommandInterface.set_commanded_mass_units(LanguageCommandInterface::MassUnits::US);
	languageCommandInterface.initialize();

	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(6, languageCommandPGN, client, { 'd', 'e', 0x00, 0x00, 0x00, 0x00, 'D', 'E' }));
	CANNetworkManager::CANNetwork.update();
	time_source.update_for_ms(5);
	testPlugin.clear_queue();

	// The VT still answers a request, with the settings the operator selected
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_pgn_request(languageCommandPGN, client, internalECU));
	CANNetworkManager::CANNetwork.update();
	time_source.update_for_ms(5);

	CANMessageFrame frame = {};
	ASSERT_TRUE(testPlugin.read_frame(frame));
	EXPECT_EQ(languageCommandPGN, CANIdentifier(frame.identifier).get_parameter_group_number());
	const std::vector<std::uint8_t> expected = { 'e', 'n', 0x50, 0x03, 0x12, 0x00, 'U', 'S' };
	EXPECT_EQ(expected, std::vector<std::uint8_t>(frame.data, frame.data + frame.dataLength));
}

TEST_F(VirtualTerminalServerBusTest, ShortWorkingSetMemberFrameStartingWithChangeStringValueIsIgnored)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(5,
	                                                                                                             static_cast<std::uint32_t>(CANLibParameterGroupNumber::WorkingSetMember),
	                                                                                                             client,
	                                                                                                             { 0xB3, 0x01, 0x02, 0x03, 0x04, 0x05 }));
	CANNetworkManager::CANNetwork.update();

	EXPECT_NO_THROW(server->process_rx_messages());
	EXPECT_EQ(1U, server->managedWorkingSetList.size());
}

TEST_F(VirtualTerminalServerBusTest, CommandsAreDroppedWhenTheQueueIsFull)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->set_max_rx_queue_size(1);
	testPlugin.clear_queue();

	receive_from_client_without_processing(internalECU, client, { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF });
	receive_from_client_without_processing(internalECU, client, { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF });

	std::uint32_t responses = 0;
	std::uint32_t nacks = 0;
	count_responses_and_nacks(0xC0, responses, nacks);

	EXPECT_EQ(1U, responses);
	EXPECT_EQ(0U, nacks);
}

TEST_F(VirtualTerminalServerBusTest, AMessageLargerThanTheLimitIsQueuedWhenTheQueueIsEmpty)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->set_max_rx_queue_size(1);
	testPlugin.clear_queue();

	receive_from_client_without_processing(internalECU, client, { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF });

	std::uint32_t responses = 0;
	std::uint32_t nacks = 0;
	count_responses_and_nacks(0xC0, responses, nacks);

	EXPECT_EQ(1U, responses);
	EXPECT_EQ(0U, nacks);
}

TEST_F(VirtualTerminalServerBusTest, DroppedObjectPoolTransferFailsEndOfObjectPool)
{
	drop_object_pool_transfer();
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	CANMessageFrame response = {};
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));
	EXPECT_EQ(0x02, response.data[1]); // VT ran out of memory during transfer
	EXPECT_EQ(0x08, response.data[6]); // Object pool was deleted from volatile memory
	EXPECT_EQ(1U, server->deletedObjectPools.size());
	EXPECT_TRUE(server->parsedWorkingSets.empty());
	expect_single_suspension(0x02, NULL_OBJECT_ID, NULL_OBJECT_ID, 0x08);
}

TEST_F(VirtualTerminalServerBusTest, GetMemoryResponseReportsNotEnoughMemoryAboveTheApplicationLimit)
{
	server->availableMemory = 0x1000;
	CANMessageFrame response = {};

	ASSERT_TRUE(send_and_poll({ 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF }, response));
	EXPECT_EQ(0x00, response.data[2]); // There can be enough memory
	testPlugin.clear_queue();
	ASSERT_TRUE(send_and_poll({ 0xC0, 0xFF, 0x01, 0x10, 0x00, 0x00, 0xFF, 0xFF }, response));
	EXPECT_EQ(0x01, response.data[2]); // There is not enough memory available
}

TEST_F(VirtualTerminalServerBusTest, ReserveObjectPoolMemoryIsCalledWithTheParsedObjectsBeforeTheResponse)
{
	ASSERT_TRUE(upload_pool(SELECTABLE_OBJECT_POOL));

	ASSERT_EQ(1U, server->reservingWorkingSets.size());
	EXPECT_EQ(server->managedWorkingSetList.front(), server->reservingWorkingSets.front());
	EXPECT_EQ(2U, server->objectsWhenReserving.front()); // The Working Set and its Object Pointer
	EXPECT_EQ(0U, server->parsesFinishedWhenReserving.front());
	EXPECT_TRUE(server->suspensions.empty());
}

TEST_F(VirtualTerminalServerBusTest, EndOfObjectPoolReportsOutOfMemoryAndDeletesThePoolWhenMemoryCanNotBeReserved)
{
	server->reserveSucceeds = false;
	EXPECT_FALSE(upload_pool(SELECTABLE_OBJECT_POOL));
	server->run_update();

	// The End of Object Pool response that upload_pool() found
	ASSERT_EQ(1U, server->reservingWorkingSets.size());
	ASSERT_EQ(1U, server->parseResults.size());
	EXPECT_FALSE(server->parseResults.front());
	ASSERT_EQ(1U, server->deletedObjectPools.size());
	EXPECT_EQ(nullptr, server->managedWorkingSetList.front()->get_working_set_object());
	EXPECT_EQ(nullptr, server->get_active_working_set());
	expect_single_suspension(0x02, NULL_OBJECT_ID, NULL_OBJECT_ID, 0x08);
}

TEST_F(VirtualTerminalServerBusTest, EndOfObjectPoolResponseReportsOutOfMemoryWhenMemoryCanNotBeReserved)
{
	server->reserveSucceeds = false;
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_tp_from_client(internalECU, client, SELECTABLE_OBJECT_POOL);
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	CANMessageFrame response = {};
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));
	EXPECT_EQ(0x02, response.data[1]); // VT ran out of memory during transfer
	EXPECT_EQ(NULL_OBJECT_ID, response.data[2] | (response.data[3] << 8));
	EXPECT_EQ(NULL_OBJECT_ID, response.data[4] | (response.data[5] << 8));
	EXPECT_EQ(0x08, response.data[6]); // Object pool was deleted from volatile memory
}

TEST_F(VirtualTerminalServerBusTest, RuntimeUpdateThatCanNotReserveMemoryDeletesTheWholePool)
{
	ASSERT_TRUE(upload_pool(SELECTABLE_OBJECT_POOL));
	ASSERT_NE(nullptr, server->get_active_working_set());
	server->reserveSucceeds = false;

	// A Number Variable added at runtime
	receive_from_client(internalECU, client, { 0x11, 0x00, 0xF0, 0x15, 0x00, 0x00, 0x00, 0x00 });
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	CANMessageFrame response = {};
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));
	server->run_update();

	EXPECT_EQ(0x02, response.data[1]);
	EXPECT_EQ(0x08, response.data[6]);
	ASSERT_EQ(2U, server->objectsWhenReserving.size());
	EXPECT_EQ(3U, server->objectsWhenReserving.back()); // The update and the pool from before
	EXPECT_EQ(nullptr, server->managedWorkingSetList.front()->get_working_set_object());
	EXPECT_EQ(nullptr, server->managedWorkingSetList.front()->get_object_by_id(0xF000));
	EXPECT_EQ(nullptr, server->get_active_working_set());
	ASSERT_EQ(1U, server->deletedObjectPools.size());
	expect_single_suspension(0x02, NULL_OBJECT_ID, NULL_OBJECT_ID, 0x08);
}

TEST_F(VirtualTerminalServerBusTest, UploadWorksAgainAfterMemoryCouldNotBeReserved)
{
	server->reserveSucceeds = false;
	EXPECT_FALSE(upload_pool(SELECTABLE_OBJECT_POOL));
	server->reserveSucceeds = true;

	EXPECT_TRUE(upload_pool(SELECTABLE_OBJECT_POOL));
	EXPECT_NE(nullptr, server->managedWorkingSetList.front()->get_working_set_object());
	EXPECT_EQ(1U, server->suspensions.size());
}

TEST_F(VirtualTerminalServerBusTest, LoadVersionResponseReportsInsufficientMemoryAndDeletesThePoolWhenMemoryCanNotBeReserved)
{
	load_vt3_pool_into_server();
	server->reserveSucceeds = false;

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });
	testPlugin.clear_queue();

	CANMessageFrame response = {};
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0xD1, response));
	EXPECT_EQ(0x04, response.data[5]); // Insufficient memory available
	server->run_update();

	EXPECT_EQ(1U, server->reservingWorkingSets.size());
	EXPECT_EQ(nullptr, server->managedWorkingSetList.front()->get_working_set_object());
	EXPECT_FALSE(server->managedWorkingSetList.front()->get_was_object_pool_loaded_from_non_volatile_memory());
	ASSERT_EQ(1U, server->deletedObjectPools.size());
	expect_single_suspension(0x02, NULL_OBJECT_ID, NULL_OBJECT_ID, 0x08);

	// No End of Object Pool response is sent for it
	EXPECT_FALSE(poll_for_response(*server, testPlugin, 0x12, response, 5));
}

TEST_F(VirtualTerminalServerBusTest, UploadWorksAgainAfterADroppedTransferFailed)
{
	drop_object_pool_transfer();
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	CANMessageFrame response = {};
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));

	receive_tp_from_client(internalECU, client, SELECTABLE_OBJECT_POOL);
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));
	EXPECT_EQ(0x00, response.data[1]);
	EXPECT_EQ(1U, server->suspensions.size());
}

TEST_F(VirtualTerminalServerBusTest, DeleteObjectPoolAfterADroppedTransferAllowsANewUpload)
{
	drop_object_pool_transfer();
	ASSERT_EQ(1U, server->managedWorkingSetList.size());
	EXPECT_TRUE(server->managedWorkingSetList.front()->get_object_pool_transfer_dropped());

	receive_from_client(internalECU, client, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	EXPECT_FALSE(server->managedWorkingSetList.front()->get_object_pool_transfer_dropped());

	receive_tp_from_client(internalECU, client, SELECTABLE_OBJECT_POOL);
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	CANMessageFrame response = {};
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));
	EXPECT_EQ(0x00, response.data[1]);
}

TEST_F(VirtualTerminalServerBusTest, AClientsMessagesAfterItsDroppedTransferAreDroppedUntilTheDrain)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->set_max_rx_queue_size(1);
	receive_from_client_without_processing(internalECU, client, { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF });
	receive_tp_from_client_without_processing(internalECU, client, SELECTABLE_OBJECT_POOL);
	server->set_max_rx_queue_size(DerivedTestVTServer::DEFAULT_MAX_RX_QUEUE_SIZE_BYTES);
	receive_from_client_without_processing(internalECU, client, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	server->process_rx_messages();

	ASSERT_EQ(1U, server->managedWorkingSetList.size());
	EXPECT_TRUE(server->managedWorkingSetList.front()->get_object_pool_transfer_dropped());

	CANMessageFrame response = {};
	EXPECT_FALSE(poll_for_response(*server, testPlugin, 0xB2, response));
}

TEST_F(VirtualTerminalServerBusTest, OtherClientsMessagesAreQueuedAfterADroppedTransfer)
{
	auto otherClient = test_helpers::force_claim_partnered_control_function(0x82, 0);
	receive_from_client(internalECU, otherClient, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->set_max_rx_queue_size(1);
	receive_from_client_without_processing(internalECU, client, { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF });
	receive_tp_from_client_without_processing(internalECU, client, SELECTABLE_OBJECT_POOL);
	server->set_max_rx_queue_size(DerivedTestVTServer::DEFAULT_MAX_RX_QUEUE_SIZE_BYTES);
	receive_from_client_without_processing(internalECU, otherClient, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	server->process_rx_messages();

	CANMessageFrame response = {};
	EXPECT_TRUE(poll_for_response(*server, testPlugin, 0xB2, response));
}

TEST_F(VirtualTerminalServerBusTest, DroppedObjectPoolTransferFromAnUnmanagedSourceChangesNothing)
{
	server->set_max_rx_queue_size(1);

	receive_from_client_without_processing(internalECU, client, { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF });
	receive_tp_from_client_without_processing(internalECU, client, SELECTABLE_OBJECT_POOL);
	testPlugin.clear_queue();

	std::uint32_t responses = 0;
	std::uint32_t nacks = 0;
	count_responses_and_nacks(0x12, responses, nacks);

	EXPECT_EQ(0U, responses);
	EXPECT_EQ(0U, nacks);
	EXPECT_TRUE(server->managedWorkingSetList.empty());
}

TEST_F(VirtualTerminalServerBusTest, PendingHookIsCalledOncePerDrain)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const std::uint32_t before = server->updateNeededCalls;

	receive_from_client_without_processing(internalECU, client, { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF });
	receive_from_client_without_processing(internalECU, client, { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF });
	EXPECT_EQ(before + 1, server->updateNeededCalls);

	server->process_rx_messages();
	receive_from_client_without_processing(internalECU, client, { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF });
	EXPECT_EQ(before + 2, server->updateNeededCalls);
}

TEST_F(VirtualTerminalServerBusTest, PendingHookIsCalledWhenAnObjectPoolFailsToParse)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0x11, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA });
	const std::uint32_t before = server->updateNeededCalls;

	// One call for queuing End of Object Pool, one when the parsing thread ends
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_TRUE(wait_for_pending_hook_calls(before + 2));
	testPlugin.clear_queue();

	// The state is final when the hook is called, so one update() answers
	CANMessageFrame responseFrame = {};
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, responseFrame, 1));
	EXPECT_EQ(0x01, responseFrame.data[1]); // Error in object pool
}

TEST_F(VirtualTerminalServerBusTest, PendingHookIsCalledWhenARestoredObjectPoolParses)
{
	load_vt3_pool_into_server();
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const std::uint32_t before = server->updateNeededCalls;

	receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });
	ASSERT_TRUE(wait_for_pending_hook_calls(before + 2));
	testPlugin.clear_queue();

	CANMessageFrame responseFrame = {};
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0xD1, responseFrame, 1));
	EXPECT_EQ(0x00, responseFrame.data[5]); // No error
}

TEST_F(VirtualTerminalServerBusTest, EndOfObjectPoolResponseReportsAnErrorWhenTheObjectPoolFailsToParse)
{
	// A working set maintenance message with the initiate bit set connects this client to the server
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	// Object pool data that cannot be parsed into any object
	receive_from_client(internalECU, client, { 0x11, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA });

	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	std::vector<std::string> order;
	server->onObjectPoolParseFinished = [&](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet) {
		order.push_back(describe_hook_call("parsed", workingSet));
	};
	server->onObjectPoolDeleted = [&](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet) {
		order.push_back(describe_hook_call("deleted", workingSet));
	};
	server->onSuspendWorkingSet = [&](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet) {
		order.push_back(describe_hook_call("suspended", workingSet));
	};

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0x12, responseFrame);

	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(0x01, responseFrame.data[1]); // Error in object pool
	EXPECT_EQ(0x0C, responseFrame.data[6]); // Any other error, and the pool was deleted
	ASSERT_EQ(1U, server->parseResults.size());
	EXPECT_FALSE(server->parseResults.front());
	ASSERT_EQ(1U, server->suspensions.size());
	EXPECT_EQ(0x01, server->suspensions.front().errorCodes);
	EXPECT_EQ(0x0C, server->suspensions.front().objectPoolErrorCodes);
	EXPECT_EQ((std::vector<std::string>{ "parsed:81", "deleted:81", "suspended:81" }), order);
	EXPECT_FALSE(server->managedWorkingSetList.front()->get_any_object_pools());
}

TEST_F(VirtualTerminalServerBusTest, ParseStartHookGetsTheTransferredDataBeforeParsing)
{
	std::vector<std::vector<std::uint8_t>> transfers;
	server->onObjectPoolParseStart = [&](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet) {
		EXPECT_EQ(VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::None, workingSet->get_object_pool_processing_state());
		ASSERT_EQ(1U, workingSet->get_number_iop_files());
		transfers.push_back(workingSet->get_iop_raw_data(0));
	};

	// A pool that fails to parse, which the hook is there to save
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0x11, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA });
	EXPECT_TRUE(transfers.empty());
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	ASSERT_EQ(1U, transfers.size());
	EXPECT_EQ(std::vector<std::uint8_t>(7, 0xAA), transfers.front());
}

TEST_F(VirtualTerminalServerBusTest, EndOfObjectPoolWithNoObjectPoolIsAnsweredWithAnError)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	CANMessageFrame response = {};
	ASSERT_TRUE(send_and_poll({ 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response));
	EXPECT_EQ(0x01, response.data[1]); // Error in object pool
	EXPECT_EQ(0x0C, response.data[6]); // Any other error, object pool was deleted
	EXPECT_TRUE(server->parsedWorkingSets.empty());
	expect_single_suspension(0x01, NULL_OBJECT_ID, NULL_OBJECT_ID, 0x0C);
}

TEST_F(VirtualTerminalServerBusTest, EndOfObjectPoolResponseReportsAnErrorWhenTheObjectPoolHasNoWorkingSetObject)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	// A single number variable object, which parses without error but leaves the pool with no working set object
	receive_from_client(internalECU, client, { 0x11, 0x01, 0x00, 0x15, 0x00, 0x00, 0x00, 0x00 });

	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0x12, responseFrame);

	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(0x01, responseFrame.data[1]); // Error in object pool
	EXPECT_EQ(0x0C, responseFrame.data[6]); // Any other error, and the pool was deleted
	expect_single_suspension(0x01, NULL_OBJECT_ID, NULL_OBJECT_ID, 0x0C);
	EXPECT_EQ(nullptr, server->managedWorkingSetList.front()->get_object_by_id(1));
}

TEST_F(VirtualTerminalServerBusTest, EndOfObjectPoolResponseReportsTheParentOfTheFaultyObject)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	// Working Set 258 with child 1, then object 1 of an unknown type
	receive_tp_from_client(internalECU, client, { 0x11, 0x02, 0x01, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0xAA, 0xAA });
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0x12, responseFrame);

	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(0x01, responseFrame.data[1]);
	EXPECT_EQ(258, responseFrame.data[2] | (responseFrame.data[3] << 8));
	EXPECT_EQ(1, responseFrame.data[4] | (responseFrame.data[5] << 8));
	EXPECT_EQ(0x0C, responseFrame.data[6]);
	expect_single_suspension(0x01, 258, 1, 0x0C);
}

TEST_F(VirtualTerminalServerBusTest, EndOfObjectPoolResponseReportsNoParentWhenTheFaultyObjectHasNoID)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	// Input List 2 with one NULL item, then 3 bytes, too short to hold an object
	receive_tp_from_client(internalECU, client, { 0x11, 0x02, 0x00, 0x0A, 0x10, 0x00, 0x10, 0x00, 0xFF, 0xFF, 0x00, 0x01, 0x00, 0x00, 0xFF, 0xFF, 0x03, 0x00, 0x01 });
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0x12, responseFrame);

	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(0x01, responseFrame.data[1]);
	EXPECT_EQ(NULL_OBJECT_ID, responseFrame.data[2] | (responseFrame.data[3] << 8));
	EXPECT_EQ(NULL_OBJECT_ID, responseFrame.data[4] | (responseFrame.data[5] << 8));
	// A pool that fails to parse leaves the object tree as it was, without the objects parsed before the fault
	EXPECT_EQ(nullptr, server->managedWorkingSetList.front()->get_object_by_id(2));
}

TEST_F(VirtualTerminalServerBusTest, StatusMessageReportsNoActiveWorkingSetMasterAsNotAvailable)
{
	CANMessageFrame statusFrame = {};

	const bool foundStatus = read_status_message(*server, testPlugin, statusFrame);

	ASSERT_TRUE(foundStatus);
	EXPECT_EQ(0xFF, statusFrame.data[1]);
	EXPECT_EQ(NULL_OBJECT_ID, statusFrame.data[2] | (statusFrame.data[3] << 8));
	EXPECT_EQ(NULL_OBJECT_ID, statusFrame.data[4] | (statusFrame.data[5] << 8));
}

TEST_F(VirtualTerminalServerBusTest, StatusMessageIsSentOnAFixedOneSecondGrid)
{
	// Runs update() after the given delay and tells whether it sent a VT Status message
	const auto status_sent_after_ms = [this](std::uint32_t delay_ms) {
		CANMessageFrame frame = {};
		bool foundStatus = false;
		time_source.simulate_delay_ms(delay_ms);
		testPlugin.clear_queue();
		server->run_update();
		CANHardwareInterface::update();
		while (testPlugin.read_frame(frame, 10))
		{
			foundStatus |= (0xE6 == get_pdu_format(frame)) && (0xFE == frame.data[0]);
		}
		return foundStatus;
	};

	// After a long pause, the grid starts at the first status message
	const bool sentAtStart = status_sent_after_ms(5000);
	// update() runs 10 ms late, which must not move the next status message
	const bool sentLate = status_sent_after_ms(1010);
	const bool sentBeforeTheGrid = status_sent_after_ms(980);
	const bool sentOnTheGrid = status_sent_after_ms(15);

	EXPECT_TRUE(sentAtStart);
	EXPECT_TRUE(sentLate);
	EXPECT_FALSE(sentBeforeTheGrid);
	EXPECT_TRUE(sentOnTheGrid);
}

TEST_F(VirtualTerminalServerBusTest, StatusMessageAfterALateOneWaitsAtLeastNineTenthsOfASecond)
{
	const auto status_sent_after_ms = [this](std::uint32_t delay_ms) {
		CANMessageFrame frame = {};
		bool foundStatus = false;
		time_source.simulate_delay_ms(delay_ms);
		testPlugin.clear_queue();
		server->run_update();
		CANHardwareInterface::update();
		while (testPlugin.read_frame(frame, 10))
		{
			foundStatus |= (0xE6 == get_pdu_format(frame)) && (0xFE == frame.data[0]);
		}
		return foundStatus;
	};

	// The grid starts at the first status message (time S)
	const bool sentAtStart = status_sent_after_ms(5000);
	// The status due at S + 1000 ms goes out 950 ms late
	const bool sentLate = status_sent_after_ms(1950);
	// On the old grid the next one was due at S + 2000 ms, 50 ms after the late one
	const bool sentOnTheOldGrid = status_sent_after_ms(50);
	const bool sentBeforeOneSecond = status_sent_after_ms(940);
	const bool sentOneSecondAfterTheLateOne = status_sent_after_ms(10);

	EXPECT_TRUE(sentAtStart);
	EXPECT_TRUE(sentLate);
	EXPECT_FALSE(sentOnTheOldGrid);
	EXPECT_FALSE(sentBeforeOneSecond);
	EXPECT_TRUE(sentOneSecondAfterTheLateOne);
}

/// @brief A connected client with Data Mask 1000 (Soft Key Mask 2000), Data Mask 1001 (Soft Key Mask 2001) and Alarm Mask 1002 (no Soft Key Mask)
class VirtualTerminalServerStatusMasksTest : public VirtualTerminalServerBusTest
{
protected:
	void SetUp() override
	{
		VirtualTerminalServerBusTest::SetUp();
		std::vector<std::uint8_t> pool = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00 };
		pool.insert(pool.end(), { 0xE8, 0x03, 0x01, 0x00, 0xD0, 0x07, 0x00, 0x00, 0xE9, 0x03, 0x01, 0x00, 0xD1, 0x07, 0x00, 0x00 });
		pool.insert(pool.end(), { 0xEA, 0x03, 0x02, 0x00, 0xFF, 0xFF, 0x00, 0x03, 0x00, 0x00 });
		pool.insert(pool.end(), { 0xD0, 0x07, 0x04, 0x00, 0x00, 0x00, 0xD1, 0x07, 0x04, 0x00, 0x00, 0x00 });
		ASSERT_TRUE(upload_pool(pool));
		CANMessageFrame cyclicStatus = {};
		// Every test starts right after a cyclic message
		ASSERT_TRUE(poll_for_response(*server, testPlugin, 0xFE, cyclicStatus, 250));
		run_and_record(500);
	}

	/// @brief Runs update() every 10 ms and records the VT to ECU frames
	void run_and_record(std::uint32_t duration_ms)
	{
		CANMessageFrame frame = {};

		frames.clear();
		testPlugin.clear_queue();
		for (std::uint32_t elapsed_ms = 0; elapsed_ms < duration_ms; elapsed_ms += 10)
		{
			server->run_update();
			time_source.update_for_ms(10);
			while (testPlugin.read_frame(frame, 1))
			{
				if (0xE6 == get_pdu_format(frame))
				{
					frames.push_back(payload_of(frame));
				}
			}
		}
	}

	/// @brief The mask object IDs of each recorded VT Status message, as the Data or Alarm Mask and the Soft Key Mask
	std::vector<std::pair<int, int>> reported_masks() const
	{
		std::vector<std::pair<int, int>> masks;
		for (const auto &frame : frames)
		{
			if (0xFE == frame[0])
			{
				masks.emplace_back(frame[2] | (frame[3] << 8), frame[4] | (frame[5] << 8));
			}
		}
		return masks;
	}

	void change_active_mask(std::uint8_t lowByteOfMask)
	{
		receive_from_client(internalECU, client, { 0xAD, 0x00, 0x00, lowByteOfMask, 0x03, 0xFF, 0xFF, 0xFF });
	}

	std::vector<std::vector<std::uint8_t>> frames; ///< The frames of the last run_and_record()
};

TEST_F(VirtualTerminalServerStatusMasksTest, ChangeActiveMaskIsReportedRightAfterItsResponse)
{
	CANMessageFrame status = {};
	ASSERT_TRUE(read_status_message(*server, testPlugin, status));
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFE, 0x81, 0xE8, 0x03, 0xD0, 0x07, 0x00, 0xFF }), payload_of(status));

	change_active_mask(0xE9);
	run_and_record(100);
	ASSERT_EQ(2U, frames.size());
	EXPECT_EQ(0xAD, frames[0][0]);
	EXPECT_EQ((std::vector<std::pair<int, int>>{ { 1001, 2001 } }), reported_masks());
	// The next one is sent a period after the change
	run_and_record(850);
	EXPECT_TRUE(reported_masks().empty());
	run_and_record(100);
	EXPECT_EQ(1U, reported_masks().size());

	run_and_record(300);
	change_active_mask(0xEA);
	run_and_record(100);
	EXPECT_EQ((std::vector<std::pair<int, int>>{ { 1002, NULL_OBJECT_ID } }), reported_masks());
}

TEST_F(VirtualTerminalServerStatusMasksTest, ChangeSoftKeyMaskIsReported)
{
	// Data Mask 1000 gets Soft Key Mask 2001
	receive_from_client(internalECU, client, { 0xAE, 0x01, 0xE8, 0x03, 0xD1, 0x07, 0xFF, 0xFF });
	run_and_record(100);
	EXPECT_EQ((std::vector<std::pair<int, int>>{ { 1000, 2001 } }), reported_masks());
}

TEST_F(VirtualTerminalServerStatusMasksTest, FastChangesAreReportedAtMostFiveTimesPerSecond)
{
	change_active_mask(0xE9);
	run_and_record(50);
	EXPECT_EQ((std::vector<std::pair<int, int>>{ { 1001, 2001 } }), reported_masks());
	change_active_mask(0xEA);
	run_and_record(50);
	EXPECT_TRUE(reported_masks().empty());
	change_active_mask(0xE8);
	run_and_record(90);
	EXPECT_TRUE(reported_masks().empty());
	// Only the last change is reported, once 200 ms have passed
	run_and_record(30);
	EXPECT_EQ((std::vector<std::pair<int, int>>{ { 1000, 2000 } }), reported_masks());
}

TEST_F(VirtualTerminalServerStatusMasksTest, LosingTheActiveWorkingSetKeepsTheSpacing)
{
	change_active_mask(0xE9);
	run_and_record(50);
	EXPECT_EQ(1U, reported_masks().size());
	// Delete Object Pool
	receive_from_client(internalECU, client, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	run_and_record(140);
	EXPECT_TRUE(reported_masks().empty());
	run_and_record(30);
	ASSERT_EQ(1U, frames.size());
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF }), frames[0]);
}

TEST_F(VirtualTerminalServerStatusMasksTest, RejectedPoolUpdateIsAnsweredBeforeTheStatus)
{
	// The shown Data Mask 1000 gets the missing object 2457 as its child
	receive_tp_from_client(internalECU, client, { 0x11, 0xE8, 0x03, 0x01, 0x00, 0xD0, 0x07, 0x01, 0x00, 0x99, 0x09, 0x00, 0x00, 0x00, 0x00 });
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	// The pool is parsed on another thread, so wait for it in real time. The first status without an active working set ends the wait
	std::vector<std::vector<std::uint8_t>> received;
	const auto isInactiveStatus = [](const std::vector<std::uint8_t> &frame) { return (0xFE == frame[0]) && (0xFF == frame[1]); };
	for (int attempt = 0; (attempt < 200) && std::none_of(received.begin(), received.end(), isInactiveStatus); attempt++)
	{
		run_and_record(10);
		received.insert(received.end(), frames.begin(), frames.end());
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	const auto status = std::find_if(received.begin(), received.end(), isInactiveStatus);
	const auto response = std::find_if(received.begin(), received.end(), [](const std::vector<std::uint8_t> &frame) { return 0x12 == frame[0]; });
	ASSERT_NE(received.end(), status);
	ASSERT_NE(received.end(), response);
	EXPECT_NE(0x00, (*response)[1]);
	EXPECT_LT(response - received.begin(), status - received.begin());
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF }), *status);
}

TEST_F(VirtualTerminalServerStatusMasksTest, LearnModeChangeIsReported)
{
	server->busyCodesBitfield = 0x40;
	run_and_record(100);
	ASSERT_EQ(1U, frames.size());
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFE, 0x81, 0xE8, 0x03, 0xD0, 0x07, 0x40, 0xFF }), frames[0]);
	// The other busy codes are left to the cyclic message
	server->busyCodesBitfield = 0x41;
	run_and_record(300);
	EXPECT_TRUE(reported_masks().empty());
}

TEST_F(VirtualTerminalServerBusTest, FirstSelectableWorkingSetIsSelectedAutomatically)
{
	auto selectableClient = test_helpers::force_claim_partnered_control_function(0x82, 0);

	CANMessageFrame statusAfterNotSelectable = {};
	CANMessageFrame statusAfterSelectable = {};

	// Working Set with Selectable (byte 5) = 0
	auto notSelectablePool = SELECTABLE_OBJECT_POOL;
	notSelectablePool[5] = 0x00;
	const bool notSelectablePoolAnswered = upload_pool(notSelectablePool);
	const bool foundStatusAfterNotSelectable = read_status_message(*server, testPlugin, statusAfterNotSelectable);

	const bool selectablePoolAnswered = upload_pool(SELECTABLE_OBJECT_POOL, selectableClient);
	const bool foundStatusAfterSelectable = read_status_message(*server, testPlugin, statusAfterSelectable);

	ASSERT_TRUE(notSelectablePoolAnswered);
	ASSERT_TRUE(foundStatusAfterNotSelectable);
	EXPECT_EQ(0xFF, statusAfterNotSelectable.data[1]);
	ASSERT_TRUE(selectablePoolAnswered);
	ASSERT_TRUE(foundStatusAfterSelectable);
	EXPECT_EQ(0x82, statusAfterSelectable.data[1]);
	EXPECT_EQ(0x03E8, statusAfterSelectable.data[2] | (statusAfterSelectable.data[3] << 8));
}

// The server reads the object with the Working Set's ID as the Working Set when it answers the pool
TEST_F(VirtualTerminalServerBusTest, PoolThatGivesTheWorkingSetIdToAnotherObjectTypeIsRejected)
{
	auto pool = SELECTABLE_OBJECT_POOL;
	pool.insert(pool.end(), { 0x00, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable), 0x2A, 0x00, 0x00, 0x00 });

	EXPECT_FALSE(upload_pool(pool));
	EXPECT_EQ(nullptr, server->get_active_working_set());
}

TEST_F(VirtualTerminalServerBusTest, ObjectPoolParseFinishedIsCalledWithTheWorkingSetAlreadyActive)
{
	const bool poolLoaded = upload_pool(SELECTABLE_OBJECT_POOL);

	ASSERT_TRUE(poolLoaded);
	ASSERT_EQ(1U, server->parsedWorkingSets.size());
	EXPECT_TRUE(server->parseResults.front());
	EXPECT_EQ(server->managedWorkingSetList.front(), server->parsedWorkingSets.front());
	EXPECT_EQ(server->parsedWorkingSets.front(), server->activeWorkingSetsWhenParsed.front());
}

TEST_F(VirtualTerminalServerBusTest, ApplicationCanLeaveAnAcceptedWorkingSetInactive)
{
	server->selectOfferedWorkingSets = false;

	CANMessageFrame statusFrame = {};

	const bool poolLoaded = upload_pool(SELECTABLE_OBJECT_POOL);
	const bool foundStatus = read_status_message(*server, testPlugin, statusFrame);

	ASSERT_TRUE(poolLoaded);
	ASSERT_EQ(1U, server->workingSetsOfferedForSelection.size());
	EXPECT_EQ(server->managedWorkingSetList.front(), server->workingSetsOfferedForSelection.front());
	ASSERT_EQ(1U, server->activeWorkingSetsWhenParsed.size());
	EXPECT_EQ(nullptr, server->activeWorkingSetsWhenParsed.front());
	ASSERT_TRUE(foundStatus);
	EXPECT_EQ(0xFF, statusFrame.data[1]);
}

TEST_F(VirtualTerminalServerBusTest, NoWorkingSetIsSelectedWhileAUserLayoutDataMaskIsShown)
{
	server->userLayoutShown = true;

	CANMessageFrame statusFrame = {};

	const bool poolLoaded = upload_pool(SELECTABLE_OBJECT_POOL);
	const bool foundStatus = read_status_message(*server, testPlugin, statusFrame);

	ASSERT_TRUE(poolLoaded);
	EXPECT_TRUE(server->workingSetsOfferedForSelection.empty());
	EXPECT_EQ(nullptr, server->get_active_working_set());
	ASSERT_TRUE(foundStatus);
	EXPECT_EQ(0xFF, statusFrame.data[1]); // No active working set (#997)
}

TEST_F(VirtualTerminalServerBusTest, ExtendingTheActiveObjectPoolDoesNotSelectTheWorkingSetAgain)
{
	CANMessageFrame extensionResponse = {};

	const bool poolLoaded = upload_pool(SELECTABLE_OBJECT_POOL);
	receive_tp_from_client(internalECU, client, { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	const bool foundExtensionResponse = poll_for_response(*server, testPlugin, 0x12, extensionResponse);

	ASSERT_TRUE(poolLoaded);
	ASSERT_TRUE(foundExtensionResponse);
	EXPECT_EQ(0x00, extensionResponse.data[1]);
	EXPECT_EQ(2U, server->parseResults.size());
	EXPECT_EQ(1U, server->workingSetsOfferedForSelection.size());
	EXPECT_EQ(server->managedWorkingSetList.front(), server->get_active_working_set());
}

TEST_F(VirtualTerminalServerBusTest, DeleteObjectPoolDeletesThePoolAndKeepsTheWorkingSetManaged)
{
	CANMessageFrame deleteResponse = {};
	CANMessageFrame statusAfterDelete = {};
	CANMessageFrame reloadResponse = {};

	const bool poolLoaded = upload_pool(SELECTABLE_OBJECT_POOL);
	const bool foundDeleteResponse = send_and_poll({ 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, deleteResponse);
	const bool foundStatusAfterDelete = read_status_message(*server, testPlugin, statusAfterDelete);
	const bool activeCleared = (nullptr == server->get_active_working_set());
	const bool stillManaged = is_managed(internalECU, client, testPlugin);
	const bool poolDeleted = stillManaged &&
	  (nullptr == server->managedWorkingSetList.front()->get_working_set_object()) &&
	  (VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::None == server->managedWorkingSetList.front()->get_object_pool_processing_state());
	receive_tp_from_client(internalECU, client, { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	const bool foundReloadResponse = poll_for_response(*server, testPlugin, 0x12, reloadResponse);

	ASSERT_TRUE(poolLoaded);
	ASSERT_TRUE(foundDeleteResponse);
	EXPECT_EQ(0x00, deleteResponse.data[1]);
	EXPECT_EQ(1U, server->objectPoolDeletionRequests);
	ASSERT_TRUE(foundStatusAfterDelete);
	EXPECT_EQ(0xFF, statusAfterDelete.data[1]);
	EXPECT_TRUE(activeCleared);
	EXPECT_TRUE(stillManaged);
	EXPECT_TRUE(poolDeleted);
	ASSERT_TRUE(foundReloadResponse);
	EXPECT_EQ(0x00, reloadResponse.data[1]);
	EXPECT_EQ(2U, server->parseResults.size());
	EXPECT_TRUE(server->shutDownWorkingSets.empty());
	EXPECT_TRUE(server->suspensions.empty());
}

TEST_F(VirtualTerminalServerBusTest, ObjectTreeLockHoldsOffTheDeletionOfThePool)
{
	ASSERT_TRUE(upload_pool(POLYGON_AND_LINE_OBJECT_POOL));
	const auto workingSet = server->managedWorkingSetList.front();
	receive_from_client_without_processing(internalECU, client, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	auto lock = workingSet->lock_object_tree();
	const std::size_t objectsBeforeUpdate = workingSet->get_object_tree().size();
	std::atomic<bool> updated = { false };
	std::thread updater([&]() {
		server->run_update();
		updated = true;
	});

	// update() deletes the pool only once the lock is released
	std::this_thread::sleep_for(std::chrono::milliseconds(50));
	const bool updatedWhileLocked = updated;
	const std::size_t objectsWhileLocked = workingSet->get_object_tree().size();
	const bool workingSetObjectWhileLocked = (nullptr != workingSet->get_working_set_object());
	lock.unlock();
	updater.join();

	EXPECT_LT(1U, objectsBeforeUpdate);
	EXPECT_FALSE(updatedWhileLocked);
	EXPECT_EQ(objectsBeforeUpdate, objectsWhileLocked);
	EXPECT_TRUE(workingSetObjectWhileLocked);
	EXPECT_EQ(1U, server->objectPoolDeletionRequests);
	EXPECT_TRUE(workingSet->get_object_tree().empty());
	EXPECT_EQ(nullptr, workingSet->get_working_set_object());
}

TEST_F(VirtualTerminalServerBusTest, ObjectTreeCanBeReadOnAnotherThreadWhileThePoolIsDeletedAndTransferredAgain)
{
	constexpr std::uint_fast8_t NUMBER_OF_RELOADS = 10;
	CANMessageFrame response = {};

	ASSERT_TRUE(upload_pool(POLYGON_AND_LINE_OBJECT_POOL));
	const auto workingSet = server->managedWorkingSetList.front();
	std::atomic<bool> stop = { false };
	std::atomic<std::uint32_t> reads = { 0 };
	std::atomic<std::uint32_t> inconsistentReads = { 0 };

	// Reads like an application that draws the working set on its own thread
	std::thread reader([&]() {
		while (!stop)
		{
			const auto lock = workingSet->lock_object_tree();
			std::size_t objectsFound = 0;

			for (const auto &object : workingSet->get_object_tree())
			{
				if ((nullptr != object.second) && (object.second == workingSet->get_object_by_id(object.first)))
				{
					objectsFound++;
				}
			}
			if (objectsFound != workingSet->get_object_tree().size())
			{
				inconsistentReads++;
			}
			reads++;
		}
	});

	bool allDeleted = true;
	bool allTransferred = true;
	for (std::uint_fast8_t i = 0; i < NUMBER_OF_RELOADS; i++)
	{
		allDeleted = allDeleted && send_and_poll({ 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response) && (0x00 == response.data[1]);
		receive_tp_from_client(internalECU, client, POLYGON_AND_LINE_OBJECT_POOL);
		allTransferred = allTransferred && send_and_poll({ 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response) && (0x00 == response.data[1]);
	}
	stop = true;
	reader.join();

	EXPECT_TRUE(allDeleted);
	EXPECT_TRUE(allTransferred);
	EXPECT_EQ(NUMBER_OF_RELOADS, server->objectPoolDeletionRequests);
	EXPECT_LT(0U, reads.load());
	EXPECT_EQ(0U, inconsistentReads.load());
	EXPECT_NE(nullptr, workingSet->get_working_set_object());
}

TEST_F(VirtualTerminalServerBusTest, ObjectPoolDeletedIsCalledFromUpdate)
{
	const bool poolLoaded = upload_pool(SELECTABLE_OBJECT_POOL);
	receive_from_client(internalECU, client, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const std::size_t deletionsReportedBeforeUpdate = server->deletedObjectPools.size();
	server->run_update();
	server->run_update();

	ASSERT_TRUE(poolLoaded);
	EXPECT_EQ(1U, server->objectPoolDeletionRequests);
	EXPECT_EQ(0U, deletionsReportedBeforeUpdate);
	ASSERT_EQ(1U, server->deletedObjectPools.size());
	EXPECT_EQ(server->managedWorkingSetList.front(), server->deletedObjectPools.front());
	EXPECT_EQ(nullptr, server->activeWorkingSetsWhenDeleted.front());
}

TEST_F(VirtualTerminalServerBusTest, WorkingSetIsSelectedBeforeTheParseCallbacksOfTheSameUpdate)
{
	auto selectableClient = test_helpers::force_claim_partnered_control_function(0x82, 0);

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_tp_from_client(internalECU, client, { 0x11, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, selectableClient, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_tp_from_client(internalECU, selectableClient, { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF });
	receive_from_client(internalECU, selectableClient, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->wait_for_object_pool_to_parse(0);
	server->wait_for_object_pool_to_parse(1);

	server->onObjectPoolParseFinished = [&](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet) {
		if (0x81 == workingSet->get_control_function()->get_address())
		{
			receive_from_client(internalECU, selectableClient, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		}
	};
	server->run_update();

	ASSERT_EQ(2U, server->parsedWorkingSets.size());
	EXPECT_EQ(0x81, server->parsedWorkingSets.front()->get_control_function()->get_address());
	ASSERT_EQ(1U, server->workingSetsOfferedForSelection.size());
	EXPECT_EQ(0x82, server->workingSetsOfferedForSelection.front()->get_control_function()->get_address());
	EXPECT_EQ(server->workingSetsOfferedForSelection.front(), server->activeWorkingSetsWhenParsed.front());
	EXPECT_EQ(nullptr, server->get_active_working_set());
}

TEST_F(VirtualTerminalServerBusTest, ObjectPoolDeletedIsCalledBeforeTheNextPoolOfThatWorkingSetIsAccepted)
{
	auto otherClient = test_helpers::force_claim_partnered_control_function(0x82, 0);
	load_vt3_pool_into_server();

	CANMessageFrame loadVersionResponse = {};

	const bool poolLoaded = upload_pool(SELECTABLE_OBJECT_POOL);
	const bool otherPoolLoaded = upload_pool(SELECTABLE_OBJECT_POOL, otherClient);
	receive_from_client(internalECU, otherClient, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	server->onObjectPoolDeleted = [&](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet) {
		if (0x82 == workingSet->get_control_function()->get_address())
		{
			receive_from_client(internalECU, client, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
			receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });
			server->wait_for_object_pool_to_parse();
		}
	};
	testPlugin.clear_queue();
	const bool foundLoadVersionResponse = poll_for_response(*server, testPlugin, 0xD1, loadVersionResponse);
	server->run_update();

	ASSERT_TRUE(poolLoaded);
	ASSERT_TRUE(otherPoolLoaded);
	ASSERT_TRUE(foundLoadVersionResponse);
	EXPECT_EQ(0x00, loadVersionResponse.data[5]);
	ASSERT_EQ(2U, server->deletedObjectPools.size());
	EXPECT_EQ(server->managedWorkingSetList.front(), server->deletedObjectPools.back());
	EXPECT_EQ(nullptr, server->activeWorkingSetsWhenDeleted.back());
	EXPECT_EQ(server->managedWorkingSetList.front(), server->get_active_working_set());
}

TEST_F(VirtualTerminalServerBusTest, SuspendWorkingSetFollowsTheDeletionOfThePoolItReports)
{
	auto otherClient = test_helpers::force_claim_partnered_control_function(0x82, 0);
	std::vector<std::string> order;

	const bool otherPoolLoaded = upload_pool(SELECTABLE_OBJECT_POOL, otherClient);
	receive_from_client(internalECU, otherClient, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->onObjectPoolDeleted = [&](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet) {
		order.push_back(describe_hook_call("deleted", workingSet));
		if (0x82 == workingSet->get_control_function()->get_address())
		{
			drop_object_pool_transfer();
			receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		}
	};
	server->onSuspendWorkingSet = [&](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet) {
		order.push_back(describe_hook_call("suspended", workingSet));
	};

	server->run_update();
	const std::vector<std::string> afterFirstUpdate = order;
	server->run_update();

	ASSERT_TRUE(otherPoolLoaded);
	EXPECT_EQ((std::vector<std::string>{ "deleted:82" }), afterFirstUpdate);
	EXPECT_EQ((std::vector<std::string>{ "deleted:82", "deleted:81", "suspended:81" }), order);
}

TEST_F(VirtualTerminalServerBusTest, SuspendWorkingSetIsNotRaisedForTheDeletionOfAnEarlierPoolOfTheSameWorkingSet)
{
	ASSERT_TRUE(upload_pool(SELECTABLE_OBJECT_POOL));
	const auto workingSet = server->managedWorkingSetList.front();
	server->onObjectPoolDeleted = [&](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> deleted) {
		EXPECT_EQ(workingSet, deleted);
		if (1U == server->deletedObjectPools.size())
		{
			server->set_max_rx_queue_size(1);
			receive_from_client_without_processing(internalECU, client, { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF });
			receive_tp_from_client_without_processing(internalECU, client, SELECTABLE_OBJECT_POOL);
			server->process_rx_messages();
			server->set_max_rx_queue_size(DerivedTestVTServer::DEFAULT_MAX_RX_QUEUE_SIZE_BYTES);
			receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		}
	};
	receive_from_client_without_processing(internalECU, client, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	server->run_update();
	ASSERT_EQ(1U, server->deletedObjectPools.size());
	EXPECT_TRUE(server->suspensions.empty());

	server->run_update();
	ASSERT_EQ(2U, server->deletedObjectPools.size());
	ASSERT_EQ(1U, server->suspensions.size());
	EXPECT_EQ(workingSet, server->suspensions.front().workingSet);
	EXPECT_EQ(0x02, server->suspensions.front().errorCodes);
	EXPECT_EQ(0x08, server->suspensions.front().objectPoolErrorCodes);
}

TEST_F(VirtualTerminalServerBusTest, DeleteObjectPoolIsRejectedUntilThePoolIsAnswered)
{
	CANMessageFrame deleteResponse = {};

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_tp_from_client(internalECU, client, { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->wait_for_object_pool_to_parse();
	testPlugin.clear_queue();
	const bool foundDeleteResponse = send_and_poll({ 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, deleteResponse);

	ASSERT_TRUE(foundDeleteResponse);
	EXPECT_EQ(0x10, deleteResponse.data[1]); // Any other error
	EXPECT_EQ(0U, server->objectPoolDeletionRequests);
	ASSERT_EQ(1U, server->parseResults.size());
	EXPECT_NE(nullptr, server->managedWorkingSetList.front()->get_working_set_object());
}

TEST_F(VirtualTerminalServerBusTest, StoreVersionIsRejectedUntilTheFirstPoolIsAnswered)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_tp_from_client(internalECU, client, SELECTABLE_OBJECT_POOL);
	CANMessageFrame responseBeforeEnd = {};
	const bool foundResponseBeforeEnd = send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, responseBeforeEnd);

	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->wait_for_object_pool_to_parse();
	// The store is processed before update() joins the parsing thread
	CANMessageFrame responseWhileParsing = {};
	const bool foundResponseWhileParsing = send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, responseWhileParsing);
	const bool storedBeforeAnswer = !server->storedVersion.empty();
	const bool deletedBeforeAnswer = !server->deletedVersionLabels.empty();

	CANMessageFrame responseAfterAnswer = {};
	const bool foundResponseAfterAnswer = send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, responseAfterAnswer);

	ASSERT_TRUE(foundResponseBeforeEnd);
	EXPECT_EQ(0x08, responseBeforeEnd.data[5]); // Any other error
	ASSERT_TRUE(foundResponseWhileParsing);
	EXPECT_EQ(0x08, responseWhileParsing.data[5]);
	EXPECT_FALSE(storedBeforeAnswer);
	EXPECT_FALSE(deletedBeforeAnswer);
	ASSERT_TRUE(foundResponseAfterAnswer);
	EXPECT_EQ(0x00, responseAfterAnswer.data[5]);
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ selectablePoolObjects }), server->storedVersion);
}

TEST_F(VirtualTerminalServerBusTest, ChangeActiveMaskRejectsObjectsOfTheWrongType)
{
	CANMessageFrame workingSetIsObjectPointerResponse = {};
	CANMessageFrame maskIsObjectPointerResponse = {};
	CANMessageFrame maskIsDataMaskResponse = {};
	CANMessageFrame unknownMaskResponse = {};

	// Working Set 0 and Data Mask 1000, each with Object Pointer 1 as its child
	const bool poolAnswered = upload_pool({ 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF, 0xE8, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 });

	const bool workingSetIsObjectPointerAnswered = send_and_poll({ 0xAD, 0x01, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF }, workingSetIsObjectPointerResponse);
	const bool maskIsObjectPointerAnswered = send_and_poll({ 0xAD, 0x00, 0x00, 0x01, 0x00, 0xFF, 0xFF, 0xFF }, maskIsObjectPointerResponse);
	const bool maskIsDataMaskAnswered = send_and_poll({ 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF }, maskIsDataMaskResponse);
	const auto objectCountBeforeUnknownMask = server->managedWorkingSetList.front()->get_object_tree().size();
	const bool unknownMaskAnswered = send_and_poll({ 0xAD, 0x01, 0x00, 0xD0, 0x07, 0xFF, 0xFF, 0xFF }, unknownMaskResponse);

	ASSERT_TRUE(poolAnswered);
	ASSERT_TRUE(workingSetIsObjectPointerAnswered);
	EXPECT_EQ(0x01, workingSetIsObjectPointerResponse.data[3]);
	ASSERT_TRUE(maskIsObjectPointerAnswered);
	EXPECT_EQ(0x02, maskIsObjectPointerResponse.data[3]);
	ASSERT_TRUE(maskIsDataMaskAnswered);
	EXPECT_EQ(0x00, maskIsDataMaskResponse.data[3]);
	ASSERT_TRUE(unknownMaskAnswered);
	EXPECT_EQ(0x01, unknownMaskResponse.data[3]);
	EXPECT_EQ(objectCountBeforeUnknownMask, server->managedWorkingSetList.front()->get_object_tree().size());
}

/// @brief Builds the object pool of AEF conformance test 12048
/// @details Working Set 0 is selectable, with Data Mask 3 active. Data Mask 3 shows Container 10 and Button 11, and its Soft Key Mask 4
/// holds only Object Pointer 8, which points to the missing object 99. Key 9 is on no mask. Data Mask 13 shows Container 15, which holds
/// Button 19 or, if the container's child is replaced, another object, and its Soft Key Mask 14 holds Key 16.
/// @param[in] containerChild The child of Container 15
/// @param[in] containerHidden 1 if Container 15 is hidden, 0 if it is shown
/// @returns The object pool, starting with the Object Pool Transfer function code
static std::vector<std::uint8_t> create_mask_validation_pool(std::uint16_t containerChild = 19, std::uint8_t containerHidden = 0)
{
	std::vector<std::uint8_t> pool = { 0x11 };
	const auto add = [&pool](std::initializer_list<std::uint8_t> object) { pool.insert(pool.end(), object); };

	// Working Set 0, Data Mask 3 active, shows Object Pointer 1, which points to NULL
	add({ 0x00, 0x00, 0x00, 0x00, 0x01, 0x03, 0x00, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 });
	add({ 0x01, 0x00, 0x1B, 0xFF, 0xFF });
	// Data Mask 3 with Soft Key Mask 4 shows Container 10 (empty) and Button 11 (key code 2)
	add({ 0x03, 0x00, 0x01, 0x00, 0x04, 0x00, 0x02, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0B, 0x00, 0x0A, 0x00, 0x0A, 0x00 });
	add({ 0x0A, 0x00, 0x03, 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00 });
	add({ 0x0B, 0x00, 0x06, 0x14, 0x00, 0x14, 0x00, 0x00, 0x01, 0x02, 0x00, 0x00, 0x00 });
	// Soft Key Mask 4 holds Object Pointer 8, which points to the missing object 99, and Key 9 (key code 1) is on no mask
	add({ 0x04, 0x00, 0x04, 0x00, 0x01, 0x00, 0x08, 0x00 });
	add({ 0x08, 0x00, 0x1B, 0x63, 0x00 });
	add({ 0x09, 0x00, 0x05, 0x00, 0x01, 0x00, 0x00 });
	// Data Mask 13 with Soft Key Mask 14 shows Container 15, which holds Button 19 (key code 4) or containerChild
	add({ 0x0D, 0x00, 0x01, 0x00, 0x0E, 0x00, 0x01, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00 });
	add({ 0x0F, 0x00, 0x03, 0x0A, 0x00, 0x0A, 0x00, containerHidden, 0x01, 0x00, static_cast<std::uint8_t>(containerChild & 0xFF), static_cast<std::uint8_t>(containerChild >> 8), 0x00, 0x00, 0x00, 0x00 });
	add({ 0x13, 0x00, 0x06, 0x14, 0x00, 0x14, 0x00, 0x00, 0x01, 0x04, 0x00, 0x00, 0x00 });
	// Soft Key Mask 14 holds Key 16 (key code 3)
	add({ 0x0E, 0x00, 0x04, 0x00, 0x01, 0x00, 0x10, 0x00 });
	add({ 0x10, 0x00, 0x05, 0x00, 0x03, 0x00, 0x00 });
	return pool;
}

TEST_F(VirtualTerminalServerBusTest, SoftKeyMaskShowingAMissingObjectIsReportedAndThePoolDeleted)
{
	CANMessageFrame changeActiveMaskResponse = {};
	CANMessageFrame changeSoftKeyMaskMessage = {};

	// AEF conformance test 12048: the pool is accepted, and the missing object is found when the mask is shown
	ASSERT_TRUE(upload_pool(create_mask_validation_pool()));
	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0x03, 0x00, 0xFF, 0xFF, 0xFF }, changeActiveMaskResponse));
	EXPECT_EQ(std::vector<std::uint8_t>({ 0xAD, 0x03, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(changeActiveMaskResponse));
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x07, changeSoftKeyMaskMessage));

	// Missing objects and pool being deleted, sent to the working set master
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x07, 0x03, 0x00, 0x04, 0x00, 0x24, 0xFF, 0xFF }), payload_of(changeSoftKeyMaskMessage));
	EXPECT_EQ(client->get_address(), static_cast<std::uint8_t>(changeSoftKeyMaskMessage.identifier >> 8));
	ASSERT_EQ(1U, server->deletedObjectPools.size());
	EXPECT_EQ(nullptr, server->managedWorkingSetList.front()->get_working_set_object());
	EXPECT_EQ(nullptr, server->get_active_working_set());
	expect_single_suspension(0x01, 8, 99, 0x0A);
}

TEST_F(VirtualTerminalServerBusTest, ValidMasksSendNoVTChangeMaskMessages)
{
	CANMessageFrame changeActiveMaskResponse = {};
	std::uint32_t changeActiveMaskMessages = 0;
	std::uint32_t changeSoftKeyMaskMessages = 0;
	std::uint32_t nacks = 0;

	ASSERT_TRUE(upload_pool(create_mask_validation_pool()));
	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0x0D, 0x00, 0xFF, 0xFF, 0xFF }, changeActiveMaskResponse));
	EXPECT_EQ(0x00, changeActiveMaskResponse.data[3]);
	count_responses_and_nacks(0x06, changeActiveMaskMessages, nacks);
	EXPECT_EQ(0U, changeActiveMaskMessages);

	receive_from_client(internalECU, client, { 0xAD, 0x00, 0x00, 0x0D, 0x00, 0xFF, 0xFF, 0xFF });
	count_responses_and_nacks(0x07, changeSoftKeyMaskMessages, nacks);
	EXPECT_EQ(0U, changeSoftKeyMaskMessages);
	EXPECT_TRUE(server->deletedObjectPools.empty());
	EXPECT_TRUE(server->suspensions.empty());
}

TEST_F(VirtualTerminalServerBusTest, DataMaskShowingAMissingChildSendsVTChangeActiveMask)
{
	CANMessageFrame changeActiveMaskResponse = {};
	CANMessageFrame changeActiveMaskMessage = {};

	// Container 15 on Data Mask 13 holds the missing object 99
	ASSERT_TRUE(upload_pool(create_mask_validation_pool(99)));
	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0x0D, 0x00, 0xFF, 0xFF, 0xFF }, changeActiveMaskResponse));
	EXPECT_EQ(0x00, changeActiveMaskResponse.data[3]);
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x06, changeActiveMaskMessage));

	// Mask 13, missing objects and pool being deleted, object 99 of parent 15
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x06, 0x0D, 0x00, 0x24, 0x63, 0x00, 0x0F, 0x00 }), payload_of(changeActiveMaskMessage));
	ASSERT_EQ(1U, server->deletedObjectPools.size());
	expect_single_suspension(0x01, 15, 99, 0x0A);
}

TEST_F(VirtualTerminalServerBusTest, MissingChildOfAHiddenContainerIsReportedWhenTheContainerIsShown)
{
	CANMessageFrame response = {};
	CANMessageFrame changeActiveMaskMessage = {};
	std::uint32_t changeActiveMaskMessages = 0;
	std::uint32_t nacks = 0;

	ASSERT_TRUE(upload_pool(create_mask_validation_pool(99, 1)));
	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0x0D, 0x00, 0xFF, 0xFF, 0xFF }, response));
	count_responses_and_nacks(0x06, changeActiveMaskMessages, nacks);
	EXPECT_EQ(0U, changeActiveMaskMessages);
	EXPECT_TRUE(server->deletedObjectPools.empty());

	ASSERT_TRUE(send_and_poll({ 0xA0, 0x0F, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }, response));
	EXPECT_EQ(0x00, response.data[4]);
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x06, changeActiveMaskMessage));
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x06, 0x0D, 0x00, 0x24, 0x63, 0x00, 0x0F, 0x00 }), payload_of(changeActiveMaskMessage));
	EXPECT_EQ(1U, server->deletedObjectPools.size());
}

TEST_F(VirtualTerminalServerBusTest, ObjectPointerOfTheShownSoftKeyMaskIsCheckedWhenItChanges)
{
	CANMessageFrame response = {};
	CANMessageFrame changeSoftKeyMaskMessage = {};
	std::uint32_t changeSoftKeyMaskMessages = 0;
	std::uint32_t nacks = 0;

	ASSERT_TRUE(upload_pool(create_mask_validation_pool()));

	// Object Pointer 8 of the shown Soft Key Mask 4 to NULL shows nothing, and to Key 9 shows the key
	ASSERT_TRUE(send_and_poll({ 0xA8, 0x08, 0x00, 0xFF, 0xFF, 0xFF, 0x00, 0x00 }, response));
	EXPECT_EQ(0x00, response.data[3]);
	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0x03, 0x00, 0xFF, 0xFF, 0xFF }, response));
	ASSERT_TRUE(send_and_poll({ 0xA8, 0x08, 0x00, 0xFF, 0x09, 0x00, 0x00, 0x00 }, response));
	count_responses_and_nacks(0x07, changeSoftKeyMaskMessages, nacks);
	EXPECT_EQ(0U, changeSoftKeyMaskMessages);

	// A Button can't be shown in a Soft Key Mask: an error, but the pool is kept
	ASSERT_TRUE(send_and_poll({ 0xA8, 0x08, 0x00, 0xFF, 0x0B, 0x00, 0x00, 0x00 }, response));
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x07, changeSoftKeyMaskMessage));
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x07, 0x03, 0x00, 0x04, 0x00, 0x08, 0xFF, 0xFF }), payload_of(changeSoftKeyMaskMessage));
	EXPECT_TRUE(server->deletedObjectPools.empty());

	// The missing object 99 is refused right away as an invalid value (ISO 11783-6 4.6.11.5), so the pool is kept
	ASSERT_TRUE(send_and_poll({ 0xA8, 0x08, 0x00, 0xFF, 0x63, 0x00, 0x00, 0x00 }, response));
	EXPECT_EQ(0x02, response.data[3]);
	changeSoftKeyMaskMessages = 0;
	count_responses_and_nacks(0x07, changeSoftKeyMaskMessages, nacks);
	EXPECT_EQ(0U, changeSoftKeyMaskMessages);
	EXPECT_TRUE(server->deletedObjectPools.empty());
}

/// @brief Builds the object pool of AEF conformance test 12505 ("Invalid_VariableReference.iop")
/// @details Working Set 0 is selectable, with Data Mask 1 active, which shows Output String 10 ("VALID"). Data Mask 1000 shows
/// Output String 11 ("FAULTY") with Font Attributes fontReference and String Variable variableReference. In the conformance test the variable
/// 0x1111 does not exist.
/// @param[in] variableReference The variable reference of Output String 11
/// @param[in] fontReference The font attributes of Output String 11, Font Attributes 0x59D9 exists
/// @param[in] extraObjects Objects added at the end of the pool
/// @param[in] macroID The macro Output String 11 runs on a change of its value, or 0xFF for none
/// @returns The object pool, starting with the Object Pool Transfer function code
static std::vector<std::uint8_t> create_variable_reference_pool(std::uint16_t variableReference = 0x1111,
                                                                std::uint16_t fontReference = 0x59D9,
                                                                std::initializer_list<std::uint8_t> extraObjects = {},
                                                                std::uint8_t macroID = 0xFF)
{
	std::vector<std::uint8_t> pool = { 0x11 };
	const auto add = [&pool](std::initializer_list<std::uint8_t> object) { pool.insert(pool.end(), object); };

	// Working Set 0, Data Mask 1 active, shows Object Pointer 2, which points to NULL
	add({ 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x01, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00 });
	add({ 0x02, 0x00, 0x1B, 0xFF, 0xFF });
	// Data Mask 1 shows Output String 10 "VALID"
	add({ 0x01, 0x00, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00 });
	add({ 0x0A, 0x00, 0x0B, 0x64, 0x00, 0x14, 0x00, 0x00, 0xD9, 0x59, 0x00, 0xFF, 0xFF, 0x00, 0x05, 0x00, 'V', 'A', 'L', 'I', 'D', 0x00 });
	add({ 0xD9, 0x59, 0x17, 0x00, 0x02, 0x00, 0x00, 0x00 });
	// Data Mask 1000 shows Output String 11 "FAULTY"
	add({ 0xE8, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x00, 0x0B, 0x00, 0x00, 0x00, 0x00, 0x00 });
	add({ 0x0B,
	      0x00,
	      0x0B,
	      0x64,
	      0x00,
	      0x14,
	      0x00,
	      0x00,
	      static_cast<std::uint8_t>(fontReference & 0xFF),
	      static_cast<std::uint8_t>(fontReference >> 8),
	      0x00,
	      static_cast<std::uint8_t>(variableReference & 0xFF),
	      static_cast<std::uint8_t>(variableReference >> 8),
	      0x00,
	      0x06,
	      0x00,
	      'F',
	      'A',
	      'U',
	      'L',
	      'T',
	      'Y' });
	if (0xFF == macroID)
	{
		add({ 0x00 });
	}
	else
	{
		add({ 0x01, 0x0A, macroID });
	}
	add(extraObjects);
	return pool;
}

TEST_F(VirtualTerminalServerBusTest, MissingVariableReferenceOfAShownObjectDeletesThePool)
{
	CANMessageFrame changeActiveMaskResponse = {};
	CANMessageFrame changeActiveMaskMessage = {};

	// AEF conformance test 12505: the pool is accepted, and the missing variable is found when Data Mask 1000 is shown
	ASSERT_TRUE(upload_pool(create_variable_reference_pool()));
	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF }, changeActiveMaskResponse));
	EXPECT_EQ(std::vector<std::uint8_t>({ 0xAD, 0xE8, 0x03, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(changeActiveMaskResponse));
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x06, changeActiveMaskMessage));

	// Mask 1000, missing objects and pool being deleted, Output String 11 of parent 1000
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x06, 0xE8, 0x03, 0x24, 0x0B, 0x00, 0xE8, 0x03 }), payload_of(changeActiveMaskMessage));
	EXPECT_EQ(client->get_address(), static_cast<std::uint8_t>(changeActiveMaskMessage.identifier >> 8));
	ASSERT_EQ(1U, server->deletedObjectPools.size());
	EXPECT_EQ(nullptr, server->managedWorkingSetList.front()->get_working_set_object());
	expect_single_suspension(0x01, 0x03E8, 0x000B, 0x0A);
}

TEST_F(VirtualTerminalServerBusTest, VariableReferenceOfTheWrongTypeIsReportedButThePoolKept)
{
	CANMessageFrame changeActiveMaskResponse = {};
	CANMessageFrame changeActiveMaskMessage = {};

	// Number Variable 0x1111 can't be the value of an Output String
	ASSERT_TRUE(upload_pool(create_variable_reference_pool(0x1111, 0x59D9, { 0x11, 0x11, 0x15, 0x00, 0x00, 0x00, 0x00 })));
	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF }, changeActiveMaskResponse));
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x06, changeActiveMaskMessage));
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x06, 0xE8, 0x03, 0x08, 0x0B, 0x00, 0xE8, 0x03 }), payload_of(changeActiveMaskMessage));
	EXPECT_TRUE(server->deletedObjectPools.empty());
	EXPECT_TRUE(server->suspensions.empty());
	EXPECT_NE(nullptr, server->managedWorkingSetList.front()->get_working_set_object());
}

TEST_F(VirtualTerminalServerBusTest, ExistingVariableReferenceSendsNoVTChangeActiveMask)
{
	CANMessageFrame changeActiveMaskResponse = {};
	std::uint32_t changeActiveMaskMessages = 0;
	std::uint32_t nacks = 0;

	// String Variable 0x1111 exists
	ASSERT_TRUE(upload_pool(create_variable_reference_pool(0x1111, 0x59D9, { 0x11, 0x11, 0x16, 0x02, 0x00, 'O', 'K' })));
	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF }, changeActiveMaskResponse));
	EXPECT_EQ(0x00, changeActiveMaskResponse.data[3]);
	count_responses_and_nacks(0x06, changeActiveMaskMessages, nacks);
	EXPECT_EQ(0U, changeActiveMaskMessages);
	EXPECT_TRUE(server->deletedObjectPools.empty());
}

TEST_F(VirtualTerminalServerBusTest, NullVariableReferenceSendsNoVTChangeActiveMask)
{
	CANMessageFrame changeActiveMaskResponse = {};
	std::uint32_t changeActiveMaskMessages = 0;
	std::uint32_t nacks = 0;

	ASSERT_TRUE(upload_pool(create_variable_reference_pool(NULL_OBJECT_ID)));
	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF }, changeActiveMaskResponse));
	EXPECT_EQ(0x00, changeActiveMaskResponse.data[3]);
	count_responses_and_nacks(0x06, changeActiveMaskMessages, nacks);
	EXPECT_EQ(0U, changeActiveMaskMessages);
	EXPECT_TRUE(server->deletedObjectPools.empty());
}

TEST_F(VirtualTerminalServerBusTest, MissingFontAttributesOfAShownObjectDeletesThePool)
{
	CANMessageFrame changeActiveMaskResponse = {};
	CANMessageFrame changeActiveMaskMessage = {};

	ASSERT_TRUE(upload_pool(create_variable_reference_pool(NULL_OBJECT_ID, 0x59DA)));
	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF }, changeActiveMaskResponse));
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x06, changeActiveMaskMessage));
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x06, 0xE8, 0x03, 0x24, 0x0B, 0x00, 0xE8, 0x03 }), payload_of(changeActiveMaskMessage));
	EXPECT_EQ(1U, server->deletedObjectPools.size());
	expect_single_suspension(0x01, 0x03E8, 0x000B, 0x0A);
}

TEST_F(VirtualTerminalServerBusTest, MissingMacroOfAShownObjectDeletesThePool)
{
	CANMessageFrame changeActiveMaskResponse = {};
	CANMessageFrame changeActiveMaskMessage = {};

	// Output String 11 runs the missing Macro 5
	ASSERT_TRUE(upload_pool(create_variable_reference_pool(NULL_OBJECT_ID, 0x59D9, {}, 0x05)));
	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF }, changeActiveMaskResponse));
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x06, changeActiveMaskMessage));
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x06, 0xE8, 0x03, 0x24, 0x0B, 0x00, 0xE8, 0x03 }), payload_of(changeActiveMaskMessage));
	EXPECT_EQ(1U, server->deletedObjectPools.size());
}

/// @brief Builds Output String 11 of create_variable_reference_pool() for a runtime update of the pool
/// @param[in] fontReference The font attributes of Output String 11, Font Attributes 0x59D9 exists
/// @returns The object pool update, starting with the Object Pool Transfer function code
static std::vector<std::uint8_t> create_output_string_11_update(std::uint16_t fontReference)
{
	return { 0x11, 0x0B, 0x00, 0x0B, 0x64, 0x00, 0x14, 0x00, 0x00, static_cast<std::uint8_t>(fontReference & 0xFF), static_cast<std::uint8_t>(fontReference >> 8), 0x00, 0xFF, 0xFF, 0x00, 0x06, 0x00, 'F', 'A', 'U', 'L', 'T', 'Y', 0x00 };
}

TEST_F(VirtualTerminalServerBusTest, RuntimeUpdateThatLeavesTheShownMaskWithAMissingObjectIsRejected)
{
	CANMessageFrame response = {};
	std::uint32_t changeActiveMaskMessages = 0;
	std::uint32_t nacks = 0;

	// AEF conformance test 12554: Data Mask 1000 is shown, and the update gives its Output String 11 the missing Font Attributes 0x59DA
	ASSERT_TRUE(upload_pool(create_variable_reference_pool(NULL_OBJECT_ID)));
	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF }, response));
	EXPECT_EQ(0x00, response.data[3]);
	receive_tp_from_client(internalECU, client, create_output_string_11_update(0x59DA));
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));

	// Errors in the pool, Output String 11 of parent 1000, unknown object reference and pool deleted (C.2.5, C.2.6)
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x12, 0x01, 0xE8, 0x03, 0x0B, 0x00, 0x0A, 0xFF }), payload_of(response));
	server->run_update();
	count_responses_and_nacks(0x06, changeActiveMaskMessages, nacks);
	EXPECT_EQ(0U, changeActiveMaskMessages);
	ASSERT_EQ(1U, server->deletedObjectPools.size());
	EXPECT_EQ(nullptr, server->managedWorkingSetList.front()->get_working_set_object());
	EXPECT_EQ(nullptr, server->get_active_working_set());
	ASSERT_FALSE(server->parseResults.empty());
	EXPECT_FALSE(server->parseResults.back());
	expect_single_suspension(0x01, 0x03E8, 0x000B, 0x0A);
}

TEST_F(VirtualTerminalServerBusTest, RuntimeUpdateOfAnObjectThatIsNotShownIsCheckedWhenItIsShown)
{
	CANMessageFrame response = {};
	CANMessageFrame changeActiveMaskMessage = {};

	// Data Mask 1 is shown, and Output String 11 is on Data Mask 1000
	ASSERT_TRUE(upload_pool(create_variable_reference_pool(NULL_OBJECT_ID)));
	receive_tp_from_client(internalECU, client, create_output_string_11_update(0x59DA));
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x12, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF }), payload_of(response));
	server->run_update();
	EXPECT_TRUE(server->deletedObjectPools.empty());
	EXPECT_NE(nullptr, server->get_active_working_set());

	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF }, response));
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x06, changeActiveMaskMessage));
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x06, 0xE8, 0x03, 0x24, 0x0B, 0x00, 0xE8, 0x03 }), payload_of(changeActiveMaskMessage));
	EXPECT_EQ(1U, server->deletedObjectPools.size());
}

TEST_F(VirtualTerminalServerBusTest, RuntimeUpdateOfAShownObjectWithValidReferencesIsAccepted)
{
	CANMessageFrame response = {};
	std::uint32_t changeActiveMaskMessages = 0;
	std::uint32_t nacks = 0;

	ASSERT_TRUE(upload_pool(create_variable_reference_pool(NULL_OBJECT_ID)));
	ASSERT_TRUE(send_and_poll({ 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF }, response));
	receive_tp_from_client(internalECU, client, create_output_string_11_update(0x59D9));
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));
	EXPECT_EQ(0x00, response.data[1]);
	count_responses_and_nacks(0x06, changeActiveMaskMessages, nacks);
	EXPECT_EQ(0U, changeActiveMaskMessages);
	EXPECT_TRUE(server->deletedObjectPools.empty());
	EXPECT_TRUE(server->suspensions.empty());
	EXPECT_NE(nullptr, server->get_active_working_set());
}

TEST_F(VirtualTerminalServerBusTest, VTChangeMaskResponsesOfTheWorkingSetAreNotAnsweredAsUnsupported)
{
	std::uint32_t unsupportedResponses = 0;
	std::uint32_t nacks = 0;

	server->version = VirtualTerminalBase::VTVersion::Version5;
	ASSERT_TRUE(upload_pool(create_mask_validation_pool()));

	// H.15 and H.17, which the working set sends after the VT Change Active Mask and VT Change Soft Key Mask messages
	receive_from_client(internalECU, client, { 0x06, 0x03, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0x07, 0x03, 0x00, 0x04, 0x00, 0xFF, 0xFF, 0xFF });
	count_responses_and_nacks(0xFD, unsupportedResponses, nacks);
	EXPECT_EQ(0U, unsupportedResponses);
	EXPECT_EQ(0U, nacks);
	EXPECT_TRUE(server->deletedObjectPools.empty());
}

TEST_F(VirtualTerminalServerBusTest, ChangePolygonScaleRescalesThePointsAndRepaints)
{
	std::uint32_t repaints = 0;
	server->get_on_repaint_event_dispatcher().add_listener([&repaints](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) { repaints++; });

	CANMessageFrame response = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	const std::uint32_t repaintsBeforeScale = repaints;
	const bool answered = send_and_poll({ 0xB7, 0x02, 0x00, 0x96, 0x00, 0x19, 0x00, 0xFF }, response);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB7, 0x02, 0x00, 0x96, 0x00, 0x19, 0x00, 0x00 }), payload_of(response));
	EXPECT_EQ(repaintsBeforeScale + 1, repaints);

	auto polygon = std::static_pointer_cast<OutputPolygon>(server->managedWorkingSetList.front()->get_object_by_id(2));
	EXPECT_EQ(150, polygon->get_width());
	EXPECT_EQ(25, polygon->get_height());
	EXPECT_EQ(0, polygon->get_point(0).xValue);
	EXPECT_EQ(0, polygon->get_point(0).yValue);
	EXPECT_EQ(150, polygon->get_point(1).xValue);
	EXPECT_EQ(0, polygon->get_point(1).yValue);
	// (33 * 150 + 50) / 100 and (17 * 25 + 25) / 50: the formula rounds to the nearest pixel
	EXPECT_EQ(50, polygon->get_point(2).xValue);
	EXPECT_EQ(9, polygon->get_point(2).yValue);
}

TEST_F(VirtualTerminalServerBusTest, ChangePolygonScaleRejectsUnknownAndWrongObjectsAndAZeroOldWidth)
{
	CANMessageFrame unknownObjectResponse = {};
	CANMessageFrame lineResponse = {};
	CANMessageFrame zeroWidthResponse = {};
	CANMessageFrame zeroOldWidthResponse = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	const bool unknownObjectAnswered = send_and_poll({ 0xB7, 0xD0, 0x07, 0x96, 0x00, 0x19, 0x00, 0xFF }, unknownObjectResponse);
	const bool lineAnswered = send_and_poll({ 0xB7, 0x03, 0x00, 0x96, 0x00, 0x19, 0x00, 0xFF }, lineResponse);
	const bool zeroWidthAnswered = send_and_poll({ 0xB7, 0x02, 0x00, 0x00, 0x00, 0x19, 0x00, 0xFF }, zeroWidthResponse);
	const bool zeroOldWidthAnswered = send_and_poll({ 0xB7, 0x02, 0x00, 0x96, 0x00, 0x19, 0x00, 0xFF }, zeroOldWidthResponse);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(unknownObjectAnswered);
	EXPECT_EQ(0x01, unknownObjectResponse.data[7]);
	ASSERT_TRUE(lineAnswered);
	EXPECT_EQ(0x01, lineResponse.data[7]);
	EXPECT_EQ(10, server->managedWorkingSetList.front()->get_object_by_id(3)->get_width());
	ASSERT_TRUE(zeroWidthAnswered);
	EXPECT_EQ(0x00, zeroWidthResponse.data[7]);
	ASSERT_TRUE(zeroOldWidthAnswered);
	EXPECT_EQ(0x10, zeroOldWidthResponse.data[7]);
	EXPECT_EQ(0, server->managedWorkingSetList.front()->get_object_by_id(2)->get_width());
}

TEST_F(VirtualTerminalServerBusTest, ChangePolygonScaleRejectsAPointThatWouldNotFitIn16Bits)
{
	std::uint32_t repaints = 0;
	server->get_on_repaint_event_dispatcher().add_listener([&repaints](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) { repaints++; });
	CANMessageFrame pointResponse = {};
	CANMessageFrame scaleResponse = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	const bool pointAnswered = send_and_poll({ 0xB6, 0x02, 0x00, 0x02, 0xC8, 0x00, 0x11, 0x00 }, pointResponse);
	const std::uint32_t repaintsBeforeScale = repaints;
	// Point 2 is now at x = 200, so (200 * 65535 + 50) / 100 needs 17 bits, while point 1 before it would fit
	const bool scaleAnswered = send_and_poll({ 0xB7, 0x02, 0x00, 0xFF, 0xFF, 0x19, 0x00, 0xFF }, scaleResponse);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(pointAnswered);
	EXPECT_EQ(0x00, pointResponse.data[3]);
	ASSERT_TRUE(scaleAnswered);
	EXPECT_EQ(0x10, scaleResponse.data[7]);
	EXPECT_EQ(repaintsBeforeScale, repaints);

	auto polygon = std::static_pointer_cast<OutputPolygon>(server->managedWorkingSetList.front()->get_object_by_id(2));
	EXPECT_EQ(100, polygon->get_width());
	EXPECT_EQ(50, polygon->get_height());
	EXPECT_EQ(100, polygon->get_point(1).xValue);
	EXPECT_EQ(200, polygon->get_point(2).xValue);
	EXPECT_EQ(17, polygon->get_point(2).yValue);
}

TEST_F(VirtualTerminalServerBusTest, ChangePolygonPointMovesThePointAndRepaints)
{
	std::uint32_t repaints = 0;
	server->get_on_repaint_event_dispatcher().add_listener([&repaints](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) { repaints++; });

	CANMessageFrame response = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	const std::uint32_t repaintsBeforeChange = repaints;
	const bool answered = send_and_poll({ 0xB6, 0x02, 0x00, 0x02, 0x28, 0x00, 0x1E, 0x00 }, response);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(answered);
	EXPECT_EQ(0x00, response.data[3]);
	EXPECT_EQ(repaintsBeforeChange + 1, repaints);

	auto polygon = std::static_pointer_cast<OutputPolygon>(server->managedWorkingSetList.front()->get_object_by_id(2));
	EXPECT_EQ(40, polygon->get_point(2).xValue);
	EXPECT_EQ(30, polygon->get_point(2).yValue);
}

TEST_F(VirtualTerminalServerBusTest, ChangePolygonScaleInAShortFrameIsIgnored)
{
	CANMessageFrame response = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	const bool answered = send_and_poll({ 0xB7, 0x02, 0x00, 0x96, 0x00, 0x19, 0x00 }, response);

	ASSERT_TRUE(connected);
	EXPECT_FALSE(answered);
	EXPECT_EQ(100, server->managedWorkingSetList.front()->get_object_by_id(2)->get_width());
}

TEST_F(VirtualTerminalServerBusTest, GetAttributeValueAnswersWithTheCurrentValue)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	CANMessageFrame widthResponse = {};
	CANMessageFrame lineHeightResponse = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	// Polygon 2 attribute 1 is its width, Line 3 attribute 3 its height
	const bool widthAnswered = send_and_poll({ 0xB9, 0x02, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }, widthResponse);
	const bool lineHeightAnswered = send_and_poll({ 0xB9, 0x03, 0x00, 0x03, 0xFF, 0xFF, 0xFF, 0xFF }, lineHeightResponse);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(widthAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB9, 0x02, 0x00, 0x01, 0x64, 0x00, 0x00, 0x00 }), payload_of(widthResponse));
	ASSERT_TRUE(lineHeightAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB9, 0x03, 0x00, 0x03, 0x14, 0x00, 0x00, 0x00 }), payload_of(lineHeightResponse));
}

TEST_F(VirtualTerminalServerBusTest, GetAttributeValueReportsAnUnknownObjectOrAttribute)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	CANMessageFrame unknownObjectResponse = {};
	CANMessageFrame unknownAttributeResponse = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	const bool unknownObjectAnswered = send_and_poll({ 0xB9, 0xD0, 0x07, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }, unknownObjectResponse);
	const bool unknownAttributeAnswered = send_and_poll({ 0xB9, 0x02, 0x00, 0x63, 0xFF, 0xFF, 0xFF, 0xFF }, unknownAttributeResponse);

	ASSERT_TRUE(connected);
	// ISO 11783-6 F.59: object ID field 0xFFFF, the attribute ID, the requested object ID, then the error codes
	ASSERT_TRUE(unknownObjectAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB9, 0xFF, 0xFF, 0x01, 0xD0, 0x07, 0x01, 0xFF }), payload_of(unknownObjectResponse));
	ASSERT_TRUE(unknownAttributeAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB9, 0xFF, 0xFF, 0x63, 0x02, 0x00, 0x02, 0xFF }), payload_of(unknownAttributeResponse));
}

TEST_F(VirtualTerminalServerBusTest, GetAttributeValueAnswersReadOnlyAndTypeAttributes)
{
	server->version = VirtualTerminalBase::VTVersion::Version6;
	CANMessageFrame archedValueResponse = {};
	CANMessageFrame scaledTypeResponse = {};
	CANMessageFrame scaledValueResponse = {};

	// The polygon and line pool plus Output Arched Bar Graph 6 (value 50) and Scaled Graphic 7 (no graphic), on no mask
	std::vector<std::uint8_t> pool = POLYGON_AND_LINE_OBJECT_POOL;
	pool.insert(pool.end(), { 0x06, 0x00, 0x13, 0x28, 0x00, 0x28, 0x00, 0x06, 0x00, 0x13, 0x00, 0x5A, 0x05, 0x00, 0x00, 0x00, 0x64, 0x00, 0xFF, 0xFF, 0x32, 0x00, 0xFF, 0xFF, 0x19, 0x00, 0x00 });
	pool.insert(pool.end(), { 0x07, 0x00, 0x30, 0x64, 0x00, 0x32, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00 });

	const bool connected = upload_pool(pool);
	// ISO 11783-6 Table B.39: the arched bar graph's value is the read-only attribute 14
	const bool archedValueAnswered = send_and_poll({ 0xB9, 0x06, 0x00, 0x0E, 0xFF, 0xFF, 0xFF, 0xFF }, archedValueResponse);
	// Table B.76: the scaled graphic's type is attribute 0, its graphic object attribute 5
	const bool scaledTypeAnswered = send_and_poll({ 0xB9, 0x07, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }, scaledTypeResponse);
	const bool scaledValueAnswered = send_and_poll({ 0xB9, 0x07, 0x00, 0x05, 0xFF, 0xFF, 0xFF, 0xFF }, scaledValueResponse);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(archedValueAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB9, 0x06, 0x00, 0x0E, 0x32, 0x00, 0x00, 0x00 }), payload_of(archedValueResponse));
	ASSERT_TRUE(scaledTypeAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB9, 0x07, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00 }), payload_of(scaledTypeResponse));
	ASSERT_TRUE(scaledValueAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB9, 0x07, 0x00, 0x05, 0xFF, 0xFF, 0x00, 0x00 }), payload_of(scaledValueResponse));
}

TEST_F(VirtualTerminalServerBusTest, GetAttributeValueIsNotAnsweredBeforeVersion4)
{
	CANMessageFrame response = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	const bool answered = send_and_poll({ 0xB9, 0x02, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }, response);

	ASSERT_TRUE(connected);
	EXPECT_FALSE(answered);
}

TEST_F(VirtualTerminalServerBusTest, ChangeEndPointChangesTheLineRepaintsAndRunsItsMacro)
{
	std::uint32_t repaints = 0;
	server->get_on_repaint_event_dispatcher().add_listener([&repaints](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) { repaints++; });

	CANMessageFrame response = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	const std::uint32_t repaintsBeforeChange = repaints;
	const bool answered = send_and_poll({ 0xA9, 0x03, 0x00, 0x28, 0x00, 0x1E, 0x00, 0x01 }, response);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(answered);
	EXPECT_EQ(0x03, response.data[1]);
	EXPECT_EQ(0x00, response.data[2]);
	EXPECT_EQ(0x00, response.data[3]);
	EXPECT_EQ(0xFF, response.data[4]);
	EXPECT_EQ(0xFF, response.data[7]);
	// One for the end point, one for the Change Size the macro runs
	EXPECT_EQ(repaintsBeforeChange + 2, repaints);

	auto line = std::static_pointer_cast<OutputLine>(server->managedWorkingSetList.front()->get_object_by_id(3));
	EXPECT_EQ(40, line->get_width());
	EXPECT_EQ(30, line->get_height());
	EXPECT_EQ(OutputLine::LineDirection::BottomLeftToTopRight, line->get_line_direction());
	EXPECT_EQ(7, server->managedWorkingSetList.front()->get_object_by_id(2)->get_width());
	EXPECT_EQ(8, server->managedWorkingSetList.front()->get_object_by_id(2)->get_height());
}

TEST_F(VirtualTerminalServerBusTest, CommandsRunByAMacroSendNoResponse)
{
	CANMessageFrame response = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	// Changing Line 3's end point runs Macro 5, whose Change Size of Polygon 2 must not be answered
	const bool answered = send_and_poll({ 0xA9, 0x03, 0x00, 0x28, 0x00, 0x1E, 0x00, 0x01 }, response, 0xA6);

	ASSERT_TRUE(connected);
	EXPECT_FALSE(answered);
	EXPECT_EQ(7, server->managedWorkingSetList.front()->get_object_by_id(2)->get_width());
}

TEST_F(VirtualTerminalServerBusTest, ExecuteMacroCommandIsStillAnswered)
{
	CANMessageFrame response = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	// The working set's own Execute Macro is answered once Macro 5 has finished
	const bool answered = send_and_poll({ 0xBE, 0x05, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xBE, 0x05, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));
	EXPECT_EQ(7, server->managedWorkingSetList.front()->get_object_by_id(2)->get_width());
}

TEST_F(VirtualTerminalServerBusTest, ExecuteMacroCommandResponseCarriesTheErrorAtIndex2)
{
	CANMessageFrame response = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	// Object 2 is a polygon, not a macro
	const bool answered = send_and_poll({ 0xBE, 0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xBE, 0x02, 0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));
}

TEST_F(VirtualTerminalServerBusTest, ExecuteExtendedMacroCommandResponseCarriesBothIDBytes)
{
	CANMessageFrame response = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	const bool answered = send_and_poll({ 0xBC, 0x34, 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xBC, 0x34, 0x12, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));
}

TEST_F(VirtualTerminalServerBusTest, ThrowingMacroCommandDoesNotSilenceLaterResponses)
{
	CANMessageFrame response = {};

	ASSERT_TRUE(upload_pool(POLYGON_AND_LINE_OBJECT_POOL));

	// Macro 5's Change Size repaints, so this throws out of execute_macro
	const auto listener = server->get_on_repaint_event_dispatcher().add_listener([](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) { throw std::runtime_error("repaint failed"); });
	EXPECT_THROW(server->execute_macro_for_test(5, server->managedWorkingSetList.front()), std::runtime_error);
	server->get_on_repaint_event_dispatcher().remove_listener(listener);

	const bool answered = send_and_poll({ 0xA6, 0x02, 0x00, 0x09, 0x00, 0x0A, 0x00, 0xFF }, response);

	EXPECT_TRUE(answered);
}

TEST_F(VirtualTerminalServerBusTest, ChangeEndPointRejectsUnknownAndWrongObjectsAndAnInvalidLineDirection)
{
	CANMessageFrame unknownObjectResponse = {};
	CANMessageFrame polygonResponse = {};
	CANMessageFrame invalidDirectionResponse = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	const bool unknownObjectAnswered = send_and_poll({ 0xA9, 0xD0, 0x07, 0x28, 0x00, 0x1E, 0x00, 0x01 }, unknownObjectResponse);
	const bool polygonAnswered = send_and_poll({ 0xA9, 0x02, 0x00, 0x28, 0x00, 0x1E, 0x00, 0x01 }, polygonResponse);
	const bool invalidDirectionAnswered = send_and_poll({ 0xA9, 0x03, 0x00, 0x28, 0x00, 0x1E, 0x00, 0x02 }, invalidDirectionResponse);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(unknownObjectAnswered);
	EXPECT_EQ(0x01, unknownObjectResponse.data[3]);
	ASSERT_TRUE(polygonAnswered);
	EXPECT_EQ(0x01, polygonResponse.data[3]);
	EXPECT_EQ(100, server->managedWorkingSetList.front()->get_object_by_id(2)->get_width());
	ASSERT_TRUE(invalidDirectionAnswered);
	EXPECT_EQ(0x02, invalidDirectionResponse.data[3]);
	EXPECT_EQ(10, server->managedWorkingSetList.front()->get_object_by_id(3)->get_width());
}

TEST_F(VirtualTerminalServerBusTest, ChangeEndPointInAShortFrameIsIgnored)
{
	CANMessageFrame response = {};

	const bool connected = upload_pool(POLYGON_AND_LINE_OBJECT_POOL);
	const bool answered = send_and_poll({ 0xA9, 0x03, 0x00, 0x28, 0x00, 0x1E, 0x00 }, response);

	ASSERT_TRUE(connected);
	EXPECT_FALSE(answered);
	EXPECT_EQ(10, server->managedWorkingSetList.front()->get_object_by_id(3)->get_width());
}

/// @brief Returns the label of an object in the Object Label Reference List 0x30 of the OBJECT_LABEL_OBJECT_POOL
static const ObjectLabelReferenceList::ObjectLabel *get_test_object_label(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet, std::uint16_t labelledObjectID)
{
	const ObjectLabelReferenceList::ObjectLabel *retVal = nullptr;
	auto labelList = workingSet->get_object_by_id(0x30);

	if ((nullptr != labelList) && (VirtualTerminalObjectType::ObjectLabelRefrenceList == labelList->get_object_type()))
	{
		retVal = std::static_pointer_cast<ObjectLabelReferenceList>(labelList)->get_label(labelledObjectID);
	}
	return retVal;
}

TEST_F(VirtualTerminalServerBusTest, ChangeObjectLabelChangesTheLabel)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	CANMessageFrame response = {};

	const bool connected = upload_pool(OBJECT_LABEL_OBJECT_POOL);
	const bool answered = send_and_poll({ 0xB5, 0x29, 0xA0, 0xF0, 0x55, 0x01, 0xFF, 0xFF }, response);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB5, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));

	const auto label = get_test_object_label(server->managedWorkingSetList.front(), 0xA029);
	ASSERT_NE(nullptr, label);
	EXPECT_EQ(0x55F0, label->get_string_variable_id());
	EXPECT_EQ(1, label->get_font_type());
	EXPECT_EQ(NULL_OBJECT_ID, label->get_graphic_id());
}

TEST_F(VirtualTerminalServerBusTest, ChangeObjectLabelRejectsAnObjectThatIsNotListed)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	CANMessageFrame response = {};

	const bool connected = upload_pool(OBJECT_LABEL_OBJECT_POOL);
	// Object 0 exists, but has no label, and the command does not add one
	const bool answered = send_and_poll({ 0xB5, 0x00, 0x00, 0xF0, 0x55, 0x01, 0xFF, 0xFF }, response);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB5, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));
	EXPECT_EQ(nullptr, get_test_object_label(server->managedWorkingSetList.front(), 0x0000));
}

TEST_F(VirtualTerminalServerBusTest, ChangeObjectLabelRejectsAStringThatIsNoStringVariable)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	CANMessageFrame numberVariableResponse = {};
	CANMessageFrame unknownObjectResponse = {};

	const bool connected = upload_pool(OBJECT_LABEL_OBJECT_POOL);
	const bool numberVariableAnswered = send_and_poll({ 0xB5, 0x29, 0xA0, 0x21, 0x00, 0x01, 0xFF, 0xFF }, numberVariableResponse);
	const bool unknownObjectAnswered = send_and_poll({ 0xB5, 0x29, 0xA0, 0x77, 0x77, 0x01, 0xFF, 0xFF }, unknownObjectResponse);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(numberVariableAnswered);
	EXPECT_EQ(0x02, numberVariableResponse.data[1]);
	ASSERT_TRUE(unknownObjectAnswered);
	EXPECT_EQ(0x02, unknownObjectResponse.data[1]);

	const auto label = get_test_object_label(server->managedWorkingSetList.front(), 0xA029);
	ASSERT_NE(nullptr, label);
	EXPECT_EQ(NULL_OBJECT_ID, label->get_string_variable_id());
}

TEST_F(VirtualTerminalServerBusTest, ChangeObjectLabelChecksTheFontTypeOnlyOfAnEightBitString)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	CANMessageFrame reservedResponse = {};
	CANMessageFrame proprietaryResponse = {};
	CANMessageFrame noStringResponse = {};
	CANMessageFrame wideStringResponse = {};

	const bool connected = upload_pool(OBJECT_LABEL_OBJECT_POOL);
	const bool reservedAnswered = send_and_poll({ 0xB5, 0x29, 0xA0, 0xF0, 0x55, 0x03, 0xFF, 0xFF }, reservedResponse);
	const bool proprietaryAnswered = send_and_poll({ 0xB5, 0x29, 0xA0, 0xF0, 0x55, 0xF0, 0xFF, 0xFF }, proprietaryResponse);
	const auto labelAfterInvalidFontTypes = *get_test_object_label(server->managedWorkingSetList.front(), 0xA029);
	// The font type is ignored without a string and for a WideString
	const bool noStringAnswered = send_and_poll({ 0xB5, 0x29, 0xA0, 0xFF, 0xFF, 0x03, 0xFF, 0xFF }, noStringResponse);
	const bool wideStringAnswered = send_and_poll({ 0xB5, 0x29, 0xA0, 0xF1, 0x55, 0x03, 0xFF, 0xFF }, wideStringResponse);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(reservedAnswered);
	EXPECT_EQ(0x04, reservedResponse.data[1]);
	ASSERT_TRUE(proprietaryAnswered);
	EXPECT_EQ(0x04, proprietaryResponse.data[1]);
	EXPECT_EQ(NULL_OBJECT_ID, labelAfterInvalidFontTypes.get_string_variable_id());
	ASSERT_TRUE(noStringAnswered);
	EXPECT_EQ(0x00, noStringResponse.data[1]);
	ASSERT_TRUE(wideStringAnswered);
	EXPECT_EQ(0x00, wideStringResponse.data[1]);

	const auto label = get_test_object_label(server->managedWorkingSetList.front(), 0xA029);
	ASSERT_NE(nullptr, label);
	EXPECT_EQ(0x55F1, label->get_string_variable_id());
	EXPECT_EQ(3, label->get_font_type());
}

TEST_F(VirtualTerminalServerBusTest, ChangeObjectLabelWithoutAnObjectLabelReferenceListReportsIt)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	CANMessageFrame response = {};

	const bool connected = upload_pool(SELECTABLE_OBJECT_POOL);
	const bool answered = send_and_poll({ 0xB5, 0x29, 0xA0, 0xF0, 0x55, 0x01, 0xFF, 0xFF }, response);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB5, 0x08, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));
}

TEST_F(VirtualTerminalServerBusTest, ChangeObjectLabelRejectsADesignatorOfAnInvalidObject)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	CANMessageFrame numberVariableResponse = {};
	CANMessageFrame unknownObjectResponse = {};
	CANMessageFrame objectPointerResponse = {};

	const bool connected = upload_pool(OBJECT_LABEL_OBJECT_POOL);
	const bool numberVariableAnswered = send_and_poll({ 0xB5, 0x29, 0xA0, 0xFF, 0xFF, 0x00, 0x21, 0x00 }, numberVariableResponse);
	const bool unknownObjectAnswered = send_and_poll({ 0xB5, 0x29, 0xA0, 0xFF, 0xFF, 0x00, 0x77, 0x77 }, unknownObjectResponse);
	const auto labelAfterInvalidDesignators = *get_test_object_label(server->managedWorkingSetList.front(), 0xA029);
	const bool objectPointerAnswered = send_and_poll({ 0xB5, 0x29, 0xA0, 0xFF, 0xFF, 0x00, 0x20, 0x00 }, objectPointerResponse);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(numberVariableAnswered);
	EXPECT_EQ(0x10, numberVariableResponse.data[1]);
	ASSERT_TRUE(unknownObjectAnswered);
	EXPECT_EQ(0x10, unknownObjectResponse.data[1]);
	EXPECT_EQ(NULL_OBJECT_ID, labelAfterInvalidDesignators.get_graphic_id());
	ASSERT_TRUE(objectPointerAnswered);
	EXPECT_EQ(0x00, objectPointerResponse.data[1]);

	const auto label = get_test_object_label(server->managedWorkingSetList.front(), 0xA029);
	ASSERT_NE(nullptr, label);
	EXPECT_EQ(0x0020, label->get_graphic_id());
}

TEST_F(VirtualTerminalServerBusTest, ChangeObjectLabelReportsEveryErrorOfTheCommand)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	CANMessageFrame response = {};

	const bool connected = upload_pool(OBJECT_LABEL_OBJECT_POOL);
	// Object 0 is not listed, 0x21 is no String Variable and no designator
	const bool answered = send_and_poll({ 0xB5, 0x00, 0x00, 0x21, 0x00, 0x03, 0x21, 0x00 }, response);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(answered);
	EXPECT_EQ(0x13, response.data[1]);
}

TEST_F(VirtualTerminalServerBusTest, ChangeObjectLabelRunByAMacroChangesTheLabelWithoutAResponse)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	CANMessageFrame macroResponse = {};
	CANMessageFrame labelResponse = {};

	const bool connected = upload_pool(OBJECT_LABEL_OBJECT_POOL);
	const bool macroAnswered = send_and_poll({ 0xBE, 0x40, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, macroResponse);
	const bool labelAnswered = poll_for_response(*server, testPlugin, 0xB5, labelResponse);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(macroAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xBE, 0x40, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(macroResponse));
	EXPECT_FALSE(labelAnswered);

	const auto label = get_test_object_label(server->managedWorkingSetList.front(), 0x0001);
	ASSERT_NE(nullptr, label);
	EXPECT_EQ(NULL_OBJECT_ID, label->get_string_variable_id());
	EXPECT_EQ(7, label->get_font_type());
	EXPECT_EQ(0x0020, label->get_graphic_id());
}

TEST_F(VirtualTerminalServerBusTest, ChangeObjectLabelInAShortFrameIsIgnored)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	CANMessageFrame response = {};

	const bool connected = upload_pool(OBJECT_LABEL_OBJECT_POOL);
	const bool answered = send_and_poll({ 0xB5, 0x29, 0xA0, 0xF0, 0x55, 0x01, 0xFF }, response);

	ASSERT_TRUE(connected);
	EXPECT_FALSE(answered);
	EXPECT_EQ(NULL_OBJECT_ID, get_test_object_label(server->managedWorkingSetList.front(), 0xA029)->get_string_variable_id());
}

TEST_F(VirtualTerminalServerBusTest, CommandsToObjectsOfTheWrongTypeReportTheErrorBitOfThatCommand)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;

	const auto errorByteOf = [&](std::uint8_t function, std::size_t errorByte) {
		CANMessageFrame response = {};
		return poll_for_response(*server, testPlugin, function, response) ? static_cast<int>(response.data[errorByte]) : -1;
	};
	const auto errorCodeOf = [&](std::initializer_list<std::uint8_t> command, std::size_t errorByte) {
		receive_from_client(internalECU, client, command);
		return errorByteOf(*command.begin(), errorByte);
	};

	const bool connected = upload_pool(INPUT_AND_CONTAINER_OBJECT_POOL);

	const int changeSize = errorCodeOf({ 0xA6, 0x01, 0x00, 0x0A, 0x00, 0x0A, 0x00, 0xFF }, 3);
	const int changeBackgroundColour = errorCodeOf({ 0xA7, 0x01, 0x00, 0x05, 0xFF, 0xFF, 0xFF, 0xFF }, 4);
	const int changeSoftKeyMask = errorCodeOf({ 0xAE, 0x01, 0x01, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }, 5);
	const int changePriority = errorCodeOf({ 0xB0, 0x01, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }, 4);
	const int changeListItem = errorCodeOf({ 0xB1, 0x01, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }, 6);
	const int changePolygonPoint = errorCodeOf({ 0xB6, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }, 3);

	const int childLocationOfANonParent = errorCodeOf({ 0xA5, 0x04, 0x00, 0x01, 0x00, 0x80, 0x80, 0xFF }, 5);
	const int childLocationOfANonChild = errorCodeOf({ 0xA5, 0x00, 0x00, 0x04, 0x00, 0x80, 0x80, 0xFF }, 5);
	const int childLocationOfAMissingChild = errorCodeOf({ 0xA5, 0x00, 0x00, 0xD0, 0x07, 0x80, 0x80, 0xFF }, 5);
	const int childLocationOfAChild = errorCodeOf({ 0xA5, 0x00, 0x00, 0x01, 0x00, 0x80, 0x80, 0xFF }, 5);
	receive_tp_from_client(internalECU, client, { 0xB4, 0x04, 0x00, 0x01, 0x00, 0x05, 0x00, 0x05, 0x00 });
	const int childPositionOfANonParent = errorByteOf(0xB4, 5);
	receive_tp_from_client(internalECU, client, { 0xB4, 0x00, 0x00, 0x04, 0x00, 0x05, 0x00, 0x05, 0x00 });
	const int childPositionOfANonChild = errorByteOf(0xB4, 5);

	const int selectNonInput = errorCodeOf({ 0xA2, 0x01, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, 4);
	const int selectDisabled = errorCodeOf({ 0xA2, 0x04, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, 4);
	const int selectNotOnActiveMask = errorCodeOf({ 0xA2, 0x05, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, 4);
	const int selectInHiddenContainer = errorCodeOf({ 0xA2, 0x03, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, 4);
	const int enable = errorCodeOf({ 0xA1, 0x04, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }, 4);
	const int selectWithInvalidOption = errorCodeOf({ 0xA2, 0x04, 0x00, 0x05, 0xFF, 0xFF, 0xFF, 0xFF }, 4);
	CANMessageFrame selectEnabled = {};
	const bool selectEnabledAnswered = send_and_poll({ 0xA2, 0x04, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, selectEnabled);
	server->version = VirtualTerminalBase::VTVersion::Version3;
	CANMessageFrame openOnVersion3 = {};
	const bool openOnVersion3Answered = send_and_poll({ 0xA2, 0x04, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }, openOnVersion3);

	ASSERT_TRUE(connected);
	EXPECT_EQ(0x01, changeSize);
	EXPECT_EQ(0x01, changeBackgroundColour);
	EXPECT_EQ(0x01, changeSoftKeyMask);
	EXPECT_EQ(0x01, changePriority);
	EXPECT_EQ(0x01, changeListItem);
	EXPECT_EQ(0x01, changePolygonPoint);

	EXPECT_EQ(0x01, childLocationOfANonParent);
	EXPECT_EQ(0x01, childLocationOfANonChild);
	EXPECT_EQ(0x02, childLocationOfAMissingChild);
	EXPECT_EQ(0x00, childLocationOfAChild);
	EXPECT_EQ(0x01, childPositionOfANonParent);
	EXPECT_EQ(0x01, childPositionOfANonChild);

	EXPECT_EQ(0x02, selectNonInput);
	EXPECT_EQ(0x01, selectDisabled);
	EXPECT_EQ(0x04, selectNotOnActiveMask);
	EXPECT_EQ(0x04, selectInHiddenContainer);
	EXPECT_EQ(0x00, enable);
	EXPECT_EQ(0x20, selectWithInvalidOption);
	ASSERT_TRUE(selectEnabledAnswered);
	EXPECT_EQ(0x01, selectEnabled.data[3]);
	EXPECT_EQ(0x00, selectEnabled.data[4]);
	ASSERT_TRUE(openOnVersion3Answered);
	EXPECT_EQ(0x01, openOnVersion3.data[3]);
	EXPECT_EQ(0x00, openOnVersion3.data[4]);
}

TEST_F(VirtualTerminalServerBusTest, ChangeNumericValueOfAnObjectPointerRejectsAMissingObject)
{
	CANMessageFrame missingObject = {};
	CANMessageFrame existingObject = {};
	CANMessageFrame nullObject = {};

	const bool connected = upload_pool(INPUT_AND_CONTAINER_OBJECT_POOL);
	auto objectPointer = std::static_pointer_cast<ObjectPointer>(server->managedWorkingSetList.front()->get_object_by_id(1));
	ASSERT_NE(nullptr, objectPointer);

	// Object 9999 does not exist, so the pointer keeps its NULL value
	const bool missingObjectAnswered = send_and_poll({ 0xA8, 0x01, 0x00, 0xFF, 0x0F, 0x27, 0x00, 0x00 }, missingObject);
	const std::uint16_t valueAfterMissingObject = objectPointer->get_value();
	const bool existingObjectAnswered = send_and_poll({ 0xA8, 0x01, 0x00, 0xFF, 0x03, 0x00, 0x00, 0x00 }, existingObject);
	const std::uint16_t valueAfterExistingObject = objectPointer->get_value();
	const bool nullObjectAnswered = send_and_poll({ 0xA8, 0x01, 0x00, 0xFF, 0xFF, 0xFF, 0x00, 0x00 }, nullObject);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(missingObjectAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xA8, 0x01, 0x00, 0x02, 0x0F, 0x27, 0x00, 0x00 }), payload_of(missingObject));
	EXPECT_EQ(NULL_OBJECT_ID, valueAfterMissingObject);
	ASSERT_TRUE(existingObjectAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xA8, 0x01, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00 }), payload_of(existingObject));
	EXPECT_EQ(3, valueAfterExistingObject);
	ASSERT_TRUE(nullObjectAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xA8, 0x01, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00 }), payload_of(nullObject));
	EXPECT_EQ(NULL_OBJECT_ID, objectPointer->get_value());
}

TEST_F(VirtualTerminalServerBusTest, ChangeNumericValueOfAScaledGraphicSelectsTheGraphic)
{
	CANMessageFrame graphic = {};
	CANMessageFrame wrongType = {};
	CANMessageFrame missingObject = {};
	CANMessageFrame changeAttribute = {};
	CANMessageFrame nullObject = {};

	auto pool = INPUT_AND_CONTAINER_OBJECT_POOL;
	// Scaled Graphic 50: 10 x 10 pixels, no graphic
	pool.insert(pool.end(), { 0x32, 0x00, 0x30, 0x0A, 0x00, 0x0A, 0x00, 0x03, 0x00, 0xFF, 0xFF, 0x00 });
	// Picture Graphic 51: 1 x 1 pixel with 256 colours
	pool.insert(pool.end(), { 0x33, 0x00, 0x14, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x02, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x0C });

	ASSERT_TRUE(upload_pool(pool));
	auto scaledGraphic = std::static_pointer_cast<ScaledGraphicObject>(server->managedWorkingSetList.front()->get_object_by_id(50));
	ASSERT_NE(nullptr, scaledGraphic);

	const bool graphicAnswered = send_and_poll({ 0xA8, 0x32, 0x00, 0xFF, 0x33, 0x00, 0x00, 0x00 }, graphic);
	const std::uint16_t valueAfterGraphic = scaledGraphic->get_graphic_id();
	// Object 2 is a Container, object 9999 does not exist
	const bool wrongTypeAnswered = send_and_poll({ 0xA8, 0x32, 0x00, 0xFF, 0x02, 0x00, 0x00, 0x00 }, wrongType);
	const bool missingObjectAnswered = send_and_poll({ 0xA8, 0x32, 0x00, 0xFF, 0x0F, 0x27, 0x00, 0x00 }, missingObject);
	const std::uint16_t valueAfterRefusals = scaledGraphic->get_graphic_id();
	const bool nullObjectAnswered = send_and_poll({ 0xA8, 0x32, 0x00, 0xFF, 0xFF, 0xFF, 0x00, 0x00 }, nullObject);
	const std::uint16_t valueAfterNull = scaledGraphic->get_graphic_id();
	const bool changeAttributeAnswered = send_and_poll({ 0xAF, 0x32, 0x00, 0x05, 0x33, 0x00, 0x00, 0x00 }, changeAttribute);

	ASSERT_TRUE(graphicAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xA8, 0x32, 0x00, 0x00, 0x33, 0x00, 0x00, 0x00 }), payload_of(graphic));
	EXPECT_EQ(51, valueAfterGraphic);
	ASSERT_TRUE(wrongTypeAnswered);
	EXPECT_EQ(0x02, wrongType.data[3]);
	ASSERT_TRUE(missingObjectAnswered);
	EXPECT_EQ(0x02, missingObject.data[3]);
	EXPECT_EQ(51, valueAfterRefusals);
	ASSERT_TRUE(nullObjectAnswered);
	EXPECT_EQ(0x00, nullObject.data[3]);
	EXPECT_EQ(NULL_OBJECT_ID, valueAfterNull);
	ASSERT_TRUE(changeAttributeAnswered);
	EXPECT_EQ(0x00, changeAttribute.data[4]);
	EXPECT_EQ(51, scaledGraphic->get_graphic_id());
}

/// @brief Data Mask 1000 shows Scaled Graphic 50 with Object Pointer 52 to NULL. 53 is an Output Rectangle, and Object Pointer 55 leads to the missing object 9999.
static std::vector<std::uint8_t> create_scaled_graphic_pointer_pool()
{
	std::vector<std::uint8_t> pool = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00 };
	pool.insert(pool.end(), { 0xE8, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x00, 0x32, 0x00, 0x00, 0x00, 0x00, 0x00 });
	pool.insert(pool.end(), { 0x32, 0x00, 0x30, 0x0A, 0x00, 0x0A, 0x00, 0x03, 0x00, 0x34, 0x00, 0x00 });
	pool.insert(pool.end(), { 0x34, 0x00, 0x1B, 0xFF, 0xFF, 0x37, 0x00, 0x1B, 0x0F, 0x27 });
	pool.insert(pool.end(), { 0x35, 0x00, 0x0E, 0xFF, 0xFF, 0x05, 0x00, 0x05, 0x00, 0x00, 0xFF, 0xFF, 0x00 });
	return pool;
}

TEST_F(VirtualTerminalServerBusTest, ThePointerOfAShownScaledGraphicIsCheckedWhenItChanges)
{
	CANMessageFrame response = {};
	CANMessageFrame changeActiveMaskMessage = {};

	ASSERT_TRUE(upload_pool(create_scaled_graphic_pointer_pool()));
	ASSERT_TRUE(send_and_poll({ 0xA8, 0x34, 0x00, 0xFF, 0x35, 0x00, 0x00, 0x00 }, response));
	EXPECT_EQ(0x00, response.data[3]);
	EXPECT_TRUE(poll_for_response(*server, testPlugin, 0x06, changeActiveMaskMessage));
}

TEST_F(VirtualTerminalServerBusTest, AShownScaledGraphicWithAPointerToAMissingObjectIsReported)
{
	CANMessageFrame response = {};
	CANMessageFrame changeActiveMaskMessage = {};

	ASSERT_TRUE(upload_pool(create_scaled_graphic_pointer_pool()));
	ASSERT_TRUE(send_and_poll({ 0xA8, 0x32, 0x00, 0xFF, 0x37, 0x00, 0x00, 0x00 }, response));
	EXPECT_EQ(0x00, response.data[3]);
	EXPECT_TRUE(poll_for_response(*server, testPlugin, 0x06, changeActiveMaskMessage));
}

TEST_F(VirtualTerminalServerBusTest, AShownScaledGraphicIsCheckedWhenItsValueChanges)
{
	CANMessageFrame response = {};
	CANMessageFrame changeActiveMaskMessage = {};
	std::uint32_t changeActiveMaskMessages = 0;
	std::uint32_t nacks = 0;

	// Data Mask 1000 shows Scaled Graphic 50, which shows nothing. Object Pointer 52 points to nothing,
	// Object Pointer 53 to Output Rectangle 54, and Object Pointer 55 to Object Pointer 52.
	std::vector<std::uint8_t> pool = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00 };
	pool.insert(pool.end(), { 0xE8, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x00, 0x32, 0x00, 0x00, 0x00, 0x00, 0x00 });
	pool.insert(pool.end(), { 0x32, 0x00, 0x30, 0x0A, 0x00, 0x0A, 0x00, 0x03, 0x00, 0xFF, 0xFF, 0x00 });
	pool.insert(pool.end(), { 0x34, 0x00, 0x1B, 0xFF, 0xFF, 0x35, 0x00, 0x1B, 0x36, 0x00, 0x37, 0x00, 0x1B, 0x34, 0x00 });
	pool.insert(pool.end(), { 0x36, 0x00, 0x0E, 0xFF, 0xFF, 0x05, 0x00, 0x05, 0x00, 0x00, 0xFF, 0xFF, 0x00 });
	ASSERT_TRUE(upload_pool(pool));

	ASSERT_TRUE(send_and_poll({ 0xA8, 0x32, 0x00, 0xFF, 0x34, 0x00, 0x00, 0x00 }, response));
	EXPECT_EQ(0x00, response.data[3]);
	ASSERT_TRUE(send_and_poll({ 0xA8, 0x32, 0x00, 0xFF, 0x37, 0x00, 0x00, 0x00 }, response));
	EXPECT_EQ(0x00, response.data[3]);
	count_responses_and_nacks(0x06, changeActiveMaskMessages, nacks);
	EXPECT_EQ(0U, changeActiveMaskMessages);

	ASSERT_TRUE(send_and_poll({ 0xA8, 0x32, 0x00, 0xFF, 0x35, 0x00, 0x00, 0x00 }, response));
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x06, changeActiveMaskMessage));
	EXPECT_EQ(0xE8, changeActiveMaskMessage.data[1]);
	EXPECT_EQ(0x03, changeActiveMaskMessage.data[2]);
	EXPECT_NE(0x00, changeActiveMaskMessage.data[3]);
}

TEST_F(VirtualTerminalServerBusTest, HideShowObjectWithAnInvalidCommandValueIsRefusedAndKeepsTheContainerState)
{
	CANMessageFrame response = {};

	const bool connected = upload_pool(INPUT_AND_CONTAINER_OBJECT_POOL);
	const bool answered = send_and_poll({ 0xA0, 0x02, 0x00, 0x02, 0xFF, 0xFF, 0xFF, 0xFF }, response);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(answered);
	EXPECT_EQ(0x04, response.data[4]); // Command error
	EXPECT_TRUE(std::static_pointer_cast<Container>(server->managedWorkingSetList.front()->get_object_by_id(2))->get_hidden());
}

TEST_F(VirtualTerminalServerBusTest, ChangeChildLocationOffsetOf255MovesTheChildBy128Pixels)
{
	CANMessageFrame response = {};

	ASSERT_TRUE(upload_pool(INPUT_AND_CONTAINER_OBJECT_POOL));
	ASSERT_TRUE(send_and_poll({ 0xA5, 0xE8, 0x03, 0x02, 0x00, 0xFF, 0x7F, 0xFF }, response));
	const auto dataMask = server->managedWorkingSetList.front()->get_object_by_id(1000);

	ASSERT_NE(nullptr, dataMask);
	EXPECT_EQ(0x00, response.data[5]);
	ASSERT_EQ(2U, dataMask->get_number_children());
	EXPECT_EQ(2, dataMask->get_child_id(1));
	EXPECT_EQ(128, dataMask->get_child_x(1));
	EXPECT_EQ(0, dataMask->get_child_y(1));
}

TEST_F(VirtualTerminalServerBusTest, ChangeStringValueChangesTheValidationStringOfInputAttributes)
{
	// Input Attributes 0x001A lists the valid characters "VarStringbcdef", Input Attributes 0x6590 the invalid characters "AB"
	const std::vector<std::uint8_t> pool = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF, 0x1A, 0x00, 0x1A, 0x00, 0x0E, 0x56, 0x61, 0x72, 0x53, 0x74, 0x72, 0x69, 0x6E, 0x67, 0x62, 0x63, 0x64, 0x65, 0x66, 0x00, 0x90, 0x65, 0x1A, 0x01, 0x02, 0x41, 0x42, 0x00 };
	CANMessageFrame shorterString = {};
	CANMessageFrame longerString = {};

	const bool connected = upload_pool(pool);
	const bool shorterStringAnswered = send_and_poll({ 0xB3, 0x1A, 0x00, 0x03, 0x00, 0x61, 0x62, 0x63 }, shorterString);
	const bool longerStringAnswered = send_and_poll({ 0xB3, 0x90, 0x65, 0x03, 0x00, 0x61, 0x62, 0x63 }, longerString);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(shorterStringAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB3, 0xFF, 0xFF, 0x1A, 0x00, 0x00, 0xFF, 0xFF }), payload_of(shorterString));
	auto inputAttributes = std::static_pointer_cast<InputAttributes>(server->managedWorkingSetList.front()->get_object_by_id(0x001A));
	ASSERT_NE(nullptr, inputAttributes);
	// A shorter string is padded with spaces to the length of the attribute (ISO 11783-6 F.24)
	EXPECT_EQ("abc           ", inputAttributes->get_validation_string());
	EXPECT_EQ(InputAttributes::ValidationType::ValidCharactersAreListed, inputAttributes->get_validation_type());

	ASSERT_TRUE(longerStringAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB3, 0xFF, 0xFF, 0x90, 0x65, 0x04, 0xFF, 0xFF }), payload_of(longerString));
	EXPECT_EQ("AB", std::static_pointer_cast<InputAttributes>(server->managedWorkingSetList.front()->get_object_by_id(0x6590))->get_validation_string());
}

TEST_F(VirtualTerminalServerBusTest, SupportedWideCharsErrorResponseCarriesNoRanges)
{
	CANMessageFrame response = {};

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	server->wideCharsErrorCode = VirtualTerminalBase::SupportedWideCharsErrorCode::AnyOtherError;
	server->wideCharRangeCount = 2;
	server->wideCharRanges = { 0x20, 0x00, 0x7E, 0x00, 0xA0, 0x00, 0xFF, 0x00 };
	const bool answered = send_and_poll({ 0xC1, 0x00, 0x20, 0x00, 0xFF, 0x00, 0xFF, 0xFF }, response);

	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xC1, 0x00, 0x20, 0x00, 0xFF, 0x00, 0x10, 0x00 }), payload_of(response));
}

TEST_F(VirtualTerminalServerBusTest, GetSupportedObjectsResponseIsASortedListOfVariableLength)
{
	CANMessageFrame emptyResponse = {};
	CANMessageFrame shortResponse = {};
	CANMessageFrame sixTypesResponse = {};
	std::vector<std::uint8_t> sevenTypesResponse;
	std::vector<std::uint8_t> longResponse;

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	server->supportedObjects = {};
	const bool emptyAnswered = send_and_poll({ 0xC5, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, emptyResponse);

	server->supportedObjects = { 3, 1 };
	const bool shortAnswered = send_and_poll({ 0xC5, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, shortResponse);

	server->supportedObjects = { 6, 5, 4, 3, 2, 1 };
	const bool sixTypesAnswered = send_and_poll({ 0xC5, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, sixTypesResponse);

	server->supportedObjects = { 7, 6, 5, 4, 3, 2, 1 };
	receive_from_client(internalECU, client, { 0xC5, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const bool sevenTypesAnswered = read_tp_from_server(testPlugin, internalECU, client, sevenTypesResponse);

	server->supportedObjects = { 39, 37, 7, 6, 5, 4, 3, 2, 1, 0 };
	receive_from_client(internalECU, client, { 0xC5, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const bool longAnswered = read_tp_from_server(testPlugin, internalECU, client, longResponse);

	ASSERT_TRUE(emptyAnswered);
	EXPECT_EQ(8, emptyResponse.dataLength);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xC5, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(emptyResponse));
	ASSERT_TRUE(shortAnswered);
	EXPECT_EQ(8, shortResponse.dataLength);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xC5, 2, 1, 3, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(shortResponse));
	ASSERT_TRUE(sixTypesAnswered);
	EXPECT_EQ(8, sixTypesResponse.dataLength);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xC5, 6, 1, 2, 3, 4, 5, 6 }), payload_of(sixTypesResponse));
	ASSERT_TRUE(sevenTypesAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xC5, 7, 1, 2, 3, 4, 5, 6, 7 }), sevenTypesResponse);
	ASSERT_TRUE(longAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xC5, 10, 0, 1, 2, 3, 4, 5, 6, 7, 37, 39 }), longResponse);
}

TEST_F(VirtualTerminalServerBusTest, LoadVersionResponseIsSentWhenARestoredObjectPoolParses)
{
	load_vt3_pool_into_server();

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });
	testPlugin.clear_queue();

	CANMessageFrame responseFrame = {};
	const bool foundLoadVersionResponse = poll_for_response(*server, testPlugin, 0xD1, responseFrame);
	const std::uint8_t loadVersionErrorCodes = responseFrame.data[5];

	// Objects transferred on top of the restored pool get the normal End of Object Pool response
	receive_from_client(internalECU, client, { 0x11, 0x00, 0xF0, 0x15, 0x00, 0x00, 0x00, 0x00 });
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	const bool foundEndOfObjectPoolResponse = poll_for_response(*server, testPlugin, 0x12, responseFrame);

	ASSERT_TRUE(foundLoadVersionResponse);
	EXPECT_EQ(0x00, loadVersionErrorCodes);
	ASSERT_TRUE(foundEndOfObjectPoolResponse);
	EXPECT_EQ(0x00, responseFrame.data[1]); // No error in object pool
}

TEST_F(VirtualTerminalServerBusTest, LoadVersionResponseReportsPoolDataCorruptionWhenARestoredObjectPoolFailsToParse)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	server->versionToLoad = { 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA };

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });
	testPlugin.clear_queue();

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0xD1, responseFrame);

	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(0x01, responseFrame.data[5]); // File system error or pool data corruption
}

TEST_F(VirtualTerminalServerBusTest, LoadVersionResponseReportsAnyOtherErrorWhenARestoredObjectPoolFailsToParseOnVersion3)
{
	server->versionToLoad = { 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA };

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });
	testPlugin.clear_queue();

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0xD1, responseFrame);

	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(0x08, responseFrame.data[5]); // Any other error
}

TEST_F(VirtualTerminalServerBusTest, LoadVersionResponseReportsAnUnknownLabelWhenNoPoolIsStored)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0xD1, responseFrame);

	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(0x02, responseFrame.data[5]); // Version label is not correct or unknown
}

TEST_F(VirtualTerminalServerBusTest, LoadVersionResponseIsSentWhenObjectsArriveBeforeItIsAnswered)
{
	load_vt3_pool_into_server();

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });
	server->wait_for_object_pool_to_parse();
	receive_from_client(internalECU, client, { 0x11, 0x00, 0xF0, 0x15, 0x00, 0x00, 0x00, 0x00 });
	testPlugin.clear_queue();

	CANMessageFrame responseFrame = {};
	const bool foundLoadVersionResponse = poll_for_response(*server, testPlugin, 0xD1, responseFrame);
	const std::uint8_t loadVersionErrorCodes = responseFrame.data[5];

	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	const bool foundEndOfObjectPoolResponse = poll_for_response(*server, testPlugin, 0x12, responseFrame);

	ASSERT_TRUE(foundLoadVersionResponse);
	EXPECT_EQ(0x00, loadVersionErrorCodes);
	ASSERT_TRUE(foundEndOfObjectPoolResponse);
	EXPECT_EQ(0x00, responseFrame.data[1]); // No error in object pool
}

TEST_F(VirtualTerminalServerBusTest, LoadVersionWithAnUnknownLabelDoesNotAnswerForAnExistingObjectPool)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0x11, 0x00, 0xF0, 0x15, 0x00, 0x00, 0x00, 0x00 });
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	CANMessageFrame responseFrame = {};
	const bool foundEndOfObjectPoolResponse = poll_for_response(*server, testPlugin, 0x12, responseFrame);

	testPlugin.clear_queue();
	receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });

	const bool foundLoadVersionResponse = poll_for_response(*server, testPlugin, 0xD1, responseFrame);
	const std::uint8_t loadVersionErrorCodes = responseFrame.data[5];
	const bool foundSecondEndOfObjectPoolResponse = poll_for_response(*server, testPlugin, 0x12, responseFrame);

	ASSERT_TRUE(foundEndOfObjectPoolResponse);
	ASSERT_TRUE(foundLoadVersionResponse);
	EXPECT_EQ(0x02, loadVersionErrorCodes); // Version label is not correct or unknown
	EXPECT_FALSE(foundSecondEndOfObjectPoolResponse);
}

TEST_F(VirtualTerminalServerBusTest, LoadVersionOverwritesTheExistingObjectPool)
{
	load_vt3_pool_into_server();

	const bool poolUploaded = upload_pool({ 0x11, 0x01, 0xF0, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0xF0, 0x00, 0x00, 0x01, 0x01, 0xF0, 0x00, 0x00, 0x03, 'e', 'n', 'd', 'e', 'f', 'r' });

	CANMessageFrame responseFrame = {};

	testPlugin.clear_queue();
	receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });

	const bool foundLoadVersionResponse = poll_for_response(*server, testPlugin, 0xD1, responseFrame);
	const std::uint8_t loadVersionErrorCodes = responseFrame.data[5];

	CANMessageFrame statusFrame = {};
	const bool foundStatus = read_status_message(*server, testPlugin, statusFrame);

	auto workingSet = server->managedWorkingSetList.front();
	ASSERT_TRUE(poolUploaded);
	ASSERT_TRUE(foundLoadVersionResponse);
	EXPECT_EQ(0x00, loadVersionErrorCodes);
	ASSERT_EQ(1U, workingSet->get_number_iop_files());
	EXPECT_EQ(server->versionToLoad, workingSet->get_iop_raw_data(0));
	EXPECT_EQ(0U, workingSet->get_object_tree().count(0xF000));

	const std::uint16_t loadedActiveMask = std::static_pointer_cast<WorkingSet>(workingSet->get_working_set_object())->get_active_mask();
	ASSERT_NE(0xF001, loadedActiveMask);
	ASSERT_TRUE(foundStatus);
	EXPECT_EQ(0x81, statusFrame.data[1]);
	EXPECT_EQ(loadedActiveMask, static_cast<std::uint16_t>(statusFrame.data[2] | (statusFrame.data[3] << 8)));
	EXPECT_EQ(0xFF, statusFrame.data[7]);
}

TEST_F(VirtualTerminalServerBusTest, StatusMessageReportsParsingUntilTheLoadVersionResponseIsSent)
{
	load_vt3_pool_into_server();

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });
	server->wait_for_object_pool_to_parse();

	std::uint8_t busyCodesBeforeResponse = 0;
	const bool foundStatusBeforeResponse = read_status_busy_codes(*server, testPlugin, busyCodesBeforeResponse);

	CANMessageFrame responseFrame = {};
	const bool foundLoadVersionResponse = poll_for_response(*server, testPlugin, 0xD1, responseFrame);

	std::uint8_t busyCodesAfterResponse = 0xFF;
	const bool foundStatusAfterResponse = read_status_busy_codes(*server, testPlugin, busyCodesAfterResponse);

	ASSERT_TRUE(foundStatusBeforeResponse);
	EXPECT_EQ(0x10, busyCodesBeforeResponse); // VT is busy parsing an object pool
	ASSERT_TRUE(foundLoadVersionResponse);
	ASSERT_TRUE(foundStatusAfterResponse);
	EXPECT_EQ(0x00, busyCodesAfterResponse);
}

TEST_F(VirtualTerminalServerBusTest, StatusMessageReportsParsingUntilTheEndOfObjectPoolResponseIsSent)
{
	server->busyCodesBitfield = 0x40; // VT is in auxiliary learn mode

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0x11, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA });
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->wait_for_object_pool_to_parse();

	std::uint8_t busyCodesBeforeResponse = 0;
	const bool foundStatusBeforeResponse = read_status_busy_codes(*server, testPlugin, busyCodesBeforeResponse);

	CANMessageFrame responseFrame = {};
	const bool foundEndOfObjectPoolResponse = poll_for_response(*server, testPlugin, 0x12, responseFrame);

	std::uint8_t busyCodesAfterResponse = 0xFF;
	const bool foundStatusAfterResponse = read_status_busy_codes(*server, testPlugin, busyCodesAfterResponse);

	ASSERT_TRUE(foundStatusBeforeResponse);
	EXPECT_EQ(0x50, busyCodesBeforeResponse); // Parsing on top of auxiliary learn mode
	ASSERT_TRUE(foundEndOfObjectPoolResponse);
	ASSERT_TRUE(foundStatusAfterResponse);
	EXPECT_EQ(0x40, busyCodesAfterResponse);
}

TEST_F(VirtualTerminalServerBusTest, StatusMessageDoesNotReportParsingOnVersion2OrOlder)
{
	server->version = VirtualTerminalBase::VTVersion::Version2OrOlder;

	receive_working_set_master_from_client(client);
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0x11, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA });
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->wait_for_object_pool_to_parse();

	std::uint8_t busyCodes = 0xFF;
	const bool foundStatus = read_status_busy_codes(*server, testPlugin, busyCodes);
	server->run_update(); // Joins the parsing thread, which must not outlive the working set

	ASSERT_TRUE(foundStatus);
	EXPECT_EQ(0x00, busyCodes);
}

TEST_F(VirtualTerminalServerBusTest, ObjectPoolCommandsAreIgnoredUntilThePreviousObjectPoolIsAnswered)
{
	load_vt3_pool_into_server();

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });
	server->wait_for_object_pool_to_parse();
	receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });
	receive_from_client(internalECU, client, { 0x11, 0x00, 0xF0, 0x15, 0x00, 0x00, 0x00, 0x00 });
	const auto numberOfPoolSegments = server->managedWorkingSetList.front()->get_number_iop_files();
	testPlugin.clear_queue();

	CANMessageFrame responseFrame = {};
	const bool foundLoadVersionResponse = poll_for_response(*server, testPlugin, 0xD1, responseFrame);

	EXPECT_EQ(1U, numberOfPoolSegments);
	ASSERT_TRUE(foundLoadVersionResponse);
	EXPECT_EQ(0x00, responseFrame.data[5]);
}

TEST_F(VirtualTerminalServerBusTest, StoreVersionResponseReportsAnyOtherErrorWhenTheObjectPoolCannotBeStored)
{
	server->saveSucceeds = false;

	ASSERT_TRUE(upload_pool(SELECTABLE_OBJECT_POOL));
	receive_from_client(internalECU, client, { 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });

	CANMessageFrame responseFrame = {};
	const bool foundStoreVersionResponse = poll_for_response(*server, testPlugin, 0xD0, responseFrame);

	ASSERT_TRUE(foundStoreVersionResponse);
	EXPECT_EQ(0x08, responseFrame.data[5]);
}

TEST_F(VirtualTerminalServerBusTest, StoreVersionReplacesTheVersionStoredUnderTheSameLabel)
{
	ASSERT_TRUE(upload_pool(SELECTABLE_OBJECT_POOL));
	receive_from_client(internalECU, client, { 0x11, 0x06, 0x00, 0x15, 0x00, 0x00, 0x00, 0x00 });
	CANMessageFrame endResponse = {};
	ASSERT_TRUE(send_and_poll({ 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, endResponse));
	ASSERT_EQ(0x00, endResponse.data[1]);

	CANMessageFrame firstResponse = {};
	CANMessageFrame secondResponse = {};
	const bool foundFirstResponse = send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, firstResponse);
	const bool foundSecondResponse = send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, secondResponse);

	ASSERT_TRUE(foundFirstResponse);
	EXPECT_EQ(0x00, firstResponse.data[5]);
	ASSERT_TRUE(foundSecondResponse);
	EXPECT_EQ(0x00, secondResponse.data[5]);
	ASSERT_EQ(2U, server->deletedVersionLabels.size());
	EXPECT_EQ((std::vector<std::uint8_t>{ 'V', 'E', 'R', 'S', 'I', 'O', 'N' }), server->deletedVersionLabels.back());
	ASSERT_EQ(2U, server->storedVersion.size());
	EXPECT_EQ(selectablePoolObjects, server->storedVersion.at(0));
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x06, 0x00, 0x15, 0x00, 0x00, 0x00, 0x00 }), server->storedVersion.at(1));
}

TEST_F(VirtualTerminalServerBusTest, LoadVersionRestoresTheValuesTheObjectsHadWhenTheVersionWasStored)
{
	// Data mask 0xF001, working set 0xF000 and number variable 6 with value 0
	const bool poolUploaded = upload_pool({ 0x11, 0x01, 0xF0, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0xF0, 0x00, 0x01, 0x01, 0x01, 0xF0, 0x00, 0x00, 0x03, 'e', 'n', 'd', 'e', 'f', 'r', 0x06, 0x00, 0x15, 0x00, 0x00, 0x00, 0x00 });
	ASSERT_TRUE(poolUploaded);

	CANMessageFrame response = {};
	ASSERT_TRUE(send_and_poll({ 0xA8, 0x06, 0x00, 0xFF, 0x01, 0x00, 0x00, 0x00 }, response));
	EXPECT_EQ(0x00, response.data[7]);
	ASSERT_TRUE(send_and_poll({ 0xD0, 'T', 'e', 's', 't', '1', '2', '3' }, response));
	EXPECT_EQ(0x00, response.data[5]);
	ASSERT_TRUE(send_and_poll({ 0xA8, 0x06, 0x00, 0xFF, 0x00, 0x00, 0x00, 0x00 }, response));

	// The objects are stored as they are (ISO 11783-6:2018 E.4), and save_version() was called once per transfer
	server->versionToLoad.clear();
	for (const auto &transfer : server->storedVersion)
	{
		server->versionToLoad.insert(server->versionToLoad.end(), transfer.begin(), transfer.end());
	}
	ASSERT_TRUE(send_and_poll({ 0xD1, 'T', 'e', 's', 't', '1', '2', '3' }, response));
	EXPECT_EQ(0x00, response.data[5]);

	auto workingSet = server->managedWorkingSetList.front();
	auto variable = std::static_pointer_cast<NumberVariable>(workingSet->get_object_by_id(6));
	ASSERT_NE(nullptr, variable);
	EXPECT_EQ(1U, variable->get_value());
}

TEST_F(VirtualTerminalServerBusTest, StoreVersionSucceedsWhenNothingIsStoredUnderTheLabelYet)
{
	server->deleteSucceeds = false;

	ASSERT_TRUE(upload_pool(SELECTABLE_OBJECT_POOL));
	receive_from_client(internalECU, client, { 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });

	CANMessageFrame responseFrame = {};
	const bool foundStoreVersionResponse = poll_for_response(*server, testPlugin, 0xD0, responseFrame);

	ASSERT_TRUE(foundStoreVersionResponse);
	EXPECT_EQ(0x00, responseFrame.data[5]);
	EXPECT_EQ(1U, server->deletedVersionLabels.size());
	EXPECT_EQ(1U, server->storedVersion.size());
}

TEST_F(VirtualTerminalServerBusTest, StoreVersionWithoutAnObjectPoolIsAnsweredWithAnError)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	CANMessageFrame storeResponse = {};
	const bool foundStoreResponse = send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, storeResponse);
	CANMessageFrame extendedStoreResponse = {};
	receive_tp_from_client(internalECU, client, extended_version_command(0xD4, "VERSION"));
	const bool foundExtendedStoreResponse = poll_for_response(*server, testPlugin, 0xD4, extendedStoreResponse);

	ASSERT_TRUE(foundStoreResponse);
	EXPECT_EQ(0x08, storeResponse.data[5]); // Any other error
	ASSERT_TRUE(foundExtendedStoreResponse);
	EXPECT_EQ(0x08, extendedStoreResponse.data[5]);
	EXPECT_TRUE(server->storedVersion.empty());
	EXPECT_TRUE(server->deletedVersionLabels.empty());
}

TEST_F(VirtualTerminalServerBusTest, StoreVersionDuringARuntimeUpdateStoresThePoolInUse)
{
	ASSERT_TRUE(upload_pool(SELECTABLE_OBJECT_POOL));
	const std::vector<std::vector<std::uint8_t>> poolInUse = { selectablePoolObjects };

	receive_from_client(internalECU, client, { 0x11, 0x06, 0x00, 0x15, 0x00, 0x00, 0x00, 0x00 });
	CANMessageFrame responseBeforeEnd = {};
	const bool foundResponseBeforeEnd = send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, responseBeforeEnd);
	const auto storedBeforeEnd = server->storedVersion;

	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->wait_for_object_pool_to_parse();
	// The store is processed before update() joins the parsing thread
	CANMessageFrame responseWhileParsing = {};
	const bool foundResponseWhileParsing = send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, responseWhileParsing);
	const auto storedWhileParsing = server->storedVersion;

	CANMessageFrame responseAfterUpdate = {};
	const bool foundResponseAfterUpdate = send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, responseAfterUpdate);

	ASSERT_TRUE(foundResponseBeforeEnd);
	EXPECT_EQ(0x00, responseBeforeEnd.data[5]);
	EXPECT_EQ(poolInUse, storedBeforeEnd);
	ASSERT_TRUE(foundResponseWhileParsing);
	EXPECT_EQ(0x00, responseWhileParsing.data[5]);
	EXPECT_EQ(poolInUse, storedWhileParsing);
	ASSERT_TRUE(foundResponseAfterUpdate);
	EXPECT_EQ(0x00, responseAfterUpdate.data[5]);
	ASSERT_EQ(2U, server->storedVersion.size());
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x06, 0x00, 0x15, 0x00, 0x00, 0x00, 0x00 }), server->storedVersion.at(1));
}

TEST_F(VirtualTerminalServerBusTest, StoreVersionAfterADroppedRuntimeUpdateTransferStoresThePoolInUse)
{
	ASSERT_TRUE(upload_pool(SELECTABLE_OBJECT_POOL));
	server->set_max_rx_queue_size(1);
	receive_from_client_without_processing(internalECU, client, { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF });
	receive_from_client_without_processing(internalECU, client, { 0x11, 0x06, 0x00, 0x15, 0x00, 0x00, 0x00, 0x00 });
	server->process_rx_messages();
	server->set_max_rx_queue_size(DerivedTestVTServer::DEFAULT_MAX_RX_QUEUE_SIZE_BYTES);
	ASSERT_TRUE(server->managedWorkingSetList.front()->get_object_pool_transfer_dropped());

	CANMessageFrame response = {};
	const bool foundResponse = send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, response);

	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(0x00, response.data[5]);
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ selectablePoolObjects }), server->storedVersion);
}

TEST_F(VirtualTerminalServerBusTest, StoreVersionAfterAFailedLoadVersionStoresNothing)
{
	server->versionToLoad = { 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA };

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	CANMessageFrame loadResponse = {};
	const bool foundLoadResponse = send_and_poll({ 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, loadResponse);
	CANMessageFrame storeResponse = {};
	const bool foundStoreResponse = send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, storeResponse);

	ASSERT_TRUE(foundLoadResponse);
	EXPECT_EQ(0x08, loadResponse.data[5]); // Any other error
	ASSERT_TRUE(foundStoreResponse);
	EXPECT_EQ(0x08, storeResponse.data[5]);
	EXPECT_TRUE(server->storedVersion.empty());
	EXPECT_TRUE(server->deletedVersionLabels.empty());
}

TEST_F(VirtualTerminalServerBusTest, NavigationSoftKeysAreReportedFromVersion4)
{
	CANMessageFrame response = {};

	server->version = VirtualTerminalBase::VTVersion::Version3;
	ASSERT_TRUE(send_and_poll({ 0xC2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response));
	EXPECT_EQ(0xFF, response.data[1]);

	server->version = VirtualTerminalBase::VTVersion::Version4;
	ASSERT_TRUE(send_and_poll({ 0xC2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response));
	EXPECT_EQ(0x00, response.data[1]);
}

TEST_F(VirtualTerminalServerBusTest, AllFontStylesAreReportedByDefaultFromVersion6)
{
	CANMessageFrame response = {};

	server->version = VirtualTerminalBase::VTVersion::Version5;
	ASSERT_TRUE(send_and_poll({ 0xC3, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response));
	EXPECT_EQ(0x8F, response.data[7]);

	server->version = VirtualTerminalBase::VTVersion::Version6;
	ASSERT_TRUE(send_and_poll({ 0xC3, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response));
	EXPECT_EQ(0xFF, response.data[7]);
}

TEST_F(VirtualTerminalServerBusTest, ExtendedGetVersionsResponseWithNoVersionsIsPaddedToOneFrame)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	receive_from_client(internalECU, client, { 0xD3, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0xD3, responseFrame);

	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(8U, responseFrame.dataLength);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xD3, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(responseFrame));
}

TEST_F(VirtualTerminalServerBusTest, ExtendedGetVersionsResponseCarriesThe32ByteLabels)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;
	std::array<std::uint8_t, 32> label;
	label.fill(' ');
	std::copy_n("EXTENDED VERSION", 16, label.begin());
	server->extendedVersions = { label };

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	receive_from_client(internalECU, client, { 0xD3, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	std::vector<std::uint8_t> response;
	const bool foundResponse = read_tp_from_server(testPlugin, internalECU, client, response);

	ASSERT_TRUE(foundResponse);
	ASSERT_EQ(34U, response.size());
	EXPECT_EQ(0xD3, response[0]);
	EXPECT_EQ(1, response[1]);
	EXPECT_TRUE(std::equal(label.begin(), label.end(), response.begin() + 2));
}

TEST_F(VirtualTerminalServerBusTest, ExtendedLoadVersionResponseIsSentWhenARestoredObjectPoolParses)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;
	load_vt3_pool_into_server();

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const auto command = extended_version_command(0xD5, "EXTENDED VERSION");
	receive_tp_from_client(internalECU, client, command);
	testPlugin.clear_queue();

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0xD5, responseFrame);

	EXPECT_EQ(std::vector<std::uint8_t>(command.begin() + 1, command.end()), server->lastVersionLabel);
	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(0x00, responseFrame.data[5]);
}

TEST_F(VirtualTerminalServerBusTest, ExtendedLoadVersionResponseReportsAnUnknownLabelWhenNoPoolIsStored)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	receive_tp_from_client(internalECU, client, extended_version_command(0xD5, "UNKNOWN"));

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0xD5, responseFrame);

	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(0x02, responseFrame.data[5]); // Version label not correct or unknown
}

TEST_F(VirtualTerminalServerBusTest, ExtendedLoadVersionResponseReportsPoolDataCorruptionWhenARestoredObjectPoolFailsToParse)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;
	server->versionToLoad = { 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA };

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_tp_from_client(internalECU, client, extended_version_command(0xD5, "EXTENDED VERSION"));
	testPlugin.clear_queue();

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0xD5, responseFrame);

	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(0x01, responseFrame.data[5]); // File system error or pool data corruption
}

TEST_F(VirtualTerminalServerBusTest, ExtendedLoadVersionIsIgnoredUntilThePreviousObjectPoolIsAnswered)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;
	load_vt3_pool_into_server();

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_tp_from_client(internalECU, client, extended_version_command(0xD5, "EXTENDED VERSION"));
	server->wait_for_object_pool_to_parse();
	receive_tp_from_client(internalECU, client, extended_version_command(0xD5, "EXTENDED VERSION"));
	const auto numberOfPoolSegments = server->managedWorkingSetList.front()->get_number_iop_files();
	testPlugin.clear_queue();

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0xD5, responseFrame);

	EXPECT_EQ(1U, numberOfPoolSegments);
	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(0x00, responseFrame.data[5]);
}

TEST_F(VirtualTerminalServerBusTest, ExtendedVersionCommandTooShortForItsLabelIsIgnored)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	receive_from_client(internalECU, client, { 0xD5, 'S', 'H', 'O', 'R', 'T', ' ', ' ' });

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0xD5, responseFrame);

	EXPECT_FALSE(foundResponse);
	EXPECT_TRUE(server->lastVersionLabel.empty());
}

TEST_F(VirtualTerminalServerBusTest, ExtendedVersionCommandsAreIgnoredBeforeVersion5)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;

	ASSERT_TRUE(upload_pool(SELECTABLE_OBJECT_POOL));
	for (const std::uint8_t function : { 0xD3, 0xD4, 0xD5, 0xD6 })
	{
		if (0xD3 == function)
		{
			receive_from_client(internalECU, client, { 0xD3, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		}
		else
		{
			receive_tp_from_client(internalECU, client, extended_version_command(function, "EXTENDED VERSION"));
		}

		std::uint32_t responses = 0;
		std::uint32_t nacks = 0;
		count_responses_and_nacks(function, responses, nacks);
		EXPECT_EQ(0U, responses) << "function " << static_cast<int>(function);
		EXPECT_EQ(0U, nacks) << "function " << static_cast<int>(function);
	}

	EXPECT_TRUE(server->lastVersionLabel.empty());
}

TEST_F(VirtualTerminalServerBusTest, ExtendedStoreVersionStoresThePoolUnderThe32ByteLabel)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;
	ASSERT_TRUE(upload_pool(SELECTABLE_OBJECT_POOL));
	receive_tp_from_client(internalECU, client, extended_version_command(0xD4, "EXTENDED VERSION"));

	CANMessageFrame responseFrame = {};
	const bool foundResponse = poll_for_response(*server, testPlugin, 0xD4, responseFrame);

	EXPECT_EQ(32U, server->lastVersionLabel.size());
	ASSERT_EQ(1U, server->deletedVersionLabels.size());
	EXPECT_EQ(server->lastVersionLabel, server->deletedVersionLabels.front());
	EXPECT_EQ(1U, server->storedVersion.size());
	ASSERT_TRUE(foundResponse);
	EXPECT_EQ(0x00, responseFrame.data[5]);
}

TEST_F(VirtualTerminalServerBusTest, ExtendedDeleteVersionResponseReportsAnUnknownLabel)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	receive_tp_from_client(internalECU, client, extended_version_command(0xD6, "EXTENDED VERSION"));

	CANMessageFrame deletedFrame = {};
	const bool foundDeletedResponse = poll_for_response(*server, testPlugin, 0xD6, deletedFrame);

	server->deleteSucceeds = false;
	testPlugin.clear_queue();
	receive_tp_from_client(internalECU, client, extended_version_command(0xD6, "UNKNOWN"));

	CANMessageFrame unknownFrame = {};
	const bool foundUnknownResponse = poll_for_response(*server, testPlugin, 0xD6, unknownFrame);

	EXPECT_EQ(32U, server->lastVersionLabel.size());
	ASSERT_TRUE(foundDeletedResponse);
	EXPECT_EQ(0x00, deletedFrame.data[5]);
	ASSERT_TRUE(foundUnknownResponse);
	EXPECT_EQ(0x02, unknownFrame.data[5]); // Version label not correct or unknown
}

TEST_F(VirtualTerminalServerBusTest, DeleteVersionWildcardDeletesAllVersionsOnlyOnVersion6)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->version = VirtualTerminalBase::VTVersion::Version5;
	testPlugin.clear_queue();
	receive_tp_from_client(internalECU, client, extended_version_command(0xD6, "*"));

	CANMessageFrame version5Frame = {};
	const bool foundVersion5Response = poll_for_response(*server, testPlugin, 0xD6, version5Frame);
	const auto version5DeletedAllLength = server->deletedAllVersionsLabelLength;
	const auto version5Label = server->lastVersionLabel;

	server->version = VirtualTerminalBase::VTVersion::Version6;
	server->lastVersionLabel.clear();
	testPlugin.clear_queue();
	receive_tp_from_client(internalECU, client, extended_version_command(0xD6, "*"));

	CANMessageFrame version6Frame = {};
	const bool foundVersion6Response = poll_for_response(*server, testPlugin, 0xD6, version6Frame);
	const auto version6DeletedAllLength = server->deletedAllVersionsLabelLength;
	const bool version6CalledDeleteVersion = !server->lastVersionLabel.empty();

	server->deletedAllVersionsLabelLength = 0;
	testPlugin.clear_queue();
	receive_from_client(internalECU, client, { 0xD2, '*', ' ', ' ', ' ', ' ', ' ', ' ' });

	CANMessageFrame shortWildcardFrame = {};
	const bool foundShortWildcardResponse = poll_for_response(*server, testPlugin, 0xD2, shortWildcardFrame);
	const auto shortWildcardDeletedAllLength = server->deletedAllVersionsLabelLength;
	const bool shortWildcardCalledDeleteVersion = !server->lastVersionLabel.empty();

	server->deletedAllVersionsLabelLength = 0;
	testPlugin.clear_queue();
	receive_tp_from_client(internalECU, client, extended_version_command(0xD6, "A"));

	CANMessageFrame otherLabelFrame = {};
	const bool foundOtherLabelResponse = poll_for_response(*server, testPlugin, 0xD6, otherLabelFrame);
	const auto otherLabelDeletedAllLength = server->deletedAllVersionsLabelLength;
	const auto otherLabelSize = server->lastVersionLabel.size();

	server->deleteSucceeds = false;
	testPlugin.clear_queue();
	receive_from_client(internalECU, client, { 0xD2, '*', ' ', ' ', ' ', ' ', ' ', ' ' });

	CANMessageFrame failedWildcardFrame = {};
	const bool foundFailedWildcardResponse = poll_for_response(*server, testPlugin, 0xD2, failedWildcardFrame);

	ASSERT_TRUE(foundVersion5Response);
	EXPECT_EQ(0, version5DeletedAllLength);
	// Before VT version 6 "*" is not a wildcard, and a label can't contain it (ISO 11783-6:2018 E.1), so it is not correct
	EXPECT_TRUE(version5Label.empty());
	EXPECT_EQ(0x02, version5Frame.data[5]);
	ASSERT_TRUE(foundVersion6Response);
	EXPECT_EQ(0x00, version6Frame.data[5]);
	EXPECT_EQ(32, version6DeletedAllLength);
	EXPECT_FALSE(version6CalledDeleteVersion);
	ASSERT_TRUE(foundShortWildcardResponse);
	EXPECT_EQ(0x00, shortWildcardFrame.data[5]);
	EXPECT_EQ(7, shortWildcardDeletedAllLength);
	EXPECT_FALSE(shortWildcardCalledDeleteVersion);
	ASSERT_TRUE(foundOtherLabelResponse);
	EXPECT_EQ(0, otherLabelDeletedAllLength);
	EXPECT_EQ(32U, otherLabelSize);
	ASSERT_TRUE(foundFailedWildcardResponse);
	EXPECT_EQ(0x08, failedWildcardFrame.data[5]);
}

TEST_F(VirtualTerminalServerBusTest, WorkingSetShutsDownWhenMaintenanceMessagesStop)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	time_source.simulate_delay_ms(2000);
	receive_from_client(internalECU, client, { 0xFF, 0x00, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	time_source.simulate_delay_ms(2000);
	server->run_update();
	const std::size_t shutdownsWhileMaintained = server->shutDownWorkingSets.size();
	const bool managedWhileMaintained = is_managed(internalECU, client, testPlugin);

	time_source.simulate_delay_ms(JUST_PAST_MAINTENANCE_TIMEOUT_MS);
	server->run_update();
	const bool managedAfterTimeout = is_managed(internalECU, client, testPlugin);

	EXPECT_EQ(0U, shutdownsWhileMaintained);
	EXPECT_TRUE(managedWhileMaintained);
	ASSERT_EQ(1U, server->shutdownReasons.size());
	EXPECT_EQ(VirtualTerminalServer::UnexpectedShutdownReason::MaintenanceTimeout, server->shutdownReasons.front());
	EXPECT_EQ(client, server->shutDownWorkingSets.front()->get_control_function());
	EXPECT_FALSE(managedAfterTimeout);
}

TEST_F(VirtualTerminalServerBusTest, OtherMessagesDoNotKeepAWorkingSetAlive)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	time_source.simulate_delay_ms(2000);
	receive_from_client(internalECU, client, { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF }); // Get Memory
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // End of Object Pool
	time_source.simulate_delay_ms(1001);
	server->run_update();

	ASSERT_EQ(1U, server->shutdownReasons.size());
	EXPECT_EQ(VirtualTerminalServer::UnexpectedShutdownReason::MaintenanceTimeout, server->shutdownReasons.front());
}

TEST_F(VirtualTerminalServerBusTest, TimedOutWorkingSetIsManagedAgainAfterAnInitiatingMessage)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	time_source.simulate_delay_ms(JUST_PAST_MAINTENANCE_TIMEOUT_MS);
	server->run_update();

	// Until it initiates again, even its maintenance messages are NACKed
	const bool maintenanceNacked = is_nacked(internalECU, client, testPlugin, { 0xFF, 0x00, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const bool managedAfterInitiating = is_managed(internalECU, client, testPlugin);

	EXPECT_EQ(1U, server->shutdownReasons.size());
	EXPECT_TRUE(maintenanceNacked);
	EXPECT_TRUE(managedAfterInitiating);
}

TEST_F(VirtualTerminalServerBusTest, ActiveWorkingSetIsClearedWhenItTimesOut)
{
	CANMessageFrame statusWhileConnected = {};
	CANMessageFrame statusAfterTimeout = {};

	const bool poolLoaded = upload_pool(SELECTABLE_OBJECT_POOL);
	const bool foundStatusWhileConnected = read_status_message(*server, testPlugin, statusWhileConnected);
	time_source.simulate_delay_ms(JUST_PAST_MAINTENANCE_TIMEOUT_MS);
	server->run_update();
	const bool foundStatusAfterTimeout = read_status_message(*server, testPlugin, statusAfterTimeout);

	ASSERT_TRUE(poolLoaded);
	ASSERT_TRUE(foundStatusWhileConnected);
	EXPECT_EQ(0x81, statusWhileConnected.data[1]);
	EXPECT_EQ(1U, server->shutdownReasons.size());
	ASSERT_TRUE(foundStatusAfterTimeout);
	EXPECT_EQ(0xFF, statusAfterTimeout.data[1]);
	EXPECT_EQ(NULL_OBJECT_ID, statusAfterTimeout.data[2] | (statusAfterTimeout.data[3] << 8));
	EXPECT_EQ(NULL_OBJECT_ID, statusAfterTimeout.data[4] | (statusAfterTimeout.data[5] << 8));
}

TEST_F(VirtualTerminalServerBusTest, RepeatedInitiatingMessageRestartsTheWorkingSet)
{
	CANMessageFrame statusAfterRestart = {};

	const bool poolLoaded = upload_pool(SELECTABLE_OBJECT_POOL);
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const bool foundStatusAfterRestart = read_status_message(*server, testPlugin, statusAfterRestart);
	const bool managedAfterRestart = is_managed(internalECU, client, testPlugin);
	// The application is told from update(), not from the thread that received the message
	const std::size_t shutdownsBeforeUpdate = server->shutdownReasons.size();
	// Store Version reports an error when there is no object pool, so this shows the old pool was discarded
	CANMessageFrame storeVersionResponse = {};
	const bool foundStoreVersionResponse = send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, storeVersionResponse);

	ASSERT_TRUE(poolLoaded);
	EXPECT_EQ(0U, shutdownsBeforeUpdate);
	ASSERT_EQ(1U, server->shutdownReasons.size());
	EXPECT_EQ(VirtualTerminalServer::UnexpectedShutdownReason::RepeatedInitiatingMessage, server->shutdownReasons.front());
	ASSERT_TRUE(foundStatusAfterRestart);
	EXPECT_EQ(0xFF, statusAfterRestart.data[1]);
	EXPECT_TRUE(managedAfterRestart);
	ASSERT_TRUE(foundStoreVersionResponse);
	EXPECT_EQ(0x08, storeVersionResponse.data[5]); // Any other error
}

TEST_F(VirtualTerminalServerBusTest, WorkingSetThatShutsDownWhileParsingIsReportedOnceParsingFinishes)
{
	load_vt3_pool_into_server();

	// Load Version starts parsing the stored pool, then the client restarts before the VT has answered
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client(internalECU, client, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' });
	const auto parsingWorkingSet = server->managedWorkingSetList.front();
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	// Handling the restart must not wait for the parsing thread, so the large pool is still being parsed here
	const auto stateAfterRestart = parsingWorkingSet->get_object_pool_processing_state();
	const bool managedAfterRestart = is_managed(internalECU, client, testPlugin);

	bool loadVersionResponseSent = false;
	for (std::uint_fast16_t attempt = 0; (attempt < 400) && server->shutdownReasons.empty(); attempt++)
	{
		CANMessageFrame frame = {};
		server->run_update();
		time_source.update_for_ms(1);
		while (testPlugin.read_frame(frame, 1))
		{
			loadVersionResponseSent |= (0xE6 == get_pdu_format(frame)) && (0xD1 == frame.data[0]);
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}

	EXPECT_EQ(VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Running, stateAfterRestart);
	EXPECT_TRUE(managedAfterRestart);
	ASSERT_EQ(1U, server->shutdownReasons.size());
	EXPECT_EQ(VirtualTerminalServer::UnexpectedShutdownReason::RepeatedInitiatingMessage, server->shutdownReasons.front());
	EXPECT_EQ(parsingWorkingSet, server->shutDownWorkingSets.front());
	EXPECT_EQ(VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Joined, parsingWorkingSet->get_object_pool_processing_state());
	EXPECT_FALSE(loadVersionResponseSent);
}

TEST_F(VirtualTerminalServerBusTest, Version2ClientMaintenanceMessagesDoNotRestartTheWorkingSet)
{
	auto version2Client = test_helpers::force_claim_partnered_control_function(0x82, 0);

	receive_working_set_master_from_client(client);
	receive_working_set_master_from_client(version2Client);

	// Version 2 and prior clients have no Initiating bit, so bit 0 is set in every maintenance message
	for (std::uint_fast8_t i = 0; i < 3; i++)
	{
		receive_from_client(internalECU, client, { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		receive_from_client(internalECU, version2Client, { 0xFF, 0x01, 0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		time_source.simulate_delay_ms(1000);
		server->run_update();
	}
	const bool clientManaged = is_managed(internalECU, client, testPlugin);
	const bool version2ClientManaged = is_managed(internalECU, version2Client, testPlugin);

	EXPECT_EQ(0U, server->shutdownReasons.size());
	EXPECT_TRUE(clientManaged);
	EXPECT_TRUE(version2ClientManaged);
}

TEST_F(VirtualTerminalServerBusTest, Version2ClientIsOnlyManagedAfterAWorkingSetMasterMessage)
{
	const bool nackedBeforeWorkingSetMaster = is_nacked(internalECU, client, testPlugin, { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const bool managedBeforeWorkingSetMaster = is_managed(internalECU, client, testPlugin);

	receive_working_set_master_from_client(client);
	receive_from_client(internalECU, client, { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const bool managedAfterWorkingSetMaster = is_managed(internalECU, client, testPlugin);

	// A managed working set master also answers requests for this message, which must not let it back in after a timeout
	receive_working_set_master_from_client(client);
	time_source.simulate_delay_ms(JUST_PAST_MAINTENANCE_TIMEOUT_MS);
	server->run_update();

	// Its maintenance messages look like initiating ones, but its object pool is gone
	const bool nackedAfterTimeout = is_nacked(internalECU, client, testPlugin, { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const bool managedAfterTimeout = is_managed(internalECU, client, testPlugin);

	receive_working_set_master_from_client(client);
	receive_from_client(internalECU, client, { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const bool managedAfterRestart = is_managed(internalECU, client, testPlugin);

	EXPECT_TRUE(nackedBeforeWorkingSetMaster);
	EXPECT_FALSE(managedBeforeWorkingSetMaster);
	EXPECT_TRUE(managedAfterWorkingSetMaster);
	ASSERT_EQ(1U, server->shutdownReasons.size());
	EXPECT_EQ(VirtualTerminalServer::UnexpectedShutdownReason::MaintenanceTimeout, server->shutdownReasons.front());
	EXPECT_TRUE(nackedAfterTimeout);
	EXPECT_FALSE(managedAfterTimeout);
	EXPECT_TRUE(managedAfterRestart);
}

TEST_F(VirtualTerminalServerBusTest, NotAvailableInitiatingByteDoesNotStartAVersion3Client)
{
	// 0xFF in byte 2 is "not available", not a set Initiating bit
	const bool nacked = is_nacked(internalECU, client, testPlugin, { 0xFF, 0xFF, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const bool managed = is_managed(internalECU, client, testPlugin);

	EXPECT_TRUE(nacked);
	EXPECT_FALSE(managed);
}

TEST_F(VirtualTerminalServerBusTest, NotAvailableInitiatingByteDoesNotRestartAVersion3Client)
{
	const bool poolLoaded = upload_pool(SELECTABLE_OBJECT_POOL);
	receive_from_client(internalECU, client, { 0xFF, 0xFF, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->run_update();
	// Store Version reports an error when there is no object pool, so no error shows the pool was kept
	CANMessageFrame storeVersionResponse = {};
	const bool foundStoreVersionResponse = send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, storeVersionResponse);

	ASSERT_TRUE(poolLoaded);
	EXPECT_EQ(0U, server->shutdownReasons.size());
	ASSERT_TRUE(foundStoreVersionResponse);
	EXPECT_EQ(0x00, storeVersionResponse.data[5]);
}

TEST_F(VirtualTerminalServerBusTest, Version2ClientIsManagedWithoutBit0InTheReservedByte)
{
	// Byte 2 is reserved for version 2 and prior clients, so its value does not matter
	receive_working_set_master_from_client(client);
	receive_from_client(internalECU, client, { 0xFF, 0x00, 0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const bool managed = is_managed(internalECU, client, testPlugin);

	EXPECT_TRUE(managed);
}

// ISO 11783-06-003 Test #4a, configuration 1
TEST_F(VirtualTerminalServerMessagingTest, ResponseToAWorkingSetMemberGoesToTheMasterWhenBothAreVersion3)
{
	std::uint8_t master = 0;
	std::uint8_t member = 0;
	std::uint8_t destination = 0;
	ASSERT_TRUE(read_soft_keys_response_destination_for_member(0x02, VirtualTerminalBase::VTVersion::Version3, 3, true, master, member, destination));
	EXPECT_EQ(master, destination);
}

TEST_F(VirtualTerminalServerMessagingTest, ResponseToAWorkingSetMemberGoesToTheMasterWhenTheWorkingSetIsVersion3)
{
	std::uint8_t master = 0;
	std::uint8_t member = 0;
	std::uint8_t destination = 0;
	ASSERT_TRUE(read_soft_keys_response_destination_for_member(0x05, VirtualTerminalBase::VTVersion::Version4, 3, true, master, member, destination));
	EXPECT_EQ(master, destination);
}

TEST_F(VirtualTerminalServerMessagingTest, ResponseToAWorkingSetMemberGoesToTheMasterWhenTheVTIsVersion3)
{
	std::uint8_t master = 0;
	std::uint8_t member = 0;
	std::uint8_t destination = 0;
	ASSERT_TRUE(read_soft_keys_response_destination_for_member(0x08, VirtualTerminalBase::VTVersion::Version3, 4, true, master, member, destination));
	EXPECT_EQ(master, destination);
}

TEST_F(VirtualTerminalServerMessagingTest, ResponseToAWorkingSetMemberGoesToTheMemberWhenBothAreVersion4OrLater)
{
	std::uint8_t master = 0;
	std::uint8_t member = 0;
	std::uint8_t destination = 0;
	ASSERT_TRUE(read_soft_keys_response_destination_for_member(0x0B, VirtualTerminalBase::VTVersion::Version6, 5, true, master, member, destination));
	EXPECT_EQ(member, destination);
}

TEST_F(VirtualTerminalServerMessagingTest, ResponseGoesToTheSenderWhenNoMasterAnnouncedIt)
{
	std::uint8_t master = 0;
	std::uint8_t member = 0;
	std::uint8_t destination = 0;
	ASSERT_TRUE(read_soft_keys_response_destination_for_member(0x0E, VirtualTerminalBase::VTVersion::Version3, 3, false, master, member, destination));
	EXPECT_EQ(member, destination);
}

// ISO 11783-7 10.2 d: a new Working Set Master message replaces the old definition
TEST_F(VirtualTerminalServerMessagingTest, ResponseGoesToTheSenderWhenItsMasterRedefinesTheSetWithoutIt)
{
	std::uint8_t master = 0;
	std::uint8_t member = 0;
	std::uint8_t destination = 0;
	ASSERT_TRUE(read_soft_keys_response_destination_for_member(0x11, VirtualTerminalBase::VTVersion::Version3, 3, true, master, member, destination, [this](DerivedTestVTServer &, std::shared_ptr<ControlFunction> workingSetMaster, std::shared_ptr<ControlFunction>) {
		receive_working_set_master_with_members_from_client(workingSetMaster, 0x01);
	}));
	EXPECT_EQ(member, destination);
}

// ISO 11783-7 10.2 d: a control function is a member of one working set only
TEST_F(VirtualTerminalServerMessagingTest, ResponseGoesToTheNewMasterWhenAMemberMovesToAnotherWorkingSet)
{
	std::uint8_t master = 0;
	std::uint8_t member = 0;
	std::uint8_t destination = 0;
	std::uint8_t newMaster = 0;
	ASSERT_TRUE(read_soft_keys_response_destination_for_member(0x14, VirtualTerminalBase::VTVersion::Version3, 3, true, master, member, destination, [this, &newMaster](DerivedTestVTServer &, std::shared_ptr<ControlFunction>, std::shared_ptr<ControlFunction> workingSetMember) {
		auto otherMaster = test_helpers::force_claim_partnered_control_function(0x17, 0);
		newMaster = otherMaster->get_address();
		receive_working_set_master_with_members_from_client(otherMaster, 0x02);
		receive_working_set_member_from_client(otherMaster, workingSetMember);
	}));
	EXPECT_NE(master, destination);
	EXPECT_EQ(newMaster, destination);
}

TEST_F(VirtualTerminalServerMessagingTest, ResponseGoesToTheSenderWhenItsMasterShutsDown)
{
	std::uint8_t master = 0;
	std::uint8_t member = 0;
	std::uint8_t destination = 0;
	std::size_t shutdowns = 0;
	ASSERT_TRUE(read_soft_keys_response_destination_for_member(0x18, VirtualTerminalBase::VTVersion::Version3, 3, true, master, member, destination, [this, &shutdowns](DerivedTestVTServer &server, std::shared_ptr<ControlFunction>, std::shared_ptr<ControlFunction>) {
		time_source.simulate_delay_ms(JUST_PAST_MAINTENANCE_TIMEOUT_MS);
		server.run_update();
		shutdowns = server.shutdownReasons.size();
	}));
	EXPECT_EQ(1U, shutdowns);
	EXPECT_EQ(member, destination);
}

class TestWorkingSet : public VirtualTerminalServerManagedWorkingSet
{
public:
	explicit TestWorkingSet(std::shared_ptr<ControlFunction> controlFunction) :
	  VirtualTerminalServerManagedWorkingSet(controlFunction)
	{
	}

	bool add_object(std::shared_ptr<VTObject> object)
	{
		return add_or_replace_object(object);
	}
};

/// @brief A VT server on a virtual bus whose client is the master of a working set with one member
class VirtualTerminalServerWorkingSetMemberTest : public VirtualTerminalServerBusTest
{
protected:
	/// @brief Loads the master's pool with this working set version, then the master announces the member
	bool connect_master_and_member(std::uint8_t workingSetVersion)
	{
		member = test_helpers::force_claim_partnered_control_function(0x85, 0);
		const bool poolLoaded = upload_pool(SELECTABLE_OBJECT_POOL, client, workingSetVersion);
		receive_working_set_master_with_members_from_client(client, 0x02);
		receive_working_set_member_from_client(client, member);
		testPlugin.clear_queue();
		return poolLoaded;
	}

	/// @brief Runs update() a few times and looks for a NACK of an ECU to VT message, returns the address it was sent to
	bool read_nack(std::uint8_t &destination)
	{
		std::uint8_t groupFunctionValue = 0;
		return read_nack(destination, groupFunctionValue);
	}

	/// @brief Reads the NACK of a VT command, with the group function value that names the refused VT function
	bool read_nack(std::uint8_t &destination, std::uint8_t &groupFunctionValue)
	{
		CANMessageFrame frame = {};
		bool foundNack = false;

		for (std::uint_fast8_t attempt = 0; (attempt < 10) && (!foundNack); attempt++)
		{
			server->run_update();
			time_source.update_for_ms(5);
			while ((!foundNack) && testPlugin.read_frame(frame, 10))
			{
				foundNack = (0xE8 == get_pdu_format(frame)) && (0x01 == frame.data[0]) && (0x00 == frame.data[5]) && (0xE7 == frame.data[6]);
			}
		}
		destination = static_cast<std::uint8_t>(frame.identifier >> 8);
		groupFunctionValue = frame.data[1];
		return foundNack;
	}

	std::shared_ptr<ControlFunction> member; ///< The working set member, at address 0x85
};

// ISO 11783-6 4.6.2: a member can change attributes in the object pool of its master
TEST_F(VirtualTerminalServerWorkingSetMemberTest, MemberCommandActsOnThePoolOfItsMasterAndIsAnsweredToTheMaster)
{
	ASSERT_TRUE(connect_master_and_member(3));

	CANMessageFrame response = {};
	receive_from_client(internalECU, member, { 0xA7, 0x00, 0x00, 0x05, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0xA7, response));
	EXPECT_EQ(client->get_address(), static_cast<std::uint8_t>(response.identifier >> 8));
	EXPECT_EQ(0x00, response.data[4]);
	EXPECT_EQ(0x05, server->managedWorkingSetList.front()->get_working_set_object()->get_background_color());
}

// ISO 11783-6 Table 1, configuration 4
TEST_F(VirtualTerminalServerWorkingSetMemberTest, MemberCommandIsAnsweredToTheMemberWhenBothAreVersion4OrLater)
{
	server->version = VirtualTerminalBase::VTVersion::Version6;
	ASSERT_TRUE(connect_master_and_member(5));

	CANMessageFrame response = {};
	receive_from_client(internalECU, member, { 0xA7, 0x00, 0x00, 0x05, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0xA7, response));
	EXPECT_EQ(member->get_address(), static_cast<std::uint8_t>(response.identifier >> 8));
	EXPECT_EQ(0x00, response.data[4]);
}

// ISO 11783-6 4.6.2 and C.1, AEF UT CAN test 12690: only the master transfers the object pool
TEST_F(VirtualTerminalServerWorkingSetMemberTest, ObjectPoolTransferFromAMemberIsNacked)
{
	ASSERT_TRUE(connect_master_and_member(3));

	std::vector<std::uint8_t> transfer(0x161, 0xFF);
	transfer[0] = 0x11;
	receive_tp_from_client(internalECU, member, transfer);

	std::uint8_t destination = 0;
	std::uint8_t groupFunctionValue = 0;
	ASSERT_TRUE(read_nack(destination, groupFunctionValue));
	EXPECT_EQ(member->get_address(), destination);
	EXPECT_EQ(0x11, groupFunctionValue); // The refused Object Pool Transfer
}

// ISO 11783-6 4.6.2, C.1 and E.1.1: the object pool and version commands are for the master only
TEST_F(VirtualTerminalServerWorkingSetMemberTest, MasterOnlyCommandsFromAMemberAreNacked)
{
	ASSERT_TRUE(connect_master_and_member(3));

	std::uint8_t destination = 0;
	receive_from_client(internalECU, member, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	EXPECT_TRUE(read_nack(destination));
	EXPECT_EQ(member->get_address(), destination);

	testPlugin.clear_queue();
	receive_from_client(internalECU, member, { 0xD0, 'M', 'E', 'M', 'B', 'E', 'R', 0x20 });
	EXPECT_TRUE(read_nack(destination));
	EXPECT_EQ(member->get_address(), destination);

	testPlugin.clear_queue();
	receive_from_client(internalECU, member, { 0xDF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	std::uint8_t groupFunctionValue = 0;
	EXPECT_TRUE(read_nack(destination, groupFunctionValue));
	EXPECT_EQ(0xDF, groupFunctionValue);
	EXPECT_EQ(member->get_address(), destination);
	EXPECT_TRUE(server->storedVersion.empty());
}

// ISO 11783-6 4.6.2 and F.44: the object pool belongs to the master, a member can't delete it
TEST_F(VirtualTerminalServerWorkingSetMemberTest, DeleteObjectPoolFromAMemberIsNacked)
{
	ASSERT_TRUE(connect_master_and_member(3));

	receive_from_client(internalECU, member, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	std::uint8_t destination = 0;
	std::uint8_t groupFunctionValue = 0;
	ASSERT_TRUE(read_nack(destination, groupFunctionValue));
	EXPECT_EQ(member->get_address(), destination);
	EXPECT_EQ(0xB2, groupFunctionValue);
	ASSERT_EQ(1U, server->managedWorkingSetList.size());
	EXPECT_NE(nullptr, server->managedWorkingSetList.front()->get_working_set_object());
}

// ISO 11783-6 4.6.9: only a master sends working set maintenance, an initiating one from a member starts no working set
TEST_F(VirtualTerminalServerWorkingSetMemberTest, InitiatingMaintenanceFromAMemberIsNacked)
{
	ASSERT_TRUE(connect_master_and_member(5));

	receive_from_client(internalECU, member, { 0xFF, 0x01, 0x05, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	std::uint8_t destination = 0;
	std::uint8_t groupFunctionValue = 0;
	ASSERT_TRUE(read_nack(destination, groupFunctionValue));
	EXPECT_EQ(member->get_address(), destination);
	EXPECT_EQ(0xFF, groupFunctionValue);
	ASSERT_EQ(1U, server->managedWorkingSetList.size());
	EXPECT_EQ(client, server->managedWorkingSetList.front()->get_control_function());
}

// ISO 11783-6 Table 1, configuration 4: handlers that used to answer the master answer the originating member
TEST_F(VirtualTerminalServerWorkingSetMemberTest, ChangeActiveMaskFromAMemberIsAnsweredToTheMemberWhenBothAreVersion4OrLater)
{
	server->version = VirtualTerminalBase::VTVersion::Version6;
	ASSERT_TRUE(connect_master_and_member(5));

	CANMessageFrame response = {};
	receive_from_client(internalECU, member, { 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF });
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0xAD, response));
	EXPECT_EQ(member->get_address(), static_cast<std::uint8_t>(response.identifier >> 8));
	EXPECT_EQ(0x02, response.data[3]); // This pool has only the working set object, so mask 1000 is an invalid mask object ID
}

TEST_F(VirtualTerminalServerBusTest, ESCMessageIsSentToTheWorkingSet)
{
	ASSERT_TRUE(server->send_esc_message(0x1234, 0, client));

	CANMessageFrame frame = {};
	time_source.update_for_ms(5);
	ASSERT_TRUE(testPlugin.read_frame(frame));

	EXPECT_EQ(0xE6, get_pdu_format(frame)); // VT to ECU
	EXPECT_EQ(client->get_address(), static_cast<std::uint8_t>(frame.identifier >> 8));
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x04, 0x34, 0x12, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(frame));
}

TEST_F(VirtualTerminalServerBusTest, SelectInputObjectUsesReservedByteThroughVT3)
{
	using VTVersion = VirtualTerminalBase::VTVersion;
	const std::vector<std::uint8_t> expected = { 0x03, 0x34, 0x12, 0x01, 0xFF, 0xFF, 0xFF, 0xFF };
	// H.8 reserves protocol byte 5 through VT version 3, regardless of editor state.
	{
		SCOPED_TRACE("VT2 or earlier, selected and closed");
		server->version = VTVersion::Version2OrOlder;
		expect_select_input_object_message(true, false, expected);
	}
	{
		SCOPED_TRACE("VT3, selected and closed");
		server->version = VTVersion::Version3;
		expect_select_input_object_message(true, false, expected);
	}
	{
		SCOPED_TRACE("VT3, selected and open");
		expect_select_input_object_message(true, true, expected);
	}
	{
		SCOPED_TRACE("VT3, deselected and closed");
		expect_select_input_object_message(false, false, { 0x03, 0x34, 0x12, 0x00, 0xFF, 0xFF, 0xFF, 0xFF });
	}
}

TEST_F(VirtualTerminalServerBusTest, SelectInputObjectReportsOpenStateFromVT4)
{
	using VTVersion = VirtualTerminalBase::VTVersion;
	server->version = VTVersion::Version4;
	{
		SCOPED_TRACE("VT4, deselected and closed");
		expect_select_input_object_message(false, false, { 0x03, 0x34, 0x12, 0x00, 0x00, 0xFF, 0xFF, 0xFF });
	}
	{
		SCOPED_TRACE("VT4, selected and closed");
		expect_select_input_object_message(true, false, { 0x03, 0x34, 0x12, 0x01, 0x00, 0xFF, 0xFF, 0xFF });
	}
	{
		SCOPED_TRACE("VT4, selected and open");
		expect_select_input_object_message(true, true, { 0x03, 0x34, 0x12, 0x01, 0x01, 0xFF, 0xFF, 0xFF });
	}
	{
		SCOPED_TRACE("VT6, selected and open");
		server->version = VTVersion::Version6;
		// VT6 uses byte 8 for TAN. Only check bytes 1-7 here.
		expect_select_input_object_message(true, true, { 0x03, 0x34, 0x12, 0x01, 0x01, 0xFF, 0xFF });
	}
}

TEST_F(VirtualTerminalServerBusTest, PointingEventMessageMatchesTheVTVersion)
{
	CANMessageFrame frame = {};
	const auto send_pointing_event = [&](VirtualTerminalBase::KeyActivationCode activation) {
		const bool sent = server->send_pointing_event_message(activation, 0x0123, 0x0045, 0x1234, client);
		time_source.update_for_ms(5);
		return sent && testPlugin.read_frame(frame);
	};

	// VT version 3 only reports presses, so a release or a held touch sends nothing (ISO 11783-6:2018 H.6)
	server->version = VirtualTerminalBase::VTVersion::Version3;
	EXPECT_FALSE(server->send_pointing_event_message(VirtualTerminalBase::KeyActivationCode::ButtonUnlatchedOrReleased, 0x0123, 0x0045, 0x1234, client));
	EXPECT_FALSE(server->send_pointing_event_message(VirtualTerminalBase::KeyActivationCode::ButtonStillHeld, 0x0123, 0x0045, 0x1234, client));
	time_source.update_for_ms(5);
	EXPECT_FALSE(testPlugin.read_frame(frame));

	// A press only reports the position
	ASSERT_TRUE(send_pointing_event(VirtualTerminalBase::KeyActivationCode::ButtonPressedOrLatched));
	EXPECT_EQ(0xE6, get_pdu_format(frame)); // VT to ECU
	EXPECT_EQ(client->get_address(), static_cast<std::uint8_t>(frame.identifier >> 8));
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x02, 0x23, 0x01, 0x45, 0x00, 0xFF, 0xFF, 0xFF }), payload_of(frame));

	// VT version 4 and 5 add the touch state
	server->version = VirtualTerminalBase::VTVersion::Version5;
	ASSERT_TRUE(send_pointing_event(VirtualTerminalBase::KeyActivationCode::ButtonStillHeld));
	EXPECT_EQ(0x02, frame.data[5]);
	EXPECT_EQ(0xFF, frame.data[6]);
	EXPECT_EQ(0xFF, frame.data[7]);

	// A version 5 working set gets the version 5 format from a version 6 VT
	server->version = VirtualTerminalBase::VTVersion::Version6;
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x05, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	ASSERT_TRUE(send_pointing_event(VirtualTerminalBase::KeyActivationCode::ButtonStillHeld));
	EXPECT_EQ(0x02, frame.data[5]);
	EXPECT_EQ(0xFF, frame.data[6]);

	// VT version 6 adds the parent mask and a new transaction number for each message
	receive_from_client(internalECU, client, { 0xFF, 0x00, 0x06, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	ASSERT_TRUE(send_pointing_event(VirtualTerminalBase::KeyActivationCode::ButtonPressedOrLatched));
	EXPECT_EQ(0x01, frame.data[5]);
	EXPECT_EQ(0x34, frame.data[6]);
	EXPECT_EQ(0x12, frame.data[7]);

	ASSERT_TRUE(send_pointing_event(VirtualTerminalBase::KeyActivationCode::ButtonUnlatchedOrReleased));
	EXPECT_EQ(0x10, frame.data[5]);
}

// ISO 11783-6:2018 H.1: a version 6 working set answers the activation messages of a version 6 VT
class VirtualTerminalServerActivationResponseTest : public VirtualTerminalServerBusTest
{
protected:
	using KeyActivationCode = VirtualTerminalBase::KeyActivationCode;

	void connect(std::uint8_t workingSetVersion)
	{
		server->version = VirtualTerminalBase::VTVersion::Version6;
		receive_from_client(internalECU, client, { 0xFF, 0x01, workingSetVersion, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		ASSERT_EQ(1U, server->managedWorkingSetList.size());
		testPlugin.clear_queue();
	}

	// The messages with this function code that the server sends within the time
	std::vector<std::vector<std::uint8_t>> sent_within(std::uint32_t time_ms, std::uint8_t function)
	{
		std::vector<std::vector<std::uint8_t>> retVal;
		constexpr std::uint32_t STEP_MS = 20; // One hardware update per step, as each takes real time
		for (std::uint32_t elapsed = 0; elapsed < time_ms; elapsed += STEP_MS)
		{
			server->run_update();
			time_source.update_for_ms(1);
			time_source.simulate_delay_ms(STEP_MS - 1);
			CANMessageFrame frame = {};
			while (testPlugin.read_frame(frame))
			{
				if ((0xE6 == get_pdu_format(frame)) && (function == frame.data[0]))
				{
					retVal.push_back(payload_of(frame));
				}
			}
		}
		return retVal;
	}

	bool press(KeyActivationCode code)
	{
		return server->send_soft_key_activation_message(code, 0x1234, 1000, 7, client);
	}
};

TEST_F(VirtualTerminalServerActivationResponseTest, TheTransactionNumberIsCountedOverAllMessageTypes)
{
	connect(6);
	ASSERT_TRUE(press(KeyActivationCode::ButtonPressedOrLatched));
	ASSERT_TRUE(server->send_button_activation_message(KeyActivationCode::ButtonPressedOrLatched, 1, 2, 3, client));
	ASSERT_TRUE(server->send_select_input_object_message(1, true, true, client));
	ASSERT_TRUE(server->send_esc_message(1, 0, client));
	ASSERT_TRUE(server->send_change_numeric_value_message(1, 0x01020304, client));
	ASSERT_TRUE(server->send_control_audio_signal_termination(client));
	time_source.update_for_ms(20);

	const std::vector<std::vector<std::uint8_t>> expected = {
		{ 0x00, 0x01, 0x34, 0x12, 0xE8, 0x03, 0x07, 0x0F },
		{ 0x01, 0x01, 0x01, 0x00, 0x02, 0x00, 0x03, 0x1F },
		{ 0x03, 0x01, 0x00, 0x01, 0x01, 0xFF, 0xFF, 0x2F },
		{ 0x04, 0x01, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0x3F },
		{ 0x05, 0x01, 0x00, 0x4F, 0x04, 0x03, 0x02, 0x01 },
		{ 0x0A, 0x01, 0x5F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }
	};
	for (const auto &message : expected)
	{
		CANMessageFrame frame = {};
		ASSERT_TRUE(testPlugin.read_frame(frame));
		EXPECT_EQ(message, payload_of(frame));
	}
}

TEST_F(VirtualTerminalServerActivationResponseTest, AnAnsweredMessageIsNotSentAgain)
{
	connect(6);
	ASSERT_TRUE(press(KeyActivationCode::ButtonPressedOrLatched));
	receive_from_client(internalECU, client, { 0x00, 0x01, 0x34, 0x12, 0xE8, 0x03, 0x07, 0x0F });
	EXPECT_EQ(1U, sent_within(1500, 0x00).size());
	EXPECT_EQ(1U, server->managedWorkingSetList.size());
}

TEST_F(VirtualTerminalServerActivationResponseTest, AnUnansweredMessageIsSentAgainAndThenShutsDownTheWorkingSet)
{
	connect(6);
	ASSERT_TRUE(press(KeyActivationCode::ButtonPressedOrLatched));

	// The response has another TAN, so it answers another message
	receive_from_client(internalECU, client, { 0x00, 0x01, 0x34, 0x12, 0xE8, 0x03, 0x07, 0x1F });
	const auto messages = sent_within(1000, 0x00);
	ASSERT_EQ(4U, messages.size());
	for (const auto &message : messages)
	{
		EXPECT_EQ((std::vector<std::uint8_t>{ 0x00, 0x01, 0x34, 0x12, 0xE8, 0x03, 0x07, 0x0F }), message);
	}
	EXPECT_EQ(1U, server->managedWorkingSetList.size());

	EXPECT_TRUE(sent_within(400, 0x00).empty());
	EXPECT_TRUE(server->managedWorkingSetList.empty());
}

TEST_F(VirtualTerminalServerActivationResponseTest, OnlyTheCurrentStateIsSentAgain)
{
	connect(6);
	ASSERT_TRUE(press(KeyActivationCode::ButtonPressedOrLatched));
	EXPECT_EQ(1U, sent_within(100, 0x00).size());
	ASSERT_TRUE(press(KeyActivationCode::ButtonUnlatchedOrReleased));

	const auto messages = sent_within(500, 0x00);
	ASSERT_EQ(2U, messages.size());
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x00, 0x00, 0x34, 0x12, 0xE8, 0x03, 0x07, 0x1F }), messages[0]);
	EXPECT_EQ(messages[0], messages[1]);
}

TEST_F(VirtualTerminalServerActivationResponseTest, ARetryOfAHideShowMessageReportsTheCurrentStates)
{
	connect(6);
	ASSERT_TRUE(server->send_user_layout_hide_show(client, 1000, true, 1001, true));
	ASSERT_TRUE(server->send_user_layout_hide_show(client, 1002, true, 1000, false));

	const auto messages = sent_within(400, 0x09);
	ASSERT_EQ(5U, messages.size());
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x09, 0xE8, 0x03, 0x01, 0xE9, 0x03, 0x01, 0x0F }), messages[0]);
	// The data of the first message changed, so it is sent at once with a new number
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x09, 0xE8, 0x03, 0x00, 0xE9, 0x03, 0x01, 0x2F }), messages[1]);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x09, 0xEA, 0x03, 0x01, 0xE8, 0x03, 0x00, 0x1F }), messages[2]);
	EXPECT_EQ(messages[1], messages[3]);
	EXPECT_EQ(messages[2], messages[4]);
}

TEST_F(VirtualTerminalServerActivationResponseTest, AStringResponseIsMatchedByItsObject)
{
	connect(6);
	ASSERT_TRUE(server->send_change_string_value_message(1000, "A", client)); // Lost, never answered
	ASSERT_TRUE(server->send_change_string_value_message(1001, "B", client));
	receive_from_client(internalECU, client, { 0x08, 0xFF, 0xFF, 0xE9, 0x03, 0xFF, 0xFF, 0xFF }); // Answers 1001
	const auto messages = sent_within(400, 0x08);
	ASSERT_EQ(3U, messages.size());
	EXPECT_EQ(0xE8, messages[2][1]); // The retry is for the unanswered 1000
}

TEST_F(VirtualTerminalServerActivationResponseTest, AHideShowMessageChangedAfterItsLastRetryIsANewMessage)
{
	connect(6);
	ASSERT_TRUE(server->send_user_layout_hide_show(client, 1000, true, 1001, true));
	ASSERT_EQ(4U, sent_within(960, 0x09).size()); // The message and its 3 retries
	ASSERT_TRUE(server->send_user_layout_hide_show(client, 1002, true, 1000, false));
	// Both messages that were on the bus are answered in time
	receive_from_client(internalECU, client, { 0x09, 0xE8, 0x03, 0x01, 0xE9, 0x03, 0x01, 0x0F });
	receive_from_client(internalECU, client, { 0x09, 0xEA, 0x03, 0x01, 0xE8, 0x03, 0x00, 0x1F });

	const auto messages = sent_within(100, 0x09);
	ASSERT_EQ(2U, messages.size());
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x09, 0xE8, 0x03, 0x00, 0xE9, 0x03, 0x01, 0x2F }), messages[0]); // Sent at once with its new number
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x09, 0xEA, 0x03, 0x01, 0xE8, 0x03, 0x00, 0x1F }), messages[1]);
	receive_from_client(internalECU, client, { 0x09, 0xE8, 0x03, 0x00, 0xE9, 0x03, 0x01, 0x2F });
	EXPECT_TRUE(sent_within(1500, 0x09).empty());
	EXPECT_EQ(1U, server->managedWorkingSetList.size());
}

TEST_F(VirtualTerminalServerActivationResponseTest, AHideShowMessageThatReportsAllObjectsReplacesThePriorOne)
{
	connect(6);
	ASSERT_TRUE(server->send_user_layout_hide_show(client, 1000, true));
	ASSERT_TRUE(server->send_user_layout_hide_show(client, 1001, true, 1000, false));

	const auto messages = sent_within(400, 0x09);
	ASSERT_EQ(3U, messages.size());
	EXPECT_EQ(messages[1], messages[2]);
}

TEST_F(VirtualTerminalServerActivationResponseTest, ANumberThatStillWaitsForItsResponseIsNotUsedAgain)
{
	connect(6);
	ASSERT_TRUE(press(KeyActivationCode::ButtonPressedOrLatched)); // Number 0, not answered
	for (std::uint8_t i = 1; i < 16; i++)
	{
		ASSERT_TRUE(server->send_esc_message(1, 0, client));
		receive_from_client(internalECU, client, { 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, static_cast<std::uint8_t>((i << 4) | 0x0F) });
	}
	ASSERT_TRUE(server->send_esc_message(1, 0, client));
	const auto messages = sent_within(20, 0x04);
	ASSERT_EQ(16U, messages.size());
	EXPECT_EQ(0xFF, messages[14][7]);
	EXPECT_EQ(0x1F, messages[15][7]);
}

TEST_F(VirtualTerminalServerActivationResponseTest, AVersion5WorkingSetDoesNotHaveToAnswer)
{
	connect(5);
	ASSERT_TRUE(press(KeyActivationCode::ButtonPressedOrLatched));
	const auto messages = sent_within(1500, 0x00);
	ASSERT_EQ(1U, messages.size());
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x00, 0x01, 0x34, 0x12, 0xE8, 0x03, 0x07, 0xFF }), messages[0]);
	EXPECT_EQ(1U, server->managedWorkingSetList.size());
}

TEST_F(VirtualTerminalServerActivationResponseTest, AVersion5VTDoesNotWaitForAnswers)
{
	connect(6);
	server->version = VirtualTerminalBase::VTVersion::Version5;
	ASSERT_TRUE(press(KeyActivationCode::ButtonPressedOrLatched));
	const auto messages = sent_within(1500, 0x00);
	ASSERT_EQ(1U, messages.size());
	EXPECT_EQ(0xFF, messages[0][7]);
	EXPECT_EQ(1U, server->managedWorkingSetList.size());
}

// A connected working set that records the VT On User-Layout Hide/Show responses the server reports
class VirtualTerminalServerUserLayoutHideShowTest : public VirtualTerminalServerBusTest
{
protected:
	void SetUp() override
	{
		VirtualTerminalServerBusTest::SetUp();
		server->version = VirtualTerminalBase::VTVersion::Version4;
		receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		ASSERT_FALSE(server->managedWorkingSetList.empty());
		workingSet = server->managedWorkingSetList.front();
		server->get_on_user_layout_hide_show_response_event_dispatcher().add_listener([this](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> ws, std::uint16_t objectID, bool shown) {
			record_response(ws, objectID, shown);
		});
		testPlugin.clear_queue();
	}

	void record_response(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> ws, std::uint16_t objectID, bool shown)
	{
		EXPECT_EQ(workingSet, ws);
		responses.emplace_back(objectID, shown);
	}

	// The 8 data bytes the server sent to the client, or nothing if it sent no message
	std::vector<std::uint8_t> sent_hide_show(std::uint16_t objectID, bool shown, std::uint16_t secondObjectID = NULL_OBJECT_ID, bool secondShown = false)
	{
		CANMessageFrame frame = {};
		const bool sent = server->send_user_layout_hide_show(client, objectID, shown, secondObjectID, secondShown);
		time_source.update_for_ms(5);
		return (sent && testPlugin.read_frame(frame)) ? payload_of(frame) : std::vector<std::uint8_t>{};
	}

	std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet;
	std::vector<std::pair<std::uint16_t, bool>> responses;
};

TEST_F(VirtualTerminalServerUserLayoutHideShowTest, OneObjectIsSentWithANullSecondObject)
{
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x09, 0x34, 0x12, 0x01, 0xFF, 0xFF, 0x00, 0xFF }), sent_hide_show(0x1234, true));
	// The state of a NULL second object is 0 (ISO 11783-6:2018 H.20)
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x09, 0x34, 0x12, 0x00, 0xFF, 0xFF, 0x00, 0xFF }), sent_hide_show(0x1234, false, NULL_OBJECT_ID, true));
}

TEST_F(VirtualTerminalServerUserLayoutHideShowTest, TwoObjectsAreSentInOneMessage)
{
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x09, 0xE8, 0x03, 0x01, 0xE9, 0x03, 0x00, 0xFF }), sent_hide_show(1000, true, 1001, false));
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x09, 0xE8, 0x03, 0x00, 0xE9, 0x03, 0x01, 0xFF }), sent_hide_show(1000, false, 1001, true));
}

TEST_F(VirtualTerminalServerUserLayoutHideShowTest, AVersion6VTAddsATransactionNumber)
{
	server->version = VirtualTerminalBase::VTVersion::Version6;
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x09, 0xE8, 0x03, 0x01, 0xE9, 0x03, 0x01, 0xFF }), sent_hide_show(1000, true, 1001, true)); // To a version 3 working set
	receive_from_client(internalECU, client, { 0xFF, 0x00, 0x06, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x09, 0xE8, 0x03, 0x01, 0xE9, 0x03, 0x01, 0x0F }), sent_hide_show(1000, true, 1001, true));
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x09, 0xE8, 0x03, 0x00, 0xE9, 0x03, 0x00, 0x1F }), sent_hide_show(1000, false, 1001, false));
}

TEST_F(VirtualTerminalServerUserLayoutHideShowTest, AVersion3VTSendsNothing)
{
	server->version = VirtualTerminalBase::VTVersion::Version3;
	EXPECT_TRUE(sent_hide_show(1000, true).empty());
}

TEST_F(VirtualTerminalServerUserLayoutHideShowTest, TheResponseReportsEachObject)
{
	receive_from_client(internalECU, client, { 0x09, 0xE8, 0x03, 0x01, 0xE9, 0x03, 0x01, 0xFF });
	EXPECT_EQ((std::vector<std::pair<std::uint16_t, bool>>{ { 1000, true }, { 1001, true } }), responses);
}

TEST_F(VirtualTerminalServerUserLayoutHideShowTest, TheResponseSkipsANullSecondObject)
{
	receive_from_client(internalECU, client, { 0x09, 0xE8, 0x03, 0x01, 0xFF, 0xFF, 0x00, 0xFF });
	EXPECT_EQ((std::vector<std::pair<std::uint16_t, bool>>{ { 1000, true } }), responses);
}

TEST_F(VirtualTerminalServerUserLayoutHideShowTest, AHiddenResponseIsReportedAsHidden)
{
	// The working set does not update the mask while inactive (ISO 11783-6:2018 4.6.8)
	receive_from_client(internalECU, client, { 0x09, 0xE8, 0x03, 0x00, 0xE9, 0x03, 0x00, 0x2F });
	EXPECT_EQ((std::vector<std::pair<std::uint16_t, bool>>{ { 1000, false }, { 1001, false } }), responses);
}

TEST_F(VirtualTerminalServerBusTest, ESCCommandIsAnsweredWithTheObjectWhoseInputWasAborted)
{
	CANMessageFrame noInputOpenResponse = {};
	CANMessageFrame inputAbortedResponse = {};

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	const bool noInputOpenAnswered = send_and_poll({ 0x92, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, noInputOpenResponse);
	server->managedWorkingSetList.front()->set_object_open_for_input(0x1234);
	const bool inputAbortedAnswered = send_and_poll({ 0x92, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, inputAbortedResponse);

	ASSERT_TRUE(noInputOpenAnswered);
	EXPECT_EQ(0xFF, noInputOpenResponse.data[1]);
	EXPECT_EQ(0xFF, noInputOpenResponse.data[2]);
	EXPECT_EQ(0x01, noInputOpenResponse.data[3]);
	ASSERT_TRUE(inputAbortedAnswered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x92, 0x34, 0x12, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(inputAbortedResponse));
}

TEST_F(VirtualTerminalServerBusTest, EnableDisableObjectRunsOnEnableAndOnDisableEveryTime)
{
	CANMessageFrame response = {};

	const bool connected = upload_pool(MACRO_EVENT_OBJECT_POOL);
	auto polygon = server->managedWorkingSetList.front()->get_object_by_id(2);

	// Input Boolean 4 is already enabled; enabling it again still runs its On Enable macro (ISO 11783-6:2018 F.4)
	const bool enableAnswered = send_and_poll({ 0xA1, 0x04, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }, response);
	const std::uint8_t enableError = response.data[4];
	const std::uint16_t widthAfterRepeatedEnable = polygon->get_width();
	const bool disableAnswered = send_and_poll({ 0xA1, 0x04, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }, response);
	const std::uint16_t widthAfterDisable = polygon->get_width();
	const std::uint16_t heightAfterDisable = polygon->get_height();
	polygon->set_width(100);
	polygon->set_height(50);
	// Disabling the disabled object again answers without error and runs On Disable again
	const bool redisableAnswered = send_and_poll({ 0xA1, 0x04, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }, response);
	const std::uint8_t redisableError = response.data[4];
	const std::uint16_t widthAfterRepeatedDisable = polygon->get_width();
	const bool stillDisabled = !std::static_pointer_cast<InputBoolean>(server->managedWorkingSetList.front()->get_object_by_id(4))->get_enabled();
	const bool reenableAnswered = send_and_poll({ 0xA1, 0x04, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }, response);
	const std::uint16_t widthAfterReenable = polygon->get_width();
	const std::uint16_t heightAfterReenable = polygon->get_height();
	polygon->set_width(100);
	// An invalid command value is rejected and runs no macro
	const bool invalidAnswered = send_and_poll({ 0xA1, 0x04, 0x00, 0x02, 0xFF, 0xFF, 0xFF, 0xFF }, response);
	const std::uint8_t invalidError = response.data[4];

	ASSERT_TRUE(connected);
	ASSERT_TRUE(enableAnswered);
	EXPECT_EQ(0, enableError);
	EXPECT_EQ(7, widthAfterRepeatedEnable);
	ASSERT_TRUE(disableAnswered);
	EXPECT_EQ(9, widthAfterDisable);
	EXPECT_EQ(10, heightAfterDisable);
	ASSERT_TRUE(redisableAnswered);
	EXPECT_EQ(0, redisableError);
	EXPECT_EQ(9, widthAfterRepeatedDisable);
	EXPECT_TRUE(stillDisabled);
	ASSERT_TRUE(reenableAnswered);
	EXPECT_EQ(7, widthAfterReenable);
	EXPECT_EQ(8, heightAfterReenable);
	ASSERT_TRUE(invalidAnswered);
	EXPECT_NE(0, invalidError);
	EXPECT_EQ(100, polygon->get_width());
}

TEST_F(VirtualTerminalServerBusTest, ChangeFontLineAndFillAttributesRunTheirMacros)
{
	CANMessageFrame response = {};

	const bool connected = upload_pool(MACRO_EVENT_OBJECT_POOL);
	auto polygon = server->managedWorkingSetList.front()->get_object_by_id(2);

	const bool fontAnswered = send_and_poll({ 0xAA, 0x08, 0x00, 0x01, 0x00, 0x00, 0x00, 0xFF }, response);
	const std::uint8_t fontError = response.data[3];
	const std::uint16_t widthAfterFont = polygon->get_width();
	polygon->set_width(100);
	const bool lineAnswered = send_and_poll({ 0xAB, 0x09, 0x00, 0x01, 0x02, 0xFF, 0xFF, 0xFF }, response);
	const std::uint8_t lineError = response.data[3];
	const std::uint16_t widthAfterLine = polygon->get_width();
	polygon->set_width(100);
	const bool fillAnswered = send_and_poll({ 0xAC, 0x0A, 0x00, 0x01, 0x05, 0xFF, 0xFF, 0xFF }, response);
	const std::uint8_t fillError = response.data[3];

	ASSERT_TRUE(connected);
	ASSERT_TRUE(fontAnswered);
	EXPECT_EQ(0, fontError);
	EXPECT_EQ(7, widthAfterFont);
	ASSERT_TRUE(lineAnswered);
	EXPECT_EQ(0, lineError);
	EXPECT_EQ(7, widthAfterLine);
	ASSERT_TRUE(fillAnswered);
	EXPECT_EQ(0, fillError);
	EXPECT_EQ(7, polygon->get_width());
}

TEST_F(VirtualTerminalServerBusTest, EventsRaisedByMacroCommandsRunTheirMacrosInAChain)
{
	CANMessageFrame response = {};

	const bool connected = upload_pool(MACRO_CHAIN_OBJECT_POOL);
	const bool answered = send_and_poll({ 0xB3, 0x43, 0x9C, 0x03, 0x00, 0x61, 0x62, 0x63 }, response);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xB3, 0xFF, 0xFF, 0x43, 0x9C, 0x00, 0xFF, 0xFF }), payload_of(response));
	auto outputString = std::static_pointer_cast<OutputString>(server->managedWorkingSetList.front()->get_object_by_id(0x9C43));
	ASSERT_NE(nullptr, outputString);
	EXPECT_EQ("abc", outputString->get_value());
	EXPECT_EQ(78, outputString->get_width());
	EXPECT_EQ(8, outputString->get_height());
	EXPECT_EQ(14, outputString->get_background_color());
	EXPECT_EQ(1U, std::static_pointer_cast<NumberVariable>(server->managedWorkingSetList.front()->get_object_by_id(0x1B58))->get_value());
}

TEST_F(VirtualTerminalServerBusTest, ESCCommandRunsTheOnESCMacroOfTheAbortedInput)
{
	CANMessageFrame response = {};

	const bool connected = upload_pool(MACRO_EVENT_OBJECT_POOL);
	server->inputOpenOnlyInApp = 4;
	const bool answered = send_and_poll({ 0x92, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response);

	ASSERT_TRUE(connected);
	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x92, 0x04, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));
	EXPECT_EQ(11, server->managedWorkingSetList.front()->get_object_by_id(2)->get_width());
	EXPECT_EQ(12, server->managedWorkingSetList.front()->get_object_by_id(2)->get_height());
}

TEST_F(VirtualTerminalServerBusTest, IdentifyVTSentToTheVTIsShownAndAnsweredToTheRequesterWithoutAWorkingSet)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	CANMessageFrame response = {};

	const bool answered = send_and_poll({ 0xBB, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response);

	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xBB, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));
	EXPECT_EQ(client->get_address(), (response.identifier >> 8) & 0xFFU); // Destination-specific to the requester
	EXPECT_EQ(1U, server->identifyCount);
}

TEST_F(VirtualTerminalServerBusTest, IdentifyVTSentToTheVTIsAnsweredOnceWithoutANack)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	std::uint32_t responses = 0;
	std::uint32_t nacks = 0;

	testPlugin.clear_queue();
	receive_from_client(internalECU, client, { 0xBB, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	count_responses_and_nacks(0xBB, responses, nacks);

	EXPECT_EQ(1U, responses);
	EXPECT_EQ(0U, nacks);
	EXPECT_EQ(1U, server->identifyCount);
}

TEST_F(VirtualTerminalServerBusTest, IdentifyVTBroadcastIsShownButNotAnswered)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	std::uint32_t responses = 0;
	std::uint32_t nacks = 0;

	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(7,
	                                                                                                             static_cast<std::uint32_t>(CANLibParameterGroupNumber::ECUtoVirtualTerminal),
	                                                                                                             client,
	                                                                                                             { 0xBB, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.update();
	server->process_rx_messages();
	count_responses_and_nacks(0xBB, responses, nacks);

	EXPECT_EQ(1U, server->identifyCount);
	EXPECT_EQ(0U, responses);
	EXPECT_EQ(0U, nacks);
}

TEST_F(VirtualTerminalServerBusTest, IdentifyVTFromAConnectedWorkingSetIsShownAndAnsweredOnce)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;
	std::uint32_t responses = 0;
	std::uint32_t nacks = 0;

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	receive_from_client(internalECU, client, { 0xBB, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	count_responses_and_nacks(0xBB, responses, nacks);

	EXPECT_EQ(1U, server->managedWorkingSetList.size());
	EXPECT_EQ(1U, server->identifyCount);
	EXPECT_EQ(1U, responses);
	EXPECT_EQ(0U, nacks);
}

TEST_F(VirtualTerminalServerBusTest, IdentifyVTIsIgnoredBeforeVTVersion4)
{
	server->version = VirtualTerminalBase::VTVersion::Version3;
	std::uint32_t responses = 0;
	std::uint32_t nacks = 0;

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	receive_from_client(internalECU, client, { 0xBB, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	count_responses_and_nacks(0xBB, responses, nacks);

	EXPECT_EQ(0U, server->identifyCount);
	EXPECT_EQ(0U, responses);
}

TEST_F(VirtualTerminalServerBusTest, PreferredAssignmentCommandIsAnswered)
{
	CANMessageFrame response = {};

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	const bool answered = send_and_poll({ 0x22, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response);

	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x22, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));
	EXPECT_EQ(1U, server->preferredAssignmentCommands.size());
}

TEST_F(VirtualTerminalServerBusTest, PreferredAssignmentIsAnsweredOnceWithTheApplicationsResult)
{
	// One input unit with two assignments: function 0x0010 to input 0x0020 and function 0x0011 to input 0x0021
	const std::vector<std::uint8_t> command = { 0x22, 0x01, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x17, 0x00, 0x02, 0x10, 0x00, 0x20, 0x00, 0x11, 0x00, 0x21, 0x00, 0xFF, 0xFF, 0xFF };
	std::vector<std::vector<std::uint8_t>> responses;
	std::uint32_t otherFramesToClient = 0;
	CANMessageFrame frame = {};

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->preferredAssignmentIsChecked = true;
	server->preferredAssignmentErrorBitfield = static_cast<std::uint8_t>((1 << static_cast<std::uint8_t>(DerivedTestVTServer::PreferredAssignmentErrorBit::InputObjectIDNotValid)) |
	                                                                     (1 << static_cast<std::uint8_t>(DerivedTestVTServer::PreferredAssignmentErrorBit::AnyOtherError)));
	server->preferredAssignmentFaultyFunctionObjectID = 0x0011;
	testPlugin.clear_queue();
	receive_tp_from_client(internalECU, client, command);
	for (std::uint_fast8_t attempt = 0; attempt < 10; attempt++)
	{
		server->run_update();
		time_source.update_for_ms(5);
		while (testPlugin.read_frame(frame, 10))
		{
			if ((0xE6 == get_pdu_format(frame)) && (0x22 == frame.data[0]))
			{
				responses.push_back(payload_of(frame));
			}
			else if (((0xE6 == get_pdu_format(frame)) || (0xE8 == get_pdu_format(frame))) && (0x81 == static_cast<std::uint8_t>(frame.identifier >> 8)))
			{
				otherFramesToClient++;
			}
		}
	}

	ASSERT_EQ(1U, server->preferredAssignmentCommands.size());
	EXPECT_EQ(command, server->preferredAssignmentCommands.front());
	EXPECT_EQ(server->managedWorkingSetList.front(), server->preferredAssignmentWorkingSets.front());
	EXPECT_EQ(NULL_OBJECT_ID, server->preferredAssignmentFaultyIDsWhenCalled.front());
	ASSERT_EQ(1U, responses.size());
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x22, 0x14, 0x11, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }), responses.front());
	EXPECT_EQ(0U, otherFramesToClient);
}

TEST_F(VirtualTerminalServerBusTest, AcceptedPreferredAssignmentReportsTheNullObjectID)
{
	CANMessageFrame response = {};

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->preferredAssignmentIsChecked = true;
	server->preferredAssignmentFaultyFunctionObjectID = 0x0010;
	testPlugin.clear_queue();
	const bool answered = send_and_poll({ 0x22, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response);

	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x22, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));
}

/// @brief A server with an implement and an auxiliary input unit
class VirtualTerminalServerAuxiliaryControlTest : public VirtualTerminalServerMessagingTest
{
protected:
	static constexpr std::uint16_t FUNCTION_OBJECT_ID = 20;
	static constexpr std::uint16_t INPUT_OBJECT_ID = 10;
	static constexpr std::uint16_t OTHER_FUNCTION_OBJECT_ID = 21;
	static constexpr std::uint16_t OTHER_INPUT_OBJECT_ID = 11;
	static constexpr std::uint16_t MODEL_IDENTIFICATION_CODE = 23;
	static constexpr std::uint8_t BOOLEAN_LATCHING = 0;
	static constexpr std::uint8_t BOOLEAN_NON_LATCHING = 2;
	static constexpr std::uint8_t CRITICAL_CONTROL = 0x20;
	static constexpr std::uint8_t ASSIGNMENT_RESTRICTION = 0x40;
	static constexpr std::uint8_t SINGLE_ASSIGNMENT = 0x80;

	/// @brief An auxiliary object without child objects
	struct AuxiliaryObject
	{
		std::uint16_t objectID;
		std::uint8_t functionTypeAndAttributes;
	};

	void TearDown() override
	{
		serverToDrain = nullptr;
		server.reset();
		VirtualTerminalServerMessagingTest::TearDown();
	}

	/// @brief Starts the server and connects the implement and a Ready input unit
	bool start(std::uint8_t serverAddress,
	           std::uint8_t implementAddress,
	           std::uint8_t inputUnitAddress,
	           const std::vector<AuxiliaryObject> &functions = { { FUNCTION_OBJECT_ID, BOOLEAN_NON_LATCHING } },
	           const std::vector<AuxiliaryObject> &inputs = { { INPUT_OBJECT_ID, BOOLEAN_NON_LATCHING } })
	{
		testPlugin.open();
		CANHardwareInterface::set_number_of_can_channels(1);
		CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
		CANHardwareInterface::start(false);

		serverCF = test_helpers::claim_internal_control_function(serverAddress, 0, time_source);
		implement = test_helpers::force_claim_partnered_control_function(implementAddress, 0);
		inputUnit = test_helpers::force_claim_partnered_control_function(inputUnitAddress, 0);
		server = std::unique_ptr<DerivedTestVTServer>(new DerivedTestVTServer(serverCF));
		server->initialize();
		serverToDrain = server.get();
		eventHandle = server->get_on_auxiliary_assignment_event_dispatcher().add_listener([this](const VirtualTerminalServer::AuxiliaryAssignment &assignment, const VirtualTerminalServer::AuxiliaryAssignmentEvent &event) { events.emplace_back(assignment, event); });

		const bool connected = connect_with_object_pool(implement, object_pool_with_auxiliary_objects(VirtualTerminalObjectType::AuxiliaryFunctionType2, functions)) &&
		  connect_with_object_pool(inputUnit, object_pool_with_auxiliary_objects(VirtualTerminalObjectType::AuxiliaryInputType2, inputs));
		receive_auxiliary_input_maintenance(MODEL_IDENTIFICATION_CODE, true);
		return connected;
	}

	/// @brief A Working Set object followed by auxiliary objects of one type
	static std::vector<std::uint8_t> object_pool_with_auxiliary_objects(VirtualTerminalObjectType type, const std::vector<AuxiliaryObject> &objects)
	{
		std::vector<std::uint8_t> objectPool = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF };

		for (const auto &object : objects)
		{
			objectPool.insert(objectPool.end(), { static_cast<std::uint8_t>(object.objectID & 0xFF), static_cast<std::uint8_t>(object.objectID >> 8), static_cast<std::uint8_t>(type), 0x00, object.functionTypeAndAttributes, 0x00 });
		}
		return objectPool;
	}

	bool connect_with_object_pool(std::shared_ptr<ControlFunction> client, const std::vector<std::uint8_t> &objectPool)
	{
		CANMessageFrame response = {};

		receive_from_client(serverCF, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		receive_tp_from_client(serverCF, client, objectPool);
		receive_from_client(serverCF, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		testPlugin.clear_queue();
		return poll_for_response(*server, testPlugin, 0x12, response) && (0x00 == response.data[1]);
	}

	void receive_auxiliary_input_maintenance(std::uint16_t modelIdentificationCode, bool ready)
	{
		receive_from_client(serverCF, inputUnit, { 0x23, static_cast<std::uint8_t>(modelIdentificationCode & 0xFF), static_cast<std::uint8_t>(modelIdentificationCode >> 8), static_cast<std::uint8_t>(ready ? 0x01 : 0x00), 0xFF, 0xFF, 0xFF, 0xFF });
	}

	/// @brief A Preferred Assignment command for one input unit, as function and input object ID pairs
	static std::vector<std::uint8_t> preferred_assignment_command(std::uint64_t inputUnitName, std::uint16_t modelIdentificationCode, const std::vector<std::pair<std::uint16_t, std::uint16_t>> &assignments)
	{
		std::vector<std::uint8_t> command = { 0x22, 0x01 };

		for (std::uint8_t i = 0; i < 8; i++)
		{
			command.push_back(static_cast<std::uint8_t>(inputUnitName >> (8 * i)));
		}
		command.push_back(static_cast<std::uint8_t>(modelIdentificationCode & 0xFF));
		command.push_back(static_cast<std::uint8_t>(modelIdentificationCode >> 8));
		command.push_back(static_cast<std::uint8_t>(assignments.size()));
		for (const auto &assignment : assignments)
		{
			command.push_back(static_cast<std::uint8_t>(assignment.first & 0xFF));
			command.push_back(static_cast<std::uint8_t>(assignment.first >> 8));
			command.push_back(static_cast<std::uint8_t>(assignment.second & 0xFF));
			command.push_back(static_cast<std::uint8_t>(assignment.second >> 8));
		}
		return command;
	}

	std::vector<std::uint8_t> preferred_assignment_of_the_input() const
	{
		return preferred_assignment_command(inputUnit->get_NAME().get_full_name(), MODEL_IDENTIFICATION_CODE, { { FUNCTION_OBJECT_ID, INPUT_OBJECT_ID } });
	}

	/// @brief Sends a padded Preferred Assignment command and reads the response
	bool send_preferred_assignment(std::vector<std::uint8_t> command, CANMessageFrame &response)
	{
		command.resize(((command.size() + CAN_DATA_LENGTH - 1) / CAN_DATA_LENGTH) * CAN_DATA_LENGTH, 0xFF);
		testPlugin.clear_queue();
		receive_tp_from_client(serverCF, implement, command);
		return poll_for_response(*server, testPlugin, 0x22, response);
	}

	std::shared_ptr<VirtualTerminalServerManagedWorkingSet> get_working_set(std::shared_ptr<ControlFunction> client) const
	{
		for (const auto &workingSet : server->managedWorkingSetList)
		{
			if (client->get_address() == workingSet->get_control_function()->get_address())
			{
				return workingSet;
			}
		}
		return nullptr;
	}

	/// @brief Runs update() every 10 ms and returns the learn mode bit of each VT Status message
	std::vector<bool> learn_modes_in_status_messages(std::uint32_t duration_ms)
	{
		std::vector<bool> learnModes;
		CANMessageFrame frame = {};

		testPlugin.clear_queue();
		for (std::uint32_t elapsed_ms = 0; elapsed_ms < duration_ms; elapsed_ms += 10)
		{
			server->run_update();
			time_source.update_for_ms(10);
			while (testPlugin.read_frame(frame, 1))
			{
				if ((0xE6 == ((frame.identifier >> 16) & 0xFF)) && (0xFE == frame.data[0]))
				{
					learnModes.push_back(0 != (frame.data[6] & 0x40));
				}
			}
		}
		return learnModes;
	}

	/// @brief Runs the server's update, keeping the input unit alive unless told otherwise
	void run_server_update(bool isInputUnitAlive = true)
	{
		if (isInputUnitAlive)
		{
			receive_auxiliary_input_maintenance(MODEL_IDENTIFICATION_CODE, true);
		}
		server->run_update();
	}

	/// @brief Lets time pass in 100 ms steps, keeping both working sets connected
	void advance_time(std::uint32_t milliseconds, bool isInputUnitAlive = true)
	{
		for (std::uint32_t elapsed = 0; elapsed < milliseconds; elapsed += 100)
		{
			if (0 == (elapsed % 1000))
			{
				receive_from_client(serverCF, implement, { 0xFF, 0x00, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
				receive_from_client(serverCF, inputUnit, { 0xFF, 0x00, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
			}
			time_source.update_for_ms(100);
			run_server_update(isInputUnitAlive);
		}
	}

	/// @brief Runs the server until it sends a single frame command to a client
	bool read_command(std::shared_ptr<ControlFunction> client, std::uint8_t function, CANMessageFrame &command)
	{
		bool foundCommand = false;

		for (std::uint_fast8_t attempt = 0; (attempt < 20) && (!foundCommand); attempt++)
		{
			run_server_update();
			time_source.update_for_ms(5);
			while ((!foundCommand) && testPlugin.read_frame(command, 10))
			{
				foundCommand = (0xE6 == get_pdu_format(command)) && (client->get_address() == static_cast<std::uint8_t>(command.identifier >> 8)) && (function == command.data[0]);
			}
		}
		return foundCommand;
	}

	/// @brief Runs the server and reads its Auxiliary Assignment Type 2 command to the implement
	bool read_assignment_command(std::vector<std::uint8_t> &command)
	{
		run_server_update();
		return read_tp_from_server(testPlugin, serverCF, implement, command) && (0x24 == command.at(0));
	}

	void receive_status_enable_response(std::uint16_t inputObjectID, bool isEnabled, std::uint8_t errorBitfield = 0)
	{
		receive_from_client(serverCF, inputUnit, { 0x25, static_cast<std::uint8_t>(inputObjectID & 0xFF), static_cast<std::uint8_t>(inputObjectID >> 8), static_cast<std::uint8_t>(isEnabled ? 0x01 : 0x00), errorBitfield, 0xFF, 0xFF, 0xFF });
	}

	void receive_assignment_response(std::uint16_t functionObjectID, std::uint8_t errorBitfield = 0)
	{
		receive_from_client(serverCF, implement, { 0x24, static_cast<std::uint8_t>(functionObjectID & 0xFF), static_cast<std::uint8_t>(functionObjectID >> 8), errorBitfield, 0xFF, 0xFF, 0xFF, 0xFF });
	}

	/// @brief Sends an empty Preferred Assignment, so the operator may assign
	bool send_empty_preferred_assignment()
	{
		CANMessageFrame response = {};
		std::vector<std::uint8_t> removal;

		testPlugin.clear_queue();
		receive_from_client(serverCF, implement, { 0x22, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		const bool accepted = poll_for_response(*server, testPlugin, 0x22, response) && (0x00 == response.data[1]);
		// Each unassigned function gets one removal (ISO 11783-6 J.5 step 9)
		bool removalsAnswered = true;
		for (std::size_t i = 0; i < server->get_auxiliary_assignments().size(); i++)
		{
			removal.clear();
			removalsAnswered = removalsAnswered && read_assignment_command(removal);
			receive_assignment_response(removal.size() > 12 ? static_cast<std::uint16_t>(removal[12] | (removal[13] << 8)) : NULL_OBJECT_ID);
		}
		return accepted && removalsAnswered;
	}

	/// @brief Answers the enable and assignment commands for the input
	bool answer_assignment_of_the_input(std::vector<std::uint8_t> &assignmentCommand)
	{
		CANMessageFrame enableCommand = {};
		const bool enabled = read_command(inputUnit, 0x25, enableCommand);

		receive_status_enable_response(INPUT_OBJECT_ID, true);
		const bool assigned = read_assignment_command(assignmentCommand);
		receive_assignment_response(FUNCTION_OBJECT_ID);
		run_server_update();
		return enabled && assigned;
	}

	/// @brief Gives the input to the other function after the function was moved from it to the other input, which the implement refuses,
	/// and checks that the implement gave up the input before the other function got it
	void expect_input_given_up_before_other_function_gets_it(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &functions, const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &inputs)
	{
		std::vector<std::uint8_t> removal;
		std::vector<std::uint8_t> move;
		std::vector<std::uint8_t> otherAssignment;
		ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(functions, OTHER_FUNCTION_OBJECT_ID, inputs, INPUT_OBJECT_ID));
		ASSERT_TRUE(read_assignment_command(removal));
		receive_status_enable_response(OTHER_INPUT_OBJECT_ID, true);
		receive_assignment_response(FUNCTION_OBJECT_ID);
		ASSERT_TRUE(read_assignment_command(move));
		// The implement refuses the new input, but it already gave up the old one
		receive_assignment_response(FUNCTION_OBJECT_ID, 0x01);
		ASSERT_TRUE(read_assignment_command(otherAssignment));
		receive_assignment_response(OTHER_FUNCTION_OBJECT_ID);
		run_server_update();

		// First the removal from the input it leaves, not stored as preferred (ISO 11783-6 J.7.5)
		ASSERT_EQ(14U, removal.size());
		EXPECT_EQ(0x80 | 0x1F, removal.at(9));
		EXPECT_EQ(0xFF, removal.at(10));
		EXPECT_EQ(0xFF, removal.at(11));
		EXPECT_EQ(FUNCTION_OBJECT_ID, removal.at(12) | (removal.at(13) << 8));
		// Then the operator's new assignment, stored as preferred
		EXPECT_EQ(BOOLEAN_NON_LATCHING, move.at(9));
		EXPECT_EQ(OTHER_INPUT_OBJECT_ID, move.at(10) | (move.at(11) << 8));
		EXPECT_EQ(FUNCTION_OBJECT_ID, move.at(12) | (move.at(13) << 8));
		// Only then the other function gets the input
		EXPECT_EQ(INPUT_OBJECT_ID, otherAssignment.at(10) | (otherAssignment.at(11) << 8));
		EXPECT_EQ(OTHER_FUNCTION_OBJECT_ID, otherAssignment.at(12) | (otherAssignment.at(13) << 8));

		std::size_t functionsOnTheInput = 0;
		for (const auto &assignment : server->get_auxiliary_assignments())
		{
			if ((inputs == assignment.inputWorkingSet) && (INPUT_OBJECT_ID == assignment.inputObjectID) && (!assignment.hasFailed))
			{
				functionsOnTheInput++;
				EXPECT_EQ(OTHER_FUNCTION_OBJECT_ID, assignment.functionObjectID);
				EXPECT_TRUE(assignment.isAcknowledged);
			}
		}
		EXPECT_EQ(1U, functionsOnTheInput);
	}

	VirtualCANPlugin testPlugin;
	std::shared_ptr<InternalControlFunction> serverCF;
	std::shared_ptr<ControlFunction> implement;
	std::shared_ptr<ControlFunction> inputUnit;
	std::unique_ptr<DerivedTestVTServer> server;
	EventCallbackHandle eventHandle;
	std::vector<std::pair<VirtualTerminalServer::AuxiliaryAssignment, VirtualTerminalServer::AuxiliaryAssignmentEvent>> events;
};

TEST_F(VirtualTerminalServerAuxiliaryControlTest, AuxiliaryInputMaintenanceMessageIsStored)
{
	ASSERT_TRUE(start(0x52, 0xC3, 0xC4));
	const auto inputUnitWorkingSet = get_working_set(inputUnit);
	ASSERT_NE(nullptr, inputUnitWorkingSet);
	EXPECT_EQ(MODEL_IDENTIFICATION_CODE, inputUnitWorkingSet->get_auxiliary_input_model_identification_code());
	EXPECT_TRUE(inputUnitWorkingSet->get_is_auxiliary_input_ready());

	receive_auxiliary_input_maintenance(MODEL_IDENTIFICATION_CODE + 1, false);
	EXPECT_EQ(MODEL_IDENTIFICATION_CODE + 1, inputUnitWorkingSet->get_auxiliary_input_model_identification_code());
	EXPECT_FALSE(inputUnitWorkingSet->get_is_auxiliary_input_ready());

	const auto implementWorkingSet = get_working_set(implement);
	ASSERT_NE(nullptr, implementWorkingSet);
	EXPECT_EQ(VirtualTerminalServerManagedWorkingSet::NO_MODEL_IDENTIFICATION_CODE, implementWorkingSet->get_auxiliary_input_model_identification_code());
	EXPECT_FALSE(implementWorkingSet->get_is_auxiliary_input_ready());
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, PreferredAssignmentIsAcceptedWhenItsObjectsExist)
{
	CANMessageFrame response = {};
	ASSERT_TRUE(start(0x4B, 0xC5, 0xC6));
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_of_the_input(), response));

	EXPECT_EQ(0x00, response.data[1]);
	EXPECT_EQ(0xFF, response.data[2]);
	EXPECT_EQ(0xFF, response.data[3]);
	EXPECT_EQ(0xFF, response.data[4]);
	EXPECT_EQ(0xFF, response.data[7]);

	const auto implementWorkingSet = get_working_set(implement);
	ASSERT_NE(nullptr, implementWorkingSet);
	EXPECT_TRUE(implementWorkingSet->get_was_preferred_assignment_received());
	const auto assignments = implementWorkingSet->get_preferred_auxiliary_assignments();
	ASSERT_EQ(1U, assignments.size());
	EXPECT_EQ(inputUnit->get_NAME().get_full_name(), assignments.front().inputUnitName);
	EXPECT_EQ(MODEL_IDENTIFICATION_CODE, assignments.front().inputUnitModelIdentificationCode);
	EXPECT_EQ(FUNCTION_OBJECT_ID, assignments.front().functionObjectID);
	EXPECT_EQ(INPUT_OBJECT_ID, assignments.front().inputObjectID);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, PreferredAssignmentReportsAnInputUnitThatIsNotOnTheNetwork)
{
	CANMessageFrame response = {};
	ASSERT_TRUE(start(0x4C, 0xC7, 0xC8));
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_command(0xA00081000000ABCDULL, MODEL_IDENTIFICATION_CODE, { { FUNCTION_OBJECT_ID, INPUT_OBJECT_ID } }), response));

	EXPECT_EQ(0x01, response.data[1]);
	EXPECT_EQ(FUNCTION_OBJECT_ID, response.data[2] | (response.data[3] << 8));
	EXPECT_FALSE(get_working_set(implement)->get_was_preferred_assignment_received());
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, PreferredAssignmentReportsADifferentModelIdentificationCode)
{
	CANMessageFrame response = {};
	ASSERT_TRUE(start(0x4D, 0xC9, 0xCA));
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_command(inputUnit->get_NAME().get_full_name(), MODEL_IDENTIFICATION_CODE + 1, { { FUNCTION_OBJECT_ID, INPUT_OBJECT_ID } }), response));

	EXPECT_EQ(0x01, response.data[1]);
	EXPECT_EQ(FUNCTION_OBJECT_ID, response.data[2] | (response.data[3] << 8));
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, PreferredAssignmentReportsTheInputsOfAnInputUnitThatIsNotReady)
{
	CANMessageFrame response = {};
	ASSERT_TRUE(start(0x4E, 0xCB, 0xCC));
	receive_auxiliary_input_maintenance(MODEL_IDENTIFICATION_CODE, false);
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_of_the_input(), response));

	EXPECT_EQ(0x04, response.data[1]);
	EXPECT_EQ(FUNCTION_OBJECT_ID, response.data[2] | (response.data[3] << 8));
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, PreferredAssignmentReportsObjectsThatAreNotAuxiliaryObjects)
{
	CANMessageFrame missingFunction = {};
	CANMessageFrame missingInput = {};
	ASSERT_TRUE(start(0x4F, 0xCD, 0xCE));
	// Object 0 is the Working Set object, not an auxiliary object
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_command(inputUnit->get_NAME().get_full_name(), MODEL_IDENTIFICATION_CODE, { { 0, INPUT_OBJECT_ID } }), missingFunction));
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_command(inputUnit->get_NAME().get_full_name(), MODEL_IDENTIFICATION_CODE, { { FUNCTION_OBJECT_ID, 0 } }), missingInput));

	EXPECT_EQ(0x02, missingFunction.data[1]);
	EXPECT_EQ(0x00, missingFunction.data[2]);
	EXPECT_EQ(0x00, missingFunction.data[3]);
	EXPECT_EQ(0x04, missingInput.data[1]);
	EXPECT_EQ(FUNCTION_OBJECT_ID, missingInput.data[2] | (missingInput.data[3] << 8));
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, PreferredAssignmentReportsADuplicateFunction)
{
	CANMessageFrame response = {};
	ASSERT_TRUE(start(0x50, 0xCF, 0xD0));
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_command(inputUnit->get_NAME().get_full_name(), MODEL_IDENTIFICATION_CODE, { { FUNCTION_OBJECT_ID, INPUT_OBJECT_ID }, { FUNCTION_OBJECT_ID, INPUT_OBJECT_ID } }), response));

	EXPECT_EQ(0x08, response.data[1]);
	EXPECT_EQ(FUNCTION_OBJECT_ID, response.data[2] | (response.data[3] << 8));
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, PreferredAssignmentReportsACommandThatEndsTooEarly)
{
	CANMessageFrame response = {};
	ASSERT_TRUE(start(0x53, 0xD1, 0xD2));
	auto command = preferred_assignment_of_the_input();
	// Three assignments do not fit the 24 bytes the command is padded to
	command[12] = 3;
	ASSERT_TRUE(send_preferred_assignment(command, response));

	EXPECT_NE(0x00, response.data[1] & 0x10);
	EXPECT_FALSE(get_working_set(implement)->get_was_preferred_assignment_received());
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, RejectedPreferredAssignmentKeepsTheLastValidOne)
{
	CANMessageFrame accepted = {};
	CANMessageFrame rejected = {};
	ASSERT_TRUE(start(0x54, 0xD3, 0xD4));
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_of_the_input(), accepted));
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_command(inputUnit->get_NAME().get_full_name(), MODEL_IDENTIFICATION_CODE, { { FUNCTION_OBJECT_ID, 0 } }), rejected));

	EXPECT_EQ(0x00, accepted.data[1]);
	EXPECT_EQ(0x04, rejected.data[1]);
	const auto assignments = get_working_set(implement)->get_preferred_auxiliary_assignments();
	ASSERT_EQ(1U, assignments.size());
	EXPECT_EQ(INPUT_OBJECT_ID, assignments.front().inputObjectID);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, DeletingTheObjectPoolClearsThePreferredAssignment)
{
	CANMessageFrame accepted = {};
	CANMessageFrame deleted = {};
	ASSERT_TRUE(start(0x55, 0xD5, 0xD6));
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_of_the_input(), accepted));
	testPlugin.clear_queue();
	receive_from_client(serverCF, implement, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0xB2, deleted));

	const auto implementWorkingSet = get_working_set(implement);
	EXPECT_FALSE(implementWorkingSet->get_was_preferred_assignment_received());
	EXPECT_TRUE(implementWorkingSet->get_preferred_auxiliary_assignments().empty());
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, PreferredAssignmentEnablesTheInputThenAssignsTheFunction)
{
	CANMessageFrame response = {};
	CANMessageFrame enableCommand = {};
	std::vector<std::uint8_t> assignmentCommand;
	ASSERT_TRUE(start(0x56, 0xD7, 0xD8));
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_of_the_input(), response));
	ASSERT_TRUE(read_command(inputUnit, 0x25, enableCommand));
	receive_status_enable_response(INPUT_OBJECT_ID, true);
	ASSERT_TRUE(read_assignment_command(assignmentCommand));
	receive_assignment_response(FUNCTION_OBJECT_ID);
	run_server_update();

	EXPECT_EQ(INPUT_OBJECT_ID, enableCommand.data[1] | (enableCommand.data[2] << 8));
	EXPECT_EQ(0x01, enableCommand.data[3]);
	ASSERT_EQ(14U, assignmentCommand.size());
	for (std::uint8_t i = 0; i < 8; i++)
	{
		EXPECT_EQ(static_cast<std::uint8_t>(inputUnit->get_NAME().get_full_name() >> (8 * i)), assignmentCommand[1 + i]);
	}
	// Not stored as preferred, as it comes from the Preferred Assignment (ISO 11783-6 J.5 step 8)
	EXPECT_EQ(0x80 | BOOLEAN_NON_LATCHING, assignmentCommand[9]);
	EXPECT_EQ(INPUT_OBJECT_ID, assignmentCommand[10] | (assignmentCommand[11] << 8));
	EXPECT_EQ(FUNCTION_OBJECT_ID, assignmentCommand[12] | (assignmentCommand[13] << 8));

	const auto assignments = server->get_auxiliary_assignments();
	ASSERT_EQ(1U, assignments.size());
	EXPECT_EQ(get_working_set(inputUnit), assignments.front().inputWorkingSet);
	EXPECT_EQ(INPUT_OBJECT_ID, assignments.front().inputObjectID);
	EXPECT_TRUE(assignments.front().isAcknowledged);
	EXPECT_FALSE(assignments.front().isMadeByOperator);
	ASSERT_EQ(1U, events.size());
	EXPECT_EQ(VirtualTerminalServer::AuxiliaryAssignmentEvent::Assigned, events.front().second);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, NoAssignmentsAreMadeWhenTheApplicationHandlesThem)
{
	CANMessageFrame response = {};
	CANMessageFrame enableCommand = {};
	std::vector<std::uint8_t> assignmentCommand;
	ASSERT_TRUE(start(0x5F, 0xE9, 0xEA));
	EXPECT_FALSE(server->get_auxiliary_assignments_handled_by_application());
	server->set_auxiliary_assignments_handled_by_application(true);
	EXPECT_TRUE(server->get_auxiliary_assignments_handled_by_application());
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_of_the_input(), response));
	const bool isEnableSent = read_command(inputUnit, 0x25, enableCommand);
	const bool isAssignmentSent = read_assignment_command(assignmentCommand);

	// The Preferred Assignment is still answered and stored for the application
	EXPECT_EQ(0x00, response.data[1]);
	const auto implementWorkingSet = get_working_set(implement);
	ASSERT_NE(nullptr, implementWorkingSet);
	EXPECT_TRUE(implementWorkingSet->get_was_preferred_assignment_received());
	EXPECT_EQ(1U, implementWorkingSet->get_preferred_auxiliary_assignments().size());
	EXPECT_FALSE(isEnableSent);
	EXPECT_FALSE(isAssignmentSent);
	EXPECT_TRUE(server->get_auxiliary_assignments().empty());
	EXPECT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::HandledByApplication, server->check_auxiliary_assignment(implementWorkingSet, FUNCTION_OBJECT_ID, get_working_set(inputUnit), INPUT_OBJECT_ID));
	EXPECT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::HandledByApplication, server->assign_auxiliary_function(implementWorkingSet, FUNCTION_OBJECT_ID, get_working_set(inputUnit), INPUT_OBJECT_ID));
	EXPECT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::HandledByApplication, server->unassign_auxiliary_function(implementWorkingSet, FUNCTION_OBJECT_ID));
	EXPECT_FALSE(read_assignment_command(assignmentCommand));
	EXPECT_TRUE(events.empty());
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, FunctionWithoutAPreferredAssignmentIsUnassignedOnce)
{
	std::vector<std::uint8_t> removal;
	std::vector<std::uint8_t> repeatedRemoval;
	ASSERT_TRUE(start(0x57, 0xD9, 0xDA));
	testPlugin.clear_queue();
	receive_from_client(serverCF, implement, { 0x22, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_TRUE(read_assignment_command(removal));
	receive_assignment_response(FUNCTION_OBJECT_ID);
	run_server_update();
	// The same command again changes nothing, so nothing is sent (ISO 11783-6 J.5 footnote 10)
	testPlugin.clear_queue();
	receive_from_client(serverCF, implement, { 0x22, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const bool isRemovedAgain = read_assignment_command(repeatedRemoval);

	ASSERT_EQ(14U, removal.size());
	for (std::uint8_t i = 1; i < 9; i++)
	{
		EXPECT_EQ(0xFF, removal[i]);
	}
	EXPECT_EQ(0x80 | 0x1F, removal[9]);
	EXPECT_EQ(0xFF, removal[10]);
	EXPECT_EQ(0xFF, removal[11]);
	EXPECT_EQ(FUNCTION_OBJECT_ID, removal[12] | (removal[13] << 8));
	EXPECT_FALSE(isRemovedAgain);
	ASSERT_EQ(1U, server->get_auxiliary_assignments().size());
	EXPECT_TRUE(server->get_auxiliary_assignments().front().isAcknowledged);
	EXPECT_EQ(nullptr, server->get_auxiliary_assignments().front().inputWorkingSet);
	EXPECT_TRUE(events.empty());
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, OperatorAssignmentIsStoredAsThePreferredAssignment)
{
	std::vector<std::uint8_t> assignmentCommand;
	std::vector<std::uint8_t> removal;
	ASSERT_TRUE(start(0x58, 0xDB, 0xDC));
	// No manual assignment before the Preferred Assignment command (ISO 11783-6 J.6 rule 1)
	EXPECT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::NoPreferredAssignment, server->assign_auxiliary_function(get_working_set(implement), FUNCTION_OBJECT_ID, get_working_set(inputUnit), INPUT_OBJECT_ID));
	ASSERT_TRUE(send_empty_preferred_assignment());
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(get_working_set(implement), FUNCTION_OBJECT_ID, get_working_set(inputUnit), INPUT_OBJECT_ID));
	ASSERT_TRUE(answer_assignment_of_the_input(assignmentCommand));
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->unassign_auxiliary_function(get_working_set(implement), FUNCTION_OBJECT_ID));
	ASSERT_TRUE(read_assignment_command(removal));
	receive_assignment_response(FUNCTION_OBJECT_ID);
	run_server_update();

	EXPECT_EQ(BOOLEAN_NON_LATCHING, assignmentCommand.at(9));
	EXPECT_EQ(0x1F, removal.at(9));
	ASSERT_EQ(2U, events.size());
	EXPECT_EQ(VirtualTerminalServer::AuxiliaryAssignmentEvent::Assigned, events.front().second);
	EXPECT_TRUE(events.front().first.isMadeByOperator);
	EXPECT_EQ(VirtualTerminalServer::AuxiliaryAssignmentEvent::Unassigned, events.back().second);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, RejectedAssignmentDisablesTheInput)
{
	CANMessageFrame enableCommand = {};
	CANMessageFrame disableCommand = {};
	std::vector<std::uint8_t> assignmentCommand;
	ASSERT_TRUE(start(0x59, 0xDD, 0xDE));
	ASSERT_TRUE(send_empty_preferred_assignment());
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(get_working_set(implement), FUNCTION_OBJECT_ID, get_working_set(inputUnit), INPUT_OBJECT_ID));
	ASSERT_TRUE(read_command(inputUnit, 0x25, enableCommand));
	receive_status_enable_response(INPUT_OBJECT_ID, true);
	ASSERT_TRUE(read_assignment_command(assignmentCommand));
	receive_assignment_response(FUNCTION_OBJECT_ID, 0x01);
	ASSERT_TRUE(read_command(inputUnit, 0x25, disableCommand));

	EXPECT_EQ(0x00, disableCommand.data[3]);
	EXPECT_TRUE(server->get_auxiliary_assignments().front().hasFailed);
	ASSERT_EQ(1U, events.size());
	EXPECT_EQ(VirtualTerminalServer::AuxiliaryAssignmentEvent::Rejected, events.front().second);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, UnansweredAssignmentIsSentThreeTimes)
{
	CANMessageFrame enableCommand = {};
	CANMessageFrame frame = {};
	std::uint_fast8_t requestsToSend = 0;
	ASSERT_TRUE(start(0x5A, 0xE0, 0xE1));
	ASSERT_TRUE(send_empty_preferred_assignment());
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(get_working_set(implement), FUNCTION_OBJECT_ID, get_working_set(inputUnit), INPUT_OBJECT_ID));
	ASSERT_TRUE(read_command(inputUnit, 0x25, enableCommand));
	receive_status_enable_response(INPUT_OBJECT_ID, true);
	testPlugin.clear_queue();
	advance_time(7000);
	while (testPlugin.read_frame(frame, 10))
	{
		if ((0xEC == get_pdu_format(frame)) && (0x10 == frame.data[0]) && (implement->get_address() == static_cast<std::uint8_t>(frame.identifier >> 8)))
		{
			requestsToSend++;
		}
	}

	EXPECT_EQ(3U, requestsToSend);
	EXPECT_TRUE(server->get_auxiliary_assignments().front().hasFailed);
	ASSERT_EQ(1U, events.size());
	EXPECT_EQ(VirtualTerminalServer::AuxiliaryAssignmentEvent::NotAvailable, events.front().second);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, InputUnitWithoutMaintenanceMessagesLosesItsAssignments)
{
	CANMessageFrame response = {};
	std::vector<std::uint8_t> assignmentCommand;
	std::vector<std::uint8_t> removal;
	ASSERT_TRUE(start(0x5B, 0xE2, 0xE3));
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_of_the_input(), response));
	ASSERT_TRUE(answer_assignment_of_the_input(assignmentCommand));
	events.clear();
	advance_time(400, false);
	const bool isReadyAfterSilence = get_working_set(inputUnit)->get_is_auxiliary_input_ready();
	ASSERT_TRUE(read_assignment_command(removal));

	EXPECT_FALSE(isReadyAfterSilence);
	// Not stored as preferred, as the input unit went away (ISO 11783-6 J.7.10)
	EXPECT_EQ(0x80 | 0x1F, removal.at(9));
	EXPECT_EQ(FUNCTION_OBJECT_ID, removal.at(12) | (removal.at(13) << 8));
	ASSERT_EQ(1U, events.size());
	EXPECT_EQ(VirtualTerminalServer::AuxiliaryAssignmentEvent::Removed, events.front().second);
	EXPECT_EQ(INPUT_OBJECT_ID, events.front().first.inputObjectID);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, DeletingTheObjectPoolOfTheInputUnitRemovesItsAssignments)
{
	CANMessageFrame response = {};
	CANMessageFrame deleted = {};
	std::vector<std::uint8_t> assignmentCommand;
	std::vector<std::uint8_t> removal;
	ASSERT_TRUE(start(0x5C, 0xE4, 0xE5));
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_of_the_input(), response));
	ASSERT_TRUE(answer_assignment_of_the_input(assignmentCommand));
	events.clear();
	testPlugin.clear_queue();
	receive_from_client(serverCF, inputUnit, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0xB2, deleted));
	ASSERT_TRUE(read_assignment_command(removal));

	EXPECT_EQ(0x80 | 0x1F, removal.at(9));
	ASSERT_EQ(1U, events.size());
	EXPECT_EQ(VirtualTerminalServer::AuxiliaryAssignmentEvent::Removed, events.front().second);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, ConflictingPreferredAssignmentIsRemoved)
{
	CANMessageFrame response = {};
	std::vector<std::uint8_t> removal;
	// A latching function and a non-latching input do not match (ISO 11783-6 J.5 step 6 I)
	ASSERT_TRUE(start(0x5D, 0xE6, 0xE7, { { FUNCTION_OBJECT_ID, BOOLEAN_LATCHING } }));
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_of_the_input(), response));
	ASSERT_TRUE(read_assignment_command(removal));
	receive_assignment_response(FUNCTION_OBJECT_ID);
	run_server_update();

	EXPECT_EQ(0x00, response.data[1]);
	EXPECT_EQ(0x80 | 0x1F, removal.at(9));
	ASSERT_EQ(1U, events.size());
	EXPECT_EQ(VirtualTerminalServer::AuxiliaryAssignmentEvent::Removed, events.front().second);
	EXPECT_EQ(get_working_set(inputUnit), events.front().first.inputWorkingSet);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, CheckAuxiliaryAssignmentAppliesTheAssignmentRules)
{
	using Result = VirtualTerminalServer::AuxiliaryAssignmentResult;
	ASSERT_TRUE(start(0x5E,
	                  0xE8,
	                  0xE9,
	                  { { 20, BOOLEAN_NON_LATCHING }, { 21, BOOLEAN_LATCHING }, { 22, BOOLEAN_NON_LATCHING | CRITICAL_CONTROL }, { 23, BOOLEAN_NON_LATCHING | ASSIGNMENT_RESTRICTION }, { 24, BOOLEAN_NON_LATCHING | SINGLE_ASSIGNMENT } },
	                  { { 10, BOOLEAN_NON_LATCHING }, { 11, BOOLEAN_NON_LATCHING | CRITICAL_CONTROL } }));
	ASSERT_TRUE(send_empty_preferred_assignment());
	const auto functions = get_working_set(implement);
	const auto inputs = get_working_set(inputUnit);

	EXPECT_EQ(Result::Allowed, server->check_auxiliary_assignment(functions, 20, inputs, 10));
	EXPECT_EQ(Result::InvalidFunction, server->check_auxiliary_assignment(functions, 0, inputs, 10));
	EXPECT_EQ(Result::InvalidInput, server->check_auxiliary_assignment(functions, 20, inputs, 0));
	EXPECT_EQ(Result::TypeMismatch, server->check_auxiliary_assignment(functions, 21, inputs, 10));
	EXPECT_EQ(Result::CriticalControl, server->check_auxiliary_assignment(functions, 22, inputs, 10));
	EXPECT_EQ(Result::Allowed, server->check_auxiliary_assignment(functions, 22, inputs, 11));
	EXPECT_EQ(Result::AssignmentRestriction, server->check_auxiliary_assignment(functions, 23, inputs, 10));
	ASSERT_EQ(Result::Allowed, server->assign_auxiliary_function(functions, 20, inputs, 10));
	EXPECT_EQ(Result::SingleAssignment, server->check_auxiliary_assignment(functions, 24, inputs, 10));
	EXPECT_EQ(Result::Allowed, server->check_auxiliary_assignment(functions, 24, inputs, 11));
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, LearnModeIsReportedInTheStatusMessage)
{
	using LearnModes = std::vector<bool>;
	ASSERT_TRUE(start(0x5F, 0xEA, 0xEB));
	// Start right after a cyclic message
	for (int i = 0; (i < 110) && learn_modes_in_status_messages(10).empty(); i++)
	{
	}
	EXPECT_EQ(LearnModes{}, learn_modes_in_status_messages(400));

	// Only update() sends it, as the application can turn learn mode on from another thread
	testPlugin.clear_queue();
	server->set_auxiliary_learn_mode(true);
	CANMessageFrame frame = {};
	EXPECT_FALSE(testPlugin.read_frame(frame, 10));
	EXPECT_EQ(LearnModes{ true }, learn_modes_in_status_messages(20));

	// At most five messages per second, so a fast change waits
	server->set_auxiliary_learn_mode(false);
	EXPECT_EQ(LearnModes{}, learn_modes_in_status_messages(180));
	EXPECT_EQ(LearnModes{ false }, learn_modes_in_status_messages(100));
	EXPECT_FALSE(server->get_auxiliary_learn_mode());

	// A change that is undone before it could be sent is not reported
	server->set_auxiliary_learn_mode(true);
	EXPECT_EQ(LearnModes{}, learn_modes_in_status_messages(50));
	server->set_auxiliary_learn_mode(false);
	EXPECT_EQ(LearnModes{}, learn_modes_in_status_messages(400));
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, ListenerCanTurnLearnModeOffAtTheFirstInput)
{
	std::size_t numberOfStatuses = 0;
	ASSERT_TRUE(start(0x72, 0xE6, 0xE7));
	auto statusHandle = server->get_on_auxiliary_input_status_event_dispatcher().add_listener([this, &numberOfStatuses](const VirtualTerminalServer::AuxiliaryInputStatus &) {
		numberOfStatuses++;
		server->set_auxiliary_learn_mode(false);
	});

	server->set_auxiliary_learn_mode(true);
	// Both wait for the same update()
	receive_from_client_without_processing(serverCF, inputUnit, { 0x26, 0x0A, 0x00, 0x01, 0x00, 0x01, 0x00, 0x03 });
	receive_from_client_without_processing(serverCF, inputUnit, { 0x26, 0x0A, 0x00, 0x00, 0x00, 0x01, 0x00, 0x03 });
	server->run_update();

	EXPECT_EQ(1U, numberOfStatuses);
}

TEST_F(VirtualTerminalServerMessagingTest, AuxiliaryCapabilitiesOfAVersion3WorkingSetMemberGoToItsMaster)
{
	std::uint8_t master = 0;
	std::uint8_t member = 0;
	std::uint8_t destination = 0;
	ASSERT_TRUE(read_response_destination_for_member(0x73, VirtualTerminalBase::VTVersion::Version5, 3, true, master, member, destination, nullptr, { 0x27, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	EXPECT_EQ(master, destination);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, InputStatusIsReportedInLearnMode)
{
	std::vector<VirtualTerminalServer::AuxiliaryInputStatus> statuses;
	ASSERT_TRUE(start(0x70, 0xEC, 0xED));
	auto statusHandle = server->get_on_auxiliary_input_status_event_dispatcher().add_listener([&statuses](const VirtualTerminalServer::AuxiliaryInputStatus &status) { statuses.push_back(status); });

	receive_from_client(serverCF, inputUnit, { 0x26, 0x0A, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00 });
	run_server_update();
	const auto statusesOutsideLearnMode = statuses.size();
	server->set_auxiliary_learn_mode(true);
	// An input the unit does not have is not reported
	receive_from_client(serverCF, inputUnit, { 0x26, 0x63, 0x00, 0x01, 0x00, 0x00, 0x00, 0x03 });
	receive_from_client(serverCF, inputUnit, { 0x26, 0x0A, 0x00, 0x34, 0x12, 0x78, 0x56, 0x03 });
	run_server_update();

	EXPECT_EQ(0U, statusesOutsideLearnMode);
	ASSERT_EQ(1U, statuses.size());
	EXPECT_EQ(get_working_set(inputUnit), statuses.front().inputWorkingSet);
	EXPECT_EQ(INPUT_OBJECT_ID, statuses.front().inputObjectID);
	EXPECT_EQ(0x1234, statuses.front().value1);
	EXPECT_EQ(0x5678, statuses.front().value2);
	EXPECT_TRUE(statuses.front().isActivated);
	EXPECT_FALSE(statuses.front().isLocked);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, AuxiliaryCapabilitiesListTheUnitsAndTheirSets)
{
	CANMessageFrame response = {};
	CANMessageFrame invalidTypeResponse = {};
	std::vector<std::uint8_t> assignmentCommand;
	std::vector<std::uint8_t> inputUnits;
	std::vector<std::uint8_t> functionUnits;
	ASSERT_TRUE(start(0x71, 0xEE, 0xEF, { { FUNCTION_OBJECT_ID, BOOLEAN_NON_LATCHING } }, { { INPUT_OBJECT_ID, BOOLEAN_NON_LATCHING }, { 11, BOOLEAN_NON_LATCHING }, { 12, BOOLEAN_NON_LATCHING | CRITICAL_CONTROL } }));
	server->version = VirtualTerminalBase::VTVersion::Version5;
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_of_the_input(), response));
	ASSERT_TRUE(answer_assignment_of_the_input(assignmentCommand));

	receive_from_client(serverCF, implement, { 0x27, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_TRUE(read_tp_from_server(testPlugin, serverCF, implement, inputUnits));
	receive_from_client(serverCF, implement, { 0x27, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_TRUE(read_tp_from_server(testPlugin, serverCF, implement, functionUnits));
	testPlugin.clear_queue();
	receive_from_client(serverCF, implement, { 0x27, 0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x27, invalidTypeResponse));

	// One input unit with an assigned input, an unassigned one and an unassigned critical one
	const std::vector<std::uint8_t> expectedSets = { 3, 1, BOOLEAN_NON_LATCHING, 0x02, 1, BOOLEAN_NON_LATCHING, 0x00, 1, BOOLEAN_NON_LATCHING | CRITICAL_CONTROL, 0x00 };
	ASSERT_EQ(20U, inputUnits.size());
	EXPECT_EQ(0x27, inputUnits[0]);
	EXPECT_EQ(1U, inputUnits[1]);
	for (std::uint8_t i = 0; i < 8; i++)
	{
		EXPECT_EQ(static_cast<std::uint8_t>(inputUnit->get_NAME().get_full_name() >> (8 * i)), inputUnits[2 + i]);
	}
	EXPECT_EQ(expectedSets, std::vector<std::uint8_t>(inputUnits.begin() + 10, inputUnits.begin() + 20));

	// One function unit with its one assigned function
	ASSERT_EQ(14U, functionUnits.size());
	EXPECT_EQ(1U, functionUnits[1]);
	EXPECT_EQ(static_cast<std::uint8_t>(implement->get_NAME().get_full_name()), functionUnits[2]);
	EXPECT_EQ(1U, functionUnits[10]);
	EXPECT_EQ(1U, functionUnits[11]);
	EXPECT_EQ(BOOLEAN_NON_LATCHING, functionUnits[12]);
	EXPECT_EQ(0x03, functionUnits[13]);

	EXPECT_EQ(0x00, invalidTypeResponse.data[1]);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, MovedFunctionGivesUpItsInputBeforeAnotherFunctionGetsIt)
{
	std::vector<std::uint8_t> assignmentCommand;
	ASSERT_TRUE(start(0x60,
	                  0xEB,
	                  0xEC,
	                  { { FUNCTION_OBJECT_ID, BOOLEAN_NON_LATCHING | SINGLE_ASSIGNMENT }, { OTHER_FUNCTION_OBJECT_ID, BOOLEAN_NON_LATCHING | SINGLE_ASSIGNMENT } },
	                  { { INPUT_OBJECT_ID, BOOLEAN_NON_LATCHING }, { OTHER_INPUT_OBJECT_ID, BOOLEAN_NON_LATCHING } }));
	ASSERT_TRUE(send_empty_preferred_assignment());
	const auto functions = get_working_set(implement);
	const auto inputs = get_working_set(inputUnit);
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(functions, FUNCTION_OBJECT_ID, inputs, INPUT_OBJECT_ID));
	ASSERT_TRUE(answer_assignment_of_the_input(assignmentCommand));
	events.clear();

	// The operator moves the function to the other input and gives its input to the other function
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(functions, FUNCTION_OBJECT_ID, inputs, OTHER_INPUT_OBJECT_ID));
	expect_input_given_up_before_other_function_gets_it(functions, inputs);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, FunctionChangedTwiceStillGivesUpItsInput)
{
	ASSERT_TRUE(start(0x74,
	                  0xF4,
	                  0xF5,
	                  { { FUNCTION_OBJECT_ID, BOOLEAN_NON_LATCHING | SINGLE_ASSIGNMENT }, { OTHER_FUNCTION_OBJECT_ID, BOOLEAN_NON_LATCHING | SINGLE_ASSIGNMENT } },
	                  { { INPUT_OBJECT_ID, BOOLEAN_NON_LATCHING }, { OTHER_INPUT_OBJECT_ID, BOOLEAN_NON_LATCHING } }));
	ASSERT_TRUE(send_empty_preferred_assignment());
	const auto functions = get_working_set(implement);
	const auto inputs = get_working_set(inputUnit);
	std::vector<std::uint8_t> assignmentCommand;
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(functions, FUNCTION_OBJECT_ID, inputs, INPUT_OBJECT_ID));
	ASSERT_TRUE(answer_assignment_of_the_input(assignmentCommand));
	events.clear();

	// The operator selects the same input again, then the other one, before the next command goes out
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(functions, FUNCTION_OBJECT_ID, inputs, INPUT_OBJECT_ID));
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(functions, FUNCTION_OBJECT_ID, inputs, OTHER_INPUT_OBJECT_ID));
	expect_input_given_up_before_other_function_gets_it(functions, inputs);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, FunctionMovedBackAndAgainStillGivesUpItsInput)
{
	ASSERT_TRUE(start(0x75,
	                  0xF6,
	                  0xF7,
	                  { { FUNCTION_OBJECT_ID, BOOLEAN_NON_LATCHING | SINGLE_ASSIGNMENT }, { OTHER_FUNCTION_OBJECT_ID, BOOLEAN_NON_LATCHING | SINGLE_ASSIGNMENT } },
	                  { { INPUT_OBJECT_ID, BOOLEAN_NON_LATCHING }, { OTHER_INPUT_OBJECT_ID, BOOLEAN_NON_LATCHING } }));
	ASSERT_TRUE(send_empty_preferred_assignment());
	const auto functions = get_working_set(implement);
	const auto inputs = get_working_set(inputUnit);
	std::vector<std::uint8_t> assignmentCommand;
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(functions, FUNCTION_OBJECT_ID, inputs, INPUT_OBJECT_ID));
	ASSERT_TRUE(answer_assignment_of_the_input(assignmentCommand));
	events.clear();

	// The operator moves the function away, back and away again before the next command goes out
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(functions, FUNCTION_OBJECT_ID, inputs, OTHER_INPUT_OBJECT_ID));
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(functions, FUNCTION_OBJECT_ID, inputs, INPUT_OBJECT_ID));
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(functions, FUNCTION_OBJECT_ID, inputs, OTHER_INPUT_OBJECT_ID));
	expect_input_given_up_before_other_function_gets_it(functions, inputs);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, PreferredAssignmentCanSwapTheInputsOfTwoSingleAssignmentFunctions)
{
	CANMessageFrame response = {};
	std::vector<std::vector<std::uint8_t>> commands(4);
	ASSERT_TRUE(start(0x61,
	                  0xED,
	                  0xEE,
	                  { { FUNCTION_OBJECT_ID, BOOLEAN_NON_LATCHING | SINGLE_ASSIGNMENT }, { OTHER_FUNCTION_OBJECT_ID, BOOLEAN_NON_LATCHING | SINGLE_ASSIGNMENT } },
	                  { { INPUT_OBJECT_ID, BOOLEAN_NON_LATCHING }, { OTHER_INPUT_OBJECT_ID, BOOLEAN_NON_LATCHING } }));
	const auto inputUnitName = inputUnit->get_NAME().get_full_name();
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_command(inputUnitName, MODEL_IDENTIFICATION_CODE, { { FUNCTION_OBJECT_ID, INPUT_OBJECT_ID }, { OTHER_FUNCTION_OBJECT_ID, OTHER_INPUT_OBJECT_ID } }), response));
	run_server_update();
	receive_status_enable_response(INPUT_OBJECT_ID, true);
	receive_status_enable_response(OTHER_INPUT_OBJECT_ID, true);
	for (std::size_t i = 0; i < 2; i++)
	{
		std::vector<std::uint8_t> assignmentCommand;
		ASSERT_TRUE(read_assignment_command(assignmentCommand));
		receive_assignment_response(static_cast<std::uint16_t>(assignmentCommand.at(12) | (assignmentCommand.at(13) << 8)));
	}
	events.clear();

	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_command(inputUnitName, MODEL_IDENTIFICATION_CODE, { { FUNCTION_OBJECT_ID, OTHER_INPUT_OBJECT_ID }, { OTHER_FUNCTION_OBJECT_ID, INPUT_OBJECT_ID } }), response));
	for (auto &command : commands)
	{
		ASSERT_TRUE(read_assignment_command(command));
		receive_assignment_response(static_cast<std::uint16_t>(command.at(12) | (command.at(13) << 8)));
	}
	run_server_update();

	// The old assignments that the command replaces are no conflict (ISO 11783-6 J.5 step 6)
	EXPECT_EQ(0x00, response.data[1]);
	for (const auto &event : events)
	{
		EXPECT_NE(VirtualTerminalServer::AuxiliaryAssignmentEvent::Removed, event.second);
	}
	// Both functions give up their inputs before either gets the other one (ISO 11783-6 J.7.5)
	EXPECT_EQ(0x1F, commands.at(0).at(9) & 0x1F);
	EXPECT_EQ(0x1F, commands.at(1).at(9) & 0x1F);
	EXPECT_NE(commands.at(0).at(12), commands.at(1).at(12));
	for (std::size_t i = 2; i < commands.size(); i++)
	{
		const std::uint16_t functionObjectID = static_cast<std::uint16_t>(commands.at(i).at(12) | (commands.at(i).at(13) << 8));
		const std::uint16_t inputObjectID = static_cast<std::uint16_t>(commands.at(i).at(10) | (commands.at(i).at(11) << 8));
		EXPECT_EQ(FUNCTION_OBJECT_ID == functionObjectID ? OTHER_INPUT_OBJECT_ID : INPUT_OBJECT_ID, inputObjectID);
	}
	for (const auto &assignment : server->get_auxiliary_assignments())
	{
		EXPECT_EQ(FUNCTION_OBJECT_ID == assignment.functionObjectID ? OTHER_INPUT_OBJECT_ID : INPUT_OBJECT_ID, assignment.inputObjectID);
		EXPECT_TRUE(assignment.isAcknowledged);
		EXPECT_FALSE(assignment.hasFailed);
	}
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, UnansweredAssignmentDisablesTheInput)
{
	CANMessageFrame enableCommand = {};
	CANMessageFrame frame = {};
	bool isDisabled = false;
	ASSERT_TRUE(start(0x62, 0xEF, 0xF0));
	ASSERT_TRUE(send_empty_preferred_assignment());
	ASSERT_EQ(VirtualTerminalServer::AuxiliaryAssignmentResult::Allowed, server->assign_auxiliary_function(get_working_set(implement), FUNCTION_OBJECT_ID, get_working_set(inputUnit), INPUT_OBJECT_ID));
	ASSERT_TRUE(read_command(inputUnit, 0x25, enableCommand));
	receive_status_enable_response(INPUT_OBJECT_ID, true);
	testPlugin.clear_queue();
	advance_time(7000);
	while (testPlugin.read_frame(frame, 10))
	{
		isDisabled = isDisabled ||
		  ((0xE6 == get_pdu_format(frame)) && (inputUnit->get_address() == static_cast<std::uint8_t>(frame.identifier >> 8)) && (0x25 == frame.data[0]) && (0x00 == frame.data[3]));
	}

	// As for a rejected assignment, the input of a function that is not available is disabled (ISO 11783-6 J.6 rule 9)
	EXPECT_TRUE(server->get_auxiliary_assignments().front().hasFailed);
	EXPECT_TRUE(isDisabled);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, SilentInputUnitWithoutAssignmentsIsNoLongerReady)
{
	CANMessageFrame response = {};
	ASSERT_TRUE(start(0x63, 0xF1, 0xF2));
	ASSERT_TRUE(get_working_set(inputUnit)->get_is_auxiliary_input_ready());
	advance_time(400, false);
	const bool isReadyAfterSilence = get_working_set(inputUnit)->get_is_auxiliary_input_ready();
	// A Preferred Assignment to its inputs is not accepted until it reports Ready again (ISO 11783-6 J.7.10)
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_of_the_input(), response));

	EXPECT_FALSE(isReadyAfterSilence);
	EXPECT_NE(0x00, response.data[1]);
	EXPECT_TRUE(server->get_auxiliary_assignments().empty() || (nullptr == server->get_auxiliary_assignments().front().inputWorkingSet));
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, PreferredAssignmentAcceptedByTheApplicationIsStored)
{
	CANMessageFrame response = {};
	ASSERT_TRUE(start(0x72, 0xF0, 0xF1));
	// The default check would reject an input unit that is not on the network, the application's check accepts it
	server->preferredAssignmentIsChecked = true;
	server->preferredAssignmentErrorBitfield = 0;
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_command(0xA00081000000ABCDULL, MODEL_IDENTIFICATION_CODE, { { FUNCTION_OBJECT_ID, INPUT_OBJECT_ID } }), response));

	EXPECT_EQ(0x00, response.data[1]);
	const auto implementWorkingSet = get_working_set(implement);
	ASSERT_NE(nullptr, implementWorkingSet);
	EXPECT_TRUE(implementWorkingSet->get_was_preferred_assignment_received());
	const auto assignments = implementWorkingSet->get_preferred_auxiliary_assignments();
	ASSERT_EQ(1U, assignments.size());
	EXPECT_EQ(0xA00081000000ABCDULL, assignments.front().inputUnitName);
	EXPECT_EQ(FUNCTION_OBJECT_ID, assignments.front().functionObjectID);
	EXPECT_EQ(INPUT_OBJECT_ID, assignments.front().inputObjectID);
}

TEST_F(VirtualTerminalServerAuxiliaryControlTest, PreferredAssignmentRejectedByTheApplicationIsNotStored)
{
	CANMessageFrame response = {};
	ASSERT_TRUE(start(0x73, 0xF2, 0xF3));
	// The default check would accept this command, the application's check rejects it
	server->preferredAssignmentIsChecked = true;
	server->preferredAssignmentErrorBitfield = static_cast<std::uint8_t>(1 << static_cast<std::uint8_t>(DerivedTestVTServer::PreferredAssignmentErrorBit::InputObjectIDNotValid));
	server->preferredAssignmentFaultyFunctionObjectID = FUNCTION_OBJECT_ID;
	ASSERT_TRUE(send_preferred_assignment(preferred_assignment_of_the_input(), response));

	EXPECT_EQ(0x04, response.data[1]);
	EXPECT_FALSE(get_working_set(implement)->get_was_preferred_assignment_received());
	EXPECT_TRUE(server->get_auxiliary_assignments().empty());
}

#ifndef DISABLE_CAN_STACK_LOGGER

class VTServerCapturingLogger : public CANStackLogger
{
public:
	explicit VTServerCapturingLogger(CANStackLogger *sinkToRestore) :
	  previousSink(sinkToRestore),
	  previousLevel(get_log_level())
	{
		set_log_level(LoggingLevel::Debug);
		set_can_stack_logger_sink(this);
	}
	~VTServerCapturingLogger() override
	{
		set_can_stack_logger_sink(previousSink);
		set_log_level(previousLevel);
	}
	void sink_CAN_stack_log(LoggingLevel, const std::string &text) override
	{
		logs.push_back(text);
	}
	std::vector<std::string> logs;

private:
	CANStackLogger *previousSink;
	LoggingLevel previousLevel;
};

class VirtualTerminalStringLoggingTest : public VirtualTerminalServerMessagingTest
  , public ::testing::WithParamInterface<VirtualTerminalObjectType>
{
};

TEST_P(VirtualTerminalStringLoggingTest, ChangedValuesPreserveBytesAndLogEscapedValues)
{
	const std::vector<std::pair<std::string, std::string>> payloads = {
		{ "ASCII", "ASCII" },
		{ std::string("\xDCzem", 4), "\\xDCzem" },
		{ std::string("\xFF\xFE\xDC\0z\0", 6), "\\xFF\\xFE\\xDC\\x00z\\x00" },
		{ "", "" },
		{ "%s%s%s%s%s%s%s%s%s%s%s%s", "%s%s%s%s%s%s%s%s%s%s%s%s" },
		{ "\\xDC", "\\\\xDC" },
		{ std::string("\x1F !~\x7F\x80", 6), "\\x1F !~\\x7F\\x80" }
	};
	for (const auto &testCase : payloads)
	{
		const auto &payload = testCase.first;
		SCOPED_TRACE(testCase.second);
		auto serverCF = test_helpers::create_mock_internal_control_function(0x80);
		auto clientCF = test_helpers::create_mock_control_function(0x81);
		DerivedTestVTServer server(serverCF);
		auto workingSet = std::make_shared<TestWorkingSet>(clientCF);
		std::shared_ptr<VTObject> object;
		const auto objectLength = std::max<std::size_t>(8, payload.size());
		if (VirtualTerminalObjectType::StringVariable == GetParam())
		{
			auto stringObject = std::make_shared<StringVariable>();
			stringObject->set_value(std::string(objectLength, ' '));
			object = stringObject;
		}
		else if (VirtualTerminalObjectType::OutputString == GetParam())
		{
			auto stringObject = std::make_shared<OutputString>();
			stringObject->set_value(std::string(objectLength, ' '));
			object = stringObject;
		}
		else
		{
			auto stringObject = std::make_shared<InputString>();
			stringObject->set_value(std::string(objectLength, ' '));
			object = stringObject;
		}
		object->set_id(0x1234);
		ASSERT_TRUE(workingSet->add_object(object));
		auto macro = std::make_shared<Macro>();
		macro->set_id(0x5678);
		std::vector<std::uint8_t> command = { static_cast<std::uint8_t>(Macro::Command::ChangeStringValue), 0x34, 0x12, static_cast<std::uint8_t>(payload.size()), 0 };
		command.insert(command.end(), payload.begin(), payload.end());
		command.resize(std::max<std::size_t>(8, command.size()), 0xFF);
		ASSERT_TRUE(macro->add_command_packet(command));
		ASSERT_TRUE(workingSet->add_object(macro));
		server.add_managed_working_set(workingSet);
		VTServerCapturingLogger logger(&discardingLogger);
		EXPECT_TRUE(server.execute_macro_for_test(macro->get_id(), workingSet));
		std::string expectedValue = payload;
		const bool wideString = (payload.size() >= 2) && (static_cast<unsigned char>(payload[0]) == 0xFF) && (static_cast<unsigned char>(payload[1]) == 0xFE);
		std::string escapedPadding;
		while (expectedValue.size() < objectLength)
		{
			if (wideString && (1 == (expectedValue.size() % 2)))
			{
				expectedValue.push_back('\0');
				escapedPadding += "\\x00";
			}
			else
			{
				expectedValue.push_back(' ');
				escapedPadding += ' ';
			}
		}
		if (VirtualTerminalObjectType::StringVariable == GetParam())
		{
			EXPECT_EQ(expectedValue, std::static_pointer_cast<StringVariable>(object)->get_value());
		}
		else if (VirtualTerminalObjectType::OutputString == GetParam())
		{
			EXPECT_EQ(expectedValue, std::static_pointer_cast<OutputString>(object)->get_value());
		}
		else
		{
			EXPECT_EQ(expectedValue, std::static_pointer_cast<InputString>(object)->get_value());
		}
		const auto expectedLog = "[VT Server]: Client 129 change string value command for object 4660. Value: " + testCase.second + escapedPadding;
		EXPECT_NE(logger.logs.end(), std::find(logger.logs.begin(), logger.logs.end(), expectedLog));
	}
}

INSTANTIATE_TEST_SUITE_P(StringObjects, VirtualTerminalStringLoggingTest, ::testing::Values(VirtualTerminalObjectType::StringVariable, VirtualTerminalObjectType::OutputString, VirtualTerminalObjectType::InputString));

TEST_F(VirtualTerminalServerMessagingTest, TruncatedInputWarnsWithEscapedValue)
{
	VTServerCapturingLogger logger(&discardingLogger);
	auto serverCF = test_helpers::create_mock_internal_control_function(0x80);
	auto clientCF = test_helpers::create_mock_control_function(0x81);
	DerivedTestVTServer server(serverCF);
	std::string value;
	std::string escapedValue;
	for (std::size_t i = 0; i < 44; ++i)
	{
		value += std::string("A%\\\0\xDC\n", 6);
		escapedValue += "A%\\\\\\x00\\xDC\\x0A";
	}
	// The warning is logged before transport; this test does not require a successful send.
	static_cast<void>(server.send_change_string_value_message(0x1234, value, clientCF));
	const std::string expectedLog = "[VT Server] Truncated user input string value to the maximum of 255. The string was: " + escapedValue;
	EXPECT_NE(logger.logs.end(), std::find(logger.logs.begin(), logger.logs.end(), expectedLog));
}

#endif // DISABLE_CAN_STACK_LOGGER

TEST_F(VirtualTerminalServerMessagingTest, MacroExecutesLongMacro)
{
	auto serverControlFunction = test_helpers::create_mock_internal_control_function(0x80);
	auto clientControlFunction = test_helpers::create_mock_control_function(0x81);
	DerivedTestVTServer server(serverControlFunction);
	auto workingSet = std::make_shared<TestWorkingSet>(clientControlFunction);

	auto stringVariable = std::make_shared<StringVariable>();
	stringVariable->set_id(0x1234);
	stringVariable->set_value("Open-Agriculture");
	ASSERT_TRUE(workingSet->add_object(stringVariable));

	auto macro = std::make_shared<Macro>();
	macro->set_id(0x5678);
	const std::string text = "Success         ";
	std::vector<std::uint8_t> packet = { static_cast<std::uint8_t>(isobus::Macro::Command::ChangeStringValue), 0x34, 0x12, 0x10, 0x00 };
	packet.insert(packet.end(), text.begin(), text.end());
	ASSERT_TRUE(macro->add_command_packet(packet));
	ASSERT_TRUE(workingSet->add_object(macro));
	server.add_managed_working_set(workingSet);

	EXPECT_TRUE(server.execute_macro_for_test(macro->get_id(), workingSet));
	EXPECT_EQ(text, stringVariable->get_value());
}

TEST_F(VirtualTerminalServerMessagingTest, MacroBlanksAStringWithAnEmptyChangeStringValue)
{
	auto serverControlFunction = test_helpers::create_mock_internal_control_function(0x80);
	auto clientControlFunction = test_helpers::create_mock_control_function(0x81);
	DerivedTestVTServer server(serverControlFunction);
	auto workingSet = std::make_shared<TestWorkingSet>(clientControlFunction);

	// String Variable 0x1234 holding "OK", then Macro 5 holding a Change String Value of 0 bytes, padded with 0xFF to 8 bytes
	workingSet->add_iop_raw_data({ 0x34, 0x12, static_cast<std::uint8_t>(VirtualTerminalObjectType::StringVariable), 0x02, 0x00, 'O', 'K', 0x05, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Macro), 0x08, 0x00, static_cast<std::uint8_t>(Macro::Command::ChangeStringValue), 0x34, 0x12, 0x00, 0x00, 0xFF, 0xFF, 0xFF });
	workingSet->start_parsing_thread();
	workingSet->join_parsing_thread();
	server.add_managed_working_set(workingSet);

	EXPECT_TRUE(server.execute_macro_for_test(5, workingSet));
	EXPECT_EQ("  ", std::static_pointer_cast<StringVariable>(workingSet->get_object_by_id(0x1234))->get_value());
}

TEST_F(VirtualTerminalServerBusTest, UnsupportedCommandRunByAMacroIsNotAnsweredWithUnsupportedVTFunction)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;

	auto workingSet = std::make_shared<TestWorkingSet>(client);
	// Macro 5 holding a Lock/Unlock Mask, which the server has no handler for
	workingSet->add_iop_raw_data({ 0x05, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Macro), 0x08, 0x00, static_cast<std::uint8_t>(Macro::Command::LockUnlockMask), 0x00, 0xFF, 0xFF, 0x00, 0x00, 0xFF, 0xFF });
	workingSet->start_parsing_thread();
	workingSet->join_parsing_thread();
	server->add_managed_working_set(workingSet);

	CANMessageFrame response = {};
	const bool ran = server->execute_macro_for_test(5, workingSet);
	const bool answered = poll_for_response(*server, testPlugin, 0xFD, response);

	EXPECT_TRUE(ran);
	EXPECT_FALSE(answered);
}

TEST_F(VirtualTerminalServerBusTest, MaintenanceQueuedDuringAStallKeepsTheWorkingSet)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	time_source.simulate_delay_ms(2900);
	receive_from_client_without_processing(internalECU, client, { 0xFF, 0x00, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	time_source.simulate_delay_ms(600);
	server->run_update();

	EXPECT_TRUE(server->shutdownReasons.empty());
	EXPECT_TRUE(is_managed(internalECU, client, testPlugin));
}

TEST_F(VirtualTerminalServerBusTest, MaintenanceQueuedBeforeAStallTimesOut)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	receive_from_client_without_processing(internalECU, client, { 0xFF, 0x00, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	time_source.simulate_delay_ms(5000);
	server->run_update();

	ASSERT_EQ(1U, server->shutdownReasons.size());
	EXPECT_EQ(VirtualTerminalServer::UnexpectedShutdownReason::MaintenanceTimeout, server->shutdownReasons.front());
}

TEST_F(VirtualTerminalServerBusTest, MaintenanceQueuedDuringAStallInsideUpdateKeepsTheWorkingSet)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	// The maintenance message arrives while a hook inside update() stalls, after update() drained the queue
	server->onObjectPoolDeleted = [&](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) {
		time_source.simulate_delay_ms(2900);
		receive_from_client_without_processing(internalECU, client, { 0xFF, 0x00, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		time_source.simulate_delay_ms(600);
	};
	receive_from_client_without_processing(internalECU, client, { 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	server->run_update();
	server->run_update();

	EXPECT_TRUE(server->shutdownReasons.empty());
	EXPECT_TRUE(is_managed(internalECU, client, testPlugin));
}

TEST_F(VirtualTerminalServerBusTest, MessagesCanBeStoredFromAnotherThreadWhileUpdating)
{
	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();

	const CANIdentifier identifier(CANIdentifier::Type::Extended,
	                               static_cast<std::uint32_t>(CANLibParameterGroupNumber::ECUtoVirtualTerminal),
	                               CANIdentifier::CANPriority::PriorityLowest7,
	                               internalECU->get_address(),
	                               client->get_address());
	const CANMessage message(CANMessage::Type::Receive,
	                         identifier,
	                         { 0xC0, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF },
	                         client,
	                         internalECU,
	                         0);
	std::atomic<bool> done = { false };

	std::thread receiver([&]() {
		for (std::uint32_t i = 0; i < 1000; i++)
		{
			DerivedTestVTServer::store_rx_message(message, server.get());
		}
		done = true;
	});

	while (!done)
	{
		server->run_update();
	}
	receiver.join();
	server->run_update();

	EXPECT_TRUE(is_managed(internalECU, client, testPlugin));
}

/// @brief A server that runs macro 1 of another working set the first time it is told to set the audio volume
class NestingTestVTServer : public DerivedTestVTServer
{
public:
	using DerivedTestVTServer::DerivedTestVTServer;

	void set_audio_volume(std::uint8_t, std::shared_ptr<ControlFunction>) override
	{
		auto workingSet = otherWorkingSet;
		otherWorkingSet = nullptr;
		if (nullptr != workingSet)
		{
			nestedMacroRan = execute_macro_for_test(1, workingSet);
		}
	}

	std::shared_ptr<VirtualTerminalServerManagedWorkingSet> otherWorkingSet;
	bool nestedMacroRan = false;
};

TEST_F(VirtualTerminalServerMessagingTest, EqualMacroIDsInOtherWorkingSetsAreNotCircular)
{
	auto serverControlFunction = test_helpers::create_mock_internal_control_function(0x80);
	NestingTestVTServer server(serverControlFunction);
	auto workingSetA = std::make_shared<TestWorkingSet>(test_helpers::create_mock_control_function(0x81));
	auto workingSetB = std::make_shared<TestWorkingSet>(test_helpers::create_mock_control_function(0x82));

	for (const auto &workingSet : { workingSetA, workingSetB })
	{
		auto macro = std::make_shared<Macro>();
		macro->set_id(1);
		ASSERT_TRUE(macro->add_command_packet({ static_cast<std::uint8_t>(Macro::Command::SetAudioVolume), 50, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
		ASSERT_TRUE(workingSet->add_object(macro));
		server.add_managed_working_set(workingSet);
	}
	server.otherWorkingSet = workingSetB;

	// Macro 1 of A sets the volume, which runs macro 1 of B while A's is still running
	EXPECT_TRUE(server.execute_macro_for_test(1, workingSetA));
	EXPECT_TRUE(server.nestedMacroRan);
}

TEST_F(VirtualTerminalServerBusTest, AudioCommandsAreForwardedToTheApplication)
{
	CANMessageFrame audioSignalResponse = {};
	CANMessageFrame audioVolumeResponse = {};

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	// 3 activations of 880 Hz, 200 ms on and 100 ms off
	const bool audioSignalAnswered = send_and_poll({ 0xA3, 0x03, 0x70, 0x03, 0xC8, 0x00, 0x64, 0x00 }, audioSignalResponse);
	const bool audioVolumeAnswered = send_and_poll({ 0xA4, 0x4B, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, audioVolumeResponse);
	receive_from_client(internalECU, client, { 0xA4, 0xFA, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	ASSERT_EQ(1U, server->audioSignals.size());
	EXPECT_EQ(3, server->audioSignals.front()[0]);
	EXPECT_EQ(880, server->audioSignals.front()[1]);
	EXPECT_EQ(200, server->audioSignals.front()[2]);
	EXPECT_EQ(100, server->audioSignals.front()[3]);
	EXPECT_EQ(client, server->audioSignalSources.front());
	ASSERT_EQ(2U, server->audioVolumes.size());
	EXPECT_EQ(75, server->audioVolumes.front());
	EXPECT_EQ(100, server->audioVolumes.back());
	EXPECT_EQ(client, server->audioVolumeSources.front());
	ASSERT_TRUE(audioSignalAnswered);
	EXPECT_EQ(0x00, audioSignalResponse.data[1]);
	ASSERT_TRUE(audioVolumeAnswered);
}

TEST_F(VirtualTerminalServerBusTest, BusyAudioDeviceAnswersControlAudioSignalWithBusy)
{
	CANMessageFrame response = {};

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	server->audioDeviceBusy = true;
	ASSERT_TRUE(send_and_poll({ 0xA3, 0x01, 0x2C, 0x01, 0xE8, 0x03, 0x00, 0x00 }, response));
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xA3, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));
	EXPECT_TRUE(server->audioSignals.empty());

	server->audioDeviceBusy = false;
	ASSERT_TRUE(send_and_poll({ 0xA3, 0x01, 0x2C, 0x01, 0xE8, 0x03, 0x00, 0x00 }, response));
	EXPECT_EQ(0x00, response.data[1]);
	EXPECT_EQ(1U, server->audioSignals.size());
}

TEST_F(VirtualTerminalServerBusTest, ControlAudioSignalTerminationIsNotSentBeforeVersion4)
{
	CANMessageFrame frame = {};

	server->version = VirtualTerminalBase::VTVersion::Version3;
	testPlugin.clear_queue();
	EXPECT_FALSE(server->send_control_audio_signal_termination(client));
	EXPECT_FALSE(poll_for_response(*server, testPlugin, 0x0A, frame));
}

TEST_F(VirtualTerminalServerBusTest, ControlAudioSignalTerminationIsSentToTheClient)
{
	CANMessageFrame frame = {};

	server->version = VirtualTerminalBase::VTVersion::Version4;
	testPlugin.clear_queue();
	ASSERT_TRUE(server->send_control_audio_signal_termination(client));
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x0A, frame));
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x0A, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(frame));
	EXPECT_EQ(client->get_address(), static_cast<std::uint8_t>((frame.identifier >> 8) & 0xFF)); // Destination specific
}

TEST_F(VirtualTerminalServerBusTest, ScreenCaptureIsAnsweredNotEnabledByDefault)
{
	server->version = VirtualTerminalBase::VTVersion::Version6;

	CANMessageFrame response = {};

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x06, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	ASSERT_TRUE(send_and_poll({ 0xC6, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response));
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xC6, 0x00, 0x01, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));

	ASSERT_TRUE(send_and_poll({ 0xC6, 0xF0, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response));
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xC6, 0xF0, 0x01, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));
}

TEST_F(VirtualTerminalServerBusTest, ScreenCaptureResponseKeepsProprietaryErrorBytes)
{
	const std::vector<std::vector<std::uint8_t>> expectedPayloads = {
		{ 0xC6, 0x00, 0x01, 0x00, 0x34, 0x12, 0xFF, 0xFF },
		{ 0xC6, 0x00, 0x01, 0x20, 0xFF, 0xFF, 0xFF, 0xFF },
		{ 0xC6, 0xF0, 0x01, 0x04, 0x34, 0x12, 0xFF, 0xFF },
		{ 0xC6, 0x00, 0xF0, 0x08, 0x34, 0x12, 0xFF, 0xFF }
	};

	for (const auto &expected : expectedPayloads)
	{
		CANMessageFrame frame = {};

		ASSERT_TRUE(server->send_capture_screen_response(expected[1], expected[2], expected[3], 0x1234, client));
		ASSERT_TRUE(poll_for_response(*server, testPlugin, 0xC6, frame));
		EXPECT_EQ(expected, payload_of(frame));
	}
}

/// @brief A working set with Animation 50 (items 5 output rectangles 51 to 55, sequence 1 to 3, 200 ms) in Container 60 on Data Mask 1000
class VirtualTerminalServerAnimationTest : public VirtualTerminalServerBusTest
{
protected:
	static constexpr std::uint8_t LOOP = 0x01;
	static constexpr std::uint8_t RESET_TO_FIRST = 0x02;
	static constexpr std::uint8_t DEFAULT_OBJECT = 0x04;
	static constexpr std::uint8_t BLANK = 0x06;

	static std::vector<std::uint8_t> create_pool(std::uint8_t options, std::uint8_t value = 1, bool enabled = true, bool hidden = false)
	{
		// Working Set 0 with Data Mask 1000, which shows Container 60
		std::vector<std::uint8_t> pool = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00 };
		pool.insert(pool.end(), { 0xE8, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00 });
		pool.insert(pool.end(), { 0x3C, 0x00, 0x03, 0x64, 0x00, 0x64, 0x00, static_cast<std::uint8_t>(hidden), 0x01, 0x00, 0x32, 0x00, 0x00, 0x00, 0x00, 0x00 });
		// Animation 50, default child 4, On Change Value runs Macro 56
		pool.insert(pool.end(), { 0x32, 0x00, 0x2C, 0x0A, 0x00, 0x0B, 0x00, 0xC8, 0x00, value, static_cast<std::uint8_t>(enabled), 0x01, 0x03, 0x04, options, 0x05, 0x01 });
		for (std::uint8_t i = 0; i < 5; i++)
		{
			pool.insert(pool.end(), { static_cast<std::uint8_t>(51 + i), 0x00, i, 0x00, 0xFF, 0xFF });
		}
		pool.insert(pool.end(), { static_cast<std::uint8_t>(EventID::OnChangeValue), 0x38 });
		for (std::uint8_t i = 0; i < 5; i++)
		{
			pool.insert(pool.end(), { static_cast<std::uint8_t>(51 + i), 0x00, 0x0E, 0xFF, 0xFF, 0x05, 0x00, 0x05, 0x00, 0x00, 0xFF, 0xFF, 0x00 });
		}
		// Macro 56 changes the size of Output Rectangle 51 to 7x8
		pool.insert(pool.end(), { 0x38, 0x00, 0x1C, 0x08, 0x00, 0xA6, 0x33, 0x00, 0x07, 0x00, 0x08, 0x00, 0xFF });
		return pool;
	}

	void upload(std::uint8_t options, std::uint8_t value = 1, bool enabled = true, bool hidden = false)
	{
		ASSERT_TRUE(upload_pool(create_pool(options, value, enabled, hidden)));
		animation = std::static_pointer_cast<Animation>(object(50));
		ASSERT_NE(nullptr, animation);
		server->get_on_repaint_event_dispatcher().add_listener([this](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) { repaints++; });
		run_for(20); // Starts the timer
		repaints = 0;
	}

	std::shared_ptr<VTObject> object(std::uint16_t id) const
	{
		return server->managedWorkingSetList.front()->get_object_by_id(id);
	}

	void run_for(std::uint32_t time_ms)
	{
		for (std::uint32_t elapsed_ms = 0; elapsed_ms < time_ms; elapsed_ms += 20)
		{
			time_source.simulate_delay_ms(20);
			server->run_update();
		}
	}

	/// @brief Returns the value after each of the next intervals
	std::vector<int> values_after_steps(std::size_t steps)
	{
		std::vector<int> values;
		for (std::size_t i = 0; i < steps; i++)
		{
			run_for(200);
			values.push_back(animation->get_value());
		}
		return values;
	}

	std::uint8_t error_of(std::initializer_list<std::uint8_t> command, std::size_t index)
	{
		CANMessageFrame response = {};
		return send_and_poll(command, response) ? response.data[index] : 0xFF;
	}

	std::shared_ptr<Animation> animation;
	std::uint32_t repaints = 0;
};

TEST_F(VirtualTerminalServerAnimationTest, IsParsedWithAllAttributes)
{
	upload(LOOP | DEFAULT_OBJECT, 2, false);

	EXPECT_EQ(10, animation->get_width());
	EXPECT_EQ(11, animation->get_height());
	EXPECT_EQ(200, animation->get_refresh_interval());
	EXPECT_EQ(2, animation->get_value());
	EXPECT_FALSE(animation->get_enabled());
	EXPECT_EQ(1, animation->get_first_child_index());
	EXPECT_EQ(3, animation->get_last_child_index());
	EXPECT_EQ(4, animation->get_default_child_index());
	EXPECT_TRUE(animation->get_is_loop());
	EXPECT_EQ(Animation::DisabledBehaviour::DefaultObject, animation->get_disabled_behaviour());
	ASSERT_EQ(5, animation->get_number_children());
	EXPECT_EQ(55, animation->get_child_id(4));
	EXPECT_EQ(4, animation->get_child_x(4));
	EXPECT_EQ(-1, animation->get_child_y(4));
	EXPECT_EQ(1, animation->get_number_macros());
	EXPECT_EQ(55, animation->get_shown_object_id()); // Disabled, so the default child
}

TEST_F(VirtualTerminalServerAnimationTest, LoopRepeatsTheSequenceWithoutRunningMacros)
{
	upload(LOOP);

	EXPECT_EQ((std::vector<int>{ 2, 3, 1, 2 }), values_after_steps(4));
	EXPECT_EQ(4U, repaints);
	EXPECT_EQ(5, object(51)->get_width()); // On Change Value is only caused by the working set
}

TEST_F(VirtualTerminalServerAnimationTest, SingleShotStopsAtTheLastChild)
{
	upload(0);

	EXPECT_EQ((std::vector<int>{ 2, 3, 3, 3 }), values_after_steps(4));
	EXPECT_EQ(2U, repaints);
	EXPECT_TRUE(animation->get_enabled());
	EXPECT_EQ(54, animation->get_shown_object_id());

	// Disabling and enabling it plays it again
	EXPECT_EQ(0x00, error_of({ 0xA1, 0x32, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }, 4));
	EXPECT_EQ(3, animation->get_value());
	EXPECT_EQ(0x00, error_of({ 0xA1, 0x32, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }, 4));
	EXPECT_EQ(1, animation->get_value());
}

TEST_F(VirtualTerminalServerAnimationTest, IsSuspendedInAHiddenContainer)
{
	upload(LOOP, 1, true, true);

	EXPECT_EQ((std::vector<int>{ 1, 1, 1 }), values_after_steps(3));
	EXPECT_EQ(0U, repaints);
	std::static_pointer_cast<Container>(object(60))->set_hidden(false);
	run_for(120); // The timer starts when the animation is found on the mask
	EXPECT_EQ((std::vector<int>{ 2, 3 }), values_after_steps(2));
}

TEST_F(VirtualTerminalServerAnimationTest, EnablingStartsTheIntervalAtOnce)
{
	upload(LOOP, 1, false);

	run_for(500);
	EXPECT_EQ(0x00, error_of({ 0xA1, 0x32, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }, 4));
	const int value = animation->get_value();
	run_for(160);
	EXPECT_EQ(value, animation->get_value());
	run_for(60);
	EXPECT_EQ(value + 1, animation->get_value());
}

TEST_F(VirtualTerminalServerAnimationTest, IsSuspendedWhileHiddenForLessThanItsInterval)
{
	upload(LOOP);
	const auto container = std::static_pointer_cast<Container>(object(60));
	EXPECT_EQ(0x00, error_of({ 0xAF, 0x32, 0x00, 0x03, 0xE8, 0x03, 0x00, 0x00 }, 4)); // Refresh interval 1000 ms
	ASSERT_EQ(1000, animation->get_refresh_interval());

	run_for(200);
	container->set_hidden(true);
	run_for(600);
	container->set_hidden(false);
	run_for(800);
	EXPECT_EQ(1, animation->get_value());
	run_for(400);
	EXPECT_EQ(2, animation->get_value());
}

TEST_F(VirtualTerminalServerAnimationTest, ChangingTheValueRestartsTheInterval)
{
	upload(LOOP);

	run_for(160);
	EXPECT_EQ(0x00, error_of({ 0xA8, 0x32, 0x00, 0xFF, 0x03, 0x00, 0x00, 0x00 }, 3));
	EXPECT_EQ(3, animation->get_value());
	EXPECT_EQ(7, object(51)->get_width()); // The macro ran
	run_for(100);
	EXPECT_EQ(3, animation->get_value());
	run_for(100);
	EXPECT_EQ(1, animation->get_value());
}

TEST_F(VirtualTerminalServerAnimationTest, ChangesListItemsSizeAndAttributes)
{
	upload(LOOP);

	EXPECT_EQ(0x00, error_of({ 0xB1, 0x32, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }, 6)); // An empty item
	EXPECT_EQ(NULL_OBJECT_ID, animation->get_shown_object_id());
	EXPECT_EQ(0x04, error_of({ 0xB1, 0x32, 0x00, 0x01, 0xE8, 0x03, 0xFF, 0xFF }, 6)); // A Data Mask is no list item
	EXPECT_EQ(0x02, error_of({ 0xB1, 0x32, 0x00, 0x05, 0x33, 0x00, 0xFF, 0xFF }, 6)); // There is no item 5
	EXPECT_EQ(0x00, error_of({ 0xA6, 0x32, 0x00, 0x14, 0x00, 0x15, 0x00, 0xFF }, 3));
	EXPECT_EQ(20, animation->get_width());
	EXPECT_EQ(0x00, error_of({ 0xAF, 0x32, 0x00, 0x03, 0x90, 0x01, 0x00, 0x00 }, 4));
	EXPECT_EQ(400, animation->get_refresh_interval());
	EXPECT_NE(0x00, error_of({ 0xAF, 0x32, 0x00, 0x09, 0x08, 0x00, 0x00, 0x00 }, 4)); // Reserved options
	EXPECT_EQ(LOOP, animation->get_options());
}

/// @brief A version 6 VT with the active working set of the client and a second working set
class VirtualTerminalServerSelectActiveWorkingSetTest : public VirtualTerminalServerBusTest
{
protected:
	void SetUp() override
	{
		VirtualTerminalServerBusTest::SetUp();
		server->version = VirtualTerminalBase::VTVersion::Version6;
		otherClient = test_helpers::force_claim_partnered_control_function(0x82, 0);
	}

	/// @brief The pool with Data Mask 1000 as the active mask
	static std::vector<std::uint8_t> create_pool(bool selectable)
	{
		auto pool = INPUT_AND_CONTAINER_OBJECT_POOL;
		pool[5] = selectable ? 0x01 : 0x00;
		return pool;
	}

	static std::vector<std::uint8_t> create_command(std::uint64_t name)
	{
		std::vector<std::uint8_t> command = { 0x90 };
		for (std::uint_fast8_t i = 0; i < 8; i++)
		{
			command.push_back(static_cast<std::uint8_t>(name >> (8 * i)));
		}
		return command;
	}

	/// @brief Sends the command and returns the response, or an empty vector without one
	std::vector<std::uint8_t> select(std::uint64_t name, std::shared_ptr<ControlFunction> sender = nullptr, std::uint8_t responseFunction = 0x90)
	{
		CANMessageFrame response = {};

		testPlugin.clear_queue();
		receive_tp_from_client(internalECU, (nullptr == sender) ? client : sender, create_command(name));
		return poll_for_response(*server, testPlugin, responseFunction, response) ? payload_of(response) : std::vector<std::uint8_t>();
	}

	static std::vector<std::uint8_t> response_with(std::uint8_t errorBits)
	{
		return { 0x90, errorBits, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
	}

	std::uint8_t active_address() const
	{
		const auto active = server->get_active_working_set();
		return (nullptr == active) ? NULL_CAN_ADDRESS : active->get_control_function()->get_address();
	}

	std::shared_ptr<ControlFunction> otherClient;
};

TEST_F(VirtualTerminalServerSelectActiveWorkingSetTest, ActivatesAWorkingSetTheOperatorCannotSelect)
{
	ASSERT_TRUE(upload_pool(create_pool(true)));
	ASSERT_TRUE(upload_pool(create_pool(false), otherClient));
	ASSERT_EQ(0x81, active_address());

	EXPECT_EQ(response_with(0x00), select(client->get_NAME().get_full_name())); // Already active
	EXPECT_EQ(0x81, active_address());
	EXPECT_EQ(response_with(0x00), select(otherClient->get_NAME().get_full_name()));
	EXPECT_EQ(0x82, active_address());
	// The first working set is no longer the active one
	EXPECT_EQ(response_with(0x01), select(client->get_NAME().get_full_name()));
	EXPECT_EQ(0x82, active_address());
}

TEST_F(VirtualTerminalServerSelectActiveWorkingSetTest, RefusesAWorkingSetThatCannotBeShown)
{
	ASSERT_TRUE(upload_pool(create_pool(true)));

	EXPECT_EQ(response_with(0x04), select(otherClient->get_NAME().get_full_name())); // Not a working set master yet
	receive_from_client(internalECU, otherClient, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	EXPECT_EQ(response_with(0x08), select(otherClient->get_NAME().get_full_name())); // No object pool
	ASSERT_TRUE(upload_pool(SELECTABLE_OBJECT_POOL, otherClient));
	EXPECT_EQ(response_with(0x10), select(otherClient->get_NAME().get_full_name())); // The active mask does not exist
	EXPECT_EQ(0x81, active_address());
}

TEST_F(VirtualTerminalServerSelectActiveWorkingSetTest, IsRefusedWhileAnAlarmMaskIsShown)
{
	auto alarmPool = SELECTABLE_OBJECT_POOL;
	// Alarm Mask 1000 with high priority
	alarmPool.insert(alarmPool.end(), { 0xE8, 0x03, 0x02, 0x00, 0xFF, 0xFF, 0x00, 0x03, 0x00, 0x00 });
	ASSERT_TRUE(upload_pool(alarmPool));
	ASSERT_TRUE(upload_pool(create_pool(true), otherClient));

	EXPECT_EQ(response_with(0x02), select(otherClient->get_NAME().get_full_name()));
	EXPECT_EQ(0x81, active_address());
}

TEST_F(VirtualTerminalServerSelectActiveWorkingSetTest, RunsFromAMacroWithoutAResponse)
{
	auto macroPool = create_pool(true);
	const auto command = create_command(otherClient->get_NAME().get_full_name());
	// Macro 60 holds the 9 byte command and a Change Active Mask
	macroPool.insert(macroPool.end(), { 0x3C, 0x00, 0x1C, 0x11, 0x00 });
	macroPool.insert(macroPool.end(), command.begin(), command.end());
	macroPool.insert(macroPool.end(), { 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF });
	ASSERT_TRUE(upload_pool(macroPool));
	ASSERT_TRUE(upload_pool(create_pool(true), otherClient));
	const auto macro = std::static_pointer_cast<Macro>(server->get_active_working_set()->get_object_by_id(60));
	ASSERT_NE(nullptr, macro);
	EXPECT_EQ(2, macro->get_number_of_commands());

	CANMessageFrame response = {};
	testPlugin.clear_queue();
	EXPECT_TRUE(server->execute_macro_for_test(60, server->get_active_working_set()));

	EXPECT_EQ(0x82, active_address());
	EXPECT_FALSE(poll_for_response(*server, testPlugin, 0x90, response));
}

TEST_F(VirtualTerminalServerSelectActiveWorkingSetTest, IsUnsupportedBeforeVersion6)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;
	ASSERT_TRUE(upload_pool(create_pool(true)));
	ASSERT_TRUE(upload_pool(create_pool(true), otherClient));

	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFD, 0x90, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), select(otherClient->get_NAME().get_full_name(), nullptr, 0xFD));
	EXPECT_EQ(0x81, active_address());
}

class VirtualTerminalServerActiveWorkingSetChangeTest : public VirtualTerminalServerSelectActiveWorkingSetTest
{
protected:
	// Selects the other working set right after a cyclic VT Status, and returns every VT to ECU frame of the next 300 ms, as the next VT Status waits for 200 ms
	std::vector<std::vector<std::uint8_t>> select_other_and_record()
	{
		CANMessageFrame frame = {};
		std::vector<std::vector<std::uint8_t>> frames;

		poll_for_response(*server, testPlugin, 0xFE, frame, 255);
		testPlugin.clear_queue();
		receive_tp_from_client(internalECU, client, create_command(otherClient->get_NAME().get_full_name()));
		for (std::uint_fast8_t i = 0; i < 60; i++)
		{
			server->run_update();
			time_source.update_for_ms(5);
			while (testPlugin.read_frame(frame, 5))
			{
				if (0xE6 == get_pdu_format(frame))
				{
					frames.push_back(payload_of(frame));
				}
			}
		}
		return frames;
	}

	static std::vector<std::uint8_t> functions_of(const std::vector<std::vector<std::uint8_t>> &frames)
	{
		std::vector<std::uint8_t> functions;
		for (const auto &frame : frames)
		{
			functions.push_back(frame[0]);
		}
		return functions;
	}

	// Data Mask 1000 sets Number Variable 0x21 to 1 On Show and to 2 On Hide
	static std::vector<std::uint8_t> create_macro_pool()
	{
		std::vector<std::uint8_t> pool = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00 };
		pool.insert(pool.end(), { 0xE8, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x02, 0x03, 0x3C, 0x04, 0x3D });
		pool.insert(pool.end(), { 0x21, 0x00, 0x15, 0x00, 0x00, 0x00, 0x00 });
		pool.insert(pool.end(), { 0x3C, 0x00, 0x1C, 0x08, 0x00, 0xA8, 0x21, 0x00, 0xFF, 0x01, 0x00, 0x00, 0x00 });
		pool.insert(pool.end(), { 0x3D, 0x00, 0x1C, 0x08, 0x00, 0xA8, 0x21, 0x00, 0xFF, 0x02, 0x00, 0x00, 0x00 });
		return pool;
	}

	static std::uint32_t variable_of(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet)
	{
		return std::static_pointer_cast<NumberVariable>(workingSet->get_object_by_id(0x21))->get_value();
	}

	// Uploads a pool for the other client and waits for the parser, but does not run update(), so no response is sent yet
	void upload_without_answer(const std::vector<std::uint8_t> &pool)
	{
		receive_from_client(internalECU, otherClient, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		receive_tp_from_client(internalECU, otherClient, pool);
		receive_from_client(internalECU, otherClient, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		for (int i = 0; (i < 1000) && (VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Running == server->managedWorkingSetList.back()->get_object_pool_processing_state()); i++)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
	}
};

TEST_F(VirtualTerminalServerActiveWorkingSetChangeTest, FocusIsLostBeforeTheResponse)
{
	ASSERT_TRUE(upload_pool(create_pool(true)));
	ASSERT_TRUE(upload_pool(create_pool(true), otherClient));
	const auto previous = server->get_active_working_set();
	previous->set_object_focus(3);

	const auto functions = functions_of(select_other_and_record());
	const auto deselect = std::find(functions.begin(), functions.end(), 0x03);
	const auto response = std::find(functions.begin(), functions.end(), 0x90);
	EXPECT_NE(functions.end(), deselect);
	EXPECT_LT(deselect, response);
	EXPECT_EQ(NULL_OBJECT_ID, previous->get_object_focus());
}

TEST_F(VirtualTerminalServerActiveWorkingSetChangeTest, OpenInputIsAbortedBeforeTheResponse)
{
	ASSERT_TRUE(upload_pool(create_pool(true)));
	ASSERT_TRUE(upload_pool(create_pool(true), otherClient));
	const auto previous = server->get_active_working_set();
	previous->set_object_focus(3);
	previous->set_object_open_for_input(3);

	const auto functions = functions_of(select_other_and_record());
	const auto esc = std::find(functions.begin(), functions.end(), 0x04);
	const auto response = std::find(functions.begin(), functions.end(), 0x90);
	EXPECT_NE(functions.end(), esc);
	EXPECT_LT(esc, response);
	EXPECT_EQ(1U, server->abortInputCount);
	EXPECT_EQ(NULL_OBJECT_ID, previous->get_object_open_for_input());
}

TEST_F(VirtualTerminalServerActiveWorkingSetChangeTest, StatusFollowsTheResponse)
{
	ASSERT_TRUE(upload_pool(create_pool(true)));
	ASSERT_TRUE(upload_pool(create_pool(true), otherClient));

	const auto frames = select_other_and_record();
	EXPECT_TRUE(std::any_of(frames.begin(), frames.end(), [](const std::vector<std::uint8_t> &frame) { return (0xFE == frame[0]) && (0x82 == frame[1]); }));
}

TEST_F(VirtualTerminalServerActiveWorkingSetChangeTest, ShowAndHideMacrosRun)
{
	ASSERT_TRUE(upload_pool(create_macro_pool()));
	ASSERT_TRUE(upload_pool(create_macro_pool(), otherClient));
	const auto previous = server->get_active_working_set();

	select_other_and_record();
	ASSERT_EQ(0x82, active_address());
	EXPECT_EQ(2U, variable_of(previous)); // On Hide
	EXPECT_EQ(1U, variable_of(server->get_active_working_set())); // On Show
}

TEST_F(VirtualTerminalServerActiveWorkingSetChangeTest, FaultyMaskOfTheNewWorkingSetIsReported)
{
	// Data Mask 1000 shows the missing object 9999
	std::vector<std::uint8_t> faultyPool = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00 };
	faultyPool.insert(faultyPool.end(), { 0xE8, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x00, 0x0F, 0x27, 0x00, 0x00, 0x00, 0x00 });
	ASSERT_TRUE(upload_pool(create_pool(true)));
	ASSERT_TRUE(upload_pool(faultyPool, otherClient));

	const auto functions = functions_of(select_other_and_record());
	EXPECT_NE(functions.end(), std::find(functions.begin(), functions.end(), 0x06));
}

TEST_F(VirtualTerminalServerActiveWorkingSetChangeTest, UnansweredPoolIsNotActivated)
{
	ASSERT_TRUE(upload_pool(create_pool(true)));
	// The pool ends with an object that can't be parsed, so its End of Object Pool is about to fail
	auto brokenPool = create_pool(true);
	brokenPool.insert(brokenPool.end(), { 0x64, 0x00, 0xEE, 0x00 });
	upload_without_answer(brokenPool);
	ASSERT_EQ(VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Fail, server->managedWorkingSetList.back()->get_object_pool_processing_state());

	EXPECT_EQ(response_with(0x08), select(otherClient->get_NAME().get_full_name()));
	EXPECT_EQ(0x81, active_address());
}

TEST_F(VirtualTerminalServerBusTest, UnsupportedFunctionSentDestinationSpecificIsAnsweredWithUnsupportedVTFunction)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;

	CANMessageFrame response = {};

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x05, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	const bool answered = send_and_poll({ 0x50, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response, 0xFD);

	ASSERT_TRUE(answered);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFD, 0x50, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(response));
}

TEST_F(VirtualTerminalServerBusTest, UnsupportedFunctionSentToTheGlobalAddressIsNotAnswered)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;

	CANMessageFrame response = {};

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x05, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_broadcast(7,
	                                                                                                             static_cast<std::uint32_t>(CANLibParameterGroupNumber::ECUtoVirtualTerminal),
	                                                                                                             client,
	                                                                                                             { 0x50, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	CANNetworkManager::CANNetwork.update();
	const bool answered = poll_for_response(*server, testPlugin, 0xFD, response);

	EXPECT_FALSE(answered);
}

TEST_F(VirtualTerminalServerBusTest, UnsupportedFunctionIsNotAnsweredByAVersion4VT)
{
	server->version = VirtualTerminalBase::VTVersion::Version4;

	CANMessageFrame response = {};

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	const bool answered = send_and_poll({ 0x50, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response, 0xFD);

	EXPECT_FALSE(answered);
}

TEST_F(VirtualTerminalServerBusTest, FunctionsTheVTAcceptsWithoutAnAnswerOrAnswersElsewhereAreNotReportedUnsupported)
{
	server->version = VirtualTerminalBase::VTVersion::Version5;

	CANMessageFrame response = {};

	receive_from_client(internalECU, client, { 0xFF, 0x01, 0x05, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	for (const std::uint8_t function : { 0x07, 0x09, 0x20, 0x24, 0x25, 0x26, 0x27, 0xC1, 0xC2, 0xC3, 0xC4, 0xC7, 0xFD })
	{
		receive_from_client(internalECU, client, { function, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	}
	const bool answered = poll_for_response(*server, testPlugin, 0xFD, response);

	EXPECT_FALSE(answered);
}

// Working Set 0 with active mask 1000 and Container 2000 as its one object, Data Mask 1000, and Container 2000
static std::vector<std::uint8_t> create_small_pool()
{
	constexpr auto WORKING_SET = static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSet);
	constexpr auto DATA_MASK = static_cast<std::uint8_t>(VirtualTerminalObjectType::DataMask);
	constexpr auto CONTAINER = static_cast<std::uint8_t>(VirtualTerminalObjectType::Container);
	return { 0x00, 0x00, WORKING_SET, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0xD0, 0x07, 0x00, 0x00, 0x00, 0x00, 0xE8, 0x03, DATA_MASK, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0xD0, 0x07, CONTAINER, 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00 };
}

// Waits a bounded time for the parsing thread to finish, without joining it
static VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState wait_for_parsing_thread(VirtualTerminalServerManagedWorkingSet &workingSet)
{
	for (std::uint32_t i = 0; (i < 200) && (VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Running == workingSet.get_object_pool_processing_state()); i++)
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	return workingSet.get_object_pool_processing_state();
}

TEST_F(VirtualTerminalServerBusTest, StatusMessageReportsTheNewAddressOfTheActiveWorkingSetMaster)
{
	auto workingSet = std::make_shared<TestWorkingSet>(client);
	workingSet->add_iop_raw_data(create_small_pool());
	workingSet->start_parsing_thread();
	workingSet->join_parsing_thread();
	ASSERT_NE(nullptr, workingSet->get_working_set_object());
	server->add_managed_working_set(workingSet);
	server->select_working_set(workingSet);

	// The working set master moves to address 0xE4, as after a Commanded Address (ISO 11783-06-005 Test #2)
	CANMessageFrame claim = {};
	claim.channel = 0;
	claim.identifier = 0x18EEFFE4;
	claim.isExtendedFrame = true;
	claim.dataLength = CAN_DATA_LENGTH;
	for (std::uint8_t i = 0; i < CAN_DATA_LENGTH; i++)
	{
		claim.data[i] = static_cast<std::uint8_t>(client->get_NAME().get_full_name() >> (8 * i));
	}
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(claim);
	CANNetworkManager::CANNetwork.update();
	const std::uint8_t clientAddress = client->get_address();

	testPlugin.clear_queue();
	time_source.update_for_ms(1001);
	workingSet->set_working_set_maintenance_message_timestamp_ms(SystemTiming::get_timestamp_ms());
	server->run_update();
	time_source.update_for_ms(5);

	bool statusSent = false;
	std::uint8_t reportedAddress = NULL_CAN_ADDRESS;
	CANMessageFrame frame = {};
	while (testPlugin.read_frame(frame))
	{
		if ((0xE6 == get_pdu_format(frame)) && (0xFE == frame.data[0]))
		{
			statusSent = true;
			reportedAddress = frame.data[1];
		}
	}

	EXPECT_EQ(0xE4, clientAddress);
	ASSERT_TRUE(statusSent);
	EXPECT_EQ(0xE4, reportedAddress);
}

namespace
{
	// Macros 10 to 18 each set Number Variable 100 to 108 to 1, so a test can see which macros ran:
	// - Working Set 0 runs macro 10 On Change Active Mask
	// - Data Mask 1000 (Soft Key Mask 2000) runs 11 On Show and 12 On Hide
	// - Data Mask 1001 (Soft Key Mask 2001) runs 13 On Show and 14 On Hide
	// - Soft Key Mask 2000 runs 15 On Show and 16 On Hide
	// - Soft Key Mask 2001 runs 17 On Show and 18 On Hide
	// The On Show macros also write their mask's ID, so a test can see which mask was shown last:
	// 11 and 13 into Number Variable 109, 15 and 17 into Number Variable 110.
	// extraCommandsOfMacro10 are added to macro 10. A non-empty onChangeSoftKeyMaskMacroOfMask1000 becomes macro 19,
	// which Data Mask 1000 runs On Change Soft Key Mask.
	std::vector<std::uint8_t> create_mask_change_macro_pool(const std::vector<std::uint8_t> &extraCommandsOfMacro10 = {},
	                                                        const std::vector<std::uint8_t> &onChangeSoftKeyMaskMacroOfMask1000 = {})
	{
		constexpr auto WORKING_SET = static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSet);
		constexpr auto DATA_MASK = static_cast<std::uint8_t>(VirtualTerminalObjectType::DataMask);
		constexpr auto SOFT_KEY_MASK = static_cast<std::uint8_t>(VirtualTerminalObjectType::SoftKeyMask);
		constexpr auto NUMBER_VARIABLE = static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable);
		constexpr auto MACRO = static_cast<std::uint8_t>(VirtualTerminalObjectType::Macro);
		constexpr auto CHANGE_NUMERIC_VALUE = static_cast<std::uint8_t>(Macro::Command::ChangeNumericValue);
		const bool mask1000HasMacro19 = !onChangeSoftKeyMaskMacroOfMask1000.empty();

		// Object Pool Transfer
		std::vector<std::uint8_t> pool = { 0x11 };
		// Working Set 0, active mask 1000, macro 10 On Change Active Mask
		pool.insert(pool.end(), { 0x00, 0x00, WORKING_SET, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x01, 0x00, 0x07, 10 });
		// Data Mask 1000 with Soft Key Mask 2000
		pool.insert(pool.end(), { 0xE8, 0x03, DATA_MASK, 0x00, 0xD0, 0x07, 0x00, static_cast<std::uint8_t>(mask1000HasMacro19 ? 3 : 2), 0x03, 11, 0x04, 12 });
		if (mask1000HasMacro19)
		{
			pool.insert(pool.end(), { 0x08, 19 });
		}
		// Data Mask 1001 with Soft Key Mask 2001
		pool.insert(pool.end(), { 0xE9, 0x03, DATA_MASK, 0x00, 0xD1, 0x07, 0x00, 0x02, 0x03, 13, 0x04, 14 });
		// Soft Key Masks 2000 and 2001
		pool.insert(pool.end(), { 0xD0, 0x07, SOFT_KEY_MASK, 0x00, 0x00, 0x02, 0x03, 15, 0x04, 16 });
		pool.insert(pool.end(), { 0xD1, 0x07, SOFT_KEY_MASK, 0x00, 0x00, 0x02, 0x03, 17, 0x04, 18 });

		// Number Variables 109 and 110 for the last shown Data Mask and Soft Key Mask
		pool.insert(pool.end(), { 109, 0x00, NUMBER_VARIABLE, 0x00, 0x00, 0x00, 0x00 });
		pool.insert(pool.end(), { 110, 0x00, NUMBER_VARIABLE, 0x00, 0x00, 0x00, 0x00 });

		for (std::uint8_t i = 0; i < 9; i++)
		{
			const auto variableID = static_cast<std::uint8_t>(100 + i);
			const std::vector<std::uint8_t> noCommands;
			// Macros 11, 13, 15 and 17 are the On Show macros of masks 1000, 1001, 2000 and 2001
			const std::vector<std::uint8_t> showMask1000 = { CHANGE_NUMERIC_VALUE, 109, 0x00, 0xFF, 0xE8, 0x03, 0x00, 0x00 };
			const std::vector<std::uint8_t> showMask1001 = { CHANGE_NUMERIC_VALUE, 109, 0x00, 0xFF, 0xE9, 0x03, 0x00, 0x00 };
			const std::vector<std::uint8_t> showMask2000 = { CHANGE_NUMERIC_VALUE, 110, 0x00, 0xFF, 0xD0, 0x07, 0x00, 0x00 };
			const std::vector<std::uint8_t> showMask2001 = { CHANGE_NUMERIC_VALUE, 110, 0x00, 0xFF, 0xD1, 0x07, 0x00, 0x00 };
			const std::vector<std::uint8_t> *extraCommandsOfMacro = &noCommands;
			switch (i)
			{
				case 0:
					extraCommandsOfMacro = &extraCommandsOfMacro10;
					break;
				case 1:
					extraCommandsOfMacro = &showMask1000;
					break;
				case 3:
					extraCommandsOfMacro = &showMask1001;
					break;
				case 5:
					extraCommandsOfMacro = &showMask2000;
					break;
				case 7:
					extraCommandsOfMacro = &showMask2001;
					break;
				default:
					break;
			}
			const std::vector<std::uint8_t> &extraCommands = *extraCommandsOfMacro;
			const auto macroLength = static_cast<std::uint8_t>(8 + extraCommands.size());
			pool.insert(pool.end(), { variableID, 0x00, NUMBER_VARIABLE, 0x00, 0x00, 0x00, 0x00 });
			pool.insert(pool.end(), { static_cast<std::uint8_t>(10 + i), 0x00, MACRO, macroLength, 0x00, CHANGE_NUMERIC_VALUE, variableID, 0x00, 0xFF, 0x01, 0x00, 0x00, 0x00 });
			pool.insert(pool.end(), extraCommands.begin(), extraCommands.end());
		}
		if (mask1000HasMacro19)
		{
			pool.insert(pool.end(), { 19, 0x00, MACRO, static_cast<std::uint8_t>(onChangeSoftKeyMaskMacroOfMask1000.size()), 0x00 });
			pool.insert(pool.end(), onChangeSoftKeyMaskMacroOfMask1000.begin(), onChangeSoftKeyMaskMacroOfMask1000.end());
		}
		return pool;
	}

	// Returns the IDs of the macros that ran since reset_mask_change_macros()
	std::vector<std::uint16_t> get_mask_change_macros_that_ran(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet)
	{
		std::vector<std::uint16_t> macrosThatRan;
		for (std::uint16_t i = 0; i < 9; i++)
		{
			auto variable = workingSet->get_object_by_id(static_cast<std::uint16_t>(100 + i));
			if ((nullptr != variable) && (0 != std::static_pointer_cast<NumberVariable>(variable)->get_value()))
			{
				macrosThatRan.push_back(static_cast<std::uint16_t>(10 + i));
			}
		}
		return macrosThatRan;
	}

	// Returns the value of Number Variable 109 or 110, the last shown Data Mask or Soft Key Mask
	std::uint32_t get_last_shown(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet, std::uint16_t variableID)
	{
		return std::static_pointer_cast<NumberVariable>(workingSet->get_object_by_id(variableID))->get_value();
	}

	void reset_mask_change_macros(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet)
	{
		for (std::uint16_t i = 0; i < 11; i++)
		{
			std::static_pointer_cast<NumberVariable>(workingSet->get_object_by_id(static_cast<std::uint16_t>(100 + i)))->set_value(0);
		}
	}
}

class VirtualTerminalServerMaskChangeMacroTest : public VirtualTerminalServerBusTest
{
protected:
	// Uploads the pool and returns the macros that ran after the command was answered
	std::vector<std::uint16_t> run_command(bool selectWorkingSet,
	                                       std::initializer_list<std::uint8_t> command,
	                                       const std::vector<std::uint8_t> &pool = create_mask_change_macro_pool(),
	                                       std::uint32_t *lastShownDataMask = nullptr,
	                                       std::uint32_t *lastShownSoftKeyMask = nullptr)
	{
		CANMessageFrame commandResponse = {};
		std::vector<std::uint16_t> macrosThatRan;

		server->selectOfferedWorkingSets = selectWorkingSet;
		const bool poolAnswered = upload_pool(pool);
		EXPECT_TRUE(poolAnswered);
		EXPECT_EQ(selectWorkingSet, nullptr != server->get_active_working_set());

		if (poolAnswered)
		{
			const auto workingSet = server->managedWorkingSetList.front();
			reset_mask_change_macros(workingSet);
			receive_from_client(internalECU, client, command);
			EXPECT_TRUE(poll_for_response(*server, testPlugin, *command.begin(), commandResponse));
			EXPECT_EQ(0x00, (0xAD == *command.begin()) ? commandResponse.data[3] : commandResponse.data[5]);
			macrosThatRan = get_mask_change_macros_that_ran(workingSet);
			if (nullptr != lastShownDataMask)
			{
				*lastShownDataMask = get_last_shown(workingSet, 109);
			}
			if (nullptr != lastShownSoftKeyMask)
			{
				*lastShownSoftKeyMask = get_last_shown(workingSet, 110);
			}
		}
		return macrosThatRan;
	}
};

TEST_F(VirtualTerminalServerMaskChangeMacroTest, ChangeActiveMaskHidesTheOldMaskAndShowsTheNewOne)
{
	const auto macrosThatRan = run_command(true, { 0xAD, 0x00, 0x00, 0xE9, 0x03, 0xFF, 0xFF, 0xFF });

	// On Change Active Mask, then On Hide of Data Mask 1000 and Soft Key Mask 2000, then On Show of Data Mask 1001 and Soft Key Mask 2001
	EXPECT_EQ((std::vector<std::uint16_t>{ 10, 12, 13, 16, 17 }), macrosThatRan);
}

TEST_F(VirtualTerminalServerMaskChangeMacroTest, ChangeActiveMaskToTheActiveMaskOnlyRunsOnChangeActiveMask)
{
	const auto macrosThatRan = run_command(true, { 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF });

	EXPECT_EQ((std::vector<std::uint16_t>{ 10 }), macrosThatRan);
}

TEST_F(VirtualTerminalServerMaskChangeMacroTest, ChangeActiveMaskOfAnInactiveWorkingSetOnlyRunsOnChangeActiveMask)
{
	const auto macrosThatRan = run_command(false, { 0xAD, 0x00, 0x00, 0xE9, 0x03, 0xFF, 0xFF, 0xFF });

	EXPECT_EQ((std::vector<std::uint16_t>{ 10 }), macrosThatRan);
}

TEST_F(VirtualTerminalServerMaskChangeMacroTest, ChangeSoftKeyMaskOfTheVisibleMaskHidesTheOldSoftKeyMaskAndShowsTheNewOne)
{
	const auto macrosThatRan = run_command(true, { 0xAE, 0x01, 0xE8, 0x03, 0xD1, 0x07, 0xFF, 0xFF });

	EXPECT_EQ((std::vector<std::uint16_t>{ 16, 17 }), macrosThatRan);
}

TEST_F(VirtualTerminalServerMaskChangeMacroTest, ChangeSoftKeyMaskOfAMaskThatIsNotShownRunsNoSoftKeyMaskMacros)
{
	const auto macrosThatRan = run_command(true, { 0xAE, 0x01, 0xE9, 0x03, 0xD0, 0x07, 0xFF, 0xFF });

	EXPECT_TRUE(macrosThatRan.empty());
}

TEST_F(VirtualTerminalServerMaskChangeMacroTest, ChangeActiveMaskHidesTheSoftKeyMaskThatWasShownEvenIfAMacroChangesIt)
{
	// On Change Active Mask also gives Data Mask 1000 Soft Key Mask 2001. Soft Key Mask 2000 was the one on the display.
	const auto pool = create_mask_change_macro_pool({ 0xAE, 0x01, 0xE8, 0x03, 0xD1, 0x07, 0xFF, 0xFF });
	const auto macrosThatRan = run_command(true, { 0xAD, 0x00, 0x00, 0xE9, 0x03, 0xFF, 0xFF, 0xFF }, pool);

	EXPECT_EQ((std::vector<std::uint16_t>{ 10, 12, 13, 16, 17 }), macrosThatRan);
}

TEST_F(VirtualTerminalServerMaskChangeMacroTest, OnChangeActiveMaskMacroThatChangesTheActiveMaskAgainDoesNotRecurse)
{
	// On Change Active Mask sends Change Active Mask again, which would run the same macro again without end
	const auto pool = create_mask_change_macro_pool({ 0xAD, 0x00, 0x00, 0xE9, 0x03, 0xFF, 0xFF, 0xFF });
	const auto macrosThatRan = run_command(true, { 0xAD, 0x00, 0x00, 0xE9, 0x03, 0xFF, 0xFF, 0xFF }, pool);
	// The nested command finds macro 10 still running and skips it. Its mask is already the active one, so it hides
	// and shows nothing. Then the outer command hides Data Mask 1000 and shows Data Mask 1001.
	EXPECT_EQ((std::vector<std::uint16_t>{ 10, 12, 13, 16, 17 }), macrosThatRan);
}

TEST_F(VirtualTerminalServerMaskChangeMacroTest, ChangeActiveMaskShowsTheMaskLastThatItsMacroMakesActive)
{
	// On Change Active Mask switches straight back to Data Mask 1000
	const auto pool = create_mask_change_macro_pool({ 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF });
	std::uint32_t lastShownDataMask = 0;
	std::uint32_t lastShownSoftKeyMask = 0;
	const auto macrosThatRan = run_command(true, { 0xAD, 0x00, 0x00, 0xE9, 0x03, 0xFF, 0xFF, 0xFF }, pool, &lastShownDataMask, &lastShownSoftKeyMask);
	EXPECT_EQ((std::vector<std::uint16_t>{ 10, 11, 12, 13, 14, 15, 16, 17, 18 }), macrosThatRan);
	// Data Mask 1000 is active again, so it and its Soft Key Mask have to be the last ones shown
	EXPECT_EQ(1000U, lastShownDataMask);
	EXPECT_EQ(2000U, lastShownSoftKeyMask);
}

TEST_F(VirtualTerminalServerMaskChangeMacroTest, ChangeSoftKeyMaskShowsTheSoftKeyMaskLastThatItsMacroSets)
{
	// On Change Soft Key Mask of Data Mask 1000 gives it Soft Key Mask 2000 back
	const auto pool = create_mask_change_macro_pool({}, { 0xAE, 0x01, 0xE8, 0x03, 0xD0, 0x07, 0xFF, 0xFF });
	std::uint32_t lastShownSoftKeyMask = 0;
	const auto macrosThatRan = run_command(true, { 0xAE, 0x01, 0xE8, 0x03, 0xD1, 0x07, 0xFF, 0xFF }, pool, nullptr, &lastShownSoftKeyMask);
	EXPECT_EQ((std::vector<std::uint16_t>{ 15, 16, 17, 18 }), macrosThatRan);
	EXPECT_EQ(2000U, lastShownSoftKeyMask);
}

TEST_F(VirtualTerminalServerMaskChangeMacroTest, ChangeSoftKeyMaskUsesTheVisibilityFromBeforeItsMacros)
{
	// On Change Soft Key Mask of Data Mask 1000 makes Data Mask 1001 the active mask
	const auto pool = create_mask_change_macro_pool({}, { 0xAD, 0x00, 0x00, 0xE9, 0x03, 0xFF, 0xFF, 0xFF });
	const auto macrosThatRan = run_command(true, { 0xAE, 0x01, 0xE8, 0x03, 0xD1, 0x07, 0xFF, 0xFF }, pool);

	// The macro's Change Active Mask runs On Change Active Mask, hides Data Mask 1000 with its new Soft Key Mask 2001 and
	// shows Data Mask 1001 with Soft Key Mask 2001. Then Soft Key Mask 2000 is hidden and 2001 shown, because Data Mask 1000
	// was on the display when the command came.
	EXPECT_EQ((std::vector<std::uint16_t>{ 10, 12, 13, 16, 17, 18 }), macrosThatRan);
}

// Working Set 0 (active mask 1000), Data Mask 1000 with Input Boolean 7, Data Mask 1001, Alarm Mask 1002, and Macro 5 that
// locks Data Mask 1000
class VirtualTerminalServerMaskLockTest : public VirtualTerminalServerBusTest
{
protected:
	void SetUp() override
	{
		VirtualTerminalServerBusTest::SetUp();
		server->version = VirtualTerminalBase::VTVersion::Version4;

		std::vector<std::uint8_t> pool = { 0x11 };
		pool.insert(pool.end(), { 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00 }); // Working Set 0
		pool.insert(pool.end(), { 0xE8, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00 }); // Data Mask 1000
		pool.insert(pool.end(), { 0x07, 0x00, 0x07, 0x00, 0x0A, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x01, 0x00 }); // Input Boolean 7
		pool.insert(pool.end(), { 0xE9, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x00 }); // Data Mask 1001
		pool.insert(pool.end(), { 0xEA, 0x03, 0x02, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00 }); // Alarm Mask 1002
		pool.insert(pool.end(), { 0x05, 0x00, 0x1C, 0x08, 0x00, 0xBD, 0x01, 0xE8, 0x03, 0x00, 0x00, 0xFF, 0xFF }); // Macro 5
		ASSERT_TRUE(upload_pool(pool));
		workingSet = server->get_active_working_set();
		ASSERT_NE(nullptr, workingSet);
		server->get_on_mask_lock_event_dispatcher().add_listener([this](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> ws, std::uint16_t maskID, bool locked) {
			EXPECT_EQ(workingSet, ws);
			lockEvents.emplace_back(maskID, locked);
		});
		server->get_on_repaint_event_dispatcher().add_listener([this](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) { repaints++; });
		testPlugin.clear_queue();
	}

	// The 8 data bytes of everything but VT Status messages the VT sent to the clients since the last read, in the order it was sent
	std::vector<std::vector<std::uint8_t>> read_vt_frames()
	{
		std::vector<std::vector<std::uint8_t>> frames;
		CANMessageFrame frame = {};

		CANNetworkManager::CANNetwork.update();
		time_source.update_for_ms(5);
		while (testPlugin.read_frame(frame, 10))
		{
			if ((0xE6 == get_pdu_format(frame)) && (0xFE != frame.data[0]))
			{
				frames.push_back(payload_of(frame));
			}
		}
		return frames;
	}

	std::vector<std::vector<std::uint8_t>> send(std::initializer_list<std::uint8_t> command)
	{
		receive_from_client(internalECU, client, command);
		return read_vt_frames();
	}

	static std::vector<std::uint8_t> lock_response(std::uint8_t command, std::uint8_t errorCodes)
	{
		return { 0xBD, command, errorCodes, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
	}

	std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet;
	std::vector<std::pair<std::uint16_t, bool>> lockEvents;
	std::uint32_t repaints = 0;
};

TEST_F(VirtualTerminalServerMaskLockTest, LockAndUnlockTheVisibleDataMask)
{
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x01, 0x00) }), send({ 0xBD, 0x01, 0xE8, 0x03, 0x00, 0x00, 0xFF, 0xFF }));
	EXPECT_TRUE(server->get_is_mask_locked(workingSet, 1000));
	EXPECT_FALSE(server->get_is_mask_locked(workingSet, 1001));
	EXPECT_EQ((std::vector<std::pair<std::uint16_t, bool>>{ { 1000, true } }), lockEvents);

	repaints = 0;
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x00, 0x00) }), send({ 0xBD, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF, 0xFF }));
	EXPECT_FALSE(server->get_is_mask_locked(workingSet, 1000));
	EXPECT_EQ((std::vector<std::pair<std::uint16_t, bool>>{ { 1000, true }, { 1000, false } }), lockEvents);
	EXPECT_EQ(1U, repaints);
}

TEST_F(VirtualTerminalServerMaskLockTest, AMaskThatIsNotVisibleIsNotLockedOrUnlocked)
{
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x01, 0x01) }), send({ 0xBD, 0x01, 0xE9, 0x03, 0x00, 0x00, 0xFF, 0xFF })); // Data Mask 1001 is not the active mask
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x01, 0x01) }), send({ 0xBD, 0x01, 0x39, 0x30, 0x00, 0x00, 0xFF, 0xFF })); // No object 12345
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x01, 0x01) }), send({ 0xBD, 0x01, 0xFF, 0xFF, 0x00, 0x00, 0xFF, 0xFF }));
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x00, 0x01) }), send({ 0xBD, 0x00, 0xE9, 0x03, 0xFF, 0xFF, 0xFF, 0xFF }));
	EXPECT_FALSE(server->get_is_mask_locked(workingSet, 1001));
	EXPECT_TRUE(lockEvents.empty());
}

TEST_F(VirtualTerminalServerMaskLockTest, NoMaskIsVisibleWhenTheWorkingSetIsNotActive)
{
	// Working set 0 of the first client stays the active one
	const auto secondClient = test_helpers::force_claim_partnered_control_function(0x82, 0);
	ASSERT_TRUE(upload_pool({ 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00, 0xE8, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x00 }, secondClient));
	read_vt_frames();

	receive_from_client(internalECU, secondClient, { 0xBD, 0x01, 0xE8, 0x03, 0x00, 0x00, 0xFF, 0xFF });
	const auto frames = read_vt_frames();

	ASSERT_EQ(1U, frames.size());
	EXPECT_EQ(lock_response(0x01, 0x01), frames.front());
	EXPECT_TRUE(lockEvents.empty());
}

TEST_F(VirtualTerminalServerMaskLockTest, ASecondLockIsIgnored)
{
	send({ 0xBD, 0x01, 0xE8, 0x03, 0x64, 0x00, 0xFF, 0xFF });

	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x01, 0x02) }), send({ 0xBD, 0x01, 0xE8, 0x03, 0x00, 0x00, 0xFF, 0xFF }));
	EXPECT_TRUE(server->get_is_mask_locked(workingSet, 1000));
	EXPECT_EQ(1U, lockEvents.size());
}

TEST_F(VirtualTerminalServerMaskLockTest, UnlockWithoutALockIsIgnored)
{
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x00, 0x04) }), send({ 0xBD, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF, 0xFF }));
	EXPECT_TRUE(lockEvents.empty());
}

TEST_F(VirtualTerminalServerMaskLockTest, LockIsIgnoredWhileAnAlarmMaskIsShown)
{
	send({ 0xAD, 0x00, 0x00, 0xEA, 0x03, 0xFF, 0xFF, 0xFF }); // Alarm Mask 1002 becomes the active mask

	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x01, 0x08) }), send({ 0xBD, 0x01, 0xE8, 0x03, 0x00, 0x00, 0xFF, 0xFF }));
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x01, 0x08) }), send({ 0xBD, 0x01, 0xEA, 0x03, 0x00, 0x00, 0xFF, 0xFF }));
	EXPECT_TRUE(lockEvents.empty());
}

TEST_F(VirtualTerminalServerMaskLockTest, AnInvalidCommandIsAnsweredWithAnyOtherError)
{
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x02, 0x80) }), send({ 0xBD, 0x02, 0xE8, 0x03, 0x00, 0x00, 0xFF, 0xFF }));
	EXPECT_TRUE(lockEvents.empty());
}

TEST_F(VirtualTerminalServerMaskLockTest, TheLockEndsWhenItsTimeoutExpires)
{
	send({ 0xBD, 0x01, 0xE8, 0x03, 0x64, 0x00, 0xFF, 0xFF }); // 100 ms

	time_source.update_for_ms(85);
	server->run_update();
	EXPECT_TRUE(read_vt_frames().empty());
	EXPECT_TRUE(server->get_is_mask_locked(workingSet, 1000));

	time_source.update_for_ms(10);
	server->run_update();
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x00, 0x10) }), read_vt_frames());
	EXPECT_FALSE(server->get_is_mask_locked(workingSet, 1000));
	EXPECT_EQ((std::vector<std::pair<std::uint16_t, bool>>{ { 1000, true }, { 1000, false } }), lockEvents);
}

TEST_F(VirtualTerminalServerMaskLockTest, ALockWithoutTimeoutDoesNotExpire)
{
	send({ 0xBD, 0x01, 0xE8, 0x03, 0x00, 0x00, 0xFF, 0xFF });

	// Within the working set maintenance timeout, as no maintenance message is sent
	time_source.update_for_ms(2500);
	server->run_update();
	EXPECT_TRUE(server->get_is_mask_locked(workingSet, 1000));
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x00, 0x00) }), send({ 0xBD, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF, 0xFF }));
}

TEST_F(VirtualTerminalServerMaskLockTest, TheLockEndsWhenTheMaskIsHidden)
{
	send({ 0xBD, 0x01, 0xE8, 0x03, 0x00, 0x00, 0xFF, 0xFF });

	const auto frames = send({ 0xAD, 0x00, 0x00, 0xE9, 0x03, 0xFF, 0xFF, 0xFF }); // Data Mask 1001 becomes the active mask

	ASSERT_EQ(2U, frames.size());
	EXPECT_EQ(0xAD, frames[0][0]);
	EXPECT_EQ(lock_response(0x00, 0x20), frames[1]);
	EXPECT_FALSE(server->get_is_mask_locked(workingSet, 1000));
	EXPECT_EQ((std::vector<std::pair<std::uint16_t, bool>>{ { 1000, true }, { 1000, false } }), lockEvents);
}

TEST_F(VirtualTerminalServerMaskLockTest, TheLockEndsWhenThePoolIsDeleted)
{
	send({ 0xBD, 0x01, 0xE8, 0x03, 0x00, 0x00, 0xFF, 0xFF });

	const auto frames = send({ 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	ASSERT_EQ(2U, frames.size());
	EXPECT_EQ(0xB2, frames[0][0]);
	EXPECT_EQ(lock_response(0x00, 0x20), frames[1]);
	EXPECT_FALSE(server->get_is_mask_locked(workingSet, 1000));
}

TEST_F(VirtualTerminalServerMaskLockTest, TheApplicationCanReleaseTheLock)
{
	send({ 0xBD, 0x01, 0xE8, 0x03, 0x00, 0x00, 0xFF, 0xFF });
	repaints = 0;

	EXPECT_TRUE(server->release_mask_lock(workingSet));
	EXPECT_EQ((std::vector<std::vector<std::uint8_t>>{ lock_response(0x00, 0x40) }), read_vt_frames());
	EXPECT_FALSE(server->get_is_mask_locked(workingSet, 1000));
	EXPECT_EQ(1U, repaints);
	EXPECT_FALSE(server->release_mask_lock(workingSet));
	EXPECT_TRUE(read_vt_frames().empty());
}

TEST_F(VirtualTerminalServerMaskLockTest, SelectingAnInputObjectEndsTheLock)
{
	send({ 0xBD, 0x01, 0xE8, 0x03, 0x00, 0x00, 0xFF, 0xFF });

	const auto frames = send({ 0xA2, 0x07, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // Select Input Boolean 7

	ASSERT_EQ(2U, frames.size());
	EXPECT_EQ(0xA2, frames[0][0]);
	EXPECT_EQ(0x00, frames[0][4]);
	EXPECT_EQ(lock_response(0x00, 0x40), frames[1]);
	EXPECT_FALSE(server->get_is_mask_locked(workingSet, 1000));
	EXPECT_EQ((std::vector<std::pair<std::uint16_t, bool>>{ { 1000, true }, { 1000, false } }), lockEvents);
}

TEST_F(VirtualTerminalServerMaskLockTest, RemovingTheFocusKeepsTheLock)
{
	send({ 0xBD, 0x01, 0xE8, 0x03, 0x00, 0x00, 0xFF, 0xFF });

	const auto frames = send({ 0xA2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	ASSERT_EQ(1U, frames.size());
	EXPECT_EQ(0xA2, frames[0][0]);
	EXPECT_TRUE(server->get_is_mask_locked(workingSet, 1000));
}

TEST_F(VirtualTerminalServerMaskLockTest, AMacroLocksTheMaskWithoutAResponse)
{
	const auto frames = send({ 0xBE, 0x05, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	ASSERT_EQ(1U, frames.size());
	EXPECT_EQ(0xBE, frames[0][0]);
	EXPECT_TRUE(server->get_is_mask_locked(workingSet, 1000));
}

TEST_F(VirtualTerminalServerMaskLockTest, AVersion3VTDoesNotAnswer)
{
	server->version = VirtualTerminalBase::VTVersion::Version3;

	EXPECT_TRUE(send({ 0xBD, 0x01, 0xE8, 0x03, 0x00, 0x00, 0xFF, 0xFF }).empty());
	EXPECT_FALSE(server->get_is_mask_locked(workingSet, 1000));
}

TEST_F(VirtualTerminalServerBusTest, VersionCommandsCheckTheLabelAndUseTheLastStoredVersionForABlankLabel)
{
	ASSERT_TRUE(upload_pool(SELECTABLE_OBJECT_POOL));

	const std::vector<std::uint8_t> storedLabel = { 'A', 'B', '-', '1', '2', '_', '3' };
	CANMessageFrame response = {};
	const auto errorCodeOf = [&](std::uint8_t function) {
		return poll_for_response(*server, testPlugin, function, response) ? static_cast<int>(response.data[5]) : -1;
	};

	// ISO 11783-6:2018 E.4: a blank label overwrites the last stored version, and is an error when there is none
	receive_from_client(internalECU, client, { 0xD0, ' ', ' ', ' ', ' ', ' ', ' ', ' ' });
	const int blankStoreWithoutAVersion = errorCodeOf(0xD0);

	// E.1: '*' and '>' can't be used in a version label (ISO 11783-06-001 Test #5, 5y)
	receive_from_client(internalECU, client, { 0xD0, 'A', 'B', 'C', '1', '2', '*', '>' });
	const int invalidStore = errorCodeOf(0xD0);
	const auto deletesAfterInvalidStore = server->deletedVersionLabels.size();

	receive_from_client(internalECU, client, { 0xD0, 'A', 'B', '-', '1', '2', '_', '3' });
	const int store = errorCodeOf(0xD0);

	// The blank label now overwrites AB-12_3 (5t), instead of storing a second version with a blank label
	server->lastVersionLabel.clear();
	receive_from_client(internalECU, client, { 0xD0, ' ', ' ', ' ', ' ', ' ', ' ', ' ' });
	const int blankStore = errorCodeOf(0xD0);
	const auto blankStoreLabel = server->lastVersionLabel;

	// E.6: a blank label loads the last stored version
	server->lastVersionLabel.clear();
	receive_from_client(internalECU, client, { 0xD1, ' ', ' ', ' ', ' ', ' ', ' ', ' ' });
	poll_for_response(*server, testPlugin, 0xD1, response);
	const auto blankLoadLabel = server->lastVersionLabel;

	// E.8: an invalid label is not correct, and a blank one deletes the last stored version
	receive_from_client(internalECU, client, { 0xD2, 'A', 'B', ':', '1', '2', ' ', ' ' });
	const int invalidDelete = errorCodeOf(0xD2);
	server->lastVersionLabel.clear();
	receive_from_client(internalECU, client, { 0xD2, ' ', ' ', ' ', ' ', ' ', ' ', ' ' });
	const int blankDelete = errorCodeOf(0xD2);
	const auto blankDeleteLabel = server->lastVersionLabel;

	EXPECT_EQ(0x02, blankStoreWithoutAVersion); // Version label is not correct
	EXPECT_EQ(0x02, invalidStore);
	EXPECT_EQ(0U, deletesAfterInvalidStore); // Nothing was stored or replaced
	EXPECT_EQ(0x00, store);
	EXPECT_EQ(0x00, blankStore);
	EXPECT_EQ(storedLabel, blankStoreLabel);
	EXPECT_EQ(storedLabel, blankLoadLabel);
	EXPECT_EQ(0x02, invalidDelete); // Version label is not correct or unknown
	EXPECT_EQ(0x00, blankDelete);
	EXPECT_EQ(storedLabel, blankDeleteLabel);
}

class GraphicModeTestVTServer : public DerivedTestVTServer
{
public:
	using DerivedTestVTServer::DerivedTestVTServer;

	GraphicMode get_graphic_mode() const override
	{
		return graphicMode;
	}

	GraphicMode graphicMode = GraphicMode::TwoHundredFiftySixColour;
};

// The pool of create_pool() has Working Set 0 (active mask 1000), Data Mask 1000, Macro 5 that selects Colour Map 10, Working Set Special Controls 20,
// and the Colour Maps 10 (256 entries, swaps colours 0 and 1), 11 (16 entries, maps 15 to 20), 12 (16 entries, swaps 0 and 1) and 13 (2 entries, swaps 0 and 1)
class VirtualTerminalServerColourMapTest : public VirtualTerminalServerBusTest
{
protected:
	void SetUp() override
	{
		VirtualTerminalServerBusTest::SetUp();
		server.reset();
		graphicModeServer = new GraphicModeTestVTServer(internalECU);
		server.reset(graphicModeServer);
		server->initialize();
		serverToDrain = server.get();
		server->version = VirtualTerminalBase::VTVersion::Version4;
	}

	// Special Controls 20 names initialColourMapID, or the pool has no Special Controls object
	std::vector<std::uint8_t> create_pool(std::uint16_t initialColourMapID, bool withSpecialControls = true) const
	{
		std::vector<std::uint8_t> pool = { 0x11 };
		pool.insert(pool.end(), { 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00 }); // Working Set 0
		pool.insert(pool.end(), { 0xE8, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x00 }); // Data Mask 1000
		pool.insert(pool.end(), { 0x05, 0x00, 0x1C, 0x08, 0x00, 0xBA, 0x0A, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // Macro 5
		if (withSpecialControls)
		{
			pool.insert(pool.end(), { 0x14, 0x00, 0x2F, 0x05, 0x00, static_cast<std::uint8_t>(initialColourMapID & 0xFF), static_cast<std::uint8_t>(initialColourMapID >> 8), 0xFF, 0xFF, 0x00 }); // Working Set Special Controls 20
		}
		add_colour_map(pool, 10, 256, { 1, 0 });
		add_colour_map(pool, 11, 16, { 0, 1 }, 20);
		add_colour_map(pool, 12, 16, { 1, 0 });
		add_colour_map(pool, 13, 2, { 1, 0 });
		return pool;
	}

	// Maps each index to itself, except the first ones and, if lastIndexValue is not 15, index 15
	static void add_colour_map(std::vector<std::uint8_t> &pool, std::uint8_t objectID, std::uint16_t numberOfIndexes, std::initializer_list<std::uint8_t> firstIndexes, std::uint8_t lastIndexValue = 15)
	{
		pool.insert(pool.end(), { objectID, 0x00, 0x27, static_cast<std::uint8_t>(numberOfIndexes & 0xFF), static_cast<std::uint8_t>(numberOfIndexes >> 8) });
		for (std::uint16_t i = 0; i < numberOfIndexes; i++)
		{
			std::uint8_t value = static_cast<std::uint8_t>(i);
			if (i < firstIndexes.size())
			{
				value = *(firstIndexes.begin() + i);
			}
			else if (15 == i)
			{
				value = lastIndexValue;
			}
			pool.push_back(value);
		}
	}

	// Sends the command and returns the 8 data bytes of everything but VT Status messages the VT sent to the clients
	std::vector<std::vector<std::uint8_t>> send(std::initializer_list<std::uint8_t> command)
	{
		std::vector<std::vector<std::uint8_t>> frames;
		CANMessageFrame frame = {};

		receive_from_client(internalECU, client, command);
		CANNetworkManager::CANNetwork.update();
		time_source.update_for_ms(5);
		while (testPlugin.read_frame(frame, 10))
		{
			if ((0xE6 == get_pdu_format(frame)) && (0xFE != frame.data[0]))
			{
				frames.push_back(payload_of(frame));
			}
		}
		return frames;
	}

	std::vector<std::vector<std::uint8_t>> select(std::uint16_t objectID)
	{
		return send({ 0xBA, static_cast<std::uint8_t>(objectID & 0xFF), static_cast<std::uint8_t>(objectID >> 8), 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	}

	static std::vector<std::vector<std::uint8_t>> response(std::uint16_t objectID, std::uint8_t errorCodes)
	{
		return { { 0xBA, static_cast<std::uint8_t>(objectID & 0xFF), static_cast<std::uint8_t>(objectID >> 8), errorCodes, 0xFF, 0xFF, 0xFF, 0xFF } };
	}

	std::uint16_t special_controls_colour_map()
	{
		return std::static_pointer_cast<WorkingSetSpecialControlsObject>(workingSet->get_object_by_id(20))->get_colour_map_object_id();
	}

	GraphicModeTestVTServer *graphicModeServer = nullptr;
	std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet;
};

class VirtualTerminalServerSelectColourMapTest : public VirtualTerminalServerColourMapTest
{
protected:
	void SetUp() override
	{
		VirtualTerminalServerColourMapTest::SetUp();
		ASSERT_TRUE(upload_pool(create_pool(NULL_OBJECT_ID)));
		workingSet = server->get_active_working_set();
		ASSERT_NE(nullptr, workingSet);
		server->get_on_repaint_event_dispatcher().add_listener([this](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) { repaints++; });
		testPlugin.clear_queue();
	}

	std::uint32_t repaints = 0;
};

TEST_F(VirtualTerminalServerSelectColourMapTest, SelectsAColourMapAndRepaints)
{
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_selected_colour_map());

	EXPECT_EQ(response(10, 0x00), select(10));
	EXPECT_EQ(10, workingSet->get_selected_colour_map());
	EXPECT_EQ(1, workingSet->get_mapped_colour_index(0));
	EXPECT_EQ(0, workingSet->get_mapped_colour_index(1));
	EXPECT_EQ(2, workingSet->get_mapped_colour_index(2));
	EXPECT_EQ(255, workingSet->get_mapped_colour_index(255));
	EXPECT_EQ(1.0f, workingSet->get_colour(0).r); // White
	EXPECT_EQ(0.0f, workingSet->get_colour(1).r); // Black
	EXPECT_EQ(1U, repaints);
	EXPECT_EQ(NULL_OBJECT_ID, special_controls_colour_map()); // Only from VT version 6 on
}

TEST_F(VirtualTerminalServerSelectColourMapTest, NullRestoresTheDefaultColourMapping)
{
	select(10);

	EXPECT_EQ(response(NULL_OBJECT_ID, 0x00), select(NULL_OBJECT_ID));
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_selected_colour_map());
	EXPECT_EQ(0, workingSet->get_mapped_colour_index(0));
	EXPECT_EQ(0.0f, workingSet->get_colour(0).r);
	EXPECT_EQ(2U, repaints);
}

TEST_F(VirtualTerminalServerSelectColourMapTest, AnUnknownObjectOrAnObjectThatIsNoColourMapIsAnInvalidObjectID)
{
	select(10);

	EXPECT_EQ(response(77, 0x01), select(77));
	EXPECT_EQ(response(1000, 0x01), select(1000));
	EXPECT_EQ(10, workingSet->get_selected_colour_map());
	EXPECT_EQ(1U, repaints);
}

TEST_F(VirtualTerminalServerSelectColourMapTest, AColourMapWithFewerEntriesThanTheVTHasColoursIsInvalid)
{
	EXPECT_EQ(response(12, 0x02), select(12));
	EXPECT_EQ(response(13, 0x02), select(13));
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_selected_colour_map());
	EXPECT_EQ(0U, repaints);
}

TEST_F(VirtualTerminalServerSelectColourMapTest, A16ColourVTChecksTheFirst16EntriesOnly)
{
	graphicModeServer->graphicMode = VirtualTerminalBase::GraphicMode::SixteenColour;

	EXPECT_EQ(response(11, 0x02), select(11)); // Maps colour 15 to 20, which this VT does not have
	EXPECT_EQ(response(13, 0x02), select(13));
	EXPECT_EQ(response(12, 0x00), select(12));
	EXPECT_EQ(1, workingSet->get_mapped_colour_index(0));
	EXPECT_EQ(response(10, 0x00), select(10));
	EXPECT_EQ(10, workingSet->get_selected_colour_map());
}

TEST_F(VirtualTerminalServerSelectColourMapTest, AMonochromeVTAcceptsATwoEntryColourMap)
{
	graphicModeServer->graphicMode = VirtualTerminalBase::GraphicMode::Monochrome;

	EXPECT_EQ(response(13, 0x00), select(13));
	EXPECT_EQ(1, workingSet->get_mapped_colour_index(0));
	EXPECT_EQ(0, workingSet->get_mapped_colour_index(1));
	EXPECT_EQ(2, workingSet->get_mapped_colour_index(2));
}

TEST_F(VirtualTerminalServerSelectColourMapTest, AMacroSelectsAColourMapWithoutAResponse)
{
	const auto frames = send({ 0xBE, 0x05, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	ASSERT_EQ(1U, frames.size());
	EXPECT_EQ(0xBE, frames[0][0]);
	EXPECT_EQ(10, workingSet->get_selected_colour_map());
}

TEST_F(VirtualTerminalServerSelectColourMapTest, AVersion6VTUpdatesTheWorkingSetSpecialControls)
{
	server->version = VirtualTerminalBase::VTVersion::Version6;

	EXPECT_EQ(response(10, 0x00), select(10));
	EXPECT_EQ(10, special_controls_colour_map());
	EXPECT_EQ(response(NULL_OBJECT_ID, 0x00), select(NULL_OBJECT_ID));
	EXPECT_EQ(NULL_OBJECT_ID, special_controls_colour_map());
}

TEST_F(VirtualTerminalServerSelectColourMapTest, AVersion3VTDoesNotAnswer)
{
	server->version = VirtualTerminalBase::VTVersion::Version3;

	EXPECT_TRUE(select(10).empty());
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_selected_colour_map());
}

TEST_F(VirtualTerminalServerSelectColourMapTest, DeletingTheObjectPoolRestoresTheDefaultColourMapping)
{
	select(10);

	send({ 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_selected_colour_map());
	EXPECT_EQ(0, workingSet->get_mapped_colour_index(0));
}

class VirtualTerminalServerInitialColourMapTest : public VirtualTerminalServerColourMapTest
{
protected:
	// Uploads the pool and records the colour map the working set had when object_pool_parse_finished() ran
	bool upload_pool_and_record_parse_time_colour_map(const std::vector<std::uint8_t> &pool)
	{
		server->onObjectPoolParseFinished = [this](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> parsed) { colourMapWhenParsed = parsed->get_selected_colour_map(); };
		const bool accepted = upload_pool(pool);
		workingSet = server->get_active_working_set();
		return accepted && (nullptr != workingSet);
	}

	// Stores the object pool as a version, deletes it, and loads the stored version
	bool store_and_load_the_object_pool()
	{
		CANMessageFrame response = {};

		if (!send_and_poll({ 0xD0, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, response) || (0x00 != response.data[5]) || server->storedVersion.empty())
		{
			return false;
		}
		server->versionToLoad = server->storedVersion.back();

		if (!send_and_poll({ 0xB2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, response) ||
		    !send_and_poll({ 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, response) ||
		    (0x00 != response.data[5]))
		{
			return false;
		}
		server->run_update();
		workingSet = server->get_active_working_set();
		return nullptr != workingSet;
	}

	std::uint16_t colourMapWhenParsed = NULL_OBJECT_ID;
};

TEST_F(VirtualTerminalServerInitialColourMapTest, AVersion6VTShowsTheFirstRenderingThroughTheSpecialControlsColourMap)
{
	server->version = VirtualTerminalBase::VTVersion::Version6;

	ASSERT_TRUE(upload_pool_and_record_parse_time_colour_map(create_pool(10)));
	EXPECT_EQ(10, workingSet->get_selected_colour_map());
	EXPECT_EQ(1, workingSet->get_mapped_colour_index(0));
	EXPECT_EQ(0, workingSet->get_mapped_colour_index(1));
	EXPECT_EQ(10, colourMapWhenParsed);
}

TEST_F(VirtualTerminalServerInitialColourMapTest, AVersion4VTIgnoresTheSpecialControlsColourMap)
{
	ASSERT_TRUE(upload_pool_and_record_parse_time_colour_map(create_pool(10)));
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_selected_colour_map());
	EXPECT_EQ(0, workingSet->get_mapped_colour_index(0));
}

TEST_F(VirtualTerminalServerInitialColourMapTest, AnInitialColourMapThatIsNotUsableKeepsTheDefaultMappingAndTheObjectPoolIsAccepted)
{
	server->version = VirtualTerminalBase::VTVersion::Version6;

	ASSERT_TRUE(upload_pool_and_record_parse_time_colour_map(create_pool(12))); // Fewer entries than the VT has colours
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_selected_colour_map());
	EXPECT_EQ(0, workingSet->get_mapped_colour_index(0));
	EXPECT_EQ(NULL_OBJECT_ID, colourMapWhenParsed);
}

TEST_F(VirtualTerminalServerInitialColourMapTest, AnInitialColourMapThatIsNoColourMapObjectKeepsTheDefaultMapping)
{
	server->version = VirtualTerminalBase::VTVersion::Version6;

	ASSERT_TRUE(upload_pool_and_record_parse_time_colour_map(create_pool(1000))); // Data Mask 1000
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_selected_colour_map());
	EXPECT_EQ(0, workingSet->get_mapped_colour_index(0));
}

TEST_F(VirtualTerminalServerInitialColourMapTest, ARuntimeUpdateWithoutSpecialControlsKeepsTheColourMapSelectedWithTheCommand)
{
	CANMessageFrame endOfPoolResponse = {};
	server->version = VirtualTerminalBase::VTVersion::Version6;

	ASSERT_TRUE(upload_pool_and_record_parse_time_colour_map(create_pool(NULL_OBJECT_ID, false)));
	ASSERT_EQ(NULL_OBJECT_ID, workingSet->get_selected_colour_map());
	EXPECT_EQ(response(10, 0x00), select(10));

	receive_from_client(internalECU, client, { 0x11, 0x00, 0xF0, 0x15, 0x00, 0x00, 0x00, 0x00 }); // A Number Variable added at runtime
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, endOfPoolResponse));
	EXPECT_EQ(0x00, endOfPoolResponse.data[1]);
	server->run_update();

	EXPECT_NE(nullptr, workingSet->get_object_by_id(0xF000));
	EXPECT_EQ(10, workingSet->get_selected_colour_map());
	EXPECT_EQ(1, workingSet->get_mapped_colour_index(0));
}

TEST_F(VirtualTerminalServerInitialColourMapTest, AStoredVersionKeepsTheColourMapSelectedWithTheCommand)
{
	server->version = VirtualTerminalBase::VTVersion::Version6;
	ASSERT_TRUE(upload_pool_and_record_parse_time_colour_map(create_pool(NULL_OBJECT_ID)));
	ASSERT_EQ(response(10, 0x00), select(10));

	ASSERT_TRUE(store_and_load_the_object_pool());
	EXPECT_EQ(10, special_controls_colour_map());
	EXPECT_EQ(10, workingSet->get_selected_colour_map());
	EXPECT_EQ(1, workingSet->get_mapped_colour_index(0));
}

TEST_F(VirtualTerminalServerInitialColourMapTest, AStoredVersionKeepsTheDefaultMappingSelectedWithTheCommand)
{
	server->version = VirtualTerminalBase::VTVersion::Version6;
	ASSERT_TRUE(upload_pool_and_record_parse_time_colour_map(create_pool(10)));
	ASSERT_EQ(response(NULL_OBJECT_ID, 0x00), select(NULL_OBJECT_ID));

	ASSERT_TRUE(store_and_load_the_object_pool());
	EXPECT_EQ(NULL_OBJECT_ID, special_controls_colour_map());
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_selected_colour_map());
	EXPECT_EQ(0, workingSet->get_mapped_colour_index(0));
}

TEST_F(VirtualTerminalServerMessagingTest, MacroWithMoreThan255CommandsRunsAllOfThem)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0xEC, 0, time_source);
	auto client = test_helpers::force_claim_partnered_control_function(0xED, 0);

	DerivedTestVTServer serverUnderTest(internalECU);
	serverUnderTest.initialize();

	// Number Variable 1, and Macro 5 with 260 Change Numeric Value commands that set it to 0, 1, ... 259.
	// 260 commands of 8 bytes fit the 65535 bytes a macro can hold (ISO 11783-6:2018 Table B.56).
	constexpr std::uint16_t NUMBER_OF_COMMANDS = 260;
	constexpr std::uint16_t MACRO_LENGTH = NUMBER_OF_COMMANDS * 8;
	std::vector<std::uint8_t> pool = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable), 0x00, 0x00, 0x00, 0x00 };
	pool.insert(pool.end(), { 0x05, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Macro), static_cast<std::uint8_t>(MACRO_LENGTH & 0xFF), static_cast<std::uint8_t>(MACRO_LENGTH >> 8) });
	for (std::uint16_t i = 0; i < NUMBER_OF_COMMANDS; i++)
	{
		pool.insert(pool.end(), { static_cast<std::uint8_t>(Macro::Command::ChangeNumericValue), 0x01, 0x00, 0xFF, static_cast<std::uint8_t>(i & 0xFF), static_cast<std::uint8_t>(i >> 8), 0x00, 0x00 });
	}
	auto workingSet = std::make_shared<TestWorkingSet>(client);
	workingSet->add_iop_raw_data(pool);
	workingSet->start_parsing_thread();
	workingSet->join_parsing_thread();
	serverUnderTest.add_managed_working_set(workingSet);

	const auto macro = std::static_pointer_cast<Macro>(workingSet->get_object_by_id(5));
	const auto variable = std::static_pointer_cast<NumberVariable>(workingSet->get_object_by_id(1));
	const bool parsed = (nullptr != macro) && (nullptr != variable);
	const bool ran = parsed && serverUnderTest.execute_macro_for_test(5, workingSet);
	CANHardwareInterface::stop();

	ASSERT_TRUE(parsed);
	EXPECT_EQ(NUMBER_OF_COMMANDS, macro->get_number_of_commands());
	std::vector<std::uint8_t> lastCommand;
	EXPECT_TRUE(macro->get_command_packet(NUMBER_OF_COMMANDS - 1, lastCommand));
	EXPECT_TRUE(ran);
	EXPECT_EQ(NUMBER_OF_COMMANDS - 1U, variable->get_value()); // The last command ran

	CANNetworkManager::CANNetwork.deactivate_control_function(client);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

/// @brief A managed working set whose macros change one string variable, so that a test can see which of them ran
class MacroNestingTest : public VirtualTerminalServerMessagingTest
{
protected:
	void SetUp() override
	{
		VirtualTerminalServerMessagingTest::SetUp();
		stringVariable->set_id(0x1234);
		stringVariable->set_value("  ");
		ASSERT_TRUE(workingSet->add_object(stringVariable));
		server.add_managed_working_set(workingSet);
	}

	void add_macro(std::uint16_t id, const std::vector<std::vector<std::uint8_t>> &commands)
	{
		auto macro = std::make_shared<Macro>();
		macro->set_id(id);
		for (const auto &command : commands)
		{
			ASSERT_TRUE(macro->add_command_packet(command));
		}
		ASSERT_TRUE(workingSet->add_object(macro));
	}

	static std::vector<std::uint8_t> execute(std::uint8_t id)
	{
		return { static_cast<std::uint8_t>(Macro::Command::ExecuteMacro), id, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
	}

	static std::vector<std::uint8_t> set_string(char value)
	{
		return { static_cast<std::uint8_t>(Macro::Command::ChangeStringValue), 0x34, 0x12, 0x02, 0x00, static_cast<std::uint8_t>(value), static_cast<std::uint8_t>(value), 0xFF };
	}

	DerivedTestVTServer server{ test_helpers::create_mock_internal_control_function(0x80) };
	std::shared_ptr<TestWorkingSet> workingSet = std::make_shared<TestWorkingSet>(test_helpers::create_mock_control_function(0x81));
	std::shared_ptr<StringVariable> stringVariable = std::make_shared<StringVariable>();
};

// A circular reference must not recurse until the stack overflows, which would take the VT down for every working set
TEST_F(MacroNestingTest, MacroThatExecutesItselfDoesNotRecurse)
{
	add_macro(1, { set_string('A'), execute(1) });

	EXPECT_TRUE(server.execute_macro_for_test(1, workingSet));
	EXPECT_EQ("AA", stringVariable->get_value());
}

TEST_F(MacroNestingTest, MacrosThatExecuteEachOtherDoNotRecurse)
{
	add_macro(1, { execute(2) });
	add_macro(2, { execute(1), set_string('B') });

	EXPECT_TRUE(server.execute_macro_for_test(1, workingSet));
	EXPECT_EQ("BB", stringVariable->get_value());

	// Nothing is left marked as running, so they run again
	stringVariable->set_value("  ");
	EXPECT_TRUE(server.execute_macro_for_test(2, workingSet));
	EXPECT_EQ("BB", stringVariable->get_value());
}

TEST_F(MacroNestingTest, MacroExecutesAnotherMacro)
{
	add_macro(1, { set_string('A'), execute(2) });
	add_macro(2, { set_string('C') });

	EXPECT_TRUE(server.execute_macro_for_test(1, workingSet));
	EXPECT_EQ("CC", stringVariable->get_value());
}

/// @brief A client connected with a pool of input objects, whose tests set the focus and the open input as the VT application would
/// @details Data Mask 1000 holds Container 10 (Input Boolean 11), Container 12 (Input Boolean 13) and Input Number 20 (variable 30, both value 5),
/// and has Soft Key Mask 500 (Key 501). Data Mask 1001 is empty, and Data Mask 1002 holds Input Number 20 too.
class VirtualTerminalServerOpenInputTest : public VirtualTerminalServerBusTest
{
protected:
	void SetUp() override
	{
		VirtualTerminalServerBusTest::SetUp();
		server->version = VirtualTerminalBase::VTVersion::Version4;

		ASSERT_TRUE(upload_pool({ 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00, 0xE8, 0x03, 0x01, 0x00, 0xF4, 0x01, 0x03, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE9, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x0A, 0x00, 0x03, 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x01, 0x00, 0x0B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0B, 0x00, 0x07, 0x00, 0x0A, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x01, 0x00, 0x0C, 0x00, 0x03, 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x01, 0x00, 0x0D, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0D, 0x00, 0x07, 0x00, 0x0A, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x01, 0x00, 0x14, 0x00, 0x09, 0x0A, 0x00, 0x0A, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x1E, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE8, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1E, 0x00, 0x15, 0x05, 0x00, 0x00, 0x00, 0xEA, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x00, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF4, 0x01, 0x04, 0x00, 0x01, 0x00, 0xF5, 0x01, 0xF5, 0x01, 0x05, 0x00, 0x01, 0x00, 0x00 }));
		workingSet = server->get_active_working_set();
		ASSERT_NE(nullptr, workingSet);
		testPlugin.clear_queue();
	}

	/// @brief Opens the object for input and gives it the focus, as the VT application does
	void open_input(std::uint16_t objectID)
	{
		workingSet->set_object_open_for_input(objectID);
		workingSet->set_object_focus(objectID);
	}

	// Everything the VT sent to the clients since the last read, in the order it was sent
	std::vector<CANMessageFrame> read_vt_frames()
	{
		std::vector<CANMessageFrame> frames;
		CANMessageFrame frame = {};

		CANNetworkManager::CANNetwork.update();
		time_source.update_for_ms(5);
		while (testPlugin.read_frame(frame, 10))
		{
			if (0xE6 == get_pdu_format(frame))
			{
				frames.push_back(frame);
			}
		}
		return frames;
	}

	std::vector<CANMessageFrame> send(std::initializer_list<std::uint8_t> command)
	{
		receive_from_client(internalECU, client, command);
		return read_vt_frames();
	}

	// The objects replace the ones with the same IDs in the pool the client already loaded
	void send_pool_update(std::vector<std::uint8_t> objects)
	{
		objects.insert(objects.begin(), 0x11);
		receive_tp_from_client(internalECU, client, objects);
		receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	}

	bool pool_update_succeeded()
	{
		CANMessageFrame response = {};
		return poll_for_response(*server, testPlugin, 0x12, response) && (0x00 == response.data[1]);
	}

	static std::vector<std::uint8_t> functions_of(const std::vector<CANMessageFrame> &frames)
	{
		std::vector<std::uint8_t> functions;
		for (const auto &frame : frames)
		{
			functions.push_back(frame.data[0]);
		}
		return functions;
	}

	std::uint32_t input_number_value() const
	{
		return std::static_pointer_cast<InputNumber>(workingSet->get_object_by_id(20))->get_value();
	}

	std::uint16_t input_number_width() const
	{
		return std::static_pointer_cast<InputNumber>(workingSet->get_object_by_id(20))->get_width();
	}

	// Replaces Input Number 20 on Data Mask 1000 by Output List 40, whose only item is Input Number 20
	void show_input_number_20_through_output_list_40()
	{
		send_pool_update({ 0x28, 0x00, 0x25, 0x0A, 0x00, 0x0A, 0x00, 0xFF, 0xFF, 0x00, 0x01, 0x00, 0x14, 0x00, // Output List 40
		                   0xE8,
		                   0x03,
		                   0x01,
		                   0x00,
		                   0xF4,
		                   0x01,
		                   0x03,
		                   0x00,
		                   0x0A,
		                   0x00,
		                   0x00,
		                   0x00,
		                   0x00,
		                   0x00,
		                   0x0C,
		                   0x00,
		                   0x00,
		                   0x00,
		                   0x00,
		                   0x00,
		                   0x28,
		                   0x00,
		                   0x00,
		                   0x00,
		                   0x00,
		                   0x00 }); // Data Mask 1000 with Output List 40 in place of Input Number 20
		ASSERT_TRUE(pool_update_succeeded());
		EXPECT_TRUE(read_vt_frames().empty());
	}

	// Alarm Mask 50, String Variable 60 ("AB"), String Variable 61 (a WideString of 3 characters), Font Attributes 70
	void add_command_check_objects()
	{
		send_pool_update({ 0x32, 0x00, 0x02, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x3C, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::StringVariable), 0x02, 0x00, 'A', 'B', 0x3D, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::StringVariable), 0x08, 0x00, 0xFF, 0xFE, 'x', 0x00, 'y', 0x00, 'z', 0x00, 0x46, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::FontAttributes), 0x00, 0x00, 0x00, 0x00, 0x00 });
		ASSERT_TRUE(pool_update_succeeded());
		EXPECT_TRUE(read_vt_frames().empty());
	}

	std::string string_variable_value(std::uint16_t objectID) const
	{
		return std::static_pointer_cast<StringVariable>(workingSet->get_object_by_id(objectID))->get_value();
	}

	const std::vector<std::uint8_t> inputNumber20 = { 0x14, 0x00, 0x09, 0x0A, 0x00, 0x0A, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x1E, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE8, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x01, 0x00 };

	std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet;
};

TEST_F(VirtualTerminalServerOpenInputTest, PoolUpdateCannotGiveTheWorkingSetIdToAnotherObjectType)
{
	// Number Variable 31, then a Number Variable with the Working Set's ID
	send_pool_update({ 0x1F, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable), 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable), 0x2A, 0x00, 0x00, 0x00 });

	CANMessageFrame response = {};
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));
	EXPECT_EQ(0x01, response.data[1]); // There are errors in the object pool
	// The faulting object is the Number Variable that would replace the Working Set
	EXPECT_EQ(0, response.data[4] | (response.data[5] << 8));
	// The failed update deleted the whole pool, so no object has the Working Set's ID
	EXPECT_EQ(nullptr, workingSet->get_working_set_object());
	EXPECT_EQ(nullptr, workingSet->get_object_by_id(0));
}

TEST_F(VirtualTerminalServerOpenInputTest, PoolUpdateCannotChangeTheTypeOfAnUnreferencedObject)
{
	// Number Variables 31 and 32, which no other object refers to
	send_pool_update({ 0x1F, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable), 0x07, 0x00, 0x00, 0x00, 0x20, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable), 0x08, 0x00, 0x00, 0x00 });
	ASSERT_TRUE(pool_update_succeeded());
	ASSERT_NE(nullptr, workingSet->get_object_by_id(32));

	// Number Variable 32 again, then a String Variable "AB" with ID 31. The pool would still be valid, so only the replaced type is wrong
	send_pool_update({ 0x20, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable), 0x09, 0x00, 0x00, 0x00, 0x1F, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::StringVariable), 0x02, 0x00, 0x41, 0x42 });

	CANMessageFrame response = {};
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));
	EXPECT_EQ(0x01, response.data[1]); // There are errors in the object pool
	EXPECT_EQ(31, response.data[4] | (response.data[5] << 8)); // The String Variable is the faulting object
}

TEST_F(VirtualTerminalServerOpenInputTest, AFailedUpdateDeletesThePoolAndTheWorkingSetCanTransferItAgain)
{
	std::vector<std::string> order;
	server->onObjectPoolDeleted = [&](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> deleted) {
		order.push_back(describe_hook_call("deleted", deleted));
	};
	server->onSuspendWorkingSet = [&](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> suspended) {
		order.push_back(describe_hook_call("suspended", suspended));
	};

	// Container 6 with child 7, then object 7 of an unknown type
	send_pool_update({ 0x06, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container), 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x01, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0x00, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00 });
	CANMessageFrame response = {};
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));
	EXPECT_EQ(0x01, response.data[1]); // Error in object pool
	EXPECT_EQ(6, response.data[2] | (response.data[3] << 8)); // Parent of the faulting object
	EXPECT_EQ(7, response.data[4] | (response.data[5] << 8)); // Faulting object
	EXPECT_EQ(0x0C, response.data[6]); // Any other error, and the pool was deleted

	// The pool from before the update is gone too, and the working set is no longer active (ISO 11783-6:2018 C.2.6)
	EXPECT_EQ(nullptr, server->get_active_working_set());
	EXPECT_FALSE(workingSet->get_any_object_pools());
	EXPECT_EQ(nullptr, workingSet->get_object_by_id(20));
	EXPECT_EQ((std::vector<std::string>{ describe_hook_call("deleted", workingSet), describe_hook_call("suspended", workingSet) }), order);

	// The working set transfers its pool again from the start (C.2.2 c) 4))
	receive_tp_from_client(internalECU, client, SELECTABLE_OBJECT_POOL);
	receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));
	EXPECT_EQ(0x00, response.data[1]);
	EXPECT_NE(nullptr, workingSet->get_working_set_object());
}

TEST_F(VirtualTerminalServerOpenInputTest, DisablingTheOpenInputIsRefused)
{
	workingSet->set_object_open_for_input(20);

	const auto frames = send({ 0xA1, 0x14, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Disable Input Number 20

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA1 }), functions_of(frames));
	EXPECT_EQ(0x08, frames[0].data[4]); // Input object is being modified
	EXPECT_TRUE(std::static_pointer_cast<InputNumber>(workingSet->get_object_by_id(20))->get_option2(InputNumber::Options2::Enabled));
}

TEST_F(VirtualTerminalServerOpenInputTest, SelectingAnotherObjectWhileAnInputIsOpenIsRefused)
{
	open_input(20);

	const auto frames = send({ 0xA2, 0x0B, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // Select Input Boolean 11

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA2 }), functions_of(frames));
	EXPECT_EQ(0x08, frames[0].data[4]); // Another field is being modified
	EXPECT_EQ(20, workingSet->get_object_focus());
}

TEST_F(VirtualTerminalServerOpenInputTest, SelectInputObjectFailsWhileAUserLayoutDataMaskIsShown)
{
	server->userLayoutShown = true;
	const auto focusBefore = workingSet->get_object_focus();

	const auto frames = send({ 0xA2, 0x0B, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // Select Input Boolean 11

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA2 }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[3]); // Not selected
	EXPECT_EQ(0x10, frames[0].data[4]); // Any other error
	EXPECT_EQ(focusBefore, workingSet->get_object_focus());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangingTheValueOfTheOpenInputIsRefused)
{
	workingSet->set_object_open_for_input(20);

	const auto frames = send({ 0xA8, 0x14, 0x00, 0xFF, 0x07, 0x00, 0x00, 0x00 }); // Set Input Number 20 to 7

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA8 }), functions_of(frames));
	EXPECT_EQ(0x04, frames[0].data[3]); // Value in use
	EXPECT_EQ(5U, input_number_value());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangingTheVariableOfTheOpenInputIsRefused)
{
	workingSet->set_object_open_for_input(20);

	const auto frames = send({ 0xA8, 0x1E, 0x00, 0xFF, 0x08, 0x00, 0x00, 0x00 }); // Set Number Variable 30 to 8

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA8 }), functions_of(frames));
	EXPECT_EQ(0x04, frames[0].data[3]); // Value in use
	EXPECT_EQ(5U, std::static_pointer_cast<NumberVariable>(workingSet->get_object_by_id(30))->get_value());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangingTheValueOfTheOpenInputIsAcceptedFromVTVersion6)
{
	server->version = VirtualTerminalBase::VTVersion::Version6;
	workingSet->set_object_open_for_input(20);

	const auto frames = send({ 0xA8, 0x14, 0x00, 0xFF, 0x07, 0x00, 0x00, 0x00 }); // Set Input Number 20 to 7

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA8 }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[3]);
	EXPECT_EQ(7U, input_number_value());
}

TEST_F(VirtualTerminalServerOpenInputTest, DisablingTheFocusedObjectDeselectsItAfterTheResponse)
{
	workingSet->set_object_focus(11);

	const auto frames = send({ 0xA1, 0x0B, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Disable Input Boolean 11

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA1, 0x03 }), functions_of(frames));
	EXPECT_EQ(0x0B, frames[1].data[1]);
	EXPECT_EQ(0x00, frames[1].data[2]);
	EXPECT_EQ(0x00, frames[1].data[3]); // Not selected
	EXPECT_EQ(0x00, frames[1].data[4]); // Not open for input
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_focus());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangingTheActiveMaskDeselectsTheFocusedObjectBeforeTheResponse)
{
	workingSet->set_object_focus(11);

	const auto frames = send({ 0xAD, 0x00, 0x00, 0xE9, 0x03, 0xFF, 0xFF, 0xFF }); // Change the active mask to Data Mask 1001

	ASSERT_EQ((std::vector<std::uint8_t>{ 0x03, 0xAD }), functions_of(frames));
	EXPECT_EQ(0x0B, frames[0].data[1]);
	EXPECT_EQ(0x00, frames[0].data[3]);
	EXPECT_EQ(0x00, frames[1].data[3]);
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_focus());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangingTheActiveMaskAbortsTheOpenInputEvenWhenTheNewMaskShowsIt)
{
	open_input(20);

	const auto frames = send({ 0xAD, 0x00, 0x00, 0xEA, 0x03, 0xFF, 0xFF, 0xFF }); // Change the active mask to Data Mask 1002, which shows Input Number 20 too

	ASSERT_EQ((std::vector<std::uint8_t>{ 0x04, 0x03, 0xAD }), functions_of(frames));
	EXPECT_EQ(20, frames[0].data[1]);
	EXPECT_EQ(0x00, frames[0].data[3]);
	EXPECT_EQ(20, frames[1].data[1]);
	EXPECT_EQ(0x00, frames[1].data[2]);
	EXPECT_EQ(0x00, frames[1].data[3]);
	EXPECT_EQ(0x00, frames[2].data[3]);
	EXPECT_EQ(1, server->abortInputCount);
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_open_for_input());
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_focus());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangingToTheSameMaskKeepsTheOpenInput)
{
	open_input(20);

	const auto frames = send({ 0xAD, 0x00, 0x00, 0xE8, 0x03, 0xFF, 0xFF, 0xFF }); // Change the active mask to Data Mask 1000

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAD }), functions_of(frames));
	EXPECT_EQ(0, server->abortInputCount);
	EXPECT_EQ(20, workingSet->get_object_open_for_input());
}

TEST_F(VirtualTerminalServerOpenInputTest, HidingTheContainerOfTheFocusedObjectDeselectsIt)
{
	workingSet->set_object_focus(11);

	const auto frames = send({ 0xA0, 0x0A, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Hide Container 10

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA0, 0x03 }), functions_of(frames));
	EXPECT_EQ(0x0B, frames[1].data[1]);
	EXPECT_EQ(0x00, frames[1].data[3]);
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_focus());
}

TEST_F(VirtualTerminalServerOpenInputTest, HidingAContainerThatDoesNotHoldTheFocusedObjectSendsNoDeselect)
{
	workingSet->set_object_focus(11);

	const auto frames = send({ 0xA0, 0x0C, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Hide Container 12

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA0 }), functions_of(frames));
	EXPECT_EQ(11, workingSet->get_object_focus());
}

TEST_F(VirtualTerminalServerOpenInputTest, CommandsThatRepeatTheCurrentStateDoNotRepaint)
{
	std::uint32_t repaints = 0;
	server->get_on_repaint_event_dispatcher().add_listener([&repaints](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) { repaints++; });

	// Working sets often send their state cyclically, so most of these commands change nothing
	const auto showShownFrames = send({ 0xA0, 0x0A, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }); // Show Container 10, which is shown
	EXPECT_EQ(0U, repaints);
	const auto hideFrames = send({ 0xA0, 0x0A, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Hide Container 10
	EXPECT_EQ(1U, repaints);
	const auto hideHiddenFrames = send({ 0xA0, 0x0A, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Hide Container 10 again
	EXPECT_EQ(1U, repaints);
	const auto sameValueFrames = send({ 0xA8, 0x14, 0x00, 0xFF, 0x05, 0x00, 0x00, 0x00 }); // Set Input Number 20 to 5, its value
	EXPECT_EQ(1U, repaints);
	const auto newValueFrames = send({ 0xA8, 0x14, 0x00, 0xFF, 0x07, 0x00, 0x00, 0x00 }); // Set Input Number 20 to 7
	EXPECT_EQ(2U, repaints);
	const auto repeatedValueFrames = send({ 0xA8, 0x14, 0x00, 0xFF, 0x07, 0x00, 0x00, 0x00 }); // Set Input Number 20 to 7 again
	EXPECT_EQ(2U, repaints);

	// Every command is still answered without an error
	for (const auto &frames : { showShownFrames, hideFrames, hideHiddenFrames })
	{
		ASSERT_FALSE(frames.empty());
		EXPECT_EQ(0xA0, frames[0].data[0]);
		EXPECT_EQ(0x00, frames[0].data[4]);
	}
	for (const auto &frames : { sameValueFrames, newValueFrames, repeatedValueFrames })
	{
		ASSERT_EQ((std::vector<std::uint8_t>{ 0xA8 }), functions_of(frames));
		EXPECT_EQ(0x00, frames[0].data[3]);
	}
	EXPECT_TRUE(std::static_pointer_cast<Container>(workingSet->get_object_by_id(10))->get_hidden());
	EXPECT_EQ(7U, input_number_value());
}

TEST_F(VirtualTerminalServerOpenInputTest, OtherCommandsThatRepeatTheCurrentStateDoNotRepaint)
{
	add_command_check_objects();
	std::uint32_t repaints = 0;
	server->get_on_repaint_event_dispatcher().add_listener([&repaints](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) { repaints++; });

	// Each command is sent with the current state, then a new one, then the new one again: only the second repaints
	auto inputNumber = std::static_pointer_cast<InputNumber>(workingSet->get_object_by_id(20));
	const std::uint8_t enabled = inputNumber->get_option2(InputNumber::Options2::Enabled) ? 0x01 : 0x00;
	const std::uint8_t toggled = (0x01 == enabled) ? 0x00 : 0x01;
	std::vector<std::vector<CANMessageFrame>> enableFrames;
	for (const std::uint8_t state : { enabled, toggled, toggled })
	{
		enableFrames.push_back(send({ 0xA1, 0x14, 0x00, state, 0xFF, 0xFF, 0xFF, 0xFF })); // Enable/Disable Input Number 20
	}
	EXPECT_EQ(1U, repaints);
	EXPECT_EQ(0x01 == toggled, inputNumber->get_option2(InputNumber::Options2::Enabled));

	std::vector<std::vector<CANMessageFrame>> stringFrames;
	stringFrames.push_back(send({ 0xB3, 0x3C, 0x00, 0x02, 0x00, 'A', 'B', 0xFF })); // Change String Value of String Variable 60 to "AB", its value
	stringFrames.push_back(send({ 0xB3, 0x3C, 0x00, 0x02, 0x00, 'C', 'D', 0xFF })); // to "CD"
	stringFrames.push_back(send({ 0xB3, 0x3C, 0x00, 0x01, 0x00, 'C', 0xFF, 0xFF })); // to "C", which is padded to "C "
	stringFrames.push_back(send({ 0xB3, 0x3C, 0x00, 0x02, 0x00, 'C', ' ', 0xFF })); // to "C " again
	EXPECT_EQ(3U, repaints);
	EXPECT_EQ("C ", string_variable_value(60));

	std::vector<std::vector<CANMessageFrame>> positionFrames;
	for (const std::uint8_t x : { 0x00, 0x05, 0x05 })
	{
		receive_tp_from_client(internalECU, client, { 0xB4, 0xE8, 0x03, 0x0A, 0x00, x, 0x00, 0x00, 0x00 }); // Change Child Position of Container 10 in Data Mask 1000
		positionFrames.push_back(read_vt_frames());
	}
	EXPECT_EQ(4U, repaints);

	std::vector<std::vector<CANMessageFrame>> attributeFrames;
	for (const std::uint8_t colour : { 0x00, 0x05, 0x05 })
	{
		attributeFrames.push_back(send({ 0xAF, 0xE8, 0x03, 0x01, colour, 0x00, 0x00, 0x00 })); // Change Attribute: background colour of Data Mask 1000
	}
	EXPECT_EQ(5U, repaints);

	// Every command is still answered without an error
	for (const auto &frames : enableFrames)
	{
		ASSERT_FALSE(frames.empty());
		EXPECT_EQ(0xA1, frames[0].data[0]);
		EXPECT_EQ(0x00, frames[0].data[4]);
	}
	for (const auto &frames : stringFrames)
	{
		ASSERT_FALSE(frames.empty());
		EXPECT_EQ(0xB3, frames[0].data[0]);
		EXPECT_EQ(0x00, frames[0].data[5]);
	}
	for (const auto &frames : positionFrames)
	{
		ASSERT_FALSE(frames.empty());
		EXPECT_EQ(0xB4, frames[0].data[0]);
		EXPECT_EQ(0x00, frames[0].data[5]);
	}
	for (const auto &frames : attributeFrames)
	{
		ASSERT_FALSE(frames.empty());
		EXPECT_EQ(0xAF, frames[0].data[0]);
		EXPECT_EQ(0x00, frames[0].data[4]);
	}
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangingTheSoftKeyMaskDeselectsTheFocusedKey)
{
	workingSet->set_object_focus(501);

	const auto frames = send({ 0xAE, 0x01, 0xE8, 0x03, 0xFF, 0xFF, 0xFF, 0xFF }); // Remove the soft key mask of Data Mask 1000

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAE, 0x03 }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[5]);
	EXPECT_EQ(0xF5, frames[1].data[1]);
	EXPECT_EQ(0x01, frames[1].data[2]);
	EXPECT_EQ(0x00, frames[1].data[3]);
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_focus());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangingTheSoftKeyMaskAttributeDeselectsTheFocusedKey)
{
	workingSet->set_object_focus(501);

	const auto frames = send({ 0xAF, 0xE8, 0x03, 0x02, 0xFF, 0xFF, 0x00, 0x00 }); // Set the soft key mask attribute of Data Mask 1000 to none

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAF, 0x03 }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[4]);
	EXPECT_EQ(0xF5, frames[1].data[1]);
	EXPECT_EQ(0x01, frames[1].data[2]);
	EXPECT_EQ(0x00, frames[1].data[3]);
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_focus());
}

TEST_F(VirtualTerminalServerOpenInputTest, ReplacingTheOpenInputInAPoolUpdateAbortsIt)
{
	open_input(20);

	send_pool_update(inputNumber20);
	ASSERT_TRUE(pool_update_succeeded());
	const auto frames = read_vt_frames();

	ASSERT_EQ((std::vector<std::uint8_t>{ 0x04, 0x03 }), functions_of(frames));
	EXPECT_EQ(20, frames[0].data[1]);
	EXPECT_EQ(0x00, frames[0].data[3]);
	EXPECT_EQ(20, frames[1].data[1]);
	EXPECT_EQ(1, server->abortInputCount);
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_open_for_input());
}

TEST_F(VirtualTerminalServerOpenInputTest, UpdatingThePoolWithoutTheOpenInputKeepsIt)
{
	open_input(20);

	send_pool_update({ 0x0C, 0x00, 0x03, 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x01, 0x00, 0x0D, 0x00, 0x00, 0x00, 0x00, 0x00 }); // Container 12 again
	ASSERT_TRUE(pool_update_succeeded());

	EXPECT_TRUE(read_vt_frames().empty());
	EXPECT_EQ(0, server->abortInputCount);
	EXPECT_EQ(20, workingSet->get_object_open_for_input());
}

TEST_F(VirtualTerminalServerOpenInputTest, InputOpenedWhileThePoolParsesIsKept)
{
	open_input(20);

	send_pool_update(inputNumber20);
	for (std::uint_fast16_t attempt = 0; (attempt < 1000) && (VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Success != workingSet->get_object_pool_processing_state()); attempt++)
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
	ASSERT_EQ(VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Success, workingSet->get_object_pool_processing_state());

	// The operator closes Input Number 20 and opens Input Boolean 11 before the server handles the parse result
	open_input(11);
	ASSERT_TRUE(pool_update_succeeded());

	EXPECT_TRUE(read_vt_frames().empty());
	EXPECT_EQ(0, server->abortInputCount);
	EXPECT_EQ(11, workingSet->get_object_open_for_input());
	EXPECT_EQ(11, workingSet->get_object_focus());
}

TEST_F(VirtualTerminalServerOpenInputTest, AppThatDoesNotReportTheOpenInputGetsOneDeselectAndOneEsc)
{
	workingSet->set_object_focus(20);
	server->inputOpenOnlyInApp = 20;

	const auto frames = send({ 0xAD, 0x00, 0x00, 0xE9, 0x03, 0xFF, 0xFF, 0xFF }); // Change the active mask to Data Mask 1001

	ASSERT_EQ((std::vector<std::uint8_t>{ 0x03, 0x04, 0xAD }), functions_of(frames));
	EXPECT_EQ(20, frames[0].data[1]);
	EXPECT_EQ(0x00, frames[0].data[2]);
	EXPECT_EQ(0x00, frames[0].data[3]);
	EXPECT_EQ(20, frames[1].data[1]);
	EXPECT_EQ(0x00, frames[1].data[2]);
	EXPECT_EQ(1, server->abortInputCount);
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_focus());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangingAnAttributeOfTheOpenInputIsRefused)
{
	workingSet->set_object_open_for_input(20);

	const auto frames = send({ 0xAF, 0x14, 0x00, 0x01, 0x0B, 0x00, 0x00, 0x00 }); // Set the width of Input Number 20 to 11

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAF }), functions_of(frames));
	EXPECT_EQ(0x08, frames[0].data[4]); // Value in use
	EXPECT_EQ(10U, input_number_width());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangingAnAttributeOfTheOpenInputIsAcceptedFromVTVersion6)
{
	server->version = VirtualTerminalBase::VTVersion::Version6;
	workingSet->set_object_open_for_input(20);

	const auto frames = send({ 0xAF, 0x14, 0x00, 0x01, 0x0B, 0x00, 0x00, 0x00 }); // Set the width of Input Number 20 to 11

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAF }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[4]);
	EXPECT_EQ(11U, input_number_width());
}

TEST_F(VirtualTerminalServerOpenInputTest, ReplacingTheListItemThatHoldsTheOpenInputAbortsIt)
{
	show_input_number_20_through_output_list_40();
	open_input(20);

	const auto frames = send({ 0xB1, 0x28, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Set item 0 of Output List 40 to empty

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xB1, 0x04, 0x03 }), functions_of(frames));
	EXPECT_EQ(20, frames[2].data[1]);
	EXPECT_EQ(1, server->abortInputCount);
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_open_for_input());
}

TEST_F(VirtualTerminalServerOpenInputTest, ReplacingAListItemThatDoesNotHoldTheOpenInputKeepsIt)
{
	show_input_number_20_through_output_list_40();
	open_input(11);

	const auto frames = send({ 0xB1, 0x28, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Set item 0 of Output List 40 to empty

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xB1 }), functions_of(frames));
	EXPECT_EQ(0, server->abortInputCount);
	EXPECT_EQ(11, workingSet->get_object_open_for_input());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangingAListItemOfTheOpenInputListIsAccepted)
{
	// Container 12 on Data Mask 1000 now holds Input List 50 (variable 30, value 0) with the items Container 10 and empty
	send_pool_update({ 0x0C, 0x00, 0x03, 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x01, 0x00, 0x32, 0x00, 0x00, 0x00, 0x00, 0x00, 0x32, 0x00, 0x0A, 0x0A, 0x00, 0x0A, 0x00, 0x1E, 0x00, 0x00, 0x02, 0x01, 0x00, 0x0A, 0x00, 0xFF, 0xFF });
	ASSERT_TRUE(pool_update_succeeded());
	testPlugin.clear_queue();
	open_input(50);

	auto frames = send({ 0xB1, 0x32, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Set item 0 of Input List 50 to empty

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xB1 }), functions_of(frames));
	EXPECT_EQ(0x32, frames[0].data[1]);
	EXPECT_EQ(0x00, frames[0].data[3]);
	EXPECT_EQ(0xFF, frames[0].data[4]);
	EXPECT_EQ(0xFF, frames[0].data[5]);
	EXPECT_EQ(0x00, frames[0].data[6]); // No error, also in VT version 4
	auto inputList = std::static_pointer_cast<InputList>(workingSet->get_object_by_id(50));
	EXPECT_EQ(NULL_OBJECT_ID, inputList->get_child_id(0));
	EXPECT_EQ(50, workingSet->get_object_open_for_input());

	frames = send({ 0xB1, 0x32, 0x00, 0x01, 0x0A, 0x00, 0xFF, 0xFF }); // Set the empty item 1 of Input List 50 to Container 10

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xB1 }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[6]);
	EXPECT_EQ(10, inputList->get_child_id(1));
}

TEST_F(VirtualTerminalServerOpenInputTest, CommandsAreOnlyProcessedInUpdate)
{
	std::uint32_t repaints = 0;
	server->get_on_repaint_event_dispatcher().add_listener([&repaints](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) { repaints++; });

	receive_from_client_without_processing(internalECU, client, { 0xA8, 0x14, 0x00, 0xFF, 0x07, 0x00, 0x00, 0x00 }); // Change Numeric Value, Input Number 20 to 7
	const auto framesBefore = read_vt_frames();

	EXPECT_TRUE(functions_of(framesBefore).empty());
	EXPECT_EQ(5U, input_number_value());
	EXPECT_EQ(0U, repaints);

	server->run_update();
	const auto framesAfter = read_vt_frames();

	EXPECT_EQ((std::vector<std::uint8_t>{ 0xA8 }), functions_of(framesAfter));
	EXPECT_EQ(7U, input_number_value());
	EXPECT_GT(repaints, 0U);
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangePriorityChangesTheAlarmMask)
{
	add_command_check_objects();
	ASSERT_EQ(AlarmMask::Priority::High, std::static_pointer_cast<AlarmMask>(workingSet->get_object_by_id(50))->get_mask_priority());

	const auto frames = send({ 0xB0, 0x32, 0x00, 0x02, 0xFF, 0xFF, 0xFF, 0xFF }); // Alarm Mask 50 to low priority

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xB0 }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[4]);
	EXPECT_EQ(AlarmMask::Priority::Low, std::static_pointer_cast<AlarmMask>(workingSet->get_object_by_id(50))->get_mask_priority());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangePriorityRepaints)
{
	add_command_check_objects();
	std::uint32_t repaints = 0;
	server->get_on_repaint_event_dispatcher().add_listener([&repaints](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) { repaints++; });

	send({ 0xB0, 0x32, 0x00, 0x02, 0xFF, 0xFF, 0xFF, 0xFF });

	EXPECT_EQ(1U, repaints);
}

TEST_F(VirtualTerminalServerOpenInputTest, SelectingNullWithTheFocusOptionRemovesTheFocus)
{
	workingSet->set_object_focus(11);
	std::uint32_t focusEvents = 0;
	std::uint16_t lastFocusedObject = 11;
	server->get_on_focus_object_event_dispatcher().add_listener([&focusEvents, &lastFocusedObject](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::uint16_t objectID, bool) {
		focusEvents++;
		lastFocusedObject = objectID;
	});

	const auto frames = send({ 0xA2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA2 }), functions_of(frames));
	EXPECT_EQ(0xFF, frames[0].data[1]);
	EXPECT_EQ(0xFF, frames[0].data[2]);
	EXPECT_EQ(0x00, frames[0].data[3]);
	EXPECT_EQ(0x00, frames[0].data[4]);
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_focus());
	EXPECT_EQ(1U, focusEvents);
	EXPECT_EQ(NULL_OBJECT_ID, lastFocusedObject);
}

TEST_F(VirtualTerminalServerOpenInputTest, SelectingNullWhileAnInputIsOpenIsRefused)
{
	open_input(20);

	const auto frames = send({ 0xA2, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA2 }), functions_of(frames));
	EXPECT_EQ(0x08, frames[0].data[4]); // Another field is being modified
	EXPECT_EQ(20, workingSet->get_object_focus());
}

TEST_F(VirtualTerminalServerOpenInputTest, SelectingNullWithTheOpenOptionIsRefused)
{
	workingSet->set_object_focus(11);

	const auto frames = send({ 0xA2, 0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0xFF, 0xFF });

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA2 }), functions_of(frames));
	EXPECT_EQ(0x20, frames[0].data[4]); // Invalid option value
	EXPECT_EQ(11, workingSet->get_object_focus());
}

TEST_F(VirtualTerminalServerOpenInputTest, InputOpenedBySelectInputObjectIsClosedByTheESCCommand)
{
	bool openRequested = false;
	server->get_on_focus_object_event_dispatcher().add_listener([&openRequested](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::uint16_t, bool openForInput) {
		openRequested = openForInput;
	});

	const auto openFrames = send({ 0xA2, 0x14, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Open Input Number 20 for data input
	const std::uint16_t openAfterSelect = workingSet->get_object_open_for_input();
	const auto escFrames = send({ 0x92, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA2 }), functions_of(openFrames));
	EXPECT_EQ(0x02, openFrames[0].data[3]); // Opened for edit
	EXPECT_EQ(0x00, openFrames[0].data[4]);
	EXPECT_TRUE(openRequested);
	EXPECT_EQ(20, openAfterSelect);
	ASSERT_EQ((std::vector<std::uint8_t>{ 0x03, 0x92 }), functions_of(escFrames));
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x92, 0x14, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(escFrames[1]));
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_open_for_input());
}

TEST_F(VirtualTerminalServerOpenInputTest, ESCCommandClosesAnInputTheApplicationDidNotAbort)
{
	server->abortInputFindsNothing = true;
	send({ 0xA2, 0x14, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Open Input Number 20 for data input

	const auto escFrames = send({ 0x92, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	const std::uint16_t openAfterESC = workingSet->get_object_open_for_input();
	const auto selectFrames = send({ 0xA2, 0x0B, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Open Input Boolean 11

	ASSERT_FALSE(escFrames.empty());
	EXPECT_EQ((std::vector<std::uint8_t>{ 0x92, 0x14, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }), payload_of(escFrames.back()));
	EXPECT_EQ(NULL_OBJECT_ID, openAfterESC);
	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA2 }), functions_of(selectFrames));
	EXPECT_EQ(0x00, selectFrames[0].data[4]); // Not refused because another field is open
	EXPECT_EQ(11, workingSet->get_object_open_for_input());
}

TEST_F(VirtualTerminalServerOpenInputTest, InputOpenedBySelectInputObjectCannotBeDisabled)
{
	send({ 0xA2, 0x14, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Open Input Number 20 for data input

	const auto frames = send({ 0xA1, 0x14, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Disable it

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA1 }), functions_of(frames));
	EXPECT_EQ(0x08, frames[0].data[4]); // Input object is being modified
	EXPECT_TRUE(std::static_pointer_cast<InputNumber>(workingSet->get_object_by_id(20))->get_option2(InputNumber::Options2::Enabled));
	EXPECT_EQ(20, workingSet->get_object_focus());
	EXPECT_EQ(20, workingSet->get_object_open_for_input());
}

TEST_F(VirtualTerminalServerOpenInputTest, InputTheApplicationDoesNotOpenIsReportedSelected)
{
	server->get_on_focus_object_event_dispatcher().add_listener([](std::shared_ptr<VirtualTerminalServerManagedWorkingSet> ws, std::uint16_t, bool) {
		ws->set_object_open_for_input(NULL_OBJECT_ID);
	});

	const auto frames = send({ 0xA2, 0x0B, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }); // Open Input Boolean 11 for data input
	const auto escFrames = send({ 0x92, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA2 }), functions_of(frames));
	EXPECT_EQ(0x01, frames[0].data[3]); // Selected
	EXPECT_EQ(0x00, frames[0].data[4]);
	EXPECT_EQ(11, workingSet->get_object_focus());
	ASSERT_FALSE(escFrames.empty());
	EXPECT_EQ(0x92, escFrames.back().data[0]);
	EXPECT_EQ(0x01, escFrames.back().data[3]); // No input field is open
}

TEST_F(VirtualTerminalServerOpenInputTest, SelectInputObjectWithTheFocusOptionOpensNoInput)
{
	const auto frames = send({ 0xA2, 0x14, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }); // Select Input Number 20

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xA2 }), functions_of(frames));
	EXPECT_EQ(0x01, frames[0].data[3]); // Selected
	EXPECT_EQ(20, workingSet->get_object_focus());
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_open_for_input());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangeStringValueLongerThanTheObjectIsRefused)
{
	add_command_check_objects();

	const auto frames = send({ 0xB3, 0x3C, 0x00, 0x03, 0x00, 'X', 'Y', 'Z' }); // 3 bytes into String Variable 60, which holds 2

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xB3 }), functions_of(frames));
	EXPECT_EQ(0x04, frames[0].data[5]); // String too long
	EXPECT_EQ("AB", string_variable_value(60));
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangeStringValueShorterThanTheObjectIsPaddedWithSpaces)
{
	add_command_check_objects();

	const auto frames = send({ 0xB3, 0x3C, 0x00, 0x01, 0x00, 'X', 0xFF, 0xFF });

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xB3 }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[5]);
	EXPECT_EQ("X ", string_variable_value(60));
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangeStringValueShorterWideStringIsPaddedWithUtf16Spaces)
{
	add_command_check_objects();

	receive_tp_from_client(internalECU, client, { 0xB3, 0x3D, 0x00, 0x04, 0x00, 0xFF, 0xFE, 'A', 0x00 });
	const auto frames = read_vt_frames();

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xB3 }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[5]);
	EXPECT_EQ(std::string("\xFF\xFE"
	                      "A\0 \0 \0",
	                      8),
	          string_variable_value(61));
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangeStringValueOddLengthWideStringDropsTheLastByte)
{
	add_command_check_objects();

	const auto frames = send({ 0xB3, 0x3D, 0x00, 0x03, 0x00, 0xFF, 0xFE, 0x41 });

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xB3 }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[5]);
	EXPECT_EQ(std::string("\xFF\xFE \0 \0 \0", 8), string_variable_value(61));
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangeStringValueOddLengthWideStringThatFitsOnceTheLastByteIsDroppedIsAccepted)
{
	add_command_check_objects();

	receive_tp_from_client(internalECU, client, { 0xB3, 0x3D, 0x00, 0x09, 0x00, 0xFF, 0xFE, 'a', 0x00, 'b', 0x00, 'c', 0x00, 0x41 }); // 9 bytes into String Variable 61, which holds 8
	const auto frames = read_vt_frames();

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xB3 }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[5]);
	EXPECT_EQ(std::string("\xFF\xFE"
	                      "a\0b\0c\0",
	                      8),
	          string_variable_value(61));
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangeFontAttributesRefusesAReservedType)
{
	add_command_check_objects();

	const auto frames = send({ 0xAA, 0x46, 0x00, 0x00, 0x00, 0x03, 0x00, 0xFF }); // Font type 3 is reserved

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAA }), functions_of(frames));
	EXPECT_EQ(0x08, frames[0].data[3]); // Invalid type
	EXPECT_EQ(FontAttributes::FontType::ISO8859_1, std::static_pointer_cast<FontAttributes>(workingSet->get_object_by_id(70))->get_type());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangeFontAttributesAcceptsAProportionalHeightOnlyWithTheProportionalStyle)
{
	add_command_check_objects();
	auto font = std::static_pointer_cast<FontAttributes>(workingSet->get_object_by_id(70));

	auto frames = send({ 0xAA, 0x46, 0x00, 0x00, 20, 0x00, 0x00, 0xFF }); // A pixel height without the proportional style
	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAA }), functions_of(frames));
	EXPECT_EQ(0x04, frames[0].data[3]); // Invalid size
	EXPECT_EQ(FontAttributes::FontSize::Size6x8, font->get_size());

	frames = send({ 0xAA, 0x46, 0x00, 0x00, 20, 0x00, 0x80, 0xFF });
	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAA }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[3]);
	EXPECT_EQ(20, static_cast<std::uint8_t>(font->get_size()));
	EXPECT_EQ(0x80, font->get_style());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangeFontAttributesRefusesAProportionalHeightAboveTheLargestFont)
{
	add_command_check_objects();
	auto font = std::static_pointer_cast<FontAttributes>(workingSet->get_object_by_id(70));

	auto frames = send({ 0xAA, 0x46, 0x00, 0x00, 192, 0x00, 0x80, 0xFF }); // The 128x192 font is the largest this VT reports
	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAA }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[3]);
	EXPECT_EQ(192, static_cast<std::uint8_t>(font->get_size()));

	frames = send({ 0xAA, 0x46, 0x00, 0x00, 193, 0x00, 0x80, 0xFF });
	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAA }), functions_of(frames));
	EXPECT_EQ(0x04, frames[0].data[3]); // Invalid size
	EXPECT_EQ(192, static_cast<std::uint8_t>(font->get_size()));
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangeFontAttributesRefusesAProprietaryType)
{
	add_command_check_objects();

	const auto frames = send({ 0xAA, 0x46, 0x00, 0x00, 0x00, 240, 0x00, 0xFF });

	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAA }), functions_of(frames));
	EXPECT_EQ(0x08, frames[0].data[3]); // Invalid type
	EXPECT_EQ(FontAttributes::FontType::ISO8859_1, std::static_pointer_cast<FontAttributes>(workingSet->get_object_by_id(70))->get_type());
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangeAttributeRefusesAProportionalHeightAboveTheLargestFont)
{
	add_command_check_objects();
	auto font = std::static_pointer_cast<FontAttributes>(workingSet->get_object_by_id(70));

	auto frames = send({ 0xAA, 0x46, 0x00, 0x00, 20, 0x00, 0x80, 0xFF }); // Makes the font proportional, 20 pixels tall
	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAA }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[3]);

	frames = send({ 0xAF, 0x46, 0x00, 0x02, 0xC0, 0x00, 0x00, 0x00 }); // Size 192 is the largest this VT reports
	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAF }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[4]);
	EXPECT_EQ(192, static_cast<std::uint8_t>(font->get_size()));

	frames = send({ 0xAF, 0x46, 0x00, 0x02, 0xC1, 0x00, 0x00, 0x00 });
	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAF }), functions_of(frames));
	EXPECT_EQ(0x04, frames[0].data[4]); // Invalid value
	EXPECT_EQ(192, static_cast<std::uint8_t>(font->get_size()));
}

TEST_F(VirtualTerminalServerOpenInputTest, ChangeAttributeChecksOnlyTheFontSizeAndStyleAgainstThisVT)
{
	add_command_check_objects();
	auto font = std::static_pointer_cast<FontAttributes>(workingSet->get_object_by_id(70));
	font->set_size(static_cast<FontAttributes::FontSize>(193)); // A pool can load a proportional font taller than this VT's largest
	font->set_style(0x80);

	auto frames = send({ 0xAF, 0x46, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00 }); // Font colour
	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAF }), functions_of(frames));
	EXPECT_EQ(0x00, frames[0].data[4]);
	EXPECT_EQ(1, font->get_colour());

	frames = send({ 0xAF, 0x46, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00 }); // The read-only type
	ASSERT_EQ((std::vector<std::uint8_t>{ 0xAF }), functions_of(frames));
	EXPECT_EQ(0x02, frames[0].data[4]); // Invalid attribute ID
}

TEST_F(VirtualTerminalServerMessagingTest, OutputMeterAndInputBooleanStaySquare)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto internalECU = test_helpers::claim_internal_control_function(0xE5, 0, time_source);
	auto client = test_helpers::force_claim_partnered_control_function(0xE6, 0);

	DerivedTestVTServer serverUnderTest(internalECU);
	serverUnderTest.initialize();

	// Working Set 0 with Data Mask 1000, Output Meter 6 (width 50) and Input Boolean 7 (width 20)
	constexpr auto WORKING_SET = static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSet);
	constexpr auto DATA_MASK = static_cast<std::uint8_t>(VirtualTerminalObjectType::DataMask);
	constexpr auto OUTPUT_METER = static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputMeter);
	constexpr auto INPUT_BOOLEAN = static_cast<std::uint8_t>(VirtualTerminalObjectType::InputBoolean);
	auto workingSet = std::make_shared<TestWorkingSet>(client);
	workingSet->add_iop_raw_data({ 0x00, 0x00, WORKING_SET, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00, 0xE8, 0x03, DATA_MASK, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x06, 0x00, OUTPUT_METER, 0x32, 0x00, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0xB4, 0x00, 0x00, 0x64, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x07, 0x00, INPUT_BOOLEAN, 0x00, 0x14, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x01, 0x00 });
	workingSet->start_parsing_thread();
	workingSet->join_parsing_thread();
	serverUnderTest.add_managed_working_set(workingSet);
	const auto meter = workingSet->get_object_by_id(6);
	const auto inputBoolean = workingSet->get_object_by_id(7);
	CANMessageFrame response = {};

	const bool parsed = (nullptr != meter) && (nullptr != inputBoolean);
	std::uint16_t meterAfterAttribute[2] = { 0, 0 };
	std::uint16_t booleanAfterAttribute[2] = { 0, 0 };
	int heightZeroError = -1;
	std::uint16_t meterAfterHeightZero[2] = { 0, 0 };
	std::uint16_t meterAfterSize[2] = { 0, 0 };
	std::uint16_t booleanAfterSize[2] = { 0, 0 };
	std::uint16_t booleanAfterWidthZero[2] = { 1, 1 };

	if (parsed)
	{
		// Change Attribute width: the height follows (ISO 11783-6:2018, B.8.2 and B.11.2)
		receive_from_client_without_processing(internalECU, client, { 0xAF, 0x06, 0x00, 0x01, 0x50, 0x00, 0x00, 0x00 });
		poll_for_response(serverUnderTest, testPlugin, 0xAF, response);
		meterAfterAttribute[0] = meter->get_width();
		meterAfterAttribute[1] = meter->get_height();
		receive_from_client_without_processing(internalECU, client, { 0xAF, 0x07, 0x00, 0x02, 0x1E, 0x00, 0x00, 0x00 });
		poll_for_response(serverUnderTest, testPlugin, 0xAF, response);
		booleanAfterAttribute[0] = inputBoolean->get_width();
		booleanAfterAttribute[1] = inputBoolean->get_height();

		// Change Size with a height of 0: the height is ignored, the width is the side of the square
		receive_from_client_without_processing(internalECU, client, { 0xA6, 0x06, 0x00, 0x64, 0x00, 0x00, 0x00, 0xFF });
		if (poll_for_response(serverUnderTest, testPlugin, 0xA6, response))
		{
			heightZeroError = response.data[3];
		}
		meterAfterHeightZero[0] = meter->get_width();
		meterAfterHeightZero[1] = meter->get_height();

		// Change Size to a size that is not square: the width is the side of the square
		receive_from_client_without_processing(internalECU, client, { 0xA6, 0x06, 0x00, 0x64, 0x00, 0x3C, 0x00, 0xFF });
		poll_for_response(serverUnderTest, testPlugin, 0xA6, response);
		meterAfterSize[0] = meter->get_width();
		meterAfterSize[1] = meter->get_height();
		receive_from_client_without_processing(internalECU, client, { 0xA6, 0x07, 0x00, 0x28, 0x00, 0x14, 0x00, 0xFF });
		poll_for_response(serverUnderTest, testPlugin, 0xA6, response);
		booleanAfterSize[0] = inputBoolean->get_width();
		booleanAfterSize[1] = inputBoolean->get_height();

		// Change Size with a width of 0: the size is 0 and the object is not drawn (F.18)
		receive_from_client_without_processing(internalECU, client, { 0xA6, 0x07, 0x00, 0x00, 0x00, 0x14, 0x00, 0xFF });
		poll_for_response(serverUnderTest, testPlugin, 0xA6, response);
		booleanAfterWidthZero[0] = inputBoolean->get_width();
		booleanAfterWidthZero[1] = inputBoolean->get_height();
	}
	CANHardwareInterface::stop();

	ASSERT_TRUE(parsed);
	EXPECT_EQ(80, meterAfterAttribute[0]);
	EXPECT_EQ(80, meterAfterAttribute[1]);
	EXPECT_EQ(30, booleanAfterAttribute[0]);
	EXPECT_EQ(30, booleanAfterAttribute[1]);
	EXPECT_EQ(0x00, heightZeroError);
	EXPECT_EQ(100, meterAfterHeightZero[0]);
	EXPECT_EQ(100, meterAfterHeightZero[1]);
	EXPECT_EQ(100, meterAfterSize[0]);
	EXPECT_EQ(100, meterAfterSize[1]);
	EXPECT_EQ(40, booleanAfterSize[0]);
	EXPECT_EQ(40, booleanAfterSize[1]);
	EXPECT_EQ(0, booleanAfterWidthZero[0]);
	EXPECT_EQ(0, booleanAfterWidthZero[1]);

	CANNetworkManager::CANNetwork.deactivate_control_function(client);
	CANNetworkManager::CANNetwork.deactivate_control_function(internalECU);
}

TEST(VirtualTerminalServerManagedWorkingSetTest, ParsedObjectsReplaceTheObjectTreeOnlyWhenTheThreadIsJoined)
{
	constexpr auto NUMBER_VARIABLE = static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable);
	auto pool = create_small_pool();
	pool.insert(pool.end(), { 0x02, 0x00, NUMBER_VARIABLE, 0x00, 0x00, 0x00, 0x00 });
	TestWorkingSet workingSet(nullptr);
	workingSet.add_iop_raw_data(pool);
	workingSet.start_parsing_thread();
	workingSet.join_parsing_thread();
	ASSERT_NE(nullptr, workingSet.get_working_set_object());
	const auto numberVariable2 = workingSet.get_object_by_id(2);
	ASSERT_NE(nullptr, numberVariable2);

	// A later transfer adds Number Variable 3 and replaces Number Variable 2, with 0xFF padding after them
	workingSet.add_iop_raw_data({ 0x03, 0x00, NUMBER_VARIABLE, 0x07, 0x00, 0x00, 0x00, 0x02, 0x00, NUMBER_VARIABLE, 0x09, 0x00, 0x00, 0x00, 0xFF, 0xFF });
	workingSet.start_parsing_thread();
	ASSERT_EQ(VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Success, wait_for_parsing_thread(workingSet));

	// The thread is done, but the object tree and the transfer are still as they were
	EXPECT_EQ(nullptr, workingSet.get_object_by_id(3));
	EXPECT_EQ(numberVariable2, workingSet.get_object_by_id(2));
	EXPECT_EQ(16u, workingSet.get_iop_raw_data(1).size());

	// An object that the application adds in the meantime stays
	auto numberVariable4 = std::make_shared<NumberVariable>();
	numberVariable4->set_id(4);
	workingSet.add_object(numberVariable4);

	workingSet.join_parsing_thread();
	ASSERT_NE(nullptr, workingSet.get_object_by_id(3));
	EXPECT_EQ(7u, std::static_pointer_cast<NumberVariable>(workingSet.get_object_by_id(3))->get_value());
	ASSERT_NE(nullptr, workingSet.get_object_by_id(2));
	EXPECT_NE(numberVariable2, workingSet.get_object_by_id(2));
	EXPECT_EQ(9u, std::static_pointer_cast<NumberVariable>(workingSet.get_object_by_id(2))->get_value());
	EXPECT_EQ(numberVariable4, workingSet.get_object_by_id(4));
	EXPECT_NE(nullptr, workingSet.get_working_set_object());
	EXPECT_NE(nullptr, workingSet.get_object_by_id(1000));
	EXPECT_EQ(14u, workingSet.get_iop_raw_data(1).size());
}

TEST(VirtualTerminalServerManagedWorkingSetTest, AFailedTransferLeavesTheObjectTreeAsItWasAndReportsTheFault)
{
	TestWorkingSet workingSet(nullptr);
	workingSet.add_iop_raw_data(create_small_pool());
	workingSet.start_parsing_thread();
	workingSet.join_parsing_thread();
	ASSERT_NE(nullptr, workingSet.get_working_set_object());
	const auto objectsBefore = workingSet.get_object_tree();

	// Container 6 with child 7, then object 7 with an unknown object type
	constexpr auto CONTAINER = static_cast<std::uint8_t>(VirtualTerminalObjectType::Container);
	workingSet.add_iop_raw_data({ 0x06, 0x00, CONTAINER, 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x01, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0x00, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00 });
	workingSet.start_parsing_thread();
	ASSERT_EQ(VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Fail, wait_for_parsing_thread(workingSet));

	// The parent is one of the new objects, which are never in the object tree
	workingSet.join_parsing_thread();
	EXPECT_EQ(7, workingSet.get_object_pool_faulting_object_id());
	EXPECT_EQ(6, workingSet.get_object_pool_faulting_parent_object_id());
	EXPECT_EQ(objectsBefore, workingSet.get_object_tree());
	EXPECT_EQ(nullptr, workingSet.get_object_by_id(6));
	EXPECT_NE(nullptr, workingSet.get_working_set_object());
}

TEST(VirtualTerminalServerManagedWorkingSetTest, TheParentOfAFaultingObjectCanBeInTheCurrentPool)
{
	TestWorkingSet workingSet(nullptr);
	workingSet.add_iop_raw_data(create_small_pool());
	workingSet.start_parsing_thread();
	workingSet.join_parsing_thread();
	ASSERT_NE(nullptr, workingSet.get_working_set_object());

	// The Working Set lists Container 2000, which a later transfer replaces with an object of an unknown type
	workingSet.add_iop_raw_data({ 0xD0, 0x07, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00 });
	workingSet.start_parsing_thread();
	ASSERT_EQ(VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Fail, wait_for_parsing_thread(workingSet));
	workingSet.join_parsing_thread();
	EXPECT_EQ(2000, workingSet.get_object_pool_faulting_object_id());
	EXPECT_EQ(0, workingSet.get_object_pool_faulting_parent_object_id());
}

/// @brief Uploads pools laid out like the one of an Amazone UX sprayer, which blanks objects by sending their IDs again as Object Pointers to NULL
class VirtualTerminalServerReplacedByObjectPointerTest : public VirtualTerminalServerBusTest
{
protected:
	const std::uint16_t WORKING_SET_ID = 256;
	const std::uint16_t KEY_ID = 37058;
	const std::uint16_t BLANKED_CONTAINER_ID = 38635;
	const std::uint16_t BLANKED_KEY_ID = 39200;
	const std::uint16_t SOFT_KEY_MASK_ID = 45098;

	/// @brief Sends each transfer and one End of Object Pool, returns true if the VT answers it
	bool upload_transfers(const std::vector<std::vector<std::uint8_t>> &transfers, CANMessageFrame &response)
	{
		if (server->managedWorkingSetList.empty())
		{
			receive_from_client(internalECU, client, { 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		}
		for (auto transfer : transfers)
		{
			transfer.insert(transfer.begin(), 0x11);
			receive_tp_from_client(internalECU, client, transfer);
		}
		receive_from_client(internalECU, client, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		testPlugin.clear_queue();
		return poll_for_response(*server, testPlugin, 0x12, response);
	}

	void expect_upload_succeeds(const std::vector<std::vector<std::uint8_t>> &transfers)
	{
		CANMessageFrame response = {};
		ASSERT_TRUE(upload_transfers(transfers, response));
		ASSERT_EQ(0x00, response.data[1]);
		ASSERT_EQ(1U, server->managedWorkingSetList.size());
	}

	void expect_upload_fails_at(std::uint16_t faultingObjectID, const std::vector<std::vector<std::uint8_t>> &transfers)
	{
		CANMessageFrame response = {};
		ASSERT_TRUE(upload_transfers(transfers, response));
		EXPECT_EQ(0x01, response.data[1]); // There are errors in the object pool
		EXPECT_EQ(faultingObjectID, response.data[4] | (response.data[5] << 8));
	}

	VirtualTerminalObjectType type_of(std::uint16_t objectID) const
	{
		const auto object = server->managedWorkingSetList.front()->get_object_by_id(objectID);
		return (nullptr != object) ? object->get_object_type() : VirtualTerminalObjectType::Reserved;
	}

	void expect_null_object_pointer(std::uint16_t objectID) const
	{
		ASSERT_EQ(VirtualTerminalObjectType::ObjectPointer, type_of(objectID));
		EXPECT_EQ(NULL_OBJECT_ID, std::static_pointer_cast<ObjectPointer>(server->managedWorkingSetList.front()->get_object_by_id(objectID))->get_value());
	}

	void expect_blanked_objects() const
	{
		const auto workingSet = server->managedWorkingSetList.front();
		const auto &objectTree = workingSet->get_object_tree();

		expect_null_object_pointer(BLANKED_CONTAINER_ID);
		expect_null_object_pointer(BLANKED_KEY_ID);

		// Their parents still list them, and stay valid
		ASSERT_EQ(VirtualTerminalObjectType::Key, type_of(KEY_ID));
		const auto key = workingSet->get_object_by_id(KEY_ID);
		ASSERT_EQ(1U, key->get_number_children());
		EXPECT_EQ(BLANKED_CONTAINER_ID, key->get_child_id(0));
		EXPECT_TRUE(key->get_is_valid(objectTree));

		ASSERT_EQ(VirtualTerminalObjectType::SoftKeyMask, type_of(SOFT_KEY_MASK_ID));
		const auto softKeyMask = workingSet->get_object_by_id(SOFT_KEY_MASK_ID);
		ASSERT_EQ(3U, softKeyMask->get_number_children());
		EXPECT_EQ(BLANKED_KEY_ID, softKeyMask->get_child_id(1));
		EXPECT_TRUE(softKeyMask->get_is_valid(objectTree));
	}

	const std::vector<std::uint8_t> container = { 0xEB, 0x96, 0x03, 0x3D, 0x00, 0x11, 0x00, 0x01, 0x01, 0x00, 0xB3, 0xAB, 0x00, 0x00, 0x00, 0x00 }; ///< Hidden Container 38635 (61x17) with Output String 43955

	/// Data Mask 19999 (Soft Key Mask 45098), Key 37058 with Container 38635, the Container, Key 39200 and Output String 43955
	const std::vector<std::uint8_t> baseTransfer = { 0x1F, 0x4E, 0x01, 0x00, 0x2A, 0xB0, 0x00, 0x00, 0xC2, 0x90, 0x05, 0xE6, 0x3A, 0x01, 0x00, 0xEB, 0x96, 0x00, 0x00, 0x00, 0x00, 0xEB, 0x96, 0x03, 0x3D, 0x00, 0x11, 0x00, 0x01, 0x01, 0x00, 0xB3, 0xAB, 0x00, 0x00, 0x00, 0x00, 0x20, 0x99, 0x05, 0xE6, 0x96, 0x00, 0x00, 0xB3, 0xAB, 0x0B, 0x3D, 0x00, 0x11, 0x00, 0x01, 0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0x00, 0x02, 0x00, 'h', 'a', 0x00 };

	/// Object Pointers 38635, 39199, 39200 and 39201 to NULL, and Soft Key Mask 45098 with the last three
	const std::vector<std::uint8_t> blankingTransfer = { 0xEB, 0x96, 0x1B, 0xFF, 0xFF, 0x1F, 0x99, 0x1B, 0xFF, 0xFF, 0x20, 0x99, 0x1B, 0xFF, 0xFF, 0x21, 0x99, 0x1B, 0xFF, 0xFF, 0x2A, 0xB0, 0x04, 0x01, 0x03, 0x00, 0x1F, 0x99, 0x20, 0x99, 0x21, 0x99 };

	const std::vector<std::uint8_t> workingSetTransfer = { 0x00, 0x01, 0x00, 0x01, 0x01, 0x1F, 0x4E, 0x00, 0x00, 0x00 }; ///< Working Set 256 with active mask 19999

	const std::vector<std::uint8_t> workingSetIDAsObjectPointer = { 0x1F, 0x99, 0x1B, 0xFF, 0xFF, 0x00, 0x01, 0x1B, 0xFF, 0xFF }; ///< Object Pointer 39199, then one with the Working Set's ID
};

TEST_F(VirtualTerminalServerReplacedByObjectPointerTest, ObjectPointersReplaceObjectsOfTheSameUpload)
{
	expect_upload_succeeds({ baseTransfer, blankingTransfer, workingSetTransfer });
	expect_blanked_objects();
}

TEST_F(VirtualTerminalServerReplacedByObjectPointerTest, ObjectPointersReplaceObjectsOfALoadedPool)
{
	expect_upload_succeeds({ baseTransfer, workingSetTransfer });
	ASSERT_EQ(VirtualTerminalObjectType::Container, type_of(BLANKED_CONTAINER_ID));
	ASSERT_EQ(VirtualTerminalObjectType::Key, type_of(BLANKED_KEY_ID));

	expect_upload_succeeds({ blankingTransfer });
	expect_blanked_objects();
}

TEST_F(VirtualTerminalServerReplacedByObjectPointerTest, AWholeUploadWithObjectPointersReplacesALoadedVersion)
{
	expect_upload_succeeds({ baseTransfer, workingSetTransfer });

	// The stored version is from before the ECU blanked the objects
	CANMessageFrame response = {};
	server->versionToLoad = baseTransfer;
	server->versionToLoad.insert(server->versionToLoad.end(), workingSetTransfer.begin(), workingSetTransfer.end());
	ASSERT_TRUE(send_and_poll({ 0xD1, 'T', 'e', 's', 't', '1', '2', '3' }, response));
	ASSERT_EQ(0x00, response.data[5]);
	ASSERT_EQ(VirtualTerminalObjectType::Container, type_of(BLANKED_CONTAINER_ID));

	expect_upload_succeeds({ baseTransfer, blankingTransfer, workingSetTransfer });
	expect_blanked_objects();
}

TEST_F(VirtualTerminalServerReplacedByObjectPointerTest, AnUpdateRestoresTheObjectThatAnObjectPointerReplaced)
{
	expect_upload_succeeds({ baseTransfer, blankingTransfer, workingSetTransfer });
	ASSERT_EQ(VirtualTerminalObjectType::ObjectPointer, type_of(BLANKED_CONTAINER_ID));

	expect_upload_succeeds({ container });
	ASSERT_EQ(VirtualTerminalObjectType::Container, type_of(BLANKED_CONTAINER_ID));
	EXPECT_EQ(61U, server->managedWorkingSetList.front()->get_object_by_id(BLANKED_CONTAINER_ID)->get_width());
}

TEST_F(VirtualTerminalServerReplacedByObjectPointerTest, AnObjectPointerCannotReplaceTheWorkingSetOfTheSameUpload)
{
	expect_upload_fails_at(WORKING_SET_ID, { baseTransfer, workingSetTransfer, workingSetIDAsObjectPointer });
}

TEST_F(VirtualTerminalServerReplacedByObjectPointerTest, AnObjectPointerCannotReplaceTheWorkingSetOfALoadedPool)
{
	expect_upload_succeeds({ baseTransfer, workingSetTransfer });
	expect_upload_fails_at(WORKING_SET_ID, { workingSetIDAsObjectPointer });
}

TEST_F(VirtualTerminalServerReplacedByObjectPointerTest, AStoredVersionKeepsTheReplacedTypes)
{
	expect_upload_succeeds({ baseTransfer, blankingTransfer, workingSetTransfer });

	CANMessageFrame response = {};
	ASSERT_TRUE(send_and_poll({ 0xD0, 'T', 'e', 's', 't', '1', '2', '3' }, response));
	ASSERT_EQ(0x00, response.data[5]);

	// save_version() was called once per transfer, and Load Version gets them joined
	server->versionToLoad.clear();
	for (const auto &transfer : server->storedVersion)
	{
		server->versionToLoad.insert(server->versionToLoad.end(), transfer.begin(), transfer.end());
	}
	const auto objectsBefore = server->managedWorkingSetList.front()->get_object_tree();
	ASSERT_TRUE(send_and_poll({ 0xD1, 'T', 'e', 's', 't', '1', '2', '3' }, response));
	ASSERT_EQ(0x00, response.data[5]);

	ASSERT_EQ(1U, server->managedWorkingSetList.front()->get_number_iop_files());
	EXPECT_EQ(objectsBefore.size(), server->managedWorkingSetList.front()->get_object_tree().size());
	for (const auto &object : objectsBefore)
	{
		EXPECT_EQ(object.second->get_object_type(), type_of(object.first)) << "Object " << object.first;
	}
	expect_blanked_objects();
}

TEST(VirtualTerminalServerManagedWorkingSetTest, ALaterTransferCannotReplaceAnObjectWithAnotherType)
{
	TestWorkingSet workingSet(nullptr);
	workingSet.add_iop_raw_data(create_small_pool());
	workingSet.start_parsing_thread();
	workingSet.join_parsing_thread();
	ASSERT_NE(nullptr, workingSet.get_working_set_object());
	const auto objectsBefore = workingSet.get_object_tree();

	// Number Variable 2000 would replace Container 2000, which the parser's own object tree doesn't hold
	constexpr auto NUMBER_VARIABLE = static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable);
	workingSet.add_iop_raw_data({ 0xD0, 0x07, NUMBER_VARIABLE, 0x00, 0x00, 0x00, 0x00 });
	workingSet.start_parsing_thread();
	ASSERT_EQ(VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Fail, wait_for_parsing_thread(workingSet));
	workingSet.join_parsing_thread();
	EXPECT_EQ(2000, workingSet.get_object_pool_faulting_object_id());
	EXPECT_EQ(0, workingSet.get_object_pool_faulting_parent_object_id());
	EXPECT_EQ(objectsBefore, workingSet.get_object_tree());
	EXPECT_EQ(VirtualTerminalObjectType::Container, workingSet.get_object_by_id(2000)->get_object_type());
}

/// @brief Two working sets: the owner (client) lets the referencing one show its Output Rectangle 51 and Object Pointer 52 through Definition 70
class VirtualTerminalServerExternalObjectTest : public VirtualTerminalServerBusTest
{
protected:
	static void add_name(std::vector<std::uint8_t> &pool, std::uint64_t name)
	{
		for (std::uint8_t i = 0; i < 8; i++)
		{
			pool.push_back(static_cast<std::uint8_t>(name >> (8 * i)));
		}
	}

	/// @brief Working Set 0 with an empty Data Mask 1000 and Output Rectangle 51
	static std::vector<std::uint8_t> create_base_pool()
	{
		return { 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00, 0xE8, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x33, 0x00, 0x0E, 0xFF, 0xFF, 0x05, 0x00, 0x05, 0x00, 0x00, 0xFF, 0xFF, 0x00 };
	}

	std::vector<std::uint8_t> create_owner_pool() const
	{
		auto pool = create_base_pool();
		pool.insert(pool.end(), { 0x34, 0x00, 0x1B, 0x33, 0x00 }); // Object Pointer 52 to 51
		pool.insert(pool.end(), { 0x46, 0x00, 0x29, 0x01 });
		add_name(pool, referencingClient->get_NAME().get_full_name());
		pool.insert(pool.end(), { 0x03, 0x33, 0x00, 0x34, 0x00, 0xFF, 0xFF });
		return pool;
	}

	std::vector<std::uint8_t> create_referencing_pool() const
	{
		auto pool = create_base_pool();
		pool.insert(pool.end(), { 0x50, 0x00, 0x2A, 0x01 }); // External Reference NAME 80
		add_name(pool, client->get_NAME().get_full_name());
		pool.insert(pool.end(), { 0x51, 0x00, 0x2B, 0x33, 0x00, 0x50, 0x00, 0x33, 0x00 }); // External Object Pointer 81, default object 51
		return pool;
	}

	static std::vector<std::uint8_t> with_transfer_function(std::vector<std::uint8_t> pool)
	{
		pool.insert(pool.begin(), 0x11);
		return pool;
	}

	void SetUp() override
	{
		VirtualTerminalServerBusTest::SetUp();
		referencingClient = test_helpers::force_claim_partnered_control_function(0x82, 0);
	}

	void upload_both()
	{
		ASSERT_TRUE(upload_pool(with_transfer_function(create_referencing_pool()), referencingClient));
		ASSERT_TRUE(upload_pool(with_transfer_function(create_owner_pool())));
	}

	std::shared_ptr<VirtualTerminalServerManagedWorkingSet> working_set_of(const std::shared_ptr<ControlFunction> &controlFunction) const
	{
		for (const auto &workingSet : server->managedWorkingSetList)
		{
			if (controlFunction == workingSet->get_control_function())
			{
				return workingSet;
			}
		}
		return nullptr;
	}

	/// @brief Returns the ID of the object the pointer shows, or the NULL object ID for the default object
	std::uint16_t shown_object(VirtualTerminalObjectType parentType = VirtualTerminalObjectType::DataMask)
	{
		const auto workingSet = working_set_of(referencingClient);
		const auto pointer = std::static_pointer_cast<ExternalObjectPointer>(workingSet->get_object_by_id(81));
		external = {};
		return server->get_external_object(workingSet, *pointer, parentType, external) ? external.object->get_id() : NULL_OBJECT_ID;
	}

	std::uint8_t error_of(const std::shared_ptr<ControlFunction> &sender, std::initializer_list<std::uint8_t> command, std::size_t index)
	{
		CANMessageFrame response = {};
		receive_from_client(internalECU, sender, command);
		return poll_for_response(*server, testPlugin, *command.begin(), response) ? response.data[index] : 0xFF;
	}

	/// @brief Adds the enabled Animation 50, which loops through its three items every 200 ms, all of them Output Rectangle 51
	static void add_animation(std::vector<std::uint8_t> &pool)
	{
		pool.insert(pool.end(), { 0x32, 0x00, 0x2C, 0x0A, 0x00, 0x0B, 0x00, 0xC8, 0x00, 0x00, 0x01, 0x00, 0x02, 0x00, 0x01, 0x03, 0x00 });
		for (std::uint8_t i = 0; i < 3; i++)
		{
			pool.insert(pool.end(), { 0x33, 0x00, 0x00, 0x00, 0x00, 0x00 });
		}
	}

	/// @brief Uploads a pool whose Data Mask shows External Object Pointer 81 to Animation 50 of the other working set
	/// @param[in] defaultObjectID The default object of the pointer, 50 for an own animation
	void upload_animation_reference(std::uint8_t defaultObjectID)
	{
		std::vector<std::uint8_t> pool = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00 };
		pool.insert(pool.end(), { 0xE8, 0x03, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x00, 0x51, 0x00, 0x00, 0x00, 0x00, 0x00 });
		pool.insert(pool.end(), { 0x33, 0x00, 0x0E, 0xFF, 0xFF, 0x05, 0x00, 0x05, 0x00, 0x00, 0xFF, 0xFF, 0x00 });
		add_animation(pool);
		pool.insert(pool.end(), { 0x50, 0x00, 0x2A, 0x01 });
		add_name(pool, client->get_NAME().get_full_name());
		pool.insert(pool.end(), { 0x51, 0x00, 0x2B, defaultObjectID, 0x00, 0x50, 0x00, 0x32, 0x00 });
		ASSERT_TRUE(upload_pool(pool, referencingClient));
	}

	/// @brief Uploads the pool with the referenced Animation 50
	void upload_animation_owner()
	{
		auto pool = create_base_pool();
		add_animation(pool);
		pool.insert(pool.end(), { 0x46, 0x00, 0x29, 0x01 });
		add_name(pool, referencingClient->get_NAME().get_full_name());
		pool.insert(pool.end(), { 0x01, 0x32, 0x00 });
		ASSERT_TRUE(upload_pool(with_transfer_function(pool)));
	}

	/// @brief Tells if Animation 50 of a working set moves on in the time of two intervals, too short to get back to the same item
	bool is_animation_running(const std::shared_ptr<ControlFunction> &owner)
	{
		const auto animation = std::static_pointer_cast<Animation>(working_set_of(owner)->get_object_by_id(50));
		const auto value = animation->get_value();
		for (std::uint32_t elapsed_ms = 0; elapsed_ms < 400; elapsed_ms += 20)
		{
			time_source.simulate_delay_ms(20);
			server->run_update();
		}
		return value != animation->get_value();
	}

	std::shared_ptr<ControlFunction> referencingClient;
	VirtualTerminalServer::ExternalObject external;
};

TEST_F(VirtualTerminalServerExternalObjectTest, AnimationRunsWhileAnotherWorkingSetShowsIt)
{
	upload_animation_reference(51);
	upload_animation_owner();
	ASSERT_EQ(50, shown_object());

	EXPECT_TRUE(is_animation_running(client));
	EXPECT_FALSE(is_animation_running(referencingClient)); // Not on the mask

	// The pointer shows its default object again
	std::static_pointer_cast<ExternalReferenceNAME>(working_set_of(referencingClient)->get_object_by_id(80))->set_enabled(false);
	is_animation_running(client); // Until the server has noticed
	EXPECT_FALSE(is_animation_running(client));
}

TEST_F(VirtualTerminalServerExternalObjectTest, AnimationRunsIfOnlyOneParentOfThePointerCanShowIt)
{
	// The Soft Key Mask holds Key 60 and the pointer. It can only show a Key through the pointer, but Key 60 can show the animation.
	std::vector<std::uint8_t> pool = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00 };
	pool.insert(pool.end(), { 0xE8, 0x03, 0x01, 0x00, 0xD0, 0x07, 0x00, 0x00 });
	pool.insert(pool.end(), { 0xD0, 0x07, 0x04, 0x00, 0x02, 0x00, 0x3C, 0x00, 0x51, 0x00 });
	pool.insert(pool.end(), { 0x3C, 0x00, 0x05, 0x00, 0x01, 0x01, 0x00, 0x51, 0x00, 0x00, 0x00, 0x00, 0x00 });
	pool.insert(pool.end(), { 0x50, 0x00, 0x2A, 0x01 });
	add_name(pool, client->get_NAME().get_full_name());
	pool.insert(pool.end(), { 0x51, 0x00, 0x2B, 0xFF, 0xFF, 0x50, 0x00, 0x32, 0x00 });
	ASSERT_TRUE(upload_pool(pool, referencingClient));
	upload_animation_owner();
	ASSERT_EQ(NULL_OBJECT_ID, shown_object(VirtualTerminalObjectType::SoftKeyMask));
	ASSERT_EQ(50, shown_object(VirtualTerminalObjectType::Key));

	EXPECT_TRUE(is_animation_running(client));
}

TEST_F(VirtualTerminalServerExternalObjectTest, DefaultAnimationRunsWhileTheReferenceIsNotValid)
{
	upload_animation_reference(50);
	EXPECT_TRUE(is_animation_running(referencingClient));

	upload_animation_owner();
	ASSERT_EQ(50, shown_object());
	is_animation_running(referencingClient); // Until the server has noticed
	EXPECT_FALSE(is_animation_running(referencingClient));
	EXPECT_TRUE(is_animation_running(client));
}

TEST_F(VirtualTerminalServerExternalObjectTest, ObjectsAreParsedWithAllAttributes)
{
	upload_both();

	const auto definition = std::static_pointer_cast<ExternalObjectDefinition>(working_set_of(client)->get_object_by_id(70));
	ASSERT_NE(nullptr, definition);
	EXPECT_TRUE(definition->get_enabled());
	EXPECT_EQ(referencingClient->get_NAME().get_full_name(), definition->get_name());
	EXPECT_EQ((std::vector<std::uint16_t>{ 51, 52, NULL_OBJECT_ID }), definition->get_object_ids());

	const auto reference = std::static_pointer_cast<ExternalReferenceNAME>(working_set_of(referencingClient)->get_object_by_id(80));
	ASSERT_NE(nullptr, reference);
	EXPECT_TRUE(reference->get_enabled());
	EXPECT_EQ(client->get_NAME().get_full_name(), reference->get_name());

	const auto pointer = std::static_pointer_cast<ExternalObjectPointer>(working_set_of(referencingClient)->get_object_by_id(81));
	ASSERT_NE(nullptr, pointer);
	EXPECT_EQ(51, pointer->get_default_object_id());
	EXPECT_EQ(80, pointer->get_external_reference_name_id());
	EXPECT_EQ(51, pointer->get_external_object_id());
}

TEST_F(VirtualTerminalServerExternalObjectTest, ShowsTheObjectOfTheOwnerOnlyWhileBothSidesAllowIt)
{
	EXPECT_FALSE(server->get_external_object(nullptr, ExternalObjectPointer(), VirtualTerminalObjectType::DataMask, external));

	// Without the owner's pool there is nothing to show
	ASSERT_TRUE(upload_pool(with_transfer_function(create_referencing_pool()), referencingClient));
	EXPECT_EQ(NULL_OBJECT_ID, shown_object());
	ASSERT_TRUE(upload_pool(with_transfer_function(create_owner_pool())));

	EXPECT_EQ(51, shown_object());
	EXPECT_EQ(working_set_of(client), external.workingSet);
	EXPECT_EQ(70, external.definitionObjectID);
	EXPECT_EQ(NULL_OBJECT_ID, shown_object(VirtualTerminalObjectType::SoftKeyMask)); // Only Keys there

	// The owner disables its definition, and names another working set
	EXPECT_EQ(0x00, error_of(client, { 0xAF, 0x46, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00 }, 4));
	EXPECT_EQ(NULL_OBJECT_ID, shown_object());
	EXPECT_EQ(0x00, error_of(client, { 0xAF, 0x46, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00 }, 4));
	EXPECT_EQ(51, shown_object());
	EXPECT_EQ(0x00, error_of(client, { 0xAF, 0x46, 0x00, 0x03, 0x01, 0x02, 0x03, 0x04 }, 4));
	EXPECT_EQ(0x04030201U, static_cast<std::uint32_t>(std::static_pointer_cast<ExternalObjectDefinition>(working_set_of(client)->get_object_by_id(70))->get_name() >> 32));
	EXPECT_EQ(NULL_OBJECT_ID, shown_object());
	EXPECT_NE(0x00, error_of(client, { 0xAF, 0x46, 0x00, 0x01, 0x02, 0x00, 0x00, 0x00 }, 4)); // Reserved option
}

TEST_F(VirtualTerminalServerExternalObjectTest, ReferencingWorkingSetDisablesItsReference)
{
	upload_both();
	EXPECT_EQ(0x00, error_of(referencingClient, { 0xAF, 0x50, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00 }, 4));
	EXPECT_EQ(NULL_OBJECT_ID, shown_object());
	EXPECT_EQ(0x00, error_of(referencingClient, { 0xAF, 0x50, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00 }, 4));
	EXPECT_EQ(51, shown_object());
}

TEST_F(VirtualTerminalServerExternalObjectTest, ChangeListItemChangesTheAllowedObjects)
{
	upload_both();
	EXPECT_EQ(0x00, error_of(client, { 0xB1, 0x46, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF }, 6));
	EXPECT_EQ(NULL_OBJECT_ID, shown_object());
	EXPECT_EQ(0x00, error_of(client, { 0xB1, 0x46, 0x00, 0x02, 0x33, 0x00, 0xFF, 0xFF }, 6));
	EXPECT_EQ(51, shown_object());
	EXPECT_EQ(0x02, error_of(client, { 0xB1, 0x46, 0x00, 0x03, 0x33, 0x00, 0xFF, 0xFF }, 6)); // Invalid list index
	EXPECT_EQ(0x04, error_of(client, { 0xB1, 0x46, 0x00, 0x00, 0x99, 0x00, 0xFF, 0xFF }, 6)); // Unknown object
}

TEST_F(VirtualTerminalServerExternalObjectTest, ChangeNumericValueSelectsReferenceAndObject)
{
	upload_both();
	std::uint32_t repaints = 0;
	server->get_on_repaint_event_dispatcher().add_listener([&repaints](std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) { repaints++; });

	// Through the owner's Object Pointer
	EXPECT_EQ(0x00, error_of(referencingClient, { 0xA8, 0x51, 0x00, 0xFF, 0x50, 0x00, 0x34, 0x00 }, 3));
	EXPECT_EQ(1U, repaints);
	EXPECT_EQ(51, shown_object());
	EXPECT_EQ(0x00, error_of(client, { 0xA8, 0x34, 0x00, 0xFF, 0xFF, 0xFF, 0x00, 0x00 }, 3));
	EXPECT_EQ(NULL_OBJECT_ID, shown_object());

	// An object that the owner does not list, and the NULL object
	EXPECT_EQ(0x00, error_of(referencingClient, { 0xA8, 0x51, 0x00, 0xFF, 0x50, 0x00, 0xE8, 0x03 }, 3));
	EXPECT_EQ(NULL_OBJECT_ID, shown_object());
	EXPECT_EQ(0x00, error_of(referencingClient, { 0xA8, 0x51, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, 3));
	EXPECT_EQ(NULL_OBJECT_ID, shown_object());

	// Object 51 is not an External Reference NAME
	EXPECT_NE(0x00, error_of(referencingClient, { 0xA8, 0x51, 0x00, 0xFF, 0x33, 0x00, 0x33, 0x00 }, 3));
	EXPECT_NE(0x00, error_of(referencingClient, { 0xAF, 0x51, 0x00, 0x02, 0x33, 0x00, 0x00, 0x00 }, 4));
}

TEST_F(VirtualTerminalServerExternalObjectTest, MissingDefaultObjectIsAnErrorOfTheShownMask)
{
	auto pool = create_referencing_pool();
	pool[16] = 0x01; // The Data Mask shows one object: the External Object Pointer 81
	pool.insert(pool.begin() + 18, { 0x51, 0x00, 0x00, 0x00, 0x00, 0x00 });
	EXPECT_TRUE(upload_pool(with_transfer_function(pool), referencingClient));
	server->run_update();
	ASSERT_EQ(working_set_of(referencingClient), server->get_active_working_set());
	pool[pool.size() - 6] = 0x99; // Default object 0x99 does not exist
	CANMessageFrame response = {};
	receive_tp_from_client(internalECU, referencingClient, with_transfer_function(pool));
	receive_from_client(internalECU, referencingClient, { 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	testPlugin.clear_queue();
	ASSERT_TRUE(poll_for_response(*server, testPlugin, 0x12, response));
	// Object 0x99 of parent 81 is missing
	EXPECT_EQ(std::vector<std::uint8_t>({ 0x12, 0x01, 0x51, 0x00, 0x99, 0x00, 0x0A, 0xFF }), payload_of(response));
}

TEST_F(VirtualTerminalServerExternalObjectTest, ReferencesAreResetWhenThePoolIsLoadedFromNonVolatileMemory)
{
	upload_both();
	for (const auto &sender : std::vector<std::shared_ptr<ControlFunction>>{ client, referencingClient })
	{
		server->versionToLoad = (client == sender) ? create_owner_pool() : create_referencing_pool();
		EXPECT_EQ(0x00, error_of(sender, { 0xD1, 'V', 'E', 'R', 'S', 'I', 'O', 'N' }, 5));
	}

	const auto pointer = std::static_pointer_cast<ExternalObjectPointer>(working_set_of(referencingClient)->get_object_by_id(81));
	const auto reference = std::static_pointer_cast<ExternalReferenceNAME>(working_set_of(referencingClient)->get_object_by_id(80));
	const auto definition = std::static_pointer_cast<ExternalObjectDefinition>(working_set_of(client)->get_object_by_id(70));
	EXPECT_EQ(NULL_OBJECT_ID, pointer->get_external_object_id());
	EXPECT_EQ(51, pointer->get_default_object_id());
	EXPECT_EQ(80, pointer->get_external_reference_name_id());
	EXPECT_FALSE(reference->get_enabled());
	EXPECT_EQ(client->get_NAME().get_full_name(), reference->get_name());
	EXPECT_FALSE(definition->get_enabled());
	EXPECT_EQ(3U, definition->get_object_ids().size());
	EXPECT_EQ(NULL_OBJECT_ID, shown_object());
}

TEST_F(VirtualTerminalServerExternalObjectTest, FocusOnAnExternalObjectLastsWhileItIsShown)
{
	auto referencingPool = create_referencing_pool();
	referencingPool[16] = 0x01; // The Data Mask shows the External Object Pointer 81
	referencingPool.insert(referencingPool.begin() + 18, { 0x51, 0x00, 0x00, 0x00, 0x00, 0x00 });
	referencingPool[referencingPool.size() - 2] = 0x5A; // It references Input Boolean 90
	auto ownerPool = create_owner_pool();
	ownerPool[ownerPool.size() - 2] = 0x5A; // The definition allows it
	ownerPool[ownerPool.size() - 1] = 0x00;
	ownerPool.insert(ownerPool.end(), { 0x5A, 0x00, 0x07, 0x00, 0x14, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x01, 0x00, 0x5B, 0x00, 0x17, 0x00, 0x00, 0x00, 0x00, 0x00 });
	ASSERT_TRUE(upload_pool(with_transfer_function(referencingPool), referencingClient));
	ASSERT_TRUE(upload_pool(with_transfer_function(ownerPool)));
	server->run_update();
	const auto owner = working_set_of(client);
	ASSERT_EQ(working_set_of(referencingClient), server->get_active_working_set());
	ASSERT_EQ(90, shown_object());

	// The owner can select its object, although it is not the active working set
	EXPECT_EQ(0x00, error_of(client, { 0xA2, 0x5A, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, 4));
	owner->set_object_focus(90);
	// Change Attribute on an unrelated Output Rectangle
	EXPECT_EQ(0x00, error_of(client, { 0xAF, 0x33, 0x00, 0x02, 0x07, 0x00, 0x00, 0x00 }, 4));
	EXPECT_EQ(90, owner->get_object_focus());

	// The referencing working set disables its reference, so the default object is shown instead
	EXPECT_EQ(0x00, error_of(referencingClient, { 0xAF, 0x50, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00 }, 4));
	EXPECT_EQ(NULL_OBJECT_ID, owner->get_object_focus());
	EXPECT_EQ(0x04, error_of(client, { 0xA2, 0x5A, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, 4)); // No longer shown

	// The owner takes the permission back
	EXPECT_EQ(0x00, error_of(referencingClient, { 0xAF, 0x50, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00 }, 4));
	owner->set_object_focus(90);
	EXPECT_EQ(0x00, error_of(client, { 0xAF, 0x46, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00 }, 4));
	EXPECT_EQ(NULL_OBJECT_ID, owner->get_object_focus());
}

TEST_F(VirtualTerminalServerExternalObjectTest, TheDefaultObjectCountsAsShownWhileTheReferenceIsNotValid)
{
	auto pool = create_referencing_pool();
	pool[16] = 0x01; // The Data Mask shows the External Object Pointer 81
	pool.insert(pool.begin() + 18, { 0x51, 0x00, 0x00, 0x00, 0x00, 0x00 });
	pool[pool.size() - 6] = 0x5A; // Its default object is Input Boolean 90
	pool.insert(pool.end(), { 0x5A, 0x00, 0x07, 0x00, 0x14, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x01, 0x00, 0x5B, 0x00, 0x17, 0x00, 0x00, 0x00, 0x00, 0x00 });
	ASSERT_TRUE(upload_pool(with_transfer_function(pool), referencingClient));
	server->run_update();
	const auto workingSet = working_set_of(referencingClient);
	ASSERT_EQ(NULL_OBJECT_ID, shown_object()); // The owner has no pool yet

	EXPECT_EQ(0x00, error_of(referencingClient, { 0xA2, 0x5A, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, 4));
	ASSERT_TRUE(upload_pool(with_transfer_function(create_owner_pool())));
	EXPECT_EQ(0x00, error_of(referencingClient, { 0xA8, 0x51, 0x00, 0xFF, 0x50, 0x00, 0xFF, 0xFF }, 3)); // References no object
	workingSet->set_object_focus(90);
	EXPECT_EQ(0x00, error_of(referencingClient, { 0xA8, 0x51, 0x00, 0xFF, 0x50, 0x00, 0x34, 0x00 }, 3));
	EXPECT_EQ(51, shown_object());
	EXPECT_EQ(NULL_OBJECT_ID, workingSet->get_object_focus());
	EXPECT_EQ(0x04, error_of(referencingClient, { 0xA2, 0x5A, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }, 4));
}

TEST_F(VirtualTerminalServerExternalObjectTest, AKeyGroupShowsOnlyKeys)
{
	auto ownerPool = create_owner_pool();
	ownerPool[ownerPool.size() - 2] = 0x5A; // The definition allows Key 90
	ownerPool[ownerPool.size() - 1] = 0x00;
	ownerPool.insert(ownerPool.end(), { 0x5A, 0x00, 0x05, 0x00, 0x01, 0x00, 0x00 });
	ASSERT_TRUE(upload_pool(with_transfer_function(create_referencing_pool()), referencingClient));
	ASSERT_TRUE(upload_pool(with_transfer_function(ownerPool)));

	EXPECT_EQ(51, shown_object()); // An Output Rectangle
	EXPECT_EQ(NULL_OBJECT_ID, shown_object(VirtualTerminalObjectType::KeyGroup));
	EXPECT_EQ(0x00, error_of(referencingClient, { 0xA8, 0x51, 0x00, 0xFF, 0x50, 0x00, 0x5A, 0x00 }, 3));
	EXPECT_EQ(90, shown_object(VirtualTerminalObjectType::KeyGroup));
	EXPECT_EQ(90, shown_object(VirtualTerminalObjectType::SoftKeyMask));
	EXPECT_EQ(NULL_OBJECT_ID, shown_object());
}

namespace
{
	/// @brief A test server that records when its own destructor runs
	class DestructionRecordingVTServer : public DerivedTestVTServer
	{
	public:
		DestructionRecordingVTServer(std::shared_ptr<InternalControlFunction> controlFunctionToUse, bool &destroyedFlag) :
		  DerivedTestVTServer(controlFunctionToUse),
		  destroyed(destroyedFlag)
		{
		}

		~DestructionRecordingVTServer() override
		{
			destroyed = true;
		}

	private:
		bool &destroyed;
		std::uint64_t extraMember = 0; ///< Makes this class larger than its base, as a VT application's server class usually is
	};
}

TEST(VirtualTerminalServerTest, DeletingAServerThroughABasePointerRunsTheDerivedDestructor)
{
	static_assert(std::has_virtual_destructor<VirtualTerminalServer>::value, "Applications derive their VT from VirtualTerminalServer");

	bool destroyed = false;
	std::unique_ptr<VirtualTerminalServer> server(new DestructionRecordingVTServer(test_helpers::create_mock_internal_control_function(0x80), destroyed));
	server.reset();
	EXPECT_TRUE(destroyed);
}
