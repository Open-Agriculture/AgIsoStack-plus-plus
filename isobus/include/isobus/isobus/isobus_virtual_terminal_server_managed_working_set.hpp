//================================================================================================
/// @file isobus_virtual_terminal_server_managed_working_set.hpp
///
/// @brief Defines a managed working set for a VT server.
/// @author Adrian Del Grosso
///
/// @copyright 2023 Adrian Del Grosso
//================================================================================================
#ifndef ISOBUS_VIRTUAL_TERMINAL_MANAGED_WORKING_SET_HPP
#define ISOBUS_VIRTUAL_TERMINAL_MANAGED_WORKING_SET_HPP

#include <array>
#include <atomic>
#include <functional>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

#include "isobus/isobus/can_badge.hpp"
#include "isobus/isobus/can_control_function.hpp"
#include "isobus/isobus/isobus_virtual_terminal_objects.hpp"
#include "isobus/isobus/isobus_virtual_terminal_working_set_base.hpp"
#include "isobus/utility/event_dispatcher.hpp"

namespace isobus
{
	class VirtualTerminalServer;

	/// @brief Defines a managed working set.
	/// @details This class is meant to be used as the basis for a VT server.
	/// It keeps track of one active object pool.
	class VirtualTerminalServerManagedWorkingSet : public VirtualTerminalWorkingSetBase
	{
	public:
		/// @brief Enumerates the states of the processing thread for the object pool
		enum class ObjectPoolProcessingThreadState
		{
			None, ///< No object pool has been parsed for this working set, or it was deleted
			Running, ///< We are currently parsing the object pool
			Success, ///< We have finished parsing the pool successfully and need to respond to the working set
			Fail, ///< The object pool is bad and we need to respond to the working set
			Joined ///< We have sent our response to the working set master and are done parsing
		};

		/// @brief One assignment of a Preferred Assignment command
		struct PreferredAuxiliaryAssignment
		{
			std::uint64_t inputUnitName = 0; ///< The NAME of the input unit
			std::uint16_t inputUnitModelIdentificationCode = 0; ///< The expected Model Identification Code of the input unit
			std::uint16_t functionObjectID = NULL_OBJECT_ID; ///< The Auxiliary Function object ID
			std::uint16_t inputObjectID = NULL_OBJECT_ID; ///< The Auxiliary Input object ID
		};

		static constexpr std::uint16_t NO_MODEL_IDENTIFICATION_CODE = 0xFFFF; ///< Until an Auxiliary Input Maintenance message is received

		/// @brief Default constructor
		VirtualTerminalServerManagedWorkingSet();

		/// @brief Constructor that takes a control function to associate with this working set
		/// @param[in] associatedControlFunction The control function to associate with this working set
		VirtualTerminalServerManagedWorkingSet(std::shared_ptr<ControlFunction> associatedControlFunction);

		/// @brief Destructor, joins the parsing thread if it is still running
		~VirtualTerminalServerManagedWorkingSet();

		/// @brief Starts a thread to parse the received object pool files
		/// @details The thread parses into an object tree of its own, which holds only the objects of the transfers it parses,
		/// so neither the object tree nor the transfers that the server and the application use change while it runs.
		/// @param[in] onParsingEnded Called on the parsing thread after the processing state becomes Success or Fail, can be nullptr
		void start_parsing_thread(const std::function<void()> &onParsingEnded = nullptr);

		/// @brief Joins the parsing thread
		/// @details If the pool was parsed successfully, its objects are added to the current object tree here,
		/// replacing objects with the same ID, and its transfers are marked as parsed, under the lock of lock_object_tree().
		/// If parsing failed, the faulting object and its parent are set here, and the object tree stays as it was.
		/// The transfers of the failed run stay unparsed. VirtualTerminalServer::update() then deletes the whole pool,
		/// so the faulting object and its parent are looked up here, before that.
		void join_parsing_thread();

		/// @brief Returns if any object pools are being managed for this working set master
		/// @returns true if at least 1 object pool has been received for this working set master, otherwise false
		bool get_any_object_pools() const;

		/// @brief Returns how many of the received object pool transfers are part of the pool in use
		/// @details They come before all others, as the transfers of a runtime update are kept apart until they are parsed.
		/// @returns The number of object pool transfers that have been parsed, or 0 if there is no pool in use
		std::size_t get_number_parsed_iop_files() const;

		/// @brief Returns the state of object pool processing, useful when parsing the object pool
		/// on its own thread.
		/// @returns The state of object pool processing
		ObjectPoolProcessingThreadState get_object_pool_processing_state() const;

		/// @brief Returns the control function that is the working set master
		/// @returns The control function that is the working set master
		std::shared_ptr<ControlFunction> get_control_function() const;

		/// @brief Returns the working set maintenance message timestamp
		/// @returns The working set maintenance message timestamp in milliseconds
		std::uint32_t get_working_set_maintenance_message_timestamp_ms() const;

		/// @brief Sets the timestamp for when we sent the maintenance message timestamp
		/// @param[in] value New timestamp value in milliseconds
		void set_working_set_maintenance_message_timestamp_ms(std::uint32_t value);

		/// @brief Returns the VT version the working set master reported in its last Working Set Maintenance message
		/// @returns The version byte, which is 0xFF for a version 2 or prior working set or before any maintenance message
		std::uint8_t get_working_set_version() const;

		/// @brief Sets the VT version the working set master reported in its Working Set Maintenance message
		/// @param[in] value The version byte of the maintenance message
		void set_working_set_version(std::uint8_t value);

		/// @brief Saves an event callback handle for the lifetime of this object
		/// which is useful for keeping track of callback lifetimes in a VT server
		/// @param[in] callbackHandle The event callback handle to save
		void save_callback_handle(isobus::EventCallbackHandle callbackHandle);

		/// @brief Clears all event callback handles for the this working set
		/// which is useful if you want to stop drawing this working set
		void clear_callback_handles();

		/// @brief Tells the server whether the pool being parsed must be answered with a Load Version response
		/// @returns True from a Load Version Command until the server has sent its Load Version response
		bool get_was_object_pool_loaded_from_non_volatile_memory() const;

		/// @brief Tells the server whether a restored pool must be answered with an Extended Load Version response
		/// @returns True if the restoring command was an Extended Load Version Command
		bool get_was_object_pool_loaded_with_extended_version_label() const;

		/// @brief Tells the server whether the pool being parsed must be answered with a Load Version response
		/// @param[in] value True when a Load Version Command restored the pool, false once its Load Version response has been sent
		/// @param[in] extendedVersionLabel True when the restoring command was an Extended Load Version Command
		void set_was_object_pool_loaded_from_non_volatile_memory(bool value, bool extendedVersionLabel, CANLibBadge<VirtualTerminalServer>);

		/// @brief Discards the object pool so that a loaded version can overwrite it or the client can transfer a new one, keeping the callback handles
		/// @details This holds the lock of lock_object_tree().
		void clear_object_pool_data(CANLibBadge<VirtualTerminalServer>);

		/// @brief Locks the object tree, so that the server can't add, replace or remove objects in it while another thread reads it
		/// @details The server changes which objects the object tree holds on the thread that calls VirtualTerminalServer::update():
		/// join_parsing_thread() adds and replaces the objects of a parsed pool, and clear_object_pool_data() removes all of them when
		/// the pool is deleted. Both hold this lock while they do, and so does nothing else in the library.
		/// A thread that reads get_object_tree(), get_object_by_id() or get_working_set_object() while another thread calls update(),
		/// for example to draw the working set, holds this lock while it reads. Objects it keeps a shared pointer to stay valid after that.
		/// The lock doesn't keep the attributes of the objects from changing, which commands do in update().
		/// The thread that calls update() needs no lock to read the object tree.
		/// Don't lock it twice on one thread, and don't wait for update() or for a lock its thread can hold while holding it.
		/// @returns The lock on the object tree, which is released when it is destroyed
		std::unique_lock<std::mutex> lock_object_tree();

		/// @brief Records that an Object Pool Transfer from this working set was dropped, so its object pool is incomplete. Deleting the object pool clears it.
		void set_object_pool_transfer_dropped();

		/// @brief Tells the server whether an Object Pool Transfer from this working set was dropped
		/// @returns True if a transfer was dropped and the object pool has not been deleted since
		bool get_object_pool_transfer_dropped() const;

		/// @brief Sets the object ID of the currently focused object
		/// @param[in] objectID The object ID to set as the focused object
		void set_object_focus(std::uint16_t objectID);

		/// @brief Returns the object ID of the currently focused object
		/// @returns The object ID of the currently focused object
		std::uint16_t get_object_focus() const;

		/// @brief Sets the input object the operator is currently editing.
		/// The application calls this when it opens or closes an input object for editing.
		/// @param[in] objectID The object ID of the input object open for editing, or NULL_OBJECT_ID when none
		void set_object_open_for_input(std::uint16_t objectID);

		/// @brief Returns the input object the operator is currently editing
		/// @returns The object ID of the input object open for editing, or NULL_OBJECT_ID when none
		std::uint16_t get_object_open_for_input() const;

		/// @brief Returns whether the last object pool parse replaced an object that already existed.
		/// Only valid once object_pool_parse_finished() has been called for that parse.
		/// @param[in] objectID The object ID to check
		/// @returns true if the last parse replaced the object with this ID
		bool was_object_replaced(std::uint16_t objectID) const;

		/// @brief Sets the timestamp for when we received the last auxiliary input maintenance message
		/// from the client.
		/// @param[in] value New timestamp value in milliseconds
		void set_auxiliary_input_maintenance_timestamp_ms(std::uint32_t value);

		/// @brief Returns the timestamp for when we received the last auxiliary input maintenance message
		/// from the client.
		/// @returns The timestamp for when we received the last auxiliary input maintenance message
		std::uint32_t get_auxiliary_input_maintenance_timestamp_ms() const;

		/// @brief Stores the last Auxiliary Input Type 2 Maintenance message from the client
		/// @param[in] modelIdentificationCode The Model Identification Code of the input unit
		/// @param[in] ready True if the status is Ready
		void set_auxiliary_input_maintenance_status(std::uint16_t modelIdentificationCode, bool ready);

		/// @brief Returns the Model Identification Code of the input unit
		/// @returns The code, or NO_MODEL_IDENTIFICATION_CODE if none was received
		std::uint16_t get_auxiliary_input_model_identification_code() const;

		/// @brief Returns if the input unit reported its status as Ready
		/// @returns True if Ready, otherwise false
		bool get_is_auxiliary_input_ready() const;

		/// @brief Stores the assignments of a valid Preferred Assignment command
		/// @param[in] assignments All preferred assignments of the working set
		void set_preferred_auxiliary_assignments(const std::vector<PreferredAuxiliaryAssignment> &assignments, CANLibBadge<VirtualTerminalServer>);

		/// @brief Returns the assignments of the last valid Preferred Assignment command
		/// @returns The preferred assignments, empty if none was received
		std::vector<PreferredAuxiliaryAssignment> get_preferred_auxiliary_assignments() const;

		/// @brief Returns if a valid Preferred Assignment command was received for the current object pool
		/// @returns True if one was received, otherwise false
		bool get_was_preferred_assignment_received() const;

		/// @brief Marks the working set for deletion/deactivation by the server.
		/// The server will call this when object pool deletion is requested for this working set
		/// by the appropriate working set master.
		void request_deletion();

		/// @brief Returns if the server has marked this working set for deletion
		/// @returns true if the working set should be deleted, otherwise false
		bool is_deletion_requested() const;

		/// @brief Set the IOP size used for download percentage calculations
		/// @param[in] newIopSize IOP size in bytes
		void set_iop_size(std::uint32_t newIopSize);

		/// @brief Function to retrieve the IOP load progress
		/// @returns state of the IOP loading in percentage (0-100.0). Returns 0 if the IOP size is not set.
		float iop_load_percentage() const;

		/// @brief Function to check the IOP loading state
		/// @returns true from the first transfer or Load Version of an object pool, and while any object pool is parsed, until the server joins the parsing thread, otherwise false
		bool is_object_pool_transfer_in_progress() const;

	private:
		class ObjectPoolParser; ///< Parses an object pool into an object tree of its own

		/// @brief Sets the object pool processing state to a new value
		/// @param[in] value The new state of processing the object pool
		void set_object_pool_processing_state(ObjectPoolProcessingThreadState value);

		/// @brief The object pool processing thread will execute this function when it runs
		void worker_thread_function();

		/// @brief Adds the objects of a successful parse to the object tree, and marks its transfers as parsed
		void take_over_parsed_objects();

		/// @brief Sets the faulting object of a failed parse and looks up its parent
		void set_fault_from_parser();

		std::unique_ptr<std::thread> objectPoolProcessingThread = nullptr; ///< A thread to process the object pool with, since that can be fairly time consuming.
		std::unique_ptr<ObjectPoolParser> objectPoolParser; ///< Holds the objects that the processing thread parses, until join_parsing_thread() adds them to the object tree
		std::shared_ptr<ControlFunction> workingSetControlFunction = nullptr; ///< Stores the control function associated with this working set
		std::vector<isobus::EventCallbackHandle> callbackHandles; ///< A convenient way to associate callback handles to a working set
		std::vector<PreferredAuxiliaryAssignment> preferredAuxiliaryAssignments; ///< The assignments of the last valid Preferred Assignment command
		mutable std::mutex auxiliaryControlMutex; ///< Protects the auxiliary input and preferred assignment state
		std::atomic<ObjectPoolProcessingThreadState> processingState = { ObjectPoolProcessingThreadState::None }; ///< Stores the state of processing the object pool, written by the parsing thread
		std::uint32_t workingSetMaintenanceMessageTimestamp_ms = 0; ///< A timestamp (in ms) to track sending of the maintenance message
		std::uint8_t workingSetVersion = 0xFF; ///< The VT version the working set master reported in its last maintenance message
		std::uint32_t auxiliaryInputMaintenanceMessageTimestamp_ms = 0; ///< A timestamp (in ms) to track if/when the working set sent an auxiliary input maintenance message
		std::uint16_t auxiliaryInputModelIdentificationCode = NO_MODEL_IDENTIFICATION_CODE; ///< The Model Identification Code of the input unit
		std::atomic<std::uint16_t> focusedObject = { NULL_OBJECT_ID }; ///< Stores the object ID of the currently focused object
		std::atomic<std::uint16_t> openForInputObject = { NULL_OBJECT_ID }; ///< Stores the object ID of the input object currently open for editing
		std::mutex objectTreeMutex; ///< Held while the server adds, replaces or removes objects of the object tree, see lock_object_tree()
		std::vector<std::uint16_t> replacedObjects; ///< Sorted IDs of the objects the last parse replaced, written by join_parsing_thread()
		bool isAuxiliaryInputReady = false; ///< True if the input unit reported its status as Ready
		bool wasPreferredAssignmentReceived = false; ///< True once a valid Preferred Assignment command is received
		bool wasLoadedFromNonVolatileMemory = false; ///< Used to tell the server how this object pool was obtained
		bool wasLoadedWithExtendedVersionLabel = false; ///< Used to tell the server which load version command restored this object pool
		bool workingSetDeletionRequested = false; ///< Used to tell the server to delete this working set
		bool objectPoolTransferDropped = false; ///< Set when an Object Pool Transfer from this working set was dropped, only used on the thread that calls update()
	};
} // namespace isobus

#endif // ISOBUS_VIRTUAL_TERMINAL_MANAGED_WORKING_SET_HPP
