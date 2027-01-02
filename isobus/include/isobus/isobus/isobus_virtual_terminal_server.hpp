//================================================================================================
/// @file isobus_virtual_terminal_server.hpp
///
/// @brief An abstract VT server.
/// @author Adrian Del Grosso
///
/// @copyright 2023 Adrian Del Grosso
//================================================================================================
#ifndef ISOBUS_VIRTUAL_TERMINAL_SERVER_HPP
#define ISOBUS_VIRTUAL_TERMINAL_SERVER_HPP

#include "isobus/isobus/can_callbacks.hpp"
#include "isobus/isobus/can_constants.hpp"
#include "isobus/isobus/can_internal_control_function.hpp"
#include "isobus/isobus/isobus_language_command_interface.hpp"
#include "isobus/isobus/isobus_virtual_terminal_base.hpp"
#include "isobus/isobus/isobus_virtual_terminal_server_managed_working_set.hpp"
#include "isobus/utility/event_dispatcher.hpp"
#include "isobus/utility/thread_synchronization.hpp"

#include <atomic>
#include <deque>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace isobus
{
	/// @brief This class is an abstract VT server interface.
	/// @details The VT is a control function that provides a way for operators to interact with other
	/// control functions via a GUI. A VT has a pixel-addressable (graphical) display.
	/// The information that is shown in display areas are defined by Data Masks, Alarm Masks and Soft Key Masks.
	/// The data for these masks is contained in object definitions that are loaded into a VT via the ISO 11783 CAN bus, or from non-volatile memory.
	/// See ISO 11783-6 for the complete definition of this interface, and the objects involved.
	/// Received commands are queued and processed in update(), so every function you override and every event dispatcher
	/// is called on the thread that calls update(), except on_update_needed(). Call process_macro(), the send functions
	/// and functions that read or change a working set, like set_object_focus() and set_object_open_for_input(), from that thread as well.
	/// A command is answered only when update() processes it, so call update() often, or wake it up from on_update_needed().
	class VirtualTerminalServer : public VirtualTerminalBase
	{
	public:
		/// @brief Enumerates how the server detected an unexpected shutdown of a working set master (ISO 11783-6 4.6.9)
		enum class UnexpectedShutdownReason : std::uint8_t
		{
			MaintenanceTimeout, ///< No Working Set Maintenance message was received for 3 seconds
			RepeatedInitiatingMessage, ///< A Working Set Maintenance message with the Initiating bit set was received from an already managed working set
			ActivationMessageUnanswered ///< A version 6 or later working set did not answer an activation message, also not after the retries (ISO 11783-6:2018 H.1)
		};

		/// @brief A pixel position on the canvas of a Graphics Context object, relative to the canvas's upper left corner
		struct GraphicsContextPoint
		{
			/// @brief Constructs the point at the canvas origin
			GraphicsContextPoint() = default;

			/// @brief Constructs a point, also from a braced list, which C++11 doesn't allow for a struct with member initializers
			/// @param[in] newX X position in pixels
			/// @param[in] newY Y position in pixels
			GraphicsContextPoint(std::int16_t newX, std::int16_t newY) :
			  x(newX),
			  y(newY)
			{
			}

			std::int16_t x = 0; ///< X position in pixels, can be outside the canvas
			std::int16_t y = 0; ///< Y position in pixels, can be outside the canvas
		};

		/// @brief A drawing sub-command of the Graphics Context command (ISO 11783-6 F.56), parsed and validated by the server
		/// @details The server has already updated the graphics cursor of the Graphics Context object to cursorAfter when it
		/// passes the operation on. The colours and the Line, Fill and Font Attributes to draw with are read from the object,
		/// see its Options bit 1. Which fields are used depends on the sub-command:
		/// - EraseRectangle, DrawRectangle, DrawClosedEllipse: the rectangle of width x height at cursorBefore.
		/// - DrawPoint: the pixel at cursorAfter.
		/// - DrawLine: the line from cursorBefore to cursorAfter.
		/// - DrawPolygon: from cursorBefore through points (canvas positions), polygonClosed when the last point is cursorBefore.
		/// - DrawText: text (8-bit or a WideString starting with FF FE) at cursorBefore, transparent or opaque.
		/// - DrawVTObject: the object objectID at cursorBefore.
		/// - CopyCanvasToPictureGraphic, CopyViewportToPictureGraphic: the Picture Graphic objectID to copy to.
		struct GraphicsContextDrawOperation
		{
			GraphicsContextSubCommandID subCommand = GraphicsContextSubCommandID::DrawPoint; ///< The drawing sub-command
			GraphicsContextPoint cursorBefore; ///< The graphics cursor before the sub-command
			GraphicsContextPoint cursorAfter; ///< The graphics cursor after the sub-command, as ISO 11783-6 Table F.1 moves it
			std::uint16_t width = 0; ///< Width of the rectangle or ellipse, or the text extent the cursor was moved by
			std::uint16_t height = 0; ///< Height of the rectangle or ellipse, or the text extent the cursor was moved by
			std::vector<GraphicsContextPoint> points; ///< The polygon points as canvas positions, in the order of the command
			bool polygonClosed = false; ///< The polygon is closed, so it is filled if a Fill Attributes object is set
			bool transparent = false; ///< The text is drawn transparent, otherwise on the background colour
			std::string text; ///< The text bytes as sent
			std::uint16_t objectID = NULL_OBJECT_ID; ///< The VT object to draw or the Picture Graphic to copy to
		};

		/// @brief Constructor for a VirtualTerminalServer
		/// @param[in] controlFunctionToUse The internal control function to use when sending messages to VT clients
		VirtualTerminalServer(std::shared_ptr<InternalControlFunction> controlFunctionToUse);

		/// @brief Destructor for the VirtualTerminalServer
		/// @details Before destroying the server, stop the CAN hardware interface, stop calling update(), then call join_parsing_threads(),
		/// so no received message is being queued and on_update_needed() is not running while it is destroyed.
		/// CANHardwareInterface::stop() waits for its thread to finish. The destructor joins the parsing threads too, only as a fallback.
		/// It is virtual, as applications derive their VT from this class and can delete it through a pointer to a base class.
		virtual ~VirtualTerminalServer();

		/// @brief Waits until every object pool parsing thread has ended, including those of working sets that have shut down
		/// @details Call it before destroying the server, see ~VirtualTerminalServer(). The parsing threads call on_update_needed(),
		/// which must not run once destruction has begun, even in a derived class's destructor.
		void join_parsing_threads();

		/// @brief Initializes the interface, which registers it with the network manager.
		void initialize();

		/// @brief Returns if the interface has been initialized yet.
		/// @returns true if initialize has been called on this object, otherwise false
		bool get_initialized() const;

		/// @brief Sets how many bytes of received messages can wait for update() to process them.
		/// @details A message is dropped only when the queue already holds at least this many bytes, so a single
		/// message larger than the limit (like a large object pool transfer) is still queued. A dropped message
		/// gets no response, except a dropped Object Pool Transfer, which makes the following End of Object Pool
		/// answer with an error. After a dropped Object Pool Transfer, every message from that client is dropped until update() processes the queue.
		/// The default is DEFAULT_MAX_RX_QUEUE_SIZE_BYTES, about 3 seconds of a fully loaded bus.
		/// Lower it on targets with little free memory, raise it if update() can stall for longer or several clients upload at once.
		/// A limit of 0 drops every message. The limit counts the queue only: while update() processes a batch, a new one can fill up,
		/// so up to twice the limit can be held.
		/// @param[in] sizeInBytes The limit in bytes
		void set_max_rx_queue_size(std::uint32_t sizeInBytes);

		/// @brief Returns the internal control function used by the VT server
		/// @returns The internal control function used by the VT server
		std::shared_ptr<InternalControlFunction> get_internal_control_function() const;

		/// @brief Returns a pointer to the currently active working set
		/// @returns Pointer to the currently active working set, or nullptr if none is active
		std::shared_ptr<VirtualTerminalServerManagedWorkingSet> get_active_working_set() const;

		/// @brief Checks if an object is shown on the active mask of a working set
		/// @param[in] workingSet The working set that owns the object
		/// @param[in] objectID The object to look for
		/// @returns true if the object is drawn on the working set's active mask or its soft key mask, following object pointers and skipping hidden containers, otherwise false.
		/// The other working sets are not known here, so an External Object Pointer counts as showing its default object
		static bool is_shown_on_active_mask(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet, std::uint16_t objectID);

		/// @brief Checks if a working set has locked a mask with the Lock/Unlock Mask command (ISO 11783-6:2018 F.46)
		/// @details While its mask is locked, keep showing the operator the mask as it was when the lock started, including its flashing
		/// and animated objects, and draw the changes only once the lock ends. Soft Key Masks and Alarm Masks are drawn as usual.
		/// The lock ends with an Unlock command, its timeout, release_mask_lock(), or when the mask is no longer visible.
		/// The mask lock event tells when a lock starts and ends.
		/// @param[in] workingSet The working set that owns the mask
		/// @param[in] maskObjectID The Data Mask to check
		/// @returns true if the mask is locked, otherwise false
		bool get_is_mask_locked(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet, std::uint16_t maskObjectID) const;

		/// @brief Releases the mask lock of a working set for an operator induced or proprietary reason (ISO 11783-6:2018 F.46),
		/// for example because the operator navigates to or activates an input object or Button on the locked mask
		/// @details The working set gets an unsolicited Lock/Unlock Mask response with the operator induced error bit.
		/// Call it on the thread that calls update().
		/// @param[in] workingSet The working set whose mask lock is released
		/// @returns true if the working set had locked its mask, otherwise false
		bool release_mask_lock(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief The Button Activation message allows the VT to transmit operator selection of a Button object to the Working
		/// Set Master
		/// @param[in] activationCode 0 for released, 1 for "pressed", 2 for "still held", or 3 for "aborted"
		/// @param[in] objectId Object ID of Button object
		/// @param[in] parentObjectId Object ID of parent Data Mask or in the case where the Button is in a visible Window Mask object, the Object ID of the Window Mask object
		/// @param[in] keyNumber Button key code (see ISO11783-6)
		/// @param[in] destination The VT client to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_button_activation_message(KeyActivationCode activationCode, std::uint16_t objectId, std::uint16_t parentObjectId, std::uint8_t keyNumber, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends the VT Change Numeric Value message
		/// @details The VT sends this message any time the operator enters a numeric value for an input object or variable,
		/// regardless of whether or not the value changed.This message is not sent if the input was aborted(in this case a VT ESC message would be sent instead).For input objects that have a numeric variable reference,
		/// the Object ID of the numeric variable object is used in this message.
		/// @param[in] objectId The object ID of the affected object
		/// @param[in] value The value that the referenced object was changed to
		/// @param[in] destination The control function to send the message to
		/// @returns True if the message was sent, otherwise false
		bool send_change_numeric_value_message(std::uint16_t objectId, std::uint32_t value, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends the VT Select Input Object message
		/// @details This message is sent by the VT any time an input field, Button, or Key object is selected (gets focus),
		/// deselected (loses focus), opened for edit or closed after edit by the operator or an ESC command.
		/// @param[in] objectId The object ID of the affected object
		/// @param[in] isObjectSelected True of the object has focus, false if the object has been deselected
		/// @param[in] isObjectOpenForInput True if the object is open for data input (only if the object is selected!), otherwise false.
		/// This flag is only sent from VT version 4 onward; the parameter is ignored for earlier VT versions.
		/// @param[in] destination The control function to send the message to
		/// @returns True if the message was sent, otherwise false
		bool send_select_input_object_message(std::uint16_t objectId, bool isObjectSelected, bool isObjectOpenForInput, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends the VT ESC message, when the operator or the VT aborts input
		/// @details When the operator aborts the input, also run the object's On ESC macros with process_macro() and EventID::OnESC.
		/// The server does that itself for an input it aborts through abort_input().
		/// @param[in] objectId Object ID where input was aborted, or NULL_OBJECT_ID if an error bit is set
		/// @param[in] errorBitfield 0, bit 0 if no input field is open, or bit 4 for any other error
		/// @param[in] destination The control function to send the message to
		/// @returns True if the message was sent, otherwise false
		bool send_esc_message(std::uint16_t objectId, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends the Pointing Event message, when the operator touches a Data Mask outside its Buttons and input fields
		/// @details The touch state is sent from VT version 4 on, and the parent mask and a transaction number from
		/// VT version 6 on, see ISO 11783-6 H.6. The transaction number goes up with each message.
		/// Before VT version 4 the message always means a press, so only a press is sent: a release or a held touch
		/// sends nothing and returns false.
		/// @param[in] touchState Released, pressed or still held
		/// @param[in] xPosition X position in pixels, relative to the top left corner of the Data Mask area
		/// @param[in] yPosition Y position in pixels, relative to the top left corner of the Data Mask area
		/// @param[in] parentMaskObjectId Object ID of the touched Data Mask
		/// @param[in] destination The VT client to send the message to
		/// @returns True if the message was sent, otherwise false, also for a release or a held touch before VT version 4
		bool send_pointing_event_message(KeyActivationCode touchState, std::uint16_t xPosition, std::uint16_t yPosition, std::uint16_t parentMaskObjectId, std::shared_ptr<ControlFunction> destination);

		/// @brief Sends the VT On User-Layout Hide/Show message, when a Window Mask, Key Group, or the masks of an inactive working set are shown or hidden
		/// @details Applies to VT version 4 and later, see ISO 11783-6:2018 H.20 and Table 3. A transaction number is added from VT version 6 on.
		/// Send it only when a state changes, and at most 5 times per second for each mask; the server does not limit the rate.
		/// The working set answers with the state it accepts, see get_on_user_layout_hide_show_response_event_dispatcher().
		/// @param[in] destination The VT client to send the message to
		/// @param[in] objectID Object ID of the Window Mask, Key Group, Data Mask or Soft Key Mask
		/// @param[in] shown True if the object is shown, false if it is hidden
		/// @param[in] secondObjectID Object ID of a second object, or NULL_OBJECT_ID
		/// @param[in] secondShown True if the second object is shown, ignored for NULL_OBJECT_ID
		/// @returns True if the message was sent, otherwise false, also before VT version 4
		bool send_user_layout_hide_show(std::shared_ptr<ControlFunction> destination,
		                                std::uint16_t objectID,
		                                bool shown,
		                                std::uint16_t secondObjectID = NULL_OBJECT_ID,
		                                bool secondShown = false);

		/// @brief The Button Activation message allows the VT to transmit operator selection of a key object to the Working
		/// Set Master
		/// @param[in] activationCode 0 for released, 1 for "pressed", 2 for "still held", or 3 for "aborted"
		/// @param[in] objectId Object ID of Button object
		/// @param[in] parentObjectId Object ID of parent Data Mask or in the case where the Button is in a visible Window Mask object, the Object ID of the Window Mask object
		/// @param[in] keyNumber Button key code (see ISO11783-6)
		/// @param[in] destination The VT client to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_soft_key_activation_message(KeyActivationCode activationCode, std::uint16_t objectId, std::uint16_t parentObjectId, std::uint8_t keyNumber, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends the VT Change String Value Message.
		/// The VT uses this message to transfer a string entered into an Input String object or referenced String
		/// Variable object.
		/// @param[in] objectId The object ID that was altered, either for a string variable or an input string
		/// @param[in] value The entered string
		/// @param[in] destination The VT client to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_string_value_message(std::uint16_t objectId, const std::string &value, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Conditionally executes a macro. If the object passed in is of the specified type, and
		/// a macro is defined for that object, the macro will be executed if the macro event matches the
		/// event ID of the macro.
		/// Call it on the thread that calls update().
		/// @param[in] object The object to check for a macro (or macros) to execute
		/// @param[in] macroEvent The event ID of the macro(s) to execute
		/// @param[in] targetObjectType The type of object that the macro is defined for. Used to validate the object
		/// @param[in] workingset The working set to execute the macro on
		void process_macro(std::shared_ptr<isobus::VTObject> object, isobus::EventID macroEvent, isobus::VirtualTerminalObjectType targetObjectType, std::shared_ptr<isobus::VirtualTerminalServerManagedWorkingSet> workingset);

		// ----------- Mandatory Functions you must implement -----------------------

		/// @brief This function is called when the client wants to know if the server has enough memory to store the object pool.
		/// You should return true if the server has enough memory to store the object pool, otherwise false.
		/// @details From VT version 4 the requested memory includes the estimated storage of the Graphics Context objects in the pool,
		/// so compare it with all the memory the pool can use, also for their canvases (ISO 11783-6:2018 D.2). For an update of the pool at runtime
		/// it is only the size of the update (C.2.6). Any control function can send Get Memory, so a VT that reserves memory here should not do it
		/// for a request of 0 or for a control function that is not a working set master yet (C.2.2, D.2). The canvases can also be reserved later, in reserve_object_pool_memory().
		/// @param[in] requestedMemory The amount of memory requested by the client
		/// @returns True if the server has enough memory to store the object pool, otherwise false
		virtual bool get_is_enough_memory(std::uint32_t requestedMemory) const = 0;

		/// @brief This function is called when the client wants to know the version of the VT.
		/// @returns The version of the VT
		virtual VTVersion get_version() const = 0;

		/// @brief This function is called when the interface wants to know the number of navigation soft keys.
		/// @returns The number of navigation soft keys
		virtual std::uint8_t get_number_of_navigation_soft_keys() const = 0;

		/// @brief This function is called when the interface needs to know the number of x pixels (width) of your soft keys
		/// @returns The number of x pixels (width) of your soft keys
		virtual std::uint8_t get_soft_key_descriptor_x_pixel_width() const = 0;

		/// @brief This function is called when the interface needs to know the number of y pixels (height) of your soft keys
		/// @returns The number of y pixels (height) of your soft keys
		virtual std::uint8_t get_soft_key_descriptor_y_pixel_height() const = 0;

		/// @brief This function is called when the interface needs to know the number of possible virtual soft keys in your soft key mask render area
		/// @returns The number of possible virtual soft keys in your soft key mask render area
		virtual std::uint8_t get_number_of_possible_virtual_soft_keys_in_soft_key_mask() const = 0;

		/// @brief This function is called when the interface needs to know the number of physical soft keys
		/// @returns The number of physical soft keys
		virtual std::uint8_t get_number_of_physical_soft_keys() const = 0;

		/// @brief This function is called when the interface needs to know the number of x pixels (width) of your data key mask render area
		/// @returns The number of x pixels (width) of your soft key mask render area
		virtual std::uint16_t get_data_mask_area_size_x_pixels() const = 0;

		/// @brief This function is called when the interface needs to know the number of y pixels (height) of your data key mask render area
		/// @returns The number of y pixels (height) of your data key mask render area
		virtual std::uint16_t get_data_mask_area_size_y_pixels() const = 0;

		/// @brief This function is called from update() when an End of Object Pool message was answered with an error,
		/// or when a mask showed a missing object and its pool was deleted (see validate_shown_masks()), also when a runtime update of the pool
		/// leaves the shown masks of the active working set with a missing object, which the End of Object Pool response reports
		/// @details It follows object_pool_deleted() or object_pool_parse_finished() for that pool. Alert the operator that the working set is suspended, and why.
		/// It is not called for a pool deleted by a Delete Object Pool command.
		/// When reserve_object_pool_memory() returned false, errorCodes has bit 1 set and objectPoolErrorCodes has "object pool was deleted from volatile memory" set,
		/// also for a pool that a Load Version restored, whose Load Version response reports "insufficient memory available" instead.
		/// For a mask that showed a missing object, errorCodes has bit 0 set and objectPoolErrorCodes has "unknown object reference" and
		/// "object pool was deleted from volatile memory" set. For a missing child or Object Pointer target, faultingObjectID is the missing object and
		/// parentIDOfFaultingObject the object that references it. For a missing variable, attribute object, fill pattern or macro, faultingObjectID is
		/// the object that references it and parentIDOfFaultingObject the parent of that object.
		/// @param[in] workingSet The working set that is suspended
		/// @param[in] errorCodes Byte 2 of the response: bit 0 = errors in the object pool, bit 1 = the VT ran out of memory, bit 4 = any other error
		/// @param[in] parentIDOfFaultingObject The parent object ID of the faulty object, or NULL_OBJECT_ID
		/// @param[in] faultingObjectID The faulty object's ID, or NULL_OBJECT_ID
		/// @param[in] objectPoolErrorCodes Byte 7 of the response, a bitfield of ObjectPoolErrorBit
		virtual void suspend_working_set(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet,
		                                 std::uint8_t errorCodes,
		                                 std::uint16_t parentIDOfFaultingObject,
		                                 std::uint16_t faultingObjectID,
		                                 std::uint8_t objectPoolErrorCodes) = 0;

		/// @brief This function is called when the interface needs to know the wide chars you support
		/// @param[in] codePlane The code plane to inquire about
		/// @param[in] firstWideCharInInquiryRange The first wide char in the inquiry range
		/// @param[in] lastWideCharInInquiryRange The last wide char in the inquiry range
		/// @param[out] numberOfRanges The number of wide char ranges supported
		/// @param[out] wideCharRangeArray The wide char range array
		/// @returns The error code for the supported wide chars inquiry
		virtual SupportedWideCharsErrorCode get_supported_wide_chars(std::uint8_t codePlane,
		                                                             std::uint16_t firstWideCharInInquiryRange,
		                                                             std::uint16_t lastWideCharInInquiryRange,
		                                                             std::uint8_t &numberOfRanges,
		                                                             std::vector<std::uint8_t> &wideCharRangeArray) = 0;

		/// @brief This function is called when the interface needs to know what versions of object pools are available for a client.
		/// @details Return them in the order they were stored, the last stored one last. A version command with a blank label refers
		/// to the last stored version (ISO 11783-6:2018, E.4 to E.8), and the server takes the last label of this list for it.
		/// @param[in] clientNAME The client requesting the object pool versions
		/// @returns A vector of object pool versions available for the client
		virtual std::vector<std::array<std::uint8_t, 7>> get_versions(NAME clientNAME) = 0;

		/// @brief This function is called when the interface needs to know what extended (32 byte label) versions of object pools are available for a client.
		/// @details Only the versions stored with a 32 byte label belong here, the 7 byte ones are returned by get_versions().
		/// Return an empty vector if this VT does not support extended versions (VT version 4 and older).
		/// As for get_versions(), return them in the order they were stored, the last stored one last.
		/// @param[in] clientNAME The client requesting the object pool versions
		/// @returns A vector of extended object pool versions available for the client
		virtual std::vector<std::array<std::uint8_t, 32>> get_extended_versions(NAME clientNAME) = 0;

		/// @brief This function is called when the interface needs to know what objects are supported by the server.
		/// @returns A vector of supported objects
		virtual std::vector<std::uint8_t> get_supported_objects() const = 0;

		/// @brief This function is called when the client wants the server to load a previously stored object pool.
		/// If there exists in the VT's non-volatile memory an object pool matching the provided version label,
		/// return it. If one does not exist, return an empty vector.
		/// @note The label is 7 bytes for a (Load/Store/Delete) Version command and 32 bytes for an Extended Version command.
		/// The two label sizes are separate versions, even if the padded text is the same.
		/// @param[in] versionLabel The object pool version to load for the given client NAME
		/// @param[in] clientNAME The client requesting the object pool
		/// @returns The requested object pool associated with the version label.
		virtual std::vector<std::uint8_t> load_version(const std::vector<std::uint8_t> &versionLabel, NAME clientNAME) = 0;

		/// @brief This function is called when the client wants the server to save an object pool
		/// to the VT's non-volatile memory.
		/// If the object pool is saved successfully, return true, otherwise return false.
		/// @note This is called once per object pool transfer, in transfer order. Before the first call of a store,
		/// the server calls delete_version() with the same label, so the expectation is that you will append
		/// each objectPool together into one large file, which then holds only the latest store.
		/// @note The label is 7 bytes for a (Load/Store/Delete) Version command and 32 bytes for an Extended Version command.
		/// The two label sizes are separate versions, even if the padded text is the same.
		/// @param[in] objectPool The object pool data to save
		/// @param[in] versionLabel The object pool version to save for the given client NAME
		/// @param[in] clientNAME The client requesting the object pool
		/// @returns The requested object pool associated with the version label.
		virtual bool save_version(const std::vector<std::uint8_t> &objectPool, const std::vector<std::uint8_t> &versionLabel, NAME clientNAME) = 0;

		/// @brief This function is called when the client wants the server to delete a stored object pool.
		/// All object pool files matching the specified version label should then be deleted from the VT's
		/// non-volatile storage.
		/// @details The server also calls this at the start of a (Extended) Store Version command, before save_version(),
		/// so a store replaces the version with the same label. Return false when nothing is stored under the label.
		/// @note The label is 7 bytes for a (Load/Store/Delete) Version command and 32 bytes for an Extended Version command.
		/// The two label sizes are separate versions, even if the padded text is the same.
		/// @param[in] versionLabel The version label for the object pool(s) to delete
		/// @param[in] clientNAME The NAME of the client that is requesting deletion
		/// @returns True if the version was deleted from VT non-volatile storage, otherwise false.
		virtual bool delete_version(const std::vector<std::uint8_t> &versionLabel, NAME clientNAME) = 0;

		/// @brief This function is called when the client wants the server to delete ALL stored version object pools of one label length associated to its NAME.
		/// All object pool files with a version label of the given length matching the specified client NAME should then be deleted from the VT's
		/// non-volatile storage. Object pools stored under the other label length, or owned by another client, must be kept.
		/// @note This is called for a Delete Version or Extended Delete Version command whose label is a single asterisk padded with spaces,
		/// and only when get_version() reports VT version 6.
		/// @param[in] versionLabelLength 7 for the Delete Version command, 32 for the Extended Delete Version command
		/// @param[in] clientNAME The NAME of the client that is requesting deletion
		/// @returns True if all relevant object pools were deleted from VT non-volatile storage, otherwise false.
		virtual bool delete_all_versions(std::uint8_t versionLabelLength, NAME clientNAME) = 0;

		/// @brief This function is called when the client wants the server to delete its object pool from volatile storage.
		/// @attention This does not mean to delete the pool from non-volatile memory!!! This only deactivates the active pool.
		/// @details This command can be used by an implement when it wants to move its object pool to another VT,
		/// or when it is shutting down or during the development of object pools.
		/// Stop presenting the working set and do not inform the operator (ISO 11783-6 4.6.9).
		/// When you return true, the server clears the active working set if it was this one and deletes the object pool,
		/// but keeps managing the working set, so the client can transfer a new object pool.
		/// The server rejects the command without calling this while the working set's object pool is being parsed.
		/// @param[in] clientNAME The NAME of the client that is requesting deletion
		/// @returns True if the client's object pool can be deleted, otherwise false.
		virtual bool delete_object_pool(NAME clientNAME) = 0;

		/// @brief This function is called when a working set master has shut down unexpectedly (ISO 11783-6 4.6.9).
		/// @details As soon as the shutdown is detected, the server stops managing the working set, so its volatile object pool is discarded
		/// and any further message from it is NACKed until it sends a new Working Set Maintenance message with the Initiating bit set
		/// (a version 2 or prior client has to send a Working Set Master message first).
		/// The client can already be managed again as a new working set when this is called, so compare the workingSet pointer,
		/// not its control function or NAME, to find what to remove.
		/// If it was the active working set, the server also clears the active working set reported in the VT Status message.
		/// This function is called afterwards from update(), once any object pool parsing for the working set has finished.
		/// You should inform the operator (unless an exception in 4.6.9 applies), stop presenting this working set and remove its
		/// auxiliary assignments. Selecting another working set to be active is up to you.
		/// @param[in] workingSet The working set that shut down, which the server no longer manages
		/// @param[in] reason How the unexpected shutdown was detected
		virtual void handle_unexpected_working_set_shutdown(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet, UnexpectedShutdownReason reason) = 0;

		/// @brief Called when a working set sends an ESC command, or when a command removes, hides or replaces the object open
		/// for input. Close the open input, if any, before returning, clear it with set_object_open_for_input(NULL_OBJECT_ID),
		/// and send VT Select Input Object with the object deselected, but not the VT ESC message. If no input is open, send nothing and
		/// return NULL_OBJECT_ID, the server then deselects the focused object itself.
		/// @param[in] workingSet The working set that sent the ESC command
		/// The server runs the On ESC macros of the object returned.
		/// @returns The object ID of the object whose input was aborted, or NULL_OBJECT_ID if no object was open for input
		virtual std::uint16_t abort_input(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet) = 0;

		//------------ Optional functions you can override --------------------

		/// @brief If you want to override the graphics mode from its default 256 color mode, you can override this function.
		/// Though, that would be unusual.
		/// @returns The graphic mode of the VT to report to clients
		virtual VirtualTerminalBase::GraphicMode get_graphic_mode() const;

		/// @brief If you want to override the amount of time the VT reports it takes to power up, you can override this function.
		/// @returns The amount of time the VT reports it takes to power up, or 255 if it is not known
		virtual std::uint8_t get_powerup_time() const;

		/// @brief By default, the VT server will report that it supports all small and large fonts.
		/// If you want to override this, you can override this function.
		/// @returns The bitfield of supported small fonts
		virtual std::uint8_t get_supported_small_fonts_bitfield() const;

		/// @brief By default, the VT server will report that it supports all small and large fonts.
		/// If you want to override this, you can override this function.
		/// @returns The bitfield of supported large fonts
		virtual std::uint8_t get_supported_large_fonts_bitfield() const;

		/// @brief By default, a version 6 VT server will report that it supports all font styles, and an older one
		/// that it supports normal, bold, crossed out, underlined, italic and proportional.
		/// If you want to override this, you can override this function.
		/// @returns The bitfield of supported font styles
		virtual std::uint8_t get_supported_font_styles_bitfield() const;

		/// @brief This function is called when the Identify VT message is received (VT version 4 and later)
		/// @details Unless an Alarm Mask is active, show the VT Number (function instance + 1) to the operator for 3 s (ISO 11783-6:2018 D.18).
		/// The server sends the Identify VT response itself when the message was sent destination-specific (D.19).
		virtual void identify_vt();

		/// @brief This function is called when the Screen capture command is received
		/// @details The default implementation answers that Screen Capture is not enabled.
		/// @param[in] item Item requested from the Screen Capture command
		/// @param[in] path Path requested from the Screen Capture command
		/// @param[in] requestor The control function requesting screen capture
		virtual void screen_capture(std::uint8_t item, std::uint8_t path, std::shared_ptr<ControlFunction> requestor);

		/// @brief Tells if the VT shows one of its own User-Layout Data Masks (ISO 11783-6 4.7.2)
		/// @details While it does, the VT owns the Data Mask: Select Input Object commands fail with "any other error"
		/// (4.7.13 a), and a working set whose object pool was accepted is not made the active working set by update().
		/// update() offers such a working set only once, when its pool is accepted, so it is not selected later either:
		/// when the operator leaves the User-Layout Data Mask, the application calls select_working_set() itself.
		/// @returns true while a User-Layout Data Mask is shown. The default implementation returns false.
		virtual bool get_is_user_layout_shown() const;

		/// @brief This function returns the Background colour of VT’s User-Layout Data Masks
		/// Used in the Get Window Mask Data response
		/// @returns The background color on the datamasks
		virtual std::uint8_t get_user_layout_datamask_bg_color() const;

		/// @brief This function returns the Background colour of VT’s Key-Cells when on a User-Layout softkey mask
		/// Used in the Get Window Mask Data response
		/// @returns The background color on the softkey mask
		virtual std::uint8_t get_user_layout_softkeymask_bg_color() const;

		/// @brief Callback function which is called before the transferred IOP data parsing is started
		/// Useful to save IOP data for debugging purposes in the case if the parsing would lead to a crash
		/// @param[in] ws the working set which object pool processing is about to be started
		virtual void transferred_object_pool_parse_start(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &ws) const;

		/// @brief This function is called from update() once a transferred or restored object pool has been parsed and answered
		/// @details If no working set was active and this one is selectable, select_working_set() has already been called for it,
		/// unless get_is_user_layout_shown() returned true; then the application selects it when it leaves the User-Layout.
		/// When a transferred pool failed, the server has already deleted it, and object_pool_deleted() follows. A failed Load Version doesn't delete the pool.
		/// @param[in] workingSet The working set whose object pool was parsed
		/// @param[in] success True if the object pool was accepted, false if the response reported an error
		virtual void object_pool_parse_finished(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet, bool success);

		/// @brief This function is called from update() when a transferred, updated or restored object pool has been parsed, before it is answered
		/// @details Reserve here the memory the pool needs besides its objects, like the canvases of its Graphics Context objects.
		/// The object tree already contains the parsed objects. For an update at runtime, those that were in the pool before are there too.
		/// It is only called for a pool with a working set object. When it returns false, the server deletes the whole pool,
		/// answers the End of Object Pool message with "VT ran out of memory during transfer" and "object pool was deleted from volatile memory",
		/// or a Load Version with "insufficient memory available" (ISO 11783-6:2018 C.2.5, C.2.6, E.7, E.15),
		/// and the next update() reports it with object_pool_deleted() and suspend_working_set().
		/// Release what was reserved before returning false, or in object_pool_deleted().
		/// @param[in] workingSet The working set whose object pool was parsed
		/// @returns True if the memory is reserved and the pool can be accepted, false if the VT ran out of memory. The default returns true.
		virtual bool reserve_object_pool_memory(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief This function is called from update() when an object pool is accepted while no working set is active,
		/// and its Working Set object is selectable
		/// @details By default the server makes it the active working set. If an override leaves it inactive, the next accepted pool is offered too.
		/// It is called before object_pool_parse_finished() of the same update(), and not when the active working set's pool is extended or replaced.
		/// @param[in] workingSet The working set that can become active
		virtual void select_working_set(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief Checks if an object is drawn when another object is drawn
		/// @details Follows Object Pointers, visible Containers, and the shown item of lists and animations.
		/// An External Object Pointer counts as showing its default object. Use the overload with a list of working sets to follow the reference.
		/// @param[in] workingSet The working set that owns the objects
		/// @param[in] rootID The object to start at, like a mask
		/// @param[in] objectID The object to look for
		/// @returns True if the object is drawn, otherwise false
		static bool get_is_drawn_by(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet, std::uint16_t rootID, std::uint16_t objectID);

		/// @brief Checks if an object is drawn when an object of the same or another working set is drawn
		/// @details Like the other overload, but an External Object Pointer shows the referenced object if the reference is valid
		/// @param[in] rootOwner The working set that owns the object to start at
		/// @param[in] rootID The object to start at, like a mask
		/// @param[in] objectOwner The working set that owns the object to look for
		/// @param[in] objectID The object to look for
		/// @param[in] workingSets The working sets that External Object Pointers can refer to
		/// @returns True if the object is drawn, otherwise false
		static bool get_is_drawn_by(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &rootOwner,
		                            std::uint16_t rootID,
		                            const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &objectOwner,
		                            std::uint16_t objectID,
		                            const std::vector<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> &workingSets);

		/// @brief Tells if an Animation object is visible, called from update() for each enabled Animation object with a refresh interval
		/// @details The server only advances visible animations (ISO 11783-6:2018 B.25). By default an animation is visible when
		/// the active mask of the active working set shows it, also through an External Object Pointer to another working set.
		/// Override this if the application shows objects in other places too, like a User-Layout Data Mask.
		/// @param[in] workingSet The working set that owns the animation
		/// @param[in] objectID The object ID of the animation
		/// @returns True if the animation is visible, otherwise false
		virtual bool get_is_animation_visible(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet, std::uint16_t objectID) const;

		/// @brief This function is called from update() when an Animation object has moved on to its next item
		/// @details By default it raises a repaint event for the working set, which may not be the active one if an External Object Pointer
		/// shows the animation. Override it to redraw only the animation.
		/// @param[in] workingSet The working set that owns the animation
		/// @param[in] objectID The object ID of the animation
		virtual void animation_advanced(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet, std::uint16_t objectID);

		/// @brief This function is called when the active working set asks the VT to activate another one (ISO 11783-6:2018 F.64)
		/// @details The server has already checked the command: the working set has an object pool whose active mask is a Data Mask,
		/// and no Alarm Mask is shown. The Working Set object may be one the operator can't select.
		/// By default the server calls select_working_set() and a repaint event follows. Override this if the application
		/// has more to do when the active working set changes. Afterwards the server takes the focus from the previous working set,
		/// which closes an open input through abort_input(), sends a VT Status message, and runs the On Hide and On Show macros of the masks.
		/// @param[in] workingSet The working set to activate
		/// @returns True if the working set is active now, false to answer the command with "any other error"
		virtual bool activate_requested_working_set(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief This function is called from update() after the server deleted an object pool, because delete_object_pool() returned true,
		/// because an Object Pool Transfer of it was dropped (see set_max_rx_queue_size()), because its End of Object Pool failed,
		/// or because reserve_object_pool_memory() returned false.
		/// A failed End of Object Pool deletes the whole pool, also the pool from before an update (ISO 11783-6:2018 C.2.5, C.2.6).
		/// @details This is the place to stop presenting the working set. For a Delete Object Pool command, delete_object_pool() is called before the pool is deleted.
		/// The active working set is already cleared, and a new object pool from the same client is only answered after this call.
		/// @param[in] workingSet The working set whose object pool was deleted
		virtual void object_pool_deleted(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief This function is called when a client sends a valid Control Audio Signal command
		/// @details Override it to play the tone. The server answers the command as successful in any case.
		/// An activation count of 0 means the client wants the current audio signal to stop.
		/// @param[in] activations The number of times the tone shall be played, 0 to stop the current signal
		/// @param[in] frequencyHz The tone frequency in Hz
		/// @param[in] onTimeMs How long each tone is played, in ms
		/// @param[in] offTimeMs The pause between two tones, in ms
		/// @param[in] source The control function that sent the command
		virtual void control_audio_signal(std::uint8_t activations,
		                                  std::uint16_t frequencyHz,
		                                  std::uint16_t onTimeMs,
		                                  std::uint16_t offTimeMs,
		                                  std::shared_ptr<ControlFunction> source);

		/// @brief This function is called before a Control Audio Signal command is passed to control_audio_signal()
		/// @details Override it to report that the audio device is busy, for example while it plays the signal of another
		/// working set. The command is then answered with the "audio device is busy" error and not passed on (ISO 11783-6 F.11).
		/// Return false for the working set whose signal is playing, so it can replace or stop its own signal (F.10).
		/// @param[in] source The control function that sent the command
		/// @returns true if the audio device cannot take the command now, otherwise false
		virtual bool get_is_audio_device_busy(std::shared_ptr<ControlFunction> source) const;

		/// @brief This function is called when a client sends a Set Audio Volume command
		/// @details Override it to apply the volume to subsequent audio signals. The server answers the command in any case.
		/// @param[in] volumePercent The requested volume in percent, 0 to 100. A larger value in the command is passed on as 100.
		/// @param[in] source The control function that sent the command
		virtual void set_audio_volume(std::uint8_t volumePercent, std::shared_ptr<ControlFunction> source);

		/// @brief This function is called from update() when a client sends a Preferred Assignment command, to decide the response
		/// @details Override it to validate the command against the auxiliary inputs and functions the application knows (ISO 11783-6 J.5, J.7.7).
		/// The server sends exactly one Preferred Assignment response (J.7.8) built from the returned values, right after this function returns,
		/// so the application must not send its own response. A command with any error has to be ignored as a whole. If the command is accepted,
		/// the application starts its assignment process only after the response, for example once update() has returned.
		/// When this function returns 0, the server stores the assignments of the command in the working set,
		/// see VirtualTerminalServerManagedWorkingSet::get_preferred_auxiliary_assignments(), and after the response it applies them,
		/// unless set_auxiliary_assignments_handled_by_application() was set to true.
		/// The default implementation checks the command against the object pools of the managed working sets:
		/// the input units, their Model Identification Codes and Ready status from the Auxiliary Input Type 2 Maintenance message,
		/// the Auxiliary Function and Auxiliary Input Type 2 objects, duplicate functions and a command that ends too early.
		/// @param[in] workingSet The working set that sent the command
		/// @param[in] data The complete command, starting with the VT function byte. It can carry padding after the announced assignments.
		/// @param[out] faultyFunctionObjectID The Auxiliary Function object ID of the first faulty assignment. It is NULL_OBJECT_ID when called,
		/// and the server sends NULL_OBJECT_ID if no error bit is returned.
		/// @returns The PreferredAssignmentErrorBit flags, 0 if the command is accepted
		virtual std::uint8_t check_preferred_assignment(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet,
		                                                const std::vector<std::uint8_t> &data,
		                                                std::uint16_t &faultyFunctionObjectID);

		/// @brief Called when update() has new work: a received message was queued while none was waiting, or an object pool finished parsing
		/// @details This is the only function of this class that is called outside the thread that calls update(): on the thread that
		/// receives CAN messages and on each thread that parses an object pool, so it can run on several threads at once. Override it to wake
		/// the thread that calls update(), for example by posting an event to it, so commands and parsed object pools are answered without
		/// waiting for the next periodic update(). It must return quickly, must not call into the server, and must not wait for anything the
		/// thread that calls update() can hold, because update() waits for the parsing threads to end. See ~VirtualTerminalServer()
		/// for the order to shut down in.
		virtual void on_update_needed();

		/// @brief An object of another working set that an External Object Pointer shows
		struct ExternalObject
		{
			std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet; ///< The working set that owns the object. Its pool gives all attributes, and it gets all messages about the object
			std::shared_ptr<VTObject> object; ///< The object, after the Object Pointers that follow directly
			std::uint16_t definitionObjectID = NULL_OBJECT_ID; ///< The External Object Definition that allows it, sent as the parent object ID in messages about the object
		};

		/// @brief Finds the object an External Object Pointer shows (ISO 11783-6:2018 4.6.11.6)
		/// @details If there is none, the pointer shows its default object, which is in its own object pool. The result can change with
		/// every command to either working set and when one of them disconnects, so look it up each time the object is drawn.
		/// The repaint event names the working set that sent the command: also redraw a mask that shows objects of that working set.
		/// Call this from the thread that calls update(), or hold the object tree locks of the working sets passed to it
		/// (VirtualTerminalServerManagedWorkingSet::lock_object_tree()).
		/// @param[in] workingSet The working set that owns the pointer
		/// @param[in] pointer The External Object Pointer
		/// @param[in] parentType The type of the object that holds the pointer. A Soft Key Mask and a Key Group show only Keys, other parents no Keys
		/// @param[in] workingSets The working sets to search
		/// @param[out] externalObject The object, unchanged if there is none
		/// @returns True if the reference is valid
		static bool get_external_object(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet,
		                                const ExternalObjectPointer &pointer,
		                                VirtualTerminalObjectType parentType,
		                                const std::vector<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> &workingSets,
		                                ExternalObject &externalObject);

		/// @brief Finds the object an External Object Pointer shows, searching all working sets of this server
		/// @details Only for the thread that calls update(), as it reads the list of working sets
		/// @param[in] workingSet The working set that owns the pointer
		/// @param[in] pointer The External Object Pointer
		/// @param[in] parentType The type of the object that holds the pointer
		/// @param[out] externalObject The object, unchanged if there is none
		/// @returns True if the reference is valid
		bool get_external_object(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet,
		                         const ExternalObjectPointer &pointer,
		                         VirtualTerminalObjectType parentType,
		                         ExternalObject &externalObject) const;

		//-------------- Callbacks/Event driven interface ---------------------

		/// @brief Returns the event dispatcher for repaint events
		/// @returns The event dispatcher for repaint events
		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> &get_on_repaint_event_dispatcher();

		/// @brief Returns the event dispatcher for change active data/alarm mask events
		/// @returns The event dispatcher for change active data/alarm mask events
		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::uint16_t, std::uint16_t> &get_on_change_active_mask_event_dispatcher();

		/// @brief Returns the event dispatcher for change active softkey mask events
		/// @returns The event dispatcher for change active softkey mask events
		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::uint16_t, std::uint16_t> &get_on_change_active_softkey_mask_event_dispatcher();

		/// @brief Returns the event dispatcher for when an object is focused
		/// The object ID is NULL_OBJECT_ID when the working set removed the focus.
		/// When the bool is true the working set opened the object for input with the Select Input Object command.
		/// The server has already marked it with set_object_open_for_input(), so open your input editor for it.
		/// If your VT has no data input for the object, for example an Input Boolean (ISO 11783-6:2018 F.6),
		/// clear it with set_object_open_for_input(NULL_OBJECT_ID), and the response reports the object only selected.
		/// Until abort_input() or the operator closes it, the server answers a disable of it with an error.
		/// The server sends the Select Input Object response, so send no VT Select Input Object message for it.
		/// @returns The event dispatcher for when an object is focused
		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::uint16_t, bool> &get_on_focus_object_event_dispatcher();

		/// @brief Returns the event dispatcher for when a working set locks or unlocks its mask, see get_is_mask_locked()
		/// The object ID is the locked Data Mask, the bool is true when the lock starts and false when it ends.
		/// When a working set unlocks its mask with the Unlock command, the server answers it after this event and a repaint event,
		/// as the response tells the working set that its changes are shown (ISO 11783-6:2018 F.46).
		/// @returns The event dispatcher for mask lock events
		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::uint16_t, bool> &get_on_mask_lock_event_dispatcher();

		/// @brief Returns the event dispatcher for the VT On User-Layout Hide/Show responses of the working sets (ISO 11783-6:2018 H.21)
		/// @details It is called once for each object in the response, with the state the working set accepts.
		/// A hidden state for a mask that was reported as shown means the working set does not update it while inactive,
		/// so the VT shall tell the operator that the shown data might be out of date (ISO 11783-6:2018 4.6.8).
		/// @returns The event dispatcher for VT On User-Layout Hide/Show responses
		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::uint16_t, bool> &get_on_user_layout_hide_show_response_event_dispatcher();
		/// @brief Returns the event dispatcher for drawing on the canvas of a Graphics Context object
		/// @details The server parses and answers the Graphics Context command (ISO 11783-6 F.56) and changes the state that lives
		/// in the object: graphics cursor, colours, attribute objects and viewport. It does not keep the canvas pixels, so it calls
		/// this dispatcher for each valid drawing sub-command, also the ones run from a macro, and the application draws on its canvas
		/// or copies it to a Picture Graphic. The server calls the repaint event dispatcher afterwards.
		/// @returns The event dispatcher for Graphics Context drawing operations
		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::shared_ptr<GraphicsContext>, GraphicsContextDrawOperation> &get_on_graphics_context_draw_event_dispatcher();

		//-------------- Auxiliary control (ISO 11783-6 Annex J) -------------------

		/// @brief What happened to the assignment of an Auxiliary Function
		enum class AuxiliaryAssignmentEvent : std::uint8_t
		{
			Assigned, ///< The function's working set accepted the assignment
			Unassigned, ///< The function's working set accepted the removal
			Removed, ///< Removed by a conflict or a lost input, the operator has to assign it again
			Rejected, ///< The function's working set rejected the assignment
			NotAvailable ///< A working set did not answer, or the input unit refused the input
		};

		/// @brief Why an Auxiliary Function cannot be assigned to an Auxiliary Input
		enum class AuxiliaryAssignmentResult : std::uint8_t
		{
			Allowed, ///< The assignment can be made
			NotPrimaryVT, ///< Only the VT with function instance 0 makes assignments
			HandledByApplication, ///< The application makes the assignments itself, see set_auxiliary_assignments_handled_by_application()
			NoPreferredAssignment, ///< The function's working set has not sent a valid Preferred Assignment yet
			InvalidFunction, ///< Not a known Auxiliary Function Type 2
			InvalidInput, ///< Not a known Auxiliary Input Type 2, or its unit is not Ready
			TypeMismatch, ///< The function and the input have different types
			CriticalControl, ///< The function needs a Critical Control input
			AssignmentRestriction, ///< The function may only use its preferred input
			SingleAssignment ///< The input may only drive one function
		};

		/// @brief The assignment of one Auxiliary Function
		struct AuxiliaryAssignment
		{
			std::shared_ptr<VirtualTerminalServerManagedWorkingSet> functionWorkingSet; ///< The working set of the function
			std::shared_ptr<VirtualTerminalServerManagedWorkingSet> inputWorkingSet; ///< The working set of the input, nullptr if unassigned
			std::uint16_t functionObjectID = NULL_OBJECT_ID; ///< The Auxiliary Function object ID
			std::uint16_t inputObjectID = NULL_OBJECT_ID; ///< The Auxiliary Input object ID, NULL_OBJECT_ID if unassigned
			bool isMadeByOperator = false; ///< True if the operator made it
			bool isAcknowledged = false; ///< True once the function's working set accepted it
			bool hasFailed = false; ///< True if it was rejected or not answered
		};

		/// @brief Sets if the application makes the auxiliary assignments itself instead of the server
		/// @details By default the server makes the assignments of ISO 11783-6 J.5 and J.6: it applies each valid
		/// Preferred Assignment and the operator's assignments, and sends the Auxiliary Assignment Type 2 and
		/// Auxiliary Input Status Enable commands. An application that makes the assignments itself sets this to true,
		/// then the server sends none of these commands and check_auxiliary_assignment(), assign_auxiliary_function()
		/// and unassign_auxiliary_function() return HandledByApplication. The server still answers and stores
		/// Preferred Assignment commands. Set it before any working set connects.
		/// @param[in] value True if the application makes the assignments, false (default) if the server does
		void set_auxiliary_assignments_handled_by_application(bool value);

		/// @brief Returns if the application makes the auxiliary assignments itself instead of the server
		/// @returns True if the application makes the assignments, false (default) if the server does
		bool get_auxiliary_assignments_handled_by_application() const;

		/// @brief Checks if the operator can assign an Auxiliary Function to an Auxiliary Input
		/// @param[in] functionWorkingSet The working set of the function
		/// @param[in] functionObjectID The Auxiliary Function object ID
		/// @param[in] inputWorkingSet The working set of the input
		/// @param[in] inputObjectID The Auxiliary Input object ID
		/// @returns Allowed, or why it cannot be assigned
		AuxiliaryAssignmentResult check_auxiliary_assignment(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> functionWorkingSet,
		                                                     std::uint16_t functionObjectID,
		                                                     std::shared_ptr<VirtualTerminalServerManagedWorkingSet> inputWorkingSet,
		                                                     std::uint16_t inputObjectID) const;

		/// @brief Assigns an Auxiliary Function to an Auxiliary Input for the operator
		/// @details update() sends it, and the event dispatcher reports the outcome.
		/// @param[in] functionWorkingSet The working set of the function
		/// @param[in] functionObjectID The Auxiliary Function object ID
		/// @param[in] inputWorkingSet The working set of the input
		/// @param[in] inputObjectID The Auxiliary Input object ID
		/// @returns Allowed, or why it cannot be assigned
		AuxiliaryAssignmentResult assign_auxiliary_function(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> functionWorkingSet,
		                                                    std::uint16_t functionObjectID,
		                                                    std::shared_ptr<VirtualTerminalServerManagedWorkingSet> inputWorkingSet,
		                                                    std::uint16_t inputObjectID);

		/// @brief Removes the assignment of an Auxiliary Function for the operator
		/// @param[in] functionWorkingSet The working set of the function
		/// @param[in] functionObjectID The Auxiliary Function object ID
		/// @returns Allowed, or why it cannot be removed
		AuxiliaryAssignmentResult unassign_auxiliary_function(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> functionWorkingSet, std::uint16_t functionObjectID);

		/// @brief Returns the assignment of each known Auxiliary Function
		/// @returns The assignments, including unassigned functions
		std::vector<AuxiliaryAssignment> get_auxiliary_assignments() const;

		/// @brief Returns the event dispatcher for auxiliary assignment events, called from update()
		/// @returns The event dispatcher for auxiliary assignment events
		EventDispatcher<AuxiliaryAssignment, AuxiliaryAssignmentEvent> &get_on_auxiliary_assignment_event_dispatcher();

		/// @brief The status of an Auxiliary Input, as sent to the VT in learn mode
		struct AuxiliaryInputStatus
		{
			std::shared_ptr<VirtualTerminalServerManagedWorkingSet> inputWorkingSet; ///< The working set of the input
			std::uint16_t inputObjectID = NULL_OBJECT_ID; ///< The Auxiliary Input object ID
			std::uint16_t value1 = 0; ///< Value 1, its meaning depends on the function type
			std::uint16_t value2 = 0; ///< Value 2, its meaning depends on the function type
			bool isActivated = false; ///< True if the operator activated the input
			bool isLocked = false; ///< True if the input is locked (VT 6+)
			bool isInteractionDetectedWhileLocked = false; ///< True if operated while locked (VT 6+)
		};

		/// @brief Turns the auxiliary controls learn mode on or off
		/// @details Only turn it on while the assignment screen is shown. It can be called from any thread,
		/// update() then sends the VT Status message.
		/// @param[in] active True to turn learn mode on, false to turn it off
		void set_auxiliary_learn_mode(bool active);

		/// @brief Returns if the auxiliary controls learn mode is on
		/// @returns True if learn mode is on
		bool get_auxiliary_learn_mode() const;

		/// @brief Returns the event dispatcher for learn mode input statuses, called from update()
		/// @returns The event dispatcher for auxiliary input status events
		EventDispatcher<AuxiliaryInputStatus> &get_on_auxiliary_input_status_event_dispatcher();

		//----------------- Other Server Settings -----------------------------

		/// @brief Returns the language command interface for the server, which
		/// can be used to inform clients of the current unit systems, language, and country code
		/// @note Language commands from other control functions are ignored, because the operator selects these settings on the VT
		/// @returns The language command interface for the server
		LanguageCommandInterface &get_language_command_interface();

	protected:
		/// @brief Enumerates the bit indices of the error fields that can be set in a Control Audio Signal response (ISO 11783-6 F.11)
		enum class ControlAudioSignalErrorBit : std::uint8_t
		{
			AudioDeviceIsBusy = 0,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change active mask response
		enum class ChangeActiveMaskErrorBit : std::uint8_t
		{
			InvalidWorkingSetObjectID = 0,
			InvalidMaskObjectID = 1,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change background colour response
		enum class ChangeBackgroundColourErrorBit : std::uint8_t
		{
			InvalidObjectID = 0,
			InvalidColourCode = 1,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change child location/position value response
		enum class ChangeChildLocationorPositionErrorBit : std::uint8_t
		{
			ParentObjectDoesntExistOrIsNotAParentOfSpecifiedObject = 0,
			TargetObjectDoesNotExistOrIsNotApplicable = 1,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change end point response
		enum class ChangeEndPointErrorBit : std::uint8_t
		{
			InvalidObjectID = 0,
			InvalidLineDirection = 1,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change fill attributes response
		enum class ChangeFillAttributesErrorBit : std::uint8_t
		{
			InvalidObjectID = 0,
			InvalidType = 1,
			InvalidColour = 2,
			InvalidPatternObjectID = 3,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change font attributes response
		enum class ChangeFontAttributesErrorBit : std::uint8_t
		{
			InvalidObjectID = 0,
			InvalidColour = 1,
			InvalidSize = 2,
			InvalidType = 3,
			InvalidStyle = 4,
			AnyOtherError = 5
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change list item response
		enum class ChangeListItemErrorBit : std::uint8_t
		{
			InvalidObjectID = 0,
			InvalidListIndex = 1,
			InvalidNewListItemObjectID = 2,
			ValueInUse = 3, ///< Open for input in VT version 4 and 5, reserved from version 6 (F.43 note c). Not reported, as a version 6 VT accepts the change (4.6.10.2)
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change numeric value response
		enum class ChangeNumericValueErrorBit : std::uint8_t
		{
			InvalidObjectID = 0,
			InvalidValue = 1,
			ValueInUse = 2, // such as: open for input
			Undefined = 3,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change object label response
		enum class ChangeObjectLabelErrorBit : std::uint8_t
		{
			InvalidObjectID = 0, ///< The object is not listed in the Object Label Reference List object
			InvalidStringVariableObjectID = 1,
			InvalidFontType = 2,
			NoObjectLabelReferenceList = 3, ///< The object pool has no Object Label Reference List object
			InvalidDesignator = 4, ///< The designator references invalid objects
			AnyOtherError = 5
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change priority response
		enum class ChangePriorityErrorBit : std::uint8_t
		{
			InvalidObjectID = 0,
			InvalidPriority = 1,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change size response
		enum class ChangeSizeErrorBit : std::uint8_t
		{
			InvalidObjectID = 0,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change soft key mask response
		enum class ChangeSoftKeyMaskErrorBit : std::uint8_t
		{
			InvalidDataOrAlarmMaskObjectID = 0,
			InvalidSoftKeyMaskObjectID = 1,
			MissingObjects = 2,
			MaskOrChildObjectHasErrors = 3,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change string value response
		enum class ChangeStringValueErrorBit : std::uint8_t
		{
			Undefined = 0, ///< This bit should always be set to zero
			InvalidObjectID = 1,
			StringTooLong = 2,
			AnyOtherError = 3,
			ValueInUse = 4 ///< Value in use (VT version 4 and 5 only), deprecated from VT version 6 on
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a enable/disable object response
		enum class EnableDisableObjectErrorBit : std::uint8_t
		{
			Undefined = 0,
			InvalidObjectID = 1,
			InvalidEnableDisableCommandValue = 2,
			CouldNotCompleteTheInputObjectIsCurrentlyBeingModified = 3,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in an ESC response
		enum class ESCErrorBit : std::uint8_t
		{
			NoInputFieldOpen = 0,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a get attribute value response
		enum class GetAttributeValueErrorBit : std::uint8_t
		{
			InvalidObjectID = 0,
			InvalidAttributeID = 1,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in an execute macro response
		enum class ExecuteMacroResponseErrorBit : std::uint8_t
		{
			ObjectDoesntExist = 0,
			ObjectIsNotAMacro = 1,
			AnyOtherError = 2
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a hide/show object response
		enum class HideShowObjectErrorBit : std::uint8_t
		{
			ReferencesToMissingChildObjects = 0,
			InvalidObjectID = 1,
			CommandError = 2,
			Undefined = 3,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a lock/unlock mask response (ISO 11783-6:2018 F.47)
		enum class LockUnlockMaskErrorBit : std::uint8_t
		{
			NoMaskVisibleOrNotTheVisibleMask = 0,
			LockIgnoredAlreadyLocked = 1,
			UnlockIgnoredNotLocked = 2,
			LockIgnoredAlarmMaskActive = 3,
			UnsolicitedUnlockTimeout = 4,
			UnsolicitedUnlockMaskHidden = 5,
			UnsolicitedUnlockOperatorInduced = 6,
			AnyOtherError = 7
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a select active working set response (ISO 11783-6:2018 F.65)
		enum class SelectActiveWorkingSetErrorBit : std::uint8_t
		{
			NotSentByTheActiveWorkingSet = 0,
			ActiveMaskIsAnAlarmMask = 1,
			NAMEIsNoWorkingSetMaster = 2,
			WorkingSetHasNoObjectPool = 3,
			WorkingSetHasNoActiveDataMask = 4,
			AnyOtherError = 7
		};

		/// @brief Enumerates the values of the command byte of the Lock/Unlock Mask command and response (ISO 11783-6:2018 F.46)
		enum class LockUnlockMaskCommand : std::uint8_t
		{
			Unlock = 0,
			Lock = 1
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a select input object response
		enum class SelectInputObjectErrorBit : std::uint8_t
		{
			ObjectIsDisabled = 0,
			InvalidObjectID = 1,
			ObjectIsNotOnTheActiveMaskOrIsInAHiddenContainer = 2,
			CouldNotCompleteAnotherFieldIsBeingModified = 3,
			AnyOtherError = 4,
			InvalidOptionValue = 5
		};

		/// @brief Enumerates the different responses to a select input object message
		enum class SelectInputObjectResponse : std::uint8_t
		{
			ObjectIsNotSelectedOrIsNullOrError = 0,
			ObjectIsSelected = 1,
			ObjectIsOpenedForEdit = 2 // VT version 4 and later
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a select colour map response (ISO 11783-6:2018 F.61)
		enum class SelectColourMapErrorBit : std::uint8_t
		{
			InvalidObjectID = 0,
			InvalidColourMapOrPalette = 1,
			AnyOtherError = 2
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change polygon point response
		enum class ChangePolygonPointErrorBit : std::uint8_t
		{
			InvalidObjectID = 0,
			InvalidPointIndex = 1,
			AnyOtherError = 2
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a change polygon scale response
		enum class ChangePolygonScaleErrorBit : std::uint8_t
		{
			InvalidObjectID = 0,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a graphics context response (ISO 11783-6 F.57)
		enum class GraphicsContextErrorBit : std::uint8_t
		{
			InvalidObjectID = 0, ///< The object ID is not a Graphics Context object
			InvalidSubCommandID = 1,
			InvalidParameter = 2,
			SubCommandWillProduceInvalidResults = 3,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a delete object pool response
		enum class DeleteObjectPoolErrorBit : std::uint8_t
		{
			DeletionError = 0,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the Object Pool Error Codes field in an end of object pool response
		enum class ObjectPoolErrorBit : std::uint8_t
		{
			MethodOrAttributeNotSupported = 0,
			UnknownObjectReference = 1,
			AnyOtherError = 2,
			ObjectPoolWasDeletedFromVolatileMemory = 3
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a preferred assignment response
		enum class PreferredAssignmentErrorBit : std::uint8_t
		{
			AuxiliaryInputUnitNotValid = 0, ///< Unknown input unit NAME or Model Identification Code
			FunctionObjectIDNotValid = 1,
			InputObjectIDNotValid = 2,
			DuplicateFunctionObjectID = 3,
			AnyOtherError = 4
		};

		/// @brief Enumerates the bit indices of the error codes in the VT Change Active Mask and VT Change Soft Key Mask messages
		/// (ISO 11783-6:2018, H.14 and H.16)
		enum class ShownMaskErrorBit : std::uint8_t
		{
			MissingObjects = 2,
			MaskOrChildObjectHasErrors = 3,
			AnyOtherError = 4,
			PoolBeingDeleted = 5
		};

		/// @brief Enumerates the possible values of the Screen Capture command Item Requested field
		enum class ScreenCaptureItem
		{
			ScreenImage = 0,
			ManufacturerProprietary_240 = 240,
			ManufacturerProprietary_241,
			ManufacturerProprietary_242,
			ManufacturerProprietary_243,
			ManufacturerProprietary_244,
			ManufacturerProprietary_245,
			ManufacturerProprietary_246,
			ManufacturerProprietary_247,
			ManufacturerProprietary_248,
			ManufacturerProprietary_249,
			ManufacturerProprietary_250,
			ManufacturerProprietary_251,
			ManufacturerProprietary_252,
			ManufacturerProprietary_253,
			ManufacturerProprietary_254,
			ManufacturerProprietary_255,
		};

		/// @brief Enumerates the possible values of the Screen Capture command Path field
		enum class ScreenCapturePath
		{
			VT_StorageOrRemovableMedia = 1,
			ManufacturerProprietary_240 = 240,
			ManufacturerProprietary_241,
			ManufacturerProprietary_242,
			ManufacturerProprietary_243,
			ManufacturerProprietary_244,
			ManufacturerProprietary_245,
			ManufacturerProprietary_246,
			ManufacturerProprietary_247,
			ManufacturerProprietary_248,
			ManufacturerProprietary_249,
			ManufacturerProprietary_250,
			ManufacturerProprietary_251,
			ManufacturerProprietary_252,
			ManufacturerProprietary_253,
			ManufacturerProprietary_254,
			ManufacturerProprietary_255,
		};

		/// @brief Enumerates the bit indices of the error fields that can be set in a screen capture response
		enum class ScreenCaptureResponseErrorBit : std::uint8_t
		{
			NoError = 0,
			ScreenCaptureNotEnabled = 1,
			TransferBufferBusy = 2,
			UnsupportedItemRequest = 4,
			UnsupportedPathRequest = 8,
			RemovableMediaUnavailable = 16,
			AnyOtherError = 32
		};

		/// @brief Checks to see if the source of a message is a working set that this server manages
		/// @param[in] message The CAN message to check
		/// @returns true if the source of the message is in a valid, managed state by our server, otherwise false
		bool check_if_source_is_managed(const CANMessage &message) const;

		/// @brief Processes a macro's execution synchronously as if it were a CAN message.
		/// Basically, if you want the server to execute a macro as if it were a CAN message, you can call this function
		/// though it will require you to create a CAN message to pass in. If you don't want to use this and
		/// instead want to manually affect the required changes in the object pool, that's fine too.
		/// @param[in] message The macro to execute
		void execute_macro_as_rx_message(const CANMessage &message);

		/// @brief Executes a macro synchronously by object ID.
		/// @param[in] objectIDOfMacro The object ID of the macro to execute
		/// @param[in] workingSet The working set to execute the macro on
		/// @returns true if the macro was executed, otherwise false
		bool execute_macro(std::uint16_t objectIDOfMacro, std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief Returns the Soft Key Mask of a Data or Alarm Mask
		/// @details A Soft Key Mask is shown and hidden together with the mask it belongs to (ISO 11783-6:2018, 4.6.18).
		/// @param[in] mask The Data or Alarm Mask
		/// @param[in] workingSet The working set that owns the mask
		/// @returns The Soft Key Mask, or nullptr if the object is no Data or Alarm Mask or has no Soft Key Mask
		static std::shared_ptr<VTObject> get_soft_key_mask_of(const std::shared_ptr<VTObject> &mask, const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet);

		/// @brief Checks the objects that the active Data or Alarm Mask of a working set and its Soft Key Mask show,
		/// before they are drawn (ISO 11783-6:2018, 4.6.11.5, H.14 and H.16)
		/// @details The server calls this for the active working set after a command changed what its masks show:
		/// Change Active Mask, Change Soft Key Mask, Change Numeric Value of an Object Pointer, Change Attribute and Hide/Show Object,
		/// also when a macro runs them. Call it yourself when you show a working set whose masks the server has not checked yet.
		/// Each object the masks show, through children, Object Pointers and chains of them, has to exist. So have the objects they reference by
		/// attributes and macros: variables, Font, Line, Fill and Input Attributes, the fill pattern of a Fill Attributes object, the graphic of a
		/// Scaled Graphic and the macros. A NULL reference is not checked. Hidden Containers are skipped,
		/// and an Object Pointer to the NULL object ID shows nothing. A missing object is reported with the VT Change Active Mask message
		/// or, for the Soft Key Mask, the VT Change Soft Key Mask message, with "missing objects" and "pool being deleted".
		/// The object pool is then deleted from volatile memory, and update() calls object_pool_deleted() and suspend_working_set().
		/// An object of a type its parent can't show, a reference to an object of the wrong type and an object that is not valid otherwise
		/// only set "mask or child object has errors", and the pool is kept.
		/// @param[in] workingSet The working set whose active mask is checked
		/// @returns false if a missing object was found and the object pool was deleted, otherwise true
		bool validate_shown_masks(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief Returns the priority to use, depending on the VT version
		/// @returns The priority to use, depending on the VT version
		CANIdentifier::CANPriority get_priority() const;

		/// @brief Maps a VTVersion to its corresponding byte representation
		/// @param[in] version The version to get the corresponding byte for
		/// @returns The VT version byte associated to the specified version
		static std::uint8_t get_vt_version_byte(VTVersion version);

		/// @brief Processes a stateless CAN message from any VT client
		/// @param[in] message The CAN message being received
		/// @returns True if answer is being sent to the client, false if the message have not been processed/answered
		bool process_stateless_messages(const CANMessage &message);

		/// @brief Processes a connection-dependent CAN message from only VT clients
		/// with whom we've established a working set master relationship
		/// @param[in] message The CAN message being received
		/// @param[in] managedWorkingSet The working set that is associated to the client sending the message
		void process_connection_dependent_messages(const CANMessage &message, std::shared_ptr<VirtualTerminalServerManagedWorkingSet> managedWorkingSet);

		/// @brief Processes a Graphics Context command (ISO 11783-6 F.56) and answers it
		/// @param[in] message The command
		/// @param[in] managedWorkingSet The working set that sent it
		void process_graphics_context_command(const CANMessage &message, std::shared_ptr<VirtualTerminalServerManagedWorkingSet> managedWorkingSet);

		/// @brief Processes a CAN message from any VT client
		/// @param[in] message The CAN message being received
		/// @param[in] parent A context variable to find the relevant VT server class
		static void process_rx_message(const CANMessage &message, void *parent);

		/// @brief Copies a received message into the queue that update() processes
		/// @param[in] message The CAN message being received
		/// @param[in] parent A context variable to find the relevant VT server class
		static void store_rx_message(const CANMessage &message, void *parent);

		/// @brief Processes the queued messages in arrival order
		void process_rx_messages();

		/// @brief Deletes a working set's object pool from volatile memory. update() then reports it with object_pool_deleted().
		/// @param[in] workingSet The working set whose object pool is deleted
		void remove_object_pool(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief Deactivates a working set and deletes its object pool from volatile memory, without reporting it to the application
		/// @param[in] workingSet The working set whose object pool is deleted
		void clear_object_pool(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet);

		/// @brief Sends a message using the acknowledgement PGN
		/// @param[in] type The type of acknowledgement to send (Ack, vs Nack, etc)
		/// @param[in] parameterGroupNumber The PGN to acknowledge
		/// @param[in] source The source control function to send from
		/// @param[in] destination The destination control function to send the acknowledgement to
		/// @param[in] groupFunctionValue The function code of the acknowledged message, 0xFF if not applicable
		/// @returns true if the message was sent, false otherwise
		bool send_acknowledgement(AcknowledgementType type, std::uint32_t parameterGroupNumber, std::shared_ptr<InternalControlFunction> source, std::shared_ptr<ControlFunction> destination, std::uint8_t groupFunctionValue = 0xFF) const;

		/// @brief Sends a response to a change active mask command
		/// @param[in] newMaskObjectID The object ID for the new active mask
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_active_mask_response(std::uint16_t newMaskObjectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change attribute command
		/// @param[in] objectID The object ID for the target object
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] attributeID The attribute ID that was changed
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_attribute_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::uint8_t attributeID, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change background colour command
		/// @param[in] objectID The object ID for the object to change
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] colour The colour the background was set to
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_background_colour_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::uint8_t colour, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change child location command
		/// @param[in] parentObjectID The object ID for the parent of the object to move
		/// @param[in] objectID The object ID for the object to move
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_child_location_response(std::uint16_t parentObjectID, std::uint16_t objectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change end point command
		/// @param[in] objectID The object ID of the output line
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_end_point_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change child position command
		/// @param[in] parentObjectID The object ID for the parent of the object to move
		/// @param[in] objectID The object ID for the object to move
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_child_position_response(std::uint16_t parentObjectID, std::uint16_t objectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change fill attributes command
		/// @param[in] objectID The object ID for the object to change
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_fill_attributes_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change font attributes command
		/// @param[in] objectID The object ID for the object to change
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_font_attributes_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change line attributes command
		/// @param[in] objectID The object ID for the object to change
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_line_attributes_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change object label command
		/// @param[in] errorBitfield An error bitfield of ChangeObjectLabelErrorBit
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_object_label_response(std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change list item command
		/// @param[in] objectID The object ID for the object to change
		/// @param[in] newObjectID The object ID for the object to place at the specified list index, or NULL_OBJECT_ID (0xFFFF)
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] listIndex The list index to change, numbered 0 to n
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_list_item_response(std::uint16_t objectID, std::uint16_t newObjectID, std::uint8_t errorBitfield, std::uint8_t listIndex, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change numeric value command
		/// @param[in] objectID The object ID for the object whose numeric value was meant to be changed
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] value The value that was set by the client
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_numeric_value_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::uint32_t value, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change polygon point command
		/// @param[in] objectID The object ID of the modified polygon
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_polygon_point_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change polygon scale command
		/// @param[in] objectID The object ID of the output polygon
		/// @param[in] width The new width attribute from the command
		/// @param[in] height The new height attribute from the command
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_polygon_scale_response(std::uint16_t objectID, std::uint16_t width, std::uint16_t height, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a graphics context command
		/// @param[in] objectID The object ID from the command
		/// @param[in] subCommandID The sub-command ID from the command
		/// @param[in] errorBitfield A bitfield of GraphicsContextErrorBit
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_graphics_context_response(std::uint16_t objectID, std::uint8_t subCommandID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change size command
		/// @param[in] objectID The object ID for the object whose size was meant to be changed
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_size_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change soft key mask command
		/// @param[in] objectID The object ID of a data mask or alarm mask
		/// @param[in] newObjectID The object ID of the soft key mask to apply to the mask indicated by objectID
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_soft_key_mask_response(std::uint16_t objectID, std::uint16_t newObjectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a change string value command
		/// @param[in] objectID The object ID for the object whose value was meant to be changed
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_change_string_value_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a delete version or extended delete version command
		/// @param[in] function The command being answered, DeleteVersionCommand or ExtendedDeleteVersionCommand
		/// @param[in] errorBitfield An error bitfield to report back to the client
		/// @param[in] destination The control function to send the message to
		/// @returns True if the message was sent, otherwise false
		bool send_delete_version_response(Function function, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to a delete object pool command
		/// @param[in] errorBitfield An error bitfield to report back to the client
		/// @param[in] destination The control function to send the message to
		/// @returns True if the message was sent, otherwise false
		bool send_delete_object_pool_response(std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to the enable/disable object command
		/// @param[in] objectID The object ID for the object
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] value The enable/disable state that was set by the client
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_enable_disable_object_response(std::uint16_t objectID, std::uint8_t errorBitfield, bool value, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Stores the transfers of a working set's object pool as a version, for Store Version and Extended Store Version
		/// @param[in] workingSet The working set whose object pool is stored
		/// @param[in] versionLabel The version label to store the object pool under
		/// @param[in] clientNAME The NAME of the working set master
		/// @returns true if all transfers of the pool in use were stored, false if there is no pool in use or a transfer could not be stored
		bool store_object_pool(VirtualTerminalServerManagedWorkingSet &workingSet, const std::vector<std::uint8_t> &versionLabel, NAME clientNAME);

		/// @brief The error response to an End of Object Pool command, which is passed to suspend_working_set() when errorCodes is not 0
		struct EndOfObjectPoolFailure
		{
			std::uint8_t errorCodes; ///< Byte 2 of the response
			std::uint16_t parentIDOfFaultingObject; ///< Bytes 3 and 4 of the response
			std::uint16_t faultingObjectID; ///< Bytes 5 and 6 of the response
			std::uint8_t objectPoolErrorCodes; ///< Byte 7 of the response
		};

		/// @brief A working set whose object pool was deleted, which update() passes to object_pool_deleted()
		struct PendingObjectPoolDeletion
		{
			std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet; ///< The working set whose pool was deleted
			EndOfObjectPoolFailure failure; ///< The error response sent because of this deletion, if any
		};

		/// @brief This message is sent by the VT to a Working Set Master to acknowledge the End of Object Pool message.
		/// @details When the VT replies with an error of any type
		/// the VT should delete the object pool from volatile memory storage and inform the operator
		/// by an alarm type method of the suspension of the Working Set and indicate the reason for
		/// the deletion. On reception of this message, the responsible ECU(s) should enter a failsafe
		/// operation mode providing a safe shutdown procedure of the whole device.
		/// @param[in] success Indicates if the pool was error free
		/// @param[in] parentIDOfFaultingObject The parent object ID for the faulty object, or NULL_OBJECT_ID
		/// @param[in] faultingObjectID The faulty object's ID or the NULL_OBJECT_ID
		/// @param[in] objectPoolErrorCodes A bitfield of ObjectPoolErrorBit describing the issues with the pool
		/// @param[in] destination The control function to send the message to
		/// @param[in] ranOutOfMemory When true, only "VT ran out of memory during transfer" is reported, instead of errors in the object pool
		/// @param[out] failure When not nullptr, receives the response, so that it can be reported once the application has been told about the pool
		/// @returns true if the message was sent, otherwise false
		bool send_end_of_object_pool_response(bool success,
		                                      std::uint16_t parentIDOfFaultingObject,
		                                      std::uint16_t faultingObjectID,
		                                      std::uint8_t objectPoolErrorCodes,
		                                      std::shared_ptr<ControlFunction> destination,
		                                      bool ranOutOfMemory = false,
		                                      EndOfObjectPoolFailure *failure = nullptr) const;

		/// @brief Sends a response to the execute macro or extended macro command
		/// @param[in] objectID The object ID for the macro
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @param[in] extendedMacro True if the macro is an extended macro, otherwise false
		/// @returns true if the message was sent, otherwise false
		bool send_execute_macro_or_extended_macro_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination, bool extendedMacro) const;

		/// @brief Sends a response to the hide/show object command
		/// @param[in] objectID The object ID for the object
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] value The hide/show state that was set by the client
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_hide_show_object_response(std::uint16_t objectID, std::uint8_t errorBitfield, bool value, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a lock/unlock mask response, as the answer to a command or unsolicited when a lock ends (ISO 11783-6:2018 F.47)
		/// @param[in] command The command byte, 0 for unlock or 1 for lock
		/// @param[in] errorBitfield An error bitfield of LockUnlockMaskErrorBit
		/// @param[in] destination The control function to send the message to
		/// @param[in] unsolicited True if the response is sent because a lock ended, which is sent even while a macro runs
		/// @returns true if the message was sent, otherwise false
		bool send_lock_unlock_mask_response(std::uint8_t command, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination, bool unsolicited = false) const;

		/// @brief Sends a response to the change priority command
		/// @param[in] objectID The object ID for the object
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] priority The priority that was set by the client
		/// @param[in] destination The control function to send the message to
		/// @returns True if the message was sent, otherwise false
		bool send_change_priority_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::uint8_t priority, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to the preferred assignment command
		/// @param[in] errorBitfield The PreferredAssignmentErrorBit flags, 0 if accepted
		/// @param[in] faultyFunctionObjectID The first faulty function, or NULL_OBJECT_ID
		/// @param[in] destination The control function to send the message to
		/// @returns True if the message was sent, otherwise false
		bool send_preferred_assignment_response(std::uint8_t errorBitfield, std::uint16_t faultyFunctionObjectID, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends an Auxiliary Assignment Type 2 command
		/// @param[in] inputUnitName The NAME of the input unit, all 0xFF to remove
		/// @param[in] storeAsPreferredAssignment True to store it as the preferred assignment
		/// @param[in] functionType The Auxiliary Function type, 0x1F to remove
		/// @param[in] inputObjectID The Auxiliary Input object ID, NULL_OBJECT_ID to remove
		/// @param[in] functionObjectID The Auxiliary Function object ID, NULL_OBJECT_ID for all functions
		/// @param[in] destination The working set of the function
		/// @returns True if the message was sent, otherwise false
		bool send_auxiliary_assignment_command(std::uint64_t inputUnitName,
		                                       bool storeAsPreferredAssignment,
		                                       std::uint8_t functionType,
		                                       std::uint16_t inputObjectID,
		                                       std::uint16_t functionObjectID,
		                                       std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends an Auxiliary Input Status Type 2 Enable command
		/// @param[in] inputObjectID The Auxiliary Input object ID, NULL_OBJECT_ID for all (disable only)
		/// @param[in] enable True to enable the input's status message, false to disable it
		/// @param[in] destination The working set of the input
		/// @returns True if the message was sent, otherwise false
		bool send_auxiliary_input_status_enable_command(std::uint16_t inputObjectID, bool enable, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends an Auxiliary Capabilities response
		/// @param[in] requestType 0 for input units, 1 for function units, others list none
		/// @param[in] destination The control function that sent the request
		/// @returns True if the message was sent, otherwise false
		bool send_auxiliary_capabilities_response(std::uint8_t requestType, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to the select input object command
		/// @param[in] objectID The object ID for the object
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] response The response to the select input object command
		/// @param[in] destination The control function to send the message to
		/// @returns True if the message was sent, otherwise false
		bool send_select_input_object_response(std::uint16_t objectID, std::uint8_t errorBitfield, SelectInputObjectResponse response, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to the select colour map command (ISO 11783-6:2018 F.61)
		/// @param[in] objectID The object ID from the command
		/// @param[in] errorBitfield An error bitfield of SelectColourMapErrorBit
		/// @param[in] destination The control function to send the message to
		/// @returns True if the message was sent, otherwise false
		bool send_select_colour_map_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;
		/// @brief Sends a response to a get attribute value message
		/// @details On an error the object ID field is 0xFFFF and the requested object ID follows the attribute ID (ISO 11783-6 F.59)
		/// @param[in] objectID The object ID from the request
		/// @param[in] attributeID The attribute ID from the request
		/// @param[in] value The current value of the attribute, ignored if an error bit is set
		/// @param[in] errorBitfield An error bitfield, 0 if the value was read
		/// @param[in] destination The control function to send the message to
		/// @returns True if the message was sent, otherwise false
		bool send_get_attribute_value_response(std::uint16_t objectID, std::uint8_t attributeID, std::uint32_t value, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response to the ESC command
		/// @param[in] objectID The object ID where input was aborted, or NULL_OBJECT_ID if an error bit is set
		/// @param[in] errorBitfield An error bitfield
		/// @param[in] destination The control function to send the message to
		/// @returns True if the message was sent, otherwise false
		bool send_esc_response(std::uint16_t objectID, std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends the VT status message broadcast. The status message
		/// contains information such as which working set is the active one, and information about
		/// what the VT server is doing, such as busy flags. update() sends it at 1 Hz,
		/// and also when the active working set, a visible mask or the learn mode changes.
		/// The busy codes are busyCodesBitfield, plus the "busy parsing an object pool" bit on VT version 3 and later
		/// while any working set's object pool is being parsed and its response has not been sent yet.
		/// @returns true if the message was sent, otherwise false
		bool send_status_message() const;

		/// @brief Sends the list of objects that the server supports to a client, usually in
		/// response to a "get supported objects" message, which is used by a client.
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false.
		bool send_supported_objects(std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends the Control Audio Signal response to the client with "No errors" error code
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false.
		bool send_audio_signal_successful(std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends the Control Audio Signal response to the client
		/// @param[in] errorBitfield The error bits of the response, 0 for no errors
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false.
		bool send_audio_signal_response(std::uint8_t errorBitfield, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends the VT Control Audio Signal Termination message to a client
		/// @details A version 4 and later VT sends it when it ends a Control Audio Signal before completion,
		/// for example to play the acoustic signal of an Alarm Mask (ISO 11783-6 4.6.14, H.22).
		/// It is not sent when only the signal of a lower priority Alarm Mask ends.
		/// The message is defined from VT version 4 on; an older VT doesn't send it.
		/// @param[in] destination The control function whose audio signal was terminated
		/// @returns true if the message was sent, otherwise false (also on a VT older than version 4).
		bool send_control_audio_signal_termination(std::shared_ptr<ControlFunction> destination) const;

		/// @brief Finds the master of the working set that announced a control function as its member
		/// @param[in] member The control function to look for
		/// @returns The working set master, or nullptr if no master with a valid address announced it
		std::shared_ptr<ControlFunction> get_working_set_master_of_member(const std::shared_ptr<ControlFunction> &member) const;

		/// @brief Sends the Set Audio Volume response to the client with "No error" error code
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent, otherwise false.
		bool send_audio_volume_response(std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends a response message to the Screen capture command
		/// @param[in] item Item requested from the Screen Capture command
		/// @param[in] path Path requested from the Screen Capture command
		/// @param[in] errorCode Error codes
		/// @param[in] imageId Image identification number, sent as FFFF on error unless the item or path is proprietary
		/// @param[in] requestor The control function which requested the screen capture
		/// @returns true if the message was sent, otherwise false
		bool send_capture_screen_response(std::uint8_t item, std::uint8_t path, std::uint8_t errorCode, std::uint16_t imageId, std::shared_ptr<ControlFunction> requestor) const;

		/// @brief Sends the Identify VT response (ISO 11783-6:2018 D.19)
		/// @param[in] destination The control function that sent the Identify VT message destination-specific
		/// @returns true if the message was sent
		bool send_identify_vt_response(std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends the response to the get window mask data message
		/// @param[in] destination The control function to send the message to
		/// @returns true if the message was sent
		bool send_get_window_mask_data_response(std::shared_ptr<ControlFunction> destination) const;

		/// @brief Cyclic update function
		void update();

		static constexpr std::uint8_t VERSION_LABEL_LENGTH = 7; ///< The length of a standard object pool version label
		static constexpr std::size_t MAX_WORKING_SET_MEMBERS = 255; ///< The most members a working set master can announce, its Working Set Master message counts them in one byte
		static constexpr std::uint32_t WORKING_SET_MAINTENANCE_TIMEOUT_MS = 3000; ///< A working set master has shut down if it sends no Working Set Maintenance message for this long (ISO 11783-6 4.6.9)
		static constexpr std::uint32_t STATUS_MESSAGE_INTERVAL_MS = 1000; ///< The VT Status message is sent once per this period (ISO 11783-6 Annex G.2)
		static constexpr std::uint32_t MIN_STATUS_MESSAGE_SPACING_MS = 200; ///< A changed VT Status message is sent at most 5 times per second (ISO 11783-6 Annex G.2)
		static constexpr std::uint32_t DEFAULT_MAX_RX_QUEUE_SIZE_BYTES = 524288; ///< The default limit on the bytes of received messages waiting for update(), see set_max_rx_queue_size()

		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> onRepaintEventDispatcher; ///< Event dispatcher for repaint events
		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::uint16_t, std::uint16_t> onChangeActiveMaskEventDispatcher; ///< Event dispatcher for active data/alarm mask change events
		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::uint16_t, std::uint16_t> onChangeActiveSoftKeyMaskEventDispatcher; ///< Event dispatcher for active softkey mask change events
		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::uint16_t, bool> onFocusObjectEventDispatcher; ///< Event dispatcher for focus object events
		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::uint16_t, bool> onMaskLockEventDispatcher; ///< Event dispatcher for mask lock events
		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::uint16_t, bool> onUserLayoutHideShowResponseEventDispatcher; ///< Event dispatcher for VT On User-Layout Hide/Show responses
		EventDispatcher<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::shared_ptr<GraphicsContext>, GraphicsContextDrawOperation> onGraphicsContextDrawEventDispatcher; ///< Event dispatcher for Graphics Context drawing operations
		LanguageCommandInterface languageCommandInterface; ///< The language command interface for the server
		std::shared_ptr<InternalControlFunction> serverInternalControlFunction; ///< The internal control function for the server
		std::vector<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> managedWorkingSetList; ///< The list of managed working sets
		std::map<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, bool> managedWorkingSetIopLoadStateMap; ///< A map to hold the IOP load state per session
		std::shared_ptr<VirtualTerminalServerManagedWorkingSet> activeWorkingSet; ///< The active working set
		std::uint32_t statusMessageTimestamp_ms = 0; ///< The timestamp of the last status message sent
		std::uint16_t activeWorkingSetDataMaskObjectID = NULL_OBJECT_ID; ///< The object ID of the active working set's data mask
		std::uint16_t activeWorkingSetSoftkeyMaskObjectID = NULL_OBJECT_ID; ///< The object ID of the active working set's soft key mask
		std::uint8_t activeWorkingSetMasterAddress = NULL_CAN_ADDRESS; ///< The address of the active working set's master
		std::uint8_t busyCodesBitfield = 0; ///< The busy codes bitfield
		std::uint8_t currentCommandFunctionCode = 0xFF; ///< The function code of the command being executed, 0xFF if none
		bool initialized = false; ///< True if the server has been initialized, otherwise false

	private:
		/// @brief The parts of the VT Status message whose change is sent right away (ISO 11783-6:2018 G.2: bytes 2 to 6 and bit 6 of byte 7)
		struct StatusContent
		{
			std::uint8_t masterAddress; ///< The address of the active working set's master
			std::uint16_t dataMaskObjectID; ///< The visible Data or Alarm Mask
			std::uint16_t softKeyMaskObjectID; ///< The visible Soft Key Mask
			bool isLearnModeActive; ///< True while the auxiliary controls learn mode is active
		};

		/// @brief Returns the parts of the VT Status message whose change is sent right away, as they are now
		/// @returns The current content
		StatusContent get_status_content() const;

		/// @brief Reads the masks and the learn mode that the next VT Status message reports
		void update_reported_status();

		/// @brief Stores the content and the time of the VT Status message that was just sent
		void remember_sent_status();

		/// @brief Sends the VT Status message if its content changed since the last one, but not more than 5 times per second
		void send_status_message_if_changed();

		/// @brief Reads the Data or Alarm Mask and the Soft Key Mask that the VT Status message reports from the active working set
		void update_active_working_set_masks();

		/// @brief An activation message (ISO 11783-6 Annex H) that a version 6 or later working set still has to answer
		struct PendingActivationMessage
		{
			std::uint32_t identifier = 0; ///< Tells the messages of one working set apart
			std::vector<std::uint8_t> data; ///< The message as it was sent, a retry sends it again with the same TAN
			std::uint32_t timestamp_ms = 0; ///< When the message was last sent
			std::uint8_t numberOfRetries = 0; ///< How often the message was sent again
		};

		/// @brief The activation messages of a working set that reported VT version 6 or later
		struct ActivationMessageState
		{
			std::vector<PendingActivationMessage> pending; ///< The unanswered messages, oldest first
			std::uint32_t nextIdentifier = 0; ///< The identifier of the next message
			std::uint8_t nextTransactionNumber = 0; ///< The TAN of the next message, counted over all message types
		};

		/// @brief Returns the index of the byte with the TAN in an activation message and in its response (ISO 11783-6:2018 Annex H)
		/// @param[in] function The VT function of the message
		/// @returns The index of the byte, or 0 for a message without a TAN
		static std::size_t get_transaction_number_index(std::uint8_t function);

		/// @brief Checks if a new activation message reports the current state of what a prior one was about
		/// @param[in] prior The message that was sent before
		/// @param[in] current The message that is sent now
		/// @returns true if the prior message is outdated
		static bool is_replaced_by(const std::vector<std::uint8_t> &prior, const std::vector<std::uint8_t> &current);

		/// @brief Checks if a response is about the objects of an activation message without a TAN (ISO 11783-6:2018 H.15, H.17 and H.19)
		/// @param[in] message The activation message
		/// @param[in] response A response with the same function code
		/// @returns true if the object IDs match
		static bool is_answered_by_object(const std::vector<std::uint8_t> &message, const std::vector<std::uint8_t> &response);

		/// @brief Returns the TAN for a new activation message. The caller holds activationMessageMutex.
		/// @param[in,out] state The activation messages of the working set
		/// @returns The next number that no unanswered message uses, if there is one
		static std::uint8_t get_next_transaction_number(ActivationMessageState &state);

		/// @brief Updates the unanswered VT On User-Layout Hide/Show messages with the states in a new one, so a retry does
		/// not report a prior state. The caller holds activationMessageMutex.
		/// @param[in,out] state The activation messages of the working set
		/// @param[in] current The new VT On User-Layout Hide/Show message
		/// @returns The messages that changed. Each is a new message with its own TAN now, which the caller has to send
		static std::vector<std::vector<std::uint8_t>> update_pending_visibility(ActivationMessageState &state, const std::vector<std::uint8_t> &current);

		/// @brief Sends an activation message. If the VT and the working set are both version 6 or later, it gets a TAN
		/// and is sent again until the working set answers (ISO 11783-6:2018 H.1).
		/// @param[in] data The message in the format for VT version 6. Its TAN is filled in here
		/// @param[in] destination The working set master to send the message to
		/// @returns true if the message was sent, otherwise false
		bool send_activation_message(std::vector<std::uint8_t> data, const std::shared_ptr<ControlFunction> &destination) const;

		/// @brief Returns if activation messages to a working set use the VT version 6 format and need a response
		/// @param[in] destination The working set master
		/// @returns true if the VT and the working set both reported version 6 or later
		bool get_uses_activation_responses(const std::shared_ptr<ControlFunction> &destination) const;

		/// @brief Starts or stops waiting for responses of a working set, based on the version it reported
		/// @param[in] master The working set master
		/// @param[in] version The version of its Working Set Maintenance message, 0xFF for version 2 or prior
		void update_activation_message_state(const std::shared_ptr<ControlFunction> &master, std::uint8_t version);

		/// @brief Removes the activation message that a working set answered
		/// @param[in] master The working set master
		/// @param[in] response The response of the working set
		void process_activation_response(const std::shared_ptr<ControlFunction> &master, const std::vector<std::uint8_t> &response);

		/// @brief Sends unanswered activation messages again, and shuts down the working sets that did not answer the last retry
		/// @param[in] drainTimestamp_ms When the received messages were last taken from the queue
		void process_unanswered_activation_messages(std::uint32_t drainTimestamp_ms);

		/// @brief Enumerates the different error bit indices that can be set in a delete version response
		enum class DeleteVersionErrorBit : std::uint8_t
		{
			Reserved = 0,
			VersionLabelNotCorrectOrUnknown = 1,
			AnyOtherError = 3
		};

		/// @brief Enumerates the different error bit indices that can be set in a load version response
		enum class LoadVersionErrorBit : std::uint8_t
		{
			FileSystemErrorOrPoolDataCorruption = 0,
			VersionLabelNotCorrectOrUnknown = 1,
			InsufficientMemory = 2,
			AnyOtherError = 3
		};

		/// @brief Enumerates the different error bit indices that can be set in a store version response
		enum class StoreVersionErrorBit : std::uint8_t
		{
			Reserved = 0,
			VersionLabelNotCorrect = 1,
			InsufficientMemory = 2,
			AnyOtherError = 3
		};

		/// @brief Checks whether a change to an object has to be refused because the operator is editing it (VT version 4 and 5 only)
		/// @param[in] workingSet The working set that sent the command
		/// @param[in] objectId The object the command changes
		/// @param[in] includeReferencedVariable True to also refuse a change to the variable object that the open input references
		/// @returns true if the change must be answered with the "value in use" error, otherwise false
		bool is_value_in_use_by_open_input(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet, std::uint16_t objectId, bool includeReferencedVariable) const;

		/// @brief Tells the working set that the object open for input or focused was removed from the display
		/// @details The open input is closed through abort_input() and a VT ESC message is sent for the object it returns, otherwise a focused object is deselected.
		/// @param[in] workingSet The working set that lost its focus
		void notify_focus_lost(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief Runs the On ESC macros of an object whose input abort_input() aborted
		/// @param[in] workingSet The working set of the object
		/// @param[in] objectId The object returned by abort_input(), nothing runs for NULL_OBJECT_ID
		void process_esc_macros(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet, std::uint16_t objectId);

		/// @brief Checks if the active mask of a working set shows an object, which can belong to another working set
		/// @param[in] maskOwner The working set whose active mask is searched
		/// @param[in] objectOwner The working set that owns the object
		/// @param[in] objectID The object to look for
		/// @param[in] workingSets The working sets that External Object Pointers can reference
		/// @returns true if the object is drawn on the active mask or its soft key mask, otherwise false
		static bool is_shown_on_active_mask_of(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &maskOwner,
		                                       const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &objectOwner,
		                                       std::uint16_t objectID,
		                                       const std::vector<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>> &workingSets);

		/// @brief Checks if an object is shown on the active mask of its working set, or on that of the active working set
		/// through an External Object Pointer (ISO 11783-6:2018 B.24)
		/// @param[in] workingSet The working set that owns the object
		/// @param[in] objectID The object to look for
		/// @returns true if the object is shown, otherwise false
		bool is_object_shown(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet, std::uint16_t objectID) const;

		/// @brief Calls notify_focus_lost() if the object open for input, or else the focused object, is gone, no longer shown,
		/// or replaced by the pool parse that just finished. For the active working set also for the objects of others its mask showed.
		/// @param[in] workingSet The working set to check
		/// @param[in] poolWasParsed True right after a pool parse, so that an object the parse replaced counts as removed
		void notify_focus_lost_if_removed(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet, bool poolWasParsed = false);

		/// @brief A Data Mask that a working set locked with the Lock/Unlock Mask command (ISO 11783-6:2018 F.46)
		struct MaskLock
		{
			std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet; ///< The working set that locked its mask
			std::uint16_t maskObjectID; ///< The locked Data Mask
			std::uint16_t timeout_ms; ///< The lock timeout from the command, 0 for none
			std::uint32_t lockTimestamp_ms; ///< When the lock started
		};

		/// @brief The timer of an Animation object
		struct AnimationTimer
		{
			std::weak_ptr<VirtualTerminalServerManagedWorkingSet> workingSet; ///< The working set that owns the animation
			std::weak_ptr<Animation> animation; ///< The animation, expired when the pool was deleted or the object replaced
			std::uint32_t stepTimestamp_ms; ///< When the current refresh interval started
			std::uint32_t visibilityTimestamp_ms; ///< When the animation was last looked for on the mask
			bool running; ///< False while the timer is suspended, the interval starts again when the animation can run
			bool isRestarted; ///< The interval was started by a command, so the next update checks if the animation is visible
		};

		/// @brief Sets up the timers of the Animation objects of a working set after its pool was parsed
		/// @param[in] workingSet The working set
		void collect_animations(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet);

		/// @brief Starts the refresh interval of an animation again
		/// @param[in] animation The animation
		void restart_animation_timer(const std::shared_ptr<Animation> &animation);

		/// @brief Advances the visible animations whose refresh interval has expired
		void advance_animations();

		static constexpr std::uint32_t ANIMATION_VISIBILITY_INTERVAL_MS = 100; ///< How often an animation is checked for being visible
		static constexpr std::uint32_t ANIMATION_CHECK_INTERVAL_MS = 20; ///< The shortest time between two checks of the animations
		std::vector<AnimationTimer> animationTimers; ///< The timers of the Animation objects of all working sets
		std::uint32_t animationCheckTimestamp_ms = 0; ///< When the animations were last checked

		/// @brief Answers a Select Active Working Set command and activates the working set (ISO 11783-6:2018 F.64 and F.65)
		/// @param[in] message The command
		/// @param[in] workingSet The working set that sent the command
		void process_select_active_working_set_command(const CANMessage &message, const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet);

		/// @brief Runs the macros of the active mask of a working set and of its Soft Key Mask, when the active working set changes
		/// @param[in] workingSet The working set
		/// @param[in] event On Show or On Hide
		void process_active_mask_macros(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet, EventID event);

		/// @brief Answers a function this VT does not support, if its version defines a response for that (ISO 11783-6:2018 G.5)
		/// @param[in] message The received message
		void answer_unsupported_function(const CANMessage &message) const;

		/// @brief Answers a Lock/Unlock Mask command (ISO 11783-6:2018 F.46 and F.47)
		/// @param[in] message The command
		/// @param[in] workingSet The working set that sent the command
		void process_lock_unlock_mask_command(const CANMessage &message, std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief Returns the Data Mask of a working set that the operator can see
		/// @param[in] workingSet The working set
		/// @returns The active mask of the working set if it is the active working set and the mask is a Data Mask, otherwise NULL_OBJECT_ID
		std::uint16_t get_visible_data_mask(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet) const;

		/// @brief Checks if the active working set shows one of its Alarm Masks
		/// @returns true if the active mask of the active working set is an Alarm Mask, otherwise false
		bool get_is_alarm_mask_shown() const;

		/// @brief Ends a mask lock, tells the application and sends the working set an unsolicited response
		/// @param[in] lockIndex The index of the lock in maskLocks
		/// @param[in] errorBit Why the lock ended
		void end_mask_lock(std::size_t lockIndex, LockUnlockMaskErrorBit errorBit);

		/// @brief Ends the mask locks whose timeout expired or whose mask is no longer visible (ISO 11783-6:2018 F.46)
		/// @details A lock of a working set that is no longer managed ends without a response, as its master is gone.
		void end_expired_or_hidden_mask_locks();

		static constexpr std::uint8_t EXTENDED_VERSION_LABEL_LENGTH = 32; ///< The length of an extended object pool version label (VT version 5 and later)
		static constexpr std::uint32_t AUXILIARY_COMMAND_TIMEOUT_MS = 2000; ///< Resend an unanswered auxiliary command after this long
		static constexpr std::uint8_t AUXILIARY_COMMAND_ATTEMPTS = 3; ///< Give up on an auxiliary command after this many tries
		static constexpr std::uint32_t AUXILIARY_INPUT_MAINTENANCE_TIMEOUT_MS = 300; ///< An input unit this long without maintenance loses its assignments
		static constexpr std::uint8_t REMOVE_ASSIGNMENT_FUNCTION_TYPE = 0x1F; ///< The function type that removes an assignment

		/// @brief The progress of the assignment of one Auxiliary Function
		struct AuxiliaryFunctionState
		{
			AuxiliaryAssignment assignment; ///< The assignment the server is making
			std::shared_ptr<VirtualTerminalServerManagedWorkingSet> heldInputWorkingSet; ///< The working set of the input the function's working set may use, nullptr if none
			std::uint16_t heldInputObjectID = NULL_OBJECT_ID; ///< That input's object ID: set when it is sent, cleared when a removal is acknowledged or it is refused
			std::uint32_t commandTimestamp_ms = 0; ///< When the last command was sent
			std::uint8_t functionType = REMOVE_ASSIGNMENT_FUNCTION_TYPE; ///< The function type to send, cached from the object pool
			std::uint8_t attempts = 0; ///< Commands sent for the current assignment
			bool isAwaitingResponse = false; ///< True while a command is unanswered
			bool isChangedWhileAwaitingResponse = false; ///< True if the unanswered command is outdated
			bool isRemovalOfReleasedInput = false; ///< True if the unanswered command removes the released input

			/// @brief Checks if the function's working set may still use an input that the function is leaving
			/// @param[in] inputWorkingSet The working set of the input, or nullptr for any input
			/// @param[in] inputObjectID The Auxiliary Input object ID, ignored for any input
			/// @returns true if it is releasing that input, which needs a removal first
			bool get_is_releasing_input(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &inputWorkingSet = nullptr, std::uint16_t inputObjectID = NULL_OBJECT_ID) const
			{
				const bool isReleasing = (nullptr != heldInputWorkingSet) && ((heldInputWorkingSet != assignment.inputWorkingSet) || (heldInputObjectID != assignment.inputObjectID));
				return isReleasing && ((nullptr == inputWorkingSet) || ((inputWorkingSet == heldInputWorkingSet) && (inputObjectID == heldInputObjectID)));
			}

			/// @brief Forgets the input the function's working set may use
			void clear_held_input()
			{
				heldInputWorkingSet = nullptr;
				heldInputObjectID = NULL_OBJECT_ID;
			}
		};

		/// @brief The progress of enabling or disabling one Auxiliary Input
		struct AuxiliaryInputState
		{
			std::shared_ptr<VirtualTerminalServerManagedWorkingSet> inputWorkingSet; ///< The working set of the input
			std::uint16_t inputObjectID = NULL_OBJECT_ID; ///< The Auxiliary Input object ID
			std::uint32_t commandTimestamp_ms = 0; ///< When the last command was sent
			std::uint8_t attempts = 0; ///< Commands sent for the wanted state
			bool shouldBeEnabled = false; ///< True while an assignment uses the input
			bool isEnabled = false; ///< The state the input unit last confirmed
			bool isAwaitingResponse = false; ///< True while a command is unanswered
			bool hasFailed = false; ///< True if refused or not answered
		};

		/// @brief A command to send once the auxiliary assignment mutex is released
		struct AuxiliaryCommand
		{
			std::shared_ptr<ControlFunction> destination; ///< The working set to send it to
			std::uint64_t inputUnitName = 0; ///< See send_auxiliary_assignment_command()
			std::uint16_t inputObjectID = NULL_OBJECT_ID; ///< The Auxiliary Input object ID
			std::uint16_t functionObjectID = NULL_OBJECT_ID; ///< The Auxiliary Function object ID
			std::uint8_t functionType = REMOVE_ASSIGNMENT_FUNCTION_TYPE; ///< See send_auxiliary_assignment_command()
			bool isAssignment = false; ///< True for an assignment command, false for an enable command
			bool flag = false; ///< Store as preferred, or enable
		};

		/// @brief Returns if this VT makes auxiliary assignments (function instance 0)
		/// @returns True if this is the primary VT
		bool get_is_primary_vt() const;

		/// @brief Returns why this server cannot make auxiliary assignments, if it cannot
		/// @returns Allowed, NotPrimaryVT or HandledByApplication
		AuxiliaryAssignmentResult get_auxiliary_assignment_role() const;

		/// @brief Applies a working set's valid Preferred Assignment and removes conflicts
		/// @param[in] functionWorkingSet The working set that sent the command
		void apply_preferred_auxiliary_assignments(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> functionWorkingSet);

		/// @brief Removes the assignments of a working set that shut down or deleted its object pool
		/// @param[in] workingSet The working set that is gone
		void remove_auxiliary_assignments(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief Removes the assignments a new object pool invalidates
		/// @param[in] workingSet The working set whose object pool was parsed
		void revalidate_auxiliary_assignments(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief Handles an Auxiliary Assignment Type 2 response
		/// @param[in] message The response
		/// @param[in] workingSet The working set that sent it
		void process_auxiliary_assignment_response(const CANMessage &message, std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief Handles an Auxiliary Input Status Type 2 Enable response
		/// @param[in] message The response
		/// @param[in] workingSet The working set that sent it
		void process_auxiliary_input_status_enable_response(const CANMessage &message, std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief Handles an Auxiliary Input Type 2 Status message sent to the VT in learn mode
		/// @param[in] message The status message
		/// @param[in] workingSet The working set that sent it
		void process_auxiliary_input_status_message(const CANMessage &message, std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief Sends due auxiliary commands, handles timeouts and reports events. Called from update().
		void update_auxiliary_assignments();

		/// @brief Checks an assignment against the J.5 and J.6 rules
		/// @param[in] functionWorkingSet The working set of the function
		/// @param[in] functionObjectID The Auxiliary Function object ID
		/// @param[in] inputWorkingSet The working set of the input
		/// @param[in] inputObjectID The Auxiliary Input object ID
		/// @param[in] isMadeByOperator True to also apply the operator-only rules
		/// @param[in] replacedFunctionObjectIDs Functions of functionWorkingSet whose assignments are being replaced, so they are no conflict
		/// @returns Allowed, or why it cannot be assigned
		AuxiliaryAssignmentResult check_auxiliary_assignment_locked(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &functionWorkingSet,
		                                                            std::uint16_t functionObjectID,
		                                                            const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &inputWorkingSet,
		                                                            std::uint16_t inputObjectID,
		                                                            bool isMadeByOperator,
		                                                            const std::vector<std::uint16_t> &replacedFunctionObjectIDs = {}) const;

		/// @brief Checks if a function other than the given one still waits for its working set to give up an input
		/// @param[in] state The function that wants to use the input
		/// @param[in] inputWorkingSet The working set of the input
		/// @param[in] inputObjectID The Auxiliary Input object ID
		/// @returns true if another function's working set may still use the input
		bool get_is_auxiliary_input_released_by_other_function_locked(const AuxiliaryFunctionState &state,
		                                                              const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &inputWorkingSet,
		                                                              std::uint16_t inputObjectID) const;

		/// @brief Returns the progress of an Auxiliary Function's assignment, adding it if new
		/// @param[in] functionWorkingSet The working set of the function
		/// @param[in] functionObjectID The Auxiliary Function object ID
		/// @returns The progress of the assignment
		AuxiliaryFunctionState &get_auxiliary_function_state_locked(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &functionWorkingSet, std::uint16_t functionObjectID);

		/// @brief Changes the assignment of an Auxiliary Function, for update() to send
		/// @param[in] state The progress of the assignment to change
		/// @param[in] inputWorkingSet The working set of the input, nullptr to remove
		/// @param[in] inputObjectID The Auxiliary Input object ID, NULL_OBJECT_ID to remove
		/// @param[in] isMadeByOperator True if the operator made the change
		void set_auxiliary_assignment_locked(AuxiliaryFunctionState &state, const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &inputWorkingSet, std::uint16_t inputObjectID, bool isMadeByOperator);

		/// @brief Removes an assignment and reports it as Removed
		/// @param[in] state The progress of the assignment to remove
		/// @param[in] inputWorkingSet The working set of the input, for the event
		/// @param[in] inputObjectID The Auxiliary Input object ID, for the event
		void remove_auxiliary_assignment_locked(AuxiliaryFunctionState &state, const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &inputWorkingSet, std::uint16_t inputObjectID);

		/// @brief Removes the assignments to an input unit's inputs and forgets those inputs
		/// @param[in] inputWorkingSet The working set of the inputs
		void remove_auxiliary_assignments_of_input_unit_locked(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &inputWorkingSet);

		/// @brief Marks the assignments that use a failed input as failed
		/// @param[in] input The input that failed
		void fail_auxiliary_assignments_of_input_locked(const AuxiliaryInputState &input);

		/// @brief Enables the inputs that assignments use and disables the others
		void update_auxiliary_input_states_locked();

		/// @brief Collects the due Auxiliary Input Status Type 2 Enable commands
		/// @param[in,out] commands The commands to send
		void collect_auxiliary_input_commands_locked(std::vector<AuxiliaryCommand> &commands);

		/// @brief Collects the due Auxiliary Assignment Type 2 commands, one per working set
		/// @param[in,out] commands The commands to send
		void collect_auxiliary_assignment_commands_locked(std::vector<AuxiliaryCommand> &commands);

		/// @brief Returns if the input unit confirmed an Auxiliary Input as enabled
		/// @param[in] inputWorkingSet The working set of the input
		/// @param[in] inputObjectID The Auxiliary Input object ID
		/// @returns True if enabled, otherwise false
		bool get_is_auxiliary_input_enabled_locked(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &inputWorkingSet, std::uint16_t inputObjectID) const;

		/// @brief Finds the version a blank version label refers to: the last stored one (ISO 11783-6:2018, E.4 to E.8)
		/// @details That is the last label that get_versions() or get_extended_versions() returns.
		/// @param[in] clientNAME The client the version belongs to
		/// @param[in] labelLength The label length of the command, VERSION_LABEL_LENGTH or EXTENDED_VERSION_LABEL_LENGTH
		/// @returns The version label, or an empty vector if the client has no stored version of that label length
		std::vector<std::uint8_t> get_last_stored_version_label(NAME clientNAME, std::uint8_t labelLength);

		/// @brief Sends a response to a load version or extended load version command
		/// @param[in] function The command being answered, LoadVersionCommand or ExtendedLoadVersionCommand
		/// @param[in] errorCodes A set of error bits to report to the client. These will be reported from the managed working set's parsing results.
		/// @param[in] destination The VT client to send the message to
		/// @returns True if the message was sent, otherwise false
		bool send_load_version_response(Function function, std::uint8_t errorCodes, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends the (extended) load version response for an object pool restored from non-volatile memory, and clears its restored flag
		/// @param[in] workingSet The working set whose restored object pool finished parsing
		/// @param[in] errorCodes A set of error bits to report to the client
		void send_restored_object_pool_response(VirtualTerminalServerManagedWorkingSet &workingSet, std::uint8_t errorCodes);

		/// @brief Returns the load version error bitfield to report when a restored object pool fails to parse
		/// @returns The file system error or pool data corruption bit, or the any other error bit if our VT version is older than 4
		std::uint8_t get_load_version_parse_error_bitfield() const;

		/// @brief Returns the managed working set whose master is the given control function
		/// @param[in] controlFunction The control function to look for
		/// @returns The managed working set, or nullptr if this server does not manage one for that control function
		std::shared_ptr<VirtualTerminalServerManagedWorkingSet> get_managed_working_set(std::shared_ptr<ControlFunction> controlFunction) const;

		/// @brief Returns the managed working set whose master has the given NAME
		/// @param[in] name The 64-bit NAME to look for
		/// @returns The managed working set, or nullptr if none has that NAME
		std::shared_ptr<VirtualTerminalServerManagedWorkingSet> get_managed_working_set(std::uint64_t name) const;

		/// @brief One input unit of a Preferred Assignment command, with its assignments
		struct PreferredAssignmentInputUnit
		{
			std::uint64_t name = 0; ///< The NAME of the input unit
			std::uint16_t modelIdentificationCode = 0; ///< The expected Model Identification Code of the input unit
			std::vector<VirtualTerminalServerManagedWorkingSet::PreferredAuxiliaryAssignment> assignments; ///< The assignments to the inputs of this unit
		};

		/// @brief Reads the input units and assignments of a Preferred Assignment command, without checking them
		/// @details Only what the counts announce is read, so the padding to the 8 byte boundary is ignored (ISO 11783-6 4.6.26).
		/// @param[in] data The complete command, starting with the VT function byte
		/// @param[out] inputUnits The input units read, the last one possibly with fewer assignments than announced if the command ends too early
		/// @returns True if the command holds everything its counts announce, false if it ends too early
		static bool parse_preferred_assignment_command(const std::vector<std::uint8_t> &data, std::vector<PreferredAssignmentInputUnit> &inputUnits);

		/// @brief Checks the assignments of a Preferred Assignment command against the managed object pools (ISO 11783-6 J.5, J.7.7)
		/// @param[in] inputUnits The input units of the command, as parse_preferred_assignment_command() read them
		/// @param[in] workingSet The working set that sent the command
		/// @param[out] faultyFunctionObjectID The first faulty function, or NULL_OBJECT_ID
		/// @returns The PreferredAssignmentErrorBit flags, 0 if valid
		std::uint8_t validate_preferred_assignment(const std::vector<PreferredAssignmentInputUnit> &inputUnits,
		                                           VirtualTerminalServerManagedWorkingSet &workingSet,
		                                           std::uint16_t &faultyFunctionObjectID) const;

		/// @brief Stores the assignments of an accepted Preferred Assignment command in the working set that sent it
		/// @param[in] data The complete command, starting with the VT function byte
		/// @param[in] workingSet The working set that sent the command
		void store_preferred_assignment(const std::vector<std::uint8_t> &data, VirtualTerminalServerManagedWorkingSet &workingSet) const;

		/// @brief Starts, maintains or restarts a managed working set from a Working Set Maintenance message
		/// @param[in] message The Working Set Maintenance message
		void process_working_set_maintenance_message(const CANMessage &message);

		/// @brief Remembers a Working Set Master message from a control function this server does not manage,
		/// which a version 2 or prior client has to send before it can be managed.
		/// It also forgets the members the master announced before, as the member messages after it define the set again (ISO 11783-7 10.2 a and d).
		/// @param[in] message The Working Set Master message
		void process_working_set_master_message(const CANMessage &message);

		/// @brief Remembers a member of the working set whose master sent this Working Set Member message.
		/// A control function is a member of one working set only, so it is removed from any other master's list (ISO 11783-7 10.2 d).
		/// @param[in] message The Working Set Member message, which carries the NAME of the member
		void process_working_set_member_message(const CANMessage &message);

		/// @brief Forgets the members a working set master announced, as its next Working Set Master message defines the set again
		/// @param[in] master The working set master
		void forget_working_set_members(const std::shared_ptr<ControlFunction> &master);

		/// @brief Removes a NAME from the member lists of the working set masters
		/// @param[in] member The NAME to remove
		/// @param[in] exceptMaster A master whose list is left as it is, or nullptr for none
		void remove_working_set_member(const NAME &member, const std::shared_ptr<ControlFunction> &exceptMaster = nullptr);

		/// @brief Checks if only a working set master, not a member, may send a command (ISO 11783-6 4.6.2, C.1 and E.1.1)
		/// @param[in] function The function code of the command
		/// @returns true for the object pool transfer, Delete Object Pool, non-volatile version and working set maintenance messages
		static bool is_working_set_master_only_command(std::uint8_t function);

		/// @brief Processes a command from a working set member on the object pool of its master (ISO 11783-6 4.6.2).
		/// Commands that only a master may send get a NACK, the others are processed as if the master sent them,
		/// unless the response goes to the member itself (ISO 11783-6 Table 1).
		/// @param[in] message The command from the member
		/// @param[in] masterWorkingSet The managed working set of the member's master
		void process_working_set_member_command(const CANMessage &message, const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &masterWorkingSet);

		/// @brief Picks the control function to send the response to a command to (ISO 11783-6 Table 1).
		/// A working set member gets the response itself only if both the working set and this VT are version 4 or later,
		/// otherwise it goes to its working set master.
		/// @param[in] source The control function that sent the command
		/// @returns The control function to send the response to
		std::shared_ptr<ControlFunction> get_response_destination(const std::shared_ptr<ControlFunction> &source) const;

		/// @brief Returns the height of the largest font size this server reports in Get Text Font Data,
		/// which is also the tallest proportional font it accepts
		/// @returns The largest supported font height in pixels
		std::uint8_t get_largest_font_height() const;

		/// @brief Checks a font size and style against this VT's own capabilities.
		/// A proportional font needs this VT to report proportional support, and can be no taller than its largest font.
		/// @param[in] fontSize The font size attribute, a pixel height when the style is proportional
		/// @param[in] fontStyle The font style attribute
		/// @returns true if this VT can show the font, false if it is proportional and this VT can't
		bool get_is_font_supported(std::uint8_t fontSize, std::uint8_t fontStyle) const;

		/// @brief Answers a Select Colour Map command, and selects the Colour Map object for the working set (ISO 11783-6:2018 F.60 and F.61)
		/// @param[in] message The command
		/// @param[in] workingSet The working set that sent the command
		void process_select_colour_map_command(const CANMessage &message, std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet);

		/// @brief Validates and selects a Colour Map object for a working set, NULL_OBJECT_ID selects the default mapping
		/// @param[in] objectID The Colour Map object to select
		/// @param[in] workingSet The working set to select it for
		/// @returns The error bits of the Select Colour Map response, 0 if the colour map was selected
		std::uint8_t select_colour_map(std::uint16_t objectID, VirtualTerminalServerManagedWorkingSet &workingSet) const;

		/// @brief Selects the Colour Map object that the working set's Working Set Special Controls object names,
		/// so that the first rendering of the object pool already uses it. Only from VT version 6 on.
		/// @param[in] workingSet The working set whose object pool was parsed
		void select_initial_colour_map(VirtualTerminalServerManagedWorkingSet &workingSet) const;

		/// @brief Puts the external object references of an object pool into the reset state, after it was loaded from non-volatile memory (ISO 11783-6:2018 4.6.11.6)
		/// @param[in] workingSet The working set
		static void reset_external_references(VirtualTerminalServerManagedWorkingSet &workingSet);

		/// @brief Stops managing a working set whose master shut down unexpectedly (ISO 11783-6 4.6.9),
		/// and queues it for report_shut_down_working_sets()
		/// @param[in] workingSet The working set to stop managing
		/// @param[in] reason How the unexpected shutdown was detected
		void shut_down_working_set(std::shared_ptr<VirtualTerminalServerManagedWorkingSet> workingSet, UnexpectedShutdownReason reason);

		/// @brief If this is the active working set, clears it. update() then sends the VT Status message
		/// @param[in] workingSet The working set to deactivate
		void deactivate_working_set(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet);

		/// @brief Passes each shut down working set whose object pool parsing has finished to handle_unexpected_working_set_shutdown()
		/// @details Waiting here instead of joining the parsing thread right away keeps a long parse from blocking update()
		void report_shut_down_working_sets();

		/// @brief Deletes an object pool that reserve_object_pool_memory() could not get the memory for, and answers it with the memory error
		/// @param[in] workingSet The working set whose object pool is deleted
		void delete_object_pool_out_of_memory(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet);
		/// @brief Deletes an object pool whose End of Object Pool failed, and answers it with the error and Object Pool Was Deleted
		/// @details update() then reports it with object_pool_parse_finished(), object_pool_deleted() and suspend_working_set()
		/// @param[in] workingSet The working set whose object pool failed
		/// @param[in] parentIDOfFaultingObject The parent of the faulting object, or NULL_OBJECT_ID
		/// @param[in] faultingObjectID The faulting object, or NULL_OBJECT_ID
		/// @param[out] failure The response that was sent
		void delete_failed_object_pool(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet,
		                               std::uint16_t parentIDOfFaultingObject,
		                               std::uint16_t faultingObjectID,
		                               EndOfObjectPoolFailure &failure);

		/// @brief Passes a failed End of Object Pool response to suspend_working_set(), when there was one
		/// @param[in] workingSet The working set that the response was sent to
		/// @param[in] failure The response, which is ignored unless it reported an error
		void report_suspension(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet, const EndOfObjectPoolFailure &failure);

		/// @brief The first error found in the objects that a mask shows
		struct ShownObjectError
		{
			/// @brief Constructs an empty error, which reports no object
			ShownObjectError() = default;

			/// @brief Constructs an error, also from a braced list, which C++11 doesn't allow for a struct with member initializers
			/// @param[in] newErrorCodes A bitfield of ShownMaskErrorBit
			/// @param[in] newObjectID The missing child or pointer target, or the object with the faulty reference or error
			/// @param[in] newParentObjectID The parent or Object Pointer that references the object
			ShownObjectError(std::uint8_t newErrorCodes, std::uint16_t newObjectID, std::uint16_t newParentObjectID) :
			  errorCodes(newErrorCodes),
			  objectID(newObjectID),
			  parentObjectID(newParentObjectID)
			{
			}

			std::uint8_t errorCodes = 0; ///< A bitfield of ShownMaskErrorBit
			std::uint16_t objectID = NULL_OBJECT_ID; ///< The missing child or pointer target, or the object with the faulty reference or error, a missing object is preferred
			std::uint16_t parentObjectID = NULL_OBJECT_ID; ///< The parent or Object Pointer that references objectID
		};

		/// @brief Checks the objects that a mask shows, see validate_shown_masks()
		/// @param[in] workingSet The working set that owns the mask
		/// @param[in] maskObjectID The Data, Alarm or Soft Key Mask, which has to exist
		/// @returns The error codes, and the object they are about
		static ShownObjectError find_shown_object_error(VirtualTerminalServerManagedWorkingSet &workingSet, std::uint16_t maskObjectID);

		/// @brief Finds a missing object that the active Data or Alarm Mask of a working set or its Soft Key Mask shows, see validate_shown_masks()
		/// @param[in] workingSet The working set whose active mask is checked
		/// @returns The missing object and the object that references it, or no error codes if nothing is missing
		static ShownObjectError find_missing_shown_object(VirtualTerminalServerManagedWorkingSet &workingSet);

		/// @brief Rejects a runtime update of the object pool of the active working set, after which its masks show a missing object
		/// @details Answers the End of Object Pool message with the error and deletes the whole object pool (ISO 11783-6:2018 C.2.6).
		/// The next update() calls object_pool_deleted() and suspend_working_set().
		/// @param[in] workingSet The working set whose update is rejected
		/// @param[in] missing The missing object and the object that references it
		void reject_object_pool_update(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet, const ShownObjectError &missing);

		/// @brief Sends the VT Change Active Mask message (ISO 11783-6:2018, H.14)
		/// @param[in] maskObjectID The active mask
		/// @param[in] error The error codes and the object they are about
		/// @param[in] destination The working set master
		/// @returns true if the message was sent, otherwise false
		bool send_vt_change_active_mask_message(std::uint16_t maskObjectID, const ShownObjectError &error, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Sends the VT Change Soft Key Mask message (ISO 11783-6:2018, H.16)
		/// @param[in] maskObjectID The Data or Alarm Mask
		/// @param[in] softKeyMaskObjectID The Soft Key Mask of that mask
		/// @param[in] errorCodes A bitfield of ShownMaskErrorBit
		/// @param[in] destination The working set master
		/// @returns true if the message was sent, otherwise false
		bool send_vt_change_soft_key_mask_message(std::uint16_t maskObjectID, std::uint16_t softKeyMaskObjectID, std::uint8_t errorCodes, std::shared_ptr<ControlFunction> destination) const;

		/// @brief Asks for validate_shown_masks() once the current command is done, if the working set is the active one
		/// @param[in] workingSet The working set whose masks a command changed
		void request_shown_mask_validation(const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &workingSet);

		/// @brief Runs validate_shown_masks() for the active working set, if a command asked for it
		void validate_shown_masks_if_requested();

		StatusContent lastSentStatus = { NULL_CAN_ADDRESS, NULL_OBJECT_ID, NULL_OBJECT_ID, false }; ///< The content of the last VT Status message
		std::uint32_t lastSentStatusTimestamp_ms = 0; ///< When the last VT Status message was sent
		bool shownMaskValidationRequested = false; ///< Set by request_shown_mask_validation(), only used on the thread that calls update()
		std::vector<std::pair<std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, UnexpectedShutdownReason>> pendingShutdowns; ///< Shut down working sets that the application has not been told about yet
		std::vector<PendingObjectPoolDeletion> pendingObjectPoolDeletions; ///< Object pool deletions that update() has not passed to object_pool_deleted() yet
		std::vector<std::pair<std::shared_ptr<ControlFunction>, std::vector<NAME>>> workingSetMembers; ///< The members each working set master announced with Working Set Member messages
		std::vector<std::shared_ptr<ControlFunction>> announcedWorkingSetMasters; ///< Unmanaged control functions that sent a Working Set Master message, see process_working_set_master_message()
		std::vector<AuxiliaryFunctionState> auxiliaryFunctionStates; ///< The assignment of each known Auxiliary Function
		std::vector<AuxiliaryInputState> auxiliaryInputStates; ///< The enable state of each Auxiliary Input in use
		std::vector<std::pair<AuxiliaryAssignment, AuxiliaryAssignmentEvent>> pendingAuxiliaryAssignmentEvents; ///< Events for update() to dispatch
		mutable RecursiveMutex activationMessageSendMutex; ///< Keeps the activation messages in order. Locked before activationMessageMutex
		mutable Mutex activationMessageMutex; ///< Protects activationMessageStates, as the application can send from any thread
		mutable std::map<std::shared_ptr<ControlFunction>, ActivationMessageState> activationMessageStates; ///< The masters of the version 6 or later working sets
		mutable Mutex auxiliaryAssignmentMutex; ///< Protects the auxiliary assignment state
		bool auxiliaryAssignmentsHandledByApplication = false; ///< True if the application makes the auxiliary assignments itself
		EventDispatcher<AuxiliaryAssignment, AuxiliaryAssignmentEvent> onAuxiliaryAssignmentEventDispatcher; ///< Event dispatcher for auxiliary assignment events
		EventDispatcher<AuxiliaryInputStatus> onAuxiliaryInputStatusEventDispatcher; ///< Event dispatcher for learn mode input statuses
		std::atomic<bool> isAuxiliaryLearnModeActive = { false }; ///< True while the auxiliary controls learn mode is on
		bool isAuxiliaryLearnModeReported = false; ///< The learn mode that the next VT Status message reports, only used on the thread that calls update()
		std::vector<MaskLock> maskLocks; ///< The mask locks, at most one per working set

		/// @brief A received message and the time it arrived
		struct QueuedMessage
		{
			CANMessage message; ///< The received message
			std::uint32_t arrivalTimestamp_ms; ///< When the message was queued, from SystemTiming
		};

		std::deque<QueuedMessage> rxMessageQueue; ///< Messages received on the CAN thread that update() has not processed yet
		Mutex rxMessageQueueMutex; ///< Guards rxMessageQueue, rxMessageQueueSize_bytes, maxRxMessageQueueSize_bytes, droppedRxMessageCount and droppedObjectPoolTransferSources only
		std::uint32_t rxMessageQueueSize_bytes = 0; ///< Bytes held by rxMessageQueue, counted as sizeof(QueuedMessage) plus the data length
		std::uint32_t maxRxMessageQueueSize_bytes = DEFAULT_MAX_RX_QUEUE_SIZE_BYTES; ///< Limit on rxMessageQueueSize_bytes, guarded by rxMessageQueueMutex
		std::uint32_t droppedRxMessageCount = 0; ///< Messages dropped since update() last reported them, guarded by rxMessageQueueMutex
		std::vector<std::shared_ptr<ControlFunction>> droppedObjectPoolTransferSources; ///< Clients whose Object Pool Transfer was dropped since the last drain, guarded by rxMessageQueueMutex
		std::uint32_t rxMessageArrivalTimestamp_ms = 0; ///< Arrival time of the message being processed, only used on the thread that calls update()
	};
} // namespace isobus
#endif //ISOBUS_VIRTUAL_TERMINAL_SERVER_HPP
