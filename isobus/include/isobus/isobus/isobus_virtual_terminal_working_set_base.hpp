//================================================================================================
/// @file isobus_virtual_terminal_working_set_base.hpp
///
/// @brief A base class for a VT working set that isolates common working set functionality
/// so that things useful to VT designer application and a VT server application can be shared.
/// @author Adrian Del Grosso
///
/// @copyright 2024 The Open-Agriculture Developers
//================================================================================================
#ifndef ISOBUS_VIRTUAL_TERMINAL_WORKING_SET_BASE_HPP
#define ISOBUS_VIRTUAL_TERMINAL_WORKING_SET_BASE_HPP

#include "isobus/isobus/isobus_virtual_terminal_objects.hpp"

#include <atomic>
#include <mutex>

namespace isobus
{
	/// @brief A base class for a VT working set that isolates common working set functionality
	/// so that things useful to VT designer application and a VT server application can be shared.
	class VirtualTerminalWorkingSetBase
	{
	public:
		/// @brief Takes a raw block of IOP data and parses it into VT objects
		/// @param[in] iopData A pointer to the raw IOP data
		/// @param[in] iopLength The length of the raw IOP data
		/// @param[out] objectsLength If not null, set to the length of the IOP data without the padding after the last object
		/// @returns true if the IOP data was parsed successfully, otherwise false
		bool parse_iop_into_objects(std::uint8_t *iopData, std::uint32_t iopLength, std::uint32_t *objectsLength = nullptr);

		/// @brief Returns a colour from this working set's current colour table, by index
		/// @param[in] colourIndex The index into the VT's colour table to retrieve
		/// @note Another thread can call this while the selected Colour Map or Colour Palette object changes
		/// @returns A colour from this working set's current colour table, by index
		VTColourVector get_colour(std::uint8_t colourIndex) const;

		/// @brief Selects a Colour Map object, through which every colour index of this working set's objects is shown (ISO 11783-6:2018 4.8 and B.17)
		/// @details get_colour() and get_mapped_colour_index() then map each colour index through it.
		/// A colour index past the end of the Colour Map object keeps its own colour.
		/// @param[in] colourMap The Colour Map object to select
		void select_colour_map(const ColourMap &colourMap);

		/// @brief Restores the default colour mapping, in which each colour index is shown with its own colour
		void reset_colour_map();

		/// @brief Returns the Colour Map object that select_colour_map() selected
		/// @returns The object ID of the selected Colour Map object, or NULL_OBJECT_ID for the default colour mapping
		std::uint16_t get_selected_colour_map() const;

		/// @brief Selects a Colour Palette object, whose colours replace those of the VT standard colour palette (ISO 11783-6:2018 4.6.13 and B.26)
		/// @details The colours that the Colour Palette object does not define are those of the VT standard colour palette.
		/// @param[in] colourPalette The Colour Palette object to select
		void select_colour_palette(const ColourPalette &colourPalette);

		/// @brief Restores the VT standard colour palette
		void reset_colour_palette();

		/// @brief Returns the Colour Palette object that select_colour_palette() selected
		/// @returns The object ID of the selected Colour Palette object, or NULL_OBJECT_ID for the VT standard colour palette
		std::uint16_t get_selected_colour_palette() const;

		/// @brief Returns the VT colour index that a colour index of this working set's objects is shown with, through the selected Colour Map object
		/// @param[in] colourIndex The colour index of an object attribute
		/// @returns The VT colour index to show, the same index for the default colour mapping
		std::uint8_t get_mapped_colour_index(std::uint8_t colourIndex) const;

		/// @brief Returns the working set's object tree
		/// @returns The working set's object tree
		const std::map<std::uint16_t, std::shared_ptr<VTObject>> &get_object_tree() const;

		/// @brief Returns a VT object from the object tree by object ID
		/// @param[in] objectID The object ID to retrieve from the object tree
		/// @returns A VT object from the object tree by object ID, or an empty shared pointer if not found
		std::shared_ptr<VTObject> get_object_by_id(std::uint16_t objectID);

		/// @brief Returns the working set object in the object pool, if one exists
		/// @returns The working set object in the object pool, if one exists, otherwise an empty shared pointer
		std::shared_ptr<VTObject> get_working_set_object();

		/// @brief Appends raw IOP data to the working set's IOP file data
		/// @param[in] dataToAdd The raw IOP data to add to the working set
		void add_iop_raw_data(const std::vector<std::uint8_t> &dataToAdd);

		/// @brief Returns the number of discrete IOP file chunks that have been added to the object pool
		/// @returns The number of discrete IOP file chunks that have been added to the object pool
		std::size_t get_number_iop_files() const;

		/// @brief Returns IOP file data by index of IOP file
		/// @param[in] index The index of the IOP file to retrieve
		/// @returns The IOP file data by index of IOP file
		std::vector<std::uint8_t> &get_iop_raw_data(std::size_t index);

		/// @brief Returns a copy of an IOP file with the current state of its objects written into it
		/// @details Store Version stores the objects as they are, with their current attributes and values
		/// (ISO 11783-6:2018 E.4 and E.12), and the IOP files hold the objects as they were transferred.
		/// The copy gets the current attributes, values, child positions, list items, polygon points and strings
		/// of the objects in the object tree. Records stay at their length, so a string is padded with spaces,
		/// and a record of an object that is not in the object tree, or of a type this does not know, is copied as it is.
		/// @param[in] index The index of the IOP file to copy
		/// @returns The IOP file with the current state of its objects
		std::vector<std::uint8_t> get_iop_raw_data_with_current_state(std::size_t index);

		/// @brief Returns the object ID of the the faulting object if parsing the object pool failed
		/// @returns The object ID of the faulting object if parsing the object pool failed
		std::uint16_t get_object_pool_faulting_object_id();

		/// @brief Returns the lowest object ID among the parsed objects that list the faulting object as a child
		/// @returns The parent of the faulting object, or NULL_OBJECT_ID if no object parsed before it lists it
		std::uint16_t get_object_pool_faulting_parent_object_id();

	protected:
		/// @brief Checks if an object can replace the object with the same ID, and logs a replacement by another type
		/// @details During an upload any type can replace any other. In an active pool only an Object Pointer can replace,
		/// or be replaced by, an object of another type. The Working Set only ever replaces a Working Set.
		/// @param[in] objectID The object ID of both objects
		/// @param[in] existingType The type of the object to replace
		/// @param[in] newType The type of the object that replaces it
		/// @param[in] isPoolActive True if the object to replace is in an active pool, false if it is from the same upload
		/// @returns true if the object can be replaced
		static bool check_object_replacement(std::uint16_t objectID, VirtualTerminalObjectType existingType, VirtualTerminalObjectType newType, bool isPoolActive);

		/// @brief Adds an object to the object tree, and replaces an object
		/// if there's already one in the tree with the same ID and check_object_replacement() allows it.
		/// @param[in] objectToAdd The object to add to the object tree
		/// @returns true if the object was added or replaced, false if it is nullptr or can't replace the object with its ID
		bool add_or_replace_object(std::shared_ptr<VTObject> objectToAdd);

		/// @brief Parses one object in the remaining object pool data
		/// @param[in,out] iopData A pointer to some object pool data
		/// @param[in,out] iopLength The number of bytes remaining in the object pool
		/// @returns true if an object was parsed
		bool parse_next_object(std::uint8_t *&iopData, std::uint32_t &iopLength);

		/// @brief Checks if the object pool contains an object with the supplied object ID
		/// @param[in] objectID The object ID to check for in the object pool
		/// @returns true if an object with the specified ID exists in the object pool
		bool get_object_id_exists(std::uint16_t objectID);

		/// @brief Returns the event ID from a byte. Does validation to ensure that the byte is valid.
		/// If the proprietary range or reserved range is used, it will be considered invalid and event 0 will be returned.
		/// @param[in] eventByte The byte to convert to an event ID
		/// @returns The event ID from a byte, or event 0 if the byte is invalid
		static EventID get_event_from_byte(std::uint8_t eventByte);

		/// @brief Sets the object ID associated with a faulting object during pool parsing
		/// @details get_object_pool_faulting_parent_object_id() then looks for its parent in this object tree.
		/// @param[in] value The object ID to set as the faulting object
		void set_object_pool_faulting_object_id(std::uint16_t value);

		/// @brief Sets the faulting object together with its parent, for a pool that was parsed into another object tree
		/// @param[in] objectID The object ID of the faulting object, or NULL_OBJECT_ID
		/// @param[in] parentObjectID The object ID of its parent, or NULL_OBJECT_ID
		void set_object_pool_fault(std::uint16_t objectID, std::uint16_t parentObjectID);

		/// @brief Parses macro references from IOP data and updates the given object.
		/// Advances iopData and decrements iopLength accordingly.
		/// Note: On failure, iopData and iopLength may have been partially advanced.
		/// @param[in] object The IOP object which is currently parsed
		/// @param[in] numberOfMacrosToFollow The number of macro references deterined by parsing the IOP before the macros section.
		/// @param[in,out] iopData Pointer to the raw IOP data pointing to the start of the macro references of the object.
		/// After the successful parsing the pointer will be set to the next byte after the macro list.
		/// @param[in,out] iopLength The remaining IOP data length to be parsed, will be decremented with the parsed data count.
		/// @returns True if the macro reference parsing is successful otherwise returns false
		bool parse_object_macro_reference(std::shared_ptr<VTObject> object,
		                                  const std::uint8_t numberOfMacrosToFollow,
		                                  std::uint8_t *&iopData,
		                                  std::uint32_t &iopLength) const;

		/// @brief Maps a colour index through the selected Colour Map object, for callers that hold colourMutex
		/// @param[in] colourIndex The colour index of an object attribute
		/// @returns The VT colour index to show, the same index for the default colour mapping
		std::uint8_t map_colour_index(std::uint8_t colourIndex) const;

		/// @brief A class to hold together IOP data and a processing state flag
		class IopDataComponent
		{
		public:
			///< Constructor where the IOP data can be passed
			/// @param[in] d A pointer to the object pool data
			explicit IopDataComponent(const std::vector<std::uint8_t> &d) :
			  data(d) {}
			bool processed = false; ///< This variable is set to true after this IOP section is being parset
			std::vector<std::uint8_t> data; ///< Stores the raw IOP data
		};

		std::mutex managedWorkingSetMutex; ///< A mutex to protect the interface of the managed working set
		mutable std::mutex colourMutex; ///< Protects workingSetColourTable, colourMapIndexes and the selected object IDs, as another thread can draw with them
		VTColourTable workingSetColourTable; ///< This working set's colour table
		std::array<std::uint8_t, 256> colourMapIndexes = {}; ///< The VT colour index of each colour index, while a Colour Map object is selected
		std::atomic<std::uint16_t> selectedColourMapObjectID = { NULL_OBJECT_ID }; ///< The selected Colour Map object, or NULL_OBJECT_ID for the default colour mapping
		std::atomic<std::uint16_t> selectedColourPaletteObjectID = { NULL_OBJECT_ID }; ///< The selected Colour Palette object, or NULL_OBJECT_ID for the VT standard colour palette
		std::atomic<std::uint32_t> iopSize = { 0 }; ///< Total size of the IOP in bytes, read by other threads to report progress
		std::atomic<std::uint32_t> transferredIopSize = { 0 }; ///< Total number of IOP bytes transferred, read by other threads to report progress
		std::map<std::uint16_t, std::shared_ptr<VTObject>> vtObjectTree; ///< The C++ object representation (deserialized) of the object pool being managed
		std::vector<IopDataComponent> iopFilesRawData; ///< Raw IOP data from the client
		std::uint16_t workingSetID = NULL_OBJECT_ID; ///< Stores the object ID of the working set object itself
		std::uint16_t faultingObjectID = NULL_OBJECT_ID; ///< Stores the faulting object ID to send to a client when parsing the pool fails
		std::uint16_t faultingParentObjectID = NULL_OBJECT_ID; ///< Stores the parent of the faulting object, if set_object_pool_fault() set it
		bool isFaultingParentObjectIDSet = false; ///< Tells if faultingParentObjectID is set, or if the parent has to be looked up in this object tree
	};
} // namespace isobus
#endif // ISOBUS_VIRTUAL_TERMINAL_WORKING_SET_BASE_HPP
