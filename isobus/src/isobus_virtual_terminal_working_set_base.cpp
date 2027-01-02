//================================================================================================
/// @file isobus_virtual_terminal_working_set_base.cpp
///
/// @brief Implements a base class for a VT working set that isolates common working set functionality
/// so that things useful to VT designer application and a VT server application can be shared.
/// @author Adrian Del Grosso
///
/// @copyright 2024 The Open-Agriculture Developers
//================================================================================================
#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
#include "isobus/isobus/isobus_virtual_terminal_working_set_base.hpp"

#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/isobus/isobus_virtual_terminal_base.hpp"
#include "isobus/utility/to_string.hpp"

#include <algorithm>
#include <cstring>
#include <limits>

namespace isobus
{
	/// @brief Creates an 8-bit mask for the requested bit.
	/// @param bitIndex The zero-based bit index.
	/// @returns The requested bit mask, or zero if the bit index is invalid.
	static constexpr std::uint8_t get_bit_mask(std::uint_fast8_t bitIndex) noexcept
	{
		return (bitIndex < 8U) ? static_cast<std::uint8_t>(1U << bitIndex) : static_cast<std::uint8_t>(0U);
	}

	/// @brief Applies a mask to an 8-bit value.
	/// @param value The value to mask.
	/// @param mask The mask to apply.
	/// @returns The masked 8-bit value.
	static constexpr std::uint8_t get_masked_value(std::uint8_t value, std::uint_fast16_t mask) noexcept
	{
		return static_cast<std::uint8_t>(value & mask);
	}

	/// @brief Determines whether any bit selected by a mask is set.
	/// @param value The value to inspect.
	/// @param mask The mask selecting the bits to inspect.
	/// @returns true if any selected bit is set, otherwise false.
	static constexpr bool is_bit_set(std::uint8_t value, std::uint_fast16_t mask) noexcept
	{
		return 0 != get_masked_value(value, mask);
	}

	/// @brief Decodes an unsigned 16-bit little-endian value from a byte buffer.
	/// @param data The byte buffer containing the value.
	/// @param index The index of the least-significant byte.
	/// @returns The decoded unsigned 16-bit value.
	static std::uint16_t get_little_endian_uint16(const std::uint8_t *data, std::size_t index) noexcept
	{
		const auto lowByte = static_cast<std::uint16_t>(data[index]);
		const auto highByte = static_cast<std::uint16_t>(data[index + 1]);

		return static_cast<std::uint16_t>(lowByte | static_cast<std::uint16_t>(highByte << 8));
	}

	/// @brief Decodes a signed 16-bit little-endian value from a byte buffer.
	/// @param data The byte buffer containing the value.
	/// @param index The index of the least-significant byte.
	/// @returns The decoded signed 16-bit value.
	static std::int16_t get_little_endian_int16(const std::uint8_t *data, std::size_t index) noexcept
	{
		return static_cast<std::int16_t>(get_little_endian_uint16(data, index));
	}

	/// @brief Decodes an unsigned 32-bit little-endian value from a byte buffer.
	/// @param data The byte buffer containing the value.
	/// @param index The index of the least-significant byte.
	/// @returns The decoded unsigned 32-bit value.
	static std::uint32_t get_little_endian_uint32(const std::uint8_t *data, std::size_t index) noexcept
	{
		return static_cast<std::uint32_t>(data[index]) |
		  (static_cast<std::uint32_t>(data[index + 1]) << 8) |
		  (static_cast<std::uint32_t>(data[index + 2]) << 16) |
		  (static_cast<std::uint32_t>(data[index + 3]) << 24);
	}

	std::uint16_t VirtualTerminalWorkingSetBase::get_object_pool_faulting_object_id()
	{
		std::lock_guard<std::mutex> lock(managedWorkingSetMutex);
		return faultingObjectID;
	}

	std::uint16_t VirtualTerminalWorkingSetBase::get_object_pool_faulting_parent_object_id()
	{
		std::lock_guard<std::mutex> lock(managedWorkingSetMutex);
		std::uint16_t retVal = faultingParentObjectID;

		if ((!isFaultingParentObjectIDSet) && (NULL_OBJECT_ID != faultingObjectID))
		{
			for (auto object = vtObjectTree.cbegin(); (vtObjectTree.cend() != object) && (NULL_OBJECT_ID == retVal); object++)
			{
				for (std::uint16_t i = 0; (nullptr != object->second) && (i < object->second->get_number_children()); i++)
				{
					if (faultingObjectID == object->second->get_child_id(i))
					{
						retVal = object->first;
						break;
					}
				}
			}
		}
		return retVal;
	}

	void VirtualTerminalWorkingSetBase::add_iop_raw_data(const std::vector<std::uint8_t> &dataToAdd)
	{
		transferredIopSize += static_cast<std::uint32_t>(dataToAdd.size());
		iopFilesRawData.push_back(IopDataComponent(dataToAdd));
	}

	std::size_t VirtualTerminalWorkingSetBase::get_number_iop_files() const
	{
		return iopFilesRawData.size();
	}

	std::vector<std::uint8_t> &VirtualTerminalWorkingSetBase::get_iop_raw_data(std::size_t index)
	{
		return iopFilesRawData.at(index).data;
	}

	/// @brief Writes a little-endian value into an IOP record, if the record is long enough
	/// @param[in,out] record The IOP record, starting at its object ID
	/// @param[in] recordLength The length of the record
	/// @param[in] offset The offset of the value in the record
	/// @param[in] size The number of bytes of the value
	/// @param[in] value The value to write
	static void set_record_value(std::uint8_t *record, std::uint32_t recordLength, std::uint32_t offset, std::uint8_t size, std::uint32_t value)
	{
		if ((offset + size) <= recordLength)
		{
			for (std::uint_fast8_t i = 0; i < size; i++)
			{
				record[offset + i] = static_cast<std::uint8_t>(value >> (8U * i));
			}
		}
	}

	/// @brief Writes an attribute of an object into its IOP record, if the object returns the attribute
	/// @param[in,out] record The IOP record, starting at its object ID
	/// @param[in] recordLength The length of the record
	/// @param[in] offset The offset of the attribute in the record
	/// @param[in] size The number of bytes of the attribute in the record
	/// @param[in] object The object to read the attribute from
	/// @param[in] attribute The attribute to write
	template<typename T>
	static void set_record_attribute(std::uint8_t *record, std::uint32_t recordLength, std::uint32_t offset, std::uint8_t size, const T &object, typename T::AttributeName attribute)
	{
		std::uint32_t value = 0;

		if (object.get_attribute(static_cast<std::uint8_t>(attribute), value))
		{
			set_record_value(record, recordLength, offset, size, value);
		}
	}

	/// @brief Writes the current position of each child into the child list of an IOP record (Change Child Location and Position)
	/// @details A position is only written where the child at that index is still the same object
	/// @param[in,out] record The IOP record, starting at its object ID
	/// @param[in] recordLength The length of the record
	/// @param[in] offset The offset of the child list in the record
	/// @param[in] numberOfChildren The number of children in the record, each an object ID, X and Y
	/// @param[in] object The object to read the child positions from
	static void set_record_child_positions(std::uint8_t *record, std::uint32_t recordLength, std::uint32_t offset, std::uint8_t numberOfChildren, const VTObject &object)
	{
		constexpr std::uint32_t CHILD_LENGTH = 6;

		for (std::uint16_t i = 0; (i < numberOfChildren) && (i < object.get_number_children()); i++)
		{
			const std::uint32_t childOffset = offset + (i * CHILD_LENGTH);

			if (((childOffset + CHILD_LENGTH) <= recordLength) && (object.get_child_id(i) == get_little_endian_uint16(record, childOffset)))
			{
				set_record_value(record, recordLength, childOffset + 2, 2, static_cast<std::uint16_t>(object.get_child_x(i)));
				set_record_value(record, recordLength, childOffset + 4, 2, static_cast<std::uint16_t>(object.get_child_y(i)));
			}
		}
	}

	/// @brief Writes the current list items into the item list of an IOP record (Change List Item)
	/// @param[in,out] record The IOP record, starting at its object ID
	/// @param[in] recordLength The length of the record
	/// @param[in] offset The offset of the item list in the record
	/// @param[in] numberOfItems The number of items in the record, each an object ID
	/// @param[in] object The list object, which holds its items as children
	static void set_record_list_items(std::uint8_t *record, std::uint32_t recordLength, std::uint32_t offset, std::uint8_t numberOfItems, const VTObject &object)
	{
		if (numberOfItems == object.get_number_children())
		{
			for (std::uint16_t i = 0; i < numberOfItems; i++)
			{
				set_record_value(record, recordLength, offset + (2U * i), 2, object.get_child_id(i));
			}
		}
	}

	/// @brief Writes a string value into an IOP record, padded with spaces to the length the record has for it
	/// @param[in,out] record The IOP record, starting at its object ID
	/// @param[in] recordLength The length of the record
	/// @param[in] offset The offset of the string in the record
	/// @param[in] stringLength The length of the string in the record
	/// @param[in] value The string value to write
	static void set_record_string(std::uint8_t *record, std::uint32_t recordLength, std::uint32_t offset, std::uint32_t stringLength, const std::string &value)
	{
		if ((offset + stringLength) <= recordLength)
		{
			// A WideString starts with the byte order mark FF FE, and each of its padding spaces is 20 00
			const bool isWideString = (value.size() >= 2) && (0xFF == static_cast<std::uint8_t>(value[0])) && (0xFE == static_cast<std::uint8_t>(value[1]));

			for (std::uint32_t i = 0; i < stringLength; i++)
			{
				if (i < value.size())
				{
					record[offset + i] = static_cast<std::uint8_t>(value[i]);
				}
				else
				{
					record[offset + i] = (isWideString && (1 == (i % 2))) ? 0x00 : static_cast<std::uint8_t>(' ');
				}
			}
		}
	}

	/// @brief Writes the current attributes, values, child positions, list items, points and strings of an object into its IOP record
	/// @details Fields that can't change at run time, and the variable length parts that a command can't change, stay as they are
	/// @param[in,out] record The IOP record of the object, starting at its object ID
	/// @param[in] recordLength The length of the record, which was parsed successfully
	/// @param[in] object The object, of the type of the record
	static void set_record_state(std::uint8_t *record, std::uint32_t recordLength, VTObject &object)
	{
		switch (object.get_object_type())
		{
			case VirtualTerminalObjectType::WorkingSet:
			{
				const auto &workingSet = static_cast<const WorkingSet &>(object);
				set_record_value(record, recordLength, 3, 1, workingSet.get_background_color());
				set_record_value(record, recordLength, 4, 1, workingSet.get_selectable());
				set_record_value(record, recordLength, 5, 2, workingSet.get_active_mask());
				set_record_child_positions(record, recordLength, 10, record[7], workingSet);
			}
			break;

			case VirtualTerminalObjectType::DataMask:
			{
				const auto &dataMask = static_cast<const DataMask &>(object);
				set_record_value(record, recordLength, 3, 1, dataMask.get_background_color());
				set_record_value(record, recordLength, 4, 2, dataMask.get_soft_key_mask());
				set_record_child_positions(record, recordLength, 8, record[6], dataMask);
			}
			break;

			case VirtualTerminalObjectType::AlarmMask:
			{
				const auto &alarmMask = static_cast<const AlarmMask &>(object);
				set_record_value(record, recordLength, 3, 1, alarmMask.get_background_color());
				set_record_value(record, recordLength, 4, 2, alarmMask.get_soft_key_mask());
				set_record_value(record, recordLength, 6, 1, static_cast<std::uint8_t>(alarmMask.get_mask_priority()));
				set_record_value(record, recordLength, 7, 1, static_cast<std::uint8_t>(alarmMask.get_signal_priority()));
				set_record_child_positions(record, recordLength, 10, record[8], alarmMask);
			}
			break;

			case VirtualTerminalObjectType::Container:
			{
				const auto &container = static_cast<const Container &>(object);
				set_record_value(record, recordLength, 3, 2, container.get_width());
				set_record_value(record, recordLength, 5, 2, container.get_height());
				set_record_value(record, recordLength, 7, 1, container.get_hidden());
				set_record_child_positions(record, recordLength, 10, record[8], container);
			}
			break;

			case VirtualTerminalObjectType::WindowMask:
			{
				const auto &windowMask = static_cast<const WindowMask &>(object);
				set_record_value(record, recordLength, 6, 1, windowMask.get_background_color());
				set_record_attribute(record, recordLength, 7, 1, windowMask, WindowMask::AttributeName::Options);
				set_record_value(record, recordLength, 8, 2, windowMask.get_name_object_id());
				// The children follow the object references
				set_record_child_positions(record, recordLength, windowMask.get_minumum_object_length() + (2U * record[14]), record[15], windowMask);
			}
			break;

			case VirtualTerminalObjectType::SoftKeyMask:
			{
				set_record_value(record, recordLength, 3, 1, object.get_background_color());
			}
			break;

			case VirtualTerminalObjectType::Key:
			{
				const auto &key = static_cast<const Key &>(object);
				set_record_value(record, recordLength, 3, 1, key.get_background_color());
				set_record_value(record, recordLength, 4, 1, key.get_key_code());
				set_record_child_positions(record, recordLength, 7, record[5], key);
			}
			break;

			case VirtualTerminalObjectType::Button:
			{
				const auto &button = static_cast<const Button &>(object);
				set_record_value(record, recordLength, 3, 2, button.get_width());
				set_record_value(record, recordLength, 5, 2, button.get_height());
				set_record_value(record, recordLength, 7, 1, button.get_background_color());
				set_record_value(record, recordLength, 8, 1, button.get_border_colour());
				set_record_value(record, recordLength, 9, 1, button.get_key_code());
				set_record_attribute(record, recordLength, 10, 1, button, Button::AttributeName::Options);
				set_record_child_positions(record, recordLength, 13, record[11], button);
			}
			break;

			case VirtualTerminalObjectType::KeyGroup:
			{
				const auto &keyGroup = static_cast<const KeyGroup &>(object);
				set_record_attribute(record, recordLength, 3, 1, keyGroup, KeyGroup::AttributeName::Options);
				set_record_value(record, recordLength, 4, 2, keyGroup.get_name_object_id());
			}
			break;

			case VirtualTerminalObjectType::InputBoolean:
			{
				const auto &inputBoolean = static_cast<const InputBoolean &>(object);
				set_record_value(record, recordLength, 3, 1, inputBoolean.get_background_color());
				set_record_value(record, recordLength, 4, 2, inputBoolean.get_width());
				set_record_value(record, recordLength, 6, 2, inputBoolean.get_foreground_colour_object_id());
				set_record_value(record, recordLength, 8, 2, inputBoolean.get_variable_reference());
				set_record_value(record, recordLength, 10, 1, inputBoolean.get_value());
				set_record_value(record, recordLength, 11, 1, inputBoolean.get_enabled());
			}
			break;

			case VirtualTerminalObjectType::InputString:
			{
				const auto &inputString = static_cast<const InputString &>(object);
				const std::uint8_t stringLength = record[16];
				set_record_value(record, recordLength, 3, 2, inputString.get_width());
				set_record_value(record, recordLength, 5, 2, inputString.get_height());
				set_record_value(record, recordLength, 7, 1, inputString.get_background_color());
				set_record_value(record, recordLength, 8, 2, inputString.get_font_attributes());
				set_record_value(record, recordLength, 10, 2, inputString.get_input_attributes());
				set_record_attribute(record, recordLength, 12, 1, inputString, InputString::AttributeName::Options);
				set_record_value(record, recordLength, 13, 2, inputString.get_variable_reference());
				set_record_attribute(record, recordLength, 15, 1, inputString, InputString::AttributeName::Justification);
				set_record_string(record, recordLength, 17, stringLength, inputString.get_value());
				set_record_value(record, recordLength, 17U + stringLength, 1, inputString.get_enabled());
			}
			break;

			case VirtualTerminalObjectType::InputNumber:
			{
				const auto &inputNumber = static_cast<const InputNumber &>(object);
				set_record_value(record, recordLength, 3, 2, inputNumber.get_width());
				set_record_value(record, recordLength, 5, 2, inputNumber.get_height());
				set_record_value(record, recordLength, 7, 1, inputNumber.get_background_color());
				set_record_value(record, recordLength, 8, 2, inputNumber.get_font_attributes());
				set_record_attribute(record, recordLength, 10, 1, inputNumber, InputNumber::AttributeName::Options);
				set_record_value(record, recordLength, 11, 2, inputNumber.get_variable_reference());
				set_record_value(record, recordLength, 13, 4, inputNumber.get_value());
				set_record_value(record, recordLength, 17, 4, inputNumber.get_minimum_value());
				set_record_value(record, recordLength, 21, 4, inputNumber.get_maximum_value());
				set_record_attribute(record, recordLength, 25, 4, inputNumber, InputNumber::AttributeName::Offset);
				set_record_attribute(record, recordLength, 29, 4, inputNumber, InputNumber::AttributeName::Scale);
				set_record_value(record, recordLength, 33, 1, inputNumber.get_number_of_decimals());
				set_record_value(record, recordLength, 34, 1, inputNumber.get_format());
				set_record_attribute(record, recordLength, 35, 1, inputNumber, InputNumber::AttributeName::Justification);
				set_record_attribute(record, recordLength, 36, 1, inputNumber, InputNumber::AttributeName::Options2);
			}
			break;

			case VirtualTerminalObjectType::InputList:
			{
				const auto &inputList = static_cast<const InputList &>(object);
				set_record_value(record, recordLength, 3, 2, inputList.get_width());
				set_record_value(record, recordLength, 5, 2, inputList.get_height());
				set_record_value(record, recordLength, 7, 2, inputList.get_variable_reference());
				set_record_value(record, recordLength, 9, 1, inputList.get_value());
				set_record_attribute(record, recordLength, 11, 1, inputList, InputList::AttributeName::Options);
				// The number of macros comes before the list items
				set_record_list_items(record, recordLength, 13, record[10], inputList);
			}
			break;

			case VirtualTerminalObjectType::OutputString:
			{
				const auto &outputString = static_cast<const OutputString &>(object);
				set_record_value(record, recordLength, 3, 2, outputString.get_width());
				set_record_value(record, recordLength, 5, 2, outputString.get_height());
				set_record_value(record, recordLength, 7, 1, outputString.get_background_color());
				set_record_value(record, recordLength, 8, 2, outputString.get_font_attributes());
				set_record_attribute(record, recordLength, 10, 1, outputString, OutputString::AttributeName::Options);
				set_record_value(record, recordLength, 11, 2, outputString.get_variable_reference());
				set_record_attribute(record, recordLength, 13, 1, outputString, OutputString::AttributeName::Justification);
				set_record_string(record, recordLength, 16, get_little_endian_uint16(record, 14), outputString.get_value());
			}
			break;

			case VirtualTerminalObjectType::OutputNumber:
			{
				const auto &outputNumber = static_cast<const OutputNumber &>(object);
				set_record_value(record, recordLength, 3, 2, outputNumber.get_width());
				set_record_value(record, recordLength, 5, 2, outputNumber.get_height());
				set_record_value(record, recordLength, 7, 1, outputNumber.get_background_color());
				set_record_value(record, recordLength, 8, 2, outputNumber.get_font_attributes());
				set_record_attribute(record, recordLength, 10, 1, outputNumber, OutputNumber::AttributeName::Options);
				set_record_value(record, recordLength, 11, 2, outputNumber.get_variable_reference());
				set_record_value(record, recordLength, 13, 4, outputNumber.get_value());
				set_record_attribute(record, recordLength, 17, 4, outputNumber, OutputNumber::AttributeName::Offset);
				set_record_attribute(record, recordLength, 21, 4, outputNumber, OutputNumber::AttributeName::Scale);
				set_record_value(record, recordLength, 25, 1, outputNumber.get_number_of_decimals());
				set_record_value(record, recordLength, 26, 1, outputNumber.get_format());
				set_record_attribute(record, recordLength, 27, 1, outputNumber, OutputNumber::AttributeName::Justification);
			}
			break;

			case VirtualTerminalObjectType::OutputList:
			{
				const auto &outputList = static_cast<const OutputList &>(object);
				set_record_value(record, recordLength, 3, 2, outputList.get_width());
				set_record_value(record, recordLength, 5, 2, outputList.get_height());
				set_record_value(record, recordLength, 7, 2, outputList.get_variable_reference());
				set_record_value(record, recordLength, 9, 1, outputList.get_value());
				set_record_list_items(record, recordLength, 12, record[10], outputList);
			}
			break;

			case VirtualTerminalObjectType::Animation:
			{
				const auto &animation = static_cast<const Animation &>(object);
				set_record_value(record, recordLength, 3, 2, animation.get_width());
				set_record_value(record, recordLength, 5, 2, animation.get_height());
				set_record_value(record, recordLength, 7, 2, animation.get_refresh_interval());
				set_record_value(record, recordLength, 9, 1, animation.get_value());
				set_record_value(record, recordLength, 10, 1, animation.get_enabled());
				set_record_value(record, recordLength, 11, 1, animation.get_first_child_index());
				set_record_value(record, recordLength, 12, 1, animation.get_last_child_index());
				set_record_value(record, recordLength, 13, 1, animation.get_default_child_index());
				set_record_value(record, recordLength, 14, 1, animation.get_options());
				if (record[15] == animation.get_number_children())
				{
					for (std::uint16_t i = 0; i < animation.get_number_children(); i++)
					{
						set_record_value(record, recordLength, 17U + (6U * i), 2, animation.get_child_id(i));
					}
				}
			}
			break;

			case VirtualTerminalObjectType::OutputLine:
			{
				const auto &outputLine = static_cast<const OutputLine &>(object);
				set_record_value(record, recordLength, 3, 2, outputLine.get_line_attributes());
				set_record_value(record, recordLength, 5, 2, outputLine.get_width());
				set_record_value(record, recordLength, 7, 2, outputLine.get_height());
				set_record_value(record, recordLength, 9, 1, static_cast<std::uint8_t>(outputLine.get_line_direction()));
			}
			break;

			case VirtualTerminalObjectType::OutputRectangle:
			{
				const auto &outputRectangle = static_cast<const OutputRectangle &>(object);
				set_record_value(record, recordLength, 3, 2, outputRectangle.get_line_attributes());
				set_record_value(record, recordLength, 5, 2, outputRectangle.get_width());
				set_record_value(record, recordLength, 7, 2, outputRectangle.get_height());
				set_record_value(record, recordLength, 9, 1, outputRectangle.get_line_suppression_bitfield());
				set_record_value(record, recordLength, 10, 2, outputRectangle.get_fill_attributes());
			}
			break;

			case VirtualTerminalObjectType::OutputEllipse:
			{
				const auto &outputEllipse = static_cast<const OutputEllipse &>(object);
				set_record_value(record, recordLength, 3, 2, outputEllipse.get_line_attributes());
				set_record_value(record, recordLength, 5, 2, outputEllipse.get_width());
				set_record_value(record, recordLength, 7, 2, outputEllipse.get_height());
				set_record_value(record, recordLength, 9, 1, static_cast<std::uint8_t>(outputEllipse.get_ellipse_type()));
				set_record_value(record, recordLength, 10, 1, outputEllipse.get_start_angle());
				set_record_value(record, recordLength, 11, 1, outputEllipse.get_end_angle());
				set_record_value(record, recordLength, 12, 2, outputEllipse.get_fill_attributes());
			}
			break;

			case VirtualTerminalObjectType::OutputPolygon:
			{
				auto &outputPolygon = static_cast<OutputPolygon &>(object);
				const std::uint8_t numberOfPoints = record[12];
				set_record_value(record, recordLength, 3, 2, outputPolygon.get_width());
				set_record_value(record, recordLength, 5, 2, outputPolygon.get_height());
				set_record_value(record, recordLength, 7, 2, outputPolygon.get_line_attributes());
				set_record_value(record, recordLength, 9, 2, outputPolygon.get_fill_attributes());
				set_record_value(record, recordLength, 11, 1, static_cast<std::uint8_t>(outputPolygon.get_type()));

				// Change Polygon Point and Change Polygon Scale move the points
				if (numberOfPoints == outputPolygon.get_number_of_points())
				{
					for (std::uint_fast8_t i = 0; i < numberOfPoints; i++)
					{
						const auto point = outputPolygon.get_point(static_cast<std::uint8_t>(i));
						set_record_value(record, recordLength, 14U + (4U * i), 2, point.xValue);
						set_record_value(record, recordLength, 16U + (4U * i), 2, point.yValue);
					}
				}
			}
			break;

			case VirtualTerminalObjectType::OutputMeter:
			{
				const auto &outputMeter = static_cast<const OutputMeter &>(object);
				set_record_value(record, recordLength, 3, 2, outputMeter.get_width());
				set_record_value(record, recordLength, 5, 1, outputMeter.get_needle_colour());
				set_record_value(record, recordLength, 6, 1, outputMeter.get_border_colour());
				set_record_value(record, recordLength, 7, 1, outputMeter.get_arc_and_tick_colour());
				set_record_attribute(record, recordLength, 8, 1, outputMeter, OutputMeter::AttributeName::Options);
				set_record_value(record, recordLength, 9, 1, outputMeter.get_number_of_ticks());
				set_record_value(record, recordLength, 10, 1, outputMeter.get_start_angle());
				set_record_value(record, recordLength, 11, 1, outputMeter.get_end_angle());
				set_record_value(record, recordLength, 12, 2, outputMeter.get_min_value());
				set_record_value(record, recordLength, 14, 2, outputMeter.get_max_value());
				set_record_value(record, recordLength, 16, 2, outputMeter.get_variable_reference());
				set_record_value(record, recordLength, 18, 2, outputMeter.get_value());
			}
			break;

			case VirtualTerminalObjectType::OutputLinearBarGraph:
			{
				const auto &barGraph = static_cast<const OutputLinearBarGraph &>(object);
				set_record_value(record, recordLength, 3, 2, barGraph.get_width());
				set_record_value(record, recordLength, 5, 2, barGraph.get_height());
				set_record_value(record, recordLength, 7, 1, barGraph.get_colour());
				set_record_value(record, recordLength, 8, 1, barGraph.get_target_line_colour());
				set_record_attribute(record, recordLength, 9, 1, barGraph, OutputLinearBarGraph::AttributeName::Options);
				set_record_value(record, recordLength, 10, 1, barGraph.get_number_of_ticks());
				set_record_value(record, recordLength, 11, 2, barGraph.get_min_value());
				set_record_value(record, recordLength, 13, 2, barGraph.get_max_value());
				set_record_value(record, recordLength, 15, 2, barGraph.get_variable_reference());
				set_record_value(record, recordLength, 17, 2, barGraph.get_value());
				set_record_value(record, recordLength, 19, 2, barGraph.get_target_value_reference());
				set_record_value(record, recordLength, 21, 2, barGraph.get_target_value());
			}
			break;

			case VirtualTerminalObjectType::OutputArchedBarGraph:
			{
				const auto &barGraph = static_cast<const OutputArchedBarGraph &>(object);
				set_record_value(record, recordLength, 3, 2, barGraph.get_width());
				set_record_value(record, recordLength, 5, 2, barGraph.get_height());
				set_record_value(record, recordLength, 7, 1, barGraph.get_colour());
				set_record_value(record, recordLength, 8, 1, barGraph.get_target_line_colour());
				set_record_attribute(record, recordLength, 9, 1, barGraph, OutputArchedBarGraph::AttributeName::Options);
				set_record_value(record, recordLength, 10, 1, barGraph.get_start_angle());
				set_record_value(record, recordLength, 11, 1, barGraph.get_end_angle());
				set_record_value(record, recordLength, 12, 2, barGraph.get_bar_graph_width());
				set_record_value(record, recordLength, 14, 2, barGraph.get_min_value());
				set_record_value(record, recordLength, 16, 2, barGraph.get_max_value());
				set_record_value(record, recordLength, 18, 2, barGraph.get_variable_reference());
				set_record_value(record, recordLength, 20, 2, barGraph.get_value());
				set_record_value(record, recordLength, 22, 2, barGraph.get_target_value_reference());
				set_record_value(record, recordLength, 24, 2, barGraph.get_target_value());
			}
			break;

			case VirtualTerminalObjectType::PictureGraphic:
			{
				const auto &pictureGraphic = static_cast<const PictureGraphic &>(object);
				set_record_value(record, recordLength, 3, 2, pictureGraphic.get_width());
				set_record_attribute(record, recordLength, 10, 1, pictureGraphic, PictureGraphic::AttributeName::Options);
				set_record_value(record, recordLength, 11, 1, pictureGraphic.get_transparency_colour());
			}
			break;

			case VirtualTerminalObjectType::NumberVariable:
			{
				set_record_value(record, recordLength, 3, 4, static_cast<const NumberVariable &>(object).get_value());
			}
			break;

			case VirtualTerminalObjectType::StringVariable:
			{
				set_record_string(record, recordLength, 5, get_little_endian_uint16(record, 3), static_cast<const StringVariable &>(object).get_value());
			}
			break;

			case VirtualTerminalObjectType::FontAttributes:
			{
				const auto &fontAttributes = static_cast<const FontAttributes &>(object);
				set_record_value(record, recordLength, 3, 1, fontAttributes.get_colour());
				set_record_value(record, recordLength, 4, 1, static_cast<std::uint8_t>(fontAttributes.get_size()));
				set_record_value(record, recordLength, 5, 1, static_cast<std::uint8_t>(fontAttributes.get_type()));
				set_record_value(record, recordLength, 6, 1, fontAttributes.get_style());
			}
			break;

			case VirtualTerminalObjectType::LineAttributes:
			{
				const auto &lineAttributes = static_cast<const LineAttributes &>(object);
				set_record_value(record, recordLength, 3, 1, lineAttributes.get_background_color());
				set_record_value(record, recordLength, 4, 1, lineAttributes.get_width());
				set_record_value(record, recordLength, 5, 2, lineAttributes.get_line_art_bit_pattern());
			}
			break;

			case VirtualTerminalObjectType::FillAttributes:
			{
				const auto &fillAttributes = static_cast<const FillAttributes &>(object);
				set_record_value(record, recordLength, 3, 1, static_cast<std::uint8_t>(fillAttributes.get_type()));
				set_record_value(record, recordLength, 4, 1, fillAttributes.get_background_color());
				set_record_value(record, recordLength, 5, 2, fillAttributes.get_fill_pattern());
			}
			break;

			case VirtualTerminalObjectType::ObjectPointer:
			{
				set_record_value(record, recordLength, 3, 2, static_cast<const ObjectPointer &>(object).get_value());
			}
			break;

			case VirtualTerminalObjectType::ExternalObjectDefinition:
			{
				const auto &definition = static_cast<const ExternalObjectDefinition &>(object);
				const auto &objectIDs = definition.get_object_ids();
				set_record_attribute(record, recordLength, 3, 1, definition, ExternalObjectDefinition::AttributeName::Options);
				set_record_attribute(record, recordLength, 4, 4, definition, ExternalObjectDefinition::AttributeName::NAME0);
				set_record_attribute(record, recordLength, 8, 4, definition, ExternalObjectDefinition::AttributeName::NAME1);
				if (record[12] == objectIDs.size())
				{
					for (std::uint32_t i = 0; i < objectIDs.size(); i++)
					{
						set_record_value(record, recordLength, 13U + (2U * i), 2, objectIDs[i]);
					}
				}
			}
			break;

			case VirtualTerminalObjectType::ExternalReferenceNAME:
			{
				const auto &reference = static_cast<const ExternalReferenceNAME &>(object);
				set_record_attribute(record, recordLength, 3, 1, reference, ExternalReferenceNAME::AttributeName::Options);
				set_record_attribute(record, recordLength, 4, 4, reference, ExternalReferenceNAME::AttributeName::NAME0);
				set_record_attribute(record, recordLength, 8, 4, reference, ExternalReferenceNAME::AttributeName::NAME1);
			}
			break;

			case VirtualTerminalObjectType::ExternalObjectPointer:
			{
				const auto &pointer = static_cast<const ExternalObjectPointer &>(object);
				set_record_value(record, recordLength, 3, 2, pointer.get_default_object_id());
				set_record_value(record, recordLength, 5, 2, pointer.get_external_reference_name_id());
				set_record_value(record, recordLength, 7, 2, pointer.get_external_object_id());
			}
			break;

			case VirtualTerminalObjectType::WorkingSetSpecialControls:
			{
				set_record_value(record, recordLength, 5, 2, static_cast<const WorkingSetSpecialControlsObject &>(object).get_colour_map_object_id());
				set_record_value(record, recordLength, 7, 2, static_cast<const WorkingSetSpecialControlsObject &>(object).get_colour_palette_object_id());
			}
			break;

			case VirtualTerminalObjectType::ObjectLabelRefrenceList:
			{
				// Change Object Label changes the label of an object that has one, so each entry keeps its labelled object
				constexpr std::uint32_t LABELLED_OBJECT_LENGTH = 7;
				const auto &labelList = static_cast<const ObjectLabelReferenceList &>(object);
				const std::uint16_t numberOfLabelledObjects = get_little_endian_uint16(record, 3);

				for (std::uint32_t i = 0; i < numberOfLabelledObjects; i++)
				{
					const std::uint32_t labelOffset = labelList.get_minumum_object_length() + (i * LABELLED_OBJECT_LENGTH);

					if ((labelOffset + LABELLED_OBJECT_LENGTH) <= recordLength)
					{
						const auto label = labelList.get_label(get_little_endian_uint16(record, labelOffset));

						if (nullptr != label)
						{
							set_record_value(record, recordLength, labelOffset + 2, 2, label->get_string_variable_id());
							set_record_value(record, recordLength, labelOffset + 4, 1, label->get_font_type());
							set_record_value(record, recordLength, labelOffset + 5, 2, label->get_graphic_id());
						}
					}
				}
			}
			break;

			default:
			{
				// Nothing of these objects can change at run time, or it isn't kept in the object
			}
			break;
		}
	}

	/// @brief Finds where each object of an IOP file ends, by parsing one object at a time
	class IopRecordWalker : public VirtualTerminalWorkingSetBase
	{
	public:
		/// @brief Parses the next object, and forgets it again
		/// @param[in,out] iopData A pointer to the object, moved to the next one
		/// @param[in,out] iopLength The number of bytes remaining, reduced by the length of the object
		/// @returns true if the object was parsed
		bool skip_object(std::uint8_t *&iopData, std::uint32_t &iopLength)
		{
			const bool retVal = parse_next_object(iopData, iopLength);

			// Each object is parsed on its own, as a later transfer can replace the working set object
			vtObjectTree.clear();
			workingSetID = NULL_OBJECT_ID;
			return retVal;
		}
	};

	std::vector<std::uint8_t> VirtualTerminalWorkingSetBase::get_iop_raw_data_with_current_state(std::size_t index)
	{
		std::vector<std::uint8_t> retVal = iopFilesRawData.at(index).data;
		IopRecordWalker walker;
		std::uint8_t *record = retVal.data();
		auto remainingLength = static_cast<std::uint32_t>(retVal.size());

		// Padding is at most 7 bytes of 0xFF, as in parse_iop_into_objects()
		while ((remainingLength >= CAN_DATA_LENGTH) ||
		       ((remainingLength > 0) &&
		        !std::all_of(record, record + remainingLength, [](std::uint8_t dataByte) { return 0xFF == dataByte; })))
		{
			std::uint8_t *nextRecord = record;
			std::uint32_t lengthAfterRecord = remainingLength;

			if (!walker.skip_object(nextRecord, lengthAfterRecord))
			{
				LOG_WARNING("[WS]: The object pool data from byte %u on can't be parsed, so it keeps the state it was transferred with", static_cast<std::uint32_t>(retVal.size() - remainingLength));
				break;
			}

			auto object = get_object_by_id(get_little_endian_uint16(record, 0));
			if ((nullptr != object) && (static_cast<std::uint8_t>(object->get_object_type()) == record[2]))
			{
				set_record_state(record, remainingLength - lengthAfterRecord, *object);
			}
			record = nextRecord;
			remainingLength = lengthAfterRecord;
		}
		return retVal;
	}

	VTColourVector VirtualTerminalWorkingSetBase::get_colour(std::uint8_t colourIndex) const
	{
		const std::lock_guard<std::mutex> lock(colourMutex);
		return workingSetColourTable.get_colour(map_colour_index(colourIndex));
	}

	void VirtualTerminalWorkingSetBase::select_colour_map(const ColourMap &colourMap)
	{
		const std::lock_guard<std::mutex> lock(colourMutex);
		for (std::size_t i = 0; i < colourMapIndexes.size(); i++)
		{
			const auto colourIndex = static_cast<std::uint8_t>(i);
			colourMapIndexes[i] = (i < colourMap.get_number_of_colour_indexes()) ? colourMap.get_colour_map_index(colourIndex) : colourIndex;
		}
		selectedColourMapObjectID = colourMap.get_id();
	}

	void VirtualTerminalWorkingSetBase::reset_colour_map()
	{
		const std::lock_guard<std::mutex> lock(colourMutex);
		selectedColourMapObjectID = NULL_OBJECT_ID;
	}

	std::uint16_t VirtualTerminalWorkingSetBase::get_selected_colour_map() const
	{
		return selectedColourMapObjectID;
	}

	void VirtualTerminalWorkingSetBase::select_colour_palette(const ColourPalette &colourPalette)
	{
		constexpr float MAX_CHANNEL_VALUE = 255.0f;
		VTColourTable colourTable; // Starts with the VT standard colour palette (ISO 11783-6:2018 B.26)
		const auto &colours = colourPalette.get_colours();

		for (std::size_t i = 0; i < colours.size(); i++)
		{
			const std::uint32_t argb = colours[i];
			colourTable.set_colour(static_cast<std::uint8_t>(i),
			                       VTColourVector(((argb >> 16) & 0xFF) / MAX_CHANNEL_VALUE,
			                                      ((argb >> 8) & 0xFF) / MAX_CHANNEL_VALUE,
			                                      (argb & 0xFF) / MAX_CHANNEL_VALUE,
			                                      (argb >> 24) / MAX_CHANNEL_VALUE));
		}

		const std::lock_guard<std::mutex> lock(colourMutex);
		workingSetColourTable = colourTable;
		selectedColourPaletteObjectID = colourPalette.get_id();
	}

	void VirtualTerminalWorkingSetBase::reset_colour_palette()
	{
		const std::lock_guard<std::mutex> lock(colourMutex);
		workingSetColourTable = VTColourTable();
		selectedColourPaletteObjectID = NULL_OBJECT_ID;
	}

	std::uint16_t VirtualTerminalWorkingSetBase::get_selected_colour_palette() const
	{
		return selectedColourPaletteObjectID;
	}

	std::uint8_t VirtualTerminalWorkingSetBase::get_mapped_colour_index(std::uint8_t colourIndex) const
	{
		const std::lock_guard<std::mutex> lock(colourMutex);
		return map_colour_index(colourIndex);
	}

	std::uint8_t VirtualTerminalWorkingSetBase::map_colour_index(std::uint8_t colourIndex) const
	{
		return (NULL_OBJECT_ID == selectedColourMapObjectID) ? colourIndex : colourMapIndexes[colourIndex];
	}

	const std::map<std::uint16_t, std::shared_ptr<VTObject>> &VirtualTerminalWorkingSetBase::get_object_tree() const
	{
		return vtObjectTree;
	}

	bool VirtualTerminalWorkingSetBase::check_object_replacement(std::uint16_t objectID, VirtualTerminalObjectType existingType, VirtualTerminalObjectType newType, bool isPoolActive)
	{
		const bool isSameType = (existingType == newType);
		const bool isWorkingSet = (VirtualTerminalObjectType::WorkingSet == existingType) || (VirtualTerminalObjectType::WorkingSet == newType);
		const bool isObjectPointer = (VirtualTerminalObjectType::ObjectPointer == existingType) || (VirtualTerminalObjectType::ObjectPointer == newType);

		// During an upload the later object replaces the earlier one (ISO 11783-6:2018 C.2.1). At run-time the types shall be
		// the same (4.6.10.3), and the Object Pointer is a deliberate exception, as some ECUs blank objects with it.
		// The server reads the object with the Working Set's ID as the Working Set, so that one never changes its type.
		const bool retVal = isSameType || ((!isWorkingSet) && ((!isPoolActive) || isObjectPointer));

		if (!retVal)
		{
			LOG_ERROR("[WS]: Object %u of type %u can't be replaced by an object of type %u", objectID, static_cast<std::uint8_t>(existingType), static_cast<std::uint8_t>(newType));
		}
		else if (!isSameType)
		{
			LOG_WARNING("[WS]: Object %u of type %u is replaced by an object of type %u", objectID, static_cast<std::uint8_t>(existingType), static_cast<std::uint8_t>(newType));
		}
		return retVal;
	}

	bool VirtualTerminalWorkingSetBase::add_or_replace_object(std::shared_ptr<VTObject> objectToAdd)
	{
		bool retVal = false;

		if (nullptr != objectToAdd)
		{
			const auto existingObject = vtObjectTree.find(objectToAdd->get_id());

			if ((vtObjectTree.end() == existingObject) ||
			    (nullptr == existingObject->second) ||
			    check_object_replacement(objectToAdd->get_id(), existingObject->second->get_object_type(), objectToAdd->get_object_type(), false))
			{
				vtObjectTree[objectToAdd->get_id()] = objectToAdd;
				retVal = true;
			}
		}
		return retVal;
	}

	bool VirtualTerminalWorkingSetBase::parse_next_object(std::uint8_t *&iopData, std::uint32_t &iopLength)
	{
		bool retVal = false;

		if (iopLength > 3)
		{
			// We at least have object ID and type
			auto decodedID = get_little_endian_uint16(iopData, 0);
			auto decodedType = static_cast<VirtualTerminalObjectType>(iopData[2]);

			switch (decodedType)
			{
				case VirtualTerminalObjectType::WorkingSet:
				{
					if ((NULL_OBJECT_ID == workingSetID) ||
					    ((nullptr != get_object_by_id(workingSetID)) &&
					     (get_object_by_id(workingSetID)->get_id() == decodedID)))
					{
						workingSetID = decodedID;
						auto tempObject = std::make_shared<WorkingSet>();

						if (iopLength >= tempObject->get_minumum_object_length())
						{
							tempObject->set_id(decodedID);
							tempObject->set_background_color(iopData[3]);
							tempObject->set_selectable(iopData[4]);
							tempObject->set_active_mask(get_little_endian_uint16(iopData, 5));

							// Now add child objects
							const std::uint8_t childrenToFollow = iopData[7];
							const auto sizeOfChildren = static_cast<std::uint16_t>(childrenToFollow * 6); // ID, X, Y 2 bytes each
							const std::uint8_t numberOfMacrosToFollow = iopData[8];
							const std::uint8_t numberOfLanguagesToFollow = iopData[9];
							iopLength -= 10; // Subtract the bytes we've processed so far.
							iopData += 10; // Move the pointer

							if (iopLength >= sizeOfChildren)
							{
								for (std::uint_fast8_t i = 0; i < childrenToFollow; i++)
								{
									auto childID = get_little_endian_uint16(iopData, 0);
									auto childX = get_little_endian_int16(iopData, 2);
									auto childY = get_little_endian_int16(iopData, 4);
									tempObject->add_child(childID, childX, childY);
									iopLength -= 6;
									iopData += 6;
								}

								// Next, parse macro list
								retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
								if (retVal)
								{
									// Next, parse language list
									if (iopLength >= static_cast<std::uint16_t>(numberOfLanguagesToFollow * 2))
									{
										// Any two letters are kept, as Table B.2 asks to accept all combinations of a-z and A-Z
										std::vector<std::string> languageCodes;
										languageCodes.reserve(numberOfLanguagesToFollow);
										for (std::uint_fast8_t i = 0; i < numberOfLanguagesToFollow; i++)
										{
											std::string langCode;
											langCode.push_back(static_cast<char>(iopData[0]));
											langCode.push_back(static_cast<char>(iopData[1]));
											iopLength -= 2;
											iopData += 2;
											LOG_DEBUG("[WS]: IOP Language parsed: " + langCode);
											languageCodes.push_back(std::move(langCode));
										}
										tempObject->set_language_codes(std::move(languageCodes));
									}
									else
									{
										LOG_ERROR("[WS]: Not enough IOP data to parse working set language codes for object " + isobus::to_string(static_cast<int>(decodedID)));
										retVal = false;
									}
								}
							}
							else
							{
								LOG_ERROR("[WS]: Not enough IOP data to parse working set children for object " + isobus::to_string(static_cast<int>(decodedID)));
							}
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse working set object " + isobus::to_string(static_cast<int>(decodedID)));
						}

						if (retVal)
						{
							retVal = add_or_replace_object(tempObject);
						}
					}
					else
					{
						LOG_ERROR("[WS]: Multiple working set objects are not allowed in the object pool. Faulting object " + isobus::to_string(static_cast<int>(decodedID)));
					}
				}
				break;

				case VirtualTerminalObjectType::DataMask:
				{
					auto tempObject = std::make_shared<DataMask>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_background_color(iopData[3]);
						tempObject->set_soft_key_mask(get_little_endian_uint16(iopData, 4));
						// Now add child objects
						const std::uint8_t childrenToFollow = iopData[6];
						const auto sizeOfChildren = static_cast<std::uint16_t>(childrenToFollow * 6); // ID, X, Y 2 bytes each
						const std::uint8_t numberOfMacrosToFollow = iopData[7];
						iopLength -= 8; // Subtract the bytes we've processed so far.
						iopData += 8; // Move the pointer

						if (iopLength >= sizeOfChildren)
						{
							for (std::uint_fast8_t i = 0; i < childrenToFollow; i++)
							{
								auto childID = get_little_endian_uint16(iopData, 0);
								std::int16_t childX = get_little_endian_int16(iopData, 2);
								std::int16_t childY = get_little_endian_int16(iopData, 4);
								tempObject->add_child(childID, childX, childY);
								iopLength -= 6;
								iopData += 6;
							}

							// Next, parse macro list
							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse data mask children for object " + isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse data mask object for object " + isobus::to_string(static_cast<int>(decodedID)));
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::AlarmMask:
				{
					auto tempObject = std::make_shared<AlarmMask>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_background_color(iopData[3]);
						tempObject->set_soft_key_mask(get_little_endian_uint16(iopData, 4));

						if (iopData[6] <= static_cast<std::uint8_t>(AlarmMask::Priority::Low))
						{
							tempObject->set_mask_priority(static_cast<AlarmMask::Priority>(iopData[6]));

							if (iopData[7] <= static_cast<std::uint8_t>(AlarmMask::AcousticSignal::None))
							{
								tempObject->set_signal_priority(static_cast<AlarmMask::AcousticSignal>(iopData[7]));

								// Now add child objects
								const std::uint8_t childrenToFollow = iopData[8];
								const auto sizeOfChildren = static_cast<std::uint16_t>(childrenToFollow * 6); // ID, X, Y 2 bytes each
								const std::uint8_t numberOfMacrosToFollow = iopData[9];
								iopLength -= 10; // Subtract the bytes we've processed so far.
								iopData += 10; // Move the pointer

								if (iopLength >= sizeOfChildren)
								{
									for (std::uint_fast8_t i = 0; i < childrenToFollow; i++)
									{
										auto childID = get_little_endian_uint16(iopData, 0);
										auto childX = get_little_endian_int16(iopData, 2);
										auto childY = get_little_endian_int16(iopData, 4);
										tempObject->add_child(childID, childX, childY);
										iopLength -= 6;
										iopData += 6;
									}

									// Next, parse macro list
									retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
								}
								else
								{
									LOG_ERROR("[WS]: Not enough IOP data to parse alarm mask children for object " + isobus::to_string(static_cast<int>(decodedID)));
								}
							}
							else
							{
								LOG_ERROR("[WS]: Invalid acoustic signal priority " +
								          isobus::to_string(static_cast<int>(iopData[7])) +
								          " specified for alarm mask object " +
								          isobus::to_string(static_cast<int>(decodedID)));
							}
						}
						else
						{
							LOG_ERROR("[WS]: Invalid alarm mask priority " +
							          isobus::to_string(static_cast<int>(iopData[6])) +
							          " specified for alarm mask object" +
							          isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse alarm mask object for object " + isobus::to_string(static_cast<int>(decodedID)));
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::Container:
				{
					auto tempObject = std::make_shared<Container>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_height(get_little_endian_uint16(iopData, 5));
						tempObject->set_hidden(0 != iopData[7]);

						if (iopData[7] > 1)
						{
							LOG_WARNING("[WS]: Container " +
							            isobus::to_string(static_cast<int>(decodedID)) +
							            " hidden attribute is not a supported value. Assuming that it is hidden.");
						}

						// Now add child objects
						const std::uint8_t childrenToFollow = iopData[8];
						const auto sizeOfChildren = static_cast<std::uint16_t>(childrenToFollow * 6); // ID, X, Y 2 bytes each
						const std::uint8_t numberOfMacrosToFollow = iopData[9];
						iopLength -= 10; // Subtract the bytes we've processed so far.
						iopData += 10; // Move the pointer

						if (iopLength >= sizeOfChildren)
						{
							for (std::uint_fast8_t i = 0; i < childrenToFollow; i++)
							{
								auto childID = get_little_endian_uint16(iopData, 0);
								auto childX = get_little_endian_int16(iopData, 2);
								auto childY = get_little_endian_int16(iopData, 4);
								tempObject->add_child(childID, childX, childY);
								iopLength -= 6;
								iopData += 6;
							}

							// Next, parse macro list
							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse container children for object " + isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse container object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::WindowMask:
				{
					auto tempObject = std::make_shared<WindowMask>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						retVal = true;
						tempObject->set_id(decodedID);

						if ((iopData[3] != 1) && (iopData[3] != 2))
						{
							LOG_WARNING("[WS]: Unknown window mask width for object %u. Allowed range is 1-2.", decodedID);
						}
						tempObject->set_width(iopData[3]);

						if ((iopData[4] < 1) || (iopData[4] > 6))
						{
							LOG_WARNING("[WS]: Unknown window mask height for object %u. Allowed range is 1-6.", decodedID);
						}
						tempObject->set_height(iopData[4]);

						if (iopData[5] > 18)
						{
							LOG_ERROR("[WS]: Unknown window mask type for object %u. Allowed range is 1-18.", decodedID);
							retVal = false;
						}
						else
						{
							tempObject->set_window_type(static_cast<WindowMask::WindowType>(iopData[5]));
						}

						if (retVal)
						{
							tempObject->set_background_color(iopData[6]);
							tempObject->set_options(iopData[7]);

							const auto name = get_little_endian_uint16(iopData, 8);
							const auto title = get_little_endian_uint16(iopData, 10);
							const auto icon = get_little_endian_uint16(iopData, 12);

							tempObject->set_name_object_id(name);
							tempObject->set_title_object_id(title);
							tempObject->set_icon_object_id(icon);

							const std::uint8_t numberOfObjectReferences = iopData[14];
							const std::uint8_t numberOfChildObjects = iopData[15];
							const std::uint8_t numberOfMacrosToFollow = iopData[16];
							const auto sizeOfChildren = static_cast<std::uint16_t>(numberOfChildObjects * 6); // ID, X, Y 2 bytes each

							switch (tempObject->get_window_type())
							{
								case WindowMask::WindowType::StringOutputValue1x1:
								case WindowMask::WindowType::NumericOutputValueNoUnits1x1:
								case WindowMask::WindowType::SingleButton1x1:
								case WindowMask::WindowType::StringInputValue1x1:
								case WindowMask::WindowType::SingleButton2x1:
								case WindowMask::WindowType::HorizontalLinearBarGraphNoUnits2x1:
								case WindowMask::WindowType::NumericOutputValueNoUnits2x1:
								case WindowMask::WindowType::NumericInputValueNoUnits1x1:
								case WindowMask::WindowType::HorizontalLinearBarGraphNoUnits1x1:
								case WindowMask::WindowType::StringOutputValue2x1:
								case WindowMask::WindowType::StringInputValue2x1:
								case WindowMask::WindowType::NumericInputValueNoUnits2x1:
								{
									if (1 != numberOfObjectReferences)
									{
										LOG_ERROR("[WS]: Window mask %u has an invalid number of object references. Value must be exactly 1.", decodedID);
									}
								}
								break;

								case WindowMask::WindowType::NumericOutputValueWithUnits1x1:
								case WindowMask::WindowType::DoubleButton2x1:
								case WindowMask::WindowType::NumericInputValueWithUnits1x1:
								case WindowMask::WindowType::NumericOutputValueWithUnits2x1:
								case WindowMask::WindowType::NumericInputValueWithUnits2x1:
								case WindowMask::WindowType::DoubleButton1x1:
								{
									if (2 != numberOfObjectReferences)
									{
										LOG_ERROR("[WS]: Window mask %u has an invalid number of object references. Value must be exactly 2.", decodedID);
									}
								}
								break;

								case WindowMask::WindowType::Freeform:
								{
									if (0 != numberOfObjectReferences)
									{
										LOG_ERROR("[WS]: Window mask %u has an invalid number of object references. Value must be exactly 0.", decodedID);
									}
								}
								break;
							}

							iopLength -= tempObject->get_minumum_object_length(); // Subtract the bytes we've processed so far.
							iopData += tempObject->get_minumum_object_length(); // Move the pointer

							if (iopLength >= static_cast<std::uint32_t>(2 * numberOfObjectReferences))
							{
								for (std::uint_fast8_t i = 0; i < numberOfObjectReferences; i++)
								{
									auto childID = get_little_endian_uint16(iopData, 0);
									tempObject->add_child(childID, 0, 0);
									iopLength -= 2;
									iopData += 2;
								}

								if (iopLength >= sizeOfChildren)
								{
									for (std::uint_fast8_t i = 0; i < numberOfChildObjects; i++)
									{
										auto childID = get_little_endian_uint16(iopData, 0);
										std::int16_t childX = get_little_endian_int16(iopData, 2);
										std::int16_t childY = get_little_endian_int16(iopData, 4);
										tempObject->add_child(childID, childX, childY);
										iopLength -= 6;
										iopData += 6;
									}

									// Next, parse macro list
									retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
								}
								else
								{
									LOG_ERROR("[WS]: Not enough IOP data to parse children for object " + isobus::to_string(static_cast<int>(decodedID)));
									retVal = false;
								}
							}
							else
							{
								LOG_ERROR("[WS]: Not enough IOP data to parse object references for object " + isobus::to_string(static_cast<int>(decodedID)));
								retVal = false;
							}

							if (retVal)
							{
								retVal = add_or_replace_object(tempObject);
							}
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse window mask object.");
					}
				}
				break;

				case VirtualTerminalObjectType::SoftKeyMask:
				{
					auto tempObject = std::make_shared<SoftKeyMask>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_background_color(iopData[3]);

						// Now add child objects
						const std::uint8_t childrenToFollow = iopData[4];
						const auto sizeOfChildren = static_cast<std::uint16_t>(childrenToFollow * 2); // ID 2 bytes
						const std::uint8_t numberOfMacrosToFollow = iopData[5];
						iopLength -= 6; // Subtract the bytes we've processed so far.
						iopData += 6; // Move the pointer

						if (iopLength >= sizeOfChildren)
						{
							// For soft key masks, no x,y positions are included
							for (std::uint_fast8_t i = 0; i < childrenToFollow; i++)
							{
								auto childID = get_little_endian_uint16(iopData, 0);
								tempObject->add_child(childID, 0, 0);
								iopLength -= 2;
								iopData += 2;
							}

							// Next, parse macro list
							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse soft key mask children for object " + isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse soft key mask object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::Key:
				{
					auto tempObject = std::make_shared<Key>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_background_color(iopData[3]);
						tempObject->set_key_code(iopData[4]);

						// Now add child objects
						const std::uint8_t childrenToFollow = iopData[5];
						const auto sizeOfChildren = static_cast<std::uint16_t>(childrenToFollow * 6); // ID, X, Y 2 bytes each
						const std::uint8_t numberOfMacrosToFollow = iopData[6];
						iopLength -= 7; // Subtract the bytes we've processed so far.
						iopData += 7; // Move the pointer

						if (iopLength >= sizeOfChildren)
						{
							for (std::uint_fast8_t i = 0; i < childrenToFollow; i++)
							{
								auto childID = get_little_endian_uint16(iopData, 0);
								auto childX = get_little_endian_int16(iopData, 2);
								auto childY = get_little_endian_int16(iopData, 4);
								tempObject->add_child(childID, childX, childY);
								iopLength -= 6;
								iopData += 6;
							}

							// Next, parse macro list
							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse key children for object" + isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to key object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::Button:
				{
					auto tempObject = std::make_shared<Button>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_height(get_little_endian_uint16(iopData, 5));
						tempObject->set_background_color(iopData[7]);
						tempObject->set_border_colour(iopData[8]);
						tempObject->set_key_code(iopData[9]);
						tempObject->set_options(iopData[10]);

						// Now add child objects
						const std::uint8_t childrenToFollow = iopData[11];
						const auto sizeOfChildren = static_cast<std::uint16_t>(childrenToFollow * 6); // ID, X, Y 2 bytes each
						const std::uint8_t numberOfMacrosToFollow = iopData[12];
						iopLength -= 13; // Subtract the bytes we've processed so far.
						iopData += 13; // Move the pointer

						if (iopLength >= sizeOfChildren)
						{
							for (std::uint_fast8_t i = 0; i < childrenToFollow; i++)
							{
								auto childID = get_little_endian_uint16(iopData, 0);
								std::int16_t childX = get_little_endian_int16(iopData, 2);
								std::int16_t childY = get_little_endian_int16(iopData, 4);
								tempObject->add_child(childID, childX, childY);
								iopLength -= 6;
								iopData += 6;
							}

							// Next, parse macro list
							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse button children for object " + isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse button object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::KeyGroup:
				{
					auto tempObject = std::make_shared<KeyGroup>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_options(iopData[3]);
						tempObject->set_name_object_id(get_little_endian_uint16(iopData, 4)); // Output string for the object's name/label
						tempObject->set_key_group_icon(get_little_endian_uint16(iopData, 6));

						const std::uint8_t numberChildrenToFollow = iopData[8];
						const std::uint8_t numberOfMacrosToFollow = iopData[9];
						iopLength -= 10;
						iopData += 10;

						if (iopLength >= static_cast<std::uint32_t>(numberChildrenToFollow * 2))
						{
							if (numberChildrenToFollow <= KeyGroup::MAX_CHILD_KEYS)
							{
								for (std::uint_fast8_t i = 0; i < numberChildrenToFollow; i++)
								{
									tempObject->add_child(get_little_endian_uint16(iopData, 0), 0, 0);
									iopLength -= 2;
									iopData += 2;
								}

								retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
							}
							else
							{
								LOG_ERROR("[WS]: Key group " + isobus::to_string(static_cast<int>(decodedID)) + " has too many child key objects! Only 4 are permitted.");
							}
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse key group object children");
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse key group object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::InputBoolean:
				{
					auto tempObject = std::make_shared<InputBoolean>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_background_color(iopData[3]);
						tempObject->set_width(get_little_endian_uint16(iopData, 4));
						tempObject->set_height(get_little_endian_uint16(iopData, 4));
						tempObject->set_foreground_colour_object_id(get_little_endian_uint16(iopData, 6)); // Child Font Attribute
						tempObject->set_variable_reference(get_little_endian_uint16(iopData, 8)); // Add variable reference
						tempObject->set_value(iopData[10]);
						tempObject->set_enabled(iopData[11]);

						// No children list to parse

						// Next, parse macro list
						const std::uint8_t numberOfMacrosToFollow = iopData[12];
						iopData += 13;
						iopLength -= 13;

						retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse input boolean object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::InputString:
				{
					auto tempObject = std::make_shared<InputString>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_height(get_little_endian_uint16(iopData, 5));
						tempObject->set_background_color(iopData[7]);
						tempObject->set_font_attributes(get_little_endian_uint16(iopData, 8));
						tempObject->set_input_attributes(get_little_endian_uint16(iopData, 10));
						tempObject->set_options(iopData[12]);
						tempObject->set_variable_reference(get_little_endian_uint16(iopData, 13)); // Number variable
						tempObject->set_justification_bitfield(iopData[15]);

						const std::size_t lengthOfStringObject = iopData[16];
						const std::int64_t iopLengthRemaining = iopLength - 17; // Use larger signed int to detect negative rollover

						if (iopLengthRemaining >= static_cast<std::uint16_t>(lengthOfStringObject + 2)) // +2 is for enabled byte and number of macros to follow
						{
							std::string tempString;
							tempString.reserve(lengthOfStringObject);

							for (std::uint_fast16_t i = 0; i < lengthOfStringObject; i++)
							{
								tempString.push_back(static_cast<char>(iopData[17 + i]));
							}
							tempObject->set_value(tempString);

							tempObject->set_enabled(iopData[17 + lengthOfStringObject]);
							iopData += 18 + lengthOfStringObject;
							iopLength -= 18 + static_cast<std::uint32_t>(lengthOfStringObject);

							// Next, parse macro list
							const std::uint8_t numberOfMacrosToFollow = iopData[0];

							iopData++;
							iopLength--;

							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse input string object value");
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse input string object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::InputNumber:
				{
					auto tempObject = std::make_shared<InputNumber>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_height(get_little_endian_uint16(iopData, 5));
						tempObject->set_background_color(iopData[7]);
						tempObject->set_font_attributes(get_little_endian_uint16(iopData, 8));
						tempObject->set_options(iopData[10]);
						tempObject->set_variable_reference(get_little_endian_uint16(iopData, 11)); // Number variable
						tempObject->set_value(get_little_endian_uint32(iopData, 13));
						tempObject->set_minimum_value(get_little_endian_uint32(iopData, 17));
						tempObject->set_maximum_value(get_little_endian_uint32(iopData, 21));
						tempObject->set_offset(get_little_endian_uint32(iopData, 25));
						float tempFloat = 0;
						std::uint8_t floatBuffer[4] = {
							iopData[29],
							iopData[30],
							iopData[31],
							iopData[32]
						};
						std::memcpy(&tempFloat, &floatBuffer, 4); // TODO Feels kinda bad...

						tempObject->set_scale(tempFloat);
						tempObject->set_number_of_decimals(iopData[33]);
						tempObject->set_format(0 != iopData[34]);

						if (iopData[34] > 1)
						{
							LOG_WARNING("[WS]: Input number " + isobus::to_string(static_cast<int>(decodedID)) + " format byte has undefined value. Setting to exponential format.");
						}

						tempObject->set_justification_bitfield(iopData[35]);
						tempObject->set_options2(iopData[36]);

						// Parse macros
						const std::uint8_t numberOfMacrosToFollow = iopData[37];
						iopLength -= 38;
						iopData += 38;

						retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse input number object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::InputList:
				{
					auto tempObject = std::make_shared<InputList>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_height(get_little_endian_uint16(iopData, 5));
						tempObject->set_variable_reference(get_little_endian_uint16(iopData, 7)); // Number variable
						tempObject->set_value(iopData[9]);
						tempObject->set_options(iopData[11]);

						// Parse children
						const std::uint8_t numberOfListItems = iopData[10];
						iopData += 12;
						iopLength -= 12;

						const std::uint8_t numberOfMacrosToFollow = iopData[0];
						iopData++;
						iopLength--;

						if (iopLength >= static_cast<std::uint16_t>(2 * numberOfListItems))
						{
							for (std::uint_fast8_t i = 0; i < numberOfListItems; i++)
							{
								auto childID = get_little_endian_uint16(iopData, 0);
								tempObject->add_child(childID, 0, 0);
								iopLength -= 2;
								iopData += 2;
							}

							// Next, parse macro list
							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse children of input list object " + isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse input list object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::OutputString:
				{
					auto tempObject = std::make_shared<OutputString>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_height(get_little_endian_uint16(iopData, 5));
						tempObject->set_background_color(iopData[7]);
						tempObject->set_font_attributes(get_little_endian_uint16(iopData, 8));
						tempObject->set_options(iopData[10]);
						tempObject->set_variable_reference(get_little_endian_uint16(iopData, 11)); // String Variable
						tempObject->set_justification_bitfield(iopData[13]);

						const auto stringLengthToFollow = get_little_endian_uint16(iopData, 14);
						std::string tempString;
						tempString.reserve(stringLengthToFollow);
						iopData += 16;
						iopLength -= 16;

						if (iopLength > stringLengthToFollow)
						{
							for (std::uint_fast16_t i = 0; i < stringLengthToFollow; i++)
							{
								tempString.push_back(static_cast<char>(iopData[0]));
								iopData++;
								iopLength--;
							}
							tempObject->set_value(tempString);

							// Parse macros
							const std::uint8_t numberOfMacrosToFollow = iopData[0];
							iopData++;
							iopLength--;

							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse output string object value");
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse output string object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::OutputNumber:
				{
					auto tempObject = std::make_shared<OutputNumber>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_height(get_little_endian_uint16(iopData, 5));
						tempObject->set_background_color(iopData[7]);
						tempObject->set_font_attributes(get_little_endian_uint16(iopData, 8));
						tempObject->set_options(iopData[10]);
						tempObject->set_variable_reference(get_little_endian_uint16(iopData, 11)); // Number Variable
						tempObject->set_value(get_little_endian_uint32(iopData, 13));
						tempObject->set_offset(get_little_endian_uint32(iopData, 17));
						float tempFloat = 0;
						std::uint8_t floatBuffer[4] = {
							iopData[21],
							iopData[22],
							iopData[23],
							iopData[24]
						};
						std::memcpy(&tempFloat, &floatBuffer, 4); // TODO Feels kinda bad...

						tempObject->set_scale(tempFloat);
						tempObject->set_number_of_decimals(iopData[25]);
						tempObject->set_format(0 != iopData[26]);

						if (iopData[26] > 1)
						{
							LOG_WARNING("[WS]: Output number " +
							            isobus::to_string(static_cast<int>(decodedID)) +
							            " format byte has undefined value. Setting to exponential format.");
						}
						tempObject->set_justification_bitfield(iopData[27]);

						// Parse Macros
						const std::uint8_t numberOfMacrosToFollow = iopData[28];
						iopLength -= 29;
						iopData += 29;

						retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse output number object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::OutputList:
				{
					auto tempObject = std::make_shared<OutputList>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_height(get_little_endian_uint16(iopData, 5));
						tempObject->set_variable_reference(get_little_endian_uint16(iopData, 7));
						tempObject->set_value(iopData[9]);

						// Parse children
						const std::uint8_t numberOfListItems = iopData[10];
						const std::uint8_t numberOfMacrosToFollow = iopData[11];
						iopData += 12;
						iopLength -= 12;

						if (iopLength >= static_cast<std::uint16_t>(2 * numberOfListItems))
						{
							for (std::uint_fast8_t i = 0; i < numberOfListItems; i++)
							{
								auto childID = get_little_endian_uint16(iopData, 0);
								tempObject->add_child(childID, 0, 0);
								iopLength -= 2;
								iopData += 2;
							}

							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse children for output list object " + isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse output list object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::OutputLine:
				{
					auto tempObject = std::make_shared<OutputLine>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_line_attributes(get_little_endian_uint16(iopData, 3));
						tempObject->set_width(get_little_endian_uint16(iopData, 5));
						tempObject->set_height(get_little_endian_uint16(iopData, 7));

						if (iopData[9] <= 1)
						{
							tempObject->set_line_direction(static_cast<OutputLine::LineDirection>(iopData[9]));
						}
						else
						{
							LOG_ERROR("[WS]: Unknown output line direction in object %u", decodedID);
						}

						iopData += 10;
						iopLength -= 10;

						// Parse macros
						const std::uint8_t numberOfMacrosToFollow = iopData[0];
						iopData++;
						iopLength--;

						retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse output line object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::OutputRectangle:
				{
					auto tempObject = std::make_shared<OutputRectangle>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_line_attributes(get_little_endian_uint16(iopData, 3));
						tempObject->set_width(get_little_endian_uint16(iopData, 5));
						tempObject->set_height(get_little_endian_uint16(iopData, 7));
						tempObject->set_line_suppression_bitfield(iopData[9]);
						tempObject->set_fill_attributes(get_little_endian_uint16(iopData, 10));
						iopData += 12;
						iopLength -= 12;

						// Parse macros
						const std::uint8_t numberOfMacrosToFollow = iopData[0];
						iopData++;
						iopLength--;

						retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse output rectangle object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::OutputEllipse:
				{
					auto tempObject = std::make_shared<OutputEllipse>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_line_attributes(get_little_endian_uint16(iopData, 3));
						tempObject->set_width(get_little_endian_uint16(iopData, 5));
						tempObject->set_height(get_little_endian_uint16(iopData, 7));

						if (iopData[9] <= static_cast<std::uint8_t>(OutputEllipse::EllipseType::ClosedEllipseSection))
						{
							tempObject->set_ellipse_type(static_cast<OutputEllipse::EllipseType>(iopData[9]));
							tempObject->set_start_angle(iopData[10]);
							tempObject->set_end_angle(iopData[11]);
							tempObject->set_fill_attributes(get_little_endian_uint16(iopData, 12));
							iopData += 14;
							iopLength -= 14;

							// Parse macros
							const std::uint8_t numberOfMacrosToFollow = iopData[0];
							iopData++;
							iopLength--;

							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Output Ellipse type is undefined for object " + isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse output ellipse object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::OutputPolygon:
				{
					auto tempObject = std::make_shared<OutputPolygon>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_height(get_little_endian_uint16(iopData, 5));
						tempObject->set_line_attributes(get_little_endian_uint16(iopData, 7));
						tempObject->set_fill_attributes(get_little_endian_uint16(iopData, 9));

						if (iopData[11] <= 3)
						{
							tempObject->set_type(static_cast<OutputPolygon::PolygonType>(iopData[11]));

							const std::uint8_t numberOfPoints = iopData[12];
							const std::uint8_t numberOfMacrosToFollow = iopData[13];
							iopLength -= 14;
							iopData += 14;

							if (numberOfPoints < 3)
							{
								LOG_WARNING("[WS]: Output Polygon must have at least 3 points. Polygon %u will not be drawable.", decodedID);
							}

							if (iopLength >= static_cast<std::uint16_t>(numberOfPoints * 4))
							{
								for (std::uint_fast8_t i = 0; i < numberOfPoints; i++)
								{
									tempObject->add_point(get_little_endian_uint16(iopData, 0), get_little_endian_uint16(iopData, 2));
									iopLength -= 4;
									iopData += 4;
								}

								retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
							}
							else
							{
								LOG_ERROR("[WS]: Not enough IOP data to parse output polygon child points for object " + isobus::to_string(static_cast<int>(decodedID)));
							}
						}
						else
						{
							LOG_ERROR("[WS]: Polygon type is undefined for object " + isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse output polygon object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::OutputMeter:
				{
					auto tempObject = std::make_shared<OutputMeter>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_height(tempObject->get_width());
						tempObject->set_needle_colour(iopData[5]);
						tempObject->set_border_colour(iopData[6]);
						tempObject->set_arc_and_tick_colour(iopData[7]);
						tempObject->set_options(iopData[8]);
						tempObject->set_number_of_ticks(iopData[9]);
						tempObject->set_start_angle(iopData[10]);
						tempObject->set_end_angle(iopData[11]);
						tempObject->set_min_value(get_little_endian_uint16(iopData, 12));
						tempObject->set_max_value(get_little_endian_uint16(iopData, 14));
						tempObject->set_variable_reference(get_little_endian_uint16(iopData, 16)); // Number Variable
						tempObject->set_value(get_little_endian_uint16(iopData, 18));
						const std::uint8_t numberOfMacrosToFollow = iopData[20];
						iopData += 21;
						iopLength -= 21;

						retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse output meter object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::OutputLinearBarGraph:
				{
					auto tempObject = std::make_shared<OutputLinearBarGraph>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_height(get_little_endian_uint16(iopData, 5));
						tempObject->set_colour(iopData[7]);
						tempObject->set_target_line_colour(iopData[8]);
						tempObject->set_options(iopData[9]);
						tempObject->set_number_of_ticks(iopData[10]);
						tempObject->set_min_value(get_little_endian_uint16(iopData, 11));
						tempObject->set_max_value(get_little_endian_uint16(iopData, 13));
						tempObject->set_variable_reference(get_little_endian_uint16(iopData, 15)); // Number Variable
						tempObject->set_value(get_little_endian_uint16(iopData, 17));
						tempObject->set_target_value_reference(get_little_endian_uint16(iopData, 19));
						tempObject->set_target_value(get_little_endian_uint16(iopData, 21));
						const std::uint8_t numberOfMacrosToFollow = iopData[23];
						iopData += 24;
						iopLength -= 24;

						retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse output linear bar graph object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::OutputArchedBarGraph:
				{
					auto tempObject = std::make_shared<OutputArchedBarGraph>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_height(get_little_endian_uint16(iopData, 5));
						tempObject->set_colour(iopData[7]);
						tempObject->set_target_line_colour(iopData[8]);
						tempObject->set_options(iopData[9]);
						tempObject->set_start_angle(iopData[10]);
						tempObject->set_end_angle(iopData[11]);
						tempObject->set_bar_graph_width(get_little_endian_uint16(iopData, 12));
						tempObject->set_min_value(get_little_endian_uint16(iopData, 14));
						tempObject->set_max_value(get_little_endian_uint16(iopData, 16));
						tempObject->set_variable_reference(get_little_endian_uint16(iopData, 18)); // Number Variable
						tempObject->set_value(get_little_endian_uint16(iopData, 20));
						tempObject->set_target_value_reference(get_little_endian_uint16(iopData, 22));
						tempObject->set_target_value(get_little_endian_uint16(iopData, 24));
						const std::uint8_t numberOfMacrosToFollow = iopData[26];
						iopData += 27;
						iopLength -= 27;

						retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse output arched bar graph object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::GraphicsContext:
				{
					// A version 4 and later VT accepts this object even if it does not support it (ISO 11783-6 4.6.28)
					auto tempObject = std::make_shared<GraphicsContext>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						if (iopData[31] <= static_cast<std::uint8_t>(GraphicsContext::Format::EightBitColour))
						{
							tempObject->set_id(decodedID);
							tempObject->set_width(get_little_endian_uint16(iopData, 3));
							tempObject->set_height(get_little_endian_uint16(iopData, 5));
							tempObject->set_viewport_x(static_cast<std::int16_t>(get_little_endian_uint16(iopData, 7)));
							tempObject->set_viewport_y(static_cast<std::int16_t>(get_little_endian_uint16(iopData, 9)));
							tempObject->set_canvas_width(get_little_endian_uint16(iopData, 11));
							tempObject->set_canvas_height(get_little_endian_uint16(iopData, 13));
							const std::uint32_t zoomBits = get_little_endian_uint32(iopData, 15);
							float zoom = 0.0f;
							std::memcpy(&zoom, &zoomBits, sizeof(zoom));
							tempObject->set_viewport_zoom(zoom);
							tempObject->set_graphics_cursor_x(static_cast<std::int16_t>(get_little_endian_uint16(iopData, 19)));
							tempObject->set_graphics_cursor_y(static_cast<std::int16_t>(get_little_endian_uint16(iopData, 21)));
							tempObject->set_foreground_colour(iopData[23]);
							tempObject->set_background_color(iopData[24]);
							tempObject->set_font_attributes(get_little_endian_uint16(iopData, 25));
							tempObject->set_line_attributes(get_little_endian_uint16(iopData, 27));
							tempObject->set_fill_attributes(get_little_endian_uint16(iopData, 29));
							tempObject->set_format(static_cast<GraphicsContext::Format>(iopData[31]));
							tempObject->set_options(iopData[32]);
							tempObject->set_transparency_colour(iopData[33]);
							iopData += 34;
							iopLength -= 34;
							retVal = add_or_replace_object(tempObject);
						}
						else
						{
							LOG_ERROR("[WS]: Invalid graphics context format: " + isobus::to_string(static_cast<int>(iopData[31])));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse graphics context object");
					}
				}
				break;

				case VirtualTerminalObjectType::Animation:
				{
					auto tempObject = std::make_shared<Animation>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_height(get_little_endian_uint16(iopData, 5));
						tempObject->set_refresh_interval(get_little_endian_uint16(iopData, 7));
						tempObject->set_value(iopData[9]);
						tempObject->set_enabled(0 != iopData[10]);
						tempObject->set_first_child_index(iopData[11]);
						tempObject->set_last_child_index(iopData[12]);
						tempObject->set_default_child_index(iopData[13]);
						tempObject->set_options(iopData[14]);

						const std::uint8_t numberOfItems = iopData[15];
						const std::uint8_t numberOfMacrosToFollow = iopData[16];
						iopData += 17;
						iopLength -= 17;

						if (iopLength >= (6U * numberOfItems))
						{
							for (std::uint_fast8_t i = 0; i < numberOfItems; i++)
							{
								tempObject->add_child(get_little_endian_uint16(iopData, 0), get_little_endian_int16(iopData, 2), get_little_endian_int16(iopData, 4));
								iopLength -= 6;
								iopData += 6;
							}
							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse children for animation object " + isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse animation object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::PictureGraphic:
				{
					auto tempObject = std::make_shared<PictureGraphic>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width(get_little_endian_uint16(iopData, 3));
						tempObject->set_actual_width(get_little_endian_uint16(iopData, 5));
						tempObject->set_actual_height(get_little_endian_uint16(iopData, 7));
						const std::uint32_t actualWidth = tempObject->get_actual_width();
						bool pixelDataParsed = false;

						if (0 != actualWidth)
						{
							tempObject->set_height(static_cast<std::uint16_t>(std::min<std::uint32_t>(tempObject->get_actual_height() * static_cast<std::uint32_t>(tempObject->get_width()) / actualWidth, std::numeric_limits<std::uint16_t>::max())));
						}

						if (iopData[9] <= static_cast<std::uint8_t>(PictureGraphic::Format::EightBitColour))
						{
							tempObject->set_format(static_cast<PictureGraphic::Format>(iopData[9]));
							tempObject->set_options(iopData[10]);
							tempObject->set_transparency_colour(iopData[11]);
							tempObject->set_number_of_bytes_in_raw_data(get_little_endian_uint32(iopData, 12));
							const std::uint8_t numberOfMacrosToFollow = iopData[16];
							iopData += 17;
							iopLength -= 17;
							std::uint64_t pixelsPerByte = 1;
							if (PictureGraphic::Format::Monochrome == tempObject->get_format())
							{
								pixelsPerByte = 8;
							}
							else if (PictureGraphic::Format::FourBitColour == tempObject->get_format())
							{
								pixelsPerByte = 2;
							}

							if (tempObject->get_option(PictureGraphic::Options::RunLengthEncoded))
							{
								if (0 != tempObject->get_number_of_bytes_in_raw_data() % 2)
								{
									LOG_ERROR("[WS]: Picture graphic has RLE but an odd number of data bytes. Object: " + isobus::to_string(static_cast<int>(decodedID)));
								}
								else if (iopLength < tempObject->get_number_of_bytes_in_raw_data())
								{
									LOG_ERROR("[WS]: Not enough IOP data to deserialize picture graphic's pixel data. Object: " + isobus::to_string(static_cast<int>(decodedID)));
								}
								else
								{
									pixelDataParsed = true;
									std::uint64_t runLengthTotal = 0;
									for (std::uint_fast32_t i = 0; i < tempObject->get_number_of_bytes_in_raw_data(); i += 2)
									{
										runLengthTotal += iopData[i];
									}
									tempObject->reserve_raw_data(runLengthTotal * pixelsPerByte);
									std::size_t lineAmountLeft = tempObject->get_actual_width();
									for (std::uint_fast32_t i = 0; i < (tempObject->get_number_of_bytes_in_raw_data() / 2); i++)
									{
										for (std::size_t j = 0; j < iopData[0]; j++)
										{
											switch (tempObject->get_format())
											{
												case PictureGraphic::Format::EightBitColour:
												{
													tempObject->add_raw_data(iopData[1]);
												}
												break;

												case PictureGraphic::Format::FourBitColour:
												{
													tempObject->add_raw_data(iopData[1] >> 4);
													lineAmountLeft--;

													if (lineAmountLeft > 0)
													{
														//Unused bits at the end of a line are ignored.
														tempObject->add_raw_data(get_masked_value(iopData[1], 0x0FU));
														lineAmountLeft--;

														if (0 == lineAmountLeft)
														{
															lineAmountLeft = tempObject->get_actual_width();
														}
													}
													else
													{
														lineAmountLeft = tempObject->get_actual_width();
													}
												}
												break;

												case PictureGraphic::Format::Monochrome:
												{
													for (std::uint_fast8_t k = 0; k < 8U; k++)
													{
														tempObject->add_raw_data(static_cast<std::uint8_t>(is_bit_set(iopData[1], get_bit_mask(7 - k))));
														lineAmountLeft--;

														if (0 == lineAmountLeft)
														{
															break;
														}
													}

													if (0 == lineAmountLeft)
													{
														lineAmountLeft = tempObject->get_actual_width();
													}
												}
												break;

												default:
													break;
											}
										}
										iopData += 2;
										iopLength -= 2;
									}
								}
							}
							else
							{
								if (iopLength >= tempObject->get_number_of_bytes_in_raw_data())
								{
									pixelDataParsed = true;
									tempObject->reserve_raw_data(tempObject->get_number_of_bytes_in_raw_data() * pixelsPerByte);

									switch (tempObject->get_format())
									{
										case PictureGraphic::Format::EightBitColour:
										{
											tempObject->set_raw_data(iopData, tempObject->get_number_of_bytes_in_raw_data());
											iopData += tempObject->get_number_of_bytes_in_raw_data();
											iopLength -= tempObject->get_number_of_bytes_in_raw_data();
										}
										break;

										case PictureGraphic::Format::FourBitColour:
										{
											std::size_t lineAmountLeft = tempObject->get_actual_width();

											for (std::uint_fast32_t i = 0; i < tempObject->get_number_of_bytes_in_raw_data(); i++)
											{
												tempObject->add_raw_data(iopData[0] >> 4);
												lineAmountLeft--;

												if (lineAmountLeft > 0)
												{
													tempObject->add_raw_data(get_masked_value(iopData[0], 0x0FU));
													lineAmountLeft--;

													if (0 == lineAmountLeft)
													{
														lineAmountLeft = tempObject->get_actual_width();
													}
												}
												else
												{
													lineAmountLeft = tempObject->get_actual_width();
												}
												iopData++;
												iopLength--;
											}
										}
										break;

										case PictureGraphic::Format::Monochrome:
										{
											std::size_t lineAmountLeft = tempObject->get_actual_width();

											for (std::uint_fast32_t i = 0; i < tempObject->get_number_of_bytes_in_raw_data(); i++)
											{
												for (std::uint_fast8_t j = 0; j < 8U; j++)
												{
													tempObject->add_raw_data(static_cast<std::uint8_t>(is_bit_set(iopData[0], get_bit_mask(7 - j))));
													lineAmountLeft--;

													if (0 == lineAmountLeft)
													{
														break;
													}
												}

												if (0 == lineAmountLeft)
												{
													lineAmountLeft = tempObject->get_actual_width();
												}
												iopData++;
												iopLength--;
											}
										}
										break;
									}
								}
								else
								{
									LOG_ERROR("[WS]: Not enough IOP data to deserialize picture graphic's pixel data. Object: " + isobus::to_string(static_cast<int>(decodedID)));
								}
							}

							if (pixelDataParsed)
							{
								retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
							}

							if (retVal && (tempObject->get_raw_data().size() < actualWidth * tempObject->get_actual_height()))
							{
								LOG_ERROR("[WS]: Picture graphic object has invalid dimensions compared to its data. Object: " + isobus::to_string(static_cast<int>(decodedID)));
								retVal = false;
							}
						}
						else
						{
							LOG_ERROR("[WS]: Picture graphic format is undefined for object " + isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse picture graphic object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::NumberVariable:
				{
					auto tempObject = std::make_shared<NumberVariable>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_value(get_little_endian_uint32(iopData, 3));
						iopLength -= 7;
						iopData += 7;
						retVal = true;
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse number variable object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::StringVariable:
				{
					auto tempObject = std::make_shared<StringVariable>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);

						const auto length = get_little_endian_uint16(iopData, 3);
						iopLength -= 5;
						iopData += 5;

						if (iopLength >= length)
						{
							std::string tempStringValue;
							tempStringValue.reserve(length);

							for (std::uint32_t i = 0; i < length; i++)
							{
								tempStringValue.push_back(static_cast<char>(iopData[0]));
								iopData++;
								iopLength--;
							}
							tempObject->set_value(tempStringValue);
							retVal = true;
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse string variable object raw data");
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse string variable object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::FontAttributes:
				{
					auto tempObject = std::make_shared<FontAttributes>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_colour(iopData[3]);
						tempObject->set_size(static_cast<FontAttributes::FontSize>(iopData[4]));

						if (FontAttributes::get_is_valid_type(iopData[5]))
						{
							tempObject->set_type(static_cast<FontAttributes::FontType>(iopData[5]));
							tempObject->set_style(iopData[6]);

							const std::uint8_t numberOfMacrosToFollow = iopData[7];
							iopData += 8;
							iopLength -= 8;

							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Proprietary and reserved fonts are not supported, and will likely never be supported.");
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse font attributes object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::LineAttributes:
				{
					auto tempObject = std::make_shared<LineAttributes>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_background_color(iopData[3]);
						tempObject->set_width(iopData[4]);
						tempObject->set_line_art_bit_pattern(get_little_endian_uint16(iopData, 5));

						const std::uint8_t numberOfMacrosToFollow = iopData[7];
						iopData += 8;
						iopLength -= 8;

						retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse line attributes object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::FillAttributes:
				{
					auto tempObject = std::make_shared<FillAttributes>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);

						if (iopData[3] <= static_cast<std::uint8_t>(FillAttributes::FillType::FillWithPatternGivenByFillPatternAttribute))
						{
							tempObject->set_type(static_cast<FillAttributes::FillType>(iopData[3]));
							tempObject->set_background_color(iopData[4]);
							tempObject->set_fill_pattern(get_little_endian_uint16(iopData, 5)); // Object ID for a picture graphic

							const std::uint8_t numberOfMacrosToFollow = iopData[7];
							iopData += 8;
							iopLength -= 8;

							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Fill attribute type is undefined for object " + isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse fill attributes object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::InputAttributes:
				{
					auto tempObject = std::make_shared<InputAttributes>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);

						if (iopData[3] <= static_cast<std::uint8_t>(InputAttributes::ValidationType::InvalidCharactersAreListed))
						{
							tempObject->set_validation_type(static_cast<InputAttributes::ValidationType>(get_masked_value(iopData[3], 0x01U)));
						}
						else
						{
							tempObject->set_validation_type(static_cast<InputAttributes::ValidationType>(get_masked_value(iopData[3], 0x01U)));
							LOG_WARNING("[WS]: Invalid input attributes validation type. Validation type must be < 2");
						}

						const std::uint8_t validationStringLength = iopData[4];
						iopData += 5;
						iopLength -= 5;

						if (iopLength > validationStringLength)
						{
							std::string tempValidationString;
							tempValidationString.reserve(validationStringLength);

							for (std::uint_fast16_t i = 0; i < validationStringLength; i++)
							{
								tempValidationString.push_back(static_cast<char>(iopData[i]));
							}
							iopData += validationStringLength;
							iopLength -= validationStringLength;

							tempObject->set_validation_string(tempValidationString);

							const std::uint8_t numberOfMacrosToFollow = iopData[0];
							iopData++;
							iopLength--;

							retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse input attributes validation string");
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse input attributes object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::ExtendedInputAttributes:
				{
					auto tempObject = std::make_shared<ExtendedInputAttributes>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);

						if (iopData[3] <= static_cast<std::uint8_t>(ExtendedInputAttributes::ValidationType::InvalidCharactersAreListed))
						{
							tempObject->set_validation_type(static_cast<ExtendedInputAttributes::ValidationType>(get_masked_value(iopData[3], 0x01U)));
						}
						else
						{
							tempObject->set_validation_type(static_cast<ExtendedInputAttributes::ValidationType>(get_masked_value(iopData[3], 0x01U)));
							LOG_WARNING("[WS]: Invalid extended input attributes validation type. Validation type must be < 2");
						}

						const std::uint8_t numberOfCodePlanesToFollow = iopData[4];
						iopData += 5;
						iopLength -= 5;
						retVal = true;

						// Each code plane is its number, the number of ranges, then first/last WideChar pairs (ISO 11783-6 B.14.6)
						for (std::uint_fast8_t i = 0; (i < numberOfCodePlanesToFollow) && retVal; i++)
						{
							if ((iopLength >= 2) && (iopLength >= (2U + (4U * iopData[1]))))
							{
								const std::uint8_t codePlaneNumber = iopData[0];
								const std::uint8_t numberOfCharacterRanges = iopData[1];
								const std::uint32_t codePlaneLength = 2U + (4U * numberOfCharacterRanges);

								if (0 == numberOfCharacterRanges)
								{
									LOG_WARNING("[WS]: Extended input attributes code plane %u lists no character ranges", codePlaneNumber);
								}

								for (std::uint_fast8_t j = 0; j < numberOfCharacterRanges; j++)
								{
									tempObject->add_character_range(codePlaneNumber,
									                                get_little_endian_uint16(iopData, 2U + (4U * j)),
									                                get_little_endian_uint16(iopData, 4U + (4U * j)));
								}
								iopData += codePlaneLength;
								iopLength -= codePlaneLength;
							}
							else
							{
								retVal = false;
							}
						}

						if (!retVal)
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse extended input attributes code planes");
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse extended input attributes object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::ColourMap:
				{
					auto tempObject = std::make_shared<ColourMap>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						auto numberOfIndexes = get_little_endian_uint16(iopData, 3);
						if (iopLength < 5U + numberOfIndexes)
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse colour map object %u", decodedID);
						}
						else if ((2 == numberOfIndexes) ||
						         (16 == numberOfIndexes) ||
						         (256 == numberOfIndexes))
						{
							tempObject->set_number_of_colour_indexes(numberOfIndexes);

							for (std::uint_fast16_t i = 0; i < numberOfIndexes; i++)
							{
								tempObject->set_colour_map_index(static_cast<std::uint8_t>(i), iopData[5 + i]);
							}

							iopData += 5 + tempObject->get_number_of_colour_indexes();
							iopLength -= 5 + tempObject->get_number_of_colour_indexes();

							retVal = true;
						}
						else
						{
							LOG_ERROR("[WS]: Colour map with invalid number of indexes: %d", numberOfIndexes);
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse colour map object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::ColourPalette:
				{
					auto tempObject = std::make_shared<ColourPalette>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						constexpr std::uint32_t BYTES_PER_COLOUR = 4;
						const std::uint16_t numberOfColours = get_little_endian_uint16(iopData, 4);
						const std::uint32_t objectLength = tempObject->get_minumum_object_length() + (BYTES_PER_COLOUR * numberOfColours);

						tempObject->set_id(decodedID);
						if (numberOfColours > ColourPalette::MAX_NUMBER_OF_COLOURS)
						{
							LOG_ERROR("[WS]: Colour palette object %u has %u colours, but can have at most 256", decodedID, numberOfColours);
						}
						else if (iopLength < objectLength)
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse colour palette object %u", decodedID);
						}
						else
						{
							std::vector<std::uint32_t> colours;
							colours.reserve(numberOfColours);
							for (std::uint32_t offset = tempObject->get_minumum_object_length(); offset < objectLength; offset += BYTES_PER_COLOUR)
							{
								// The bytes are in the order blue, green, red, alpha
								colours.push_back(static_cast<std::uint32_t>(iopData[offset]) |
								                  (static_cast<std::uint32_t>(iopData[offset + 1]) << 8) |
								                  (static_cast<std::uint32_t>(iopData[offset + 2]) << 16) |
								                  (static_cast<std::uint32_t>(iopData[offset + 3]) << 24));
							}
							retVal = tempObject->set_colours(std::move(colours));
							iopData += objectLength;
							iopLength -= objectLength;
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse colour palette object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::ObjectLabelRefrenceList:
				{
					constexpr std::uint32_t LABELLED_OBJECT_LENGTH = 7;
					auto tempObject = std::make_shared<ObjectLabelReferenceList>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						const std::uint16_t numberOfLabelledObjects = get_little_endian_uint16(iopData, 3);
						iopData += tempObject->get_minumum_object_length();
						iopLength -= tempObject->get_minumum_object_length();

						if (iopLength >= (LABELLED_OBJECT_LENGTH * numberOfLabelledObjects))
						{
							retVal = true;

							for (std::uint_fast16_t i = 0; (i < numberOfLabelledObjects) && retVal; i++)
							{
								const ObjectLabelReferenceList::ObjectLabel label(get_little_endian_uint16(iopData, 0),
								                                                  get_little_endian_uint16(iopData, 2),
								                                                  iopData[4],
								                                                  get_little_endian_uint16(iopData, 5));

								// B.21: an object labelled more than once rejects the pool
								if (!tempObject->add_label(label))
								{
									LOG_ERROR("[WS]: Object %u is labelled more than once in object label reference list %u", label.get_object_id(), decodedID);
									retVal = false;
								}
								iopData += LABELLED_OBJECT_LENGTH;
								iopLength -= LABELLED_OBJECT_LENGTH;
							}

							if (retVal)
							{
								retVal = add_or_replace_object(tempObject);
							}
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse object label reference list %u", decodedID);
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse object label reference list object");
					}
				}
				break;

				case VirtualTerminalObjectType::ObjectPointer:
				{
					auto tempObject = std::make_shared<ObjectPointer>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_value(get_little_endian_uint16(iopData, 3));
						iopLength -= 5;
						iopData += 5;
						retVal = true;
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse object pointer object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::ExternalObjectDefinition:
				{
					auto tempObject = std::make_shared<ExternalObjectDefinition>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_enabled(0 != (iopData[3] & 0x01));
						tempObject->set_name(get_little_endian_uint32(iopData, 4) | (static_cast<std::uint64_t>(get_little_endian_uint32(iopData, 8)) << 32));
						const std::uint8_t numberOfObjects = iopData[12];
						iopData += 13;
						iopLength -= 13;

						if (iopLength >= (2U * numberOfObjects))
						{
							for (std::uint_fast8_t i = 0; i < numberOfObjects; i++)
							{
								tempObject->add_object_id(get_little_endian_uint16(iopData, 0));
								iopData += 2;
								iopLength -= 2;
							}
							retVal = true;
						}
						else
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse the objects of external object definition " + isobus::to_string(static_cast<int>(decodedID)));
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse external object definition object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::ExternalReferenceNAME:
				{
					auto tempObject = std::make_shared<ExternalReferenceNAME>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_enabled(0 != (iopData[3] & 0x01));
						tempObject->set_name(get_little_endian_uint32(iopData, 4) | (static_cast<std::uint64_t>(get_little_endian_uint32(iopData, 8)) << 32));
						iopData += 12;
						iopLength -= 12;
						retVal = true;
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse external reference NAME object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::ExternalObjectPointer:
				{
					auto tempObject = std::make_shared<ExternalObjectPointer>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_default_object_id(get_little_endian_uint16(iopData, 3));
						tempObject->set_external_reference_name_id(get_little_endian_uint16(iopData, 5));
						tempObject->set_external_object_id(get_little_endian_uint16(iopData, 7));
						iopData += 9;
						iopLength -= 9;
						retVal = true;
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse external object pointer object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::Macro:
				{
					auto tempObject = std::make_shared<Macro>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);

						auto numberBytesToFollow = get_little_endian_uint16(iopData, 3);
						std::uint16_t numberBytesProcessed = 0;
						iopLength -= 5;
						iopData += 5;

						if (iopLength >= numberBytesToFollow)
						{
							retVal = true;

							while (numberBytesProcessed < numberBytesToFollow)
							{
								const int bytesLeft = numberBytesToFollow - numberBytesProcessed;
								int commandLength = 8;

								if (bytesLeft >= commandLength)
								{
									switch (static_cast<Macro::Command>(iopData[0]))
									{
										case Macro::Command::ChangeChildPosition:
										case Macro::Command::SelectActiveWorkingSet:
											commandLength = 9;
											break;
										case Macro::Command::GraphicsContextCommand:
											// Padded with 0xFF to 8 bytes if shorter
											switch (static_cast<VirtualTerminalBase::GraphicsContextSubCommandID>(iopData[3]))
											{
												case VirtualTerminalBase::GraphicsContextSubCommandID::DrawPolygon:
													commandLength = std::max(8, 5 + 4 * iopData[4]);
													break;
												case VirtualTerminalBase::GraphicsContextSubCommandID::DrawText:
													commandLength = std::max(8, 6 + iopData[5]);
													break;
												case VirtualTerminalBase::GraphicsContextSubCommandID::PanAndZoomViewport:
													commandLength = 12;
													break;
												default:
													break;
											}
											break;
										case Macro::Command::ChangeStringValue:
											commandLength = std::max(8, 5 + get_little_endian_uint16(iopData, 3));
											break;
										default:
											break;
									}
								}

								if (bytesLeft < commandLength)
								{
									LOG_ERROR("[WS]: Macro object %u cannot be parsed because a command is longer than the bytes left in the macro.", decodedID);
									retVal = false;
									break;
								}

								retVal = tempObject->add_command_packet(std::vector<std::uint8_t>(iopData, iopData + commandLength));
								iopLength -= commandLength;
								iopData += commandLength;
								numberBytesProcessed += commandLength;

								if (!retVal)
								{
									LOG_ERROR("[WS]: Macro object %u cannot be parsed because a command packet could not be added.", decodedID);
									break;
								}
							}

							if (retVal)
							{
								retVal = tempObject->get_are_command_packets_valid();

								if (!retVal)
								{
									LOG_ERROR("[WS]: Macro object %u contains malformed commands", decodedID);
								}
							}
						}
						else
						{
							LOG_ERROR("[WS]: Macro object %u cannot be parsed because there is not enough IOP data left", decodedID);
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse macro object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::AuxiliaryFunctionType1:
				{
					auto tempObject = std::make_shared<AuxiliaryFunctionType1>();

					LOG_WARNING("[WS]: Deserializing an Aux function type 1 object. This object is parsed and validated but NOT utilized by version 3 or later VTs in making Auxiliary Control Assignments.");

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_background_color(iopData[3]);

						if (iopData[4] <= 2)
						{
							tempObject->set_function_type(static_cast<AuxiliaryFunctionType1::FunctionType>(iopData[4]));

							const std::uint8_t numberOfObjectsToFollow = iopData[5];
							const auto numberOfBytesToFollow = static_cast<std::uint16_t>(numberOfObjectsToFollow * 6);
							iopData += 6;
							iopLength -= 6;

							if (iopLength >= numberOfBytesToFollow)
							{
								for (std::uint_fast8_t i = 0; i < numberOfObjectsToFollow; i++)
								{
									const auto objectID = get_little_endian_uint16(iopData, 0);
									const auto xPosition = get_little_endian_uint16(iopData, 2);
									const auto yPosition = get_little_endian_uint16(iopData, 4);

									tempObject->add_child(objectID, xPosition, yPosition);
									iopData += 6;
									iopLength -= 6;
								}
								retVal = true;
							}
							else
							{
								LOG_ERROR("[WS]: Not enough IOP data to parse auxiliary function type 1 object's children.");
							}
						}
						else
						{
							LOG_ERROR("[WS]: Auxiliary function type 1 object with ID %u has an invalid function type. The function type must be 2 or less.", decodedID);
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse auxiliary function type 1 object.");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::AuxiliaryInputType1:
				{
					auto tempObject = std::make_shared<AuxiliaryInputType1>();

					LOG_WARNING("[WS]: Deserializing an Aux input type 1 object. This object is parsed and validated but NOT utilized by version 3 or later VTs in making Auxiliary Control Assignments.");

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_background_color(iopData[3]);

						if (iopData[4] <= 2)
						{
							tempObject->set_function_type(static_cast<AuxiliaryInputType1::FunctionType>(iopData[4]));

							if (iopData[5] <= 250)
							{
								tempObject->set_input_id(iopData[5]);

								const std::uint8_t numberOfObjectsToFollow = iopData[6];
								const auto numberOfBytesToFollow = static_cast<std::uint16_t>(numberOfObjectsToFollow * 6);
								iopData += 7;
								iopLength -= 7;

								if (iopLength >= numberOfBytesToFollow)
								{
									for (std::uint_fast8_t i = 0; i < numberOfObjectsToFollow; i++)
									{
										const auto objectID = get_little_endian_uint16(iopData, 0);
										const auto xPosition = get_little_endian_uint16(iopData, 2);
										const auto yPosition = get_little_endian_uint16(iopData, 4);

										tempObject->add_child(objectID, xPosition, yPosition);
										iopData += 6;
										iopLength -= 6;
									}
									retVal = true;
								}
								else
								{
									LOG_ERROR("[WS]: Not enough IOP data to parse auxiliary function type 2 object's children.");
								}
							}
							else
							{
								LOG_ERROR("[WS]: Auxiliary input type 1 object %u has an invalid input ID. Input ID must be 250 or less, but was decoded as %u", decodedID, iopData[5]);
							}
						}
						else
						{
							LOG_ERROR("[WS]: Auxiliary input type 1 object %u has an invalid function type. Function type must be 2 or less.", decodedID);
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse auxiliary input type 1 object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::AuxiliaryFunctionType2:
				{
					auto tempObject = std::make_shared<AuxiliaryFunctionType2>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_background_color(iopData[3]);

						const auto functionType = get_masked_value(iopData[4], 0x1FU);

						if (functionType >= static_cast<std::uint8_t>(AuxiliaryFunctionType2::FunctionType::ReservedRangeStart))
						{
							LOG_ERROR("[WS]: Auxiliary function type 2 with object ID %u has a reserved function type.", decodedID);
						}
						else if (functionType == static_cast<std::uint8_t>(AuxiliaryFunctionType2::FunctionType::ReservedRangeEnd))
						{
							LOG_ERROR("[WS]: Auxiliary function type 2 with object ID %u is using the remove assignment command function type, which is not allowed.", decodedID);
						}
						else
						{
							tempObject->set_function_type(static_cast<AuxiliaryFunctionType2::FunctionType>(functionType));
							tempObject->set_function_attribute(AuxiliaryFunctionType2::CriticalControl, is_bit_set(iopData[4], 0x20U));
							tempObject->set_function_attribute(AuxiliaryFunctionType2::AssignmentRestriction, is_bit_set(iopData[4], 0x40U));
							tempObject->set_function_attribute(AuxiliaryFunctionType2::SingleAssignment, is_bit_set(iopData[4], 0x80U));

							const std::uint8_t numberOfObjectsToFollow = iopData[5];
							const auto numberOfBytesToFollow = static_cast<std::uint16_t>(numberOfObjectsToFollow * 6);
							iopData += 6;
							iopLength -= 6;

							if (iopLength >= numberOfBytesToFollow)
							{
								for (std::uint_fast8_t i = 0; i < numberOfObjectsToFollow; i++)
								{
									const auto objectID = get_little_endian_uint16(iopData, 0);
									const auto xPosition = get_little_endian_uint16(iopData, 2);
									const auto yPosition = get_little_endian_uint16(iopData, 4);

									tempObject->add_child(objectID, xPosition, yPosition);
									iopData += 6;
									iopLength -= 6;
								}
								retVal = true;
							}
							else
							{
								LOG_ERROR("[WS]: Not enough IOP data to parse auxiliary function type 2 object's children.");
							}
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse auxiliary function type 2 object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::AuxiliaryInputType2:
				{
					auto tempObject = std::make_shared<AuxiliaryInputType2>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_background_color(iopData[3]);

						const auto functionType = get_masked_value(iopData[4], 0x1FU);

						if (functionType >= static_cast<std::uint8_t>(AuxiliaryFunctionType2::FunctionType::ReservedRangeStart))
						{
							LOG_ERROR("[WS]: Auxiliary input type 2 with object ID %u has a reserved function type.", decodedID);
						}
						else if (functionType == static_cast<std::uint8_t>(AuxiliaryFunctionType2::FunctionType::ReservedRangeEnd))
						{
							LOG_ERROR("[WS]: Auxiliary input type 2 with object ID %u is using the remove assignment command function type, which is not allowed.", decodedID);
						}
						else
						{
							tempObject->set_function_type(static_cast<AuxiliaryFunctionType2::FunctionType>(functionType));
							tempObject->set_function_attribute(AuxiliaryInputType2::CriticalControl, is_bit_set(iopData[4], 0x20U));
							tempObject->set_function_attribute(AuxiliaryInputType2::SingleAssignment, is_bit_set(iopData[4], 0x80U));

							if (is_bit_set(iopData[4], 0x40U))
							{
								LOG_WARNING("[WS]: Auxiliary input type 2 with object ID %u is using the assignment restriction attribute, which is reserved and should be zero.", decodedID);
							}

							const std::uint8_t numberOfObjectsToFollow = iopData[5];
							const auto numberOfBytesToFollow = static_cast<std::uint16_t>(numberOfObjectsToFollow * 6);
							iopData += 6;
							iopLength -= 6;

							if (iopLength >= numberOfBytesToFollow)
							{
								for (std::uint_fast8_t i = 0; i < numberOfObjectsToFollow; i++)
								{
									const auto objectID = get_little_endian_uint16(iopData, 0);
									const auto xPosition = get_little_endian_uint16(iopData, 2);
									const auto yPosition = get_little_endian_uint16(iopData, 4);
									tempObject->add_child(objectID, xPosition, yPosition);
									iopData += 6;
									iopLength -= 6;
								}
								retVal = true;
							}
							else
							{
								LOG_ERROR("[WS]: Not enough IOP data to parse auxiliary input type 2 object's children.");
							}
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse auxiliary input type 2 object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::AuxiliaryControlDesignatorType2:
				{
					auto tempObject = std::make_shared<AuxiliaryControlDesignatorType2>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);

						if (iopData[3] <= 3)
						{
							tempObject->set_pointer_type(iopData[3]);
							tempObject->set_auxiliary_object_id(get_little_endian_uint16(iopData, 4));
							iopData += 6;
							iopLength -= 6;
							retVal = true;
						}
						else
						{
							LOG_ERROR("[WS]: Auxiliary control designator type 2 object %u has an invalid pointer type. Pointer type must be 3 or less.", decodedID);
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse auxiliary control designator type 2 object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::ScaledGraphic:
				{
					auto tempObject = std::make_shared<ScaledGraphicObject>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);
						tempObject->set_width((static_cast<std::uint16_t>(iopData[3]) | (static_cast<std::uint16_t>(iopData[4]) << 8)));
						tempObject->set_height((static_cast<std::uint16_t>(iopData[5]) | (static_cast<std::uint16_t>(iopData[6]) << 8)));
						tempObject->set_scale_type(iopData[7]);
						tempObject->set_options(iopData[8]);
						tempObject->set_graphic_id((static_cast<std::uint16_t>(iopData[9]) | (static_cast<std::uint16_t>(iopData[10]) << 8)));
						const std::uint8_t numberOfMacrosToFollow = iopData[11];
						iopData += 12;
						iopLength -= 12;

						// Next, parse macro list
						retVal = parse_object_macro_reference(tempObject, numberOfMacrosToFollow, iopData, iopLength);
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse scaled graphics object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::GraphicData:
				{
					auto tempObject = std::make_shared<GraphicDataObject>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						tempObject->set_id(decodedID);

						if (0 == iopData[3])
						{
							tempObject->set_format(static_cast<GraphicDataObject::Format>(iopData[3]));
							std::uint32_t graphicDataLength = get_little_endian_uint32(iopData, 4);
							iopLength -= 8;
							iopData += 8;

							if (iopLength >= graphicDataLength)
							{
								std::vector<std::uint8_t> graphicData(iopData, iopData + graphicDataLength);
								iopData += graphicDataLength;
								iopLength -= graphicDataLength;
								tempObject->set_raw_data(std::move(graphicData));
								retVal = true;
							}
							else
							{
								LOG_ERROR("[WS]: Not enough IOP data to parse graphic data object raw data");
							}
						}
						else
						{
							LOG_ERROR("[WS]: Graphic data object %u has an unsupported format type. Only format type 0 (PNG) is allowed.", decodedID);
						}
					}
					else
					{
						LOG_ERROR("[WS]: Not enough IOP data to parse graphic data object");
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
					}
				}
				break;

				case VirtualTerminalObjectType::WorkingSetSpecialControls:
				{
					auto tempObject = std::make_shared<WorkingSetSpecialControlsObject>();

					if (iopLength >= tempObject->get_minumum_object_length())
					{
						constexpr std::uint16_t minimumBytesToFollow = 5;
						constexpr std::uint8_t codeLength = 2;
						constexpr std::uint8_t languagePairLength = 2 * codeLength;
						const std::uint16_t numberOfBytesToFollow = get_little_endian_uint16(iopData, 3);
						const std::uint8_t numberOfLanguagePairs = iopData[9];
						const std::uint32_t languagePairsLength = static_cast<std::uint32_t>(numberOfLanguagePairs) * languagePairLength;
						const std::uint32_t objectLength = tempObject->get_minumum_object_length() - minimumBytesToFollow + numberOfBytesToFollow;

						tempObject->set_id(decodedID);
						tempObject->set_colour_map_object_id(get_little_endian_uint16(iopData, 5));
						tempObject->set_colour_palette_object_id(get_little_endian_uint16(iopData, 7));

						if (numberOfBytesToFollow < (minimumBytesToFollow + languagePairsLength))
						{
							LOG_ERROR("[WS]: Working set special controls object has too few bytes to follow.");
						}
						else if (iopLength < objectLength)
						{
							LOG_ERROR("[WS]: Not enough IOP data to parse working set special controls object %u", decodedID);
						}
						else
						{
							if (numberOfBytesToFollow > (minimumBytesToFollow + languagePairsLength))
							{
								LOG_WARNING("[WS]: Working set special controls object has %u extra bytes to follow. Skipping ahead.", numberOfBytesToFollow - minimumBytesToFollow - languagePairsLength);
							}

							std::vector<WorkingSetSpecialControlsObject::LanguageCountryCodePair> languageCountryCodePairs;
							const std::uint8_t *pairData = iopData + tempObject->get_minumum_object_length();

							for (std::uint_fast8_t i = 0; i < numberOfLanguagePairs; i++)
							{
								WorkingSetSpecialControlsObject::LanguageCountryCodePair pair;
								pair.languageCode.assign(pairData, pairData + codeLength);
								pair.countryCode.assign(pairData + codeLength, pairData + languagePairLength);
								languageCountryCodePairs.push_back(pair);
								pairData += languagePairLength;
							}
							tempObject->set_language_codes(std::move(languageCountryCodePairs));
							iopData += objectLength;
							iopLength -= objectLength;
							retVal = true;
						}
					}

					if (retVal)
					{
						retVal = add_or_replace_object(tempObject);
						// Iterate over all objects and ensure there are at most 1
						// of the working set special controls
						std::uint16_t numberOfWorkingSetSpecialControlsObjects = 0;
						for (const auto &objectPair : vtObjectTree)
						{
							if (objectPair.second->get_object_type() == VirtualTerminalObjectType::WorkingSetSpecialControls)
							{
								numberOfWorkingSetSpecialControlsObjects++;

								if (numberOfWorkingSetSpecialControlsObjects > 1)
								{
									LOG_ERROR("[WS]: Too many Working Set Special Controls Objects. Only 0 or 1 are allowed in ISO11783-6.");
									retVal = false;
									break;
								}
							}
						}
					}
				}
				break;

				default:
				{
					LOG_ERROR("[WS]: Unsupported Object (Type: %d)", decodedType);
				}
				break;
			}

			if (!retVal)
			{
				set_object_pool_faulting_object_id(decodedID);
			}
		}
		return retVal;
	}

	std::shared_ptr<VTObject> VirtualTerminalWorkingSetBase::get_object_by_id(std::uint16_t objectID)
	{
		const auto object = vtObjectTree.find(objectID);
		return (vtObjectTree.end() == object) ? nullptr : object->second;
	}

	std::shared_ptr<VTObject> VirtualTerminalWorkingSetBase::get_working_set_object()
	{
		return get_object_by_id(workingSetID);
	}

	bool VirtualTerminalWorkingSetBase::get_object_id_exists(std::uint16_t objectID)
	{
		bool retVal;

		if (vtObjectTree.find(objectID) == vtObjectTree.end())
		{
			retVal = false;
		}
		else
		{
			retVal = nullptr != vtObjectTree[objectID];
		}
		return retVal;
	}

	EventID VirtualTerminalWorkingSetBase::get_event_from_byte(std::uint8_t eventByte)
	{
		EventID retVal = EventID::Reserved;

		switch (eventByte)
		{
			case static_cast<std::uint8_t>(EventID::OnActivate):
			case static_cast<std::uint8_t>(EventID::OnDeactivate):
			case static_cast<std::uint8_t>(EventID::OnShow):
			case static_cast<std::uint8_t>(EventID::OnHide):
			case static_cast<std::uint8_t>(EventID::OnEnable):
			case static_cast<std::uint8_t>(EventID::OnDisable):
			case static_cast<std::uint8_t>(EventID::OnChangeActiveMask):
			case static_cast<std::uint8_t>(EventID::OnChangeSoftKeyMask):
			case static_cast<std::uint8_t>(EventID::OnChangeAttribute):
			case static_cast<std::uint8_t>(EventID::OnChangeBackgroundColour):
			case static_cast<std::uint8_t>(EventID::ChangeFontAttributes):
			case static_cast<std::uint8_t>(EventID::ChangeLineAttributes):
			case static_cast<std::uint8_t>(EventID::ChangeFillAttributes):
			case static_cast<std::uint8_t>(EventID::ChangeChildLocation):
			case static_cast<std::uint8_t>(EventID::OnChangeSize):
			case static_cast<std::uint8_t>(EventID::OnChangeValue):
			case static_cast<std::uint8_t>(EventID::OnChangePriority):
			case static_cast<std::uint8_t>(EventID::OnChangeEndpoint):
			case static_cast<std::uint8_t>(EventID::OnInputFieldSelection):
			case static_cast<std::uint8_t>(EventID::OnInputFieldDeselection):
			case static_cast<std::uint8_t>(EventID::OnESC):
			case static_cast<std::uint8_t>(EventID::OnEntryOfAValue):
			case static_cast<std::uint8_t>(EventID::OnEntryOfANewValue):
			case static_cast<std::uint8_t>(EventID::OnKeyPress):
			case static_cast<std::uint8_t>(EventID::OnKeyRelease):
			case static_cast<std::uint8_t>(EventID::OnChangeChildPosition):
			case static_cast<std::uint8_t>(EventID::OnPointingEventPress):
			case static_cast<std::uint8_t>(EventID::OnPointingEventRelease):
			{
				retVal = static_cast<EventID>(eventByte);
				break;
			}

			default:
			{
				break;
			}
		}
		return retVal;
	}

	bool VirtualTerminalWorkingSetBase::parse_iop_into_objects(std::uint8_t *iopData, std::uint32_t iopLength, std::uint32_t *objectsLength)
	{
		std::uint32_t remainingLength = iopLength;
		std::uint8_t *currentIopPointer = iopData;
		bool retVal = true;

		if (iopLength > 0)
		{
			// Padding is at most 7 bytes of 0xFF, and no object ID is 0xFFFF
			while ((remainingLength >= CAN_DATA_LENGTH) ||
			       ((remainingLength > 0) &&
			        !std::all_of(currentIopPointer, currentIopPointer + remainingLength, [](std::uint8_t dataByte) { return 0xFF == dataByte; })))
			{
				if (!parse_next_object(currentIopPointer, remainingLength))
				{
					LOG_ERROR("[WS]: Parsing object pool failed.");
					retVal = false;
					break;
				}
			}
		}
		else
		{
			retVal = false;
		}

		if (nullptr != objectsLength)
		{
			*objectsLength = iopLength - remainingLength;
		}
		return retVal;
	}

	void VirtualTerminalWorkingSetBase::set_object_pool_faulting_object_id(std::uint16_t value)
	{
		const std::lock_guard<std::mutex> lock(managedWorkingSetMutex);
		faultingObjectID = value;
		faultingParentObjectID = NULL_OBJECT_ID;
		isFaultingParentObjectIDSet = false;
	}

	void VirtualTerminalWorkingSetBase::set_object_pool_fault(std::uint16_t objectID, std::uint16_t parentObjectID)
	{
		const std::lock_guard<std::mutex> lock(managedWorkingSetMutex);
		faultingObjectID = objectID;
		faultingParentObjectID = parentObjectID;
		isFaultingParentObjectIDSet = true;
	}

	bool VirtualTerminalWorkingSetBase::parse_object_macro_reference(
	  std::shared_ptr<VTObject> object,
	  const std::uint8_t numberOfMacrosToFollow,
	  std::uint8_t *&iopData,
	  std::uint32_t &iopLength) const
	{
		if (iopLength < (numberOfMacrosToFollow * 2))
		{
			LOG_ERROR("[WS]: Not enough IOP data to parse working set macros for object " + isobus::to_string(object->get_id()));
			return false;
		}

		// A 16-bit reference takes two of the 2-byte groupings in the count
		std::uint_fast8_t i = 0;
		while (i < numberOfMacrosToFollow)
		{
			if (iopData[0] == static_cast<std::uint8_t>(EventID::UseExtendedMacroReference))
			{
				if (numberOfMacrosToFollow - i < 2)
				{
					LOG_ERROR("[WS]: Extended macro reference #%u for object %s needs two of its %u macro groupings", i, isobus::to_string(static_cast<int>(object->get_id())).c_str(), numberOfMacrosToFollow);
					return false;
				}

				auto macroID = static_cast<std::uint16_t>(static_cast<std::uint16_t>(iopData[1]) | (static_cast<std::uint16_t>(iopData[3]) << 8));
				auto eventID = get_event_from_byte(iopData[2]);
				if (EventID::Reserved != eventID)
				{
					object->add_macro({ eventID, macroID });
				}
				else
				{
					LOG_ERROR("[WS]: Macro with ID %u which is listed as part of object %u has an "
					          "invalid or unsupported event ID: %u",
					          macroID,
					          object->get_id(),
					          iopData[2]);
					return false;
				}
				iopLength -= 4;
				iopData += 4;
				i += 2;
			}
			else
			{
				if (EventID::Reserved != get_event_from_byte(iopData[0]))
				{
					object->add_macro({ get_event_from_byte(iopData[0]), iopData[1] });
				}
				else
				{
					LOG_ERROR("[WS]: Macro with ID %u which is listed as part of object %u has an "
					          "invalid or unsupported event ID: %u",
					          iopData[1],
					          object->get_id(),
					          iopData[0]);
					return false;
				}
				iopLength -= 2;
				iopData += 2;
				i++;
			}
		}
		return true;
	}
} // namespace isobus
#endif // !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
