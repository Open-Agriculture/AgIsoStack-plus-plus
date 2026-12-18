//================================================================================================
/// @file isobus_device_descriptor_object_pool_xml.cpp
///
/// @brief Implements the ISO XML export of a Task Controller DDOP.
/// @details This is a separate file from the rest of the DDOP, so that a program that only uploads
/// the binary DDOP doesn't link it. The export uses a C++ stream, and linking any stream brings in
/// the standard library's stream and locale code, which costs more than 100 KB on a microcontroller.
/// @author Adrian Del Grosso
///
/// @copyright 2023 The Open-Agriculture Developers
//================================================================================================
#include "isobus/isobus/isobus_device_descriptor_object_pool.hpp"

#include "isobus/isobus/can_constants.hpp"
#include "isobus/isobus/can_stack_logger.hpp"

#include <algorithm>
#include <cstdint>
#include <iomanip>
#include <iterator>
#include <limits>
#include <locale>
#include <set>
#include <sstream>
#include <string>

namespace isobus
{
	constexpr std::uint8_t NOT_AVAILABLE = 0xFF; ///< The value of a label byte that is not available
	constexpr std::uint8_t LARGEST_LABEL_VALUE = 0xFE; ///< The largest value that the schema allows in a label byte, except the reserved last one of the localization label
	constexpr std::uint8_t VERSION_3_PROPERTIES = static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::PropertiesBit::MemberOfDefaultSet) |
	  static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable); ///< The process data properties that version 3 of the task file schema knows
	constexpr std::uint16_t LARGEST_ELEMENT_NUMBER = 4095; ///< The largest device element number that the schema allows
	constexpr std::uint32_t DEVICE_ELEMENT_ID_STRIDE = 10000; ///< Leaves room for every element number between two devices

	/// @brief Returns the length of the well-formed UTF-8 sequence starting at an index of a string.
	/// @details The byte ranges are those of the Unicode Standard, table 3-7, which also rejects
	/// overlong forms and surrogates.
	/// @param[in] value The string to check
	/// @param[in] index The index of the first byte of the sequence
	/// @returns The number of bytes in the sequence (1-4), or 0 if the bytes are not well-formed UTF-8
	static std::size_t get_utf8_sequence_length(const std::string &value, std::size_t index)
	{
		const auto leadByte = static_cast<std::uint8_t>(value[index]);
		std::size_t retVal = 0;
		std::uint8_t minimumSecondByte = 0x80;
		std::uint8_t maximumSecondByte = 0xBF;

		if (leadByte < 0x80)
		{
			retVal = 1;
		}
		else if ((leadByte >= 0xC2) && (leadByte <= 0xDF))
		{
			retVal = 2;
		}
		else if ((leadByte >= 0xE0) && (leadByte <= 0xEF))
		{
			retVal = 3;
			if (0xE0 == leadByte)
			{
				minimumSecondByte = 0xA0;
			}
			else if (0xED == leadByte)
			{
				maximumSecondByte = 0x9F;
			}
		}
		else if ((leadByte >= 0xF0) && (leadByte <= 0xF4))
		{
			retVal = 4;
			if (0xF0 == leadByte)
			{
				minimumSecondByte = 0x90;
			}
			else if (0xF4 == leadByte)
			{
				maximumSecondByte = 0x8F;
			}
		}

		if (retVal > (value.size() - index))
		{
			retVal = 0;
		}

		for (std::size_t i = 1; i < retVal; i++)
		{
			const auto continuationByte = static_cast<std::uint8_t>(value[index + i]);
			const std::uint8_t minimum = (1 == i) ? minimumSecondByte : static_cast<std::uint8_t>(0x80);
			const std::uint8_t maximum = (1 == i) ? maximumSecondByte : static_cast<std::uint8_t>(0xBF);

			if ((continuationByte < minimum) || (continuationByte > maximum))
			{
				retVal = 0;
			}
		}
		return retVal;
	}

	/// @brief Converts a DDOP string into text that is safe to place inside an XML 1.0 attribute value.
	/// @details Binary DDOPs pad strings with NULs and can cut a designator in the middle of a UTF-8
	/// sequence, and XML 1.0 forbids NUL even as a character reference. So the string ends at its first NUL,
	/// markup characters are escaped, and bytes that are not well-formed UTF-8, control characters other than
	/// tab, line feed and carriage return, U+FFFE and U+FFFF are dropped. The text is cut to the 32 characters the schema allows.
	/// @param[in] value The string to convert
	/// @returns The escaped string
	static std::string to_xml_attribute_value(std::string value)
	{
		value = value.substr(0, value.find('\0'));
		std::string retVal;
		std::size_t index = 0;
		std::size_t characterCount = 0;

		while ((index < value.size()) && (characterCount < task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH))
		{
			const std::size_t sequenceLength = get_utf8_sequence_length(value, index);
			const std::size_t lengthBefore = retVal.size();

			if (1 == sequenceLength)
			{
				switch (value[index])
				{
					case '&':
						retVal += "&amp;";
						break;
					case '<':
						retVal += "&lt;";
						break;
					case '>':
						retVal += "&gt;";
						break;
					case '"':
						retVal += "&quot;";
						break;
					case '\'':
						retVal += "&apos;";
						break;
					// Escaped so that attribute value normalization doesn't turn them into spaces
					case '\t':
						retVal += "&#9;";
						break;
					case '\n':
						retVal += "&#10;";
						break;
					case '\r':
						retVal += "&#13;";
						break;
					default:
						if (value[index] >= ' ')
						{
							retVal += value[index];
						}
						break;
				}
			}
			else if (3 == sequenceLength)
			{
				const bool isNonCharacter = ((0xEF == static_cast<std::uint8_t>(value[index])) &&
				                             (0xBF == static_cast<std::uint8_t>(value[index + 1])) &&
				                             (0xBE <= static_cast<std::uint8_t>(value[index + 2])));

				if (!isNonCharacter)
				{
					retVal.append(value, index, sequenceLength);
				}
			}
			else if (0 != sequenceLength)
			{
				retVal.append(value, index, sequenceLength);
			}
			index += ((0 == sequenceLength) ? 1 : sequenceLength);
			if (retVal.size() > lengthBefore)
			{
				characterCount++;
			}
		}
		return retVal;
	}

	/// @brief Converts a scale to the shortest decimal text that reads back as the same float
	/// @details The text has no exponent, because xs:decimal does not allow one. More digits than needed could put it outside the
	/// schema's range: the float nearest to the smallest scale, 0.000000001, is slightly smaller than that.
	/// @param[in] scale The scale to convert
	/// @returns The scale as text
	static std::string to_xml_decimal(float scale)
	{
		constexpr int MAX_DECIMALS = 9 + std::numeric_limits<float>::max_digits10; // The smallest scale starts at the 9th decimal
		std::string retVal;
		float readBack = 0.0f;
		int decimals = 0;

		do
		{
			std::stringstream stream;
			stream.imbue(std::locale::classic());
			stream << std::fixed << std::setprecision(decimals) << scale;
			retVal = stream.str();
			stream >> readBack;
			decimals++;
		} while ((readBack != scale) && (decimals <= MAX_DECIMALS));
		return retVal;
	}

	bool DeviceDescriptorObjectPool::generate_task_data_iso_xml(std::string &resultantString,
	                                                            const std::string &managementSoftwareManufacturer,
	                                                            const std::string &managementSoftwareVersion)
	{
		bool retVal = false;
		std::uint16_t parentObjectID = NULL_OBJECT_ID;
		std::uint16_t faultyObjectID = NULL_OBJECT_ID;
		bool unknownObjectReference = false;
		std::string xml;

		if (!validate(parentObjectID, faultyObjectID, unknownObjectReference))
		{
			LOG_ERROR("[DDOP]: Your DDOP is not valid. Check the [DDOP] errors above.");
		}
		else if (generate_device_iso_xml(xml, 1))
		{
			xml = std::string(R"(<?xml version="1.0" encoding="UTF-8"?>)") + "\n" +
			  R"(<ISO11783_TaskData VersionMajor="3" VersionMinor="3" ManagementSoftwareManufacturer=")" + to_xml_attribute_value(managementSoftwareManufacturer) +
			  R"(" ManagementSoftwareVersion=")" + to_xml_attribute_value(managementSoftwareVersion) +
			  R"(" DataTransferOrigin="1">)" + "\n" +
			  xml + "</ISO11783_TaskData>\n";
			retVal = true;
			LOG_DEBUG("[DDOP]: Generated ISO XML DDOP data OK");
		}
		resultantString = xml;
		return retVal;
	}

	bool DeviceDescriptorObjectPool::generate_device_iso_xml(std::string &resultantString, std::uint16_t deviceNumber)
	{
		bool retVal = false;
		const auto deviceObject = get_object_by_id(0);

		resultantString.clear();

		if ((nullptr == deviceObject) || (task_controller_object::ObjectTypes::Device != deviceObject->get_object_type()))
		{
			LOG_ERROR("[DDOP]: The pool has no device object, so it can't be exported to ISO XML.");
		}
		else if (0 == deviceNumber)
		{
			LOG_ERROR("[DDOP]: Device number 0 is reserved, so the pool can't be exported to ISO XML.");
		}
		else
		{
			std::ostringstream xmlOutput;
			// Before copyfmt, which also copies the locale, so that the format restored after each number is classic too
			xmlOutput.imbue(std::locale::classic());
			std::ios initialStreamFormat(nullptr);
			initialStreamFormat.copyfmt(xmlOutput);

			auto rootDevice = std::static_pointer_cast<task_controller_object::DeviceObject>(deviceObject);
			xmlOutput << "<DVC A=\"DVC-" << deviceNumber;
			xmlOutput << "\" B=\"" << to_xml_attribute_value(rootDevice->get_designator());
			xmlOutput << "\" C=\"" << to_xml_attribute_value(rootDevice->get_software_version());
			xmlOutput << "\" D=\"" << std::uppercase << std::hex << std::setfill('0') << std::setw(16) << static_cast<unsigned long long int>(rootDevice->get_iso_name());
			xmlOutput.copyfmt(initialStreamFormat);
			xmlOutput << "\" E=\"" << to_xml_attribute_value(rootDevice->get_serial_number());
			xmlOutput << "\" F=\"";

			auto lStructureLabel = rootDevice->get_structure_label();
			lStructureLabel.resize(task_controller_object::DeviceObject::MAX_STRUCTURE_AND_LOCALIZATION_LABEL_LENGTH, ' ');
			std::replace(lStructureLabel.begin(), lStructureLabel.end(), static_cast<char>(NOT_AVAILABLE), static_cast<char>(LARGEST_LABEL_VALUE));
			for (std::uint8_t j = 0; j < 7; j++)
			{
				auto structureByte = static_cast<std::uint8_t>(lStructureLabel.at(6 - j));
				xmlOutput << std::uppercase << std::hex << std::setfill('0') << std::setw(2) << static_cast<unsigned int>(structureByte);
			}

			xmlOutput << "\" G=\"";

			auto localizationLabel = rootDevice->get_localization_label();
			// The schema takes 0xFF (not available) only in the reserved last byte
			std::replace(localizationLabel.begin(), std::prev(localizationLabel.end()), NOT_AVAILABLE, LARGEST_LABEL_VALUE);
			for (std::uint_fast8_t j = 0; j < 7; j++)
			{
				xmlOutput << std::uppercase << std::hex << std::setfill('0') << std::setw(2) << static_cast<unsigned int>(localizationLabel.at(6 - j));
			}
			xmlOutput.copyfmt(initialStreamFormat);
			xmlOutput << "\">" << std::endl;

			bool areElementNumbersValid = true;
			std::set<std::uint16_t> elementNumbers;

			for (std::size_t j = 0; j < this->size(); j++)
			{
				auto currentSubObject = get_object_by_index(static_cast<std::uint16_t>(j));

				if ((nullptr != currentSubObject) &&
				    (task_controller_object::ObjectTypes::DeviceElement == currentSubObject->get_object_type()))
				{
					auto deviceElement = std::static_pointer_cast<task_controller_object::DeviceElementObject>(currentSubObject);
					const std::uint16_t elementNumber = deviceElement->get_element_number();

					if (elementNumber > LARGEST_ELEMENT_NUMBER)
					{
						LOG_ERROR("[DDOP]: Element number %u is above %u, so the pool can't be exported to ISO XML.", static_cast<unsigned int>(elementNumber), static_cast<unsigned int>(LARGEST_ELEMENT_NUMBER));
						areElementNumbersValid = false;
					}
					else if (!elementNumbers.insert(elementNumber).second)
					{
						LOG_ERROR("[DDOP]: Element number %u is used more than once, so the pool can't be exported to ISO XML.", static_cast<unsigned int>(elementNumber));
						areElementNumbersValid = false;
					}

					xmlOutput << "\t<DET A=\"DET-" << (static_cast<std::uint32_t>(deviceNumber) * DEVICE_ELEMENT_ID_STRIDE + elementNumber);
					xmlOutput << "\" B=\"" << static_cast<int>(deviceElement->get_object_id());
					xmlOutput << "\" C=\"" << static_cast<int>(deviceElement->get_type());
					xmlOutput << "\" D=\"" << to_xml_attribute_value(deviceElement->get_designator());
					xmlOutput << "\" E=\"" << elementNumber;
					xmlOutput << "\" F=\"" << static_cast<int>(deviceElement->get_parent_object());

					if (deviceElement->get_number_child_objects() > 0)
					{
						xmlOutput << "\">" << std::endl;

						for (std::uint16_t k = 0; k < deviceElement->get_number_child_objects(); k++)
						{
							xmlOutput << "\t\t<DOR A=\"" << static_cast<int>(deviceElement->get_child_object_id(k)) << "\"/>" << std::endl;
						}
						xmlOutput << "\t</DET>" << std::endl;
					}
					else
					{
						xmlOutput << "\"/>" << std::endl;
					}
				}
			}

			for (std::size_t j = 0; j < this->size(); j++)
			{
				auto currentSubObject = get_object_by_index(static_cast<std::uint16_t>(j));

				if ((nullptr != currentSubObject) &&
				    (task_controller_object::ObjectTypes::DeviceProcessData == currentSubObject->get_object_type()))
				{
					auto deviceProcessData = std::static_pointer_cast<task_controller_object::DeviceProcessDataObject>(currentSubObject);

					xmlOutput << "\t<DPD A=\"" << static_cast<int>(deviceProcessData->get_object_id());
					xmlOutput << "\" B=\"" << std::uppercase << std::hex << std::setfill('0') << std::setw(4) << static_cast<int>(deviceProcessData->get_ddi());
					xmlOutput.copyfmt(initialStreamFormat);
					xmlOutput << "\" C=\"" << static_cast<int>(deviceProcessData->get_properties_bitfield() & VERSION_3_PROPERTIES);
					xmlOutput << "\" D=\"" << static_cast<int>(deviceProcessData->get_trigger_methods_bitfield());
					xmlOutput << "\" E=\"" << to_xml_attribute_value(deviceProcessData->get_designator());
					if (0xFFFF != deviceProcessData->get_device_value_presentation_object_id())
					{
						xmlOutput << "\" F=\"" << static_cast<int>(deviceProcessData->get_device_value_presentation_object_id());
					}
					xmlOutput << "\"/>" << std::endl;
				}
			}

			for (std::size_t j = 0; j < this->size(); j++)
			{
				auto currentSubObject = get_object_by_index(static_cast<std::uint16_t>(j));

				if ((nullptr != currentSubObject) &&
				    (task_controller_object::ObjectTypes::DeviceProperty == currentSubObject->get_object_type()))
				{
					auto deviceProperty = std::static_pointer_cast<task_controller_object::DevicePropertyObject>(currentSubObject);

					xmlOutput << "\t<DPT A=\"" << static_cast<int>(deviceProperty->get_object_id());
					xmlOutput << "\" B=\"" << std::uppercase << std::hex << std::setfill('0') << std::setw(4) << static_cast<int>(deviceProperty->get_ddi());
					xmlOutput.copyfmt(initialStreamFormat);
					xmlOutput << "\" C=\"" << static_cast<int>(deviceProperty->get_value());
					xmlOutput << "\" D=\"" << to_xml_attribute_value(deviceProperty->get_designator());
					if (0xFFFF != deviceProperty->get_device_value_presentation_object_id())
					{
						xmlOutput << "\" E=\"" << static_cast<int>(deviceProperty->get_device_value_presentation_object_id());
					}
					xmlOutput << "\"/>" << std::endl;
				}
			}

			for (std::size_t j = 0; j < this->size(); j++)
			{
				auto currentSubObject = get_object_by_index(static_cast<std::uint16_t>(j));

				if ((nullptr != currentSubObject) &&
				    (task_controller_object::ObjectTypes::DeviceValuePresentation == currentSubObject->get_object_type()))
				{
					auto deviceValuePresentation = std::static_pointer_cast<task_controller_object::DeviceValuePresentationObject>(currentSubObject);

					xmlOutput << "\t<DVP A=\"" << static_cast<int>(deviceValuePresentation->get_object_id());
					xmlOutput << "\" B=\"" << static_cast<int>(deviceValuePresentation->get_offset());
					xmlOutput << "\" C=\"" << to_xml_decimal(deviceValuePresentation->get_scale());
					xmlOutput << "\" D=\"" << static_cast<int>(deviceValuePresentation->get_number_of_decimals());
					xmlOutput << "\" E=\"" << to_xml_attribute_value(deviceValuePresentation->get_designator());
					xmlOutput << "\"/>" << std::endl;
				}
			}

			xmlOutput << "</DVC>" << std::endl;
			if (areElementNumbersValid)
			{
				resultantString = xmlOutput.str();
				retVal = true;
			}
		}
		return retVal;
	}
} // namespace isobus
