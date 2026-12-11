//================================================================================================
/// @file isobus_device_descriptor_object_pool.cpp
///
/// @brief Implements an interface for creating a Task Controller DDOP.
/// @author Adrian Del Grosso
///
/// @copyright 2023 The Open-Agriculture Developers
//================================================================================================
#include "isobus/isobus/isobus_device_descriptor_object_pool.hpp"

#include "isobus/isobus/can_constants.hpp"
#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/utility/platform_endianness.hpp"
#include "isobus/utility/to_string.hpp"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <iterator>

namespace isobus
{
	constexpr std::uint16_t MAX_DEVICE_ELEMENT_NUMBER = 4095; ///< ISO 11783-10 Table A.2
	constexpr std::uint8_t MAX_PROCESS_DATA_PROPERTIES = 7; ///< ISO 11783-10 Table A.3
	constexpr std::uint8_t MAX_PROCESS_DATA_TRIGGER_METHODS = 31; ///< ISO 11783-10 Table A.3
	constexpr std::uint8_t MAX_NUMBER_OF_DECIMALS = 7; ///< ISO 11783-10 Table A.5
	constexpr float MIN_SCALE = 1e-9f; ///< ISO 11783-10 Table A.5
	constexpr float MAX_SCALE = 1e8f; ///< ISO 11783-10 Table A.5
	constexpr std::uint8_t UTF8_CONTINUATION_MASK = 0xC0; ///< Masks the two leading bits of a UTF-8 byte
	constexpr std::uint8_t UTF8_CONTINUATION_PREFIX = 0x80; ///< Leading bits of a UTF-8 continuation byte
	constexpr std::uint8_t UTF8_CONTINUATION_MAX = 0xBF; ///< Largest UTF-8 continuation byte

	/// @brief Counts the UTF-8 characters in a string by skipping continuation bytes
	/// @param[in] text The string to count
	/// @returns The number of characters in the string
	static std::size_t count_utf8_characters(const std::string &text)
	{
		std::size_t retVal = 0;

		for (const char currentByte : text)
		{
			if (UTF8_CONTINUATION_PREFIX != (static_cast<std::uint8_t>(currentByte) & UTF8_CONTINUATION_MASK))
			{
				retVal++;
			}
		}
		return retVal;
	}

	/// @brief Shortens a string to at most a number of bytes without cutting a UTF-8 character in half
	/// @param[in] text The string to shorten
	/// @param[in] maxBytes The maximum number of bytes in the result
	/// @returns The shortened string
	static std::string truncate_utf8(const std::string &text, std::size_t maxBytes)
	{
		std::size_t length = std::min(text.size(), maxBytes);

		while ((length > 0) &&
		       (length < text.size()) &&
		       (UTF8_CONTINUATION_PREFIX == (static_cast<std::uint8_t>(text[length]) & UTF8_CONTINUATION_MASK)))
		{
			length--;
		}
		return text.substr(0, length);
	}

	/// @brief Checks a designator, software version or serial number against the byte limit and the 32 character limit
	/// @param[in] text The string to check
	/// @param[in] maxBytes The maximum number of bytes allowed
	/// @returns true if the string is within both limits
	static bool is_text_length_valid(const std::string &text, std::size_t maxBytes)
	{
		return (text.size() <= maxBytes) &&
		  (count_utf8_characters(text) <= task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH);
	}

	/// @brief Checks that a string is well-formed UTF-8 without a byte order mark
	/// @details Overlong forms, surrogates, code points above U+10FFFF and truncated sequences are rejected.
	/// @param[in] text The string to check
	/// @returns true if the string is well-formed UTF-8 and does not start with EF BB BF
	static bool is_well_formed_utf8(const std::string &text)
	{
		bool retVal = (0 != text.compare(0, 3, "\xEF\xBB\xBF"));
		std::size_t index = 0;

		while (retVal && (index < text.size()))
		{
			const auto lead = static_cast<std::uint8_t>(text[index]);
			std::size_t continuationCount = 0;
			std::uint8_t firstMin = UTF8_CONTINUATION_PREFIX;
			std::uint8_t firstMax = UTF8_CONTINUATION_MAX;

			if (lead <= 0x7F)
			{
				continuationCount = 0;
			}
			else if ((lead >= 0xC2) && (lead <= 0xDF))
			{
				continuationCount = 1;
			}
			else if ((lead >= 0xE0) && (lead <= 0xEF))
			{
				continuationCount = 2;
				if (0xE0 == lead)
				{
					firstMin = 0xA0;
				}
				else if (0xED == lead)
				{
					firstMax = 0x9F;
				}
			}
			else if ((lead >= 0xF0) && (lead <= 0xF4))
			{
				continuationCount = 3;
				if (0xF0 == lead)
				{
					firstMin = 0x90;
				}
				else if (0xF4 == lead)
				{
					firstMax = 0x8F;
				}
			}
			else
			{
				retVal = false;
			}

			if (retVal && ((index + continuationCount) >= text.size()))
			{
				retVal = false;
			}

			for (std::size_t i = 1; retVal && (i <= continuationCount); i++)
			{
				const auto continuation = static_cast<std::uint8_t>(text[index + i]);
				const std::uint8_t minimum = (1 == i) ? firstMin : UTF8_CONTINUATION_PREFIX;
				const std::uint8_t maximum = (1 == i) ? firstMax : UTF8_CONTINUATION_MAX;

				retVal = (continuation >= minimum) && (continuation <= maximum);
			}
			index += continuationCount + 1;
		}
		return retVal;
	}

	DeviceDescriptorObjectPool::DeviceDescriptorObjectPool(std::uint8_t taskControllerServerVersion)
	{
		set_task_controller_compatibility_level(taskControllerServerVersion);
	}

	bool DeviceDescriptorObjectPool::add_device(std::string deviceDesignator,
	                                            std::string deviceSoftwareVersion,
	                                            std::string deviceSerialNumber,
	                                            std::string deviceStructureLabel,
	                                            std::array<std::uint8_t, task_controller_object::DeviceObject::MAX_STRUCTURE_AND_LOCALIZATION_LABEL_LENGTH> deviceLocalizationLabel,
	                                            std::vector<std::uint8_t> deviceExtendedStructureLabel,
	                                            std::uint64_t clientIsoNAME)
	{
		bool retVal = true;

		for (const auto &currentObject : objectList)
		{
			if (task_controller_object::ObjectTypes::Device == currentObject->get_object_type())
			{
				retVal = false;
				break;
			}
		}

		if (retVal)
		{
			if ((taskControllerCompatibilityLevel < MAX_TC_VERSION_SUPPORTED) &&
			    (deviceDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH))
			{
				LOG_WARNING("[DDOP]: Device designator " +
				            deviceDesignator +
				            " is greater than the max byte length of 32. Value will be truncated.");
				deviceDesignator = truncate_utf8(deviceDesignator, task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH);
			}
			else if ((taskControllerCompatibilityLevel == MAX_TC_VERSION_SUPPORTED) &&
			         (deviceDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LENGTH))
			{
				LOG_WARNING("[DDOP]: Device designator " +
				            deviceDesignator +
				            " is greater than the max byte length of 128. Value will be truncated.");
				deviceDesignator = truncate_utf8(deviceDesignator, task_controller_object::Object::MAX_DESIGNATOR_LENGTH);
			}
			else if ((taskControllerCompatibilityLevel == MAX_TC_VERSION_SUPPORTED) &&
			         (deviceDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH))
			{
				LOG_INFO("[DDOP]: Device designator " +
				         deviceDesignator +
				         " byte length is greater than the max character count of 32. " +
				         "This is only acceptable if you have 32 or fewer UTF-8 characters!" +
				         " Please verify your DDOP configuration meets this requirement.");
			}

			if ((taskControllerCompatibilityLevel < MAX_TC_VERSION_SUPPORTED) &&
			    (deviceSerialNumber.size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH))
			{
				LOG_WARNING("[DDOP]: Device serial number " +
				            deviceSerialNumber +
				            " is greater than the max byte length of 32. Value will be truncated.");
				deviceSerialNumber = truncate_utf8(deviceSerialNumber, task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH);
			}
			else if ((taskControllerCompatibilityLevel == MAX_TC_VERSION_SUPPORTED) &&
			         (deviceSerialNumber.size() > task_controller_object::Object::MAX_DESIGNATOR_LENGTH))
			{
				LOG_WARNING("[DDOP]: Device serial number " +
				            deviceSerialNumber +
				            " is greater than the max byte length of 128. Value will be truncated.");
				deviceSerialNumber = truncate_utf8(deviceSerialNumber, task_controller_object::Object::MAX_DESIGNATOR_LENGTH);
			}
			else if ((taskControllerCompatibilityLevel == MAX_TC_VERSION_SUPPORTED) &&
			         (deviceSerialNumber.size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH))
			{
				LOG_INFO("[DDOP]: Device serial number " +
				         deviceSerialNumber +
				         " byte length is greater than the max character count of 32. " +
				         "This is only acceptable if you have 32 or fewer UTF-8 characters!" +
				         " Please verify your DDOP configuration meets this requirement.");
			}

			if (deviceStructureLabel.size() > task_controller_object::DeviceObject::MAX_STRUCTURE_AND_LOCALIZATION_LABEL_LENGTH)
			{
				LOG_WARNING("[DDOP]: Device structure label " +
				            deviceStructureLabel +
				            " is greater than the max length of 7. Value will be truncated.");
				deviceStructureLabel.resize(task_controller_object::DeviceObject::MAX_STRUCTURE_AND_LOCALIZATION_LABEL_LENGTH);
			}
			if (deviceExtendedStructureLabel.size() > task_controller_object::DeviceObject::MAX_EXTENDED_STRUCTURE_LABEL_LENGTH)
			{
				LOG_WARNING("[DDOP]: Device extended structure label is greater than the max length of 32. Value will be truncated.");
				deviceExtendedStructureLabel.resize(task_controller_object::DeviceObject::MAX_EXTENDED_STRUCTURE_LABEL_LENGTH);
			}

			if (0xFF != deviceLocalizationLabel[6])
			{
				LOG_WARNING("[DDOP]: Device localization label byte 7 is reserved and must be 0xFF. It has been set to 0xFF.");
				deviceLocalizationLabel[6] = 0xFF;
			}
			objectList.emplace_back(new task_controller_object::DeviceObject(deviceDesignator,
			                                                                 deviceSoftwareVersion,
			                                                                 deviceSerialNumber,
			                                                                 deviceStructureLabel,
			                                                                 deviceLocalizationLabel,
			                                                                 deviceExtendedStructureLabel,
			                                                                 clientIsoNAME,
			                                                                 (taskControllerCompatibilityLevel >= 4)));
		}
		else
		{
			LOG_ERROR("[DDOP]: Cannot add more than 1 Device object to a DDOP.");
		}
		return retVal;
	}

	bool DeviceDescriptorObjectPool::add_device_element(std::string deviceElementDesignator,
	                                                    std::uint16_t deviceElementNumber,
	                                                    std::uint16_t parentObjectID,
	                                                    task_controller_object::DeviceElementObject::Type deviceElementType,
	                                                    std::uint16_t uniqueID)
	{
		bool retVal = check_object_id_unique(uniqueID);

		if (retVal)
		{
			if ((taskControllerCompatibilityLevel < MAX_TC_VERSION_SUPPORTED) &&
			    (deviceElementDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH))
			{
				LOG_WARNING("[DDOP]: Device element designator " +
				            deviceElementDesignator +
				            " is greater than the max length of 32. Value will be truncated.");
				deviceElementDesignator = truncate_utf8(deviceElementDesignator, task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH);
			}
			if ((taskControllerCompatibilityLevel == MAX_TC_VERSION_SUPPORTED) &&
			    (deviceElementDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LENGTH))
			{
				LOG_WARNING("[DDOP]: Device element designator " +
				            deviceElementDesignator +
				            " is greater than the max length of 128. Value will be truncated.");
				deviceElementDesignator = truncate_utf8(deviceElementDesignator, task_controller_object::Object::MAX_DESIGNATOR_LENGTH);
			}

			objectList.emplace_back(new task_controller_object::DeviceElementObject(deviceElementDesignator,
			                                                                        deviceElementNumber,
			                                                                        parentObjectID,
			                                                                        deviceElementType,
			                                                                        uniqueID));
		}
		else
		{
			LOG_ERROR("[DDOP]: Device element ID " +
			          isobus::to_string(static_cast<int>(uniqueID)) +
			          " is not unique. Object will not be added to the DDOP.");
		}
		return retVal;
	}

	bool DeviceDescriptorObjectPool::add_device_process_data(std::string processDataDesignator,
	                                                         std::uint16_t processDataDDI,
	                                                         std::uint16_t deviceValuePresentationObjectID,
	                                                         std::uint8_t processDataProperties,
	                                                         std::uint8_t processDataTriggerMethods,
	                                                         std::uint16_t uniqueID)
	{
		bool retVal = check_object_id_unique(uniqueID);

		if (retVal)
		{
			if ((processDataProperties & 0x02) && (processDataProperties & 0x04))
			{
				LOG_WARNING("[DDOP]: Process data object " +
				            isobus::to_string(static_cast<int>(uniqueID)) +
				            " has mutually exclusive options 'settable' and 'control source' set.");
			}

			if ((taskControllerCompatibilityLevel < MAX_TC_VERSION_SUPPORTED) &&
			    (processDataDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH))
			{
				LOG_WARNING("[DDOP]: Device process data designator " +
				            processDataDesignator +
				            " is greater than the max byte length of 32. Value will be truncated.");
				processDataDesignator = truncate_utf8(processDataDesignator, task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH);
			}
			else if ((taskControllerCompatibilityLevel == MAX_TC_VERSION_SUPPORTED) &&
			         (processDataDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LENGTH))
			{
				LOG_WARNING("[DDOP]: Device process data designator " +
				            processDataDesignator +
				            " is greater than the max byte length of 128. Value will be truncated.");
				processDataDesignator = truncate_utf8(processDataDesignator, task_controller_object::Object::MAX_DESIGNATOR_LENGTH);
			}
			else if ((taskControllerCompatibilityLevel == MAX_TC_VERSION_SUPPORTED) &&
			         (processDataDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH))
			{
				LOG_INFO("[DDOP]: Device process data designator " +
				         processDataDesignator +
				         " byte length is greater than the max character count of 32. " +
				         "This is only acceptable if you have 32 or fewer UTF-8 characters!" +
				         " Please verify your DDOP configuration meets this requirement.");
			}

			objectList.emplace_back(new task_controller_object::DeviceProcessDataObject(processDataDesignator,
			                                                                            processDataDDI,
			                                                                            deviceValuePresentationObjectID,
			                                                                            processDataProperties,
			                                                                            processDataTriggerMethods,
			                                                                            uniqueID));
		}
		else
		{
			LOG_ERROR("[DDOP]: Device process data ID " +
			          isobus::to_string(static_cast<int>(uniqueID)) +
			          " is not unique. Object will not be added to the DDOP.");
		}
		return retVal;
	}

	bool DeviceDescriptorObjectPool::add_device_property(std::string propertyDesignator,
	                                                     std::int32_t propertyValue,
	                                                     std::uint16_t propertyDDI,
	                                                     std::uint16_t valuePresentationObject,
	                                                     std::uint16_t uniqueID)
	{
		bool retVal = check_object_id_unique(uniqueID);

		if (retVal)
		{
			if ((taskControllerCompatibilityLevel < MAX_TC_VERSION_SUPPORTED) &&
			    (propertyDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH))
			{
				LOG_WARNING("[DDOP]: Device property designator " +
				            propertyDesignator +
				            " is greater than the max byte length of 32. Value will be truncated.");
				propertyDesignator = truncate_utf8(propertyDesignator, task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH);
			}
			else if ((taskControllerCompatibilityLevel == MAX_TC_VERSION_SUPPORTED) &&
			         (propertyDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LENGTH))
			{
				LOG_WARNING("[DDOP]: Device property designator " +
				            propertyDesignator +
				            " is greater than the max byte length of 128. Value will be truncated.");
				propertyDesignator = truncate_utf8(propertyDesignator, task_controller_object::Object::MAX_DESIGNATOR_LENGTH);
			}
			else if ((taskControllerCompatibilityLevel == MAX_TC_VERSION_SUPPORTED) &&
			         (propertyDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH))
			{
				LOG_INFO("[DDOP]: Device property designator " +
				         propertyDesignator +
				         " byte length is greater than the max character count of 32. " +
				         "This is only acceptable if you have 32 or fewer UTF-8 characters!" +
				         " Please verify your DDOP configuration meets this requirement.");
			}

			objectList.emplace_back(new task_controller_object::DevicePropertyObject(propertyDesignator,
			                                                                         propertyValue,
			                                                                         propertyDDI,
			                                                                         valuePresentationObject,
			                                                                         uniqueID));
		}
		else
		{
			LOG_ERROR("[DDOP]: Device property ID " +
			          isobus::to_string(static_cast<int>(uniqueID)) +
			          " is not unique. Object will not be added to the DDOP.");
		}
		return retVal;
	}

	bool DeviceDescriptorObjectPool::add_device_value_presentation(std::string unitDesignator,
	                                                               std::int32_t offsetValue,
	                                                               float scaleFactor,
	                                                               std::uint8_t numberDecimals,
	                                                               std::uint16_t uniqueID)
	{
		bool retVal = check_object_id_unique(uniqueID);

		if (retVal)
		{
			if ((taskControllerCompatibilityLevel < MAX_TC_VERSION_SUPPORTED) &&
			    (unitDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH))
			{
				LOG_WARNING("[DDOP]: Device value presentation unit designator " +
				            unitDesignator +
				            " is greater than the max byte length of 32. Value will be truncated.");
				unitDesignator = truncate_utf8(unitDesignator, task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH);
			}
			else if ((taskControllerCompatibilityLevel == MAX_TC_VERSION_SUPPORTED) &&
			         (unitDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LENGTH))
			{
				LOG_WARNING("[DDOP]: Device value presentation unit designator " +
				            unitDesignator +
				            " is greater than the max byte length of 128. Value will be truncated.");
				unitDesignator = truncate_utf8(unitDesignator, task_controller_object::Object::MAX_DESIGNATOR_LENGTH);
			}
			else if ((taskControllerCompatibilityLevel == MAX_TC_VERSION_SUPPORTED) &&
			         (unitDesignator.size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH))
			{
				LOG_INFO("[DDOP]: Device value presentation unit designator " +
				         unitDesignator +
				         " byte length is greater than the max character count of 32. " +
				         "This is only acceptable if you have 32 or fewer UTF-8 characters!" +
				         " Please verify your DDOP configuration meets this requirement.");
			}

			objectList.emplace_back(new task_controller_object::DeviceValuePresentationObject(unitDesignator,
			                                                                                  offsetValue,
			                                                                                  scaleFactor,
			                                                                                  numberDecimals,
			                                                                                  uniqueID));
		}
		else
		{
			LOG_ERROR("[DDOP]: Device value presentation object ID " +
			          isobus::to_string(static_cast<int>(uniqueID)) +
			          " is not unique. Object will not be added to the DDOP.");
		}
		return retVal;
	}

	bool DeviceDescriptorObjectPool::remove_objects_with_type(task_controller_object::ObjectTypes objectType)
	{
		return remove_where([objectType](const task_controller_object::Object &object) { return object.get_object_type() == objectType; });
	}

	bool DeviceDescriptorObjectPool::remove_object_with_id(std::uint16_t objectID)
	{
		return remove_where([objectID](const task_controller_object::Object &object) { return object.get_object_id() == objectID; });
	}

	bool DeviceDescriptorObjectPool::remove_where(std::function<bool(const task_controller_object::Object &)> predicate)
	{
		bool retVal = false;

		for (auto it = objectList.begin(); it != objectList.end();)
		{
			if (predicate(*(*it)))
			{
				it = objectList.erase(it);
				retVal = true;
			}
			else
			{
				++it;
			}
		}
		return retVal;
	}

	bool DeviceDescriptorObjectPool::deserialize_binary_object_pool(std::vector<std::uint8_t> &binaryPool, NAME clientNAME)
	{
		return deserialize_binary_object_pool(binaryPool.data(), static_cast<std::uint32_t>(binaryPool.size()), clientNAME);
	}

	bool DeviceDescriptorObjectPool::deserialize_binary_object_pool(const std::uint8_t *binaryPool, std::uint32_t binaryPoolSizeBytes, NAME clientNAME)
	{
		bool retVal = true;

		if ((nullptr != binaryPool) && (0 != binaryPoolSizeBytes))
		{
			LOG_DEBUG("[DDOP]: Attempting to deserialize a binary object pool with size %u.", binaryPoolSizeBytes);

			// Iterate over the DDOP and convert to objects.
			// Using the size to track how much is left to process.
			while (0 != binaryPoolSizeBytes)
			{
				// Verify there's enough data to read the XML namespace
				if (binaryPoolSizeBytes > 3)
				{
					std::string xmlNameSpace;
					xmlNameSpace.push_back(static_cast<char>(binaryPool[0]));
					xmlNameSpace.push_back(static_cast<char>(binaryPool[1]));
					xmlNameSpace.push_back(static_cast<char>(binaryPool[2]));

					if ("DVC" == xmlNameSpace)
					{
						// Process a Device Object
						std::uint8_t numberDesignatorBytes = 0; // Labelled "N" in 11783-10 table A.1
						std::uint8_t numberSoftwareVersionBytes = 0; // Labelled "M" in 11783-10 table A.1
						std::uint8_t numberDeviceSerialNumberBytes = 0; // Labelled "O" in 11783-10 table A.1
						std::uint8_t numberExtendedStructureLabelBytes = 0; // Version 4+ only

						if ((binaryPoolSizeBytes >= 6) &&
						    (binaryPool[5] < 128))
						{
							numberDesignatorBytes = binaryPool[5];
						}
						else
						{
							LOG_ERROR("[DDOP]: Binary device object designator has invalid length.");
							retVal = false;
						}

						if ((binaryPoolSizeBytes >= static_cast<std::uint32_t>(7 + numberDesignatorBytes)) &&
						    (binaryPool[6 + numberDesignatorBytes] < 128))
						{
							numberSoftwareVersionBytes = binaryPool[6 + numberDesignatorBytes];
						}
						else
						{
							LOG_ERROR("[DDOP]: Binary device object software version has invalid length.");
							retVal = false;
						}

						if ((binaryPoolSizeBytes >= static_cast<std::uint32_t>(16 + numberDesignatorBytes + numberSoftwareVersionBytes)) &&
						    (binaryPool[15 + numberDesignatorBytes + numberSoftwareVersionBytes] < 128))
						{
							numberDeviceSerialNumberBytes = binaryPool[15 + numberDesignatorBytes + numberSoftwareVersionBytes];
						}
						else
						{
							LOG_ERROR("[DDOP]: Binary device object serial number has invalid length.");
							retVal = false;
						}

						if (taskControllerCompatibilityLevel >= 4)
						{
							if ((binaryPoolSizeBytes >= static_cast<std::uint32_t>(31 + numberDeviceSerialNumberBytes + numberDesignatorBytes + numberSoftwareVersionBytes)) &&
							    (binaryPool[30 + numberDeviceSerialNumberBytes + numberDesignatorBytes + numberSoftwareVersionBytes] <= 32))
							{
								numberExtendedStructureLabelBytes = binaryPool[30 + numberDeviceSerialNumberBytes + numberDesignatorBytes + numberSoftwareVersionBytes];
							}
							else
							{
								LOG_ERROR("[DDOP]: Binary device object with version 4 contains invalid extended structure label length.");
								retVal = false;
							}
						}

						std::uint32_t expectedSize = (31 + numberDeviceSerialNumberBytes + numberDesignatorBytes + numberSoftwareVersionBytes + numberExtendedStructureLabelBytes);

						if (taskControllerCompatibilityLevel < 4)
						{
							expectedSize--; // One byte less due to no extended structure label length
						}

						if ((binaryPoolSizeBytes >= expectedSize) && retVal)
						{
							std::string deviceDesignator;
							std::string deviceSoftwareVersion;
							std::string deviceSerialNumber;
							std::string deviceStructureLabel;
							std::array<std::uint8_t, 7> localizationLabel;
							std::vector<std::uint8_t> extendedStructureLabel;
							std::uint64_t ddopClientNAME = 0;

							for (std::uint16_t i = 0; i < numberDesignatorBytes; i++)
							{
								deviceDesignator.push_back(binaryPool[6 + i]);
							}

							for (std::uint16_t i = 0; i < numberSoftwareVersionBytes; i++)
							{
								deviceSoftwareVersion.push_back(binaryPool[7 + numberDesignatorBytes + i]);
							}

							for (std::uint8_t i = 0; i < 8; i++)
							{
								std::uint64_t currentNameByte = binaryPool[7 + numberDesignatorBytes + numberSoftwareVersionBytes + i];
								ddopClientNAME |= (currentNameByte << (8 * i));
							}

							if ((0 != clientNAME.get_full_name()) && (ddopClientNAME != clientNAME.get_full_name()))
							{
								LOG_ERROR("[DDOP]: Failed adding deserialized device object. DDOP NAME doesn't match client's actual NAME.");
								retVal = false;
							}
							else if (0 == clientNAME.get_full_name())
							{
								clientNAME.set_full_name(ddopClientNAME);
							}

							for (std::uint16_t i = 0; i < numberDeviceSerialNumberBytes; i++)
							{
								deviceSerialNumber.push_back(binaryPool[16 + numberDesignatorBytes + numberSoftwareVersionBytes + i]);
							}

							for (std::uint16_t i = 0; i < 7; i++)
							{
								deviceStructureLabel.push_back(binaryPool[16 + numberDeviceSerialNumberBytes + numberDesignatorBytes + numberSoftwareVersionBytes + i]);
							}

							for (std::uint16_t i = 0; i < 7; i++)
							{
								localizationLabel.at(i) = (binaryPool[23 + numberDeviceSerialNumberBytes + numberDesignatorBytes + numberSoftwareVersionBytes + i]);
							}

							for (std::uint16_t i = 0; i < numberExtendedStructureLabelBytes; i++)
							{
								extendedStructureLabel.push_back(binaryPool[31 + numberDeviceSerialNumberBytes + numberDesignatorBytes + numberSoftwareVersionBytes + i]);
							}

							remove_objects_with_type(task_controller_object::ObjectTypes::Device); // Make sure the previous device object is removed
							if (add_device(deviceDesignator, deviceSoftwareVersion, deviceSerialNumber, deviceStructureLabel, localizationLabel, extendedStructureLabel, clientNAME.get_full_name()))
							{
								binaryPoolSizeBytes -= expectedSize;
								binaryPool += expectedSize;
							}
							else
							{
								LOG_ERROR("[DDOP]: Failed adding deserialized device object. DDOP schema is not valid.");
								retVal = false;
							}
						}
						else
						{
							LOG_ERROR("[DDOP]: Not enough binary DDOP data left to parse device object. DDOP schema is not valid");
							retVal = false;
						}
					}
					else if ("DET" == xmlNameSpace)
					{
						// Process a device element object
						std::uint8_t numberDesignatorBytes = 0;
						std::uint8_t numberOfObjectIDs = 0;

						if (binaryPoolSizeBytes >= 7)
						{
							numberDesignatorBytes = binaryPool[6];
						}
						else
						{
							LOG_ERROR("[DDOP]: Binary device element object has invalid length.");
							retVal = false;
						}

						if (binaryPoolSizeBytes >= static_cast<std::uint32_t>(12 + numberDesignatorBytes))
						{
							numberOfObjectIDs = binaryPool[11 + numberDesignatorBytes];
						}
						else
						{
							LOG_ERROR("[DDOP]: Binary device element object has invalid length to process referenced object IDs.");
							retVal = false;
						}

						if (retVal && (binaryPool[5] > static_cast<std::uint8_t>(task_controller_object::DeviceElementObject::Type::NavigationReference)))
						{
							LOG_ERROR("[DDOP]: Binary device element object has invalid element type.");
							retVal = false;
						}

						std::uint32_t expectedSize = (13 + (2 * numberOfObjectIDs) + numberDesignatorBytes);

						if ((binaryPoolSizeBytes >= expectedSize) && retVal)
						{
							std::string deviceElementDesignator;
							auto parentObject = static_cast<std::uint16_t>(static_cast<std::uint16_t>(binaryPool[9 + numberDesignatorBytes]) | (static_cast<std::uint16_t>(binaryPool[10 + numberDesignatorBytes]) << 8));
							auto uniqueID = static_cast<std::uint16_t>(static_cast<std::uint16_t>(binaryPool[3]) | (static_cast<std::uint16_t>(binaryPool[4]) << 8));
							auto elementNumber = static_cast<std::uint16_t>(static_cast<std::uint16_t>(binaryPool[7 + numberDesignatorBytes]) | (static_cast<std::uint16_t>(binaryPool[8 + numberDesignatorBytes]) << 8));
							auto type = static_cast<task_controller_object::DeviceElementObject::Type>(binaryPool[5]);

							for (std::uint16_t i = 0; i < numberDesignatorBytes; i++)
							{
								deviceElementDesignator.push_back(binaryPool[7 + i]);
							}

							remove_object_with_id(uniqueID); // Make sure the previous device element object is removed
							if (add_device_element(deviceElementDesignator, elementNumber, parentObject, type, uniqueID))
							{
								auto DETObject = std::static_pointer_cast<task_controller_object::DeviceElementObject>(get_object_by_id(uniqueID));

								if (nullptr != DETObject)
								{
									for (std::uint8_t i = 0; i < numberOfObjectIDs; i++)
									{
										std::uint16_t childID = static_cast<std::uint16_t>(static_cast<std::uint16_t>(binaryPool[13 + (2 * i) + numberDesignatorBytes]) | (static_cast<std::uint16_t>(binaryPool[14 + (2 * i) + numberDesignatorBytes]) << 8));
										DETObject->add_reference_to_child_object(childID);
									}
								}

								binaryPoolSizeBytes -= expectedSize;
								binaryPool += expectedSize;
							}
							else
							{
								LOG_ERROR("[DDOP]: Failed adding deserialized device element object. DDOP schema is not valid.");
								retVal = false;
							}
						}
						else
						{
							LOG_ERROR("[DDOP]: Not enough binary DDOP data left to parse device element object. DDOP schema is not valid");
							retVal = false;
						}
					}
					else if ("DPD" == xmlNameSpace)
					{
						// Process a device process data object
						std::uint8_t numberDesignatorBytes = 0;

						if ((binaryPoolSizeBytes >= 10) &&
						    (binaryPool[9] < 128))
						{
							numberDesignatorBytes = binaryPool[9];
						}
						else
						{
							LOG_ERROR("[DDOP]: Binary device process data object has invalid length.");
							retVal = false;
						}

						std::uint32_t expectedSize = (12 + numberDesignatorBytes);

						if ((binaryPoolSizeBytes >= expectedSize) && retVal)
						{
							std::string processDataDesignator;
							auto DDI = static_cast<std::uint16_t>(static_cast<std::uint16_t>(binaryPool[5]) | (static_cast<std::uint16_t>(binaryPool[6]) << 8));
							auto uniqueID = static_cast<std::uint16_t>(static_cast<std::uint16_t>(binaryPool[3]) | (static_cast<std::uint16_t>(binaryPool[4]) << 8));
							auto presentationObjectID = static_cast<std::uint16_t>(static_cast<std::uint16_t>(binaryPool[10 + numberDesignatorBytes]) | (static_cast<std::uint16_t>(binaryPool[11 + numberDesignatorBytes]) << 8));

							for (std::uint16_t i = 0; i < numberDesignatorBytes; i++)
							{
								processDataDesignator.push_back(binaryPool[10 + i]);
							}

							remove_object_with_id(uniqueID); // Make sure the previous device process data object is removed
							if (add_device_process_data(processDataDesignator, DDI, presentationObjectID, binaryPool[7], binaryPool[8], uniqueID))
							{
								binaryPoolSizeBytes -= expectedSize;
								binaryPool += expectedSize;
							}
							else
							{
								LOG_ERROR("[DDOP]: Failed adding deserialized device process data object. DDOP schema is not valid.");
								retVal = false;
							}
						}
						else
						{
							LOG_ERROR("[DDOP]: Not enough binary DDOP data left to parse device process data object. DDOP schema is not valid");
							retVal = false;
						}
					}
					else if ("DPT" == xmlNameSpace)
					{
						std::uint8_t numberDesignatorBytes = 0;

						if ((binaryPoolSizeBytes >= 12) &&
						    (binaryPool[11] < 128))
						{
							numberDesignatorBytes = binaryPool[11];
						}
						else
						{
							LOG_ERROR("[DDOP]: Binary device property object has invalid length.");
							retVal = false;
						}

						std::uint32_t expectedSize = (14 + numberDesignatorBytes);

						if ((binaryPoolSizeBytes >= expectedSize) && retVal)
						{
							std::string designator;
							std::int32_t propertyValue = static_cast<std::int32_t>(binaryPool[7]) |
							  (static_cast<std::int32_t>(binaryPool[8]) << 8) |
							  (static_cast<std::int32_t>(binaryPool[9]) << 16) |
							  (static_cast<std::int32_t>(binaryPool[10]) << 24);
							auto DDI = static_cast<std::uint16_t>(static_cast<std::uint16_t>(binaryPool[5]) | (static_cast<std::uint16_t>(binaryPool[6]) << 8));
							auto uniqueID = static_cast<std::uint16_t>(static_cast<std::uint16_t>(binaryPool[3]) | (static_cast<std::uint16_t>(binaryPool[4]) << 8));
							auto presentationObjectID = static_cast<std::uint16_t>(static_cast<std::uint16_t>(binaryPool[12 + numberDesignatorBytes]) | (static_cast<std::uint16_t>(binaryPool[13 + numberDesignatorBytes]) << 8));

							for (std::uint16_t i = 0; i < numberDesignatorBytes; i++)
							{
								designator.push_back(binaryPool[12 + i]);
							}

							remove_object_with_id(uniqueID); // Make sure the previous device property object is removed
							if (add_device_property(designator, propertyValue, DDI, presentationObjectID, uniqueID))
							{
								binaryPoolSizeBytes -= expectedSize;
								binaryPool += expectedSize;
							}
							else
							{
								LOG_ERROR("[DDOP]: Failed adding deserialized device property object. DDOP schema is not valid.");
								retVal = false;
							}
						}
						else
						{
							LOG_ERROR("[DDOP]: Not enough binary DDOP data left to parse device property object. DDOP schema is not valid");
							retVal = false;
						}
					}
					else if ("DVP" == xmlNameSpace)
					{
						std::uint8_t numberDesignatorBytes = 0;

						if ((binaryPoolSizeBytes >= 15) &&
						    (binaryPool[14] < 128))
						{
							numberDesignatorBytes = binaryPool[14];
						}
						else
						{
							LOG_ERROR("[DDOP]: Binary device value presentation object has invalid length.");
							retVal = false;
						}

						std::uint32_t expectedSize = (15 + numberDesignatorBytes);

						if ((binaryPoolSizeBytes >= expectedSize) && retVal)
						{
							std::string designator;
							std::int32_t offset = static_cast<std::int32_t>(binaryPool[5]) |
							  (static_cast<std::int32_t>(binaryPool[6]) << 8) |
							  (static_cast<std::int32_t>(binaryPool[7]) << 16) |
							  (static_cast<std::int32_t>(binaryPool[8]) << 24);
							std::array<std::uint8_t, sizeof(float)> scaleBytes = {
								binaryPool[9],
								binaryPool[10],
								binaryPool[11],
								binaryPool[12],
							};
							float scale = 0.0f;
							std::uint16_t uniqueID = static_cast<std::uint16_t>(static_cast<std::uint16_t>(binaryPool[3]) | (static_cast<std::uint16_t>(binaryPool[4]) << 8));

							if (is_big_endian())
							{
								std::reverse(scaleBytes.begin(), scaleBytes.end());
							}

							memcpy(&scale, scaleBytes.data(), sizeof(float));

							for (std::uint16_t i = 0; i < numberDesignatorBytes; i++)
							{
								designator.push_back(binaryPool[15 + i]);
							}

							remove_object_with_id(uniqueID); // Make sure the previous device value presentation object is removed
							if (add_device_value_presentation(designator, offset, scale, binaryPool[13], uniqueID))
							{
								binaryPoolSizeBytes -= expectedSize;
								binaryPool += expectedSize;
							}
							else
							{
								LOG_ERROR("[DDOP]: Failed adding deserialized device value presentation object. DDOP schema is not valid.");
								retVal = false;
							}
						}
						else
						{
							LOG_ERROR("[DDOP]: Not enough binary DDOP data left to parse device value presentation object. DDOP schema is not valid");
							retVal = false;
						}
					}
					else
					{
						LOG_ERROR("[DDOP]: Cannot process an unknown XML namespace from binary DDOP. DDOP schema is invalid.");
						retVal = false;
					}
				}
				else
				{
					retVal = false;
				}

				if (!retVal)
				{
					LOG_ERROR("[DDOP]: Binary DDOP deserialization aborted.");
					break;
				}
			}
		}
		else
		{
			retVal = false;
			LOG_ERROR("[DDOP]: Cannot deserialize a DDOP with zero length.");
		}
		return retVal;
	}

	bool DeviceDescriptorObjectPool::validate(std::uint16_t &parentObjectID, std::uint16_t &faultyObjectID, bool &unknownObjectReference)
	{
		bool retVal = true;
		std::uint16_t deviceTypeElementCount = 0;
		const std::size_t maxLength = (taskControllerCompatibilityLevel < MAX_TC_VERSION_SUPPORTED) ? task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH : task_controller_object::Object::MAX_DESIGNATOR_LENGTH;

		parentObjectID = NULL_OBJECT_ID;
		faultyObjectID = NULL_OBJECT_ID;
		unknownObjectReference = false;

		const auto fail = [&](std::uint16_t parent, std::uint16_t faulty, bool unknown) {
			faultyObjectID = faulty;
			parentObjectID = parent;
			unknownObjectReference = unknown;
			retVal = false;
		};

		const auto deviceObject = get_object_by_id(0);
		if ((nullptr == deviceObject) || (task_controller_object::ObjectTypes::Device != deviceObject->get_object_type()))
		{
			LOG_ERROR("[DDOP]: The pool has no device object with ID 0.");
			fail(NULL_OBJECT_ID, 0, true);
		}

		for (auto it = objectList.begin(); retVal && (objectList.end() != it); ++it)
		{
			const auto &currentObject = *it;
			const std::uint16_t currentObjectID = currentObject->get_object_id();

			if (NULL_OBJECT_ID == currentObjectID)
			{
				LOG_ERROR("[DDOP]: Object ID %u is reserved.", currentObjectID);
				fail(NULL_OBJECT_ID, currentObjectID, false);
			}
			else if (std::any_of(std::next(it), objectList.end(), [currentObjectID](const std::shared_ptr<task_controller_object::Object> &otherObject) {
				         return currentObjectID == otherObject->get_object_id();
			         }))
			{
				LOG_ERROR("[DDOP]: Object ID %u is used by more than one object.", currentObjectID);
				fail(NULL_OBJECT_ID, currentObjectID, false);
			}
			else
			{
				switch (currentObject->get_object_type())
				{
					case task_controller_object::ObjectTypes::Device:
					{
						const auto *currentDevice = static_cast<const task_controller_object::DeviceObject *>(currentObject.get());

						if (!is_text_length_valid(currentDevice->get_designator(), maxLength) ||
						    !is_text_length_valid(currentDevice->get_software_version(), maxLength) ||
						    !is_text_length_valid(currentDevice->get_serial_number(), maxLength))
						{
							LOG_ERROR("[DDOP]: The device object has a designator, software version or serial number longer than 32 characters or %u bytes.", static_cast<unsigned>(maxLength));
							fail(NULL_OBJECT_ID, currentObjectID, false);
						}
						else if ((taskControllerCompatibilityLevel >= MAX_TC_VERSION_SUPPORTED) &&
						         (currentDevice->get_extended_structure_label().size() > task_controller_object::DeviceObject::MAX_EXTENDED_STRUCTURE_LABEL_LENGTH))
						{
							LOG_ERROR("[DDOP]: The device object has an extended structure label longer than %u bytes.", static_cast<unsigned>(task_controller_object::DeviceObject::MAX_EXTENDED_STRUCTURE_LABEL_LENGTH));
							fail(NULL_OBJECT_ID, currentObjectID, false);
						}
					}
					break;

					case task_controller_object::ObjectTypes::DeviceElement:
					{
						auto currentDeviceElement = static_cast<task_controller_object::DeviceElementObject *>(currentObject.get());
						const std::uint16_t elementParentID = currentDeviceElement->get_parent_object();

						if ((currentDeviceElement->get_type() < task_controller_object::DeviceElementObject::Type::Device) ||
						    (currentDeviceElement->get_type() > task_controller_object::DeviceElementObject::Type::NavigationReference))
						{
							LOG_ERROR("[DDOP]: Object %u has an invalid device element type.", currentObjectID);
							fail(elementParentID, currentObjectID, false);
						}
						else if (currentDeviceElement->get_element_number() > MAX_DEVICE_ELEMENT_NUMBER)
						{
							LOG_ERROR("[DDOP]: Object %u has an element number above %u.", currentObjectID, MAX_DEVICE_ELEMENT_NUMBER);
							fail(elementParentID, currentObjectID, false);
						}
						else if (!is_text_length_valid(currentDeviceElement->get_designator(), maxLength))
						{
							LOG_ERROR("[DDOP]: Object %u has a designator longer than 32 characters or %u bytes.", currentObjectID, static_cast<unsigned>(maxLength));
							fail(elementParentID, currentObjectID, false);
						}
						else if (task_controller_object::DeviceElementObject::Type::Device == currentDeviceElement->get_type())
						{
							deviceTypeElementCount++;
							if ((deviceTypeElementCount > 1) || (0 != currentDeviceElement->get_element_number()) || (0 != elementParentID))
							{
								LOG_ERROR("[DDOP]: Object %u is a device element of type Device. There must be exactly one, its element number must be 0 and its parent must be the device object.", currentObjectID);
								fail(elementParentID, currentObjectID, false);
							}
						}

						if (retVal)
						{
							if (NULL_OBJECT_ID != elementParentID)
							{
								const auto parent = get_object_by_id(elementParentID);
								if (nullptr != parent.get())
								{
									if ((task_controller_object::ObjectTypes::DeviceElement != parent->get_object_type()) &&
									    (task_controller_object::ObjectTypes::Device != parent->get_object_type()))
									{
										LOG_ERROR("[DDOP]: Object " +
										          isobus::to_string(static_cast<int>(currentObjectID)) +
										          " has an invalid parent object type. Only device element objects or device objects may be its parent.");
										fail(elementParentID, currentObjectID, false);
									}
								}
								else
								{
									LOG_ERROR("[DDOP]: Object " +
									          isobus::to_string(static_cast<int>(elementParentID)) +
									          " is not found.");
									fail(elementParentID, currentObjectID, true);
								}
							}
							else
							{
								LOG_ERROR("[DDOP]: Object " +
								          isobus::to_string(static_cast<int>(currentObjectID)) +
								          " is an orphan. It's parent is 0xFFFF!");
								fail(NULL_OBJECT_ID, currentObjectID, false);
							}
						}

						if (retVal)
						{
							for (std::uint16_t i = 0; retVal && (i < currentDeviceElement->get_number_child_objects()); i++)
							{
								const std::uint16_t childID = currentDeviceElement->get_child_object_id(i);
								const auto child = get_object_by_id(childID);
								if (nullptr == child.get())
								{
									LOG_ERROR("[DDOP]: Object " +
									          isobus::to_string(static_cast<int>(childID)) +
									          " is not found.");
									fail(currentObjectID, childID, true);
								}
								else if ((task_controller_object::ObjectTypes::DeviceProcessData != child->get_object_type()) &&
								         (task_controller_object::ObjectTypes::DeviceProperty != child->get_object_type()))
								{
									LOG_ERROR("[DDOP]: Object %u has child %u which is an object type that is not allowed.",
									          currentObjectID,
									          childID);
									LOG_ERROR("[DDOP]: A DET object may only have DPD and DPT children.");
									fail(currentObjectID, childID, false);
								}
							}
						}
					}
					break;

					case task_controller_object::ObjectTypes::DeviceProcessData:
					{
						auto currentProcessData = static_cast<task_controller_object::DeviceProcessDataObject *>(currentObject.get());
						const std::uint16_t presentationID = currentProcessData->get_device_value_presentation_object_id();

						if ((currentProcessData->get_properties_bitfield() > MAX_PROCESS_DATA_PROPERTIES) ||
						    (currentProcessData->get_trigger_methods_bitfield() > MAX_PROCESS_DATA_TRIGGER_METHODS) ||
						    !is_text_length_valid(currentProcessData->get_designator(), maxLength))
						{
							LOG_ERROR("[DDOP]: Object %u has a properties or trigger methods value that is out of range, or a designator longer than 32 characters or %u bytes.", currentObjectID, static_cast<unsigned>(maxLength));
							fail(NULL_OBJECT_ID, currentObjectID, false);
						}
						else if (currentProcessData->has_property(task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable) &&
						         currentProcessData->has_property(task_controller_object::DeviceProcessDataObject::PropertiesBit::ControlSource))
						{
							LOG_ERROR("[DDOP]: Object %u is both settable and a control source. These properties are mutually exclusive.", currentObjectID);
							fail(NULL_OBJECT_ID, currentObjectID, false);
						}
						else if ((taskControllerCompatibilityLevel < MAX_TC_VERSION_SUPPORTED) &&
						         currentProcessData->has_property(task_controller_object::DeviceProcessDataObject::PropertiesBit::ControlSource))
						{
							LOG_ERROR("[DDOP]: Object %u has the control source property, which TC version %u does not have.", currentObjectID, static_cast<unsigned>(taskControllerCompatibilityLevel));
							fail(NULL_OBJECT_ID, currentObjectID, false);
						}
						else if (NULL_OBJECT_ID != presentationID)
						{
							const auto child = get_object_by_id(presentationID);
							if (nullptr == child.get())
							{
								LOG_ERROR("[DDOP]: Object " +
								          isobus::to_string(static_cast<int>(presentationID)) +
								          " is not found.");
								fail(currentObjectID, presentationID, true);
							}
							else if (task_controller_object::ObjectTypes::DeviceValuePresentation != child->get_object_type())
							{
								LOG_ERROR("[DDOP]: Object %u has a child %u with an object type that is not allowed.",
								          currentObjectID,
								          presentationID);
								LOG_ERROR("[DDOP]: A DPD object may only have DVP children.");
								fail(currentObjectID, presentationID, false);
							}
						}
					}
					break;

					case task_controller_object::ObjectTypes::DeviceProperty:
					{
						const auto *currentProperty = static_cast<const task_controller_object::DevicePropertyObject *>(currentObject.get());
						const std::uint16_t presentationID = currentProperty->get_device_value_presentation_object_id();

						if (!is_text_length_valid(currentProperty->get_designator(), maxLength))
						{
							LOG_ERROR("[DDOP]: Object %u has a designator longer than 32 characters or %u bytes.", currentObjectID, static_cast<unsigned>(maxLength));
							fail(NULL_OBJECT_ID, currentObjectID, false);
						}
						else if (NULL_OBJECT_ID != presentationID)
						{
							const auto child = get_object_by_id(presentationID);
							if (nullptr == child.get())
							{
								LOG_ERROR("[DDOP]: Object " +
								          isobus::to_string(static_cast<int>(presentationID)) +
								          " is not found.");
								fail(currentObjectID, presentationID, true);
							}
							else if (task_controller_object::ObjectTypes::DeviceValuePresentation != child->get_object_type())
							{
								LOG_ERROR("[DDOP]: Object %u has a child %u with an object type that is not allowed.",
								          currentObjectID,
								          presentationID);
								LOG_ERROR("[DDOP]: A DPT object may only have DVP children.");
								fail(currentObjectID, presentationID, false);
							}
						}
					}
					break;

					case task_controller_object::ObjectTypes::DeviceValuePresentation:
					{
						const auto *currentPresentation = static_cast<const task_controller_object::DeviceValuePresentationObject *>(currentObject.get());

						if ((currentPresentation->get_number_of_decimals() > MAX_NUMBER_OF_DECIMALS) ||
						    !is_text_length_valid(currentPresentation->get_designator(), maxLength))
						{
							LOG_ERROR("[DDOP]: Object %u has a number of decimals above %u or a designator longer than 32 characters or %u bytes.", currentObjectID, static_cast<unsigned>(MAX_NUMBER_OF_DECIMALS), static_cast<unsigned>(maxLength));
							fail(NULL_OBJECT_ID, currentObjectID, false);
						}
						else if (!((currentPresentation->get_scale() >= MIN_SCALE) && (currentPresentation->get_scale() <= MAX_SCALE))) // Negated so that a NaN scale fails too
						{
							LOG_ERROR("[DDOP]: Object %u has a scale outside 0.000000001 to 100000000.", currentObjectID);
							fail(NULL_OBJECT_ID, currentObjectID, false);
						}
					}
					break;

					default:
						break;
				}
			}
		}

		if (retVal && (0 == deviceTypeElementCount))
		{
			LOG_ERROR("[DDOP]: The pool has no device element of type Device.");
			fail(NULL_OBJECT_ID, NULL_OBJECT_ID, false);
		}
		return retVal;
	}

	bool DeviceDescriptorObjectPool::generate_binary_object_pool(std::vector<std::uint8_t> &resultantPool)
	{
		bool retVal = true;

		resultantPool.clear();

		std::uint16_t parentObjectID = NULL_OBJECT_ID;
		std::uint16_t faultyObjectID = NULL_OBJECT_ID;
		bool unknownObjectReference = false;

		if (validate(parentObjectID, faultyObjectID, unknownObjectReference))
		{
			for (const auto &currentObject : objectList)
			{
				bool textValid = is_well_formed_utf8(currentObject->get_designator());

				if (textValid && (task_controller_object::ObjectTypes::Device == currentObject->get_object_type()))
				{
					const auto *currentDevice = static_cast<const task_controller_object::DeviceObject *>(currentObject.get());

					textValid = is_well_formed_utf8(currentDevice->get_software_version()) &&
					  is_well_formed_utf8(currentDevice->get_serial_number());
				}

				if (!textValid)
				{
					LOG_ERROR("[DDOP]: Object %u has a designator, software version or serial number that is not well-formed UTF-8 or starts with a byte order mark.", currentObject->get_object_id());
					retVal = false;
					break;
				}
			}

			if (retVal)
			{
				for (const auto &currentObject : objectList)
				{
					auto objectBinary = currentObject->get_binary_object();

					if (!objectBinary.empty())
					{
						resultantPool.insert(resultantPool.end(), objectBinary.begin(), objectBinary.end());
					}
					else
					{
						LOG_ERROR("[DDOP]: Failed to create all object binaries. Your DDOP is invalid.");
						retVal = false;
						break;
					}
				}
			}
		}
		else
		{
			LOG_ERROR("[DDOP]: Your DDOP is not valid. Check the [DDOP] errors above.");
			retVal = false;
		}
		return retVal;
	}

	std::shared_ptr<task_controller_object::Object> DeviceDescriptorObjectPool::get_object_by_id(std::uint16_t objectID)
	{
		std::shared_ptr<task_controller_object::Object> retVal;

		for (const auto &currentObject : objectList)
		{
			if (currentObject->get_object_id() == objectID)
			{
				retVal = currentObject;
				break;
			}
		}
		return retVal;
	}

	std::shared_ptr<task_controller_object::Object> DeviceDescriptorObjectPool::get_object_by_index(std::uint16_t index)
	{
		std::shared_ptr<task_controller_object::Object> retVal = nullptr;

		if (index < objectList.size())
		{
			retVal = objectList.at(index);
		}
		return retVal;
	}

	bool DeviceDescriptorObjectPool::remove_object_by_id(std::uint16_t objectID)
	{
		bool retVal = false;

		for (auto object = objectList.begin(); object != objectList.end(); object++)
		{
			if ((nullptr != *object) && (*object)->get_object_id() == objectID)
			{
				objectList.erase(object);
				retVal = true;
				break;
			}
		}
		return retVal;
	}

	void DeviceDescriptorObjectPool::set_task_controller_compatibility_level(std::uint8_t tcVersion)
	{
		if (tcVersion > MAX_TC_VERSION_SUPPORTED)
		{
			LOG_WARNING("[DDOP]: TC version %u is above the highest supported version %u. Using %u.", static_cast<unsigned>(tcVersion), static_cast<unsigned>(MAX_TC_VERSION_SUPPORTED), static_cast<unsigned>(MAX_TC_VERSION_SUPPORTED));
			tcVersion = MAX_TC_VERSION_SUPPORTED;
		}

		taskControllerCompatibilityLevel = tcVersion;

		auto object = get_object_by_id(0);
		if ((nullptr != object) && (task_controller_object::ObjectTypes::Device == object->get_object_type()))
		{
			auto deviceObject = std::static_pointer_cast<task_controller_object::DeviceObject>(object);
			deviceObject->set_use_extended_structure_label(taskControllerCompatibilityLevel >= 4);
		}

		if (taskControllerCompatibilityLevel < MAX_TC_VERSION_SUPPORTED)
		{
			for (const auto &currentObject : objectList)
			{
				if (currentObject->get_designator().size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH)
				{
					LOG_WARNING("[DDOP]: Object %u designator is longer than 32 bytes, which TC version %u does not allow. It will be truncated.", currentObject->get_object_id(), static_cast<unsigned>(taskControllerCompatibilityLevel));
					currentObject->set_designator(truncate_utf8(currentObject->get_designator(), task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH));
				}

				if (task_controller_object::ObjectTypes::Device == currentObject->get_object_type())
				{
					auto currentDevice = static_cast<task_controller_object::DeviceObject *>(currentObject.get());

					if (currentDevice->get_software_version().size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH)
					{
						LOG_WARNING("[DDOP]: Object %u software version is longer than 32 bytes, which TC version %u does not allow. It will be truncated.", currentObject->get_object_id(), static_cast<unsigned>(taskControllerCompatibilityLevel));
						currentDevice->set_software_version(truncate_utf8(currentDevice->get_software_version(), task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH));
					}

					if (currentDevice->get_serial_number().size() > task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH)
					{
						LOG_WARNING("[DDOP]: Object %u serial number is longer than 32 bytes, which TC version %u does not allow. It will be truncated.", currentObject->get_object_id(), static_cast<unsigned>(taskControllerCompatibilityLevel));
						currentDevice->set_serial_number(truncate_utf8(currentDevice->get_serial_number(), task_controller_object::Object::MAX_DESIGNATOR_LEGACY_LENGTH));
					}
				}
				else if (task_controller_object::ObjectTypes::DeviceProcessData == currentObject->get_object_type())
				{
					auto currentProcessData = static_cast<task_controller_object::DeviceProcessDataObject *>(currentObject.get());
					const auto controlSourceBit = static_cast<std::uint8_t>(task_controller_object::DeviceProcessDataObject::PropertiesBit::ControlSource);

					if (0 != (currentProcessData->get_properties_bitfield() & controlSourceBit))
					{
						LOG_WARNING("[DDOP]: Process data object %u has the control source property, which TC version %u does not have. It will be cleared.", currentObject->get_object_id(), static_cast<unsigned>(taskControllerCompatibilityLevel));
						currentProcessData->set_properties_bitfield(static_cast<std::uint8_t>(currentProcessData->get_properties_bitfield() & ~controlSourceBit));
					}
				}
			}
		}
	}

	std::uint8_t DeviceDescriptorObjectPool::get_task_controller_compatibility_level() const
	{
		return taskControllerCompatibilityLevel;
	}

	std::uint8_t DeviceDescriptorObjectPool::get_max_supported_task_controller_version()
	{
		return MAX_TC_VERSION_SUPPORTED;
	}

	void DeviceDescriptorObjectPool::clear()
	{
		objectList.clear();
	}

	std::uint16_t DeviceDescriptorObjectPool::size() const
	{
		return static_cast<std::uint16_t>(objectList.size());
	}

	bool DeviceDescriptorObjectPool::check_object_id_unique(std::uint16_t uniqueID) const
	{
		bool retVal = true;

		if ((0 != uniqueID) && (NULL_OBJECT_ID != uniqueID))
		{
			for (const auto &currentObject : objectList)
			{
				if (uniqueID == currentObject->get_object_id())
				{
					retVal = false;
					break;
				}
			}
		}
		else
		{
			retVal = false;
		}
		return retVal;
	}

} // namespace isobus
