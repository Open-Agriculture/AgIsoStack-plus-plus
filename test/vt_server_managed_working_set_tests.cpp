#include <gtest/gtest.h>

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_general_parameter_group_numbers.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/isobus_virtual_terminal_base.hpp"
#include "isobus/isobus/isobus_virtual_terminal_server_managed_working_set.hpp"

#include "helpers/control_function_helpers.hpp"
#include "helpers/messaging_helpers.hpp"
#include "helpers/object_pool_helpers.hpp"
#include "helpers/test_fixture.hpp"

#include <atomic>
#include <thread>

using namespace isobus;

TEST(VirtualTerminalServerTest, AlreadyParsedIOPSegmentIsNotReparsed)
{
	VirtualTerminalServerManagedWorkingSet workingSet;

	// Container 0x1234:
	// ID          = 0x1234
	// Type        = Container
	// Width       = 100
	// Height      = 100
	// Hidden      = false
	// Children    = 0
	// Macros      = 0
	std::vector<std::uint8_t> firstSegment = {
		0x34, 0x12, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container), 0x64, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00
	};

	workingSet.add_iop_raw_data(firstSegment);

	workingSet.start_parsing_thread();
	workingSet.join_parsing_thread();

	auto firstObject = workingSet.get_object_by_id(0x1234);
	ASSERT_NE(nullptr, firstObject);
	ASSERT_EQ(VirtualTerminalObjectType::Container, firstObject->get_object_type());

	auto firstContainer = std::static_pointer_cast<Container>(firstObject);

	EXPECT_FALSE(firstContainer->get_hidden());

	// Simulate a Change Child Position / Hide-Show related runtime state
	// change after the initial IOP has been parsed.
	firstContainer->set_hidden(true);

	EXPECT_TRUE(firstContainer->get_hidden());

	// A second dynamically transferred IOP segment.
	std::vector<std::uint8_t> secondSegment = {
		0x78, 0x56, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container), 0x32, 0x00, 0x32, 0x00, 0x00, 0x00, 0x00
	};

	workingSet.add_iop_raw_data(secondSegment);

	workingSet.start_parsing_thread();
	workingSet.join_parsing_thread();

	// The new segment must have been parsed.
	auto secondObject = workingSet.get_object_by_id(0x5678);
	ASSERT_NE(nullptr, secondObject);
	EXPECT_EQ(VirtualTerminalObjectType::Container,
	          secondObject->get_object_type());

	// Most important regression check:
	// runtime state of an object from an already parsed segment must survive.
	auto firstObjectAfterSecondParse =
	  workingSet.get_object_by_id(0x1234);

	ASSERT_NE(nullptr, firstObjectAfterSecondParse);

	auto firstContainerAfterSecondParse =
	  std::static_pointer_cast<Container>(firstObjectAfterSecondParse);

	EXPECT_TRUE(firstContainerAfterSecondParse->get_hidden());

	// Make sure that it was not reconstructed/replaced at all.
	EXPECT_EQ(firstObject.get(), firstObjectAfterSecondParse.get());
}

TEST(VirtualTerminalServerTest, ParsingStateIsNotIdleOnceTheParsingThreadHasStarted)
{
	VirtualTerminalServerManagedWorkingSet workingSet;
	std::vector<std::uint8_t> segment = {
		0x34, 0x12, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container), 0x64, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00
	};

	workingSet.add_iop_raw_data(segment);
	workingSet.start_parsing_thread();

	// The status bit and the pool command guard both read this before the worker thread runs
	const auto state = workingSet.get_object_pool_processing_state();
	EXPECT_NE(VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::None, state);
	EXPECT_NE(VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Joined, state);

	workingSet.join_parsing_thread();
}

TEST(VirtualTerminalServerTest, WorkingSetJoinsItsParsingThreadWhenDestroyed)
{
	// No assertion: a joinable std::thread left in the destructor aborts the binary
	VirtualTerminalServerManagedWorkingSet workingSet;
	workingSet.start_parsing_thread();
}

TEST(VirtualTerminalServerTest, MacroSkipsThePaddingOfAShortChangeStringValue)
{
	VirtualTerminalServerManagedWorkingSet workingSet;

	// Macro 5 holds a Change String Value of 2 bytes, padded with 0xFF to 8 bytes, then a Hide/Show Object
	std::vector<std::uint8_t> segment = {
		0x05, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Macro), 0x10, 0x00, static_cast<std::uint8_t>(Macro::Command::ChangeStringValue), 0x34, 0x12, 0x02, 0x00, 'O', 'K', 0xFF, static_cast<std::uint8_t>(Macro::Command::HideShowObject), 0x34, 0x12, 0x01, 0xFF, 0xFF, 0xFF, 0xFF
	};

	workingSet.add_iop_raw_data(segment);

	workingSet.start_parsing_thread();
	workingSet.join_parsing_thread();

	auto object = workingSet.get_object_by_id(5);
	ASSERT_NE(nullptr, object);
	ASSERT_EQ(VirtualTerminalObjectType::Macro, object->get_object_type());

	auto macro = std::static_pointer_cast<Macro>(object);
	ASSERT_EQ(2, macro->get_number_of_commands());

	std::vector<std::uint8_t> command;
	ASSERT_TRUE(macro->get_command_packet(1, command));
	EXPECT_EQ(static_cast<std::uint8_t>(Macro::Command::HideShowObject), command.at(0));
}

TEST(VirtualTerminalServerTest, MacroReadsEachGraphicsContextCommandAtItsOwnLength)
{
	VirtualTerminalServerManagedWorkingSet workingSet;

	// Macro 5 holds a Draw Text of 1 character padded with 0xFF to 8 bytes, a 12 byte Pan and Zoom Viewport, then a Hide/Show Object
	std::vector<std::uint8_t> segment = {
		0x05, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Macro), 0x1C, 0x00, static_cast<std::uint8_t>(Macro::Command::GraphicsContextCommand), 0x34, 0x12, static_cast<std::uint8_t>(VirtualTerminalBase::GraphicsContextSubCommandID::DrawText), 0x00, 0x01, 'A', 0xFF, static_cast<std::uint8_t>(Macro::Command::GraphicsContextCommand), 0x34, 0x12, static_cast<std::uint8_t>(VirtualTerminalBase::GraphicsContextSubCommandID::PanAndZoomViewport), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3F, static_cast<std::uint8_t>(Macro::Command::HideShowObject), 0x34, 0x12, 0x01, 0xFF, 0xFF, 0xFF, 0xFF
	};

	workingSet.add_iop_raw_data(segment);

	workingSet.start_parsing_thread();
	workingSet.join_parsing_thread();

	auto object = workingSet.get_object_by_id(5);
	ASSERT_NE(nullptr, object);
	ASSERT_EQ(VirtualTerminalObjectType::Macro, object->get_object_type());

	auto macro = std::static_pointer_cast<Macro>(object);
	ASSERT_EQ(3, macro->get_number_of_commands());

	std::vector<std::uint8_t> command;
	ASSERT_TRUE(macro->get_command_packet(1, command));
	EXPECT_EQ(12, command.size());
	ASSERT_TRUE(macro->get_command_packet(2, command));
	EXPECT_EQ(static_cast<std::uint8_t>(Macro::Command::HideShowObject), command.at(0));
}

TEST(VirtualTerminalServerTest, ObjectPoolTransferDropsThePaddingOfASingleFrame)
{
	VirtualTerminalServerManagedWorkingSet workingSet;

	// Object Pointer 0x1234 to the NULL object, padded with 0xFF to fill the 8 byte frame after the mux byte
	workingSet.add_iop_raw_data({ 0x34, 0x12, static_cast<std::uint8_t>(VirtualTerminalObjectType::ObjectPointer), 0xFF, 0xFF, 0xFF, 0xFF });

	workingSet.start_parsing_thread();
	workingSet.join_parsing_thread();

	auto object = workingSet.get_object_by_id(0x1234);
	ASSERT_NE(nullptr, object);
	EXPECT_EQ(NULL_OBJECT_ID, std::static_pointer_cast<ObjectPointer>(object)->get_value());

	std::vector<std::uint8_t> withoutPadding = { 0x34, 0x12, static_cast<std::uint8_t>(VirtualTerminalObjectType::ObjectPointer), 0xFF, 0xFF };
	EXPECT_EQ(withoutPadding, workingSet.get_iop_raw_data(0));
}

TEST(VirtualTerminalServerTest, ObjectPoolTransferAcceptsAtMostSevenBytesOfPadding)
{
	// Object Pointer 0x1234 to the NULL object, then 7 bytes of 0xFF
	std::vector<std::uint8_t> segment = {
		0x34, 0x12, static_cast<std::uint8_t>(VirtualTerminalObjectType::ObjectPointer), 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
	};
	VirtualTerminalServerManagedWorkingSet sevenBytes;
	EXPECT_TRUE(sevenBytes.parse_iop_into_objects(segment.data(), static_cast<std::uint32_t>(segment.size())));

	segment.push_back(0xFF);
	VirtualTerminalServerManagedWorkingSet eightBytes;
	EXPECT_FALSE(eightBytes.parse_iop_into_objects(segment.data(), static_cast<std::uint32_t>(segment.size())));
}

TEST(VirtualTerminalServerTest, MacroRejectsACommandLongerThanTheMacro)
{
	// Macro 5 of 8 bytes holding a Draw Polygon of 255 points
	std::vector<std::uint8_t> polygon = {
		0x05, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Macro), 0x08, 0x00, static_cast<std::uint8_t>(Macro::Command::GraphicsContextCommand), 0x34, 0x12, static_cast<std::uint8_t>(VirtualTerminalBase::GraphicsContextSubCommandID::DrawPolygon), 0xFF, 0xFF, 0xFF, 0xFF
	};
	VirtualTerminalServerManagedWorkingSet polygonWorkingSet;
	EXPECT_FALSE(polygonWorkingSet.parse_iop_into_objects(polygon.data(), static_cast<std::uint32_t>(polygon.size())));

	// Macro 5 of 8 bytes holding a Change String Value of 65535 bytes
	std::vector<std::uint8_t> string = {
		0x05, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Macro), 0x08, 0x00, static_cast<std::uint8_t>(Macro::Command::ChangeStringValue), 0x34, 0x12, 0xFF, 0xFF, 'O', 'K', 0xFF
	};
	VirtualTerminalServerManagedWorkingSet stringWorkingSet;
	EXPECT_FALSE(stringWorkingSet.parse_iop_into_objects(string.data(), static_cast<std::uint32_t>(string.size())));
}

TEST(VirtualTerminalServerTest, AlarmMaskKeepsItsAcousticSignal)
{
	// Alarm Mask 0x1234: white, no soft key mask, low priority, the acoustic signal under test,
	// no children, no macros. The signal is 0 highest, 1 medium, 2 lowest, 3 none.
	const auto alarmMask = [](std::uint8_t signal) {
		return std::vector<std::uint8_t>{ 0x34, 0x12, static_cast<std::uint8_t>(VirtualTerminalObjectType::AlarmMask), 0x01, 0xFF, 0xFF, 0x02, signal, 0x00, 0x00 };
	};
	const AlarmMask::AcousticSignal expected[] = { AlarmMask::AcousticSignal::Highest, AlarmMask::AcousticSignal::Medium, AlarmMask::AcousticSignal::Lowest, AlarmMask::AcousticSignal::None };

	for (std::uint8_t signal = 0; signal < 4; signal++)
	{
		auto segment = alarmMask(signal);
		VirtualTerminalServerManagedWorkingSet workingSet;
		ASSERT_TRUE(workingSet.parse_iop_into_objects(segment.data(), static_cast<std::uint32_t>(segment.size())));
		auto object = std::static_pointer_cast<AlarmMask>(workingSet.get_object_by_id(0x1234));
		ASSERT_NE(nullptr, object);
		EXPECT_EQ(expected[signal], object->get_signal_priority());
		EXPECT_EQ(signal, static_cast<std::uint8_t>(object->get_signal_priority()));
	}

	auto outOfRange = alarmMask(4);
	VirtualTerminalServerManagedWorkingSet workingSet;
	EXPECT_FALSE(workingSet.parse_iop_into_objects(outOfRange.data(), static_cast<std::uint32_t>(outOfRange.size())));
}

TEST(VirtualTerminalServerTest, ObjectThatRunsPastTheEndOfTheTransferIsRejected)
{
	const std::uint8_t eightBitColour = static_cast<std::uint8_t>(PictureGraphic::Format::EightBitColour);
	const std::vector<std::vector<std::uint8_t>> truncatedObjects = {
		// Container with no macro count byte
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container), 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x00 },
		// Key Group with one child, cut off after its first byte
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::KeyGroup), 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x01, 0x00, 0x34 },
		// Output String whose value ends the transfer, with no macro count byte
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputString), 0x0A, 0x00, 0x0A, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0x00, 0x02, 0x00, 'O', 'K' },
		// Input Attributes whose validation string ends the transfer, with no macro count byte
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::InputAttributes), 0x00, 0x02, 'A', 'B' },
		// Colour Map of 2 indexes with only 1 present
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ColourMap), 0x02, 0x00, 0x01 },
		// Colour Palette of 2 colours with only 7 of their 8 bytes
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ColourPalette), 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF },
		// Macro whose Change String Value is 9 bytes long in an 8 byte macro
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Macro), 0x08, 0x00, static_cast<std::uint8_t>(Macro::Command::ChangeStringValue), 0x34, 0x12, 0x04, 0x00, 'A', 'B', 'C' },
		// 1x1 Picture Graphic with an odd RLE byte count
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::PictureGraphic), 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, eightBitColour, 0x04, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF },
		// 1x1 Picture Graphic with one macro reference and no bytes for it
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::PictureGraphic), 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, eightBitColour, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x07 },
		// Container of 1 macro grouping whose extended reference ends the transfer
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container), 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x01, 0xFF, 0x02 },
		// Working Set Special Controls cut off in its header
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSetSpecialControls), 0x05 },
		// Working Set Special Controls declaring one more byte than the transfer holds
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSetSpecialControls), 0x06, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00 },
		// Auxiliary Function Type 1 declaring 43 children (258 bytes, which wraps a uint8) with only one present
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::AuxiliaryFunctionType1), 0x00, 0x00, 0x2B, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00 },
		// Object Label Reference List of 1 labelled object with only 6 of its 7 bytes
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ObjectLabelRefrenceList), 0x01, 0x00, 0x34, 0x12, 0xFF, 0xFF, 0x00, 0xFF },
		// Extended Input Attributes of 1 code plane with no code plane bytes
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ExtendedInputAttributes), 0x00, 0x01 },
		// Extended Input Attributes code plane of 2 character ranges with only 1 present
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ExtendedInputAttributes), 0x00, 0x01, 0x00, 0x02, 0x41, 0x00, 0x4F, 0x00 },
		// Data Mask with no macro count byte
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::DataMask), 0x00, 0xFF, 0xFF, 0x00 },
		// Working Set with no language count byte
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSet), 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00 },
		// Working Set of 2 languages with only 1 present
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSet), 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x02, 'e', 'n' },
	};

	for (std::size_t i = 0; i < truncatedObjects.size(); i++)
	{
		SCOPED_TRACE(i);
		const std::vector<std::uint8_t> &object = truncatedObjects[i];

		// Without a sanitizer, an over-read only shows if these bytes get parsed into an accepted object
		std::vector<std::uint8_t> guarded = object;
		guarded.insert(guarded.end(), { 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });

		VirtualTerminalServerManagedWorkingSet guardedWorkingSet;
		std::uint32_t objectsLength = 0;
		EXPECT_FALSE(guardedWorkingSet.parse_iop_into_objects(guarded.data(), static_cast<std::uint32_t>(object.size()), &objectsLength));
		EXPECT_LE(objectsLength, object.size());
		EXPECT_EQ(nullptr, guardedWorkingSet.get_object_by_id(1));

		// Under ASan, any read past the transfer faults here
		std::vector<std::uint8_t> exact = object;
		VirtualTerminalServerManagedWorkingSet exactWorkingSet;
		EXPECT_FALSE(exactWorkingSet.parse_iop_into_objects(exact.data(), static_cast<std::uint32_t>(exact.size())));
	}
}

TEST(VirtualTerminalServerTest, ObjectThatEndsTheTransferIsAccepted)
{
	const std::uint8_t eightBitColour = static_cast<std::uint8_t>(PictureGraphic::Format::EightBitColour);
	const std::vector<std::vector<std::uint8_t>> objects = {
		// Input Attributes with an empty validation string
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::InputAttributes), 0x00, 0x00, 0x00 },
		// Input String with an empty value
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::InputString), 0x0A, 0x00, 0x0A, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x01, 0x00 },
		// 1x1 Picture Graphic with an extra pixel byte
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::PictureGraphic), 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, eightBitColour, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x07, 0x08 },
		// Picture Graphic with an actual width of 0
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::PictureGraphic), 0x0A, 0x00, 0x00, 0x00, 0x01, 0x00, eightBitColour, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
		// Extended Input Attributes of 2 code planes and 3 character ranges
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ExtendedInputAttributes), 0x00, 0x02, 0x00, 0x02, 0x41, 0x00, 0x4F, 0x00, 0x61, 0x00, 0x6F, 0x00, 0x01, 0x01, 0x12, 0xAB, 0x1F, 0xAB },
		// Data Mask without objects and macros
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::DataMask), 0x00, 0xFF, 0xFF, 0x00, 0x00 },
		// Working Set with one object and without macros and languages
		{ 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSet), 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0xE8, 0x03, 0x00, 0x00, 0x00, 0x00 },
	};

	for (std::size_t i = 0; i < objects.size(); i++)
	{
		SCOPED_TRACE(i);
		std::vector<std::uint8_t> object = objects[i];
		VirtualTerminalServerManagedWorkingSet workingSet;
		EXPECT_TRUE(workingSet.parse_iop_into_objects(object.data(), static_cast<std::uint32_t>(object.size())));
		EXPECT_NE(nullptr, workingSet.get_object_by_id(1));
	}
}

TEST(VirtualTerminalServerTest, ExtendedInputAttributesCharacterRangesAreParsed)
{
	// Extended Input Attributes 0x0115 from AEF test 60863:
	// validation type 1 (invalid characters are listed), 1 code plane (0) with the ranges 0x0030-0x0039 and 0x0041-0x0046
	std::vector<std::uint8_t> aefObject = { 0x15, 0x01, 0x26, 0x01, 0x01, 0x00, 0x02, 0x30, 0x00, 0x39, 0x00, 0x41, 0x00, 0x46, 0x00 };
	VirtualTerminalServerManagedWorkingSet workingSet;
	ASSERT_TRUE(workingSet.parse_iop_into_objects(aefObject.data(), static_cast<std::uint32_t>(aefObject.size())));

	auto attributes = std::dynamic_pointer_cast<ExtendedInputAttributes>(workingSet.get_object_by_id(0x0115));
	ASSERT_NE(nullptr, attributes);
	EXPECT_EQ(ExtendedInputAttributes::ValidationType::InvalidCharactersAreListed, attributes->get_validation_type());
	EXPECT_EQ(1, attributes->get_number_of_code_planes());
	EXPECT_EQ(0, attributes->get_code_plane_number(0));

	const auto ranges = attributes->get_character_ranges(0);
	ASSERT_EQ(2U, ranges.size());
	EXPECT_EQ(0x0030, ranges[0].firstCharacter);
	EXPECT_EQ(0x0039, ranges[0].lastCharacter);
	EXPECT_EQ(0x0041, ranges[1].firstCharacter);
	EXPECT_EQ(0x0046, ranges[1].lastCharacter);

	// The operator can enter "test", but not "123ABC"
	for (const char character : std::string("test"))
	{
		EXPECT_TRUE(attributes->is_character_valid(0, static_cast<std::uint16_t>(character))) << character;
	}
	for (const char character : std::string("123ABC"))
	{
		EXPECT_FALSE(attributes->is_character_valid(0, static_cast<std::uint16_t>(character))) << character;
	}
	EXPECT_TRUE(attributes->is_character_valid(0, 'G'));
	EXPECT_TRUE(attributes->is_character_valid(0, '/'));
	EXPECT_TRUE(attributes->is_character_valid(0, ':'));

	// Example of ISO 11783-6 B.14.6: valid characters 0x0041-0x004F and 0x0061-0x006F in code plane 0, 0x1AB12-0x1AB1F in code plane 1
	std::vector<std::uint8_t> normExample = { 0x34, 0x12, 0x26, 0x00, 0x02, 0x00, 0x02, 0x41, 0x00, 0x4F, 0x00, 0x61, 0x00, 0x6F, 0x00, 0x01, 0x01, 0x12, 0xAB, 0x1F, 0xAB };
	VirtualTerminalServerManagedWorkingSet exampleWorkingSet;
	ASSERT_TRUE(exampleWorkingSet.parse_iop_into_objects(normExample.data(), static_cast<std::uint32_t>(normExample.size())));

	auto example = std::dynamic_pointer_cast<ExtendedInputAttributes>(exampleWorkingSet.get_object_by_id(0x1234));
	ASSERT_NE(nullptr, example);
	EXPECT_EQ(ExtendedInputAttributes::ValidationType::ValidCharactersAreListed, example->get_validation_type());
	EXPECT_EQ(2, example->get_number_of_code_planes());
	EXPECT_EQ(2U, example->get_character_ranges(0).size());
	ASSERT_EQ(1U, example->get_character_ranges(1).size());
	EXPECT_EQ(0xAB12, example->get_character_ranges(1)[0].firstCharacter);
	EXPECT_EQ(0xAB1F, example->get_character_ranges(1)[0].lastCharacter);
	EXPECT_TRUE(example->is_character_valid(0, 'B'));
	EXPECT_TRUE(example->is_character_valid(0, 'o'));
	EXPECT_FALSE(example->is_character_valid(0, 'P'));
	EXPECT_TRUE(example->is_code_point_valid(0x1AB1F));
	EXPECT_FALSE(example->is_code_point_valid(0x0AB1F));
}

TEST(VirtualTerminalServerTest, ObjectLabelReferenceListRejectsAnObjectLabelledTwice)
{
	// Objects 0x1234 and 0x1235, one with a String Variable and one with a graphic
	std::vector<std::uint8_t> twoLabels = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ObjectLabelRefrenceList), 0x02, 0x00, 0x34, 0x12, 0x02, 0x00, 0x00, 0xFF, 0xFF, 0x35, 0x12, 0xFF, 0xFF, 0x00, 0x03, 0x00 };
	VirtualTerminalServerManagedWorkingSet workingSet;
	EXPECT_TRUE(workingSet.parse_iop_into_objects(twoLabels.data(), static_cast<std::uint32_t>(twoLabels.size())));

	std::vector<std::uint8_t> sameObjectTwice = twoLabels;
	sameObjectTwice[12] = 0x34;
	VirtualTerminalServerManagedWorkingSet rejectingWorkingSet;
	EXPECT_FALSE(rejectingWorkingSet.parse_iop_into_objects(sameObjectTwice.data(), static_cast<std::uint32_t>(sameObjectTwice.size())));
}

TEST(VirtualTerminalServerTest, ObjectLabelReferenceListStoresItsLabels)
{
	// Object 0x1234 with String Variable 2 in font type 0, object 0x1235 with graphic 3
	std::vector<std::uint8_t> twoLabels = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ObjectLabelRefrenceList), 0x02, 0x00, 0x34, 0x12, 0x02, 0x00, 0x00, 0xFF, 0xFF, 0x35, 0x12, 0xFF, 0xFF, 0x07, 0x03, 0x00 };
	VirtualTerminalServerManagedWorkingSet workingSet;
	ASSERT_TRUE(workingSet.parse_iop_into_objects(twoLabels.data(), static_cast<std::uint32_t>(twoLabels.size())));

	auto object = workingSet.get_object_by_id(1);
	ASSERT_NE(nullptr, object);
	ASSERT_EQ(VirtualTerminalObjectType::ObjectLabelRefrenceList, object->get_object_type());
	auto labelList = std::static_pointer_cast<ObjectLabelReferenceList>(object);
	ASSERT_EQ(2, labelList->get_number_of_labelled_objects());

	std::uint32_t attributeValue = 0;
	EXPECT_TRUE(labelList->get_attribute(static_cast<std::uint8_t>(ObjectLabelReferenceList::AttributeName::NumberOfLabelledObjects), attributeValue));
	EXPECT_EQ(2u, attributeValue);

	const auto first = labelList->get_label(0x1234);
	ASSERT_NE(nullptr, first);
	EXPECT_EQ(2, first->get_string_variable_id());
	EXPECT_EQ(0, first->get_font_type());
	EXPECT_EQ(NULL_OBJECT_ID, first->get_graphic_id());

	const auto second = labelList->get_label(0x1235);
	ASSERT_NE(nullptr, second);
	EXPECT_EQ(second, labelList->get_label_at(1));
	EXPECT_EQ(NULL_OBJECT_ID, second->get_string_variable_id());
	EXPECT_EQ(7, second->get_font_type());
	EXPECT_EQ(3, second->get_graphic_id());
}

TEST(VirtualTerminalServerTest, ObjectLabelReferenceListAnswersItsAttributesByID)
{
	// AEF test 11073 reads AID 0 and 1 of list 0x9088 with Get Attribute Value, which looks the object up by its ID
	std::vector<std::uint8_t> threeLabels = { 0x88, 0x90, static_cast<std::uint8_t>(VirtualTerminalObjectType::ObjectLabelRefrenceList), 0x03, 0x00, 0x03, 0x00, 0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0x02, 0x00, 0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0xFF, 0xFF };
	VirtualTerminalServerManagedWorkingSet workingSet;
	ASSERT_TRUE(workingSet.parse_iop_into_objects(threeLabels.data(), static_cast<std::uint32_t>(threeLabels.size())));

	auto labelList = workingSet.get_object_by_id(0x9088);
	ASSERT_NE(nullptr, labelList);
	std::uint32_t attributeValue = 0;
	EXPECT_TRUE(labelList->get_attribute(0, attributeValue));
	EXPECT_EQ(40u, attributeValue);
	EXPECT_TRUE(labelList->get_attribute(1, attributeValue));
	EXPECT_EQ(3u, attributeValue);
	EXPECT_FALSE(labelList->get_attribute(2, attributeValue));
}

TEST(VirtualTerminalServerTest, KeyGroupReadsBothCountsBeforeItsChildren)
{
	// 1 child (0x1234), 1 macro (5 on show)
	std::vector<std::uint8_t> object = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::KeyGroup), 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0x01, 0x01, 0x34, 0x12, 0x03, 0x05 };

	VirtualTerminalServerManagedWorkingSet workingSet;
	ASSERT_TRUE(workingSet.parse_iop_into_objects(object.data(), static_cast<std::uint32_t>(object.size())));

	auto keyGroup = workingSet.get_object_by_id(1);
	ASSERT_NE(nullptr, keyGroup);
	ASSERT_EQ(1u, keyGroup->get_number_children());
	EXPECT_EQ(0x1234u, keyGroup->get_child_id(0));
	ASSERT_EQ(1u, keyGroup->get_number_macros());
	EXPECT_EQ(EventID::OnShow, keyGroup->get_macro(0).event);
	EXPECT_EQ(5u, keyGroup->get_macro(0).macroID);
}

TEST(VirtualTerminalServerTest, SixteenBitMacroReferenceTakesTwoMacroGroupings)
{
	// 3 groupings: macro 7 on hide, macro 7000 on hide, then a second Container
	std::vector<std::uint8_t> pool = {
		0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container), 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x03, 0x04, 0x07, 0xFF, 0x58, 0x04, 0x1B, 0x02, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container), 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00
	};

	VirtualTerminalServerManagedWorkingSet workingSet;
	ASSERT_TRUE(workingSet.parse_iop_into_objects(pool.data(), static_cast<std::uint32_t>(pool.size())));

	auto container = workingSet.get_object_by_id(1);
	ASSERT_NE(nullptr, container);
	ASSERT_EQ(2u, container->get_number_macros());
	EXPECT_EQ(EventID::OnHide, container->get_macro(0).event);
	EXPECT_EQ(7u, container->get_macro(0).macroID);
	EXPECT_EQ(EventID::OnHide, container->get_macro(1).event);
	EXPECT_EQ(7000u, container->get_macro(1).macroID);
	EXPECT_NE(nullptr, workingSet.get_object_by_id(2));

	// 1 grouping can't hold a 16-bit reference, even with the bytes present
	std::vector<std::uint8_t> oneGrouping = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container), 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x01, 0xFF, 0x58, 0x04, 0x1B };
	VirtualTerminalServerManagedWorkingSet oneGroupingWorkingSet;
	EXPECT_FALSE(oneGroupingWorkingSet.parse_iop_into_objects(oneGrouping.data(), static_cast<std::uint32_t>(oneGrouping.size())));
}

TEST(VirtualTerminalServerTest, ColourPaletteReadsItsColours)
{
	// Colour Palette 1 with the colours 0xFF112233 and 0x80445566, sent as blue, green, red, alpha
	std::vector<std::uint8_t> object = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ColourPalette), 0x00, 0x02, 0x00, 0x33, 0x22, 0x11, 0xFF, 0x66, 0x55, 0x44, 0x80 };
	VirtualTerminalServerManagedWorkingSet workingSet;
	ASSERT_TRUE(workingSet.parse_iop_into_objects(object.data(), static_cast<std::uint32_t>(object.size())));

	auto palette = std::static_pointer_cast<ColourPalette>(workingSet.get_object_by_id(1));
	ASSERT_NE(nullptr, palette);
	EXPECT_EQ((std::vector<std::uint32_t>{ 0xFF112233, 0x80445566 }), palette->get_colours());

	// A palette can define no colour at all, and at most 256
	std::vector<std::uint8_t> empty = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ColourPalette), 0x00, 0x00, 0x00 };
	VirtualTerminalServerManagedWorkingSet emptyWorkingSet;
	EXPECT_TRUE(emptyWorkingSet.parse_iop_into_objects(empty.data(), static_cast<std::uint32_t>(empty.size())));

	std::vector<std::uint8_t> tooLong = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ColourPalette), 0x00, 0x01, 0x01 };
	tooLong.resize(6 + (257 * 4), 0x00);
	VirtualTerminalServerManagedWorkingSet tooLongWorkingSet;
	EXPECT_FALSE(tooLongWorkingSet.parse_iop_into_objects(tooLong.data(), static_cast<std::uint32_t>(tooLong.size())));
}

TEST(VirtualTerminalServerTest, AnotherThreadReadsColoursWhileTheSelectionChanges)
{
	ColourPalette red;
	ColourPalette blue;
	ColourMap colourMap;
	ASSERT_TRUE(red.set_colours(std::vector<std::uint32_t>(256, 0xFFFF0000)));
	ASSERT_TRUE(blue.set_colours(std::vector<std::uint32_t>(256, 0xFF0000FF)));
	ASSERT_TRUE(colourMap.set_number_of_colour_indexes(256));
	red.set_id(1);
	blue.set_id(2);
	colourMap.set_id(3);

	VirtualTerminalServerManagedWorkingSet workingSet;
	workingSet.select_colour_palette(red);
	std::atomic_bool stop = { false };
	std::atomic_bool mixedColourSeen = { false };

	std::thread reader([&]() {
		while (!stop)
		{
			const auto colour = workingSet.get_colour(5);
			if (1.0f != (colour.r + colour.b))
			{
				mixedColourSeen = true;
			}
		}
	});

	for (std::uint32_t i = 0; i < 500; i++)
	{
		workingSet.select_colour_palette((0 == (i % 2)) ? blue : red);
		workingSet.select_colour_map(colourMap);
		workingSet.reset_colour_map();
	}
	stop = true;
	reader.join();
	EXPECT_FALSE(mixedColourSeen);
}

TEST(VirtualTerminalServerTest, WorkingSetSpecialControlsReadsEachLanguagePairOnce)
{
	std::vector<std::uint8_t> object = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSetSpecialControls), 0x0D, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x02, 'e', 'n', 'U', 'S', 'd', 'e', 'D', 'E' };

	VirtualTerminalServerManagedWorkingSet workingSet;
	ASSERT_TRUE(workingSet.parse_iop_into_objects(object.data(), static_cast<std::uint32_t>(object.size())));

	auto specialControls = std::static_pointer_cast<WorkingSetSpecialControlsObject>(workingSet.get_object_by_id(1));
	ASSERT_NE(nullptr, specialControls);
	const auto &codes = specialControls->get_language_codes();
	ASSERT_EQ(2u, codes.size());
	EXPECT_EQ("en", codes[0].languageCode);
	EXPECT_EQ("US", codes[0].countryCode);
	EXPECT_EQ("de", codes[1].languageCode);
	EXPECT_EQ("DE", codes[1].countryCode);
}

TEST(VirtualTerminalServerTest, WorkingSetKeepsItsLanguageCodes)
{
	// Working Set 1 with no children or macros, and the languages "en", "DE" and "xY"
	std::vector<std::uint8_t> object = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSet), 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x03, 'e', 'n', 'D', 'E', 'x', 'Y' };

	VirtualTerminalServerManagedWorkingSet workingSet;
	ASSERT_TRUE(workingSet.parse_iop_into_objects(object.data(), static_cast<std::uint32_t>(object.size())));

	auto workingSetObject = std::static_pointer_cast<WorkingSet>(workingSet.get_object_by_id(1));
	ASSERT_NE(nullptr, workingSetObject);
	// Any pair of letters is accepted, not only the codes of ISO 639 (ISO 11783-6 Table B.2)
	EXPECT_EQ((std::vector<std::string>{ "en", "DE", "xY" }), workingSetObject->get_language_codes());

	std::vector<std::uint8_t> noLanguages = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSet), 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00 };
	VirtualTerminalServerManagedWorkingSet noLanguagesWorkingSet;
	ASSERT_TRUE(noLanguagesWorkingSet.parse_iop_into_objects(noLanguages.data(), static_cast<std::uint32_t>(noLanguages.size())));
	auto noLanguagesObject = std::static_pointer_cast<WorkingSet>(noLanguagesWorkingSet.get_object_by_id(1));
	ASSERT_NE(nullptr, noLanguagesObject);
	EXPECT_TRUE(noLanguagesObject->get_language_codes().empty());

	noLanguagesObject->set_language_codes({ "fr" });
	EXPECT_EQ((std::vector<std::string>{ "fr" }), noLanguagesObject->get_language_codes());
}

TEST(VirtualTerminalServerTest, PoolWithAGraphicsContextIsAccepted)
{
	// Graphics Context 0x0024: viewport 50x50 at 5,5, canvas 100x100, zoom 1.0, cursor 0,0,
	// foreground 0, background 10, no attribute objects, 4 bit colour, opaque, transparency colour 0
	const std::vector<std::uint8_t> graphicsContext = { 0x24, 0x00, 0x24, 0x32, 0x00, 0x32, 0x00, 0x05, 0x00, 0x05, 0x00, 0x64, 0x00, 0x64, 0x00, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0A, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x01, 0x00, 0x00 };
	ASSERT_EQ(34u, graphicsContext.size());

	// Working Set 1 with active mask 1000, then Data Mask 1000 with the Graphics Context at 10,20
	std::vector<std::uint8_t> pool = {
		0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSet), 0x00, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x00, 0xE8, 0x03, static_cast<std::uint8_t>(VirtualTerminalObjectType::DataMask), 0x01, 0xFF, 0xFF, 0x01, 0x00, 0x24, 0x00, 0x0A, 0x00, 0x14, 0x00
	};
	pool.insert(pool.end(), graphicsContext.begin(), graphicsContext.end());

	VirtualTerminalServerManagedWorkingSet workingSet;
	std::uint32_t objectsLength = 0;
	ASSERT_TRUE(workingSet.parse_iop_into_objects(pool.data(), static_cast<std::uint32_t>(pool.size()), &objectsLength));
	EXPECT_EQ(pool.size(), objectsLength);

	auto dataMask = workingSet.get_object_by_id(1000);
	ASSERT_NE(nullptr, dataMask);
	ASSERT_EQ(1, dataMask->get_number_children());
	EXPECT_EQ(0x0024, dataMask->get_child_id(0));
	EXPECT_TRUE(dataMask->get_is_valid(workingSet.get_object_tree()));

	auto object = workingSet.get_object_by_id(0x0024);
	ASSERT_NE(nullptr, object);
	ASSERT_EQ(VirtualTerminalObjectType::GraphicsContext, object->get_object_type());
	auto gc = std::static_pointer_cast<GraphicsContext>(object);
	EXPECT_TRUE(gc->get_is_valid(workingSet.get_object_tree()));
	EXPECT_EQ(50, gc->get_width());
	EXPECT_EQ(50, gc->get_height());
	EXPECT_EQ(5, gc->get_viewport_x());
	EXPECT_EQ(5, gc->get_viewport_y());
	EXPECT_EQ(100, gc->get_canvas_width());
	EXPECT_EQ(100, gc->get_canvas_height());
	EXPECT_FLOAT_EQ(1.0f, gc->get_viewport_zoom());
	EXPECT_EQ(0, gc->get_graphics_cursor_x());
	EXPECT_EQ(0, gc->get_graphics_cursor_y());
	EXPECT_EQ(0, gc->get_foreground_colour());
	EXPECT_EQ(10, gc->get_background_color());
	EXPECT_EQ(NULL_OBJECT_ID, gc->get_font_attributes());
	EXPECT_EQ(NULL_OBJECT_ID, gc->get_line_attributes());
	EXPECT_EQ(NULL_OBJECT_ID, gc->get_fill_attributes());
	EXPECT_EQ(GraphicsContext::Format::FourBitColour, gc->get_format());
	EXPECT_EQ(0, gc->get_options());
	EXPECT_EQ(0, gc->get_transparency_colour());

	std::uint32_t zoomBits = 0;
	EXPECT_TRUE(gc->get_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::ViewportZoom), zoomBits));
	EXPECT_EQ(0x3F800000u, zoomBits);

	// The viewport can be changed, the canvas size cannot
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	EXPECT_TRUE(gc->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::ViewportWidth), 60, workingSet.get_object_tree(), error));
	EXPECT_EQ(60, gc->get_width());
	EXPECT_FALSE(gc->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::CanvasWidth), 60, workingSet.get_object_tree(), error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	EXPECT_EQ(100, gc->get_canvas_width());
}

TEST(VirtualTerminalServerTest, MalformedGraphicsContextIsRejected)
{
	const std::vector<std::uint8_t> graphicsContext = { 0x24, 0x00, 0x24, 0x32, 0x00, 0x32, 0x00, 0x05, 0x00, 0x05, 0x00, 0x64, 0x00, 0x64, 0x00, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0A, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x01, 0x00, 0x00 };

	// One byte short
	std::vector<std::uint8_t> truncated(graphicsContext.begin(), graphicsContext.end() - 1);
	VirtualTerminalServerManagedWorkingSet truncatedWorkingSet;
	EXPECT_FALSE(truncatedWorkingSet.parse_iop_into_objects(truncated.data(), static_cast<std::uint32_t>(truncated.size())));
	EXPECT_EQ(nullptr, truncatedWorkingSet.get_object_by_id(0x0024));

	// Format 3 is not defined
	std::vector<std::uint8_t> badFormat = graphicsContext;
	badFormat[31] = 0x03;
	VirtualTerminalServerManagedWorkingSet badFormatWorkingSet;
	EXPECT_FALSE(badFormatWorkingSet.parse_iop_into_objects(badFormat.data(), static_cast<std::uint32_t>(badFormat.size())));
	EXPECT_EQ(nullptr, badFormatWorkingSet.get_object_by_id(0x0024));
}

TEST(VirtualTerminalServerTest, ALaterObjectOfAnotherTypeReplacesAnObjectOfTheSameUpload)
{
	// Container 1 (10x10), then a Number Variable with the same ID
	std::vector<std::uint8_t> pool = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container), 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable), 0x2A, 0x00, 0x00, 0x00 };

	VirtualTerminalServerManagedWorkingSet workingSet;
	EXPECT_TRUE(workingSet.parse_iop_into_objects(pool.data(), static_cast<std::uint32_t>(pool.size())));
	EXPECT_EQ(1U, workingSet.get_object_tree().size());
	ASSERT_NE(nullptr, workingSet.get_object_by_id(1));
	EXPECT_EQ(VirtualTerminalObjectType::NumberVariable, workingSet.get_object_by_id(1)->get_object_type());

	// A Container with the same ID replaces it again
	std::vector<std::uint8_t> container = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container), 0x14, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00 };
	EXPECT_TRUE(workingSet.parse_iop_into_objects(container.data(), static_cast<std::uint32_t>(container.size())));
	ASSERT_NE(nullptr, workingSet.get_object_by_id(1));
	EXPECT_EQ(20u, workingSet.get_object_by_id(1)->get_width());
}

TEST(VirtualTerminalServerTest, LookingUpAnUnknownObjectDoesNotAddItToTheObjectTree)
{
	VirtualTerminalServerManagedWorkingSet workingSet;

	EXPECT_EQ(nullptr, workingSet.get_object_by_id(0x1234));
	EXPECT_TRUE(workingSet.get_object_tree().empty());
}

TEST(VirtualTerminalServerTest, ObjectPoolLoadIsNotInProgressOnceTheParsingThreadIsJoined)
{
	VirtualTerminalServerManagedWorkingSet workingSet(test_helpers::create_mock_control_function(0x80));
	std::vector<std::uint8_t> segment = {
		0x34, 0x12, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container), 0x64, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00
	};

	workingSet.set_iop_size(20);
	EXPECT_FALSE(workingSet.is_object_pool_transfer_in_progress());

	workingSet.add_iop_raw_data(segment);
	EXPECT_FLOAT_EQ(50.0f, workingSet.iop_load_percentage());
	EXPECT_TRUE(workingSet.is_object_pool_transfer_in_progress());

	workingSet.start_parsing_thread();
	EXPECT_TRUE(workingSet.is_object_pool_transfer_in_progress());

	workingSet.join_parsing_thread();
	EXPECT_FALSE(workingSet.is_object_pool_transfer_in_progress());
}

TEST(VirtualTerminalServerTest, LoadProgressWithoutAControlFunctionCountsTheReceivedBytes)
{
	VirtualTerminalServerManagedWorkingSet workingSet;
	workingSet.set_iop_size(20);
	workingSet.add_iop_raw_data(std::vector<std::uint8_t>(10, 0x00));
	EXPECT_FLOAT_EQ(50.0f, workingSet.iop_load_percentage());
}

class VirtualTerminalServerLoadProgressTest : public AgIsoStackTestFixture
{
protected:
	static constexpr std::uint8_t OBJECT_POOL_TRANSFER_FUNCTION = 0x11;
	static constexpr std::uint8_t EXTENDED_LOAD_VERSION_FUNCTION = 0xD5;

	void SetUp() override
	{
		AgIsoStackTestFixture::SetUp();
		CANHardwareInterface::set_number_of_can_channels(1);
		CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
		CANHardwareInterface::start(false);

		server = test_helpers::claim_internal_control_function(0x31, 0, time_source);
		client = test_helpers::force_claim_partnered_control_function(0x32, 0);
	}

	void receive(std::uint32_t parameterGroupNumber, std::initializer_list<std::uint8_t> data)
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(7, parameterGroupNumber, server, client, data));
		CANNetworkManager::CANNetwork.update();
	}

	void receive_tp_request_to_send(std::uint16_t size)
	{
		receive(static_cast<std::uint32_t>(CANLibParameterGroupNumber::TransportProtocolConnectionManagement),
		        { 0x10, static_cast<std::uint8_t>(size & 0xFF), static_cast<std::uint8_t>(size >> 8), static_cast<std::uint8_t>((size + 6) / 7), 0xFF, 0x00, 0xE7, 0x00 });
	}

	void receive_tp_data_packet(std::uint8_t sequenceNumber, std::uint8_t firstByte)
	{
		receive(static_cast<std::uint32_t>(CANLibParameterGroupNumber::TransportProtocolDataTransfer),
		        { sequenceNumber, firstByte, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	}

	void receive_etp_request_to_send(std::uint32_t size)
	{
		receive(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ExtendedTransportProtocolConnectionManagement),
		        { 20, static_cast<std::uint8_t>(size & 0xFF), static_cast<std::uint8_t>((size >> 8) & 0xFF), static_cast<std::uint8_t>((size >> 16) & 0xFF), static_cast<std::uint8_t>(size >> 24), 0x00, 0xE7, 0x00 });
	}

	void receive_etp_first_data_packet(std::uint8_t firstByte)
	{
		receive(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ExtendedTransportProtocolConnectionManagement),
		        { 22, 1, 0, 0, 0, 0x00, 0xE7, 0x00 });
		receive(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ExtendedTransportProtocolDataTransfer),
		        { 1, firstByte, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	}

	void receive_etp_abort()
	{
		receive(static_cast<std::uint32_t>(CANLibParameterGroupNumber::ExtendedTransportProtocolConnectionManagement),
		        { 255, 0x03, 0xFF, 0xFF, 0xFF, 0x00, 0xE7, 0x00 });
	}

	std::shared_ptr<InternalControlFunction> server;
	std::shared_ptr<PartneredControlFunction> client;
};

TEST_F(VirtualTerminalServerLoadProgressTest, ObjectPoolLoadProgressCountsOnlyObjectPoolTransferSessions)
{
	VirtualTerminalServerManagedWorkingSet workingSet(client);
	workingSet.set_iop_size(1000);

	receive_tp_request_to_send(14);
	receive_tp_data_packet(1, OBJECT_POOL_TRANSFER_FUNCTION);
	EXPECT_LT(0.0f, workingSet.iop_load_percentage());
	EXPECT_TRUE(workingSet.is_object_pool_transfer_in_progress());
	receive_tp_data_packet(2, 0xFF);

	receive_tp_request_to_send(33);
	receive_tp_data_packet(1, EXTENDED_LOAD_VERSION_FUNCTION);
	EXPECT_FLOAT_EQ(0.0f, workingSet.iop_load_percentage());
	EXPECT_FALSE(workingSet.is_object_pool_transfer_in_progress());
	for (std::uint8_t sequenceNumber = 2; sequenceNumber <= 5; sequenceNumber++)
	{
		receive_tp_data_packet(sequenceNumber, 0xFF);
	}
	EXPECT_TRUE(CANNetworkManager::CANNetwork.get_active_transport_protocol_sessions(0).empty());
}

TEST_F(VirtualTerminalServerLoadProgressTest, ObjectPoolLoadProgressCountsOnlyObjectPoolTransferEtpSessions)
{
	VirtualTerminalServerManagedWorkingSet workingSet(client);
	workingSet.set_iop_size(100000);

	receive_etp_request_to_send(1786);
	receive_etp_first_data_packet(OBJECT_POOL_TRANSFER_FUNCTION);
	EXPECT_LT(0.0f, workingSet.iop_load_percentage());
	EXPECT_TRUE(workingSet.is_object_pool_transfer_in_progress());
	receive_etp_abort();

	receive_etp_request_to_send(1786);
	receive_etp_first_data_packet(EXTENDED_LOAD_VERSION_FUNCTION);
	EXPECT_FLOAT_EQ(0.0f, workingSet.iop_load_percentage());
	EXPECT_FALSE(workingSet.is_object_pool_transfer_in_progress());
	receive_etp_abort();
	EXPECT_TRUE(CANNetworkManager::CANNetwork.get_active_transport_protocol_sessions(0).empty());
}

/// @brief Builds an object pool with an object of each type whose state is written into a stored version
static std::vector<std::uint8_t> make_pool_with_changeable_objects()
{
	auto type = [](VirtualTerminalObjectType objectType) { return static_cast<std::uint8_t>(objectType); };

	// clang-format off
	return {
		// Working set 1, active mask 10, child container 20 at 5,6, language "en"
		0x01, 0x00, type(VirtualTerminalObjectType::WorkingSet), 0x05, 0x01, 0x0A, 0x00, 0x01, 0x00, 0x01, 0x14, 0x00, 0x05, 0x00, 0x06, 0x00, 'e', 'n',
		// Data mask 10, soft key mask 11, container 20 at 10,20 and output number 30 at 1,2
		0x0A, 0x00, type(VirtualTerminalObjectType::DataMask), 0x03, 0x0B, 0x00, 0x02, 0x00, 0x14, 0x00, 0x0A, 0x00, 0x14, 0x00, 0x1E, 0x00, 0x01, 0x00, 0x02, 0x00,
		// Soft key mask 11 with key 12
		0x0B, 0x00, type(VirtualTerminalObjectType::SoftKeyMask), 0x07, 0x01, 0x00, 0x0C, 0x00,
		// Key 12
		0x0C, 0x00, type(VirtualTerminalObjectType::Key), 0x08, 0x09, 0x00, 0x00,
		// Alarm mask 13
		0x0D, 0x00, type(VirtualTerminalObjectType::AlarmMask), 0x01, 0xFF, 0xFF, 0x01, 0x02, 0x00, 0x00,
		// Container 20 with input number 40 at 3,4
		0x14, 0x00, type(VirtualTerminalObjectType::Container), 0x64, 0x00, 0x32, 0x00, 0x00, 0x01, 0x00, 0x28, 0x00, 0x03, 0x00, 0x04, 0x00,
		// Button 21
		0x15, 0x00, type(VirtualTerminalObjectType::Button), 0x10, 0x00, 0x20, 0x00, 0x02, 0x03, 0x04, 0x00, 0x00, 0x00,
		// Input boolean 22
		0x16, 0x00, type(VirtualTerminalObjectType::InputBoolean), 0x01, 0x10, 0x00, 0x46, 0x00, 0xFF, 0xFF, 0x01, 0x01, 0x00,
		// Input string 23 "abcd"
		0x17, 0x00, type(VirtualTerminalObjectType::InputString), 0x50, 0x00, 0x10, 0x00, 0x01, 0x46, 0x00, 0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0x00, 0x04, 'a', 'b', 'c', 'd', 0x01, 0x00,
		// Output number 30, value 5, scale 1.0
		0x1E, 0x00, type(VirtualTerminalObjectType::OutputNumber), 0x50, 0x00, 0x10, 0x00, 0x01, 0x46, 0x00, 0x00, 0xFF, 0xFF, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x00,
		// Input number 40, value 7, range 0 to 100, scale 1.0
		0x28, 0x00, type(VirtualTerminalObjectType::InputNumber), 0x50, 0x00, 0x10, 0x00, 0x01, 0x46, 0x00, 0x00, 0xFF, 0xFF, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x01, 0x00,
		// Input list 41 with items 30 and 40
		0x29, 0x00, type(VirtualTerminalObjectType::InputList), 0x50, 0x00, 0x10, 0x00, 0xFF, 0xFF, 0x00, 0x02, 0x00, 0x00, 0x1E, 0x00, 0x28, 0x00,
		// Output string 42 "xyz"
		0x2A, 0x00, type(VirtualTerminalObjectType::OutputString), 0x50, 0x00, 0x10, 0x00, 0x01, 0x46, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x03, 0x00, 'x', 'y', 'z', 0x00,
		// Output list 43 with items 30 and 40
		0x2B, 0x00, type(VirtualTerminalObjectType::OutputList), 0x50, 0x00, 0x10, 0x00, 0xFF, 0xFF, 0x00, 0x02, 0x00, 0x1E, 0x00, 0x28, 0x00,
		// Output line 44
		0x2C, 0x00, type(VirtualTerminalObjectType::OutputLine), 0x47, 0x00, 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x00,
		// Output rectangle 45
		0x2D, 0x00, type(VirtualTerminalObjectType::OutputRectangle), 0x47, 0x00, 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x48, 0x00, 0x00,
		// Output ellipse 46
		0x2E, 0x00, type(VirtualTerminalObjectType::OutputEllipse), 0x47, 0x00, 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x00, 0xB4, 0x48, 0x00, 0x00,
		// Output polygon 47 with three points
		0x2F, 0x00, type(VirtualTerminalObjectType::OutputPolygon), 0x0A, 0x00, 0x0A, 0x00, 0x47, 0x00, 0x48, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x0A, 0x00,
		// Output meter 48, value 50
		0x30, 0x00, type(VirtualTerminalObjectType::OutputMeter), 0x20, 0x00, 0x01, 0x02, 0x03, 0x00, 0x04, 0x00, 0xB4, 0x00, 0x00, 0x64, 0x00, 0xFF, 0xFF, 0x32, 0x00, 0x00,
		// Output linear bar graph 49, value 50, target 80
		0x31, 0x00, type(VirtualTerminalObjectType::OutputLinearBarGraph), 0x10, 0x00, 0x40, 0x00, 0x01, 0x02, 0x00, 0x05, 0x00, 0x00, 0x64, 0x00, 0xFF, 0xFF, 0x32, 0x00, 0xFF, 0xFF, 0x50, 0x00, 0x00,
		// Output arched bar graph 50, value 50, target 80
		0x32, 0x00, type(VirtualTerminalObjectType::OutputArchedBarGraph), 0x40, 0x00, 0x40, 0x00, 0x01, 0x02, 0x00, 0x00, 0xB4, 0x08, 0x00, 0x00, 0x00, 0x64, 0x00, 0xFF, 0xFF, 0x32, 0x00, 0xFF, 0xFF, 0x50, 0x00, 0x00,
		// Number variable 60, value 42
		0x3C, 0x00, type(VirtualTerminalObjectType::NumberVariable), 0x2A, 0x00, 0x00, 0x00,
		// String variable 61 "hello"
		0x3D, 0x00, type(VirtualTerminalObjectType::StringVariable), 0x05, 0x00, 'h', 'e', 'l', 'l', 'o',
		// Font attributes 70
		0x46, 0x00, type(VirtualTerminalObjectType::FontAttributes), 0x01, 0x02, 0x00, 0x00, 0x00,
		// Line attributes 71
		0x47, 0x00, type(VirtualTerminalObjectType::LineAttributes), 0x01, 0x01, 0xFF, 0xFF, 0x00,
		// Fill attributes 72
		0x48, 0x00, type(VirtualTerminalObjectType::FillAttributes), 0x00, 0x01, 0xFF, 0xFF, 0x00,
		// Object pointer 73 to output number 30
		0x49, 0x00, type(VirtualTerminalObjectType::ObjectPointer), 0x1E, 0x00,
		// Key group 75 named by output string 42, with key 12
		0x4B, 0x00, type(VirtualTerminalObjectType::KeyGroup), 0x00, 0x2A, 0x00, 0xFF, 0xFF, 0x01, 0x00, 0x0C, 0x00
	};
	// clang-format on
}

/// @brief Parses an object pool into a working set
static void parse_pool(VirtualTerminalServerManagedWorkingSet &workingSet, const std::vector<std::uint8_t> &pool)
{
	workingSet.add_iop_raw_data(pool);
	workingSet.start_parsing_thread();
	workingSet.join_parsing_thread();
}

TEST(VirtualTerminalServerTest, StoredVersionOfAnUnchangedPoolIsThePoolAsTransferred)
{
	VirtualTerminalServerManagedWorkingSet workingSet;
	const auto pool = make_pool_with_changeable_objects();

	parse_pool(workingSet, pool);
	ASSERT_EQ(VirtualTerminalServerManagedWorkingSet::ObjectPoolProcessingThreadState::Joined, workingSet.get_object_pool_processing_state());
	ASSERT_NE(nullptr, workingSet.get_object_by_id(75));
	EXPECT_EQ(pool, workingSet.get_iop_raw_data_with_current_state(0));
}

TEST(VirtualTerminalServerTest, StoredVersionOfTheUnchangedVersion3TestPoolIsThePoolAsTransferred)
{
	VirtualTerminalServerManagedWorkingSet workingSet;
	const auto pool = test_helpers::read_vt3_test_pool();

	ASSERT_FALSE(pool.empty());
	parse_pool(workingSet, pool);
	ASSERT_NE(nullptr, workingSet.get_working_set_object());
	EXPECT_EQ(workingSet.get_iop_raw_data(0), workingSet.get_iop_raw_data_with_current_state(0));
}

TEST(VirtualTerminalServerTest, StoredVersionHasTheCurrentStateOfTheObjects)
{
	VirtualTerminalServerManagedWorkingSet workingSet;
	const auto pool = make_pool_with_changeable_objects();
	parse_pool(workingSet, pool);
	ASSERT_NE(nullptr, workingSet.get_object_by_id(75));

	std::static_pointer_cast<WorkingSet>(workingSet.get_object_by_id(1))->set_active_mask(13);
	workingSet.get_object_by_id(1)->offset_all_children_with_id(20, -2, 3);
	std::static_pointer_cast<DataMask>(workingSet.get_object_by_id(10))->set_soft_key_mask(NULL_OBJECT_ID);
	workingSet.get_object_by_id(10)->set_background_color(9);
	workingSet.get_object_by_id(10)->offset_all_children_with_id(30, 7, 8);
	std::static_pointer_cast<AlarmMask>(workingSet.get_object_by_id(13))->set_mask_priority(AlarmMask::Priority::High);
	std::static_pointer_cast<Container>(workingSet.get_object_by_id(20))->set_hidden(true);
	workingSet.get_object_by_id(20)->set_width(200);
	workingSet.get_object_by_id(21)->set_background_color(12);
	std::static_pointer_cast<InputBoolean>(workingSet.get_object_by_id(22))->set_value(0);
	std::static_pointer_cast<InputBoolean>(workingSet.get_object_by_id(22))->set_enabled(false);
	std::static_pointer_cast<InputString>(workingSet.get_object_by_id(23))->set_value("xy");
	std::static_pointer_cast<InputString>(workingSet.get_object_by_id(23))->set_enabled(false);
	std::static_pointer_cast<OutputNumber>(workingSet.get_object_by_id(30))->set_value(99);
	std::static_pointer_cast<OutputNumber>(workingSet.get_object_by_id(30))->set_scale(2.5f);
	std::static_pointer_cast<InputNumber>(workingSet.get_object_by_id(40))->set_value(50);
	ASSERT_TRUE(std::static_pointer_cast<InputList>(workingSet.get_object_by_id(41))->change_list_item(1, 42, workingSet.get_object_tree()));
	std::static_pointer_cast<InputList>(workingSet.get_object_by_id(41))->set_value(1);
	std::static_pointer_cast<OutputString>(workingSet.get_object_by_id(42))->set_value("q");
	ASSERT_TRUE(std::static_pointer_cast<OutputList>(workingSet.get_object_by_id(43))->change_list_item(0, 40, workingSet.get_object_tree()));
	workingSet.get_object_by_id(44)->set_height(30);
	std::static_pointer_cast<OutputRectangle>(workingSet.get_object_by_id(45))->set_fill_attributes(NULL_OBJECT_ID);
	std::static_pointer_cast<OutputEllipse>(workingSet.get_object_by_id(46))->set_end_angle(90);
	ASSERT_TRUE(std::static_pointer_cast<OutputPolygon>(workingSet.get_object_by_id(47))->change_point(1, 5, 6));
	std::static_pointer_cast<OutputMeter>(workingSet.get_object_by_id(48))->set_value(10);
	std::static_pointer_cast<OutputLinearBarGraph>(workingSet.get_object_by_id(49))->set_target_value(20);
	std::static_pointer_cast<OutputArchedBarGraph>(workingSet.get_object_by_id(50))->set_value(30);
	std::static_pointer_cast<NumberVariable>(workingSet.get_object_by_id(60))->set_value(1);
	std::static_pointer_cast<StringVariable>(workingSet.get_object_by_id(61))->set_value("hi");
	std::static_pointer_cast<FontAttributes>(workingSet.get_object_by_id(70))->set_colour(5);
	workingSet.get_object_by_id(71)->set_width(3);
	std::static_pointer_cast<ObjectPointer>(workingSet.get_object_by_id(73))->set_value(40);

	const auto stored = workingSet.get_iop_raw_data_with_current_state(0);
	ASSERT_EQ(pool.size(), stored.size());
	EXPECT_EQ(pool, workingSet.get_iop_raw_data(0));

	VirtualTerminalServerManagedWorkingSet loaded;
	parse_pool(loaded, stored);
	ASSERT_NE(nullptr, loaded.get_object_by_id(75));

	auto workingSetObject = std::static_pointer_cast<WorkingSet>(loaded.get_object_by_id(1));
	EXPECT_EQ(13, workingSetObject->get_active_mask());
	EXPECT_EQ(3, workingSetObject->get_child_x(0));
	EXPECT_EQ(9, workingSetObject->get_child_y(0));
	auto dataMask = std::static_pointer_cast<DataMask>(loaded.get_object_by_id(10));
	EXPECT_EQ(NULL_OBJECT_ID, dataMask->get_soft_key_mask());
	EXPECT_EQ(9, dataMask->get_background_color());
	EXPECT_EQ(10, dataMask->get_child_x(0));
	EXPECT_EQ(20, dataMask->get_child_y(0));
	EXPECT_EQ(8, dataMask->get_child_x(1));
	EXPECT_EQ(10, dataMask->get_child_y(1));
	EXPECT_EQ(AlarmMask::Priority::High, std::static_pointer_cast<AlarmMask>(loaded.get_object_by_id(13))->get_mask_priority());
	EXPECT_TRUE(std::static_pointer_cast<Container>(loaded.get_object_by_id(20))->get_hidden());
	EXPECT_EQ(200, loaded.get_object_by_id(20)->get_width());
	EXPECT_EQ(12, loaded.get_object_by_id(21)->get_background_color());
	EXPECT_EQ(0, std::static_pointer_cast<InputBoolean>(loaded.get_object_by_id(22))->get_value());
	EXPECT_FALSE(std::static_pointer_cast<InputBoolean>(loaded.get_object_by_id(22))->get_enabled());
	EXPECT_EQ("xy  ", std::static_pointer_cast<InputString>(loaded.get_object_by_id(23))->get_value());
	EXPECT_FALSE(std::static_pointer_cast<InputString>(loaded.get_object_by_id(23))->get_enabled());
	EXPECT_EQ(99U, std::static_pointer_cast<OutputNumber>(loaded.get_object_by_id(30))->get_value());
	EXPECT_FLOAT_EQ(2.5f, std::static_pointer_cast<OutputNumber>(loaded.get_object_by_id(30))->get_scale());
	EXPECT_EQ(50U, std::static_pointer_cast<InputNumber>(loaded.get_object_by_id(40))->get_value());
	EXPECT_EQ(42, loaded.get_object_by_id(41)->get_child_id(1));
	EXPECT_EQ(1, std::static_pointer_cast<InputList>(loaded.get_object_by_id(41))->get_value());
	EXPECT_EQ("q  ", std::static_pointer_cast<OutputString>(loaded.get_object_by_id(42))->get_value());
	EXPECT_EQ(40, loaded.get_object_by_id(43)->get_child_id(0));
	EXPECT_EQ(30, loaded.get_object_by_id(44)->get_height());
	EXPECT_EQ(NULL_OBJECT_ID, std::static_pointer_cast<OutputRectangle>(loaded.get_object_by_id(45))->get_fill_attributes());
	EXPECT_EQ(90, std::static_pointer_cast<OutputEllipse>(loaded.get_object_by_id(46))->get_end_angle());
	EXPECT_EQ(5, std::static_pointer_cast<OutputPolygon>(loaded.get_object_by_id(47))->get_point(1).xValue);
	EXPECT_EQ(6, std::static_pointer_cast<OutputPolygon>(loaded.get_object_by_id(47))->get_point(1).yValue);
	EXPECT_EQ(10, std::static_pointer_cast<OutputMeter>(loaded.get_object_by_id(48))->get_value());
	EXPECT_EQ(20, std::static_pointer_cast<OutputLinearBarGraph>(loaded.get_object_by_id(49))->get_target_value());
	EXPECT_EQ(30, std::static_pointer_cast<OutputArchedBarGraph>(loaded.get_object_by_id(50))->get_value());
	EXPECT_EQ(1U, std::static_pointer_cast<NumberVariable>(loaded.get_object_by_id(60))->get_value());
	EXPECT_EQ("hi   ", std::static_pointer_cast<StringVariable>(loaded.get_object_by_id(61))->get_value());
	EXPECT_EQ(5, std::static_pointer_cast<FontAttributes>(loaded.get_object_by_id(70))->get_colour());
	EXPECT_EQ(3, loaded.get_object_by_id(71)->get_width());
	EXPECT_EQ(40, std::static_pointer_cast<ObjectPointer>(loaded.get_object_by_id(73))->get_value());
}

TEST(VirtualTerminalServerTest, StoredVersionPadsAWideStringWithWideSpaces)
{
	VirtualTerminalServerManagedWorkingSet workingSet;
	const std::vector<std::uint8_t> pool = {
		0x3D, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::StringVariable), 0x06, 0x00, 0xFF, 0xFE, 'a', 0x00, 'b', 0x00
	};
	parse_pool(workingSet, pool);
	ASSERT_NE(nullptr, workingSet.get_object_by_id(61));

	std::static_pointer_cast<StringVariable>(workingSet.get_object_by_id(61))->set_value(std::string("\xFF\xFE"
	                                                                                                 "c\0",
	                                                                                                 4));

	const std::vector<std::uint8_t> expected = {
		0x3D, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::StringVariable), 0x06, 0x00, 0xFF, 0xFE, 'c', 0x00, ' ', 0x00
	};
	EXPECT_EQ(expected, workingSet.get_iop_raw_data_with_current_state(0));
}

TEST(VirtualTerminalServerTest, StoredVersionKeepsTheDataItCannotParseAsTransferred)
{
	VirtualTerminalServerManagedWorkingSet workingSet;
	const std::vector<std::uint8_t> pool = {
		0x3C, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable), 0x2A, 0x00, 0x00, 0x00, 0x3D, 0x00, 0xEE, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07
	};
	workingSet.add_iop_raw_data(pool);

	// Nothing was parsed, so the first record keeps its value, and the record that can't be parsed is copied
	EXPECT_EQ(pool, workingSet.get_iop_raw_data_with_current_state(0));
}

TEST(VirtualTerminalServerTest, StoredVersionKeepsTheTrailingPadding)
{
	VirtualTerminalServerManagedWorkingSet workingSet;
	const std::vector<std::uint8_t> pool = {
		0x3C, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable), 0x2A, 0x00, 0x00, 0x00, 0xFF
	};
	workingSet.add_iop_raw_data(pool);
	workingSet.start_parsing_thread();
	workingSet.join_parsing_thread();
	ASSERT_NE(nullptr, workingSet.get_object_by_id(60));
	std::static_pointer_cast<NumberVariable>(workingSet.get_object_by_id(60))->set_value(7);

	const auto &transferred = workingSet.get_iop_raw_data(0);
	std::vector<std::uint8_t> expected = transferred;
	expected[3] = 0x07;
	EXPECT_EQ(expected, workingSet.get_iop_raw_data_with_current_state(0));
}

TEST(VirtualTerminalServerTest, StoredVersionHasTheCurrentObjectLabels)
{
	VirtualTerminalServerManagedWorkingSet workingSet;
	// Object label reference list 80 labelling objects 1 and 2 with string variables 3 and 4, font type 0 and no graphic
	const std::vector<std::uint8_t> pool = {
		0x50, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::ObjectLabelRefrenceList), 0x02, 0x00, 0x01, 0x00, 0x03, 0x00, 0x00, 0xFF, 0xFF, 0x02, 0x00, 0x04, 0x00, 0x00, 0xFF, 0xFF
	};
	workingSet.add_iop_raw_data(pool);
	workingSet.start_parsing_thread();
	workingSet.join_parsing_thread();
	auto labelList = std::static_pointer_cast<ObjectLabelReferenceList>(workingSet.get_object_by_id(80));
	ASSERT_NE(nullptr, labelList);
	EXPECT_EQ(pool, workingSet.get_iop_raw_data_with_current_state(0));

	ASSERT_TRUE(labelList->change_label(ObjectLabelReferenceList::ObjectLabel(2, NULL_OBJECT_ID, 1, 5)));

	std::vector<std::uint8_t> expected = pool;
	expected[14] = 0xFF;
	expected[15] = 0xFF;
	expected[16] = 0x01;
	expected[17] = 0x05;
	expected[18] = 0x00;
	EXPECT_EQ(expected, workingSet.get_iop_raw_data_with_current_state(0));
}
