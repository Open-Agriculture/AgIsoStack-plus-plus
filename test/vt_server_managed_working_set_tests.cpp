#include <gtest/gtest.h>

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_general_parameter_group_numbers.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/isobus_virtual_terminal_base.hpp"
#include "isobus/isobus/isobus_virtual_terminal_server_managed_working_set.hpp"

#include "helpers/control_function_helpers.hpp"
#include "helpers/messaging_helpers.hpp"
#include "helpers/test_fixture.hpp"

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

TEST(VirtualTerminalServerTest, ObjectOfAnotherTypeDoesNotReplaceAnObject)
{
	// Container 1 (10x10), then a Number Variable with the same ID
	std::vector<std::uint8_t> pool = { 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container), 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable), 0x2A, 0x00, 0x00, 0x00 };

	VirtualTerminalServerManagedWorkingSet workingSet;
	EXPECT_FALSE(workingSet.parse_iop_into_objects(pool.data(), static_cast<std::uint32_t>(pool.size())));
	EXPECT_EQ(1u, workingSet.get_object_pool_faulting_object_id());
	ASSERT_NE(nullptr, workingSet.get_object_by_id(1));
	EXPECT_EQ(VirtualTerminalObjectType::Container, workingSet.get_object_by_id(1)->get_object_type());

	// A Container with the same ID still replaces it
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
