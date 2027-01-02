//================================================================================================
/// @file vt_object_tests.cpp
///
/// @brief Unit tests for the various VT objects
/// @author Adrian Del Grosso
///
/// @copyright 2023 The Open-Agriculture Developers
//================================================================================================
#include <gtest/gtest.h>

#include "isobus/isobus/isobus_virtual_terminal_objects.hpp"

using namespace isobus;

static void run_baseline_tests(VTObject *objectUnderTest)
{
	ASSERT_NE(nullptr, objectUnderTest);
	EXPECT_EQ(objectUnderTest->get_background_color(), 0);
	EXPECT_EQ(objectUnderTest->get_number_children(), 0);
	EXPECT_EQ(objectUnderTest->get_id(), NULL_OBJECT_ID);
	EXPECT_EQ(objectUnderTest->get_height(), 0);
	EXPECT_EQ(objectUnderTest->get_width(), 0);
	EXPECT_NE(objectUnderTest->get_minumum_object_length(), 0);

	objectUnderTest->set_background_color(9);
	EXPECT_EQ(objectUnderTest->get_background_color(), 9);
	objectUnderTest->set_height(100);
	EXPECT_EQ(objectUnderTest->get_height(), 100);
	objectUnderTest->set_width(200);
	EXPECT_EQ(objectUnderTest->get_width(), 200);
	objectUnderTest->add_child(300, 0, 0);
	EXPECT_EQ(objectUnderTest->get_number_children(), 1);
	ASSERT_NO_THROW(objectUnderTest->get_child_id(0));
	EXPECT_EQ(objectUnderTest->get_child_id(0), 300);
	objectUnderTest->remove_child(300, 0, 0);
	EXPECT_EQ(objectUnderTest->get_number_children(), 0);
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, WorkingSetTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	VTColourTable colourTable;
	auto ws = std::make_shared<WorkingSet>();

	run_baseline_tests(ws.get());
	EXPECT_EQ(ws->get_active_mask(), 0xFFFF);
	EXPECT_EQ(ws->get_active_mask(), 0xFFFF);
	EXPECT_FALSE(ws->get_selectable());
	EXPECT_EQ(ws->get_object_type(), VirtualTerminalObjectType::WorkingSet);

	ws->set_active_mask(1234);
	EXPECT_EQ(ws->get_active_mask(), 1234);
	ws->set_selectable(true);
	EXPECT_TRUE(ws->get_selectable());

	ws->set_background_color(41);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	EXPECT_FALSE(ws->set_attribute(static_cast<std::uint8_t>(WorkingSet::AttributeName::ActiveMask), 4321, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	EXPECT_EQ(ws->get_active_mask(), 1234);

	error = VTObject::AttributeError::AnyOtherError;
	EXPECT_FALSE(ws->set_attribute(static_cast<std::uint8_t>(WorkingSet::AttributeName::Selectable), 0, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	EXPECT_TRUE(ws->get_selectable());

	error = VTObject::AttributeError::AnyOtherError;
	EXPECT_FALSE(ws->set_attribute(static_cast<std::uint8_t>(WorkingSet::AttributeName::BackgroundColour), 0, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	EXPECT_EQ(ws->get_background_color(), 41);

	// Setting the type attribute should always fail
	EXPECT_FALSE(ws->set_attribute(static_cast<std::uint8_t>(WorkingSet::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(ws->set_attribute(static_cast<std::uint8_t>(WorkingSet::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Test the validity checker
	EXPECT_FALSE(ws->get_is_valid(objects));
	ws->set_id(10);
	objects[ws->get_id()] = ws;
	EXPECT_TRUE(ws->get_is_valid(objects));

	// Add a valid object, a container
	auto container = std::make_shared<Container>();
	container->set_id(20);
	objects[container->get_id()] = container;
	ws->add_child(container->get_id(), 0, 0);
	EXPECT_TRUE(ws->get_is_valid(objects));

	// Add an invalid object, a Key
	auto key = std::make_shared<Key>();
	key->set_id(30);
	objects[key->get_id()] = key;
	ws->add_child(key->get_id(), 0, 0);
	EXPECT_FALSE(ws->get_is_valid(objects));

	// Test some basic colour table stuff
	auto white = colourTable.get_colour(1);
	EXPECT_NEAR(white.r, 1.0f, 0.0001f);
	EXPECT_NEAR(white.g, 1.0f, 0.0001f);
	EXPECT_NEAR(white.b, 1.0f, 0.0001f);

	// Change white to be some other random colour
	colourTable.set_colour(1, { 0.5f, 0.5f, 0.5f });
	white = colourTable.get_colour(1);
	EXPECT_NEAR(white.r, 0.5f, 0.0001f);
	EXPECT_NEAR(white.g, 0.5f, 0.0001f);
	EXPECT_NEAR(white.b, 0.5f, 0.0001f);

	// Test getting all attributes
	std::uint32_t testValue = 0;
	EXPECT_TRUE(ws->get_attribute(static_cast<std::uint8_t>(WorkingSet::AttributeName::ActiveMask), testValue));
	EXPECT_EQ(testValue, 1234);

	EXPECT_TRUE(ws->get_attribute(static_cast<std::uint8_t>(WorkingSet::AttributeName::Selectable), testValue));
	EXPECT_EQ(testValue, 1);

	EXPECT_TRUE(ws->get_attribute(static_cast<std::uint8_t>(WorkingSet::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 41);

	EXPECT_TRUE(ws->get_attribute(static_cast<std::uint8_t>(WorkingSet::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::WorkingSet));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, DataMaskTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	DataMask mask;

	run_baseline_tests(&mask);
	EXPECT_EQ(mask.get_object_type(), VirtualTerminalObjectType::DataMask);

	// Test data mask background colour
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	mask.set_background_color(10);
	EXPECT_EQ(mask.get_background_color(), 10);
	EXPECT_TRUE(mask.set_attribute(static_cast<std::uint8_t>(DataMask::AttributeName::BackgroundColour), 20, objects, error));
	EXPECT_EQ(mask.get_background_color(), 20);

	// Setting the type attribute should always fail
	EXPECT_FALSE(mask.set_attribute(static_cast<std::uint8_t>(DataMask::AttributeName::Type), 4, objects, error));

	// We expect there to normally be some kind of object that goes around
	// and adds things to the object map.  We'll simulate that here.
	//
	// Test adding a soft key mask and changing it
	// We'll make a new shared pointer to an data mask
	auto dataMask2 = std::make_shared<DataMask>();
	dataMask2->set_id(1); // Arbitrary ID
	objects[dataMask2->get_id()] = dataMask2;

	// Let's add a soft key mask to the alarm mask
	auto softKeyMask = std::make_shared<SoftKeyMask>();
	softKeyMask->set_id(100);
	dataMask2->add_child(softKeyMask->get_id(), 0, 0);
	objects[softKeyMask->get_id()] = softKeyMask;

	// now let's make a different soft key mask that we'll use to replace the old one
	auto softKeyMask2 = std::make_shared<SoftKeyMask>();
	softKeyMask2->set_id(200);
	objects[softKeyMask2->get_id()] = softKeyMask2;

	EXPECT_TRUE(dataMask2->get_is_valid(objects));

	// Add an invalid object, another data mask
	auto dataMask3 = std::make_shared<DataMask>();
	dataMask3->set_id(2); // Arbitrary ID
	objects[dataMask3->get_id()] = dataMask3;
	dataMask2->add_child(dataMask3->get_id(), 0, 0);
	EXPECT_FALSE(dataMask2->get_is_valid(objects));

	// Take this opportunity to check that getting an object by ID works in the base class
	auto testObject = softKeyMask2->get_object_by_id(200, objects);
	ASSERT_NE(nullptr, testObject);
	EXPECT_EQ(200, testObject->get_id());

	EXPECT_TRUE(dataMask2->set_attribute(static_cast<std::uint8_t>(DataMask::AttributeName::SoftKeyMask), 200, objects, error));
	EXPECT_EQ(dataMask2->get_soft_key_mask(), 200);
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Try changing the soft key mask to the other one, which is ID 100
	EXPECT_TRUE(dataMask2->change_soft_key_mask(100, objects));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(dataMask2->set_attribute(static_cast<std::uint8_t>(DataMask::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Test setting and getting all attributes
	std::uint32_t testValue = 0;
	EXPECT_TRUE(dataMask2->set_attribute(static_cast<std::uint8_t>(DataMask::AttributeName::BackgroundColour), 41, objects, error));
	EXPECT_TRUE(dataMask2->get_attribute(static_cast<std::uint8_t>(DataMask::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 41);

	EXPECT_FALSE(dataMask2->set_attribute(static_cast<std::uint8_t>(DataMask::AttributeName::SoftKeyMask), 50, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_TRUE(dataMask2->get_attribute(static_cast<std::uint8_t>(DataMask::AttributeName::SoftKeyMask), testValue));
	EXPECT_EQ(testValue, 100);

	EXPECT_TRUE(dataMask2->get_attribute(static_cast<std::uint8_t>(DataMask::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::DataMask));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ContainerTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	Container container;

	run_baseline_tests(&container);
	EXPECT_EQ(container.get_object_type(), VirtualTerminalObjectType::Container);

	EXPECT_EQ(container.get_hidden(), false);
	container.set_hidden(true);
	EXPECT_EQ(container.get_hidden(), true);

	// Check read only attributes
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	container.set_attribute(static_cast<std::uint8_t>(Container::AttributeName::Hidden), 0, objects, error);
	EXPECT_NE(0, static_cast<std::uint8_t>(error));
	container.set_attribute(static_cast<std::uint8_t>(Container::AttributeName::Height), 50, objects, error);
	EXPECT_NE(0, static_cast<std::uint8_t>(error));
	container.set_attribute(static_cast<std::uint8_t>(Container::AttributeName::Width), 50, objects, error);
	EXPECT_NE(0, static_cast<std::uint8_t>(error));
	EXPECT_TRUE(container.get_hidden());
	EXPECT_NE(50, container.get_width());
	EXPECT_NE(50, container.get_height());

	// Setting the type attribute should always fail
	EXPECT_FALSE(container.set_attribute(static_cast<std::uint8_t>(Container::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(container.set_attribute(static_cast<std::uint8_t>(Container::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Take this opportunity to test child object offsets and pop_child
	container.add_child(100, 10, 20);
	container.set_child_x(0, 50);
	container.set_child_y(0, 60);
	EXPECT_EQ(container.get_child_x(0), 50);
	EXPECT_EQ(container.get_child_y(0), 60);
	container.pop_child();
	EXPECT_EQ(container.get_number_children(), 0);

	container.set_id(100);

	// Add a valid child object, a Button
	auto button = std::make_shared<Button>();
	button->set_id(200);
	objects[button->get_id()] = button;
	container.add_child(button->get_id(), 0, 0);
	EXPECT_TRUE(container.get_is_valid(objects));

	// Add an invalid object, a data mask
	auto dataMask = std::make_shared<DataMask>();
	dataMask->set_id(300);
	objects[dataMask->get_id()] = dataMask;
	container.add_child(dataMask->get_id(), 0, 0);
	EXPECT_FALSE(container.get_is_valid(objects));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(container.get_attribute(static_cast<std::uint8_t>(Container::AttributeName::Hidden), testValue));
	EXPECT_EQ(testValue, 1);

	EXPECT_TRUE(container.get_attribute(static_cast<std::uint8_t>(Container::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 200);

	EXPECT_TRUE(container.get_attribute(static_cast<std::uint8_t>(Container::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 100);

	EXPECT_TRUE(container.get_attribute(static_cast<std::uint8_t>(Container::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::Container));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, AlarmMaskTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	AlarmMask alarmMask;

	run_baseline_tests(&alarmMask);
	EXPECT_EQ(alarmMask.get_object_type(), VirtualTerminalObjectType::AlarmMask);

	// We expect there to normally be some kind of objec that goes around
	// and adds things to the object map.  We'll simulate that here.

	// We'll make a new shared pointer to an alarm mask
	auto alarmMask2 = std::make_shared<AlarmMask>();
	alarmMask2->set_id(1); // Arbitrary ID
	objects[alarmMask2->get_id()] = alarmMask2;

	// Let's add a soft key mask to the alarm mask
	auto softKeyMask = std::make_shared<SoftKeyMask>();
	softKeyMask->set_id(100);
	alarmMask2->add_child(softKeyMask->get_id(), 0, 0);
	objects[softKeyMask->get_id()] = softKeyMask;

	// now let's make a different soft key mask that we'll use to replace the old one
	auto softKeyMask2 = std::make_shared<SoftKeyMask>();
	softKeyMask2->set_id(200);
	objects[softKeyMask2->get_id()] = softKeyMask2;

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	EXPECT_TRUE(alarmMask2->set_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::SoftKeyMask), 200, objects, error));
	EXPECT_EQ(alarmMask2->get_soft_key_mask(), 200);

	// Test alarm mask priority
	alarmMask2->set_mask_priority(AlarmMask::Priority::Medium);
	EXPECT_EQ(alarmMask2->get_mask_priority(), AlarmMask::Priority::Medium);
	EXPECT_TRUE(alarmMask2->set_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::Priority), static_cast<std::uint8_t>(AlarmMask::Priority::High), objects, error));
	EXPECT_EQ(alarmMask2->get_mask_priority(), AlarmMask::Priority::High);

	// Test alarm mask acoustic signal
	alarmMask2->set_signal_priority(AlarmMask::AcousticSignal::Medium);
	EXPECT_EQ(alarmMask2->get_signal_priority(), AlarmMask::AcousticSignal::Medium);
	EXPECT_TRUE(alarmMask2->set_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::AcousticSignal), static_cast<std::uint8_t>(AlarmMask::AcousticSignal::Highest), objects, error));
	EXPECT_EQ(alarmMask2->get_signal_priority(), AlarmMask::AcousticSignal::Highest);

	// Test alarm mask acoustic signal with an invalid value
	alarmMask2->set_signal_priority(AlarmMask::AcousticSignal::Medium);
	EXPECT_EQ(alarmMask2->get_signal_priority(), AlarmMask::AcousticSignal::Medium);
	EXPECT_FALSE(alarmMask2->set_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::AcousticSignal), 999, objects, error));
	EXPECT_EQ(alarmMask2->get_signal_priority(), AlarmMask::AcousticSignal::Medium);

	// Test alarm mask background colour
	alarmMask2->set_background_color(10);
	EXPECT_EQ(alarmMask2->get_background_color(), 10);
	EXPECT_TRUE(alarmMask2->set_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::BackgroundColour), 20, objects, error));
	EXPECT_EQ(alarmMask2->get_background_color(), 20);

	// Test the validator
	EXPECT_TRUE(alarmMask2->get_is_valid(objects));

	// Add an invalid object, another Alarm Mask
	auto alarmMask3 = std::make_shared<AlarmMask>();
	alarmMask3->set_id(2); // Arbitrary ID
	objects[alarmMask3->get_id()] = alarmMask3;
	alarmMask2->add_child(alarmMask3->get_id(), 0, 0);
	EXPECT_FALSE(alarmMask2->get_is_valid(objects));

	// Setting the type attribute should always fail
	EXPECT_FALSE(alarmMask2->set_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(alarmMask2->set_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	EXPECT_FALSE(alarmMask2->set_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::Priority), 3, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(alarmMask2->set_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::AcousticSignal), 4, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);

	// Attempt to change the soft key mask to the other one, which is ID 100
	EXPECT_TRUE(alarmMask2->change_soft_key_mask(100, objects));
	EXPECT_FALSE(alarmMask2->set_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::SoftKeyMask), 300, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_EQ(100, alarmMask2->get_soft_key_mask());

	std::uint32_t testValue = 0;
	EXPECT_TRUE(alarmMask2->get_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::SoftKeyMask), testValue));
	EXPECT_EQ(testValue, 100);

	EXPECT_TRUE(alarmMask2->get_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::Priority), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(AlarmMask::Priority::High));

	EXPECT_TRUE(alarmMask2->get_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::AcousticSignal), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(AlarmMask::AcousticSignal::Medium));

	EXPECT_TRUE(alarmMask2->get_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 20);

	EXPECT_TRUE(alarmMask2->get_attribute(static_cast<std::uint8_t>(AlarmMask::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::AlarmMask));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ContainerIsAValidChildWhereTheStandardAllowsIt)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;

	auto container = std::make_shared<Container>();
	container->set_id(100);
	objects[container->get_id()] = container;

	auto dataMask = std::make_shared<DataMask>();
	dataMask->set_id(1);
	dataMask->add_child(container->get_id(), 0, 0);
	objects[dataMask->get_id()] = dataMask;
	EXPECT_TRUE(dataMask->get_is_valid(objects));

	auto alarmMask = std::make_shared<AlarmMask>();
	alarmMask->set_id(2);
	alarmMask->add_child(container->get_id(), 0, 0);
	objects[alarmMask->get_id()] = alarmMask;
	EXPECT_TRUE(alarmMask->get_is_valid(objects));

	auto auxiliaryFunction = std::make_shared<AuxiliaryFunctionType2>();
	auxiliaryFunction->set_id(3);
	auxiliaryFunction->add_child(container->get_id(), 0, 0);
	objects[auxiliaryFunction->get_id()] = auxiliaryFunction;
	EXPECT_TRUE(auxiliaryFunction->get_is_valid(objects));

	auto auxiliaryInput = std::make_shared<AuxiliaryInputType2>();
	auxiliaryInput->set_id(4);
	auxiliaryInput->add_child(container->get_id(), 0, 0);
	objects[auxiliaryInput->get_id()] = auxiliaryInput;
	EXPECT_TRUE(auxiliaryInput->get_is_valid(objects));

	// The version 1 auxiliary objects predate containers, so they must still reject one
	auto legacyAuxiliaryFunction = std::make_shared<AuxiliaryFunctionType1>();
	legacyAuxiliaryFunction->set_id(5);
	legacyAuxiliaryFunction->add_child(container->get_id(), 0, 0);
	objects[legacyAuxiliaryFunction->get_id()] = legacyAuxiliaryFunction;
	EXPECT_FALSE(legacyAuxiliaryFunction->get_is_valid(objects));

	auto legacyAuxiliaryInput = std::make_shared<AuxiliaryInputType1>();
	legacyAuxiliaryInput->set_id(6);
	legacyAuxiliaryInput->add_child(container->get_id(), 0, 0);
	objects[legacyAuxiliaryInput->get_id()] = legacyAuxiliaryInput;
	EXPECT_FALSE(legacyAuxiliaryInput->get_is_valid(objects));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, SoftKeyMaskTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto softKeyMask = std::make_shared<SoftKeyMask>();

	run_baseline_tests(softKeyMask.get());
	EXPECT_EQ(softKeyMask->get_object_type(), VirtualTerminalObjectType::SoftKeyMask);

	// Test soft key mask background colour
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	softKeyMask->set_background_color(10);
	EXPECT_EQ(softKeyMask->get_background_color(), 10);
	EXPECT_TRUE(softKeyMask->set_attribute(static_cast<std::uint8_t>(SoftKeyMask::AttributeName::BackgroundColour), 20, objects, error));
	EXPECT_EQ(softKeyMask->get_background_color(), 20);

	// Setting the type attribute should always fail
	EXPECT_FALSE(softKeyMask->set_attribute(static_cast<std::uint8_t>(SoftKeyMask::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(softKeyMask->set_attribute(static_cast<std::uint8_t>(SoftKeyMask::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	softKeyMask->set_id(100);
	objects[softKeyMask->get_id()] = softKeyMask;

	EXPECT_TRUE(softKeyMask->get_is_valid(objects));

	// Add an invalid object, a container
	auto container = std::make_shared<Container>();
	container->set_id(200);
	objects[container->get_id()] = container;
	softKeyMask->add_child(container->get_id(), 0, 0);
	EXPECT_FALSE(softKeyMask->get_is_valid(objects));
	softKeyMask->remove_child(200, 0, 0);

	// Add a valid object, a Key
	auto key = std::make_shared<Key>();
	key->set_id(300);
	objects[key->get_id()] = key;
	softKeyMask->add_child(key->get_id(), 0, 0);
	EXPECT_TRUE(softKeyMask->get_is_valid(objects));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(softKeyMask->get_attribute(static_cast<std::uint8_t>(SoftKeyMask::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 20);

	EXPECT_TRUE(softKeyMask->get_attribute(static_cast<std::uint8_t>(SoftKeyMask::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::SoftKeyMask));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, SoftKeyTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto softKey = std::make_shared<Key>();

	run_baseline_tests(softKey.get());
	EXPECT_EQ(softKey->get_object_type(), VirtualTerminalObjectType::Key);

	softKey->set_key_code(46);
	EXPECT_EQ(softKey->get_key_code(), 46);

	// Test key background colour
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	softKey->set_background_color(10);
	EXPECT_EQ(softKey->get_background_color(), 10);
	EXPECT_TRUE(softKey->set_attribute(static_cast<std::uint8_t>(Key::AttributeName::BackgroundColour), 20, objects, error));
	EXPECT_EQ(softKey->get_background_color(), 20);

	// Test key code attribute
	EXPECT_TRUE(softKey->set_attribute(static_cast<std::uint8_t>(Key::AttributeName::KeyCode), 16, objects, error));
	EXPECT_EQ(softKey->get_key_code(), 16);

	// Setting the type attribute should always fail
	EXPECT_FALSE(softKey->set_attribute(static_cast<std::uint8_t>(Key::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(softKey->set_attribute(static_cast<std::uint8_t>(Key::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Key code 0 is reserved
	EXPECT_FALSE(softKey->set_attribute(static_cast<std::uint8_t>(Key::AttributeName::KeyCode), 0, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_TRUE(softKey->set_attribute(static_cast<std::uint8_t>(Key::AttributeName::KeyCode), 16, objects, error));
	EXPECT_EQ(16, softKey->get_key_code());

	// Only the attribute's own byte is read
	EXPECT_TRUE(softKey->set_attribute(static_cast<std::uint8_t>(Key::AttributeName::KeyCode), 0x00000101, objects, error));
	EXPECT_EQ(1, softKey->get_key_code());
	EXPECT_FALSE(softKey->set_attribute(static_cast<std::uint8_t>(Key::AttributeName::KeyCode), 0x00000100, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_EQ(1, softKey->get_key_code());
	EXPECT_TRUE(softKey->set_attribute(static_cast<std::uint8_t>(Key::AttributeName::KeyCode), 16, objects, error));

	softKey->set_id(100);
	objects[softKey->get_id()] = softKey;

	// Add a valid child, a picture graphic
	auto pictureGraphic = std::make_shared<PictureGraphic>();
	pictureGraphic->set_id(200);
	objects[pictureGraphic->get_id()] = pictureGraphic;
	softKey->add_child(pictureGraphic->get_id(), 0, 0);
	EXPECT_TRUE(softKey->get_is_valid(objects));

	// Add an invalid object, a data mask
	auto dataMask = std::make_shared<DataMask>();
	dataMask->set_id(300);
	objects[dataMask->get_id()] = dataMask;
	softKey->add_child(dataMask->get_id(), 0, 0);
	EXPECT_FALSE(softKey->get_is_valid(objects));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(softKey->get_attribute(static_cast<std::uint8_t>(Key::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 20);

	EXPECT_TRUE(softKey->get_attribute(static_cast<std::uint8_t>(Key::AttributeName::KeyCode), testValue));
	EXPECT_EQ(testValue, 16);

	EXPECT_TRUE(softKey->get_attribute(static_cast<std::uint8_t>(Key::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::Key));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ButtonTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto button = std::make_shared<Button>();

	run_baseline_tests(button.get());
	EXPECT_EQ(button->get_object_type(), VirtualTerminalObjectType::Button);

	// Test button background colour
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	button->set_background_color(10);
	EXPECT_EQ(button->get_background_color(), 10);
	EXPECT_TRUE(button->set_attribute(static_cast<std::uint8_t>(Button::AttributeName::BackgroundColour), 20, objects, error));
	EXPECT_EQ(button->get_background_color(), 20);

	// Test button code attribute
	EXPECT_TRUE(button->set_attribute(static_cast<std::uint8_t>(Button::AttributeName::KeyCode), 16, objects, error));
	EXPECT_EQ(button->get_key_code(), 16);

	// Setting the type attribute should always fail
	EXPECT_FALSE(button->set_attribute(static_cast<std::uint8_t>(Button::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(button->set_attribute(static_cast<std::uint8_t>(Button::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Test button width attribute
	EXPECT_TRUE(button->set_attribute(static_cast<std::uint8_t>(Button::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(button->get_width(), 50);

	// Test Button height attribute
	EXPECT_TRUE(button->set_attribute(static_cast<std::uint8_t>(Button::AttributeName::Height), 50, objects, error));
	EXPECT_EQ(button->get_height(), 50);

	// Test Button border colour attribute
	EXPECT_TRUE(button->set_attribute(static_cast<std::uint8_t>(Button::AttributeName::BorderColour), 75, objects, error));
	EXPECT_EQ(button->get_border_colour(), 75);

	// Test Options attribute
	EXPECT_TRUE(button->set_attribute(static_cast<std::uint8_t>(Button::AttributeName::Options), 0x01, objects, error));
	EXPECT_EQ(button->get_option(Button::Options::Latchable), true);

	button->set_option(Button::Options::NoBorder, true);
	EXPECT_TRUE(button->get_option(Button::Options::NoBorder));
	button->set_option(Button::Options::NoBorder, false);
	EXPECT_FALSE(button->get_option(Button::Options::NoBorder));

	button->set_id(100);
	objects[button->get_id()] = button;

	// Add a valid child, a picture graphic
	auto pictureGraphic = std::make_shared<PictureGraphic>();
	pictureGraphic->set_id(200);
	objects[pictureGraphic->get_id()] = pictureGraphic;
	button->add_child(pictureGraphic->get_id(), 0, 0);
	EXPECT_TRUE(button->get_is_valid(objects));

	// Add an invalid object, a data mask
	auto dataMask = std::make_shared<DataMask>();
	dataMask->set_id(300);
	objects[dataMask->get_id()] = dataMask;
	button->add_child(dataMask->get_id(), 0, 0);
	EXPECT_FALSE(button->get_is_valid(objects));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(button->get_attribute(static_cast<std::uint8_t>(Button::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 20);

	EXPECT_TRUE(button->get_attribute(static_cast<std::uint8_t>(Button::AttributeName::KeyCode), testValue));
	EXPECT_EQ(testValue, 16);

	EXPECT_TRUE(button->get_attribute(static_cast<std::uint8_t>(Button::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(button->get_attribute(static_cast<std::uint8_t>(Button::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(button->get_attribute(static_cast<std::uint8_t>(Button::AttributeName::BorderColour), testValue));
	EXPECT_EQ(testValue, 75);

	EXPECT_TRUE(button->get_attribute(static_cast<std::uint8_t>(Button::AttributeName::Options), testValue));
	EXPECT_EQ(testValue, 0x01);

	EXPECT_TRUE(button->get_attribute(static_cast<std::uint8_t>(Button::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::Button));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, KeyGroupTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto keyGroup = std::make_shared<KeyGroup>();
	auto testName = std::make_shared<OutputString>();

	run_baseline_tests(keyGroup.get());
	EXPECT_EQ(keyGroup->get_object_type(), VirtualTerminalObjectType::KeyGroup);

	keyGroup->set_id(100);
	objects[keyGroup->get_id()] = keyGroup;
	EXPECT_EQ(100, keyGroup->get_id());

	testName->set_id(200);
	objects[testName->get_id()] = testName;
	keyGroup->set_name_object_id(200);

	keyGroup->set_key_group_icon(500);
	EXPECT_EQ(500, keyGroup->get_key_group_icon());

	keyGroup->set_option(KeyGroup::Options::Available, true);
	EXPECT_TRUE(keyGroup->get_option(KeyGroup::Options::Available));
	keyGroup->set_options(0);
	EXPECT_FALSE(keyGroup->get_option(KeyGroup::Options::Available));
	keyGroup->set_options(1);
	EXPECT_TRUE(keyGroup->get_option(KeyGroup::Options::Available));
	keyGroup->set_option(KeyGroup::Options::Available, false);
	EXPECT_FALSE(keyGroup->get_option(KeyGroup::Options::Available));

	EXPECT_TRUE(keyGroup->get_is_valid(objects));

	// Add a key
	auto key = std::make_shared<Key>();
	key->set_id(300);
	objects[key->get_id()] = key;
	keyGroup->add_child(key->get_id(), 0, 0);

	// It should still be valid
	EXPECT_TRUE(keyGroup->get_is_valid(objects));

	// Add an object pointer that isn't a key
	auto objectPointer = std::make_shared<ObjectPointer>();
	objectPointer->set_id(400);
	objects[objectPointer->get_id()] = objectPointer;
	objectPointer->add_child(key->get_id(), 0, 0);
	keyGroup->add_child(objectPointer->get_id(), 0, 0);

	// It should still be valid
	EXPECT_TRUE(keyGroup->get_is_valid(objects));

	// Change the object pointer to some random thing
	auto container = std::make_shared<Container>();
	container->set_id(500);
	objects[container->get_id()] = container;
	objectPointer->remove_child(key->get_id(), 0, 0);
	objectPointer->set_value(container->get_id());

	// It should be invalid
	EXPECT_FALSE(keyGroup->get_is_valid(objects));

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	EXPECT_TRUE(keyGroup->set_attribute(static_cast<std::uint8_t>(KeyGroup::AttributeName::Options), 1, objects, error));
	EXPECT_TRUE(keyGroup->get_option(KeyGroup::Options::Available));

	// Make an output string we can use to test the name of the key group
	auto outputString = std::make_shared<OutputString>();
	outputString->set_id(600);
	objects[outputString->get_id()] = outputString;
	keyGroup->add_child(outputString->get_id(), 0, 0);

	// Now let's change the name of the key group
	EXPECT_TRUE(keyGroup->set_attribute(static_cast<std::uint8_t>(KeyGroup::AttributeName::Name), 600, objects, error));
	EXPECT_EQ(keyGroup->get_name_object_id(), 600);

	// Setting the type attribute should always fail
	EXPECT_FALSE(keyGroup->set_attribute(static_cast<std::uint8_t>(KeyGroup::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(keyGroup->set_attribute(static_cast<std::uint8_t>(KeyGroup::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(keyGroup->get_attribute(static_cast<std::uint8_t>(KeyGroup::AttributeName::Options), testValue));
	EXPECT_EQ(testValue, 1);

	EXPECT_TRUE(keyGroup->get_attribute(static_cast<std::uint8_t>(KeyGroup::AttributeName::Name), testValue));
	EXPECT_EQ(testValue, 600);

	EXPECT_TRUE(keyGroup->get_attribute(static_cast<std::uint8_t>(KeyGroup::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::KeyGroup));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, KeyGroupNameMustReferenceAnExistingObject)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto keyGroup = std::make_shared<KeyGroup>();
	auto name = std::make_shared<OutputString>();
	auto danglingPointer = std::make_shared<ObjectPointer>();
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	keyGroup->set_id(100);
	objects[keyGroup->get_id()] = keyGroup;
	name->set_id(200);
	objects[name->get_id()] = name;
	keyGroup->set_name_object_id(name->get_id());
	danglingPointer->set_id(300);
	danglingPointer->add_child(400, 0, 0);
	objects[danglingPointer->get_id()] = danglingPointer;

	EXPECT_FALSE(keyGroup->set_attribute(static_cast<std::uint8_t>(KeyGroup::AttributeName::Name), 400, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(keyGroup->set_attribute(static_cast<std::uint8_t>(KeyGroup::AttributeName::Name), NULL_OBJECT_ID, objects, error));
	EXPECT_FALSE(keyGroup->set_attribute(static_cast<std::uint8_t>(KeyGroup::AttributeName::Name), danglingPointer->get_id(), objects, error));
	EXPECT_EQ(name->get_id(), keyGroup->get_name_object_id());

	keyGroup->set_name_object_id(400);
	EXPECT_FALSE(keyGroup->get_is_valid(objects));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, InputBooleanTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto inputBoolean = std::make_shared<InputBoolean>();

	run_baseline_tests(inputBoolean.get());
	EXPECT_EQ(inputBoolean->get_object_type(), VirtualTerminalObjectType::InputBoolean);

	// Test input boolean background colour
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	inputBoolean->set_background_color(10);
	EXPECT_EQ(inputBoolean->get_background_color(), 10);
	EXPECT_TRUE(inputBoolean->set_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::BackgroundColour), 20, objects, error));
	EXPECT_EQ(inputBoolean->get_background_color(), 20);

	// Setting the type attribute should always fail
	EXPECT_FALSE(inputBoolean->set_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(inputBoolean->set_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Test input boolean width attribute
	EXPECT_TRUE(inputBoolean->set_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(inputBoolean->get_width(), 50);

	inputBoolean->set_value(true);
	EXPECT_TRUE(inputBoolean->get_value());
	inputBoolean->set_value(false);
	EXPECT_FALSE(inputBoolean->get_value());

	// Value and Enabled are read-only attributes
	EXPECT_FALSE(inputBoolean->set_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::Value), 1, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	EXPECT_FALSE(inputBoolean->get_value());
	inputBoolean->set_value(true);

	// Lets do some tests using a font attributes object as the foreground colour
	// First, let's make a font attributes object
	auto fontAttribute = std::make_shared<FontAttributes>();
	fontAttribute->set_id(1); // Arbitrary
	objects[fontAttribute->get_id()] = fontAttribute;

	// Add it
	inputBoolean->set_foreground_colour_object_id(fontAttribute->get_id());
	EXPECT_EQ(1, inputBoolean->get_foreground_colour_object_id());

	// Now lets replace it with a different font attributes object using set_attribute
	auto fontAttribute2 = std::make_shared<FontAttributes>();
	fontAttribute2->set_id(2); // Arbitrary
	objects[fontAttribute2->get_id()] = fontAttribute2;

	EXPECT_TRUE(inputBoolean->set_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::ForegroundColour), fontAttribute2->get_id(), objects, error));
	EXPECT_EQ(inputBoolean->get_foreground_colour_object_id(), fontAttribute2->get_id()); // Now the 2nd font attribute should be used for the foreground colour

	inputBoolean->set_enabled(true);
	EXPECT_TRUE(inputBoolean->get_enabled());
	EXPECT_FALSE(inputBoolean->set_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::Enabled), 0, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	EXPECT_TRUE(inputBoolean->get_enabled());
	inputBoolean->set_enabled(false);

	EXPECT_FALSE(inputBoolean->set_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::ForegroundColour), NULL_OBJECT_ID, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(inputBoolean->set_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::ForegroundColour), 999, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(inputBoolean->set_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::VariableReference), 999, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_EQ(fontAttribute2->get_id(), inputBoolean->get_foreground_colour_object_id());

	EXPECT_TRUE(inputBoolean->set_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::VariableReference), 0xFFFF, objects, error));

	inputBoolean->set_id(100);
	objects[inputBoolean->get_id()] = inputBoolean;

	// Add a variable reference
	auto numberVariable = std::make_shared<NumberVariable>();
	numberVariable->set_id(200);
	objects[numberVariable->get_id()] = numberVariable;
	inputBoolean->set_variable_reference(numberVariable->get_id());
	EXPECT_EQ(inputBoolean->get_variable_reference(), 200);
	EXPECT_TRUE(inputBoolean->get_is_valid(objects));

	// Add an invalid variable reference, a container
	auto container = std::make_shared<Container>();
	container->set_id(300);
	objects[container->get_id()] = container;
	inputBoolean->set_variable_reference(container->get_id());
	EXPECT_EQ(300, inputBoolean->get_variable_reference());
	EXPECT_FALSE(inputBoolean->get_is_valid(objects));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(inputBoolean->get_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 20);

	EXPECT_TRUE(inputBoolean->get_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::ForegroundColour), testValue));
	EXPECT_EQ(testValue, fontAttribute2->get_id());

	EXPECT_TRUE(inputBoolean->get_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(inputBoolean->get_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::Value), testValue));
	EXPECT_EQ(testValue, 1);

	EXPECT_TRUE(inputBoolean->get_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::Enabled), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(inputBoolean->get_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::VariableReference), testValue));
	EXPECT_EQ(testValue, 300);

	EXPECT_TRUE(inputBoolean->get_attribute(static_cast<std::uint8_t>(InputBoolean::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::InputBoolean));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, InputStringTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto inputString = std::make_shared<InputString>();

	run_baseline_tests(inputString.get());
	EXPECT_EQ(inputString->get_object_type(), VirtualTerminalObjectType::InputString);

	// Test input string background colour
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	inputString->set_background_color(10);
	EXPECT_EQ(inputString->get_background_color(), 10);
	EXPECT_TRUE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::BackgroundColour), 20, objects, error));
	EXPECT_EQ(inputString->get_background_color(), 20);

	// Setting the type attribute should always fail
	EXPECT_FALSE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Test input string width attribute
	EXPECT_TRUE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(inputString->get_width(), 50);

	// Test input string height attribute
	EXPECT_TRUE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::Height), 50, objects, error));
	EXPECT_EQ(inputString->get_height(), 50);

	// Test enabled attribute
	inputString->set_enabled(true);
	EXPECT_TRUE(inputString->get_enabled());
	inputString->set_enabled(false);
	EXPECT_FALSE(inputString->get_enabled());
	EXPECT_FALSE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::Enabled), 1, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	EXPECT_FALSE(inputString->get_enabled());
	inputString->set_enabled(true);

	// Test one of the option bits
	inputString->set_option(InputString::Options::AutoWrap, true);
	EXPECT_TRUE(inputString->get_option(InputString::Options::AutoWrap));
	inputString->set_option(InputString::Options::AutoWrap, false);
	EXPECT_FALSE(inputString->get_option(InputString::Options::AutoWrap));

	// Test the value
	inputString->set_value("Test");
	EXPECT_EQ(inputString->get_value(), "Test");

	// Test input string font attribute
	auto fontAttribute = std::make_shared<FontAttributes>();
	fontAttribute->set_id(1); // Arbitrary
	objects[fontAttribute->get_id()] = fontAttribute;

	// Test input string input attributes
	auto inputAttribute = std::make_shared<InputAttributes>();
	inputAttribute->set_id(5); // Arbitrary
	objects[inputAttribute->get_id()] = inputAttribute;

	// Add it
	inputString->set_font_attributes(fontAttribute->get_id());
	EXPECT_EQ(1, inputString->get_font_attributes());

	// Now lets replace it with a different font attributes object using set_attribute
	auto fontAttribute2 = std::make_shared<FontAttributes>();
	fontAttribute2->set_id(2); // Arbitrary
	objects[fontAttribute2->get_id()] = fontAttribute2;

	EXPECT_TRUE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::FontAttributes), fontAttribute2->get_id(), objects, error));
	EXPECT_TRUE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::InputAttributes), inputAttribute->get_id(), objects, error));

	EXPECT_FALSE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::FontAttributes), NULL_OBJECT_ID, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_EQ(fontAttribute2->get_id(), inputString->get_font_attributes());

	inputString->set_justification_bitfield(static_cast<std::uint8_t>(InputString::HorizontalJustification::PositionMiddle) | (static_cast<std::uint8_t>(InputString::VerticalJustification::PositionBottom) << 2));
	EXPECT_EQ(inputString->get_horizontal_justification(), InputString::HorizontalJustification::PositionMiddle);
	EXPECT_EQ(inputString->get_vertical_justification(), InputString::VerticalJustification::PositionBottom);
	EXPECT_TRUE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::Justification), 0, objects, error));
	EXPECT_EQ(inputString->get_horizontal_justification(), InputString::HorizontalJustification::PositionLeft);
	EXPECT_EQ(inputString->get_vertical_justification(), InputString::VerticalJustification::PositionTop);

	EXPECT_TRUE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::VariableReference), 0xFFFF, objects, error));
	EXPECT_TRUE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::Options), 1, objects, error));

	EXPECT_TRUE(inputString->get_option(InputString::Options::Transparent));

	inputString->set_id(100);
	objects[inputString->get_id()] = inputString;
	EXPECT_TRUE(inputString->get_is_valid(objects));

	auto extendedInputAttribute = std::make_shared<ExtendedInputAttributes>();
	extendedInputAttribute->set_id(6);
	objects[extendedInputAttribute->get_id()] = extendedInputAttribute;
	EXPECT_TRUE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::InputAttributes), extendedInputAttribute->get_id(), objects, error));
	EXPECT_TRUE(inputString->get_is_valid(objects));
	EXPECT_FALSE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::InputAttributes), fontAttribute->get_id(), objects, error));
	EXPECT_TRUE(inputString->set_attribute(static_cast<std::uint8_t>(InputString::AttributeName::InputAttributes), inputAttribute->get_id(), objects, error));

	// Add an invalid object, a picture graphic
	auto pictureGraphic = std::make_shared<PictureGraphic>();
	pictureGraphic->set_id(200);
	objects[pictureGraphic->get_id()] = pictureGraphic;
	inputString->add_child(pictureGraphic->get_id(), 0, 0);
	EXPECT_FALSE(inputString->get_is_valid(objects));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(inputString->get_attribute(static_cast<std::uint8_t>(InputString::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 20);

	EXPECT_TRUE(inputString->get_attribute(static_cast<std::uint8_t>(InputString::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(inputString->get_attribute(static_cast<std::uint8_t>(InputString::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(inputString->get_attribute(static_cast<std::uint8_t>(InputString::AttributeName::Enabled), testValue));
	EXPECT_EQ(testValue, 1);

	EXPECT_TRUE(inputString->get_attribute(static_cast<std::uint8_t>(InputString::AttributeName::FontAttributes), testValue));
	EXPECT_EQ(testValue, fontAttribute2->get_id());

	EXPECT_TRUE(inputString->get_attribute(static_cast<std::uint8_t>(InputString::AttributeName::InputAttributes), testValue));
	EXPECT_EQ(testValue, inputAttribute->get_id());

	EXPECT_TRUE(inputString->get_attribute(static_cast<std::uint8_t>(InputString::AttributeName::Justification), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(inputString->get_attribute(static_cast<std::uint8_t>(InputString::AttributeName::VariableReference), testValue));
	EXPECT_EQ(testValue, 0xFFFF);

	EXPECT_TRUE(inputString->get_attribute(static_cast<std::uint8_t>(InputString::AttributeName::Options), testValue));
	EXPECT_EQ(testValue, 1);

	EXPECT_TRUE(inputString->get_attribute(static_cast<std::uint8_t>(InputString::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::InputString));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, InputNumberTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto inputNumber = std::make_shared<InputNumber>();

	run_baseline_tests(inputNumber.get());
	EXPECT_EQ(inputNumber->get_object_type(), VirtualTerminalObjectType::InputNumber);

	// Test input number background colour attribute
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	inputNumber->set_background_color(10);
	EXPECT_EQ(inputNumber->get_background_color(), 10);
	EXPECT_TRUE(inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::BackgroundColour), 20, objects, error));
	EXPECT_EQ(inputNumber->get_background_color(), 20);

	// Setting the type attribute should always fail
	EXPECT_FALSE(inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Test input number width attribute
	EXPECT_TRUE(inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(inputNumber->get_width(), 50);

	// Test input number height attribute
	EXPECT_TRUE(inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Height), 50, objects, error));
	EXPECT_EQ(inputNumber->get_height(), 50);

	// Test min/max attribute
	inputNumber->set_maximum_value(5000);
	EXPECT_EQ(inputNumber->get_maximum_value(), 5000);
	inputNumber->set_minimum_value(2000);
	EXPECT_EQ(inputNumber->get_minimum_value(), 2000);

	EXPECT_TRUE(inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::MaxValue), 6000, objects, error));
	EXPECT_EQ(inputNumber->get_maximum_value(), 6000);

	EXPECT_TRUE(inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::MinValue), 1000, objects, error));
	EXPECT_EQ(inputNumber->get_minimum_value(), 1000);

	inputNumber->set_value(8000);
	EXPECT_EQ(inputNumber->get_value(), 8000);

	inputNumber->set_scale(4.0f);
	EXPECT_NEAR(inputNumber->get_scale(), 4.0f, 0.0001f);
	EXPECT_TRUE(inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Scale), 0, objects, error));
	EXPECT_NEAR(inputNumber->get_scale(), 0.0f, 0.0001f);

	inputNumber->set_number_of_decimals(2);
	EXPECT_EQ(inputNumber->get_number_of_decimals(), 2);
	EXPECT_TRUE(inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::NumberOfDecimals), 0, objects, error));
	EXPECT_EQ(inputNumber->get_number_of_decimals(), 0);

	inputNumber->set_format(true);
	EXPECT_TRUE(inputNumber->get_format());
	EXPECT_TRUE(inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Format), 0, objects, error));
	EXPECT_FALSE(inputNumber->get_format());

	inputNumber->set_offset(-1234);
	EXPECT_EQ(inputNumber->get_offset(), -1234);
	EXPECT_TRUE(inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Offset), 567, objects, error));
	EXPECT_EQ(inputNumber->get_offset(), 567);

	inputNumber->set_justification_bitfield(static_cast<std::uint8_t>(InputNumber::HorizontalJustification::PositionMiddle) | (static_cast<std::uint8_t>(InputNumber::VerticalJustification::PositionBottom) << 2));
	EXPECT_EQ(inputNumber->get_horizontal_justification(), InputNumber::HorizontalJustification::PositionMiddle);
	EXPECT_EQ(inputNumber->get_vertical_justification(), InputNumber::VerticalJustification::PositionBottom);

	inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::VariableReference), 0xFFFF, objects, error);

	inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Justification), 0, objects, error);
	EXPECT_EQ(inputNumber->get_horizontal_justification(), InputNumber::HorizontalJustification::PositionLeft);
	EXPECT_EQ(inputNumber->get_vertical_justification(), InputNumber::VerticalJustification::PositionTop);

	// Test some of the option bits
	inputNumber->set_option(InputNumber::Options::DisplayLeadingZeros, true);
	EXPECT_TRUE(inputNumber->get_option(InputNumber::Options::DisplayLeadingZeros));
	inputNumber->set_option(InputNumber::Options::DisplayZeroAsBlank, true);
	EXPECT_TRUE(inputNumber->get_option(InputNumber::Options::DisplayZeroAsBlank));
	inputNumber->set_option(InputNumber::Options::DisplayLeadingZeros, false);
	EXPECT_FALSE(inputNumber->get_option(InputNumber::Options::DisplayLeadingZeros));
	inputNumber->set_option(InputNumber::Options::DisplayZeroAsBlank, false);
	EXPECT_FALSE(inputNumber->get_option(InputNumber::Options::DisplayZeroAsBlank));

	EXPECT_TRUE(inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Options), 4, objects, error));
	EXPECT_TRUE(inputNumber->get_option(InputNumber::Options::DisplayZeroAsBlank));

	// Test Options2
	inputNumber->set_option2(InputNumber::Options2::RealTimeEditing, true);
	EXPECT_TRUE(inputNumber->get_option2(InputNumber::Options2::RealTimeEditing));
	inputNumber->set_options2(1);
	EXPECT_TRUE(inputNumber->get_option2(InputNumber::Options2::Enabled));
	inputNumber->set_option2(InputNumber::Options2::Enabled, false);
	EXPECT_FALSE(inputNumber->get_option2(InputNumber::Options2::Enabled));

	// Test input number font attribute
	auto fontAttribute = std::make_shared<FontAttributes>();
	fontAttribute->set_id(1); // Arbitrary
	objects[fontAttribute->get_id()] = fontAttribute;

	// Add it
	inputNumber->set_font_attributes(fontAttribute->get_id());
	EXPECT_EQ(1, inputNumber->get_font_attributes());

	// Now lets replace it with a different font attributes object using set_attribute
	auto fontAttribute2 = std::make_shared<FontAttributes>();
	fontAttribute2->set_id(2); // Arbitrary
	objects[fontAttribute2->get_id()] = fontAttribute2;
	EXPECT_TRUE(inputNumber->set_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::FontAttributes), fontAttribute2->get_id(), objects, error));

	inputNumber->set_id(100);
	objects[inputNumber->get_id()] = inputNumber;

	EXPECT_TRUE(inputNumber->get_is_valid(objects));

	// Add an invalid object, a FillAttributes object
	auto fillAttributes = std::make_shared<FillAttributes>();
	fillAttributes->set_id(200);
	objects[fillAttributes->get_id()] = fillAttributes;
	inputNumber->add_child(fillAttributes->get_id(), 0, 0);
	EXPECT_FALSE(inputNumber->get_is_valid(objects));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 20);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::MaxValue), testValue));
	EXPECT_EQ(testValue, 6000);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::MinValue), testValue));
	EXPECT_EQ(testValue, 1000);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Value), testValue));
	EXPECT_EQ(testValue, 8000);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Scale), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::NumberOfDecimals), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Format), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Offset), testValue));
	EXPECT_EQ(testValue, 567);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Justification), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::VariableReference), testValue));
	EXPECT_EQ(testValue, 0xFFFF);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Options), testValue));
	EXPECT_EQ(testValue, 4);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Options2), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::FontAttributes), testValue));
	EXPECT_EQ(testValue, fontAttribute2->get_id());

	EXPECT_TRUE(inputNumber->get_attribute(static_cast<std::uint8_t>(InputNumber::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::InputNumber));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, InputListTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto inputList = std::make_shared<InputList>();

	run_baseline_tests(inputList.get());
	EXPECT_EQ(inputList->get_object_type(), VirtualTerminalObjectType::InputList);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Setting the type attribute should always fail
	EXPECT_FALSE(inputList->set_attribute(static_cast<std::uint8_t>(InputList::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(inputList->set_attribute(static_cast<std::uint8_t>(InputList::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Test input list width attribute
	EXPECT_TRUE(inputList->set_attribute(static_cast<std::uint8_t>(InputList::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(inputList->get_width(), 50);

	// Test input list height attribute
	EXPECT_TRUE(inputList->set_attribute(static_cast<std::uint8_t>(InputList::AttributeName::Height), 50, objects, error));
	EXPECT_EQ(inputList->get_height(), 50);

	// Value and Options are read-only attributes
	EXPECT_FALSE(inputList->set_attribute(static_cast<std::uint8_t>(InputList::AttributeName::Value), 4, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	EXPECT_EQ(inputList->get_value(), 0);

	// Test input list variable reference attribute
	EXPECT_TRUE(inputList->set_attribute(static_cast<std::uint8_t>(InputList::AttributeName::VariableReference), 0xFFFF, objects, error));
	EXPECT_EQ(inputList->get_variable_reference(), 0xFFFF);

	// Test options attribute
	inputList->set_option(InputList::Options::RealTimeEditing, true);
	EXPECT_TRUE(inputList->get_option(InputList::Options::RealTimeEditing));
	inputList->set_option(InputList::Options::RealTimeEditing, false);
	EXPECT_FALSE(inputList->get_option(InputList::Options::RealTimeEditing));

	EXPECT_FALSE(inputList->set_attribute(static_cast<std::uint8_t>(InputList::AttributeName::Options), 1, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	EXPECT_FALSE(inputList->get_option(InputList::Options::Enabled));
	inputList->set_options(1);
	EXPECT_TRUE(inputList->get_option(InputList::Options::Enabled));

	// Test value
	inputList->set_value(6);
	EXPECT_EQ(inputList->get_value(), 6);
	inputList->set_value(4);
	EXPECT_EQ(inputList->get_value(), 4);

	inputList->set_variable_reference(456);
	EXPECT_EQ(inputList->get_variable_reference(), 456);
	inputList->set_variable_reference(386);
	EXPECT_EQ(inputList->get_variable_reference(), 386);

	inputList->set_id(100);
	objects[inputList->get_id()] = inputList;

	// Add a valid child object, an output string
	auto outputString = std::make_shared<OutputString>();
	outputString->set_id(200);
	objects[outputString->get_id()] = outputString;
	inputList->add_child(outputString->get_id(), 0, 0);
	EXPECT_TRUE(inputList->get_is_valid(objects));

	inputList->set_number_of_list_items(1);
	EXPECT_EQ(1, inputList->get_number_of_list_items());

	// Test changing the child to be object id 0xFFFF (the null id)
	EXPECT_TRUE(inputList->change_list_item(0, 0xFFFF, objects));

	// Add an invalid object, a Soft Key Mask
	auto softKeyMask = std::make_shared<SoftKeyMask>();
	softKeyMask->set_id(300);
	objects[softKeyMask->get_id()] = softKeyMask;
	inputList->add_child(softKeyMask->get_id(), 0, 0);
	EXPECT_FALSE(inputList->get_is_valid(objects));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(inputList->get_attribute(static_cast<std::uint8_t>(InputList::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(inputList->get_attribute(static_cast<std::uint8_t>(InputList::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(inputList->get_attribute(static_cast<std::uint8_t>(InputList::AttributeName::Value), testValue));
	EXPECT_EQ(testValue, 4);

	EXPECT_TRUE(inputList->get_attribute(static_cast<std::uint8_t>(InputList::AttributeName::VariableReference), testValue));
	EXPECT_EQ(testValue, 386);

	EXPECT_TRUE(inputList->get_attribute(static_cast<std::uint8_t>(InputList::AttributeName::Options), testValue));
	EXPECT_EQ(testValue, 1);

	EXPECT_TRUE(inputList->get_attribute(static_cast<std::uint8_t>(InputList::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::InputList));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, OutputStringTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto outputString = std::make_shared<OutputString>();

	run_baseline_tests(outputString.get());
	EXPECT_EQ(outputString->get_object_type(), VirtualTerminalObjectType::OutputString);

	// Test output string background colour attribute
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	outputString->set_background_color(10);
	EXPECT_EQ(outputString->get_background_color(), 10);
	EXPECT_TRUE(outputString->set_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::BackgroundColour), 20, objects, error));
	EXPECT_EQ(outputString->get_background_color(), 20);

	// Setting the type attribute should always fail
	EXPECT_FALSE(outputString->set_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(outputString->set_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Test output string width attribute
	EXPECT_TRUE(outputString->set_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(outputString->get_width(), 50);

	// Test output string height attribute
	EXPECT_TRUE(outputString->set_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::Height), 50, objects, error));
	EXPECT_EQ(outputString->get_height(), 50);

	// Test value
	outputString->set_value("Test");
	EXPECT_EQ(outputString->get_value(), "Test");

	// Test options attribute
	outputString->set_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::Options), 1, objects, error);
	EXPECT_TRUE(outputString->get_option(OutputString::Options::Transparent));
	outputString->set_option(OutputString::Options::Transparent, false);
	EXPECT_FALSE(outputString->get_option(OutputString::Options::Transparent));
	outputString->set_option(OutputString::Options::Transparent, true);
	EXPECT_TRUE(outputString->get_option(OutputString::Options::Transparent));

	// Test variable reference
	EXPECT_TRUE(outputString->set_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::VariableReference), 0xFFFF, objects, error));

	// Test output string font attribute
	auto fontAttribute = std::make_shared<FontAttributes>();
	fontAttribute->set_id(1); // Arbitrary
	objects[fontAttribute->get_id()] = fontAttribute;

	// Add it
	outputString->set_font_attributes(fontAttribute->get_id());
	EXPECT_EQ(1, outputString->get_font_attributes());

	// Now lets replace it with a different font attributes object using set_attribute
	auto fontAttribute2 = std::make_shared<FontAttributes>();
	fontAttribute2->set_id(2); // Arbitrary
	objects[fontAttribute2->get_id()] = fontAttribute2;
	EXPECT_TRUE(outputString->set_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::FontAttributes), fontAttribute2->get_id(), objects, error));

	// Test output string justification attribute
	outputString->set_justification_bitfield(static_cast<std::uint8_t>(OutputString::HorizontalJustification::PositionMiddle) | (static_cast<std::uint8_t>(OutputString::VerticalJustification::PositionBottom) << 2));
	EXPECT_EQ(outputString->get_horizontal_justification(), OutputString::HorizontalJustification::PositionMiddle);
	EXPECT_EQ(outputString->get_vertical_justification(), OutputString::VerticalJustification::PositionBottom);
	EXPECT_TRUE(outputString->set_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::Justification), 0, objects, error));
	EXPECT_EQ(outputString->get_horizontal_justification(), OutputString::HorizontalJustification::PositionLeft);
	EXPECT_EQ(outputString->get_vertical_justification(), OutputString::VerticalJustification::PositionTop);

	outputString->set_id(100);
	objects[outputString->get_id()] = outputString;

	EXPECT_EQ(outputString->get_is_valid(objects), true);

	// Add an invalid child, an Input String
	auto inputString = std::make_shared<InputString>();
	inputString->set_id(200);
	objects[inputString->get_id()] = inputString;
	outputString->set_font_attributes(inputString->get_id());
	EXPECT_FALSE(outputString->get_is_valid(objects));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(outputString->get_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 20);

	EXPECT_TRUE(outputString->get_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputString->get_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputString->get_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::Options), testValue));
	EXPECT_EQ(testValue, 1);

	EXPECT_TRUE(outputString->get_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::VariableReference), testValue));
	EXPECT_EQ(testValue, 0xFFFF);

	EXPECT_TRUE(outputString->get_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::Justification), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(outputString->get_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::FontAttributes), testValue));
	EXPECT_EQ(testValue, inputString->get_id());

	EXPECT_TRUE(outputString->get_attribute(static_cast<std::uint8_t>(OutputString::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputString));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, OutputNumberTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto outputNumber = std::make_shared<OutputNumber>();

	run_baseline_tests(outputNumber.get());
	EXPECT_EQ(outputNumber->get_object_type(), VirtualTerminalObjectType::OutputNumber);

	// Test output number background colour attribute
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	outputNumber->set_background_color(10);
	EXPECT_EQ(outputNumber->get_background_color(), 10);
	EXPECT_TRUE(outputNumber->set_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::BackgroundColour), 20, objects, error));
	EXPECT_EQ(outputNumber->get_background_color(), 20);

	// Setting the type attribute should always fail
	EXPECT_FALSE(outputNumber->set_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(outputNumber->set_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Test output number width attribute
	EXPECT_TRUE(outputNumber->set_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(outputNumber->get_width(), 50);

	// Test output number height attribute
	EXPECT_TRUE(outputNumber->set_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Height), 50, objects, error));
	EXPECT_EQ(outputNumber->get_height(), 50);

	// Test output number offset attribute
	EXPECT_TRUE(outputNumber->set_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Offset), 99, objects, error));
	EXPECT_EQ(outputNumber->get_offset(), 99);

	// Test output number decimals attribute
	EXPECT_TRUE(outputNumber->set_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::NumberOfDecimals), 4, objects, error));
	EXPECT_EQ(outputNumber->get_number_of_decimals(), 4);

	// Test output number format attribute
	EXPECT_TRUE(outputNumber->set_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Format), 1, objects, error));
	EXPECT_EQ(outputNumber->get_format(), true);

	// Test output number options attribute
	EXPECT_TRUE(outputNumber->set_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Options), 1, objects, error));
	EXPECT_TRUE(outputNumber->get_option(OutputNumber::Options::Transparent));
	outputNumber->set_option(OutputNumber::Options::Transparent, false);
	EXPECT_FALSE(outputNumber->get_option(OutputNumber::Options::Transparent));
	outputNumber->set_option(OutputNumber::Options::Transparent, true);
	EXPECT_TRUE(outputNumber->get_option(OutputNumber::Options::Transparent));

	// Test output number font attribute
	auto fontAttribute = std::make_shared<FontAttributes>();
	fontAttribute->set_id(1); // Arbitrary
	objects[fontAttribute->get_id()] = fontAttribute;

	// Add it
	outputNumber->set_font_attributes(fontAttribute->get_id());
	EXPECT_EQ(1, outputNumber->get_font_attributes());

	// Now lets replace it with a different font attributes object using set_attribute
	auto fontAttribute2 = std::make_shared<FontAttributes>();
	fontAttribute2->set_id(2); // Arbitrary
	objects[fontAttribute2->get_id()] = fontAttribute2;
	EXPECT_TRUE(outputNumber->set_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::FontAttributes), fontAttribute2->get_id(), objects, error));

	// Test output number justification attribute
	outputNumber->set_justification_bitfield(static_cast<std::uint8_t>(OutputNumber::HorizontalJustification::PositionMiddle) | (static_cast<std::uint8_t>(OutputNumber::VerticalJustification::PositionBottom) << 2));
	EXPECT_EQ(outputNumber->get_horizontal_justification(), OutputNumber::HorizontalJustification::PositionMiddle);
	EXPECT_EQ(outputNumber->get_vertical_justification(), OutputNumber::VerticalJustification::PositionBottom);
	EXPECT_TRUE(outputNumber->set_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Justification), 0, objects, error));
	EXPECT_EQ(outputNumber->get_horizontal_justification(), OutputNumber::HorizontalJustification::PositionLeft);
	EXPECT_EQ(outputNumber->get_vertical_justification(), OutputNumber::VerticalJustification::PositionTop);
	EXPECT_TRUE(outputNumber->set_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Justification), static_cast<std::uint32_t>(OutputNumber::HorizontalJustification::PositionMiddle) | (static_cast<std::uint32_t>(OutputNumber::VerticalJustification::PositionBottom) << 2), objects, error));
	EXPECT_EQ(outputNumber->get_horizontal_justification(), OutputNumber::HorizontalJustification::PositionMiddle);
	EXPECT_EQ(outputNumber->get_vertical_justification(), OutputNumber::VerticalJustification::PositionBottom);

	// Test format
	outputNumber->set_format(true);
	EXPECT_TRUE(outputNumber->get_format());
	outputNumber->set_format(false);
	EXPECT_FALSE(outputNumber->get_format());

	// Test scale
	outputNumber->set_scale(4.0f);
	EXPECT_NEAR(outputNumber->get_scale(), 4.0f, 0.0001f);

	// Test value
	outputNumber->set_value(6);
	EXPECT_EQ(outputNumber->get_value(), 6);

	outputNumber->set_id(100);
	objects[outputNumber->get_id()] = outputNumber;

	EXPECT_TRUE(outputNumber->get_is_valid(objects));

	// Add an invalid child, an Input Attributes
	auto inputAttributes = std::make_shared<InputAttributes>();
	inputAttributes->set_id(200);
	objects[inputAttributes->get_id()] = inputAttributes;
	outputNumber->set_font_attributes(inputAttributes->get_id());
	EXPECT_FALSE(outputNumber->get_is_valid(objects));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(outputNumber->get_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 20);

	EXPECT_TRUE(outputNumber->get_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputNumber->get_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputNumber->get_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Offset), testValue));
	EXPECT_EQ(testValue, 99);

	EXPECT_TRUE(outputNumber->get_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::NumberOfDecimals), testValue));
	EXPECT_EQ(testValue, 4);

	EXPECT_TRUE(outputNumber->get_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Format), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(outputNumber->get_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Options), testValue));
	EXPECT_EQ(testValue, 1);

	EXPECT_TRUE(outputNumber->get_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Scale), testValue));
	EXPECT_NE(testValue, 0);

	EXPECT_TRUE(outputNumber->get_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Justification), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(OutputNumber::HorizontalJustification::PositionMiddle) | (static_cast<std::uint8_t>(OutputNumber::VerticalJustification::PositionBottom) << 2));

	EXPECT_TRUE(outputNumber->get_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::FontAttributes), testValue));
	EXPECT_EQ(testValue, inputAttributes->get_id());

	EXPECT_TRUE(outputNumber->get_attribute(static_cast<std::uint8_t>(OutputNumber::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputNumber));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, OutputNumberValueIsReadableWithAttributeID12)
{
	// The value of an Output Number is the read-only AID 12 (ISO 11783-6 Table B.23)
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto outputNumber = std::make_shared<OutputNumber>();
	outputNumber->set_id(0x000C);
	outputNumber->set_width(24);
	outputNumber->set_height(8);
	outputNumber->set_background_color(1);
	outputNumber->set_options(0x04);
	outputNumber->set_value(0x18FE);
	outputNumber->set_scale(1.0f);
	outputNumber->set_justification_bitfield(0);
	objects[outputNumber->get_id()] = outputNumber;

	std::uint32_t testValue = 0;
	EXPECT_TRUE(outputNumber->get_attribute(12, testValue));
	EXPECT_EQ(testValue, 0x18FEU);
	EXPECT_EQ(12, static_cast<std::uint8_t>(OutputNumber::AttributeName::Value));

	EXPECT_TRUE(outputNumber->get_attribute(11, testValue));
	EXPECT_EQ(testValue, 0U);
	EXPECT_FALSE(outputNumber->get_attribute(13, testValue));

	// Read-only attributes cannot be changed with Change Attribute
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	EXPECT_FALSE(outputNumber->set_attribute(12, 5, objects, error));
	EXPECT_EQ(error, VTObject::AttributeError::InvalidAttributeID);
	EXPECT_EQ(outputNumber->get_value(), 0x18FEU);
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, OutputListTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto outputList = std::make_shared<OutputList>();

	run_baseline_tests(outputList.get());
	EXPECT_EQ(outputList->get_object_type(), VirtualTerminalObjectType::OutputList);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Setting the type attribute should always fail
	EXPECT_FALSE(outputList->set_attribute(static_cast<std::uint8_t>(OutputList::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(outputList->set_attribute(static_cast<std::uint8_t>(OutputList::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Test output list width attribute
	EXPECT_TRUE(outputList->set_attribute(static_cast<std::uint8_t>(OutputList::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(outputList->get_width(), 50);

	// Test output list height attribute
	EXPECT_TRUE(outputList->set_attribute(static_cast<std::uint8_t>(OutputList::AttributeName::Height), 50, objects, error));
	EXPECT_EQ(outputList->get_height(), 50);

	EXPECT_EQ(outputList->get_number_of_list_items(), 0); // This is not the number of children!

	outputList->add_child(1, 0, 0);
	outputList->add_child(2, 0, 0);
	outputList->add_child(3, 0, 0);
	outputList->add_child(4, 0, 0);

	EXPECT_EQ(outputList->get_number_of_list_items(), 0); // This is not the number of children!
	EXPECT_EQ(outputList->get_number_children(), 4);

	outputList->set_value(6);
	EXPECT_EQ(outputList->get_value(), 6);
	outputList->set_value(4);
	EXPECT_EQ(outputList->get_value(), 4);

	EXPECT_TRUE(outputList->change_list_item(2, 0xFFFF, objects));

	outputList->remove_child(1, 0, 0);
	outputList->remove_child(2, 0, 0); // In theory this is no longer present, but just in case
	outputList->remove_child(3, 0, 0);
	outputList->remove_child(4, 0, 0);
	outputList->remove_child(0xFFFF, 0, 0);

	// Test validity with some real objects
	outputList->set_id(100);
	objects[outputList->get_id()] = outputList;

	// Create 4 output strings
	auto outputString1 = std::make_shared<OutputString>();
	outputString1->set_id(1);
	objects[outputString1->get_id()] = outputString1;
	auto outputString2 = std::make_shared<OutputString>();
	outputString2->set_id(2);
	objects[outputString2->get_id()] = outputString2;
	auto outputString3 = std::make_shared<OutputString>();
	outputString3->set_id(3);
	objects[outputString3->get_id()] = outputString3;
	auto outputString4 = std::make_shared<OutputString>();
	outputString4->set_id(4);
	objects[outputString4->get_id()] = outputString4;

	// Add the valid children and test validity
	outputList->add_child(outputString1->get_id(), 0, 0);
	outputList->add_child(outputString2->get_id(), 0, 0);
	outputList->add_child(outputString3->get_id(), 0, 0);
	outputList->add_child(outputString4->get_id(), 0, 0);
	outputList->set_number_of_list_items(4);
	EXPECT_EQ(outputList->get_number_of_list_items(), 4);
	EXPECT_EQ(outputList->get_number_children(), 4);

	EXPECT_TRUE(outputList->get_is_valid(objects));

	// Add an invalid obejct, a Data Mask object
	auto dataMask = std::make_shared<DataMask>();
	dataMask->set_id(200);
	objects[dataMask->get_id()] = dataMask;
	outputList->add_child(dataMask->get_id(), 0, 0);
	EXPECT_FALSE(outputList->get_is_valid(objects));
	EXPECT_FALSE(outputList->change_list_item(0, dataMask->get_id(), objects));

	auto numberVariable = std::make_shared<NumberVariable>();
	numberVariable->set_id(201);
	objects[numberVariable->get_id()] = numberVariable;
	EXPECT_FALSE(outputList->change_list_item(0, numberVariable->get_id(), objects));
	EXPECT_FALSE(outputList->change_list_item(0, 202, objects));
	EXPECT_TRUE(outputList->change_list_item(0, outputString2->get_id(), objects));

	// Replacing the Data Mask with an Output Number makes the list valid again
	auto outputNumber = std::make_shared<OutputNumber>();
	outputNumber->set_id(203);
	objects[outputNumber->get_id()] = outputNumber;
	EXPECT_TRUE(outputList->change_list_item(4, outputNumber->get_id(), objects));
	EXPECT_TRUE(outputList->get_is_valid(objects));

	auto auxDesignator = std::make_shared<AuxiliaryControlDesignatorType2>();
	auxDesignator->set_id(204);
	objects[auxDesignator->get_id()] = auxDesignator;
	EXPECT_TRUE(outputList->change_list_item(4, auxDesignator->get_id(), objects));
	EXPECT_TRUE(outputList->get_is_valid(objects));

	// Test variable reference attribute
	EXPECT_TRUE(outputList->set_attribute(static_cast<std::uint8_t>(OutputList::AttributeName::VariableReference), 0xFFFF, objects, error));
	EXPECT_EQ(0xFFFF, outputList->get_variable_reference());
	outputList->set_variable_reference(1234);
	EXPECT_EQ(1234, outputList->get_variable_reference());
	outputList->set_variable_reference(0xFFFF);

	// Value is a read-only attribute
	EXPECT_FALSE(outputList->set_attribute(static_cast<std::uint8_t>(OutputList::AttributeName::Value), 4, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	outputList->set_value(4);
	EXPECT_EQ(outputList->get_value(), 4);

	std::uint32_t testValue = 0;
	EXPECT_TRUE(outputList->get_attribute(static_cast<std::uint8_t>(OutputList::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputList->get_attribute(static_cast<std::uint8_t>(OutputList::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputList->get_attribute(static_cast<std::uint8_t>(OutputList::AttributeName::Value), testValue));
	EXPECT_EQ(testValue, 4);

	EXPECT_TRUE(outputList->get_attribute(static_cast<std::uint8_t>(OutputList::AttributeName::VariableReference), testValue));
	EXPECT_EQ(testValue, 0xFFFF);

	EXPECT_TRUE(outputList->get_attribute(static_cast<std::uint8_t>(OutputList::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputList));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, OutputLineTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto outputLine = std::make_shared<OutputLine>();

	run_baseline_tests(outputLine.get());
	EXPECT_EQ(outputLine->get_object_type(), VirtualTerminalObjectType::OutputLine);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Setting the type attribute should always fail
	EXPECT_FALSE(outputLine->set_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(outputLine->set_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	EXPECT_FALSE(outputLine->set_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::LineDirection), 2, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(outputLine->set_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::LineAttributes), NULL_OBJECT_ID, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);

	// Test output line width attribute
	EXPECT_TRUE(outputLine->set_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(outputLine->get_width(), 50);

	// Test output line height attribute
	EXPECT_TRUE(outputLine->set_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::Height), 50, objects, error));
	EXPECT_EQ(outputLine->get_height(), 50);

	// Test Line Direction attribute
	EXPECT_TRUE(outputLine->set_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::LineDirection), 1, objects, error));
	EXPECT_EQ(OutputLine::LineDirection::BottomLeftToTopRight, outputLine->get_line_direction());

	// Test output line line attribute
	auto lineAttribute = std::make_shared<LineAttributes>();
	lineAttribute->set_id(1); // Arbitrary
	objects[lineAttribute->get_id()] = lineAttribute;

	// Add it
	outputLine->set_line_attributes(lineAttribute->get_id());

	// Now lets replace it with a different line attributes object using set_attribute
	auto lineAttribute2 = std::make_shared<LineAttributes>();
	lineAttribute2->set_id(2); // Arbitrary
	objects[lineAttribute2->get_id()] = lineAttribute2;
	EXPECT_TRUE(outputLine->set_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::LineAttributes), lineAttribute2->get_id(), objects, error));

	EXPECT_EQ(outputLine->get_line_attributes(), lineAttribute2->get_id()); // Now the 2nd line attribute should be used for the line attributes

	outputLine->set_line_direction(OutputLine::LineDirection::BottomLeftToTopRight);
	EXPECT_EQ(OutputLine::LineDirection::BottomLeftToTopRight, outputLine->get_line_direction());

	outputLine->set_id(100);
	objects[outputLine->get_id()] = outputLine;

	EXPECT_TRUE(outputLine->get_is_valid(objects));

	// Add an invalid line attributes object, an Input Attributes object
	auto inputAttributes = std::make_shared<InputAttributes>();
	inputAttributes->set_id(200);
	objects[inputAttributes->get_id()] = inputAttributes;
	outputLine->set_line_attributes(inputAttributes->get_id());
	EXPECT_FALSE(outputLine->get_is_valid(objects));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(outputLine->get_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputLine->get_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputLine->get_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::LineDirection), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(OutputLine::LineDirection::BottomLeftToTopRight));

	EXPECT_TRUE(outputLine->get_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputLine));

	EXPECT_TRUE(outputLine->get_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::LineAttributes), testValue));
	EXPECT_EQ(testValue, inputAttributes->get_id());

	EXPECT_TRUE(outputLine->get_attribute(static_cast<std::uint8_t>(OutputLine::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputLine));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, OutputRectangleTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto outputRectangle = std::make_shared<OutputRectangle>();

	run_baseline_tests(outputRectangle.get());
	EXPECT_EQ(outputRectangle->get_object_type(), VirtualTerminalObjectType::OutputRectangle);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Setting the type attribute should always fail
	EXPECT_FALSE(outputRectangle->set_attribute(static_cast<std::uint8_t>(OutputRectangle::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(outputRectangle->set_attribute(static_cast<std::uint8_t>(OutputRectangle::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Test output rectangle width attribute
	EXPECT_TRUE(outputRectangle->set_attribute(static_cast<std::uint8_t>(OutputRectangle::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(outputRectangle->get_width(), 50);

	// Test output rectangle height attribute
	EXPECT_TRUE(outputRectangle->set_attribute(static_cast<std::uint8_t>(OutputRectangle::AttributeName::Height), 50, objects, error));
	EXPECT_EQ(outputRectangle->get_height(), 50);

	// Test output rectangle line attribute
	auto lineAttribute = std::make_shared<LineAttributes>();
	lineAttribute->set_id(1); // Arbitrary
	objects[lineAttribute->get_id()] = lineAttribute;

	// Add it
	outputRectangle->set_line_attributes(lineAttribute->get_id());
	EXPECT_EQ(1, outputRectangle->get_line_attributes());

	// Now lets replace it with a different line attributes object using set_attribute
	auto lineAttribute2 = std::make_shared<LineAttributes>();
	lineAttribute2->set_id(2); // Arbitrary
	objects[lineAttribute2->get_id()] = lineAttribute2;
	EXPECT_TRUE(outputRectangle->set_attribute(static_cast<std::uint8_t>(OutputRectangle::AttributeName::LineAttributes), lineAttribute2->get_id(), objects, error));
	EXPECT_EQ(outputRectangle->get_line_attributes(), lineAttribute2->get_id()); // Now the 2nd line attribute should be used for the line attributes

	outputRectangle->set_line_suppression_bitfield(2);
	EXPECT_EQ(outputRectangle->get_line_suppression_bitfield(), 2);

	// These are just some generic tests for the offset_all_children_with_id function which could go in any test I guess
	outputRectangle->add_child(1, 10, 10);
	outputRectangle->add_child(2, 20, 50);
	outputRectangle->offset_all_children_with_id(1, 5, 6);

	EXPECT_EQ(15, outputRectangle->get_child_x(0));
	EXPECT_EQ(16, outputRectangle->get_child_y(0));

	outputRectangle->set_id(100);
	objects[outputRectangle->get_id()] = outputRectangle;

	outputRectangle->remove_child(1, 15, 16);
	outputRectangle->remove_child(2, 20, 50);
	EXPECT_TRUE(outputRectangle->get_is_valid(objects));

	// Add an invalid object, a Data Mask
	auto dataMask = std::make_shared<DataMask>();
	dataMask->set_id(200);
	objects[dataMask->get_id()] = dataMask;
	outputRectangle->set_line_attributes(dataMask->get_id());
	EXPECT_FALSE(outputRectangle->get_is_valid(objects));

	// Test line suppression
	EXPECT_TRUE(outputRectangle->set_attribute(static_cast<std::uint8_t>(OutputRectangle::AttributeName::LineSuppression), 1, objects, error));
	EXPECT_EQ(outputRectangle->get_line_suppression_bitfield(), 1);

	// Test fill attributes
	EXPECT_TRUE(outputRectangle->set_attribute(static_cast<std::uint8_t>(OutputRectangle::AttributeName::FillAttributes), 0xFFFF, objects, error));
	EXPECT_EQ(0xFFFF, outputRectangle->get_fill_attributes());
	outputRectangle->set_fill_attributes(1234);
	EXPECT_EQ(1234, outputRectangle->get_fill_attributes());

	std::uint32_t testValue = 0;
	EXPECT_TRUE(outputRectangle->get_attribute(static_cast<std::uint8_t>(OutputRectangle::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputRectangle->get_attribute(static_cast<std::uint8_t>(OutputRectangle::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputRectangle->get_attribute(static_cast<std::uint8_t>(OutputRectangle::AttributeName::LineAttributes), testValue));
	EXPECT_EQ(testValue, dataMask->get_id());

	EXPECT_TRUE(outputRectangle->get_attribute(static_cast<std::uint8_t>(OutputRectangle::AttributeName::LineSuppression), testValue));
	EXPECT_EQ(testValue, 1);

	EXPECT_TRUE(outputRectangle->get_attribute(static_cast<std::uint8_t>(OutputRectangle::AttributeName::FillAttributes), testValue));
	EXPECT_EQ(testValue, 1234);

	EXPECT_TRUE(outputRectangle->get_attribute(static_cast<std::uint8_t>(OutputRectangle::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputRectangle));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, OutputEllipseTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto outputEllipse = std::make_shared<OutputEllipse>();

	run_baseline_tests(outputEllipse.get());
	EXPECT_EQ(outputEllipse->get_object_type(), VirtualTerminalObjectType::OutputEllipse);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Setting the type attribute should always fail
	EXPECT_FALSE(outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	EXPECT_FALSE(outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::EllipseType), 4, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::StartAngle), 181, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::EndAngle), 181, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_TRUE(outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::StartAngle), 180, objects, error));
	EXPECT_TRUE(outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::EndAngle), 180, objects, error));

	// Test output ellipse width attribute
	EXPECT_TRUE(outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(outputEllipse->get_width(), 50);

	// Test output ellipse height attribute
	EXPECT_TRUE(outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::Height), 50, objects, error));
	EXPECT_EQ(outputEllipse->get_height(), 50);

	outputEllipse->set_start_angle(180);
	EXPECT_EQ(outputEllipse->get_start_angle(), 180);
	outputEllipse->set_start_angle(90);
	EXPECT_EQ(outputEllipse->get_start_angle(), 90);

	outputEllipse->set_end_angle(180);
	EXPECT_EQ(outputEllipse->get_end_angle(), 180);
	outputEllipse->set_end_angle(90);
	EXPECT_EQ(outputEllipse->get_end_angle(), 90);

	outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::StartAngle), 35, objects, error);
	EXPECT_EQ(outputEllipse->get_start_angle(), 35);
	outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::EndAngle), 45, objects, error);
	EXPECT_EQ(outputEllipse->get_end_angle(), 45);

	// Test output ellipse line attribute
	auto lineAttribute = std::make_shared<LineAttributes>();
	lineAttribute->set_id(1); // Arbitrary
	objects[lineAttribute->get_id()] = lineAttribute;

	// Add it
	outputEllipse->set_line_attributes(lineAttribute->get_id());

	// Now lets replace it with a different line attributes object using set_attribute
	auto lineAttribute2 = std::make_shared<LineAttributes>();
	lineAttribute2->set_id(2); // Arbitrary
	objects[lineAttribute2->get_id()] = lineAttribute2;
	EXPECT_TRUE(outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::LineAttributes), lineAttribute2->get_id(), objects, error));
	EXPECT_EQ(outputEllipse->get_line_attributes(), lineAttribute2->get_id()); // Now the 2nd line attribute should be used for the line attributes

	// Test output ellipse fill attribute
	auto fillAttribute = std::make_shared<FillAttributes>();
	fillAttribute->set_id(3); // Arbitrary
	objects[fillAttribute->get_id()] = fillAttribute;

	// Add it
	outputEllipse->set_fill_attributes(fillAttribute->get_id());

	// Now lets replace it with a different fill attributes object using set_attribute
	auto fillAttribute2 = std::make_shared<FillAttributes>();
	fillAttribute2->set_id(4); // Arbitrary
	objects[fillAttribute2->get_id()] = fillAttribute2;
	EXPECT_TRUE(outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::FillAttributes), fillAttribute2->get_id(), objects, error));
	EXPECT_EQ(outputEllipse->get_fill_attributes(), fillAttribute2->get_id()); // Now the 2nd fill attribute should be used for the line attributes

	outputEllipse->set_id(100);
	objects[outputEllipse->get_id()] = outputEllipse;

	EXPECT_TRUE(outputEllipse->get_is_valid(objects));

	// Add an invalid object, an alarm mask
	auto alarmMask = std::make_shared<AlarmMask>();
	alarmMask->set_id(200);
	objects[alarmMask->get_id()] = alarmMask;
	outputEllipse->set_fill_attributes(alarmMask->get_id());
	EXPECT_FALSE(outputEllipse->get_is_valid(objects));

	// Test ellipse type attribute
	EXPECT_TRUE(outputEllipse->set_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::EllipseType), 1, objects, error));
	EXPECT_EQ(outputEllipse->get_ellipse_type(), OutputEllipse::EllipseType::OpenDefinedByStartEndAngles);
	outputEllipse->set_ellipse_type(OutputEllipse::EllipseType::Closed);
	EXPECT_EQ(outputEllipse->get_ellipse_type(), OutputEllipse::EllipseType::Closed);

	std::uint32_t testValue = 0;
	EXPECT_TRUE(outputEllipse->get_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputEllipse->get_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputEllipse->get_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::StartAngle), testValue));
	EXPECT_EQ(testValue, 35);

	EXPECT_TRUE(outputEllipse->get_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::EndAngle), testValue));
	EXPECT_EQ(testValue, 45);

	EXPECT_TRUE(outputEllipse->get_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::LineAttributes), testValue));
	EXPECT_EQ(testValue, lineAttribute2->get_id());

	EXPECT_TRUE(outputEllipse->get_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::FillAttributes), testValue));
	EXPECT_EQ(testValue, alarmMask->get_id());

	EXPECT_TRUE(outputEllipse->get_attribute(static_cast<std::uint8_t>(OutputEllipse::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputEllipse));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, OutputPolygonTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto outputPolygon = std::make_shared<OutputPolygon>();

	run_baseline_tests(outputPolygon.get());
	EXPECT_EQ(outputPolygon->get_object_type(), VirtualTerminalObjectType::OutputPolygon);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Setting the type attribute should always fail
	EXPECT_FALSE(outputPolygon->set_attribute(static_cast<std::uint8_t>(OutputPolygon::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(outputPolygon->set_attribute(static_cast<std::uint8_t>(OutputPolygon::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	EXPECT_FALSE(outputPolygon->set_attribute(static_cast<std::uint8_t>(OutputPolygon::AttributeName::PolygonType), 4, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);

	// Test output polygon width attribute
	EXPECT_TRUE(outputPolygon->set_attribute(static_cast<std::uint8_t>(OutputPolygon::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(outputPolygon->get_width(), 50);

	// Test output polygon height attribute
	EXPECT_TRUE(outputPolygon->set_attribute(static_cast<std::uint8_t>(OutputPolygon::AttributeName::Height), 50, objects, error));
	EXPECT_EQ(outputPolygon->get_height(), 50);

	// Test output polygon line attribute
	auto lineAttribute = std::make_shared<LineAttributes>();
	lineAttribute->set_id(1); // Arbitrary
	objects[lineAttribute->get_id()] = lineAttribute;

	// Add it
	outputPolygon->set_line_attributes(lineAttribute->get_id());

	// Now lets replace it with a different line attributes object using set_attribute
	auto lineAttribute2 = std::make_shared<LineAttributes>();
	lineAttribute2->set_id(2); // Arbitrary
	objects[lineAttribute2->get_id()] = lineAttribute2;
	EXPECT_TRUE(outputPolygon->set_attribute(static_cast<std::uint8_t>(OutputPolygon::AttributeName::LineAttributes), lineAttribute2->get_id(), objects, error));
	EXPECT_EQ(outputPolygon->get_line_attributes(), lineAttribute2->get_id()); // Now the 2nd line attribute should be used for the line attributes

	// Test output polygon fill attribute
	auto fillAttribute = std::make_shared<FillAttributes>();
	fillAttribute->set_id(3); // Arbitrary
	objects[fillAttribute->get_id()] = fillAttribute;

	// Add it
	outputPolygon->set_fill_attributes(fillAttribute->get_id());

	// Now lets replace it with a different fill attributes object using set_attribute
	auto fillAttribute2 = std::make_shared<FillAttributes>();
	fillAttribute2->set_id(4); // Arbitrary
	objects[fillAttribute2->get_id()] = fillAttribute2;
	EXPECT_TRUE(outputPolygon->set_attribute(static_cast<std::uint8_t>(OutputPolygon::AttributeName::FillAttributes), fillAttribute2->get_id(), objects, error));
	EXPECT_EQ(outputPolygon->get_fill_attributes(), fillAttribute2->get_id()); // Now the 2nd fill attribute should be used for the line attributes

	outputPolygon->set_id(100);
	objects[outputPolygon->get_id()] = outputPolygon;

	EXPECT_TRUE(outputPolygon->get_is_valid(objects));

	// Add an invalid object, an alarm mask
	auto alarmMask = std::make_shared<AlarmMask>();
	alarmMask->set_id(200);
	objects[alarmMask->get_id()] = alarmMask;
	outputPolygon->set_fill_attributes(alarmMask->get_id());
	EXPECT_FALSE(outputPolygon->get_is_valid(objects));

	// Test points
	EXPECT_EQ(0, outputPolygon->get_number_of_points());

	std::uint32_t testValue = 0;
	EXPECT_TRUE(outputPolygon->get_attribute(static_cast<std::uint8_t>(OutputPolygon::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputPolygon->get_attribute(static_cast<std::uint8_t>(OutputPolygon::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputPolygon->get_attribute(static_cast<std::uint8_t>(OutputPolygon::AttributeName::LineAttributes), testValue));
	EXPECT_EQ(testValue, lineAttribute2->get_id());

	EXPECT_TRUE(outputPolygon->get_attribute(static_cast<std::uint8_t>(OutputPolygon::AttributeName::FillAttributes), testValue));
	EXPECT_EQ(testValue, alarmMask->get_id());

	EXPECT_TRUE(outputPolygon->get_attribute(static_cast<std::uint8_t>(OutputPolygon::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputPolygon));

	outputPolygon->add_point(10, 10);
	outputPolygon->add_point(20, 20);
	outputPolygon->add_point(30, 30);

	EXPECT_EQ(3, outputPolygon->get_number_of_points());

	auto point = outputPolygon->get_point(0);
	EXPECT_EQ(10, point.xValue);
	EXPECT_EQ(10, point.yValue);

	point = outputPolygon->get_point(1);
	EXPECT_EQ(20, point.xValue);
	EXPECT_EQ(20, point.yValue);

	point = outputPolygon->get_point(16);
	EXPECT_EQ(0, point.xValue);
	EXPECT_EQ(0, point.yValue);

	outputPolygon->set_type(OutputPolygon::PolygonType::Open);
	EXPECT_EQ(OutputPolygon::PolygonType::Open, outputPolygon->get_type());

	EXPECT_TRUE(outputPolygon->get_attribute(static_cast<std::uint8_t>(OutputPolygon::AttributeName::PolygonType), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(OutputPolygon::PolygonType::Open));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, OutputMeterTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto outputMeter = std::make_shared<OutputMeter>();

	run_baseline_tests(outputMeter.get());
	EXPECT_EQ(outputMeter->get_object_type(), VirtualTerminalObjectType::OutputMeter);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Setting the type attribute should always fail
	EXPECT_FALSE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	EXPECT_FALSE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::StartAngle), 181, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::EndAngle), 181, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_TRUE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::StartAngle), 180, objects, error));
	EXPECT_TRUE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::EndAngle), 180, objects, error));

	// Test output meter width attribute
	EXPECT_TRUE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(outputMeter->get_width(), 50);

	outputMeter->set_arc_and_tick_colour(40);
	EXPECT_EQ(outputMeter->get_arc_and_tick_colour(), 40);
	EXPECT_TRUE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::ArcAndTickColour), 0, objects, error));
	EXPECT_EQ(outputMeter->get_arc_and_tick_colour(), 0);

	outputMeter->set_border_colour(5);
	EXPECT_EQ(outputMeter->get_border_colour(), 5);
	EXPECT_TRUE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::BorderColour), 0, objects, error));
	EXPECT_EQ(outputMeter->get_border_colour(), 0);

	outputMeter->set_number_of_ticks(12);
	EXPECT_EQ(outputMeter->get_number_of_ticks(), 12);
	EXPECT_TRUE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::NumberOfTicks), 0, objects, error));
	EXPECT_EQ(outputMeter->get_number_of_ticks(), 0);

	outputMeter->set_start_angle(89);
	EXPECT_EQ(outputMeter->get_start_angle(), 89);
	EXPECT_TRUE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::StartAngle), 90, objects, error));
	EXPECT_EQ(outputMeter->get_start_angle(), 90);

	outputMeter->set_end_angle(89);
	EXPECT_EQ(outputMeter->get_end_angle(), 89);
	EXPECT_TRUE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::EndAngle), 90, objects, error));
	EXPECT_EQ(outputMeter->get_end_angle(), 90);

	outputMeter->set_needle_colour(6);
	EXPECT_EQ(outputMeter->get_needle_colour(), 6);
	EXPECT_TRUE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::NeedleColour), 0, objects, error));
	EXPECT_EQ(outputMeter->get_needle_colour(), 0);

	outputMeter->set_min_value(7);
	EXPECT_EQ(outputMeter->get_min_value(), 7);
	EXPECT_TRUE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::MinValue), 11, objects, error));
	EXPECT_EQ(outputMeter->get_min_value(), 11);

	outputMeter->set_max_value(8);
	EXPECT_EQ(outputMeter->get_max_value(), 8);
	EXPECT_TRUE(outputMeter->set_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::MaxValue), 12, objects, error));
	EXPECT_EQ(outputMeter->get_max_value(), 12);

	outputMeter->set_value(9);
	EXPECT_EQ(outputMeter->get_value(), 9);

	outputMeter->set_option(OutputMeter::Options::DeflectionDirection, true);
	EXPECT_TRUE(outputMeter->get_option(OutputMeter::Options::DeflectionDirection));

	outputMeter->set_id(100);
	objects[outputMeter->get_id()] = outputMeter;

	EXPECT_TRUE(outputMeter->get_is_valid(objects));

	// Add an invalid object, a container
	auto container = std::make_shared<Container>();
	container->set_id(200);
	objects[container->get_id()] = container;
	outputMeter->add_child(container->get_id(), 0, 0);
	EXPECT_FALSE(outputMeter->get_is_valid(objects));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(outputMeter->get_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputMeter->get_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::ArcAndTickColour), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(outputMeter->get_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::BorderColour), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(outputMeter->get_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::NumberOfTicks), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(outputMeter->get_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::StartAngle), testValue));
	EXPECT_EQ(testValue, 90);

	EXPECT_TRUE(outputMeter->get_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::EndAngle), testValue));
	EXPECT_EQ(testValue, 90);

	EXPECT_TRUE(outputMeter->get_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::NeedleColour), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(outputMeter->get_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::MinValue), testValue));
	EXPECT_EQ(testValue, 11);

	EXPECT_TRUE(outputMeter->get_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::MaxValue), testValue));
	EXPECT_EQ(testValue, 12);

	EXPECT_TRUE(outputMeter->get_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputMeter));

	EXPECT_TRUE(outputMeter->get_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::Value), testValue));
	EXPECT_EQ(testValue, 9);

	EXPECT_TRUE(outputMeter->get_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::VariableReference), testValue));
	EXPECT_EQ(testValue, 0xFFFF);

	EXPECT_TRUE(outputMeter->get_attribute(static_cast<std::uint8_t>(OutputMeter::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputMeter));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, OutputLinearBarGraphTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	OutputLinearBarGraph outputLinearBarGraph;

	run_baseline_tests(&outputLinearBarGraph);
	EXPECT_EQ(outputLinearBarGraph.get_object_type(), VirtualTerminalObjectType::OutputLinearBarGraph);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Setting the type attribute should always fail
	EXPECT_FALSE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Test output linear bar graph width attribute
	EXPECT_TRUE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(outputLinearBarGraph.get_width(), 50);

	outputLinearBarGraph.set_colour(9);
	EXPECT_EQ(outputLinearBarGraph.get_colour(), 9);
	EXPECT_TRUE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::Colour), 0, objects, error));
	EXPECT_EQ(outputLinearBarGraph.get_colour(), 0);

	outputLinearBarGraph.set_max_value(65500);
	EXPECT_EQ(outputLinearBarGraph.get_max_value(), 65500);
	EXPECT_TRUE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::MaxValue), 12, objects, error));
	EXPECT_EQ(outputLinearBarGraph.get_max_value(), 12);

	outputLinearBarGraph.set_number_of_ticks(12);
	EXPECT_EQ(outputLinearBarGraph.get_number_of_ticks(), 12);

	outputLinearBarGraph.set_min_value(3200);
	EXPECT_EQ(outputLinearBarGraph.get_min_value(), 3200);
	EXPECT_TRUE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::MinValue), 11, objects, error));
	EXPECT_EQ(outputLinearBarGraph.get_min_value(), 11);

	outputLinearBarGraph.set_option(OutputLinearBarGraph::Options::BarGraphType, true);
	EXPECT_TRUE(outputLinearBarGraph.get_option(OutputLinearBarGraph::Options::BarGraphType));

	outputLinearBarGraph.set_target_value(120);
	EXPECT_EQ(outputLinearBarGraph.get_target_value(), 120);
	EXPECT_TRUE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::TargetValue), 8, objects, error));
	EXPECT_EQ(outputLinearBarGraph.get_target_value(), 8);

	outputLinearBarGraph.set_target_value_reference(130);
	EXPECT_EQ(outputLinearBarGraph.get_target_value_reference(), 130);
	EXPECT_FALSE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::TargetValueVariableReference), 9, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_EQ(outputLinearBarGraph.get_target_value_reference(), 130);
	auto targetVariable = std::make_shared<NumberVariable>();
	targetVariable->set_id(9);
	objects[targetVariable->get_id()] = targetVariable;
	auto notAVariable = std::make_shared<Container>();
	notAVariable->set_id(10);
	objects[notAVariable->get_id()] = notAVariable;
	EXPECT_FALSE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::TargetValueVariableReference), notAVariable->get_id(), objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_TRUE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::TargetValueVariableReference), 9, objects, error));
	EXPECT_EQ(outputLinearBarGraph.get_target_value_reference(), 9);
	EXPECT_TRUE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::TargetValueVariableReference), NULL_OBJECT_ID, objects, error));
	EXPECT_EQ(outputLinearBarGraph.get_target_value_reference(), NULL_OBJECT_ID);

	outputLinearBarGraph.set_value(140);
	EXPECT_EQ(outputLinearBarGraph.get_value(), 140);
	EXPECT_FALSE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::Value), 10, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	EXPECT_EQ(outputLinearBarGraph.get_value(), 140);

	std::uint32_t testValue = 0;

	EXPECT_TRUE(outputLinearBarGraph.get_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::Value), testValue));
	EXPECT_EQ(testValue, 140);

	EXPECT_TRUE(outputLinearBarGraph.get_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::Height), 26, objects, error));
	EXPECT_EQ(outputLinearBarGraph.get_height(), 26);
	EXPECT_TRUE(outputLinearBarGraph.get_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 26);

	EXPECT_TRUE(outputLinearBarGraph.get_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::Colour), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(outputLinearBarGraph.get_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::MaxValue), testValue));
	EXPECT_EQ(testValue, 12);

	EXPECT_TRUE(outputLinearBarGraph.get_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::MinValue), testValue));
	EXPECT_EQ(testValue, 11);

	EXPECT_TRUE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::TargetLineColour), 3, objects, error));
	EXPECT_EQ(outputLinearBarGraph.get_target_line_colour(), 3);
	EXPECT_TRUE(outputLinearBarGraph.get_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::TargetLineColour), testValue));
	EXPECT_EQ(testValue, 3);

	EXPECT_TRUE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::Options), 4, objects, error));
	EXPECT_TRUE(outputLinearBarGraph.get_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::Options), testValue));
	EXPECT_EQ(testValue, 4);

	EXPECT_TRUE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::NumberOfTicks), 9, objects, error));
	EXPECT_TRUE(outputLinearBarGraph.get_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::NumberOfTicks), testValue));
	EXPECT_EQ(testValue, 9);

	// Create and add a number variable so that the test for setting the variable reference passes
	auto numberVariable = std::make_shared<NumberVariable>();
	numberVariable->set_id(100);
	objects[numberVariable->get_id()] = numberVariable;

	EXPECT_TRUE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::VariableReference), 100, objects, error));
	EXPECT_TRUE(outputLinearBarGraph.get_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::VariableReference), testValue));
	EXPECT_EQ(testValue, 100);

	EXPECT_TRUE(outputLinearBarGraph.set_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::TargetValue), 51, objects, error));
	EXPECT_TRUE(outputLinearBarGraph.get_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::TargetValue), testValue));
	EXPECT_EQ(testValue, 51);

	EXPECT_TRUE(outputLinearBarGraph.get_attribute(static_cast<std::uint8_t>(OutputLinearBarGraph::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputLinearBarGraph));

	outputLinearBarGraph.set_target_value_reference(notAVariable->get_id());
	EXPECT_FALSE(outputLinearBarGraph.get_is_valid(objects));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, OutputArchedBarGraphTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	OutputArchedBarGraph outputArchedBarGraph;

	run_baseline_tests(&outputArchedBarGraph);
	EXPECT_EQ(outputArchedBarGraph.get_object_type(), VirtualTerminalObjectType::OutputArchedBarGraph);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Setting the type attribute should always fail
	EXPECT_FALSE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Test output arched bar graph width attribute
	EXPECT_TRUE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::Width), 50, objects, error));
	EXPECT_EQ(outputArchedBarGraph.get_width(), 50);

	outputArchedBarGraph.set_colour(9);
	EXPECT_EQ(outputArchedBarGraph.get_colour(), 9);
	EXPECT_TRUE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::Colour), 0, objects, error));
	EXPECT_EQ(outputArchedBarGraph.get_colour(), 0);

	outputArchedBarGraph.set_max_value(65500);
	EXPECT_EQ(outputArchedBarGraph.get_max_value(), 65500);
	EXPECT_TRUE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::MaxValue), 6500, objects, error));
	EXPECT_EQ(outputArchedBarGraph.get_max_value(), 6500);

	outputArchedBarGraph.set_bar_graph_width(12);
	EXPECT_EQ(outputArchedBarGraph.get_bar_graph_width(), 12);

	outputArchedBarGraph.set_min_value(3200);
	EXPECT_EQ(outputArchedBarGraph.get_min_value(), 3200);
	EXPECT_TRUE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::MinValue), 4000, objects, error));
	EXPECT_EQ(outputArchedBarGraph.get_min_value(), 4000);

	outputArchedBarGraph.set_option(OutputArchedBarGraph::Options::BarGraphType, true);
	EXPECT_TRUE(outputArchedBarGraph.get_option(OutputArchedBarGraph::Options::BarGraphType));

	outputArchedBarGraph.set_end_angle(60);
	EXPECT_EQ(outputArchedBarGraph.get_end_angle(), 60);
	EXPECT_TRUE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::EndAngle), 10, objects, error));
	EXPECT_EQ(outputArchedBarGraph.get_end_angle(), 10);

	outputArchedBarGraph.set_start_angle(30);
	EXPECT_EQ(outputArchedBarGraph.get_start_angle(), 30);
	EXPECT_TRUE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::StartAngle), 9, objects, error));
	EXPECT_EQ(outputArchedBarGraph.get_start_angle(), 9);

	outputArchedBarGraph.set_target_value(120);
	EXPECT_EQ(outputArchedBarGraph.get_target_value(), 120);
	EXPECT_TRUE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::TargetValue), 8, objects, error));
	EXPECT_EQ(outputArchedBarGraph.get_target_value(), 8);

	outputArchedBarGraph.set_target_value_reference(130);
	EXPECT_EQ(outputArchedBarGraph.get_target_value_reference(), 130);
	auto targetVariable = std::make_shared<NumberVariable>();
	targetVariable->set_id(7);
	objects[targetVariable->get_id()] = targetVariable;
	auto notAVariable = std::make_shared<Container>();
	notAVariable->set_id(8);
	objects[notAVariable->get_id()] = notAVariable;
	EXPECT_FALSE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::TargetValueVariableReference), notAVariable->get_id(), objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_TRUE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::TargetValueVariableReference), 7, objects, error));
	EXPECT_EQ(outputArchedBarGraph.get_target_value_reference(), 7);

	EXPECT_FALSE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::StartAngle), 181, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::EndAngle), 181, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_TRUE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::EndAngle), 180, objects, error));
	EXPECT_EQ(outputArchedBarGraph.get_end_angle(), 180);
	outputArchedBarGraph.set_end_angle(10);

	std::uint32_t testValue = 0;
	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::TargetValueVariableReference), testValue));
	EXPECT_EQ(testValue, 7);

	outputArchedBarGraph.set_value(4);
	EXPECT_EQ(outputArchedBarGraph.get_value(), 4);

	outputArchedBarGraph.set_target_line_colour(1);
	EXPECT_EQ(outputArchedBarGraph.get_target_line_colour(), 1);
	EXPECT_TRUE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::TargetLineColour), 12, objects, error));
	EXPECT_EQ(outputArchedBarGraph.get_target_line_colour(), 12);

	outputArchedBarGraph.set_options(1);
	EXPECT_TRUE(outputArchedBarGraph.get_option(OutputArchedBarGraph::Options::DrawBorder));

	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	EXPECT_TRUE(outputArchedBarGraph.set_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::Height), 26, objects, error));
	EXPECT_EQ(outputArchedBarGraph.get_height(), 26);
	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::Height), testValue));
	EXPECT_EQ(testValue, 26);

	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::Colour), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::MaxValue), testValue));
	EXPECT_EQ(testValue, 6500);

	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::MinValue), testValue));
	EXPECT_EQ(testValue, 4000);

	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::BarGraphWidth), testValue));
	EXPECT_EQ(testValue, 12);

	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::StartAngle), testValue));
	EXPECT_EQ(testValue, 9);

	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::EndAngle), testValue));
	EXPECT_EQ(testValue, 10);

	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::TargetLineColour), testValue));
	EXPECT_EQ(testValue, 12);

	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::Options), testValue));
	EXPECT_EQ(testValue, 1);

	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::VariableReference), testValue));
	EXPECT_EQ(testValue, 0xFFFF);

	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::TargetValue), testValue));
	EXPECT_EQ(testValue, 8);

	EXPECT_TRUE(outputArchedBarGraph.get_attribute(static_cast<std::uint8_t>(OutputArchedBarGraph::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::OutputArchedBarGraph));

	outputArchedBarGraph.set_target_value_reference(notAVariable->get_id());
	EXPECT_FALSE(outputArchedBarGraph.get_is_valid(objects));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ScaledGraphicJustification)
{
	ScaledGraphicObject scaledGraphic;
	auto vertical = ScaledGraphicObject::VerticalJustification::PositionTop;
	auto horizontal = ScaledGraphicObject::HorizontalJustification::PositionLeft;

	// ISO 11783-6:2018 Table B.76: bits 3-4 are the horizontal justification, bits 5-6 the vertical one
	scaledGraphic.set_scale_type((2 << 3) | (1 << 5));
	scaledGraphic.get_justification(vertical, horizontal);
	EXPECT_EQ(ScaledGraphicObject::HorizontalJustification::PositionRight, horizontal);
	EXPECT_EQ(ScaledGraphicObject::VerticalJustification::PositionMiddle, vertical);
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, PictureGraphicTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	PictureGraphic pictureGraphic;

	run_baseline_tests(&pictureGraphic);
	EXPECT_EQ(pictureGraphic.get_object_type(), VirtualTerminalObjectType::PictureGraphic);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Setting the type attribute should always fail
	EXPECT_FALSE(pictureGraphic.set_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(pictureGraphic.set_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	pictureGraphic.set_transparency_colour(10);
	EXPECT_EQ(pictureGraphic.get_transparency_colour(), 10);

	pictureGraphic.set_number_of_bytes_in_raw_data(1024);
	EXPECT_EQ(1024, pictureGraphic.get_number_of_bytes_in_raw_data());

	std::vector<std::uint8_t> rawData(1024);

	for (std::size_t i = 0; i < 1024; i++)
	{
		rawData.at(i) = static_cast<std::uint8_t>(i % 255);
	}
	pictureGraphic.set_raw_data(rawData.data(), rawData.size());

	EXPECT_EQ(rawData, pictureGraphic.get_raw_data());

	pictureGraphic.set_actual_height(50);
	EXPECT_EQ(50, pictureGraphic.get_actual_height());

	pictureGraphic.set_actual_width(40);
	EXPECT_EQ(40, pictureGraphic.get_actual_width());

	pictureGraphic.set_format(PictureGraphic::Format::FourBitColour);
	EXPECT_EQ(PictureGraphic::Format::FourBitColour, pictureGraphic.get_format());

	EXPECT_FALSE(pictureGraphic.set_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::Type), static_cast<std::uint16_t>(PictureGraphic::Format::EightBitColour), objects, error));
	EXPECT_TRUE(pictureGraphic.set_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::Width), 90, objects, error));
	EXPECT_EQ(90, pictureGraphic.get_width());

	// A change to the RLE bit is ignored
	pictureGraphic.set_option(PictureGraphic::Options::RunLengthEncoded, false);
	EXPECT_TRUE(pictureGraphic.set_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::Options), (1 << 2), objects, error));
	EXPECT_FALSE(pictureGraphic.get_option(PictureGraphic::Options::RunLengthEncoded));
	pictureGraphic.set_option(PictureGraphic::Options::RunLengthEncoded, true);
	EXPECT_TRUE(pictureGraphic.get_option(PictureGraphic::Options::RunLengthEncoded));

	EXPECT_TRUE(pictureGraphic.set_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::Options), (1 << 0), objects, error));
	EXPECT_TRUE(pictureGraphic.get_option(PictureGraphic::Options::RunLengthEncoded));
	EXPECT_TRUE(pictureGraphic.get_option(PictureGraphic::Options::Transparent));
	EXPECT_FALSE(pictureGraphic.get_option(PictureGraphic::Options::Flashing));

	EXPECT_NO_THROW(pictureGraphic.add_raw_data(45));

	EXPECT_TRUE(pictureGraphic.set_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::TransparencyColour), 90, objects, error));
	EXPECT_EQ(pictureGraphic.get_transparency_colour(), 90);

	std::uint32_t testValue = 0;
	pictureGraphic.set_width(50);
	EXPECT_TRUE(pictureGraphic.get_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::Width), testValue));
	EXPECT_EQ(testValue, 50);

	pictureGraphic.set_options(18);
	EXPECT_TRUE(pictureGraphic.get_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::Options), testValue));
	EXPECT_EQ(testValue, 18);

	pictureGraphic.set_transparency_colour(70);
	EXPECT_TRUE(pictureGraphic.get_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::TransparencyColour), testValue));
	EXPECT_EQ(testValue, 70);

	pictureGraphic.set_actual_width(100);
	EXPECT_TRUE(pictureGraphic.get_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::ActualWidth), testValue));
	EXPECT_EQ(testValue, 100);

	pictureGraphic.set_actual_height(200);
	EXPECT_TRUE(pictureGraphic.get_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::ActualHeight), testValue));
	EXPECT_EQ(testValue, 200);

	pictureGraphic.set_format(PictureGraphic::Format::EightBitColour);
	EXPECT_TRUE(pictureGraphic.get_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::Format), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(PictureGraphic::Format::EightBitColour));

	EXPECT_TRUE(pictureGraphic.get_attribute(static_cast<std::uint8_t>(PictureGraphic::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::PictureGraphic));

	EXPECT_TRUE(pictureGraphic.get_is_valid(objects));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, PictureGraphicReserveIsBounded)
{
	PictureGraphic pictureGraphic;
	pictureGraphic.set_number_of_bytes_in_raw_data(0xFFFFFFFF);
	EXPECT_LT(pictureGraphic.get_raw_data().capacity(), 0xFFFFFFFFU);

	pictureGraphic.set_actual_width(10);
	pictureGraphic.set_actual_height(1);
	pictureGraphic.reserve_raw_data(2040);
	EXPECT_GE(pictureGraphic.get_raw_data().capacity(), 10U);
	EXPECT_LT(pictureGraphic.get_raw_data().capacity(), 2040U);

	PictureGraphic hugePicture;
	hugePicture.set_actual_width(0xFFFF);
	hugePicture.set_actual_height(0xFFFF);
	hugePicture.reserve_raw_data(2040);
	EXPECT_GE(hugePicture.get_raw_data().capacity(), 2040U);
	EXPECT_LT(hugePicture.get_raw_data().capacity(), 0xFFFFU * 0xFFFFU);
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, NumberVariableTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	NumberVariable numberVariable;

	run_baseline_tests(&numberVariable);
	EXPECT_EQ(numberVariable.get_object_type(), VirtualTerminalObjectType::NumberVariable);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Setting the type attribute should always fail
	EXPECT_FALSE(numberVariable.set_attribute(static_cast<std::uint8_t>(NumberVariable::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(numberVariable.set_attribute(static_cast<std::uint8_t>(NumberVariable::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	numberVariable.set_value(2000000);
	EXPECT_EQ(2000000, numberVariable.get_value());

	std::uint32_t testValue = 0;
	EXPECT_TRUE(numberVariable.get_attribute(static_cast<std::uint8_t>(NumberVariable::AttributeName::Value), testValue));
	EXPECT_EQ(testValue, 2000000);

	numberVariable.set_value(1000000);
	EXPECT_FALSE(numberVariable.set_attribute(static_cast<std::uint8_t>(NumberVariable::AttributeName::Value), 1000000, objects, error));
	EXPECT_EQ(1000000, numberVariable.get_value());

	EXPECT_TRUE(numberVariable.get_attribute(static_cast<std::uint8_t>(NumberVariable::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::NumberVariable));

	EXPECT_TRUE(numberVariable.get_is_valid(objects));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, StringVariableTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	StringVariable stringVariable;

	run_baseline_tests(&stringVariable);
	EXPECT_EQ(stringVariable.get_object_type(), VirtualTerminalObjectType::StringVariable);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Setting the type attribute should always fail
	EXPECT_FALSE(stringVariable.set_attribute(static_cast<std::uint8_t>(StringVariable::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(stringVariable.set_attribute(static_cast<std::uint8_t>(StringVariable::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	stringVariable.set_value("Hello World");
	EXPECT_EQ("Hello World", stringVariable.get_value());

	std::uint32_t testValue = 0;
	EXPECT_TRUE(stringVariable.get_attribute(static_cast<std::uint8_t>(StringVariable::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::StringVariable));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, FontAttributesTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	FontAttributes fontAttributes;

	run_baseline_tests(&fontAttributes);
	EXPECT_EQ(fontAttributes.get_object_type(), VirtualTerminalObjectType::FontAttributes);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	fontAttributes.set_id(10);
	EXPECT_EQ(10, fontAttributes.get_id());

	fontAttributes.set_height(12);
	EXPECT_EQ(12, fontAttributes.get_height());

	fontAttributes.set_type(FontAttributes::FontType::ISO8859_4);
	EXPECT_EQ(FontAttributes::FontType::ISO8859_4, fontAttributes.get_type());

	fontAttributes.set_size(FontAttributes::FontSize::Size24x32);
	EXPECT_EQ(FontAttributes::FontSize::Size24x32, fontAttributes.get_size());

	// For a 24 x 32 font, the width should be 24 and the height should be 32
	EXPECT_EQ(24, fontAttributes.get_font_width_pixels());
	EXPECT_EQ(32, fontAttributes.get_font_height_pixels());

	// Test other font size heights
	fontAttributes.set_size(FontAttributes::FontSize::Size6x8);
	EXPECT_EQ(8, fontAttributes.get_font_height_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size8x8);
	EXPECT_EQ(8, fontAttributes.get_font_height_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size8x12);
	EXPECT_EQ(12, fontAttributes.get_font_height_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size12x16);
	EXPECT_EQ(16, fontAttributes.get_font_height_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size16x24);
	EXPECT_EQ(24, fontAttributes.get_font_height_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size24x32);
	EXPECT_EQ(32, fontAttributes.get_font_height_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size32x48);
	EXPECT_EQ(48, fontAttributes.get_font_height_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size48x64);
	EXPECT_EQ(64, fontAttributes.get_font_height_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size64x96);
	EXPECT_EQ(96, fontAttributes.get_font_height_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size96x128);
	EXPECT_EQ(128, fontAttributes.get_font_height_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size128x192);
	EXPECT_EQ(192, fontAttributes.get_font_height_pixels());

	// Test other font size widths
	fontAttributes.set_size(FontAttributes::FontSize::Size6x8);
	EXPECT_EQ(6, fontAttributes.get_font_width_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size8x8);
	EXPECT_EQ(8, fontAttributes.get_font_width_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size8x12);
	EXPECT_EQ(8, fontAttributes.get_font_width_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size12x16);
	EXPECT_EQ(12, fontAttributes.get_font_width_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size16x24);
	EXPECT_EQ(16, fontAttributes.get_font_width_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size24x32);
	EXPECT_EQ(24, fontAttributes.get_font_width_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size32x48);
	EXPECT_EQ(32, fontAttributes.get_font_width_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size48x64);
	EXPECT_EQ(48, fontAttributes.get_font_width_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size64x96);
	EXPECT_EQ(64, fontAttributes.get_font_width_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size96x128);
	EXPECT_EQ(96, fontAttributes.get_font_width_pixels());
	fontAttributes.set_size(FontAttributes::FontSize::Size128x192);
	EXPECT_EQ(128, fontAttributes.get_font_width_pixels());

	fontAttributes.set_style(FontAttributes::FontStyleBits::Italic, true);
	EXPECT_TRUE(fontAttributes.get_style(FontAttributes::FontStyleBits::Italic));

	fontAttributes.set_style(FontAttributes::FontStyleBits::Bold, true);
	EXPECT_TRUE(fontAttributes.get_style(FontAttributes::FontStyleBits::Bold));

	EXPECT_TRUE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontStyle), 0, objects, error));
	EXPECT_FALSE(fontAttributes.get_style(FontAttributes::FontStyleBits::Bold));
	EXPECT_FALSE(fontAttributes.get_style(FontAttributes::FontStyleBits::Italic));

	// Setting the type attribute should always fail
	EXPECT_FALSE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	EXPECT_FALSE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontSize), 20, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	fontAttributes.set_style(1 << static_cast<std::uint8_t>(FontAttributes::FontStyleBits::ProportionalFontRendering));
	EXPECT_TRUE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontSize), 20, objects, error));
	EXPECT_FALSE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontSize), 7, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_EQ(20, static_cast<std::uint8_t>(fontAttributes.get_size()));

	// A proportional font's height is its size, and its width varies
	EXPECT_EQ(20, fontAttributes.get_font_height_pixels());
	EXPECT_EQ(0, fontAttributes.get_font_width_pixels());
	fontAttributes.set_style(0x80);
	fontAttributes.set_size(static_cast<FontAttributes::FontSize>(8));
	EXPECT_EQ(8, fontAttributes.get_font_height_pixels());
	EXPECT_EQ(0, fontAttributes.get_font_width_pixels());
	fontAttributes.set_size(static_cast<FontAttributes::FontSize>(20));

	// Only the attribute's own byte is read
	EXPECT_TRUE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontSize), 0x00000114, objects, error));
	EXPECT_EQ(20, static_cast<std::uint8_t>(fontAttributes.get_size()));
	EXPECT_TRUE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontType), 0x00000104, objects, error));
	EXPECT_EQ(FontAttributes::FontType::ISO8859_4, fontAttributes.get_type());
	EXPECT_FALSE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontType), 0x00000103, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_TRUE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontStyle), 0x00000180, objects, error));
	EXPECT_EQ(0x80, fontAttributes.get_style());

	EXPECT_FALSE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontStyle), 0, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_EQ(20, static_cast<std::uint8_t>(fontAttributes.get_size()));
	EXPECT_FALSE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontType), 3, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontType), 6, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontType), 240, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontType), 255, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_TRUE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontType), 4, objects, error));
	fontAttributes.set_size(FontAttributes::FontSize::Size6x8);
	fontAttributes.set_style(0);

	EXPECT_TRUE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontSize), 4, objects, error));
	EXPECT_EQ(FontAttributes::FontSize::Size16x16, fontAttributes.get_size());

	fontAttributes.set_colour(4);
	EXPECT_EQ(4, fontAttributes.get_colour());
	EXPECT_TRUE(fontAttributes.set_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontColour), 0, objects, error));
	EXPECT_EQ(0, fontAttributes.get_colour());

	std::uint32_t testValue = 0;
	EXPECT_TRUE(fontAttributes.get_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontColour), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(fontAttributes.get_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontStyle), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(fontAttributes.get_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontType), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(FontAttributes::FontType::ISO8859_4));

	EXPECT_TRUE(fontAttributes.get_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::FontSize), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(FontAttributes::FontSize::Size16x16));

	EXPECT_TRUE(fontAttributes.get_attribute(static_cast<std::uint8_t>(FontAttributes::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::FontAttributes));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, LineAttributesTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	LineAttributes lineAttributes;

	run_baseline_tests(&lineAttributes);
	EXPECT_EQ(lineAttributes.get_object_type(), VirtualTerminalObjectType::LineAttributes);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	lineAttributes.set_id(10);
	EXPECT_EQ(10, lineAttributes.get_id());

	lineAttributes.set_line_art_bit_pattern(0xF00F);
	EXPECT_EQ(0xF00F, lineAttributes.get_line_art_bit_pattern());

	EXPECT_TRUE(lineAttributes.set_attribute(static_cast<std::uint8_t>(LineAttributes::AttributeName::LineArt), 0, objects, error));
	EXPECT_EQ(0, lineAttributes.get_line_art_bit_pattern());

	EXPECT_TRUE(lineAttributes.set_attribute(static_cast<std::uint8_t>(LineAttributes::AttributeName::LineColour), 4, objects, error));
	EXPECT_EQ(4, lineAttributes.get_background_color());

	EXPECT_TRUE(lineAttributes.set_attribute(static_cast<std::uint8_t>(LineAttributes::AttributeName::LineWidth), 16, objects, error));
	EXPECT_EQ(16, lineAttributes.get_width());

	// Setting the type attribute should always fail
	EXPECT_FALSE(lineAttributes.set_attribute(static_cast<std::uint8_t>(LineAttributes::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(lineAttributes.set_attribute(static_cast<std::uint8_t>(LineAttributes::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(lineAttributes.get_attribute(static_cast<std::uint8_t>(LineAttributes::AttributeName::LineArt), testValue));
	EXPECT_EQ(testValue, 0);

	EXPECT_TRUE(lineAttributes.get_attribute(static_cast<std::uint8_t>(LineAttributes::AttributeName::LineColour), testValue));
	EXPECT_EQ(testValue, 4);

	EXPECT_TRUE(lineAttributes.get_attribute(static_cast<std::uint8_t>(LineAttributes::AttributeName::LineWidth), testValue));
	EXPECT_EQ(testValue, 16);

	EXPECT_TRUE(lineAttributes.get_attribute(static_cast<std::uint8_t>(LineAttributes::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::LineAttributes));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, FillAttributesTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	FillAttributes fillAttributes;
	auto fillPattern = std::make_shared<PictureGraphic>();

	fillPattern->set_id(3);
	objects[fillPattern->get_id()] = fillPattern;

	run_baseline_tests(&fillAttributes);
	EXPECT_EQ(fillAttributes.get_object_type(), VirtualTerminalObjectType::FillAttributes);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	fillAttributes.set_id(10);
	EXPECT_EQ(10, fillAttributes.get_id());

	EXPECT_TRUE(fillAttributes.set_attribute(static_cast<std::uint8_t>(FillAttributes::AttributeName::FillPattern), 3, objects, error));
	EXPECT_EQ(3, fillAttributes.get_fill_pattern());

	EXPECT_TRUE(fillAttributes.set_attribute(static_cast<std::uint8_t>(FillAttributes::AttributeName::FillType), 2, objects, error));
	EXPECT_EQ(FillAttributes::FillType::FillWithSpecifiedColorInFillColorAttribute, fillAttributes.get_type());

	EXPECT_TRUE(fillAttributes.set_attribute(static_cast<std::uint8_t>(FillAttributes::AttributeName::FillColour), 4, objects, error));
	EXPECT_EQ(4, fillAttributes.get_background_color());

	// Setting the type attribute should always fail
	EXPECT_FALSE(fillAttributes.set_attribute(static_cast<std::uint8_t>(FillAttributes::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(fillAttributes.set_attribute(static_cast<std::uint8_t>(FillAttributes::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	EXPECT_FALSE(fillAttributes.set_attribute(static_cast<std::uint8_t>(FillAttributes::AttributeName::FillType), 4, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);

	std::uint32_t testValue = 0;
	EXPECT_TRUE(fillAttributes.get_attribute(static_cast<std::uint8_t>(FillAttributes::AttributeName::FillPattern), testValue));
	EXPECT_EQ(testValue, 3);

	EXPECT_TRUE(fillAttributes.get_attribute(static_cast<std::uint8_t>(FillAttributes::AttributeName::FillColour), testValue));
	EXPECT_EQ(testValue, 4);

	EXPECT_TRUE(fillAttributes.get_attribute(static_cast<std::uint8_t>(FillAttributes::AttributeName::FillType), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(FillAttributes::FillType::FillWithSpecifiedColorInFillColorAttribute));

	EXPECT_TRUE(fillAttributes.get_attribute(static_cast<std::uint8_t>(FillAttributes::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::FillAttributes));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, InputAttributesTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	InputAttributes inputAttributes;

	run_baseline_tests(&inputAttributes);
	EXPECT_EQ(inputAttributes.get_object_type(), VirtualTerminalObjectType::InputAttributes);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	inputAttributes.set_id(10);
	EXPECT_EQ(10, inputAttributes.get_id());

	const std::string testValidationString = "123456789";
	inputAttributes.set_validation_string(testValidationString);
	EXPECT_EQ(testValidationString, inputAttributes.get_validation_string());

	inputAttributes.set_validation_type(InputAttributes::ValidationType::InvalidCharactersAreListed);
	EXPECT_EQ(InputAttributes::ValidationType::InvalidCharactersAreListed, inputAttributes.get_validation_type());
	inputAttributes.set_validation_type(InputAttributes::ValidationType::ValidCharactersAreListed);
	EXPECT_EQ(InputAttributes::ValidationType::ValidCharactersAreListed, inputAttributes.get_validation_type());

	// Setting the type attribute should always fail
	EXPECT_FALSE(inputAttributes.set_attribute(static_cast<std::uint8_t>(InputAttributes::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(inputAttributes.set_attribute(static_cast<std::uint8_t>(InputAttributes::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(inputAttributes.get_attribute(static_cast<std::uint8_t>(InputAttributes::AttributeName::ValidationType), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(InputAttributes::ValidationType::ValidCharactersAreListed));

	EXPECT_TRUE(inputAttributes.get_attribute(static_cast<std::uint8_t>(InputAttributes::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::InputAttributes));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ExtendedInputAttributesTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	ExtendedInputAttributes extendedInputAttributes;

	run_baseline_tests(&extendedInputAttributes);
	EXPECT_EQ(extendedInputAttributes.get_object_type(), VirtualTerminalObjectType::ExtendedInputAttributes);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	extendedInputAttributes.set_number_of_code_planes(3);
	EXPECT_EQ(3, extendedInputAttributes.get_number_of_code_planes());

	extendedInputAttributes.set_validation_type(ExtendedInputAttributes::ValidationType::InvalidCharactersAreListed);
	EXPECT_EQ(ExtendedInputAttributes::ValidationType::InvalidCharactersAreListed, extendedInputAttributes.get_validation_type());

	// Setting the type attribute should always fail
	EXPECT_FALSE(extendedInputAttributes.set_attribute(static_cast<std::uint8_t>(ExtendedInputAttributes::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(extendedInputAttributes.set_attribute(static_cast<std::uint8_t>(ExtendedInputAttributes::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(extendedInputAttributes.get_attribute(static_cast<std::uint8_t>(ExtendedInputAttributes::AttributeName::ValidationType), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(ExtendedInputAttributes::ValidationType::InvalidCharactersAreListed));

	EXPECT_TRUE(extendedInputAttributes.get_attribute(static_cast<std::uint8_t>(ExtendedInputAttributes::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::ExtendedInputAttributes));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, InputAttributesValidateCharacters)
{
	InputAttributes inputAttributes;
	inputAttributes.set_validation_string("0123456789");

	inputAttributes.set_validation_type(InputAttributes::ValidationType::ValidCharactersAreListed);
	EXPECT_TRUE(inputAttributes.is_character_valid('5'));
	EXPECT_FALSE(inputAttributes.is_character_valid('a'));
	EXPECT_FALSE(inputAttributes.is_character_valid(0xE4));

	inputAttributes.set_validation_type(InputAttributes::ValidationType::InvalidCharactersAreListed);
	EXPECT_FALSE(inputAttributes.is_character_valid('5'));
	EXPECT_TRUE(inputAttributes.is_character_valid('a'));
	EXPECT_TRUE(inputAttributes.is_character_valid(0xE4));

	// Characters above 0x7F are compared as 8-bit codes, not as UTF-8
	inputAttributes.set_validation_string(std::string(1, static_cast<char>(0xE4)));
	inputAttributes.set_validation_type(InputAttributes::ValidationType::ValidCharactersAreListed);
	EXPECT_TRUE(inputAttributes.is_character_valid(0xE4));
	EXPECT_FALSE(inputAttributes.is_character_valid(0xC3));

	// An empty list of valid characters allows nothing, an empty list of invalid characters allows everything
	inputAttributes.set_validation_string("");
	EXPECT_FALSE(inputAttributes.is_character_valid('a'));
	inputAttributes.set_validation_type(InputAttributes::ValidationType::InvalidCharactersAreListed);
	EXPECT_TRUE(inputAttributes.is_character_valid('a'));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ExtendedInputAttributesValidateCharacters)
{
	ExtendedInputAttributes extendedInputAttributes;
	extendedInputAttributes.add_character_range(0, 0x0041, 0x004F);
	extendedInputAttributes.add_character_range(0, 0x006F, 0x0061);
	extendedInputAttributes.add_character_range(1, 0xAB12, 0xAB1F);

	EXPECT_EQ(2, extendedInputAttributes.get_number_of_code_planes());
	EXPECT_EQ(0, extendedInputAttributes.get_code_plane_number(0));
	EXPECT_EQ(1, extendedInputAttributes.get_code_plane_number(1));
	EXPECT_EQ(0, extendedInputAttributes.get_code_plane_number(2));

	const auto planeZero = extendedInputAttributes.get_character_ranges(0);
	ASSERT_EQ(2U, planeZero.size());
	EXPECT_EQ(0x0041, planeZero[0].firstCharacter);
	EXPECT_EQ(0x004F, planeZero[0].lastCharacter);
	// A range given backwards is stored with the first character not greater than the last
	EXPECT_EQ(0x0061, planeZero[1].firstCharacter);
	EXPECT_EQ(0x006F, planeZero[1].lastCharacter);
	EXPECT_EQ(1U, extendedInputAttributes.get_character_ranges(1).size());
	EXPECT_TRUE(extendedInputAttributes.get_character_ranges(2).empty());

	extendedInputAttributes.set_validation_type(ExtendedInputAttributes::ValidationType::ValidCharactersAreListed);
	EXPECT_TRUE(extendedInputAttributes.is_character_valid(0, 0x0041));
	EXPECT_TRUE(extendedInputAttributes.is_character_valid(0, 0x004F));
	EXPECT_FALSE(extendedInputAttributes.is_character_valid(0, 0x0050));
	EXPECT_FALSE(extendedInputAttributes.is_character_valid(0, 0x0040));
	EXPECT_TRUE(extendedInputAttributes.is_character_valid(0, 0x0068));
	// The same 16-bit value in another code plane is a different character
	EXPECT_FALSE(extendedInputAttributes.is_character_valid(1, 0x0041));
	EXPECT_TRUE(extendedInputAttributes.is_character_valid(1, 0xAB15));
	EXPECT_FALSE(extendedInputAttributes.is_character_valid(0, 0xAB15));
	EXPECT_TRUE(extendedInputAttributes.is_code_point_valid(0x1AB15));
	EXPECT_TRUE(extendedInputAttributes.is_code_point_valid(0x0042));
	EXPECT_FALSE(extendedInputAttributes.is_code_point_valid(0x2AB15));

	extendedInputAttributes.set_validation_type(ExtendedInputAttributes::ValidationType::InvalidCharactersAreListed);
	EXPECT_FALSE(extendedInputAttributes.is_character_valid(0, 0x0041));
	EXPECT_TRUE(extendedInputAttributes.is_character_valid(0, 0x0050));
	EXPECT_TRUE(extendedInputAttributes.is_character_valid(2, 0x0041));
	EXPECT_FALSE(extendedInputAttributes.is_code_point_valid(0x1AB12));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, MacroTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	Macro macro;

	run_baseline_tests(&macro);
	EXPECT_EQ(macro.get_object_type(), VirtualTerminalObjectType::Macro);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	const std::vector<std::uint8_t> TEST_PACKET = { static_cast<std::uint8_t>(Macro::Command::ChangeSize), 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08 };
	macro.add_command_packet(TEST_PACKET);
	EXPECT_EQ(1, macro.get_number_of_commands());

	EXPECT_TRUE(macro.get_is_valid(objects));

	std::vector<std::uint8_t> returnedCommand;
	macro.get_command_packet(0, returnedCommand);
	EXPECT_EQ(returnedCommand, TEST_PACKET);

	EXPECT_TRUE(macro.remove_command_packet(0));
	EXPECT_FALSE(macro.remove_command_packet(0));

	// Add an invalid nonsense packet
	std::vector<std::uint8_t> nonsensePacket;
	macro.add_command_packet(nonsensePacket);
	EXPECT_FALSE(macro.get_is_valid(objects));

	// Setting the type attribute should always fail
	EXPECT_FALSE(macro.set_attribute(static_cast<std::uint8_t>(Macro::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(macro.set_attribute(static_cast<std::uint8_t>(Macro::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(macro.get_attribute(static_cast<std::uint8_t>(Macro::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::Macro));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ColourMapTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	ColourMap colourMap;

	run_baseline_tests(&colourMap);
	EXPECT_EQ(colourMap.get_object_type(), VirtualTerminalObjectType::ColourMap);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Setting the type attribute should always fail
	EXPECT_FALSE(colourMap.set_attribute(static_cast<std::uint8_t>(ColourMap::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(colourMap.set_attribute(static_cast<std::uint8_t>(ColourMap::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	EXPECT_TRUE(colourMap.set_number_of_colour_indexes(256));
	EXPECT_EQ(256, colourMap.get_number_of_colour_indexes());

	// Only values of 256, 16, and 2 are valid
	EXPECT_FALSE(colourMap.set_number_of_colour_indexes(67));
	EXPECT_EQ(256, colourMap.get_number_of_colour_indexes());

	// Check that the default indexes are correct
	EXPECT_EQ(0, colourMap.get_colour_map_index(0));
	EXPECT_EQ(16, colourMap.get_colour_map_index(16));
	EXPECT_TRUE(colourMap.set_colour_map_index(16, 32));
	EXPECT_EQ(32, colourMap.get_colour_map_index(16));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(colourMap.get_attribute(static_cast<std::uint8_t>(ColourMap::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::ColourMap));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ColourPaletteTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	ColourPalette palette;

	run_baseline_tests(&palette);
	EXPECT_EQ(palette.get_object_type(), VirtualTerminalObjectType::ColourPalette);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	EXPECT_FALSE(palette.set_attribute(static_cast<std::uint8_t>(ColourPalette::AttributeName::Type), 4, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	EXPECT_FALSE(palette.set_attribute(static_cast<std::uint8_t>(ColourPalette::AttributeName::Options), 1, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_TRUE(palette.set_attribute(static_cast<std::uint8_t>(ColourPalette::AttributeName::Options), 0, objects, error));

	std::uint32_t value = 0xFF;
	EXPECT_TRUE(palette.get_attribute(static_cast<std::uint8_t>(ColourPalette::AttributeName::Type), value));
	EXPECT_EQ(45U, value);
	EXPECT_TRUE(palette.get_attribute(static_cast<std::uint8_t>(ColourPalette::AttributeName::Options), value));
	EXPECT_EQ(0U, value);
	EXPECT_FALSE(palette.get_attribute(static_cast<std::uint8_t>(ColourPalette::AttributeName::NumberOfAttributes), value));

	EXPECT_TRUE(palette.set_colours(std::vector<std::uint32_t>(256, 0xFF000000)));
	EXPECT_FALSE(palette.set_colours(std::vector<std::uint32_t>(257, 0xFFFFFFFF)));
	EXPECT_EQ(std::vector<std::uint32_t>(256, 0xFF000000), palette.get_colours());
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, GraphicsContextTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto graphicsContext = std::make_shared<GraphicsContext>();

	run_baseline_tests(graphicsContext.get());
	EXPECT_EQ(graphicsContext->get_object_type(), VirtualTerminalObjectType::GraphicsContext);
	EXPECT_EQ(34u, graphicsContext->get_minumum_object_length());
	EXPECT_TRUE(graphicsContext->get_is_valid(objects));

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Type, Canvas Width and Canvas Height are read-only (ISO 11783-6 Table B.59)
	for (const auto readOnlyAttribute : { GraphicsContext::AttributeName::Type, GraphicsContext::AttributeName::CanvasWidth, GraphicsContext::AttributeName::CanvasHeight, GraphicsContext::AttributeName::NumberOfAttributes })
	{
		error = VTObject::AttributeError::AnyOtherError;
		EXPECT_FALSE(graphicsContext->set_attribute(static_cast<std::uint8_t>(readOnlyAttribute), 4, objects, error));
		EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	}
	EXPECT_EQ(0, graphicsContext->get_canvas_width());
	EXPECT_EQ(0, graphicsContext->get_canvas_height());

	// The viewport size is the object's size
	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::ViewportWidth), 50, objects, error));
	EXPECT_EQ(50, graphicsContext->get_width());
	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::ViewportHeight), 32767, objects, error));
	EXPECT_EQ(32767, graphicsContext->get_height());
	EXPECT_FALSE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::ViewportWidth), 32768, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_EQ(50, graphicsContext->get_width());

	// Positions are signed
	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::ViewportX), 0xFFFB, objects, error));
	EXPECT_EQ(-5, graphicsContext->get_viewport_x());
	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::ViewportY), 7, objects, error));
	EXPECT_EQ(7, graphicsContext->get_viewport_y());
	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::GraphicsCursorX), 0x8000, objects, error));
	EXPECT_EQ(-32768, graphicsContext->get_graphics_cursor_x());
	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::GraphicsCursorY), 12, objects, error));
	EXPECT_EQ(12, graphicsContext->get_graphics_cursor_y());

	// Zoom is a float in the range -32 to +32
	EXPECT_FLOAT_EQ(1.0f, graphicsContext->get_viewport_zoom());
	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::ViewportZoom), 0xC2000000, objects, error)); // -32.0
	EXPECT_FLOAT_EQ(-32.0f, graphicsContext->get_viewport_zoom());
	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::ViewportZoom), 0x40000000, objects, error)); // 2.0
	EXPECT_FLOAT_EQ(2.0f, graphicsContext->get_viewport_zoom());
	EXPECT_FALSE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::ViewportZoom), 0x42040000, objects, error)); // 33.0
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::ViewportZoom), 0x7FC00000, objects, error)); // NaN
	EXPECT_FLOAT_EQ(2.0f, graphicsContext->get_viewport_zoom());

	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::ForegroundColour), 3, objects, error));
	EXPECT_EQ(3, graphicsContext->get_foreground_colour());
	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::BackgroundColour), 10, objects, error));
	EXPECT_EQ(10, graphicsContext->get_background_color());
	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::TransparencyColour), 255, objects, error));
	EXPECT_EQ(255, graphicsContext->get_transparency_colour());

	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::Format), 2, objects, error));
	EXPECT_EQ(GraphicsContext::Format::EightBitColour, graphicsContext->get_format());
	EXPECT_FALSE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::Format), 3, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_EQ(GraphicsContext::Format::EightBitColour, graphicsContext->get_format());

	// Only bits 0 and 1 of the options are defined
	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::Options), 0x03, objects, error));
	EXPECT_TRUE(graphicsContext->get_option(GraphicsContext::Options::Transparent));
	EXPECT_TRUE(graphicsContext->get_option(GraphicsContext::Options::UseAttributeObjectColours));
	EXPECT_FALSE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::Options), 0x04, objects, error));
	EXPECT_EQ(0x03, graphicsContext->get_options());
	graphicsContext->set_option(GraphicsContext::Options::Transparent, false);
	EXPECT_EQ(0x02, graphicsContext->get_options());

	// Attribute object references must be NULL or point to the right attribute object
	auto fontAttributes = std::make_shared<FontAttributes>();
	fontAttributes->set_id(1);
	objects[fontAttributes->get_id()] = fontAttributes;
	auto lineAttributes = std::make_shared<LineAttributes>();
	lineAttributes->set_id(2);
	objects[lineAttributes->get_id()] = lineAttributes;
	auto fillAttributes = std::make_shared<FillAttributes>();
	fillAttributes->set_id(3);
	objects[fillAttributes->get_id()] = fillAttributes;

	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::FontAttributesObject), 1, objects, error));
	EXPECT_EQ(1, graphicsContext->get_font_attributes());
	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::LineAttributesObject), 2, objects, error));
	EXPECT_EQ(2, graphicsContext->get_line_attributes());
	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::FillAttributesObject), 3, objects, error));
	EXPECT_EQ(3, graphicsContext->get_fill_attributes());
	EXPECT_TRUE(graphicsContext->get_is_valid(objects));

	EXPECT_FALSE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::FontAttributesObject), 2, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_FALSE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::LineAttributesObject), 3, objects, error));
	EXPECT_FALSE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::FillAttributesObject), 1, objects, error));
	EXPECT_FALSE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::FillAttributesObject), 99, objects, error));
	EXPECT_EQ(3, graphicsContext->get_fill_attributes());

	EXPECT_TRUE(graphicsContext->set_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::FontAttributesObject), NULL_OBJECT_ID, objects, error));
	EXPECT_EQ(NULL_OBJECT_ID, graphicsContext->get_font_attributes());

	// A wrong or missing reference makes the object invalid
	graphicsContext->set_line_attributes(3);
	EXPECT_FALSE(graphicsContext->get_is_valid(objects));
	graphicsContext->set_line_attributes(99);
	EXPECT_FALSE(graphicsContext->get_is_valid(objects));
	graphicsContext->set_line_attributes(2);
	EXPECT_TRUE(graphicsContext->get_is_valid(objects));

	graphicsContext->set_canvas_width(100);
	graphicsContext->set_canvas_height(80);

	std::uint32_t testValue = 0;
	const std::pair<GraphicsContext::AttributeName, std::uint32_t> expectedAttributes[] = {
		{ GraphicsContext::AttributeName::Type, static_cast<std::uint8_t>(VirtualTerminalObjectType::GraphicsContext) },
		{ GraphicsContext::AttributeName::ViewportWidth, 50 },
		{ GraphicsContext::AttributeName::ViewportHeight, 32767 },
		{ GraphicsContext::AttributeName::ViewportX, 0xFFFB },
		{ GraphicsContext::AttributeName::ViewportY, 7 },
		{ GraphicsContext::AttributeName::CanvasWidth, 100 },
		{ GraphicsContext::AttributeName::CanvasHeight, 80 },
		{ GraphicsContext::AttributeName::ViewportZoom, 0x40000000 },
		{ GraphicsContext::AttributeName::GraphicsCursorX, 0x8000 },
		{ GraphicsContext::AttributeName::GraphicsCursorY, 12 },
		{ GraphicsContext::AttributeName::ForegroundColour, 3 },
		{ GraphicsContext::AttributeName::BackgroundColour, 10 },
		{ GraphicsContext::AttributeName::FontAttributesObject, NULL_OBJECT_ID },
		{ GraphicsContext::AttributeName::LineAttributesObject, 2 },
		{ GraphicsContext::AttributeName::FillAttributesObject, 3 },
		{ GraphicsContext::AttributeName::Format, 2 },
		{ GraphicsContext::AttributeName::Options, 0x02 },
		{ GraphicsContext::AttributeName::TransparencyColour, 255 },
	};
	for (const auto &expected : expectedAttributes)
	{
		SCOPED_TRACE(static_cast<int>(expected.first));
		testValue = 0xDEADBEEF;
		EXPECT_TRUE(graphicsContext->get_attribute(static_cast<std::uint8_t>(expected.first), testValue));
		EXPECT_EQ(expected.second, testValue);
	}
	EXPECT_FALSE(graphicsContext->get_attribute(static_cast<std::uint8_t>(GraphicsContext::AttributeName::NumberOfAttributes), testValue));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, WindowMaskTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto windowMask = std::make_shared<WindowMask>();

	run_baseline_tests(windowMask.get());
	EXPECT_EQ(windowMask->get_object_type(), VirtualTerminalObjectType::WindowMask);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	windowMask->set_window_type(WindowMask::WindowType::NumericInputValueNoUnits1x1);
	EXPECT_EQ(WindowMask::WindowType::NumericInputValueNoUnits1x1, windowMask->get_window_type());

	// Setting the type attribute should always fail
	EXPECT_FALSE(windowMask->set_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(windowMask->set_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	EXPECT_FALSE(windowMask->set_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::Name), 65534, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	windowMask->set_name_object_id(65534);
	EXPECT_EQ(65534, windowMask->get_name_object_id());

	EXPECT_TRUE(windowMask->set_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::BackgroundColour), 13, objects, error));
	EXPECT_EQ(13, windowMask->get_background_color());

	EXPECT_TRUE(windowMask->set_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::Options), 1, objects, error));
	EXPECT_TRUE(windowMask->get_option(WindowMask::Options::Available));

	windowMask->set_options(2);
	EXPECT_TRUE(windowMask->get_option(WindowMask::Options::Transparent));
	EXPECT_FALSE(windowMask->get_option(WindowMask::Options::Available));

	windowMask->set_option(WindowMask::Options::Available, true);
	EXPECT_TRUE(windowMask->get_option(WindowMask::Options::Transparent));
	windowMask->set_option(WindowMask::Options::Transparent, false);
	EXPECT_FALSE(windowMask->get_option(WindowMask::Options::Transparent));

	windowMask->set_title_object_id(65535);
	EXPECT_EQ(65535, windowMask->get_title_object_id());

	windowMask->set_icon_object_id(12345);
	EXPECT_EQ(12345, windowMask->get_icon_object_id());
	windowMask->set_icon_object_id(0xFFFF);

	EXPECT_FALSE(windowMask->get_is_valid(objects));

	windowMask->set_id(50);
	objects[windowMask->get_id()] = windowMask;

	// Add a valid title object
	auto title = std::make_shared<OutputString>();
	title->set_id(100);
	objects[title->get_id()] = title;
	windowMask->set_title_object_id(100);

	// Should still be invalid because we have no name
	EXPECT_FALSE(windowMask->get_is_valid(objects));

	// Add a name
	auto name = std::make_shared<OutputString>();
	name->set_id(101);
	objects[name->get_id()] = name;
	EXPECT_TRUE(windowMask->set_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::Name), name->get_id(), objects, error));

	auto wrongNameType = std::make_shared<Container>();
	wrongNameType->set_id(102);
	objects[wrongNameType->get_id()] = wrongNameType;
	EXPECT_FALSE(windowMask->set_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::Name), wrongNameType->get_id(), objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);
	EXPECT_EQ(name->get_id(), windowMask->get_name_object_id());

	// An Object Pointer is only a valid name if it points to an Output String
	auto namePointer = std::make_shared<ObjectPointer>();
	namePointer->set_id(103);
	objects[namePointer->get_id()] = namePointer;
	namePointer->set_value(name->get_id());
	EXPECT_TRUE(windowMask->set_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::Name), namePointer->get_id(), objects, error));
	EXPECT_EQ(namePointer->get_id(), windowMask->get_name_object_id());

	namePointer->set_value(wrongNameType->get_id());
	EXPECT_FALSE(windowMask->set_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::Name), namePointer->get_id(), objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);

	namePointer->set_value(0xFFFF);
	EXPECT_FALSE(windowMask->set_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::Name), namePointer->get_id(), objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidValue, error);

	namePointer->set_value(name->get_id());
	EXPECT_TRUE(windowMask->set_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::Name), name->get_id(), objects, error));

	// Should still be invalid because we have no icon
	EXPECT_FALSE(windowMask->get_is_valid(objects));

	// Add an icon
	auto icon = std::make_shared<PictureGraphic>();
	icon->set_id(102);
	objects[icon->get_id()] = icon;
	windowMask->set_icon_object_id(102);

	// Because this is an input number window mask, it should still be invalid until we add an input number as a child
	EXPECT_FALSE(windowMask->get_is_valid(objects));

	// Add an input number
	auto inputNumber = std::make_shared<InputNumber>();
	inputNumber->set_id(103);
	objects[inputNumber->get_id()] = inputNumber;
	windowMask->add_child(inputNumber->get_id(), 0, 0);

	// Now it should be valid
	EXPECT_TRUE(windowMask->get_is_valid(objects));

	// Now let's change the type to NumericInputValueWithUnits1x1
	windowMask->set_window_type(WindowMask::WindowType::NumericInputValueWithUnits1x1);

	// Now it should be invalid again because we don't have a units object
	EXPECT_FALSE(windowMask->get_is_valid(objects));

	// Add a units object
	auto units = std::make_shared<OutputString>();
	units->set_id(104);
	objects[units->get_id()] = units;
	windowMask->add_child(104, 0, 0);

	// Now it should be valid again
	EXPECT_TRUE(windowMask->get_is_valid(objects));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(windowMask->get_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::WindowMask));

	EXPECT_TRUE(windowMask->get_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::Name), testValue));
	EXPECT_EQ(testValue, 101);

	EXPECT_TRUE(windowMask->get_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 13);

	EXPECT_TRUE(windowMask->get_attribute(static_cast<std::uint8_t>(WindowMask::AttributeName::Options), testValue));
	EXPECT_EQ(testValue, 1);
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ExternalObjectPointerIsAllowedInItsParents)
{
	// ISO 11783-6:2018 Table A.2
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	const auto add = [&objects](std::uint16_t id, const std::shared_ptr<VTObject> &object) {
		object->set_id(id);
		objects[id] = object;
	};
	add(1, std::make_shared<ExternalObjectPointer>());
	add(2, std::make_shared<OutputString>());
	add(3, std::make_shared<FillAttributes>());

	const auto expectChildTypes = [&objects](const std::shared_ptr<VTObject> &parent) {
		parent->set_id(100);
		parent->add_child(1, 0, 0);
		EXPECT_TRUE(parent->get_is_valid(objects)) << "Parent type " << static_cast<int>(parent->get_object_type());
		parent->add_child(3, 0, 0);
		EXPECT_FALSE(parent->get_is_valid(objects)) << "Parent type " << static_cast<int>(parent->get_object_type());
	};
	expectChildTypes(std::make_shared<DataMask>());
	expectChildTypes(std::make_shared<AlarmMask>());
	expectChildTypes(std::make_shared<Container>());
	expectChildTypes(std::make_shared<SoftKeyMask>());
	expectChildTypes(std::make_shared<Key>());
	expectChildTypes(std::make_shared<Button>());

	auto keyGroup = std::make_shared<KeyGroup>();
	keyGroup->set_name_object_id(2);
	keyGroup->set_key_group_icon(2);
	expectChildTypes(keyGroup);
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ExternalObjectPointerTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto externalObject = std::make_shared<ExternalObjectPointer>();

	run_baseline_tests(externalObject.get());
	EXPECT_EQ(externalObject->get_object_type(), VirtualTerminalObjectType::ExternalObjectPointer);

	// Test default object ID
	externalObject->set_default_object_id(10);
	EXPECT_EQ(10, externalObject->get_default_object_id());

	externalObject->set_external_reference_name_id(20);
	EXPECT_EQ(20, externalObject->get_external_reference_name_id());

	externalObject->set_external_object_id(30);
	EXPECT_EQ(30, externalObject->get_external_object_id());

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	EXPECT_TRUE(externalObject->set_attribute(static_cast<std::uint8_t>(ExternalObjectPointer::AttributeName::DefaultObjectID), 0xFFFF, objects, error));
	EXPECT_EQ(0xFFFF, externalObject->get_default_object_id());

	// We shouldn't allow changing the default object to an object that isn't the null id or an extant object
	EXPECT_FALSE(externalObject->set_attribute(static_cast<std::uint8_t>(ExternalObjectPointer::AttributeName::DefaultObjectID), 1234, objects, error));
	EXPECT_EQ(0xFFFF, externalObject->get_default_object_id());

	EXPECT_TRUE(externalObject->set_attribute(static_cast<std::uint8_t>(ExternalObjectPointer::AttributeName::ExternalReferenceNAMEID), 0xFFFF, objects, error));
	EXPECT_FALSE(externalObject->set_attribute(static_cast<std::uint8_t>(ExternalObjectPointer::AttributeName::ExternalReferenceNAMEID), 50, objects, error));
	EXPECT_EQ(0xFFFF, externalObject->get_external_reference_name_id());

	EXPECT_TRUE(externalObject->set_attribute(static_cast<std::uint8_t>(ExternalObjectPointer::AttributeName::ExternalObjectID), 60, objects, error));
	EXPECT_EQ(60, externalObject->get_external_object_id());

	// Setting the type attribute should always fail
	EXPECT_FALSE(externalObject->set_attribute(static_cast<std::uint8_t>(ExternalObjectPointer::AttributeName::Type), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	// Setting the number of attributes should always fail
	EXPECT_FALSE(externalObject->set_attribute(static_cast<std::uint8_t>(ExternalObjectPointer::AttributeName::NumberOfAttributes), 4, objects, error));
	EXPECT_NE(0, static_cast<std::uint8_t>(error));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(externalObject->get_attribute(static_cast<std::uint8_t>(ExternalObjectPointer::AttributeName::DefaultObjectID), testValue));
	EXPECT_EQ(testValue, 0xFFFF);

	EXPECT_TRUE(externalObject->get_attribute(static_cast<std::uint8_t>(ExternalObjectPointer::AttributeName::ExternalReferenceNAMEID), testValue));
	EXPECT_EQ(testValue, 0xFFFF);

	EXPECT_TRUE(externalObject->get_attribute(static_cast<std::uint8_t>(ExternalObjectPointer::AttributeName::ExternalObjectID), testValue));
	EXPECT_EQ(testValue, 60);

	EXPECT_TRUE(externalObject->get_attribute(static_cast<std::uint8_t>(ExternalObjectPointer::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::ExternalObjectPointer));

	EXPECT_TRUE(externalObject->get_is_valid(objects));
	externalObject->set_default_object_id(1234);
	EXPECT_FALSE(externalObject->get_is_valid(objects));
	externalObject->set_default_object_id(NULL_OBJECT_ID);
	externalObject->set_external_reference_name_id(50);
	EXPECT_FALSE(externalObject->get_is_valid(objects));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ObjectPointerTests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto externalObject = std::make_shared<ObjectPointer>();

	run_baseline_tests(externalObject.get());
	EXPECT_EQ(externalObject->get_object_type(), VirtualTerminalObjectType::ObjectPointer);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Test all attributes are read only
	EXPECT_FALSE(externalObject->set_attribute(static_cast<std::uint8_t>(ObjectPointer::AttributeName::Value), 0xFFFF, objects, error));

	std::uint32_t testValue = 0;
	EXPECT_TRUE(externalObject->get_attribute(static_cast<std::uint8_t>(ObjectPointer::AttributeName::Value), testValue));
	EXPECT_EQ(testValue, 0xFFFF);

	EXPECT_TRUE(externalObject->get_attribute(static_cast<std::uint8_t>(ObjectPointer::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::ObjectPointer));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, AuxiliaryInputType1Tests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto auxiliaryInput = std::make_shared<AuxiliaryInputType1>();

	run_baseline_tests(auxiliaryInput.get());
	EXPECT_EQ(auxiliaryInput->get_object_type(), VirtualTerminalObjectType::AuxiliaryInputType1);

	auxiliaryInput->set_function_type(AuxiliaryInputType1::FunctionType::Analogue);
	EXPECT_EQ(AuxiliaryInputType1::FunctionType::Analogue, auxiliaryInput->get_function_type());

	EXPECT_TRUE(auxiliaryInput->set_input_id(200));
	EXPECT_EQ(200, auxiliaryInput->get_input_id());

	EXPECT_FALSE(auxiliaryInput->set_input_id(254)); // Max is 250
	EXPECT_EQ(200, auxiliaryInput->get_input_id());

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Test all attributes are read only
	EXPECT_FALSE(auxiliaryInput->set_attribute(static_cast<std::uint8_t>(AuxiliaryInputType1::AttributeName::Type), 0xFFFF, objects, error));

	std::uint32_t testValue = 0;

	EXPECT_TRUE(auxiliaryInput->get_attribute(static_cast<std::uint8_t>(AuxiliaryInputType1::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::AuxiliaryInputType1));

	auxiliaryInput->set_id(5);
	objects[auxiliaryInput->get_id()] = auxiliaryInput;

	// Add a valid object, an output rectangle
	auto outputRectangle = std::make_shared<OutputRectangle>();
	outputRectangle->set_id(10);
	objects[outputRectangle->get_id()] = outputRectangle;

	auxiliaryInput->add_child(outputRectangle->get_id(), 0, 0);

	EXPECT_TRUE(auxiliaryInput->get_is_valid(objects));

	// Add an invalid object, a data mask
	auto dataMask = std::make_shared<DataMask>();
	dataMask->set_id(11);
	objects[dataMask->get_id()] = dataMask;

	auxiliaryInput->add_child(dataMask->get_id(), 0, 0);

	EXPECT_FALSE(auxiliaryInput->get_is_valid(objects));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, AuxiliaryInputType2Tests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto auxiliaryInput = std::make_shared<AuxiliaryInputType2>();

	run_baseline_tests(auxiliaryInput.get());
	EXPECT_EQ(auxiliaryInput->get_object_type(), VirtualTerminalObjectType::AuxiliaryInputType2);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Test all attributes are read only
	EXPECT_FALSE(auxiliaryInput->set_attribute(static_cast<std::uint8_t>(AuxiliaryInputType2::AttributeName::Type), 0xFFFF, objects, error));

	std::uint32_t testValue = 0;

	EXPECT_TRUE(auxiliaryInput->get_attribute(static_cast<std::uint8_t>(AuxiliaryInputType2::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::AuxiliaryInputType2));

	auxiliaryInput->set_background_color(24);
	EXPECT_TRUE(auxiliaryInput->get_attribute(static_cast<std::uint8_t>(AuxiliaryInputType2::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 24);
	EXPECT_TRUE(auxiliaryInput->set_attribute(static_cast<std::uint8_t>(AuxiliaryInputType2::AttributeName::BackgroundColour), 0, objects, error));
	EXPECT_EQ(0, auxiliaryInput->get_background_color());

	// Test bitfield of attributes
	auxiliaryInput->set_function_type(AuxiliaryFunctionType2::FunctionType::CombinedAnalougeReturnTo50PercentWithDualBooleanLatching);
	auxiliaryInput->set_function_attribute(AuxiliaryInputType2::FunctionAttribute::CriticalControl, true);
	EXPECT_TRUE(auxiliaryInput->get_function_attribute(AuxiliaryInputType2::FunctionAttribute::CriticalControl));
	EXPECT_FALSE(auxiliaryInput->get_function_attribute(AuxiliaryInputType2::FunctionAttribute::SingleAssignment));
	EXPECT_EQ(AuxiliaryFunctionType2::FunctionType::CombinedAnalougeReturnTo50PercentWithDualBooleanLatching, auxiliaryInput->get_function_type());
	auxiliaryInput->set_function_type(AuxiliaryFunctionType2::FunctionType::AnalougeReturnTo50Percent);
	EXPECT_TRUE(auxiliaryInput->get_function_attribute(AuxiliaryInputType2::FunctionAttribute::CriticalControl));
	auxiliaryInput->set_function_attribute(AuxiliaryInputType2::FunctionAttribute::CriticalControl, false);
	EXPECT_FALSE(auxiliaryInput->get_function_attribute(AuxiliaryInputType2::FunctionAttribute::CriticalControl));
	auxiliaryInput->set_function_attribute(AuxiliaryInputType2::FunctionAttribute::AssignmentRestriction, true);
	EXPECT_TRUE(auxiliaryInput->get_function_attribute(AuxiliaryInputType2::FunctionAttribute::AssignmentRestriction));
	EXPECT_FALSE(auxiliaryInput->get_function_attribute(AuxiliaryInputType2::FunctionAttribute::CriticalControl));
	EXPECT_EQ(AuxiliaryFunctionType2::FunctionType::AnalougeReturnTo50Percent, auxiliaryInput->get_function_type());
	EXPECT_FALSE(auxiliaryInput->set_attribute(static_cast<std::uint8_t>(AuxiliaryFunctionType2::AttributeName::FunctionAttributes), 0, objects, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	EXPECT_EQ(AuxiliaryFunctionType2::FunctionType::AnalougeReturnTo50Percent, auxiliaryInput->get_function_type());
	EXPECT_TRUE(auxiliaryInput->get_function_attribute(AuxiliaryInputType2::FunctionAttribute::AssignmentRestriction));
	auxiliaryInput->set_function_attribute(AuxiliaryInputType2::FunctionAttribute::AssignmentRestriction, false);
	auxiliaryInput->set_function_type(AuxiliaryFunctionType2::FunctionType::BooleanLatchingOnOff);
	EXPECT_TRUE(auxiliaryInput->get_attribute(static_cast<std::uint8_t>(AuxiliaryFunctionType2::AttributeName::FunctionAttributes), testValue));
	EXPECT_EQ(0, testValue);

	// Test validity
	auxiliaryInput->set_id(5);
	objects[auxiliaryInput->get_id()] = auxiliaryInput;

	// Add a valid object, an output rectangle
	auto outputRectangle = std::make_shared<OutputRectangle>();
	outputRectangle->set_id(10);
	objects[outputRectangle->get_id()] = outputRectangle;

	auxiliaryInput->add_child(outputRectangle->get_id(), 0, 0);

	EXPECT_TRUE(auxiliaryInput->get_is_valid(objects));

	// Add an invalid object, a data mask
	auto dataMask = std::make_shared<DataMask>();
	dataMask->set_id(11);
	objects[dataMask->get_id()] = dataMask;

	auxiliaryInput->add_child(dataMask->get_id(), 0, 0);

	EXPECT_FALSE(auxiliaryInput->get_is_valid(objects));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, AuxiliaryFunctionType1Tests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto auxiliaryFunction = std::make_shared<AuxiliaryFunctionType1>();

	run_baseline_tests(auxiliaryFunction.get());
	EXPECT_EQ(auxiliaryFunction->get_object_type(), VirtualTerminalObjectType::AuxiliaryFunctionType1);

	auxiliaryFunction->set_function_type(AuxiliaryFunctionType1::FunctionType::Analogue);
	EXPECT_EQ(AuxiliaryFunctionType1::FunctionType::Analogue, auxiliaryFunction->get_function_type());

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Test all attributes are read only
	EXPECT_FALSE(auxiliaryFunction->set_attribute(static_cast<std::uint8_t>(AuxiliaryFunctionType1::AttributeName::Type), 0xFFFF, objects, error));

	std::uint32_t testValue = 0;

	EXPECT_TRUE(auxiliaryFunction->get_attribute(static_cast<std::uint8_t>(AuxiliaryFunctionType1::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::AuxiliaryFunctionType1));

	// Add a valid object, an output rectangle
	auto outputRectangle = std::make_shared<OutputRectangle>();
	outputRectangle->set_id(10);
	objects[outputRectangle->get_id()] = outputRectangle;

	auxiliaryFunction->add_child(outputRectangle->get_id(), 0, 0);

	EXPECT_TRUE(auxiliaryFunction->get_is_valid(objects));

	// Add an invalid object, a data mask
	auto dataMask = std::make_shared<DataMask>();
	dataMask->set_id(11);
	objects[dataMask->get_id()] = dataMask;

	auxiliaryFunction->add_child(dataMask->get_id(), 0, 0);

	EXPECT_FALSE(auxiliaryFunction->get_is_valid(objects));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, AuxiliaryFunctionType2Tests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto auxiliaryFunction = std::make_shared<AuxiliaryFunctionType2>();

	run_baseline_tests(auxiliaryFunction.get());
	EXPECT_EQ(auxiliaryFunction->get_object_type(), VirtualTerminalObjectType::AuxiliaryFunctionType2);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	EXPECT_FALSE(auxiliaryFunction->set_attribute(static_cast<std::uint8_t>(AuxiliaryFunctionType2::AttributeName::Type), 0xFFFF, objects, error));

	std::uint32_t testValue = 0;

	EXPECT_TRUE(auxiliaryFunction->get_attribute(static_cast<std::uint8_t>(AuxiliaryFunctionType2::AttributeName::Type), testValue));
	EXPECT_EQ(testValue, static_cast<std::uint8_t>(VirtualTerminalObjectType::AuxiliaryFunctionType2));

	auxiliaryFunction->set_background_color(24);
	EXPECT_TRUE(auxiliaryFunction->get_attribute(static_cast<std::uint8_t>(AuxiliaryInputType2::AttributeName::BackgroundColour), testValue));
	EXPECT_EQ(testValue, 24);
	EXPECT_TRUE(auxiliaryFunction->set_attribute(static_cast<std::uint8_t>(AuxiliaryInputType2::AttributeName::BackgroundColour), 0, objects, error));
	EXPECT_EQ(0, auxiliaryFunction->get_background_color());

	// Test bitfield of attributes
	auxiliaryFunction->set_function_type(AuxiliaryFunctionType2::FunctionType::CombinedAnalougeReturnTo50PercentWithDualBooleanLatching);
	auxiliaryFunction->set_function_attribute(AuxiliaryFunctionType2::FunctionAttribute::CriticalControl, true);
	EXPECT_TRUE(auxiliaryFunction->get_function_attribute(AuxiliaryFunctionType2::FunctionAttribute::CriticalControl));
	EXPECT_FALSE(auxiliaryFunction->get_function_attribute(AuxiliaryFunctionType2::FunctionAttribute::SingleAssignment));
	EXPECT_EQ(AuxiliaryFunctionType2::FunctionType::CombinedAnalougeReturnTo50PercentWithDualBooleanLatching, auxiliaryFunction->get_function_type());
	auxiliaryFunction->set_function_type(AuxiliaryFunctionType2::FunctionType::AnalougeReturnTo50Percent);
	EXPECT_TRUE(auxiliaryFunction->get_function_attribute(AuxiliaryFunctionType2::FunctionAttribute::CriticalControl));
	auxiliaryFunction->set_function_attribute(AuxiliaryFunctionType2::FunctionAttribute::CriticalControl, false);
	EXPECT_FALSE(auxiliaryFunction->get_function_attribute(AuxiliaryFunctionType2::FunctionAttribute::CriticalControl));
	auxiliaryFunction->set_function_attribute(AuxiliaryFunctionType2::FunctionAttribute::AssignmentRestriction, true);
	EXPECT_TRUE(auxiliaryFunction->get_function_attribute(AuxiliaryFunctionType2::FunctionAttribute::AssignmentRestriction));
	EXPECT_FALSE(auxiliaryFunction->get_function_attribute(AuxiliaryFunctionType2::FunctionAttribute::CriticalControl));
	EXPECT_EQ(AuxiliaryFunctionType2::FunctionType::AnalougeReturnTo50Percent, auxiliaryFunction->get_function_type());

	// Test validity
	auxiliaryFunction->set_id(5);
	objects[auxiliaryFunction->get_id()] = auxiliaryFunction;

	// Add a valid object, an output rectangle
	auto outputRectangle = std::make_shared<OutputRectangle>();
	outputRectangle->set_id(10);
	objects[outputRectangle->get_id()] = outputRectangle;

	auxiliaryFunction->add_child(outputRectangle->get_id(), 0, 0);

	EXPECT_TRUE(auxiliaryFunction->get_is_valid(objects));

	// Add an invalid object, a data mask
	auto dataMask = std::make_shared<DataMask>();
	dataMask->set_id(11);
	objects[dataMask->get_id()] = dataMask;

	auxiliaryFunction->add_child(dataMask->get_id(), 0, 0);

	EXPECT_FALSE(auxiliaryFunction->get_is_valid(objects));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, AuxiliaryControlDesignatorType2Tests)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto auxiliaryControlDesignator = std::make_shared<AuxiliaryControlDesignatorType2>();

	run_baseline_tests(auxiliaryControlDesignator.get());
	EXPECT_EQ(auxiliaryControlDesignator->get_object_type(), VirtualTerminalObjectType::AuxiliaryControlDesignatorType2);

	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	EXPECT_FALSE(auxiliaryControlDesignator->set_attribute(static_cast<std::uint8_t>(AuxiliaryControlDesignatorType2::AttributeName::Type), 0xFFFF, objects, error));

	std::uint32_t testValue = 0;
	auxiliaryControlDesignator->set_id(10);
	objects[auxiliaryControlDesignator->get_id()] = auxiliaryControlDesignator;

	auto testChild1 = std::make_shared<isobus::AuxiliaryFunctionType2>();
	testChild1->set_id(100);
	objects[testChild1->get_id()] = testChild1;

	auto testChild2 = std::make_shared<isobus::AuxiliaryInputType2>();
	testChild2->set_id(200);
	objects[testChild2->get_id()] = testChild2;

	EXPECT_TRUE(auxiliaryControlDesignator->set_attribute(static_cast<std::uint8_t>(AuxiliaryControlDesignatorType2::AttributeName::AuxiliaryObjectID), 100, objects, error));
	EXPECT_EQ(100, auxiliaryControlDesignator->get_auxiliary_object_id());
	EXPECT_TRUE(auxiliaryControlDesignator->set_attribute(static_cast<std::uint8_t>(AuxiliaryControlDesignatorType2::AttributeName::AuxiliaryObjectID), 200, objects, error));
	EXPECT_EQ(200, auxiliaryControlDesignator->get_auxiliary_object_id());

	auto testChild3 = std::make_shared<isobus::DataMask>();
	testChild3->set_id(300);
	objects[testChild3->get_id()] = testChild3;

	EXPECT_FALSE(auxiliaryControlDesignator->set_attribute(static_cast<std::uint8_t>(AuxiliaryControlDesignatorType2::AttributeName::AuxiliaryObjectID), 300, objects, error));
	EXPECT_EQ(200, auxiliaryControlDesignator->get_auxiliary_object_id());

	auxiliaryControlDesignator->set_pointer_type(3);
	EXPECT_EQ(3, auxiliaryControlDesignator->get_pointer_type());

	EXPECT_FALSE(auxiliaryControlDesignator->set_attribute(static_cast<std::uint8_t>(AuxiliaryControlDesignatorType2::AttributeName::PointerType), 2, objects, error));
	EXPECT_EQ(3, auxiliaryControlDesignator->get_pointer_type());

	auxiliaryControlDesignator->get_attribute(static_cast<std::uint8_t>(AuxiliaryControlDesignatorType2::AttributeName::PointerType), testValue);
	EXPECT_EQ(3, testValue);
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ObjectLabelReferenceListTests)
{
	ObjectLabelReferenceList run;
	std::map<std::uint16_t, std::shared_ptr<VTObject>> testPool;
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;
	std::uint32_t attributeValue = 0;

	EXPECT_EQ(VirtualTerminalObjectType::ObjectLabelRefrenceList, run.get_object_type());
	EXPECT_EQ(5u, run.get_minumum_object_length());
	EXPECT_TRUE(run.get_is_valid(testPool));
	EXPECT_EQ(0, run.get_number_of_labelled_objects());
	EXPECT_EQ(nullptr, run.get_label(1));
	EXPECT_EQ(nullptr, run.get_label_at(0));

	EXPECT_TRUE(run.add_label(ObjectLabelReferenceList::ObjectLabel(1, 2, 0, NULL_OBJECT_ID)));
	EXPECT_TRUE(run.add_label(ObjectLabelReferenceList::ObjectLabel(3, NULL_OBJECT_ID, 0, 4)));
	// An object has at most one label
	EXPECT_FALSE(run.add_label(ObjectLabelReferenceList::ObjectLabel(1, 5, 1, 6)));
	EXPECT_EQ(2, run.get_number_of_labelled_objects());

	ASSERT_NE(nullptr, run.get_label(1));
	EXPECT_EQ(1, run.get_label(1)->get_object_id());
	EXPECT_EQ(2, run.get_label(1)->get_string_variable_id());
	EXPECT_EQ(0, run.get_label(1)->get_font_type());
	EXPECT_EQ(NULL_OBJECT_ID, run.get_label(1)->get_graphic_id());
	EXPECT_EQ(run.get_label(3), run.get_label_at(1));

	EXPECT_TRUE(run.change_label(ObjectLabelReferenceList::ObjectLabel(1, NULL_OBJECT_ID, 7, 8)));
	EXPECT_EQ(NULL_OBJECT_ID, run.get_label(1)->get_string_variable_id());
	EXPECT_EQ(7, run.get_label(1)->get_font_type());
	EXPECT_EQ(8, run.get_label(1)->get_graphic_id());
	// Only listed objects can be changed
	EXPECT_FALSE(run.change_label(ObjectLabelReferenceList::ObjectLabel(9, NULL_OBJECT_ID, 0, NULL_OBJECT_ID)));
	EXPECT_EQ(nullptr, run.get_label(9));
	EXPECT_EQ(2, run.get_number_of_labelled_objects());

	EXPECT_TRUE(run.get_attribute(static_cast<std::uint8_t>(ObjectLabelReferenceList::AttributeName::Type), attributeValue));
	EXPECT_EQ(static_cast<std::uint32_t>(VirtualTerminalObjectType::ObjectLabelRefrenceList), attributeValue);
	EXPECT_TRUE(run.get_attribute(static_cast<std::uint8_t>(ObjectLabelReferenceList::AttributeName::NumberOfLabelledObjects), attributeValue));
	EXPECT_EQ(2u, attributeValue);
	EXPECT_FALSE(run.get_attribute(static_cast<std::uint8_t>(ObjectLabelReferenceList::AttributeName::NumberOfAttributes), attributeValue));

	// All attributes are read-only
	EXPECT_FALSE(run.set_attribute(static_cast<std::uint8_t>(ObjectLabelReferenceList::AttributeName::NumberOfLabelledObjects), 5, testPool, error));
	EXPECT_EQ(VTObject::AttributeError::InvalidAttributeID, error);
	EXPECT_EQ(2, run.get_number_of_labelled_objects());
}

namespace
{
	void expect_attribute_ids(const VTObject &object, const std::vector<std::pair<std::uint8_t, std::uint32_t>> &expected)
	{
		for (const auto &entry : expected)
		{
			std::uint32_t testValue = 0;
			EXPECT_TRUE(object.get_attribute(entry.first, testValue)) << "AID " << static_cast<int>(entry.first);
			EXPECT_EQ(testValue, entry.second) << "AID " << static_cast<int>(entry.first);
		}
		std::uint32_t testValue = 0;
		EXPECT_FALSE(object.get_attribute(static_cast<std::uint8_t>(expected.size()), testValue));
	}
} // namespace

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, OutputGraphicAttributeIDsMatchAnnexB)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Output Meter, ISO 11783-6 Table B.35
	OutputMeter meter;
	meter.set_width(41);
	meter.set_needle_colour(2);
	meter.set_border_colour(3);
	meter.set_arc_and_tick_colour(4);
	meter.set_options(0x05);
	meter.set_number_of_ticks(6);
	meter.set_start_angle(7);
	meter.set_end_angle(8);
	meter.set_min_value(9);
	meter.set_max_value(100);
	meter.set_variable_reference(NULL_OBJECT_ID);
	meter.set_value(50);
	expect_attribute_ids(meter, { { 0, 17 }, { 1, 41 }, { 2, 2 }, { 3, 3 }, { 4, 4 }, { 5, 0x05 }, { 6, 6 }, { 7, 7 }, { 8, 8 }, { 9, 9 }, { 10, 100 }, { 11, NULL_OBJECT_ID }, { 12, 50 } });
	EXPECT_FALSE(meter.set_attribute(12, 1, objects, error));
	EXPECT_EQ(error, VTObject::AttributeError::InvalidAttributeID);

	// Output Linear Bar Graph, ISO 11783-6 Table B.37
	OutputLinearBarGraph linear;
	linear.set_width(40);
	linear.set_height(20);
	linear.set_colour(3);
	linear.set_target_line_colour(4);
	linear.set_options(0x05);
	linear.set_number_of_ticks(6);
	linear.set_min_value(7);
	linear.set_max_value(100);
	linear.set_variable_reference(NULL_OBJECT_ID);
	linear.set_target_value_reference(NULL_OBJECT_ID);
	linear.set_target_value(25);
	linear.set_value(50);
	expect_attribute_ids(linear, { { 0, 18 }, { 1, 40 }, { 2, 20 }, { 3, 3 }, { 4, 4 }, { 5, 0x05 }, { 6, 6 }, { 7, 7 }, { 8, 100 }, { 9, NULL_OBJECT_ID }, { 10, NULL_OBJECT_ID }, { 11, 25 }, { 12, 50 } });
	error = VTObject::AttributeError::AnyOtherError;
	EXPECT_FALSE(linear.set_attribute(12, 1, objects, error));
	EXPECT_EQ(error, VTObject::AttributeError::InvalidAttributeID);

	// Output Arched Bar Graph, ISO 11783-6 Table B.39, object 0x4A38 of the AEF test case
	OutputArchedBarGraph arched;
	arched.set_width(40);
	arched.set_height(40);
	arched.set_colour(6);
	arched.set_target_line_colour(0);
	arched.set_options(0x13);
	arched.set_start_angle(0);
	arched.set_end_angle(90);
	arched.set_bar_graph_width(5);
	arched.set_min_value(0);
	arched.set_max_value(100);
	arched.set_variable_reference(NULL_OBJECT_ID);
	arched.set_value(50);
	arched.set_target_value_reference(NULL_OBJECT_ID);
	arched.set_target_value(25);
	expect_attribute_ids(arched, { { 0, 19 }, { 1, 40 }, { 2, 40 }, { 3, 6 }, { 4, 0 }, { 5, 0x13 }, { 6, 0 }, { 7, 90 }, { 8, 5 }, { 9, 0 }, { 10, 100 }, { 11, NULL_OBJECT_ID }, { 12, NULL_OBJECT_ID }, { 13, 25 }, { 14, 50 } });

	// The value is read-only (bracketed AID), so Change Attribute rejects it
	error = VTObject::AttributeError::AnyOtherError;
	EXPECT_FALSE(arched.set_attribute(14, 1, objects, error));
	EXPECT_EQ(error, VTObject::AttributeError::InvalidAttributeID);
	EXPECT_EQ(arched.get_value(), 50);
	EXPECT_TRUE(arched.set_attribute(13, 30, objects, error));
	EXPECT_EQ(arched.get_target_value(), 30);
}

/// @brief Creates an animation with 5 items 100 to 104 and the sequence 1 to 3
static Animation create_animation(std::uint8_t options, std::uint8_t value, bool enabled)
{
	Animation animation;
	for (std::uint16_t i = 0; i < 5; i++)
	{
		animation.add_child(100 + i, 0, 0);
	}
	animation.set_first_child_index(1);
	animation.set_last_child_index(3);
	animation.set_default_child_index(4);
	animation.set_options(options);
	animation.set_value(value);
	animation.set_enabled(enabled);
	return animation;
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, AnimationAttributeIDsMatchAnnexB)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Animation, ISO 11783-6 Table B.72
	auto animation = create_animation(0x05, 2, true);
	animation.set_width(100);
	animation.set_height(50);
	animation.set_refresh_interval(300);
	expect_attribute_ids(animation, { { 0, 44 }, { 1, 100 }, { 2, 50 }, { 3, 300 }, { 4, 2 }, { 5, 1 }, { 6, 1 }, { 7, 3 }, { 8, 4 }, { 9, 5 } });
	EXPECT_FALSE(animation.set_attribute(0, 1, objects, error));
	EXPECT_EQ(error, VTObject::AttributeError::InvalidAttributeID);
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, AnimationDisabledBehaviour)
{
	// Pause, reset to first, default object and blank, each disabled at value 2
	const std::array<std::uint16_t, 4> shown = { 102, 101, 104, NULL_OBJECT_ID };
	const std::array<std::uint8_t, 4> values = { 2, 1, 2, 2 };
	for (std::uint8_t mode = 0; mode < 4; mode++)
	{
		auto animation = create_animation(static_cast<std::uint8_t>(0x01 | (mode << 1)), 2, true);
		EXPECT_EQ(102, animation.get_shown_object_id());
		animation.change_enabled(false);
		EXPECT_EQ(shown[mode], animation.get_shown_object_id());
		EXPECT_EQ(values[mode], animation.get_value());
		EXPECT_FALSE(animation.advance());
	}
	// Disabled in the object pool
	EXPECT_EQ(101, create_animation(0x02, 2, false).get_shown_object_id());

	// A paused single shot goes on where it was, the other modes start it again
	auto paused = create_animation(0x00, 2, false);
	paused.change_enabled(true);
	EXPECT_EQ(2, paused.get_value());
	auto blank = create_animation(0x06, 2, false);
	blank.change_enabled(true);
	EXPECT_EQ(1, blank.get_value());
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, AnimationValuesOutsideTheSequence)
{
	// Below the first child, the first child is skipped
	auto below = create_animation(0x01, 0, true);
	EXPECT_EQ(100, below.get_shown_object_id());
	EXPECT_TRUE(below.advance());
	EXPECT_EQ(2, below.get_value());

	// No chosen item shows nothing until the next step
	auto singleShot = create_animation(0x00, Animation::NO_ITEM, true);
	EXPECT_EQ(NULL_OBJECT_ID, singleShot.get_shown_object_id());
	EXPECT_TRUE(singleShot.advance());
	EXPECT_EQ(3, singleShot.get_value());
	auto loop = create_animation(0x01, Animation::NO_ITEM, true);
	EXPECT_TRUE(loop.advance());
	EXPECT_EQ(1, loop.get_value());

	// Invalid indexes show nothing while the animation is enabled, and it stands still
	auto invalid = create_animation(0x01, 1, true);
	invalid.set_last_child_index(5);
	EXPECT_EQ(NULL_OBJECT_ID, invalid.get_shown_object_id());
	EXPECT_FALSE(invalid.advance());
	invalid.change_enabled(false);
	EXPECT_EQ(101, invalid.get_shown_object_id());
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ScaledGraphicAttributeIDsMatchAnnexB)
{
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	VTObject::AttributeError error = VTObject::AttributeError::AnyOtherError;

	// Scaled Graphic, ISO 11783-6 Table B.76
	ScaledGraphicObject scaled;
	scaled.set_width(100);
	scaled.set_height(50);
	scaled.set_scale_type(0x0B);
	scaled.set_options(0x01);
	scaled.set_graphic_id(1234);
	expect_attribute_ids(scaled, { { 0, 48 }, { 1, 100 }, { 2, 50 }, { 3, 0x0B }, { 4, 0x01 }, { 5, 1234 } });

	// The type is read-only (bracketed AID), so Change Attribute rejects it
	EXPECT_FALSE(scaled.set_attribute(0, 1, objects, error));
	EXPECT_EQ(error, VTObject::AttributeError::InvalidAttributeID);
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, AuxiliaryControlDesignatorType2WithANullReferenceIsValid)
{
	// A NULL auxiliary object reference is valid; checking it must not look up a missing object
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	auto designator = std::make_shared<AuxiliaryControlDesignatorType2>();
	designator->set_id(10);
	designator->set_auxiliary_object_id(NULL_OBJECT_ID);
	objects[designator->get_id()] = designator;

	EXPECT_TRUE(designator->get_is_valid(objects));

	designator->set_auxiliary_object_id(99); // Missing object
	EXPECT_FALSE(designator->get_is_valid(objects));
}

TEST(VIRTUAL_TERMINAL_OBJECT_TESTS, ScaledGraphicIsAllowedInItsParents)
{
	// ISO 11783-6:2018 Table A.2
	std::map<std::uint16_t, std::shared_ptr<VTObject>> objects;
	const auto add = [&objects](std::uint16_t id, const std::shared_ptr<VTObject> &object) {
		object->set_id(id);
		objects[id] = object;
	};
	add(1, std::make_shared<ScaledGraphicObject>());
	add(2, std::make_shared<OutputString>());
	add(3, std::make_shared<FillAttributes>());

	const auto expectChildTypes = [&objects](const std::shared_ptr<VTObject> &parent) {
		parent->set_id(100);
		parent->add_child(1, 0, 0);
		EXPECT_TRUE(parent->get_is_valid(objects)) << "Parent type " << static_cast<int>(parent->get_object_type());
		parent->add_child(3, 0, 0);
		EXPECT_FALSE(parent->get_is_valid(objects)) << "Parent type " << static_cast<int>(parent->get_object_type());
	};
	expectChildTypes(std::make_shared<WorkingSet>());
	expectChildTypes(std::make_shared<DataMask>());
	expectChildTypes(std::make_shared<AlarmMask>());
	expectChildTypes(std::make_shared<Container>());
	expectChildTypes(std::make_shared<Key>());
	expectChildTypes(std::make_shared<Button>());
}
