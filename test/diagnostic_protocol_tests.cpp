#include <array>
#include <atomic>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/isobus_diagnostic_protocol.hpp"
#include "isobus/utility/system_timing.hpp"

#include "helpers/control_function_helpers.hpp"
#include "helpers/messaging_helpers.hpp"
#include "helpers/test_fixture.hpp"

using namespace isobus;

class DiagnosticProtocolTest : public AgIsoStackTestFixture
{
	// Wrapper to give tests a more meaningful name - no content.
};

TEST_F(DiagnosticProtocolTest, CreateAndDestroyProtocolObjects)
{
	NAME TestDeviceNAME(0);
	auto TestInternalECU = CANNetworkManager::CANNetwork.create_internal_control_function(TestDeviceNAME, 0, 0x1C);

	std::unique_ptr<DiagnosticProtocol> diagnosticProtocol;
	diagnosticProtocol.reset(new DiagnosticProtocol(TestInternalECU));
	EXPECT_TRUE(diagnosticProtocol->initialize());
	EXPECT_FALSE(diagnosticProtocol->initialize()); // Should not be able to initialize twice

	auto pgnRequestProtocol = TestInternalECU->get_pgn_request_protocol().lock();
	ASSERT_TRUE(pgnRequestProtocol);

	EXPECT_NO_THROW(diagnosticProtocol->terminate());
	diagnosticProtocol.reset();

	EXPECT_EQ(pgnRequestProtocol->get_number_registered_pgn_request_callbacks(), 0);
	EXPECT_EQ(pgnRequestProtocol->get_number_registered_request_for_repetition_rate_callbacks(), 1); // The heartbeat is registered by default

	pgnRequestProtocol.reset();

	CANNetworkManager::CANNetwork.deactivate_control_function(TestInternalECU);
}

TEST_F(DiagnosticProtocolTest, IdentificationFieldValidation)
{
	NAME TestDeviceNAME(0);
	auto TestInternalECU = CANNetworkManager::CANNetwork.create_internal_control_function(TestDeviceNAME, 0, 0x1C);
	DiagnosticProtocol protocolUnderTest(TestInternalECU);

	EXPECT_TRUE(protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::SerialNumber, "1234"));
	EXPECT_TRUE(protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::HardwareID, ""));
	EXPECT_TRUE(protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::HardwareID, "HW-1234"));
	EXPECT_TRUE(protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::HardwareID, "000533#JC8012P4A1C"));
	EXPECT_FALSE(protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::NumberOfFields, "1234"));
	EXPECT_FALSE(protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::SerialNumber, "12*34"));

	EXPECT_TRUE(protocolUnderTest.set_software_id_field(0, "App v1.0"));
	EXPECT_TRUE(protocolUnderTest.set_software_id_field(0, "App v1.0#Module v1.0"));
	EXPECT_FALSE(protocolUnderTest.set_software_id_field(0, "App*v1.0"));
	EXPECT_FALSE(protocolUnderTest.set_software_id_field(1, "*"));
	// ISO 11783-12:2019 A.3: at most 125 fields
	EXPECT_TRUE(protocolUnderTest.set_software_id_field(124, "Last field"));
	EXPECT_FALSE(protocolUnderTest.set_software_id_field(125, "Too far"));
	EXPECT_FALSE(protocolUnderTest.set_software_id_field(0xFFFFFFFF, "Too far"));
	EXPECT_TRUE(protocolUnderTest.set_software_id_field(124, ""));

	// ISO 11783-12:2019 A.4: up to 200 characters, counting the "*" after each field
	const std::string oneHundredNinetyNineCharacters(199, 'A');
	EXPECT_TRUE(protocolUnderTest.set_software_id_field(0, oneHundredNinetyNineCharacters));
	EXPECT_FALSE(protocolUnderTest.set_software_id_field(1, "B"));
	EXPECT_FALSE(protocolUnderTest.set_software_id_field(0, oneHundredNinetyNineCharacters + "A"));

	EXPECT_TRUE(protocolUnderTest.set_product_identification_code("Code"));
	EXPECT_FALSE(protocolUnderTest.set_product_identification_code("Co*de"));
	EXPECT_FALSE(protocolUnderTest.set_product_identification_brand("Brand*"));
	EXPECT_FALSE(protocolUnderTest.set_product_identification_model("*Model"));

	// ISO 11783-12 A.14 to A.16: up to 50 characters
	const std::string fiftyCharacters(50, 'A');
	const std::string fiftyOneCharacters(51, 'A');
	EXPECT_TRUE(protocolUnderTest.set_product_identification_code(fiftyCharacters));
	EXPECT_FALSE(protocolUnderTest.set_product_identification_code(fiftyOneCharacters));
	EXPECT_TRUE(protocolUnderTest.set_product_identification_brand(fiftyCharacters));
	EXPECT_FALSE(protocolUnderTest.set_product_identification_brand(fiftyOneCharacters));
	EXPECT_TRUE(protocolUnderTest.set_product_identification_model(fiftyCharacters));
	EXPECT_FALSE(protocolUnderTest.set_product_identification_model(fiftyOneCharacters));

	CANNetworkManager::CANNetwork.deactivate_control_function(TestInternalECU);
}

TEST_F(DiagnosticProtocolTest, IdentificationFieldsRejectControlCharacters)
{
	NAME TestDeviceNAME(0);
	auto TestInternalECU = CANNetworkManager::CANNetwork.create_internal_control_function(TestDeviceNAME, 0, 0x1D);
	DiagnosticProtocol protocolUnderTest(TestInternalECU);

	EXPECT_FALSE(protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::SerialNumber, "12\n34"));
	EXPECT_FALSE(protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::SerialNumber, "1234\x7F"));
	EXPECT_FALSE(protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::SerialNumber, "1234\x85"));
	EXPECT_TRUE(protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::SerialNumber, "1234\xC4"));
	EXPECT_TRUE(protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::SerialNumber, "12#34"));

	CANNetworkManager::CANNetwork.deactivate_control_function(TestInternalECU);
}

TEST_F(DiagnosticProtocolTest, MessageEncoding)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto TestInternalECU = test_helpers::claim_internal_control_function(0xAA, 0, time_source);
	auto TestPartneredECU = test_helpers::force_claim_partnered_control_function(0xAB, 0);
	DiagnosticProtocol protocolUnderTest(TestInternalECU, DiagnosticProtocol::NetworkType::SAEJ1939Network1PrimaryVehicleNetwork);

	EXPECT_FALSE(protocolUnderTest.get_initialized());
	protocolUnderTest.initialize();
	EXPECT_TRUE(protocolUnderTest.get_initialized());

	// How long the address claim takes varies between platforms. Two DM1 periods later the DM1 schedule
	// restarts with the first DM1 of this test, so the periodic DM1s don't depend on the claim.
	time_source.update_for_ms(2000);

	// Get the virtual CAN plugin back to a known state
	CANMessageFrame testFrame = {};
	while (!testPlugin.get_queue_empty())
	{
		testPlugin.read_frame(testFrame);
	}
	ASSERT_TRUE(testPlugin.get_queue_empty());

	// Ready to run some tests
	std::cerr << "These tests use TP CM to transmit." << std::endl;

	{
		// Test ECU ID format against J1939-71
		protocolUnderTest.set_ecu_id_field(isobus::DiagnosticProtocol::ECUIdentificationFields::HardwareID, "Some Hardware ID");
		protocolUnderTest.set_ecu_id_field(isobus::DiagnosticProtocol::ECUIdentificationFields::Location, "The Internet");
		protocolUnderTest.set_ecu_id_field(isobus::DiagnosticProtocol::ECUIdentificationFields::ManufacturerName, "None");
		protocolUnderTest.set_ecu_id_field(isobus::DiagnosticProtocol::ECUIdentificationFields::PartNumber, "1234");
		protocolUnderTest.set_ecu_id_field(isobus::DiagnosticProtocol::ECUIdentificationFields::SerialNumber, "9876");
		protocolUnderTest.set_ecu_id_field(isobus::DiagnosticProtocol::ECUIdentificationFields::Type, "AgISOStack");
		// Out of range, must be ignored rather than written past the end of the field list
		protocolUnderTest.set_ecu_id_field(isobus::DiagnosticProtocol::ECUIdentificationFields::NumberOfFields, "Out of range");

		// Use a PGN request to trigger sending it from the protocol
		testFrame.dataLength = 3;
		testFrame.identifier = test_helpers::create_ext_can_id(6, 0xEA00, TestInternalECU, TestPartneredECU);
		testFrame.data[0] = 0xC5;
		testFrame.data[1] = 0xFD;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();

		// Simulate some time
		time_source.update_for_ms(5);

		// Make sure we're using ISO mode for this parsing to work
		ASSERT_FALSE(protocolUnderTest.get_j1939_mode());

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		std::uint16_t expectedLength = 56; // This is all strings lengths plus delimiters

		// RTS Message
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CECABAA, testFrame.identifier); // TP CM from address AA
		EXPECT_EQ(0x10, testFrame.data[0]); // RTS Multiplexer
		EXPECT_EQ(expectedLength & 0xFF, testFrame.data[1]); // Length LSB
		EXPECT_EQ((expectedLength >> 8) & 0xFF, testFrame.data[2]); // Length MSB
		EXPECT_EQ(0x08, testFrame.data[3]); // Number of frames in session (based on length)
		EXPECT_EQ(0x10, testFrame.data[4]); // Always 0xFF
		EXPECT_EQ(0xC5, testFrame.data[5]); // PGN LSB
		EXPECT_EQ(0xFD, testFrame.data[6]); // PGN
		EXPECT_EQ(0x00, testFrame.data[7]); // PGN MSB

		// Send CTS message
		testFrame.dataLength = 8;
		testFrame.identifier = test_helpers::create_ext_can_id(6, 0xEC00, TestInternalECU, TestPartneredECU);
		testFrame.data[0] = 0x11; // CTS Multiplexer
		testFrame.data[1] = 0x08; // Number of frames to send
		testFrame.data[2] = 0x01;
		testFrame.data[3] = 0xFF;
		testFrame.data[4] = 0xFF;
		testFrame.data[5] = 0xC5;
		testFrame.data[6] = 0xFD;
		testFrame.data[7] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// CM DATA Payload Frame 1
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // DT from address AA
		EXPECT_EQ(0x01, testFrame.data[0]); // Sequence 1
		EXPECT_EQ('1', testFrame.data[1]); // Part Number index 0
		EXPECT_EQ('2', testFrame.data[2]); // Part Number index 1
		EXPECT_EQ('3', testFrame.data[3]); // Part Number index 2
		EXPECT_EQ('4', testFrame.data[4]); // Part Number index 3
		EXPECT_EQ('*', testFrame.data[5]); // Delimiter
		EXPECT_EQ('9', testFrame.data[6]); // Serial number index 0
		EXPECT_EQ('8', testFrame.data[7]); // Serial number index 1

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// CM DATA Payload Frame 2
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // DT from address AA
		EXPECT_EQ(0x02, testFrame.data[0]); // Sequence 2
		EXPECT_EQ('7', testFrame.data[1]); // Serial number index 2
		EXPECT_EQ('6', testFrame.data[2]); // Serial number index 3
		EXPECT_EQ('*', testFrame.data[3]); // Delimiter
		EXPECT_EQ('T', testFrame.data[4]); // Location index 0
		EXPECT_EQ('h', testFrame.data[5]); // Location index 1
		EXPECT_EQ('e', testFrame.data[6]); // Location index 2
		EXPECT_EQ(' ', testFrame.data[7]); // Location index 3

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// CM DATA Payload Frame 3
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // DT from address AA
		EXPECT_EQ(0x03, testFrame.data[0]); // Sequence 3
		EXPECT_EQ('I', testFrame.data[1]); // Location index 4
		EXPECT_EQ('n', testFrame.data[2]); // Location index 5
		EXPECT_EQ('t', testFrame.data[3]); // Location index 6
		EXPECT_EQ('e', testFrame.data[4]); // Location index 7
		EXPECT_EQ('r', testFrame.data[5]); // Location index 8
		EXPECT_EQ('n', testFrame.data[6]); // Location index 9
		EXPECT_EQ('e', testFrame.data[7]); // Location index 10

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// CM DATA Payload Frame 4
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // DT from address AA
		EXPECT_EQ(0x04, testFrame.data[0]); // Sequence 4
		EXPECT_EQ('t', testFrame.data[1]); // Location index 11
		EXPECT_EQ('*', testFrame.data[2]); // Delimiter
		EXPECT_EQ('A', testFrame.data[3]); // Type Index 0
		EXPECT_EQ('g', testFrame.data[4]); // Type Index 1
		EXPECT_EQ('I', testFrame.data[5]); // Type Index 2
		EXPECT_EQ('S', testFrame.data[6]); // Type Index 3
		EXPECT_EQ('O', testFrame.data[7]); // Type Index 4

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// CM DATA Payload Frame 5
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // DT from address AA
		EXPECT_EQ(0x05, testFrame.data[0]); // Sequence 5
		EXPECT_EQ('S', testFrame.data[1]); // Type Index 5
		EXPECT_EQ('t', testFrame.data[2]); // Type Index 6
		EXPECT_EQ('a', testFrame.data[3]); // Type Index 7
		EXPECT_EQ('c', testFrame.data[4]); // Type Index 8
		EXPECT_EQ('k', testFrame.data[5]); // Type Index 9
		EXPECT_EQ('*', testFrame.data[6]); // Delimiter
		EXPECT_EQ('N', testFrame.data[7]); // Manufacturer index 0

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// CM DATA Payload Frame 6
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // DT from address AA
		EXPECT_EQ(0x06, testFrame.data[0]); // Sequence 6
		EXPECT_EQ('o', testFrame.data[1]); // Manufacturer index 1
		EXPECT_EQ('n', testFrame.data[2]); // Manufacturer index 2
		EXPECT_EQ('e', testFrame.data[3]); // Manufacturer index 3
		EXPECT_EQ('*', testFrame.data[4]); // Delimiter
		EXPECT_EQ('S', testFrame.data[5]); // Hardware ID Index 0
		EXPECT_EQ('o', testFrame.data[6]); // Hardware ID Index 1
		EXPECT_EQ('m', testFrame.data[7]); // Hardware ID Index 2

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// CM DATA Payload Frame 7
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // DT from address AA
		EXPECT_EQ(0x07, testFrame.data[0]); // Sequence 7
		EXPECT_EQ('e', testFrame.data[1]); // Hardware ID Index 3
		EXPECT_EQ(' ', testFrame.data[2]); // Hardware ID Index 4
		EXPECT_EQ('H', testFrame.data[3]); // Hardware ID Index 5
		EXPECT_EQ('a', testFrame.data[4]); // Hardware ID Index 6
		EXPECT_EQ('r', testFrame.data[5]); // Hardware ID Index 7
		EXPECT_EQ('d', testFrame.data[6]); // Hardware ID Index 8
		EXPECT_EQ('w', testFrame.data[7]); // Hardware ID Index 9

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// CM DATA Payload Frame 8
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // DT from address AA
		EXPECT_EQ(0x08, testFrame.data[0]); // Sequence 8
		EXPECT_EQ('a', testFrame.data[1]); // Hardware ID Index 10
		EXPECT_EQ('r', testFrame.data[2]); // Hardware ID Index 11
		EXPECT_EQ('e', testFrame.data[3]); // Hardware ID Index 12
		EXPECT_EQ(' ', testFrame.data[4]); // Hardware ID Index 13
		EXPECT_EQ('I', testFrame.data[5]); // Hardware ID Index 14
		EXPECT_EQ('D', testFrame.data[6]); // Hardware ID Index 15
		EXPECT_EQ('*', testFrame.data[7]); // Delimiter (end of the message)

		// Send EOM ACK
		testFrame.dataLength = 8;
		testFrame.identifier = test_helpers::create_ext_can_id(6, 0xEC00, TestInternalECU, TestPartneredECU);
		testFrame.data[0] = 0x13; // EOM Multiplexer
		testFrame.data[1] = expectedLength & 0xFF;
		testFrame.data[2] = (expectedLength >> 8) & 0xFF;
		testFrame.data[3] = 0x08; // Number of frames
		testFrame.data[4] = 0xFF;
		testFrame.data[5] = 0xC5;
		testFrame.data[6] = 0xFD;
		testFrame.data[7] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
	}

	{
		// Re-test in J1939 mode. Should omit the hardware ID
		protocolUnderTest.set_j1939_mode(true);

		// Use a PGN request to trigger sending it from the protocol
		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAAAAB;
		testFrame.data[0] = 0xC5;
		testFrame.data[1] = 0xFD;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();

		protocolUnderTest.update();

		// Make sure we're using ISO mode for this parsing to work
		ASSERT_TRUE(protocolUnderTest.get_j1939_mode());

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// DM1 might be sent in j1939 mode, need to screen it out
		if (((testFrame.identifier >> 8) & 0xFFFF) == 0xFECA)
		{
			EXPECT_TRUE(testPlugin.read_frame(testFrame));
		}

		std::uint16_t expectedLength = 39; // This is all strings lengths plus delimiters

		// RTS Message
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CECABAA, testFrame.identifier); // TP CM from address AA
		EXPECT_EQ(0x10, testFrame.data[0]); // RTS Multiplexer
		EXPECT_EQ(expectedLength & 0xFF, testFrame.data[1]); // Length LSB
		EXPECT_EQ((expectedLength >> 8) & 0xFF, testFrame.data[2]); // Length MSB
		EXPECT_EQ(0x06, testFrame.data[3]); // Number of frames in session (based on length)
		EXPECT_EQ(0x10, testFrame.data[4]); // Always 0x10
		EXPECT_EQ(0xC5, testFrame.data[5]); // PGN LSB
		EXPECT_EQ(0xFD, testFrame.data[6]); // PGN
		EXPECT_EQ(0x00, testFrame.data[7]); // PGN MSB

		// Send CTS message
		testFrame.dataLength = 8;
		testFrame.identifier = test_helpers::create_ext_can_id(6, 0xEC00, TestInternalECU, TestPartneredECU);
		testFrame.data[0] = 0x11; // CTS Multiplexer
		testFrame.data[1] = 0x06; // Number of frames to send
		testFrame.data[2] = 0x01;
		testFrame.data[3] = 0xFF;
		testFrame.data[4] = 0xFF;
		testFrame.data[5] = 0xC5;
		testFrame.data[6] = 0xFD;
		testFrame.data[7] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// DM1 might be sent in j1939 mode, need to screen it out
		if (((testFrame.identifier >> 8) & 0xFFFF) == 0xFECA)
		{
			EXPECT_TRUE(testPlugin.read_frame(testFrame));
		}

		// BAM Payload Frame 1
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x01, testFrame.data[0]); // Sequence 1
		EXPECT_EQ('1', testFrame.data[1]); // Part Number index 0
		EXPECT_EQ('2', testFrame.data[2]); // Part Number index 1
		EXPECT_EQ('3', testFrame.data[3]); // Part Number index 2
		EXPECT_EQ('4', testFrame.data[4]); // Part Number index 3
		EXPECT_EQ('*', testFrame.data[5]); // Delimiter
		EXPECT_EQ('9', testFrame.data[6]); // Serial number index 0
		EXPECT_EQ('8', testFrame.data[7]); // Serial number index 1

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// DM1 might be sent in j1939 mode, need to screen it out
		if (((testFrame.identifier >> 8) & 0xFFFF) == 0xFECA)
		{
			EXPECT_TRUE(testPlugin.read_frame(testFrame));
		}

		// BAM Payload Frame 2
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x02, testFrame.data[0]); // Sequence 2
		EXPECT_EQ('7', testFrame.data[1]); // Serial number index 2
		EXPECT_EQ('6', testFrame.data[2]); // Serial number index 3
		EXPECT_EQ('*', testFrame.data[3]); // Delimiter
		EXPECT_EQ('T', testFrame.data[4]); // Location index 0
		EXPECT_EQ('h', testFrame.data[5]); // Location index 1
		EXPECT_EQ('e', testFrame.data[6]); // Location index 2
		EXPECT_EQ(' ', testFrame.data[7]); // Location index 3

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// DM1 might be sent in j1939 mode, need to screen it out
		if (((testFrame.identifier >> 8) & 0xFFFF) == 0xFECA)
		{
			EXPECT_TRUE(testPlugin.read_frame(testFrame));
		}

		// BAM Payload Frame 3
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x03, testFrame.data[0]); // Sequence 3
		EXPECT_EQ('I', testFrame.data[1]); // Location index 4
		EXPECT_EQ('n', testFrame.data[2]); // Location index 5
		EXPECT_EQ('t', testFrame.data[3]); // Location index 6
		EXPECT_EQ('e', testFrame.data[4]); // Location index 7
		EXPECT_EQ('r', testFrame.data[5]); // Location index 8
		EXPECT_EQ('n', testFrame.data[6]); // Location index 9
		EXPECT_EQ('e', testFrame.data[7]); // Location index 10

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// DM1 might be sent in j1939 mode, need to screen it out
		if (((testFrame.identifier >> 8) & 0xFFFF) == 0xFECA)
		{
			EXPECT_TRUE(testPlugin.read_frame(testFrame));
		}

		// BAM Payload Frame 4
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x04, testFrame.data[0]); // Sequence 4
		EXPECT_EQ('t', testFrame.data[1]); // Location index 11
		EXPECT_EQ('*', testFrame.data[2]); // Delimiter
		EXPECT_EQ('A', testFrame.data[3]); // Type Index 0
		EXPECT_EQ('g', testFrame.data[4]); // Type Index 1
		EXPECT_EQ('I', testFrame.data[5]); // Type Index 2
		EXPECT_EQ('S', testFrame.data[6]); // Type Index 3
		EXPECT_EQ('O', testFrame.data[7]); // Type Index 4

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// DM1 might be sent in j1939 mode, need to screen it out
		if (((testFrame.identifier >> 8) & 0xFFFF) == 0xFECA)
		{
			EXPECT_TRUE(testPlugin.read_frame(testFrame));
		}

		// BAM Payload Frame 5
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x05, testFrame.data[0]); // Sequence 5
		EXPECT_EQ('S', testFrame.data[1]); // Type Index 5
		EXPECT_EQ('t', testFrame.data[2]); // Type Index 6
		EXPECT_EQ('a', testFrame.data[3]); // Type Index 7
		EXPECT_EQ('c', testFrame.data[4]); // Type Index 8
		EXPECT_EQ('k', testFrame.data[5]); // Type Index 9
		EXPECT_EQ('*', testFrame.data[6]); // Delimiter
		EXPECT_EQ('N', testFrame.data[7]); // Manufacturer index 0

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// DM1 might be sent in j1939 mode, need to screen it out
		if (((testFrame.identifier >> 8) & 0xFFFF) == 0xFECA)
		{
			EXPECT_TRUE(testPlugin.read_frame(testFrame));
		}

		// BAM Payload Frame 6
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x06, testFrame.data[0]); // Sequence 6
		EXPECT_EQ('o', testFrame.data[1]); // Manufacturer index 1
		EXPECT_EQ('n', testFrame.data[2]); // Manufacturer index 2
		EXPECT_EQ('e', testFrame.data[3]); // Manufacturer index 3
		EXPECT_EQ('*', testFrame.data[4]); // Delimiter
		EXPECT_EQ(0xFF, testFrame.data[5]); // Padding
		EXPECT_EQ(0xFF, testFrame.data[6]); // Padding
		EXPECT_EQ(0xFF, testFrame.data[7]); // Padding

		// Send EOM ACK
		testFrame.dataLength = 8;
		testFrame.identifier = test_helpers::create_ext_can_id(6, 0xEC00, TestInternalECU, TestPartneredECU);
		testFrame.data[0] = 0x13; // EOM Multiplexer
		testFrame.data[1] = expectedLength & 0xFF;
		testFrame.data[2] = (expectedLength >> 8) & 0xFF;
		testFrame.data[3] = 0x06; // Number of frames
		testFrame.data[4] = 0xFF;
		testFrame.data[5] = 0xC5;
		testFrame.data[6] = 0xFD;
		testFrame.data[7] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();

		protocolUnderTest.set_j1939_mode(false);
		EXPECT_FALSE(protocolUnderTest.get_j1939_mode());

		// Clear any remaining DM1s
		time_source.update_for_ms(101);
		while (!testPlugin.get_queue_empty())
		{
			testPlugin.read_frame(testFrame);
		}
	}

	{
		/// Now, test software ID against J1939-71
		protocolUnderTest.set_software_id_field(0, "Unit Test 1.0.0");
		protocolUnderTest.set_software_id_field(1, "Another version x.x.x.x");
		// A cleared last field is removed, so it doesn't add an empty field to the message
		EXPECT_TRUE(protocolUnderTest.set_software_id_field(2, "Temporary"));
		EXPECT_TRUE(protocolUnderTest.set_software_id_field(2, ""));
		// Clearing a field that was never set doesn't add one either
		EXPECT_TRUE(protocolUnderTest.set_software_id_field(5, ""));

		// Use a PGN request to trigger sending it from the protocol
		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAAAAB;
		testFrame.data[0] = 0xDA;
		testFrame.data[1] = 0xFE;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();

		protocolUnderTest.update();

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		std::uint16_t expectedLength = 41; // This is all strings lengths plus delimiters and number of versions field

		// RTS Message
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CECABAA, testFrame.identifier); // TP CM from address AA
		EXPECT_EQ(0x10, testFrame.data[0]); // RTS Multiplexer
		EXPECT_EQ(expectedLength & 0xFF, testFrame.data[1]); // Length LSB
		EXPECT_EQ((expectedLength >> 8) & 0xFF, testFrame.data[2]); // Length MSB
		EXPECT_EQ(0x06, testFrame.data[3]); // Number of frames in session (based on length)
		EXPECT_EQ(0x10, testFrame.data[4]); // Always 0x10
		EXPECT_EQ(0xDA, testFrame.data[5]); // PGN LSB
		EXPECT_EQ(0xFE, testFrame.data[6]); // PGN
		EXPECT_EQ(0x00, testFrame.data[7]); // PGN MSB

		// Send CTS message
		testFrame.dataLength = 8;
		testFrame.identifier = test_helpers::create_ext_can_id(6, 0xEC00, TestInternalECU, TestPartneredECU);
		testFrame.data[0] = 0x11; // CTS Multiplexer
		testFrame.data[1] = 0x06; // Number of frames to send
		testFrame.data[2] = 0x01;
		testFrame.data[3] = 0xFF;
		testFrame.data[4] = 0xFF;
		testFrame.data[5] = 0xDA;
		testFrame.data[6] = 0xFE;
		testFrame.data[7] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 1
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x01, testFrame.data[0]); // Sequence 1
		EXPECT_EQ(0x02, testFrame.data[1]); // Number of Software Identification Fields
		EXPECT_EQ('U', testFrame.data[2]); // Version 0, index 0
		EXPECT_EQ('n', testFrame.data[3]); // Version 0, index 1
		EXPECT_EQ('i', testFrame.data[4]); // Version 0, index 2
		EXPECT_EQ('t', testFrame.data[5]); // Version 0, index 3
		EXPECT_EQ(' ', testFrame.data[6]); // Version 0, index 4
		EXPECT_EQ('T', testFrame.data[7]); // Version 0, index 5

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 2
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x02, testFrame.data[0]); // Sequence 2
		EXPECT_EQ('e', testFrame.data[1]); // Version 0, index 6
		EXPECT_EQ('s', testFrame.data[2]); // Version 0, index 7
		EXPECT_EQ('t', testFrame.data[3]); // Version 0, index 8
		EXPECT_EQ(' ', testFrame.data[4]); // Version 0, index 9
		EXPECT_EQ('1', testFrame.data[5]); // Version 0, index 10
		EXPECT_EQ('.', testFrame.data[6]); // Version 0, index 11
		EXPECT_EQ('0', testFrame.data[7]); // Version 0, index 12

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 3
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x03, testFrame.data[0]); // Sequence 3
		EXPECT_EQ('.', testFrame.data[1]); // Version 0, index 13
		EXPECT_EQ('0', testFrame.data[2]); // Delimiter
		EXPECT_EQ('*', testFrame.data[3]); // Version 1, index 0
		EXPECT_EQ('A', testFrame.data[4]); // Version 1, index 1
		EXPECT_EQ('n', testFrame.data[5]); // Version 1, index 2
		EXPECT_EQ('o', testFrame.data[6]); // Version 1, index 3
		EXPECT_EQ('t', testFrame.data[7]); // Version 1, index 4

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 4
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x04, testFrame.data[0]); // Sequence 4
		EXPECT_EQ('h', testFrame.data[1]); // Version 1, index 5
		EXPECT_EQ('e', testFrame.data[2]); // Version 1, index 6
		EXPECT_EQ('r', testFrame.data[3]); // Version 1, index 7
		EXPECT_EQ(' ', testFrame.data[4]); // Version 1, index 8
		EXPECT_EQ('v', testFrame.data[5]); // Version 1, index 9
		EXPECT_EQ('e', testFrame.data[6]); // Version 1, index 10
		EXPECT_EQ('r', testFrame.data[7]); // Version 1, index 11

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 5
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x05, testFrame.data[0]); // Sequence 5
		EXPECT_EQ('s', testFrame.data[1]); // Version 1, index 12
		EXPECT_EQ('i', testFrame.data[2]); // Version 1, index 13
		EXPECT_EQ('o', testFrame.data[3]); // Version 1, index 14
		EXPECT_EQ('n', testFrame.data[4]); // Version 1, index 15
		EXPECT_EQ(' ', testFrame.data[5]); // Version 1, index 16
		EXPECT_EQ('x', testFrame.data[6]); // Version 1, index 17
		EXPECT_EQ('.', testFrame.data[7]); // Version 1, index 18
		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 6
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x06, testFrame.data[0]); // Sequence 6
		EXPECT_EQ('x', testFrame.data[1]); // Version 1, index 19
		EXPECT_EQ('.', testFrame.data[2]); // Version 1, index 20
		EXPECT_EQ('x', testFrame.data[3]); // Version 1, index 21
		EXPECT_EQ('.', testFrame.data[4]); // Version 1, index 22
		EXPECT_EQ('x', testFrame.data[5]); // Version 1, index 23
		EXPECT_EQ('*', testFrame.data[6]); // Delimiter
		EXPECT_EQ(0xFF, testFrame.data[7]); // Padding

		// Send EOM ACK
		testFrame.dataLength = 8;
		testFrame.identifier = test_helpers::create_ext_can_id(6, 0xEC00, TestInternalECU, TestPartneredECU);
		testFrame.data[0] = 0x13; // EOM Multiplexer
		testFrame.data[1] = expectedLength & 0xFF;
		testFrame.data[2] = (expectedLength >> 8) & 0xFF;
		testFrame.data[3] = 0x06; // Number of frames
		testFrame.data[4] = 0xFF;
		testFrame.data[5] = 0xDA;
		testFrame.data[6] = 0xFE;
		testFrame.data[7] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
	}

	{
		// Test diagnostic protocol identification message
		// Use a PGN request to trigger sending it from the protocol
		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAAAAB;
		testFrame.data[0] = 0x32;
		testFrame.data[1] = 0xFD;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();

		protocolUnderTest.update();

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18FD32AA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x00, testFrame.data[0]); // No protocols in addition to ISO 11783 (ISO 11783-12 A.6)
		EXPECT_EQ(0xFF, testFrame.data[1]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[2]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[3]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[4]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[5]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[6]); // Padding
		EXPECT_EQ(0xFF, testFrame.data[7]); // Padding
	}

	{
		// Test Product Identification
		protocolUnderTest.set_product_identification_code("1234567890ABC");
		protocolUnderTest.set_product_identification_brand("Open-Agriculture");
		protocolUnderTest.set_product_identification_model("AgIsoStack++");
		// Use a PGN request to trigger sending it
		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAAAAB;
		testFrame.data[0] = 0x8D;
		testFrame.data[1] = 0xFC;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();

		protocolUnderTest.update();

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		std::uint16_t expectedLength = 44; // This is all strings lengths plus delimiters

		// RTS Message
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CECABAA, testFrame.identifier); // TP CM from address AA
		EXPECT_EQ(0x10, testFrame.data[0]); // RTS Multiplexer
		EXPECT_EQ(expectedLength & 0xFF, testFrame.data[1]); // Length LSB
		EXPECT_EQ((expectedLength >> 8) & 0xFF, testFrame.data[2]); // Length MSB
		EXPECT_EQ(0x07, testFrame.data[3]); // Number of frames in session (based on length)
		EXPECT_EQ(0x10, testFrame.data[4]); // Always 0x10
		EXPECT_EQ(0x8D, testFrame.data[5]); // PGN LSB
		EXPECT_EQ(0xFC, testFrame.data[6]); // PGN
		EXPECT_EQ(0x00, testFrame.data[7]); // PGN MSB

		// Send CTS message
		testFrame.dataLength = 8;
		testFrame.identifier = test_helpers::create_ext_can_id(6, 0xEC00, TestInternalECU, TestPartneredECU);
		testFrame.data[0] = 0x11; // CTS Multiplexer
		testFrame.data[1] = 0x07; // Number of frames to send
		testFrame.data[2] = 0x01;
		testFrame.data[3] = 0xFF;
		testFrame.data[4] = 0xFF;
		testFrame.data[5] = 0x8D;
		testFrame.data[6] = 0xFC;
		testFrame.data[7] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 1
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x01, testFrame.data[0]); // Sequence 1
		EXPECT_EQ('1', testFrame.data[1]); // ID Code index 0
		EXPECT_EQ('2', testFrame.data[2]); // ID Code index 1
		EXPECT_EQ('3', testFrame.data[3]); // ID Code index 2
		EXPECT_EQ('4', testFrame.data[4]); // ID Code index 3
		EXPECT_EQ('5', testFrame.data[5]); // ID Code index 4
		EXPECT_EQ('6', testFrame.data[6]); // ID Code index 5
		EXPECT_EQ('7', testFrame.data[7]); // ID Code index 6

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 2
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x02, testFrame.data[0]); // Sequence 2
		EXPECT_EQ('8', testFrame.data[1]); // ID Code index 7
		EXPECT_EQ('9', testFrame.data[2]); // ID Code index 8
		EXPECT_EQ('0', testFrame.data[3]); // ID Code index 9
		EXPECT_EQ('A', testFrame.data[4]); // ID Code index 10
		EXPECT_EQ('B', testFrame.data[5]); // ID Code index 11
		EXPECT_EQ('C', testFrame.data[6]); // ID Code index 12
		EXPECT_EQ('*', testFrame.data[7]); // Delimiter

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 3
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x03, testFrame.data[0]); // Sequence 3
		EXPECT_EQ('O', testFrame.data[1]); // Brand index 0
		EXPECT_EQ('p', testFrame.data[2]); // Brand index 1
		EXPECT_EQ('e', testFrame.data[3]); // Brand index 2
		EXPECT_EQ('n', testFrame.data[4]); // Brand index 3
		EXPECT_EQ('-', testFrame.data[5]); // Brand index 4
		EXPECT_EQ('A', testFrame.data[6]); // Brand index 5
		EXPECT_EQ('g', testFrame.data[7]); // Brand index 6

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 4
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x04, testFrame.data[0]); // Sequence 4
		EXPECT_EQ('r', testFrame.data[1]); // Brand index 7
		EXPECT_EQ('i', testFrame.data[2]); // Brand index 8
		EXPECT_EQ('c', testFrame.data[3]); // Brand index 9
		EXPECT_EQ('u', testFrame.data[4]); // Brand index 10
		EXPECT_EQ('l', testFrame.data[5]); // Brand index 11
		EXPECT_EQ('t', testFrame.data[6]); // Brand index 12
		EXPECT_EQ('u', testFrame.data[7]); // Brand index 13

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 5
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x05, testFrame.data[0]); // Sequence 5
		EXPECT_EQ('r', testFrame.data[1]); // Brand index 14
		EXPECT_EQ('e', testFrame.data[2]); // Brand index 15
		EXPECT_EQ('*', testFrame.data[3]); // Delimiter
		EXPECT_EQ('A', testFrame.data[4]); // Model index 0
		EXPECT_EQ('g', testFrame.data[5]); // Model index 1
		EXPECT_EQ('I', testFrame.data[6]); // Model index 2
		EXPECT_EQ('s', testFrame.data[7]); // Model index 3

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 6
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x06, testFrame.data[0]); // Sequence 6
		EXPECT_EQ('o', testFrame.data[1]); // Model index 4
		EXPECT_EQ('S', testFrame.data[2]); // Model index 5
		EXPECT_EQ('t', testFrame.data[3]); // Model index 6
		EXPECT_EQ('a', testFrame.data[4]); // Model index 7
		EXPECT_EQ('c', testFrame.data[5]); // Model index 8
		EXPECT_EQ('k', testFrame.data[6]); // Model index 9
		EXPECT_EQ('+', testFrame.data[7]); // Model index 10

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 7
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x07, testFrame.data[0]); // Sequence 7
		EXPECT_EQ('+', testFrame.data[1]); // Model index 11
		EXPECT_EQ('*', testFrame.data[2]); // Delimiter
		EXPECT_EQ(0xFF, testFrame.data[3]); // Padding
		EXPECT_EQ(0xFF, testFrame.data[4]); // Padding
		EXPECT_EQ(0xFF, testFrame.data[5]); // Padding
		EXPECT_EQ(0xFF, testFrame.data[6]); // Padding
		EXPECT_EQ(0xFF, testFrame.data[7]); // Padding

		// Send EOM ACK
		testFrame.dataLength = 8;
		testFrame.identifier = test_helpers::create_ext_can_id(6, 0xEC00, TestInternalECU, TestPartneredECU);
		testFrame.data[0] = 0x13; // EOM Multiplexer
		testFrame.data[1] = expectedLength & 0xFF;
		testFrame.data[2] = (expectedLength >> 8) & 0xFF;
		testFrame.data[3] = 0x07; // Number of frames
		testFrame.data[4] = 0xFF;
		testFrame.data[5] = 0x8D;
		testFrame.data[6] = 0xFC;
		testFrame.data[7] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
	}

	// Make a few test DTCs
	isobus::DiagnosticProtocol::DiagnosticTroubleCode testDTC1(1234, isobus::DiagnosticProtocol::FailureModeIdentifier::ConditionExists, isobus::DiagnosticProtocol::LampStatus::None);
	isobus::DiagnosticProtocol::DiagnosticTroubleCode testDTC2(567, isobus::DiagnosticProtocol::FailureModeIdentifier::DataErratic, isobus::DiagnosticProtocol::LampStatus::AmberWarningLampSlowFlash);
	isobus::DiagnosticProtocol::DiagnosticTroubleCode testDTC3(8910, isobus::DiagnosticProtocol::FailureModeIdentifier::BadIntelligentDevice, isobus::DiagnosticProtocol::LampStatus::RedStopLampSolid);

	{
		// Test DM1
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC1, true);

		// Use a PGN request to trigger sending it immediately
		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAAAAB;
		testFrame.data[0] = 0xCA;
		testFrame.data[1] = 0xFE;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();

		protocolUnderTest.update();

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// A single DTC is 1 frame
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18FECAAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0xFF, testFrame.data[0]); // Lamp (unused in ISO11783 mode)
		EXPECT_EQ(0xFF, testFrame.data[1]); // Lamp (unused in ISO11783 mode)
		EXPECT_EQ(0xD2, testFrame.data[2]); // SPN LSB
		EXPECT_EQ(0x04, testFrame.data[3]); // SPN
		EXPECT_EQ(31, testFrame.data[4]); // SPN + FMI
		EXPECT_EQ(1, testFrame.data[5]); // Occurrence Count  + Conversion Method
		EXPECT_EQ(0xFF, testFrame.data[6]); // Padding
		EXPECT_EQ(0xFF, testFrame.data[7]); // Padding

		protocolUnderTest.set_j1939_mode(true);
		EXPECT_TRUE(protocolUnderTest.get_j1939_mode());

		// Validate in J1939 mode
		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAAAAB;
		testFrame.data[0] = 0xCA;
		testFrame.data[1] = 0xFE;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18FECAAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x00, testFrame.data[0]); // Lamp
		EXPECT_EQ(0xFF, testFrame.data[1]); // Flash (do not flash / solid)
		EXPECT_EQ(0xD2, testFrame.data[2]); // SPN LSB
		EXPECT_EQ(0x04, testFrame.data[3]); // SPN
		EXPECT_EQ(31, testFrame.data[4]); // SPN + FMI
		EXPECT_EQ(1, testFrame.data[5]); // Occurrence Count  + Conversion Method
		EXPECT_EQ(0xFF, testFrame.data[6]); // Padding
		EXPECT_EQ(0xFF, testFrame.data[7]); // Padding

		protocolUnderTest.set_j1939_mode(false);
		EXPECT_FALSE(protocolUnderTest.get_j1939_mode());

		// Test a DM1 with multiple DTCs in it
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC2, true);
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC3, true);
		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAFFAB; // A global request, so the multi-frame DM1 is a BAM
		testFrame.data[0] = 0xCA;
		testFrame.data[1] = 0xFE;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();

		std::uint16_t expectedBAMLength = 14; // This is 2 + 4 * number of DTCs

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// Broadcast Announce Message
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CECFFAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x20, testFrame.data[0]); // BAM Multiplexer
		EXPECT_EQ(expectedBAMLength & 0xFF, testFrame.data[1]); // Length LSB
		EXPECT_EQ((expectedBAMLength >> 8) & 0xFF, testFrame.data[2]); // Length MSB
		EXPECT_EQ(0x02, testFrame.data[3]); // Number of frames in session (based on length)
		EXPECT_EQ(0xFF, testFrame.data[4]); // Always 0xFF
		EXPECT_EQ(0xCA, testFrame.data[5]); // PGN LSB
		EXPECT_EQ(0xFE, testFrame.data[6]); // PGN
		EXPECT_EQ(0x00, testFrame.data[7]); // PGN MSB

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 1
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBFFAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x01, testFrame.data[0]); // Sequence 1
		EXPECT_EQ(0xFF, testFrame.data[1]); // Lamp / reserved
		EXPECT_EQ(0xFF, testFrame.data[2]); // Flash / reserved
		EXPECT_EQ(0xD2, testFrame.data[3]); // SPN 1
		EXPECT_EQ(0x04, testFrame.data[4]); // SPN 1
		EXPECT_EQ(31, testFrame.data[5]); // FMI 1
		EXPECT_EQ(1, testFrame.data[6]); // Count 1
		EXPECT_EQ(0x37, testFrame.data[7]); // SPN2

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 2
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBFFAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x02, testFrame.data[0]); // Sequence 2
		EXPECT_EQ(0x02, testFrame.data[1]); // SPN 2
		EXPECT_EQ(2, testFrame.data[2]); // FMI 2
		EXPECT_EQ(01, testFrame.data[3]); // Count 2
		EXPECT_EQ(0xCE, testFrame.data[4]); // SPN 3
		EXPECT_EQ(0x22, testFrame.data[5]); // SPN 3
		EXPECT_EQ(12, testFrame.data[6]); // FMI 3
		EXPECT_EQ(1, testFrame.data[7]); // Count 3
	}

	{
		// Test DM2
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC1, false);
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC2, false);
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC3, false);

		// Clearing the faults sends one DM1 without faults once the DM1 period allows it.
		// Let it go out before the DM2 request, so it isn't read in place of the DM2.
		time_source.update_for_ms(1001);
		protocolUnderTest.update();
		time_source.update_for_ms(5);
		while (!testPlugin.get_queue_empty())
		{
			testPlugin.read_frame(testFrame);
		}

		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAFFAB; // A global request, so the multi-frame DM2 is a BAM
		testFrame.data[0] = 0xCB;
		testFrame.data[1] = 0xFE;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));
		std::uint16_t expectedBAMLength = 14; // This is 2 + 4 * number of DTCs

		// Broadcast Announce Message
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CECFFAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x20, testFrame.data[0]); // BAM Multiplexer
		EXPECT_EQ(expectedBAMLength & 0xFF, testFrame.data[1]); // Length LSB
		EXPECT_EQ((expectedBAMLength >> 8) & 0xFF, testFrame.data[2]); // Length MSB
		EXPECT_EQ(0x02, testFrame.data[3]); // Number of frames in session (based on length)
		EXPECT_EQ(0xFF, testFrame.data[4]); // Always 0xFF
		EXPECT_EQ(0xCB, testFrame.data[5]); // PGN LSB
		EXPECT_EQ(0xFE, testFrame.data[6]); // PGN
		EXPECT_EQ(0x00, testFrame.data[7]); // PGN MSB

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 1
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBFFAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x01, testFrame.data[0]); // Sequence 1
		EXPECT_EQ(0xFF, testFrame.data[1]); // Lamp / reserved
		EXPECT_EQ(0xFF, testFrame.data[2]); // Flash / reserved
		EXPECT_EQ(0xD2, testFrame.data[3]); // SPN 1
		EXPECT_EQ(0x04, testFrame.data[4]); // SPN 1
		EXPECT_EQ(31, testFrame.data[5]); // FMI 1
		EXPECT_EQ(1, testFrame.data[6]); // Count 1
		EXPECT_EQ(0x37, testFrame.data[7]); // SPN2

		time_source.update_for_ms(51);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// BAM Payload Frame 2
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x1CEBFFAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0x02, testFrame.data[0]); // Sequence 2
		EXPECT_EQ(0x02, testFrame.data[1]); // SPN 2
		EXPECT_EQ(2, testFrame.data[2]); // FMI 2
		EXPECT_EQ(01, testFrame.data[3]); // Count 2
		EXPECT_EQ(0xCE, testFrame.data[4]); // SPN 3
		EXPECT_EQ(0x22, testFrame.data[5]); // SPN 3
		EXPECT_EQ(12, testFrame.data[6]); // FMI 3
		EXPECT_EQ(1, testFrame.data[7]); // Count 3

		// Clear the DTCs
		protocolUnderTest.clear_inactive_diagnostic_trouble_codes();

		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAAAAB;
		testFrame.data[0] = 0xCB;
		testFrame.data[1] = 0xFE;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();

		time_source.update_for_ms(5);

		// The periodic DM1 keeps its own 1 s schedule, so one can come before the DM2 response
		do
		{
			ASSERT_TRUE(testPlugin.read_frame(testFrame));
		} while (0x18FECAAA == testFrame.identifier);

		// Now zero DTCs
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18FECBAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0xFF, testFrame.data[0]); // Lamp (unused in ISO11783 mode)
		EXPECT_EQ(0xFF, testFrame.data[1]); // Lamp (unused in ISO11783 mode)
		EXPECT_EQ(0x00, testFrame.data[2]); // SPN LSB
		EXPECT_EQ(0x00, testFrame.data[3]); // SPN
		EXPECT_EQ(0x00, testFrame.data[4]); // SPN + FMI
		EXPECT_EQ(0x00, testFrame.data[5]); // Occurrence Count  + Conversion Method
		EXPECT_EQ(0xFF, testFrame.data[6]); // Padding
		EXPECT_EQ(0xFF, testFrame.data[7]); // Padding

		// Try in J1939 Mode, make sure lamps are not reserved values
		protocolUnderTest.set_j1939_mode(true);
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC1, true);
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC1, false);

		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAAAAB;
		testFrame.data[0] = 0xCB;
		testFrame.data[1] = 0xFE;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18FECBAA, testFrame.identifier); // BAM from address AA
		EXPECT_NE(0xFF, testFrame.data[0]); // Lamp
		EXPECT_EQ(0xFF, testFrame.data[1]); // Solid Lamp
		EXPECT_EQ(0xD2, testFrame.data[2]); // SPN LSB
		EXPECT_EQ(0x04, testFrame.data[3]); // SPN
		EXPECT_EQ(31, testFrame.data[4]); // SPN + FMI
		EXPECT_EQ(0x01, testFrame.data[5]); // Occurrence Count  + Conversion Method
		EXPECT_EQ(0xFF, testFrame.data[6]); // Padding
		EXPECT_EQ(0xFF, testFrame.data[7]); // Padding

		protocolUnderTest.set_j1939_mode(false);
		protocolUnderTest.clear_inactive_diagnostic_trouble_codes();
	}

	{
		// Test DM13 against J1939-73
		EXPECT_TRUE(protocolUnderTest.get_broadcast_state());
		EXPECT_TRUE(protocolUnderTest.suspend_broadcasts(5));

		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// When we are announcing a suspension, we're supposed to set
		// all values to NA except for the time, which we set to 5 in this case
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18DFFFAA, testFrame.identifier); // DM13 from address AA
		EXPECT_EQ(0xFF, testFrame.data[0]);
		EXPECT_EQ(0xFF, testFrame.data[1]);
		EXPECT_EQ(0xFF, testFrame.data[2]);
		EXPECT_EQ(0xFF, testFrame.data[3]);
		EXPECT_EQ(0x05, testFrame.data[4]);
		EXPECT_EQ(0x00, testFrame.data[5]);
		EXPECT_EQ(0xFF, testFrame.data[6]);
		EXPECT_EQ(0xFF, testFrame.data[7]);

		EXPECT_FALSE(protocolUnderTest.get_broadcast_state());

		// Wait suspension to be lifted
		time_source.update_for_ms(10);
		protocolUnderTest.update();
		EXPECT_TRUE(protocolUnderTest.get_broadcast_state());

		// Test a suspension by another ECU. Set only our network.
		testFrame.dataLength = 8;
		testFrame.identifier = 0x18DFFFAB;
		testFrame.data[0] = 0xFC;
		testFrame.data[1] = 0xFF;
		testFrame.data[2] = 0xFF;
		testFrame.data[3] = 0x03;
		testFrame.data[4] = 0x0A;
		testFrame.data[5] = 0x00;
		testFrame.data[6] = 0xFF;
		testFrame.data[7] = 0xFF;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
		EXPECT_FALSE(protocolUnderTest.get_broadcast_state());

		// Restart broadcasts
		testFrame.dataLength = 8;
		testFrame.data[0] = 0xFD;
		testFrame.data[1] = 0xFF;
		testFrame.data[2] = 0xFF;
		testFrame.data[3] = 0x00;
		testFrame.data[4] = 0xFF;
		testFrame.data[5] = 0xFF;
		testFrame.data[6] = 0xFF;
		testFrame.data[7] = 0xFF;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
		EXPECT_TRUE(protocolUnderTest.get_broadcast_state());

		// Test suspending the current data link
		testFrame.dataLength = 8;
		testFrame.data[0] = 0x3F;
		testFrame.data[1] = 0xFF;
		testFrame.data[2] = 0xFF;
		testFrame.data[3] = 0x00;
		testFrame.data[4] = 0x0A;
		testFrame.data[5] = 0x00;
		testFrame.data[6] = 0xFF;
		testFrame.data[7] = 0xFF;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
		EXPECT_FALSE(protocolUnderTest.get_broadcast_state());

		// Restart broadcasts
		testFrame.dataLength = 8;
		testFrame.data[0] = 0x7F;
		testFrame.data[1] = 0xFF;
		testFrame.data[2] = 0xFF;
		testFrame.data[3] = 0x00;
		testFrame.data[4] = 0xFF;
		testFrame.data[5] = 0xFF;
		testFrame.data[6] = 0xFF;
		testFrame.data[7] = 0xFF;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
		EXPECT_TRUE(protocolUnderTest.get_broadcast_state());
	}

	{
		// Test DM22
		protocolUnderTest.suspend_broadcasts(2); // Since DM1 could be sent during the test, suspend broadcasts for now
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC1, true);
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC2, true);
		protocolUnderTest.update();
		time_source.update_for_ms(5);
		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		testFrame.dataLength = 8;
		testFrame.identifier = 0x18C3AAAB;
		testFrame.data[0] = 17; // Request to clear/reset a specific active DTC 5.7.22.1
		testFrame.data[1] = 0xFF; // Control Byte Specific Indicator for Individual DTC Clear (N/A)
		testFrame.data[2] = 0xFF; // Reserved
		testFrame.data[3] = 0xFF; // Reserved
		testFrame.data[4] = 0xFF; // Reserved
		testFrame.data[5] = 0xD2; // SPN
		testFrame.data[6] = 0x04; // SPN
		testFrame.data[7] = 31; // FMI (5 bits)
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
		time_source.update_for_ms(5);

		// Check for a positive acknowledge that the DTC was cleared
		EXPECT_TRUE(testPlugin.read_frame(testFrame));
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18C3ABAA, testFrame.identifier);
		EXPECT_EQ(18, testFrame.data[0]); // Positive acknowledge of clear/reset of a specific active DTC
		EXPECT_EQ(0xFF, testFrame.data[1]); // NA
		EXPECT_EQ(0xFF, testFrame.data[2]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[3]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[4]); // Reserved
		EXPECT_EQ(0xD2, testFrame.data[5]); // SPN
		EXPECT_EQ(0x04, testFrame.data[6]); // SPN
		EXPECT_EQ(31, testFrame.data[7]); // 5 bits of FMI

		// Try and clear a non-existant active DTC (re-clear the one we just cleared)
		testFrame.dataLength = 8;
		testFrame.identifier = 0x18C3AAAB;
		testFrame.data[0] = 17; // Request to clear/reset a specific active DTC 5.7.22.1
		testFrame.data[1] = 0xFF; // Control Byte Specific Indicator for Individual DTC Clear (N/A)
		testFrame.data[2] = 0xFF; // Reserved
		testFrame.data[3] = 0xFF; // Reserved
		testFrame.data[4] = 0xFF; // Reserved
		testFrame.data[5] = 0xD2; // SPN
		testFrame.data[6] = 0x04; // SPN
		testFrame.data[7] = 31; // FMI (5 bits)
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
		time_source.update_for_ms(5);

		// Check for a negative acknowledge that the DTC was cleared
		EXPECT_TRUE(testPlugin.read_frame(testFrame));
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18C3ABAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(19, testFrame.data[0]); // Negative acknowledge of clear/reset of a specific active DTC
		EXPECT_EQ(0x04, testFrame.data[1]); // Diagnostic trouble code no longer active
		EXPECT_EQ(0xFF, testFrame.data[2]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[3]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[4]); // Reserved
		EXPECT_EQ(0xD2, testFrame.data[5]); // SPN
		EXPECT_EQ(0x04, testFrame.data[6]); // SPN
		EXPECT_EQ(31, testFrame.data[7]); // 5 bits of FMI

		// Try to clear the DTC from the inactive list
		testFrame.dataLength = 8;
		testFrame.identifier = 0x18C3AAAB;
		testFrame.data[0] = 1; // Request to clear/reset a specific previously active DTC 5.7.22.1
		testFrame.data[1] = 0xFF; // Control Byte Specific Indicator for Individual DTC Clear (N/A)
		testFrame.data[2] = 0xFF; // Reserved
		testFrame.data[3] = 0xFF; // Reserved
		testFrame.data[4] = 0xFF; // Reserved
		testFrame.data[5] = 0xD2; // SPN
		testFrame.data[6] = 0x04; // SPN
		testFrame.data[7] = 31; // FMI (5 bits)
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
		time_source.update_for_ms(5);

		// Check for a positive acknowledge that the DTC was cleared
		EXPECT_TRUE(testPlugin.read_frame(testFrame));
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18C3ABAA, testFrame.identifier);
		EXPECT_EQ(2, testFrame.data[0]); // Positive acknowledge of clear/reset of a specific active DTC
		EXPECT_EQ(0xFF, testFrame.data[1]); // NA
		EXPECT_EQ(0xFF, testFrame.data[2]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[3]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[4]); // Reserved
		EXPECT_EQ(0xD2, testFrame.data[5]); // SPN
		EXPECT_EQ(0x04, testFrame.data[6]); // SPN
		EXPECT_EQ(31, testFrame.data[7]); // 5 bits of FMI

		// Try to clear the DTC again from the inactive list (which is not valid)
		testFrame.dataLength = 8;
		testFrame.identifier = 0x18C3AAAB;
		testFrame.data[0] = 1; // Request to clear/reset a specific previously active DTC 5.7.22.1
		testFrame.data[1] = 0xFF; // Control Byte Specific Indicator for Individual DTC Clear (N/A)
		testFrame.data[2] = 0xFF; // Reserved
		testFrame.data[3] = 0xFF; // Reserved
		testFrame.data[4] = 0xFF; // Reserved
		testFrame.data[5] = 0xD2; // SPN
		testFrame.data[6] = 0x04; // SPN
		testFrame.data[7] = 31; // FMI (5 bits)
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
		time_source.update_for_ms(5);

		// Check for a negative acknowledge that the DTC was cleared
		EXPECT_TRUE(testPlugin.read_frame(testFrame));
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18C3ABAA, testFrame.identifier);
		EXPECT_EQ(3, testFrame.data[0]); // Positive acknowledge of clear/reset of a specific active DTC
		EXPECT_EQ(0x02, testFrame.data[1]); // Since the DTC is not active, it is unknown to us.
		EXPECT_EQ(0xFF, testFrame.data[2]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[3]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[4]); // Reserved
		EXPECT_EQ(0xD2, testFrame.data[5]); // SPN
		EXPECT_EQ(0x04, testFrame.data[6]); // SPN
		EXPECT_EQ(31, testFrame.data[7]); // 5 bits of FMI

		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC1, true);

		// Try clearing an inactive DTC that is in the active list to check the error code
		testFrame.dataLength = 8;
		testFrame.identifier = 0x18C3AAAB;
		testFrame.data[0] = 1; // Request to clear/reset a specific previously active DTC 5.7.22.1
		testFrame.data[1] = 0xFF; // Control Byte Specific Indicator for Individual DTC Clear (N/A)
		testFrame.data[2] = 0xFF; // Reserved
		testFrame.data[3] = 0xFF; // Reserved
		testFrame.data[4] = 0xFF; // Reserved
		testFrame.data[5] = 0xD2; // SPN
		testFrame.data[6] = 0x04; // SPN
		testFrame.data[7] = 31; // FMI (5 bits)
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
		time_source.update_for_ms(5);

		EXPECT_TRUE(testPlugin.read_frame(testFrame));
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18C3ABAA, testFrame.identifier);
		EXPECT_EQ(3, testFrame.data[0]); // Positive acknowledge of clear/reset of a specific active DTC
		EXPECT_EQ(0x03, testFrame.data[1]); // DTC is not inactive (because it's in the active list)
		EXPECT_EQ(0xFF, testFrame.data[2]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[3]); // Reserved
		EXPECT_EQ(0xFF, testFrame.data[4]); // Reserved
		EXPECT_EQ(0xD2, testFrame.data[5]); // SPN
		EXPECT_EQ(0x04, testFrame.data[6]); // SPN
		EXPECT_EQ(31, testFrame.data[7]); // 5 bits of FMI

		// Reset back to a known state
		protocolUnderTest.clear_active_diagnostic_trouble_codes();
		protocolUnderTest.clear_inactive_diagnostic_trouble_codes();
	}

	{
		// Test DM11
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC1, true);
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC2, true);
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC3, true);

		// This tests that when DM1 is requested after a DM11 request is received, no DTCs are active
		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAAAAB;
		testFrame.data[0] = 0xD3;
		testFrame.data[1] = 0xFE;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();

		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAAAAB;
		testFrame.data[0] = 0xCA;
		testFrame.data[1] = 0xFE;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();

		protocolUnderTest.update();
		time_source.update_for_ms(5);

		// The stack will have sent an ACK since we sent it as destination specific
		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18E8ABAA, testFrame.identifier); // Directed to the requester
		EXPECT_EQ(0x00, testFrame.data[0]); // Positive Ack
		EXPECT_EQ(0xFF, testFrame.data[1]);
		EXPECT_EQ(0xFF, testFrame.data[2]);
		EXPECT_EQ(0xFF, testFrame.data[3]);
		EXPECT_EQ(0xAB, testFrame.data[4]); // Address
		EXPECT_EQ(0xD3, testFrame.data[5]); // PGN
		EXPECT_EQ(0xFE, testFrame.data[6]); // PGN
		EXPECT_EQ(0x00, testFrame.data[7]); // PGN

		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// Parse DM1 response
		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18FECAAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0xFF, testFrame.data[0]); // Lamp (unused in ISO11783 mode)
		EXPECT_EQ(0xFF, testFrame.data[1]); // Lamp (unused in ISO11783 mode)
		EXPECT_EQ(0x00, testFrame.data[2]); // SPN LSB
		EXPECT_EQ(0x00, testFrame.data[3]); // SPN
		EXPECT_EQ(0x00, testFrame.data[4]); // SPN + FMI
		EXPECT_EQ(0x00, testFrame.data[5]); // Occurrence Count  + Conversion Method
		EXPECT_EQ(0xFF, testFrame.data[6]); // Padding
		EXPECT_EQ(0xFF, testFrame.data[7]); // Padding

		// Reset back to a known state
		protocolUnderTest.clear_active_diagnostic_trouble_codes();
		protocolUnderTest.clear_inactive_diagnostic_trouble_codes();
	}

	{
		// Test DM3
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC1, true);
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC2, true);
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC3, true);
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC1, false);
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC2, false);
		protocolUnderTest.set_diagnostic_trouble_code_active(testDTC3, false);

		// Should have some DTCs in the inactive list now, as tested by a previous unit test

		// Send the DM3 request
		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAAAAB;
		testFrame.data[0] = 0xCC;
		testFrame.data[1] = 0xFE;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
		time_source.update_for_ms(5);

		// The stack will have sent an ACK since we sent it as destination specific
		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// Screen out DM1
		if (((testFrame.identifier >> 8) & 0xFFFF) == 0xFECA)
		{
			EXPECT_TRUE(testPlugin.read_frame(testFrame));
		}

		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18E8ABAA, testFrame.identifier); // Directed to the requester
		EXPECT_EQ(0x00, testFrame.data[0]); // Positive Ack
		EXPECT_EQ(0xFF, testFrame.data[1]);
		EXPECT_EQ(0xFF, testFrame.data[2]);
		EXPECT_EQ(0xFF, testFrame.data[3]);
		EXPECT_EQ(0xAB, testFrame.data[4]); // Address
		EXPECT_EQ(0xCC, testFrame.data[5]); // PGN
		EXPECT_EQ(0xFE, testFrame.data[6]); // PGN
		EXPECT_EQ(0x00, testFrame.data[7]); // PGN

		// Request DM2 to see if it has been cleared by our request for DM3
		testFrame.dataLength = 3;
		testFrame.identifier = 0x18EAAAAB;
		testFrame.data[0] = 0xCB;
		testFrame.data[1] = 0xFE;
		testFrame.data[2] = 0x00;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();
		time_source.update_for_ms(5);

		// Parse DM2 response
		EXPECT_TRUE(testPlugin.read_frame(testFrame));

		// Screen out DM1
		if (((testFrame.identifier >> 8) & 0xFFFF) == 0xFECA)
		{
			EXPECT_TRUE(testPlugin.read_frame(testFrame));
		}

		EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
		EXPECT_EQ(0x18FECBAA, testFrame.identifier); // BAM from address AA
		EXPECT_EQ(0xFF, testFrame.data[0]); // Lamp (unused in ISO11783 mode)
		EXPECT_EQ(0xFF, testFrame.data[1]); // Lamp (unused in ISO11783 mode)
		EXPECT_EQ(0x00, testFrame.data[2]); // SPN LSB
		EXPECT_EQ(0x00, testFrame.data[3]); // SPN
		EXPECT_EQ(0x00, testFrame.data[4]); // SPN + FMI
		EXPECT_EQ(0x00, testFrame.data[5]); // Occurrence Count  + Conversion Method
		EXPECT_EQ(0xFF, testFrame.data[6]); // Padding
		EXPECT_EQ(0xFF, testFrame.data[7]); // Padding

		// Reset back to a known state
		protocolUnderTest.clear_active_diagnostic_trouble_codes();
		protocolUnderTest.clear_inactive_diagnostic_trouble_codes();
	}

	{
		// Test DTC Getters  and setters
		EXPECT_TRUE(protocolUnderTest.set_diagnostic_trouble_code_active(testDTC1, true));
		EXPECT_TRUE(protocolUnderTest.set_diagnostic_trouble_code_active(testDTC2, true));
		EXPECT_TRUE(protocolUnderTest.set_diagnostic_trouble_code_active(testDTC3, true));

		EXPECT_TRUE(protocolUnderTest.get_diagnostic_trouble_code_active(testDTC1));
		EXPECT_TRUE(protocolUnderTest.get_diagnostic_trouble_code_active(testDTC2));
		EXPECT_TRUE(protocolUnderTest.get_diagnostic_trouble_code_active(testDTC3));

		EXPECT_TRUE(protocolUnderTest.set_diagnostic_trouble_code_active(testDTC2, false));

		EXPECT_TRUE(protocolUnderTest.get_diagnostic_trouble_code_active(testDTC1));
		EXPECT_FALSE(protocolUnderTest.get_diagnostic_trouble_code_active(testDTC2));
		EXPECT_TRUE(protocolUnderTest.get_diagnostic_trouble_code_active(testDTC3));

		EXPECT_FALSE(protocolUnderTest.set_diagnostic_trouble_code_active(testDTC1, true));

		EXPECT_TRUE(protocolUnderTest.get_diagnostic_trouble_code_active(testDTC1));
		EXPECT_FALSE(protocolUnderTest.get_diagnostic_trouble_code_active(testDTC2));
		EXPECT_TRUE(protocolUnderTest.get_diagnostic_trouble_code_active(testDTC3));

		EXPECT_EQ(1234, testDTC1.get_suspect_parameter_number());
		EXPECT_EQ(567, testDTC2.get_suspect_parameter_number());
		EXPECT_EQ(8910, testDTC3.get_suspect_parameter_number());

		EXPECT_EQ(isobus::DiagnosticProtocol::FailureModeIdentifier::ConditionExists, testDTC1.get_failure_mode_identifier());
		EXPECT_EQ(isobus::DiagnosticProtocol::FailureModeIdentifier::DataErratic, testDTC2.get_failure_mode_identifier());
		EXPECT_EQ(isobus::DiagnosticProtocol::FailureModeIdentifier::BadIntelligentDevice, testDTC3.get_failure_mode_identifier());

		// Reset back to a known state
		protocolUnderTest.clear_active_diagnostic_trouble_codes();
		protocolUnderTest.clear_inactive_diagnostic_trouble_codes();
	}

	{
		// Test address violation
		// Construct a random message from our address of 0xAA
		testFrame.identifier = 0x18EFFFAA;
		memset(testFrame.data, 0, sizeof(testFrame.data));
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
		CANNetworkManager::CANNetwork.update();
		protocolUnderTest.update();

		DiagnosticProtocol::DiagnosticTroubleCode addressViolationDTC(2000 + 0xAA, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::None);
		EXPECT_TRUE(protocolUnderTest.get_diagnostic_trouble_code_active(addressViolationDTC));

		// Reset back to a known state
		protocolUnderTest.clear_active_diagnostic_trouble_codes();
		protocolUnderTest.clear_inactive_diagnostic_trouble_codes();
	}
	protocolUnderTest.terminate();
	EXPECT_FALSE(protocolUnderTest.get_initialized());
	CANHardwareInterface::stop();

	CANNetworkManager::CANNetwork.deactivate_control_function(TestInternalECU);
}

/// @brief Requests a PGN and returns the first transport protocol connection management frame that answers it
static bool request_and_read_tp_connection_frame(DiagnosticProtocol &protocol,
                                                 VirtualCANPlugin &plugin,
                                                 std::shared_ptr<InternalControlFunction> responder,
                                                 std::shared_ptr<PartneredControlFunction> requester,
                                                 bool global,
                                                 std::uint32_t parameterGroupNumber,
                                                 CANMessageFrame &frame,
                                                 test_helpers::TestTimeSource &timeSource)
{
	CANMessageFrame request = test_helpers::create_message_frame_pgn_request(parameterGroupNumber, requester, global ? nullptr : responder);
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(request);
	CANNetworkManager::CANNetwork.update();
	protocol.update();
	timeSource.update_for_ms(5);
	CANNetworkManager::CANNetwork.update();
	timeSource.update_for_ms(5);

	bool found = false;
	CANMessageFrame candidate = {};
	while (plugin.read_frame(candidate))
	{
		// TP.CM is PGN 0xEC00, its byte 6 to 8 carry the PGN of the message
		const std::uint32_t transferredPGN = static_cast<std::uint32_t>(candidate.data[5]) |
		  (static_cast<std::uint32_t>(candidate.data[6]) << 8) |
		  (static_cast<std::uint32_t>(candidate.data[7]) << 16);
		if ((!found) && (0xEC == ((candidate.identifier >> 16) & 0xFF)) && (parameterGroupNumber == transferredPGN))
		{
			frame = candidate;
			found = true;
		}
	}
	return found;
}

TEST_F(DiagnosticProtocolTest, MultiFrameRepliesGoToTheGlobalAddressOnlyForAGlobalRequest)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto TestInternalECU = test_helpers::claim_internal_control_function(0xF0, 0, time_source);
	auto TestPartneredECU = test_helpers::force_claim_partnered_control_function(0xF1, 0);
	DiagnosticProtocol protocolUnderTest(TestInternalECU);
	protocolUnderTest.initialize();
	protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::PartNumber, "Part 12345");
	protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::SerialNumber, "Serial 67890");
	// Enough functionalities that the Control Function Functionalities message needs more than one frame
	protocolUnderTest.ControlFunctionFunctionalitiesMessageInterface.set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::UniversalTerminalWorkingSet, 1, true);
	protocolUnderTest.ControlFunctionFunctionalitiesMessageInterface.set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxNInputs, 1, true);
	protocolUnderTest.ControlFunctionFunctionalitiesMessageInterface.set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerBasicClient, 1, true);

	CANMessageFrame frame = {};
	while (!testPlugin.get_queue_empty())
	{
		testPlugin.read_frame(frame);
	}

	// ISO 11783-3: a global request gets a BAM to the global address, a destination-specific one an RTS to the requester
	constexpr std::uint8_t BAM = 0x20;
	constexpr std::uint8_t RTS = 0x10;
	CANMessageFrame globalECUID = {};
	CANMessageFrame specificECUID = {};
	CANMessageFrame globalFunctionalities = {};
	CANMessageFrame specificFunctionalities = {};
	const bool foundGlobalECUID = request_and_read_tp_connection_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, true, 0xFDC5, globalECUID, time_source);
	time_source.update_for_ms(1000); // Let the BAM finish
	CANNetworkManager::CANNetwork.update();
	while (testPlugin.read_frame(frame))
	{
	}
	const bool foundSpecificECUID = request_and_read_tp_connection_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, false, 0xFDC5, specificECUID, time_source);
	time_source.update_for_ms(2000); // Let the unanswered RTS time out
	CANNetworkManager::CANNetwork.update();
	while (testPlugin.read_frame(frame))
	{
	}
	const bool foundGlobalFunctionalities = request_and_read_tp_connection_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, true, 0xFC8E, globalFunctionalities, time_source);
	time_source.update_for_ms(1000);
	CANNetworkManager::CANNetwork.update();
	while (testPlugin.read_frame(frame))
	{
	}
	const bool foundSpecificFunctionalities = request_and_read_tp_connection_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, false, 0xFC8E, specificFunctionalities, time_source);

	protocolUnderTest.terminate();
	CANHardwareInterface::stop();

	ASSERT_TRUE(foundGlobalECUID);
	EXPECT_EQ(BAM, globalECUID.data[0]);
	EXPECT_EQ(0xFF, (globalECUID.identifier >> 8) & 0xFF);
	ASSERT_TRUE(foundSpecificECUID);
	EXPECT_EQ(RTS, specificECUID.data[0]);
	EXPECT_EQ(0xF1, (specificECUID.identifier >> 8) & 0xFF);
	ASSERT_TRUE(foundGlobalFunctionalities);
	EXPECT_EQ(BAM, globalFunctionalities.data[0]);
	EXPECT_EQ(0xFF, (globalFunctionalities.identifier >> 8) & 0xFF);
	ASSERT_TRUE(foundSpecificFunctionalities);
	EXPECT_EQ(RTS, specificFunctionalities.data[0]);
	EXPECT_EQ(0xF1, (specificFunctionalities.identifier >> 8) & 0xFF);

	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartneredECU);
	CANNetworkManager::CANNetwork.deactivate_control_function(TestInternalECU);
}

TEST_F(DiagnosticProtocolTest, BackToBackDirectedRequestsEachGetTheirOwnReply)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto TestInternalECU = test_helpers::claim_internal_control_function(0xF0, 0, time_source);
	auto FirstRequester = test_helpers::force_claim_partnered_control_function(0xF1, 0);
	auto SecondRequester = test_helpers::force_claim_partnered_control_function(0xF2, 0);
	DiagnosticProtocol protocolUnderTest(TestInternalECU);
	protocolUnderTest.initialize();
	protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::PartNumber, "Part 12345");
	protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::SerialNumber, "Serial 67890");

	CANMessageFrame frame = {};
	while (testPlugin.read_frame(frame))
	{
	}

	// Both requests arrive before the protocol gets to answer the first one
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_pgn_request(0xFDC5, FirstRequester, TestInternalECU));
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_pgn_request(0xFDC5, SecondRequester, TestInternalECU));
	CANNetworkManager::CANNetwork.update();
	protocolUnderTest.update();
	time_source.update_for_ms(5);
	CANNetworkManager::CANNetwork.update();
	time_source.update_for_ms(5);

	constexpr std::uint8_t RTS = 0x10;
	bool firstGotRTS = false;
	bool secondGotRTS = false;
	while (testPlugin.read_frame(frame))
	{
		const std::uint32_t transferredPGN = static_cast<std::uint32_t>(frame.data[5]) |
		  (static_cast<std::uint32_t>(frame.data[6]) << 8) |
		  (static_cast<std::uint32_t>(frame.data[7]) << 16);
		if ((0xEC == ((frame.identifier >> 16) & 0xFF)) && (RTS == frame.data[0]) && (0xFDC5 == transferredPGN))
		{
			firstGotRTS = firstGotRTS || (0xF1 == ((frame.identifier >> 8) & 0xFF));
			secondGotRTS = secondGotRTS || (0xF2 == ((frame.identifier >> 8) & 0xFF));
		}
	}

	protocolUnderTest.terminate();
	CANHardwareInterface::stop();

	EXPECT_TRUE(firstGotRTS);
	EXPECT_TRUE(secondGotRTS);

	CANNetworkManager::CANNetwork.deactivate_control_function(SecondRequester);
	CANNetworkManager::CANNetwork.deactivate_control_function(FirstRequester);
	CANNetworkManager::CANNetwork.deactivate_control_function(TestInternalECU);
}

TEST_F(DiagnosticProtocolTest, GlobalAndDirectedRequestsForTheSameMessageAreBothAnswered)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto TestInternalECU = test_helpers::claim_internal_control_function(0xD0, 0, time_source);
	auto GlobalRequester = test_helpers::force_claim_partnered_control_function(0xD1, 0);
	auto DirectedRequester = test_helpers::force_claim_partnered_control_function(0xD2, 0);
	DiagnosticProtocol protocolUnderTest(TestInternalECU);
	protocolUnderTest.initialize();
	protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::PartNumber, "Part 12345");
	protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::SerialNumber, "Serial 67890");

	CANMessageFrame frame = {};
	while (testPlugin.read_frame(frame))
	{
	}

	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_pgn_request(0xFDC5, GlobalRequester, nullptr));
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_pgn_request(0xFDC5, DirectedRequester, TestInternalECU));
	CANNetworkManager::CANNetwork.update();
	protocolUnderTest.update();
	time_source.update_for_ms(5);
	CANNetworkManager::CANNetwork.update();
	time_source.update_for_ms(5);

	constexpr std::uint8_t BAM = 0x20;
	constexpr std::uint8_t RTS = 0x10;
	bool foundBAM = false;
	bool directedGotRTS = false;
	while (testPlugin.read_frame(frame))
	{
		const std::uint32_t transferredPGN = static_cast<std::uint32_t>(frame.data[5]) |
		  (static_cast<std::uint32_t>(frame.data[6]) << 8) |
		  (static_cast<std::uint32_t>(frame.data[7]) << 16);
		if ((0xEC == ((frame.identifier >> 16) & 0xFF)) && (0xFDC5 == transferredPGN))
		{
			foundBAM = foundBAM || ((BAM == frame.data[0]) && (0xFF == ((frame.identifier >> 8) & 0xFF)));
			directedGotRTS = directedGotRTS || ((RTS == frame.data[0]) && (0xD2 == ((frame.identifier >> 8) & 0xFF)));
		}
	}

	protocolUnderTest.terminate();
	CANHardwareInterface::stop();

	EXPECT_TRUE(foundBAM);
	EXPECT_TRUE(directedGotRTS);

	CANNetworkManager::CANNetwork.deactivate_control_function(DirectedRequester);
	CANNetworkManager::CANNetwork.deactivate_control_function(GlobalRequester);
	CANNetworkManager::CANNetwork.deactivate_control_function(TestInternalECU);
}

TEST_F(DiagnosticProtocolTest, RetriedDirectedReplyStaysDirected)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto TestInternalECU = test_helpers::claim_internal_control_function(0xD3, 0, time_source);
	auto Requester = test_helpers::force_claim_partnered_control_function(0xD4, 0);
	DiagnosticProtocol protocolUnderTest(TestInternalECU);
	protocolUnderTest.initialize();
	protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::PartNumber, "Part 12345");
	protocolUnderTest.set_ecu_id_field(DiagnosticProtocol::ECUIdentificationFields::SerialNumber, "Serial 67890");

	CANMessageFrame frame = {};
	while (testPlugin.read_frame(frame))
	{
	}

	// The unanswered RTS keeps its session open, so the reply to the second request has to wait for it to time out
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_pgn_request(0xFDC5, Requester, TestInternalECU));
	CANNetworkManager::CANNetwork.update();
	protocolUnderTest.update();
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_pgn_request(0xFDC5, Requester, TestInternalECU));
	CANNetworkManager::CANNetwork.update();

	constexpr std::uint8_t BAM = 0x20;
	constexpr std::uint8_t RTS = 0x10;
	std::uint32_t numberOfRTS = 0;
	bool foundBAM = false;
	for (std::uint32_t i = 0; i < 30; i++)
	{
		protocolUnderTest.update();
		time_source.update_for_ms(100);

		while (testPlugin.read_frame(frame))
		{
			const std::uint32_t transferredPGN = static_cast<std::uint32_t>(frame.data[5]) |
			  (static_cast<std::uint32_t>(frame.data[6]) << 8) |
			  (static_cast<std::uint32_t>(frame.data[7]) << 16);
			if ((0xEC == ((frame.identifier >> 16) & 0xFF)) && (0xFDC5 == transferredPGN))
			{
				foundBAM = foundBAM || (BAM == frame.data[0]);
				if ((RTS == frame.data[0]) && (0xD4 == ((frame.identifier >> 8) & 0xFF)))
				{
					numberOfRTS++;
				}
			}
		}
	}

	protocolUnderTest.terminate();
	CANHardwareInterface::stop();

	EXPECT_EQ(2, numberOfRTS);
	EXPECT_FALSE(foundBAM);

	CANNetworkManager::CANNetwork.deactivate_control_function(Requester);
	CANNetworkManager::CANNetwork.deactivate_control_function(TestInternalECU);
}

/// @brief Requests a PGN from the protocol and returns the frame it sends with that PGN
static bool request_and_read_single_frame(DiagnosticProtocol &protocol,
                                          VirtualCANPlugin &plugin,
                                          std::shared_ptr<InternalControlFunction> responder,
                                          std::shared_ptr<PartneredControlFunction> requester,
                                          std::uint32_t parameterGroupNumber,
                                          CANMessageFrame &frame,
                                          test_helpers::TestTimeSource &timeSource)
{
	CANMessageFrame request = {};
	request.dataLength = 3;
	request.identifier = test_helpers::create_ext_can_id(6, 0xEA00, responder, requester);
	request.data[0] = static_cast<std::uint8_t>(parameterGroupNumber & 0xFF);
	request.data[1] = static_cast<std::uint8_t>((parameterGroupNumber >> 8) & 0xFF);
	request.data[2] = static_cast<std::uint8_t>((parameterGroupNumber >> 16) & 0xFF);
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(request);
	CANNetworkManager::CANNetwork.update();
	protocol.update();
	timeSource.update_for_ms(5);

	while (plugin.read_frame(frame))
	{
		if (CANIdentifier(frame.identifier).get_parameter_group_number() == parameterGroupNumber)
		{
			return true;
		}
	}
	return false;
}

TEST_F(DiagnosticProtocolTest, ShortIdentificationMessagesAreSentWithEightBytes)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto TestInternalECU = test_helpers::claim_internal_control_function(0xB8, 0, time_source);
	auto TestPartneredECU = test_helpers::force_claim_partnered_control_function(0xB9, 0);
	DiagnosticProtocol protocolUnderTest(TestInternalECU);
	protocolUnderTest.initialize();

	CANMessageFrame testFrame = {};
	while (!testPlugin.get_queue_empty())
	{
		testPlugin.read_frame(testFrame);
	}

	// ISO 11783-3 5.2.8.2: a multi-packet PG with eight or fewer bytes is sent in one frame
	// with a DLC of eight, and its unused bytes set to "not available"

	// ECU identification with every field empty is just the six delimiters
	ASSERT_TRUE(request_and_read_single_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, 0xFDC5, testFrame, time_source));
	EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
	for (std::uint8_t i = 0; i < 6; i++)
	{
		EXPECT_EQ('*', testFrame.data[i]) << static_cast<int>(i);
	}
	EXPECT_EQ(0xFF, testFrame.data[6]);
	EXPECT_EQ(0xFF, testFrame.data[7]);

	// Product identification "A*B*C*"
	protocolUnderTest.set_product_identification_code("A");
	protocolUnderTest.set_product_identification_brand("B");
	protocolUnderTest.set_product_identification_model("C");
	ASSERT_TRUE(request_and_read_single_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, 0xFC8D, testFrame, time_source));
	EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
	EXPECT_EQ('A', testFrame.data[0]);
	EXPECT_EQ('*', testFrame.data[1]);
	EXPECT_EQ('B', testFrame.data[2]);
	EXPECT_EQ('*', testFrame.data[3]);
	EXPECT_EQ('C', testFrame.data[4]);
	EXPECT_EQ('*', testFrame.data[5]);
	EXPECT_EQ(0xFF, testFrame.data[6]);
	EXPECT_EQ(0xFF, testFrame.data[7]);

	// Software identification with one field "1": the number of fields, then "1*"
	protocolUnderTest.set_software_id_field(0, "1");
	ASSERT_TRUE(request_and_read_single_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, 0xFEDA, testFrame, time_source));
	EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
	EXPECT_EQ(1, testFrame.data[0]);
	EXPECT_EQ('1', testFrame.data[1]);
	EXPECT_EQ('*', testFrame.data[2]);
	for (std::uint8_t i = 3; i < CAN_DATA_LENGTH; i++)
	{
		EXPECT_EQ(0xFF, testFrame.data[i]) << static_cast<int>(i);
	}

	protocolUnderTest.terminate();
	CANHardwareInterface::stop();

	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartneredECU);
	CANNetworkManager::CANNetwork.deactivate_control_function(TestInternalECU);
}

TEST_F(DiagnosticProtocolTest, SoftwareIdentificationWithNoFieldsIsStillAnswered)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto TestInternalECU = test_helpers::claim_internal_control_function(0xD6, 0, time_source);
	auto TestPartneredECU = test_helpers::force_claim_partnered_control_function(0xD7, 0);
	DiagnosticProtocol protocolUnderTest(TestInternalECU);
	protocolUnderTest.initialize();

	CANMessageFrame testFrame = {};
	while (!testPlugin.get_queue_empty())
	{
		testPlugin.read_frame(testFrame);
	}

	// ISO 11783-12:2019 A.3 allows zero fields: the number of fields is 0 and nothing follows
	ASSERT_TRUE(request_and_read_single_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, 0xFEDA, testFrame, time_source));
	EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
	EXPECT_EQ(0x00, testFrame.data[0]);
	for (std::uint8_t i = 1; i < CAN_DATA_LENGTH; i++)
	{
		EXPECT_EQ(0xFF, testFrame.data[i]) << static_cast<int>(i);
	}

	protocolUnderTest.terminate();
	CANHardwareInterface::stop();

	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartneredECU);
	CANNetworkManager::CANNetwork.deactivate_control_function(TestInternalECU);
}

TEST_F(DiagnosticProtocolTest, RequestFromBeforeTerminateIsNotAnsweredAfterReinitialize)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto TestInternalECU = test_helpers::claim_internal_control_function(0xD8, 0, time_source);
	auto TestPartneredECU = test_helpers::force_claim_partnered_control_function(0xD9, 0);
	DiagnosticProtocol protocolUnderTest(TestInternalECU);
	protocolUnderTest.initialize();
	protocolUnderTest.set_software_id_field(0, "1");

	CANMessageFrame testFrame = {};
	while (!testPlugin.get_queue_empty())
	{
		testPlugin.read_frame(testFrame);
	}

	CANMessageFrame request = {};
	request.dataLength = 3;
	request.identifier = test_helpers::create_ext_can_id(6, 0xEA00, TestInternalECU, TestPartneredECU);
	request.data[0] = 0xDA;
	request.data[1] = 0xFE;
	request.data[2] = 0x00;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(request);
	CANNetworkManager::CANNetwork.update();

	protocolUnderTest.terminate();
	protocolUnderTest.initialize();
	protocolUnderTest.update();
	time_source.update_for_ms(5);

	while (testPlugin.read_frame(testFrame))
	{
		EXPECT_NE(0xFEDAu, CANIdentifier(testFrame.identifier).get_parameter_group_number());
	}

	// A request after the re-initialize is still answered
	EXPECT_TRUE(request_and_read_single_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, 0xFEDA, testFrame, time_source));

	protocolUnderTest.terminate();
	CANHardwareInterface::stop();

	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartneredECU);
	CANNetworkManager::CANNetwork.deactivate_control_function(TestInternalECU);
}

TEST_F(DiagnosticProtocolTest, ComplianceCertificationAndDiagnosticProtocolIdentification)
{
	VirtualCANPlugin testPlugin;
	testPlugin.open();

	CANHardwareInterface::set_number_of_can_channels(1);
	CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
	CANHardwareInterface::start(false);

	auto TestInternalECU = test_helpers::claim_internal_control_function(0xE0, 0, time_source);
	auto TestPartneredECU = test_helpers::force_claim_partnered_control_function(0xE1, 0);
	DiagnosticProtocol protocolUnderTest(TestInternalECU);
	protocolUnderTest.initialize();

	CANMessageFrame testFrame = {};
	while (!testPlugin.get_queue_empty())
	{
		testPlugin.read_frame(testFrame);
	}

	// ISO 11783-7, PGN 64834, in the format of the 3rd and later editions. Until the application sets it, every field is "not available"
	ASSERT_TRUE(request_and_read_single_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, 0xFD42, testFrame, time_source));
	EXPECT_EQ(CAN_DATA_LENGTH, testFrame.dataLength);
	EXPECT_EQ(0xFF, testFrame.data[0]); // Year 63 and revision 31: not available
	EXPECT_EQ(0xFF, testFrame.data[1]); // Laboratory ID 0x7FF and type 3: not available
	EXPECT_EQ(0xFF, testFrame.data[2]);
	EXPECT_EQ(0x00, testFrame.data[3]); // Deprecated certification types, sent as 0
	EXPECT_EQ(0x00, testFrame.data[4]);
	EXPECT_EQ(0x80, testFrame.data[5]); // SPN 7446: 3rd edition format
	EXPECT_EQ(0xFF, testFrame.data[6]); // Reference number
	EXPECT_EQ(0xFF, testFrame.data[7]);

	// 2020 protocol, revision 1, AEF laboratory 0x123, reference number 0x1234
	EXPECT_TRUE(protocolUnderTest.set_compliance_certification(2020, 1, DiagnosticProtocol::CertificationLaboratoryType::AEFCertifiedLaboratory, 0x123, 0x1234));
	ASSERT_TRUE(request_and_read_single_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, 0xFD42, testFrame, time_source));
	EXPECT_EQ(0x54, testFrame.data[0]); // Revision bits 1-2 01, year 20
	EXPECT_EQ(0x62, testFrame.data[1]); // Laboratory ID LSBits 011, revision bits 4-5 00, type 01, revision bit 3 0
	EXPECT_EQ(0x24, testFrame.data[2]); // Laboratory ID MSBits
	EXPECT_EQ(0x00, testFrame.data[3]);
	EXPECT_EQ(0x00, testFrame.data[4]);
	EXPECT_EQ(0x80, testFrame.data[5]);
	EXPECT_EQ(0x34, testFrame.data[6]);
	EXPECT_EQ(0x12, testFrame.data[7]);

	// Revision 30 (0b11110) uses all three parts of the revision, and the reference number goes up to 65535
	EXPECT_TRUE(protocolUnderTest.set_compliance_certification(2020, 30, DiagnosticProtocol::CertificationLaboratoryType::SelfCertifiedBasedOnExistingCertification, 0x123, 0xFFFE));
	ASSERT_TRUE(request_and_read_single_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, 0xFD42, testFrame, time_source));
	EXPECT_EQ(0x94, testFrame.data[0]); // Revision bits 1-2 10, year 20
	EXPECT_EQ(0x7D, testFrame.data[1]); // Laboratory ID LSBits 011, revision bits 4-5 11, type 10, revision bit 3 1
	EXPECT_EQ(0x24, testFrame.data[2]);
	EXPECT_EQ(0xFE, testFrame.data[6]);
	EXPECT_EQ(0xFF, testFrame.data[7]);

	// Out of range values are rejected and leave the data unchanged
	EXPECT_FALSE(protocolUnderTest.set_compliance_certification(1999, 0, DiagnosticProtocol::CertificationLaboratoryType::AEFCertifiedLaboratory, 0x123, 0x1234));
	EXPECT_FALSE(protocolUnderTest.set_compliance_certification(2062, 0, DiagnosticProtocol::CertificationLaboratoryType::AEFCertifiedLaboratory, 0x123, 0x1234));
	EXPECT_FALSE(protocolUnderTest.set_compliance_certification(2020, 31, DiagnosticProtocol::CertificationLaboratoryType::AEFCertifiedLaboratory, 0x123, 0x1234));
	EXPECT_FALSE(protocolUnderTest.set_compliance_certification(2020, 1, static_cast<DiagnosticProtocol::CertificationLaboratoryType>(4), 0x123, 0x1234));
	EXPECT_FALSE(protocolUnderTest.set_compliance_certification(2020, 1, DiagnosticProtocol::CertificationLaboratoryType::AEFCertifiedLaboratory, 0x800, 0x1234));
	ASSERT_TRUE(request_and_read_single_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, 0xFD42, testFrame, time_source));
	EXPECT_EQ(0x94, testFrame.data[0]);
	EXPECT_EQ(0x7D, testFrame.data[1]);
	EXPECT_EQ(0xFE, testFrame.data[6]);

	// ISO 11783-12:2019 A.6: only the protocols in addition to ISO 11783
	EXPECT_EQ(0x00, protocolUnderTest.get_diagnostic_protocol_identification());
	ASSERT_TRUE(request_and_read_single_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, 0xFD32, testFrame, time_source));
	EXPECT_EQ(0x00, testFrame.data[0]);
	protocolUnderTest.set_additional_diagnostic_protocols(static_cast<std::uint8_t>(DiagnosticProtocol::DiagnosticProtocolIdentificationBit::ISO14229_3));
	ASSERT_TRUE(request_and_read_single_frame(protocolUnderTest, testPlugin, TestInternalECU, TestPartneredECU, 0xFD32, testFrame, time_source));
	EXPECT_EQ(0x04, testFrame.data[0]);
	// J1939 mode always reports J1939-73
	protocolUnderTest.set_j1939_mode(true);
	EXPECT_EQ(0x05, protocolUnderTest.get_diagnostic_protocol_identification());
	protocolUnderTest.set_j1939_mode(false);

	protocolUnderTest.terminate();
	CANHardwareInterface::stop();

	CANNetworkManager::CANNetwork.deactivate_control_function(TestPartneredECU);
	CANNetworkManager::CANNetwork.deactivate_control_function(TestInternalECU);
}

class DiagnosticProtocolTroubleCodeTest : public DiagnosticProtocolTest
{
public:
	void SetUp() override
	{
		DiagnosticProtocolTest::SetUp();
		testPlugin.open();

		CANHardwareInterface::set_number_of_can_channels(1);
		CANHardwareInterface::assign_can_channel_frame_handler(0, transmittingPlugin);
		CANHardwareInterface::start(false);

		internalECU = test_helpers::claim_internal_control_function(0xC0, 0, time_source);
		partneredECU = test_helpers::force_claim_partnered_control_function(0xC1, 0);
		protocol.reset(new DiagnosticProtocol(internalECU));
		protocol->initialize();
	}

	void TearDown() override
	{
		protocol->terminate();
		DiagnosticProtocolTest::TearDown();
	}

	void drain_frames()
	{
		CANMessageFrame frame = {};
		while (!testPlugin.get_queue_empty())
		{
			testPlugin.read_frame(frame);
		}
	}

	bool read_frame_with_pgn(std::uint32_t parameterGroupNumber)
	{
		bool found = false;
		while ((!found) && testPlugin.read_frame(receivedFrame))
		{
			found = (parameterGroupNumber == CANIdentifier(receivedFrame.identifier).get_parameter_group_number());
		}
		return found;
	}

	std::vector<CANMessageFrame> read_all_frames()
	{
		std::vector<CANMessageFrame> frames;
		CANMessageFrame frame = {};
		while (testPlugin.read_frame(frame))
		{
			frames.push_back(frame);
		}
		return frames;
	}

	static bool contains_tp_connection_frame(const std::vector<CANMessageFrame> &frames, std::uint8_t controlByte, std::uint32_t transferredPGN, std::uint8_t destinationAddress)
	{
		bool found = false;
		for (const auto &frame : frames)
		{
			const std::uint32_t framePGN = static_cast<std::uint32_t>(frame.data[5]) |
			  (static_cast<std::uint32_t>(frame.data[6]) << 8) |
			  (static_cast<std::uint32_t>(frame.data[7]) << 16);
			found = found || ((0xEC == ((frame.identifier >> 16) & 0xFF)) && (controlByte == frame.data[0]) && (transferredPGN == framePGN) && (destinationAddress == ((frame.identifier >> 8) & 0xFF)));
		}
		return found;
	}

	void request_pgn(std::uint32_t parameterGroupNumber)
	{
		drain_frames();

		CANMessageFrame request = {};
		request.dataLength = 3;
		request.identifier = test_helpers::create_ext_can_id(6, 0xEA00, internalECU, partneredECU);
		request.data[0] = static_cast<std::uint8_t>(parameterGroupNumber & 0xFF);
		request.data[1] = static_cast<std::uint8_t>((parameterGroupNumber >> 8) & 0xFF);
		request.data[2] = static_cast<std::uint8_t>((parameterGroupNumber >> 16) & 0xFF);
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(request);
		advance_ms(5);
	}

	void request_dm2()
	{
		request_pgn(0xFECB);
	}

	void feed_dm22_clear_requests(std::uint32_t count)
	{
		const CANMessageFrame clearRequest = test_helpers::create_message_frame_raw(test_helpers::create_ext_can_id(6, 0xC300, internalECU, partneredECU),
		                                                                            { 0x11, 0xFF, 0xFF, 0xFF, 0xFF, 0xD2, 0x04, 0x1F });
		for (std::uint32_t i = 0; i < count; i++)
		{
			CANNetworkManager::CANNetwork.process_receive_can_message_frame(clearRequest);
			CANNetworkManager::CANNetwork.update();
		}
	}

	void advance_ms(std::uint32_t milliseconds)
	{
		time_source.update_for_ms(milliseconds);
		protocol->update();
		CANNetworkManager::CANNetwork.update();
		CANHardwareInterface::update();
	}

	void clear_the_only_active_code()
	{
		EXPECT_TRUE(protocol->set_diagnostic_trouble_code_active(dtc, true));
		advance_ms(1001);
		drain_frames();
		EXPECT_TRUE(protocol->set_diagnostic_trouble_code_active(dtc, false));
	}

	void expect_dm1_with_no_faults()
	{
		ASSERT_TRUE(read_frame_with_pgn(0xFECA));
		const std::array<std::uint8_t, 6> expectedPayload = { 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00 };
		for (std::size_t i = 0; i < expectedPayload.size(); i++)
		{
			EXPECT_EQ(expectedPayload[i], receivedFrame.data[i]);
		}
	}

	VirtualCANPlugin testPlugin;
	std::shared_ptr<VirtualCANPlugin> transmittingPlugin = std::make_shared<VirtualCANPlugin>();
	std::shared_ptr<InternalControlFunction> internalECU;
	std::shared_ptr<PartneredControlFunction> partneredECU;
	std::unique_ptr<DiagnosticProtocol> protocol;
	CANMessageFrame receivedFrame = {};
	DiagnosticProtocol::DiagnosticTroubleCode dtc = DiagnosticProtocol::DiagnosticTroubleCode(1234, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::None);
};

TEST_F(DiagnosticProtocolTroubleCodeTest, PreviouslyActiveListOfSixtyFourCodesIsSentWhole)
{
	// 64 codes take 256 bytes, one more than a uint8_t holds
	constexpr std::uint16_t NUMBER_OF_DTCS = 64;
	for (std::uint16_t i = 0; i < NUMBER_OF_DTCS; i++)
	{
		DiagnosticProtocol::DiagnosticTroubleCode code(100 + i, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::None);
		protocol->set_diagnostic_trouble_code_active(code, true);
		protocol->set_diagnostic_trouble_code_active(code, false);
	}

	request_dm2();

	ASSERT_TRUE(read_frame_with_pgn(0xEC00));
	constexpr std::uint16_t EXPECTED_LENGTH = 2 + (4 * NUMBER_OF_DTCS);
	EXPECT_EQ(EXPECTED_LENGTH & 0xFF, receivedFrame.data[1]);
	EXPECT_EQ(EXPECTED_LENGTH >> 8, receivedFrame.data[2]);
}

TEST_F(DiagnosticProtocolTroubleCodeTest, MultiFrameDM2GoesToTheRequesterOfADirectedRequest)
{
	const DiagnosticProtocol::DiagnosticTroubleCode secondDtc(5678, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::None);
	for (const auto &code : { dtc, secondDtc })
	{
		protocol->set_diagnostic_trouble_code_active(code, true);
		protocol->set_diagnostic_trouble_code_active(code, false);
	}

	request_dm2();

	const auto frames = read_all_frames();
	constexpr std::uint8_t BAM = 0x20;
	constexpr std::uint8_t RTS = 0x10;
	EXPECT_TRUE(contains_tp_connection_frame(frames, RTS, 0xFECB, partneredECU->get_address()));
	EXPECT_FALSE(contains_tp_connection_frame(frames, BAM, 0xFECB, 0xFF));
}

TEST_F(DiagnosticProtocolTroubleCodeTest, FailedSingleFrameDM2RetryGoesToTheRequesterAfterGrowing)
{
	constexpr std::uint32_t DM2_PGN = 0xFECB;
	const DiagnosticProtocol::DiagnosticTroubleCode secondDtc(5678, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::None);
	ASSERT_TRUE(protocol->set_diagnostic_trouble_code_active(dtc, true));
	ASSERT_TRUE(protocol->set_diagnostic_trouble_code_active(dtc, false));

	transmittingPlugin->close();
	request_dm2();
	EXPECT_FALSE(read_frame_with_pgn(DM2_PGN));

	ASSERT_TRUE(protocol->set_diagnostic_trouble_code_active(secondDtc, true));
	ASSERT_TRUE(protocol->set_diagnostic_trouble_code_active(secondDtc, false));
	transmittingPlugin->open();
	advance_ms(5);

	const auto frames = read_all_frames();
	constexpr std::uint8_t BAM = 0x20;
	constexpr std::uint8_t RTS = 0x10;
	EXPECT_TRUE(contains_tp_connection_frame(frames, RTS, DM2_PGN, partneredECU->get_address()));
	EXPECT_FALSE(contains_tp_connection_frame(frames, BAM, DM2_PGN, 0xFF));
}

TEST_F(DiagnosticProtocolTroubleCodeTest, MultiFrameDM1GoesToTheRequesterOfADirectedRequest)
{
	const DiagnosticProtocol::DiagnosticTroubleCode secondDtc(5678, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::None);
	protocol->set_diagnostic_trouble_code_active(dtc, true);
	protocol->set_diagnostic_trouble_code_active(secondDtc, true);
	advance_ms(1001);

	request_pgn(0xFECA);

	constexpr std::uint8_t RTS = 0x10;
	EXPECT_TRUE(contains_tp_connection_frame(read_all_frames(), RTS, 0xFECA, partneredECU->get_address()));
}

TEST_F(DiagnosticProtocolTroubleCodeTest, OccurrenceCountStopsAt126)
{
	for (std::uint8_t i = 0; i < 130; i++)
	{
		protocol->set_diagnostic_trouble_code_active(dtc, true);
		protocol->set_diagnostic_trouble_code_active(dtc, false);
	}

	request_dm2();

	ASSERT_TRUE(read_frame_with_pgn(0xFECB));
	EXPECT_EQ(0x7E, receivedFrame.data[5]);
}

TEST_F(DiagnosticProtocolTroubleCodeTest, ActivatingActiveDtcWithNewLampUpdatesTheLamp)
{
	DiagnosticProtocol::DiagnosticTroubleCode amberDtc(1234, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::AmberWarningLampSolid);
	DiagnosticProtocol::DiagnosticTroubleCode redDtc(1234, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::RedStopLampSolid);
	protocol->set_j1939_mode(true);

	EXPECT_TRUE(protocol->set_diagnostic_trouble_code_active(amberDtc, true));
	EXPECT_TRUE(protocol->set_diagnostic_trouble_code_active(redDtc, true));
	EXPECT_FALSE(protocol->set_diagnostic_trouble_code_active(redDtc, true));
	advance_ms(1001);

	ASSERT_TRUE(read_frame_with_pgn(0xFECA));
	EXPECT_EQ(0x10, receivedFrame.data[0]);
}

TEST_F(DiagnosticProtocolTroubleCodeTest, DtcWithDifferentLampIsDeactivatedAsTheSameDtc)
{
	DiagnosticProtocol::DiagnosticTroubleCode amberDtc(1234, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::AmberWarningLampSolid);

	protocol->set_diagnostic_trouble_code_active(amberDtc, true);

	EXPECT_TRUE(protocol->set_diagnostic_trouble_code_active(dtc, false));
	EXPECT_FALSE(protocol->get_diagnostic_trouble_code_active(amberDtc));
}

TEST_F(DiagnosticProtocolTroubleCodeTest, DM1WithNoFaultsIsSentWhenLastCodeClears)
{
	clear_the_only_active_code();

	advance_ms(1001);

	expect_dm1_with_no_faults();
}

TEST_F(DiagnosticProtocolTroubleCodeTest, DM1WithNoFaultsIsNotRepeated)
{
	clear_the_only_active_code();
	advance_ms(1001);
	drain_frames();

	advance_ms(1001);

	EXPECT_FALSE(read_frame_with_pgn(0xFECA));
}

TEST_F(DiagnosticProtocolTroubleCodeTest, ReactivatedDtcTakesTheNewLamp)
{
	DiagnosticProtocol::DiagnosticTroubleCode amberDtc(1234, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::AmberWarningLampSolid);
	DiagnosticProtocol::DiagnosticTroubleCode redDtc(1234, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::RedStopLampSolid);
	protocol->set_j1939_mode(true);

	protocol->set_diagnostic_trouble_code_active(amberDtc, true);
	protocol->set_diagnostic_trouble_code_active(amberDtc, false);
	protocol->set_diagnostic_trouble_code_active(redDtc, true);
	advance_ms(1001);

	ASSERT_TRUE(read_frame_with_pgn(0xFECA));
	EXPECT_EQ(0x10, receivedFrame.data[0]);
}

TEST_F(DiagnosticProtocolTroubleCodeTest, ClearingAllCodesSendsOnlyOneDM1WithNoFaults)
{
	clear_the_only_active_code();
	protocol->clear_active_diagnostic_trouble_codes();
	advance_ms(1);
	ASSERT_TRUE(read_frame_with_pgn(0xFECA));
	drain_frames();

	advance_ms(1001);

	EXPECT_FALSE(read_frame_with_pgn(0xFECA));
}

TEST_F(DiagnosticProtocolTroubleCodeTest, DM22ClearOfLastCodeSendsDM1WithNoFaults)
{
	EXPECT_TRUE(protocol->set_diagnostic_trouble_code_active(dtc, true));
	advance_ms(1001);
	drain_frames();

	CANMessageFrame clearRequest = {};
	clearRequest.dataLength = CAN_DATA_LENGTH;
	clearRequest.identifier = test_helpers::create_ext_can_id(6, 0xC300, internalECU, partneredECU);
	clearRequest.data[0] = 0x11;
	clearRequest.data[1] = 0xFF;
	clearRequest.data[2] = 0xFF;
	clearRequest.data[3] = 0xFF;
	clearRequest.data[4] = 0xFF;
	clearRequest.data[5] = 0xD2;
	clearRequest.data[6] = 0x04;
	clearRequest.data[7] = static_cast<std::uint8_t>(DiagnosticProtocol::FailureModeIdentifier::ConditionExists);
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(clearRequest);
	advance_ms(1001);

	expect_dm1_with_no_faults();
}

TEST_F(DiagnosticProtocolTroubleCodeTest, ClearingAllCodesWhileSuspendedSendsDM1WithNoFaultsAfterResume)
{
	EXPECT_TRUE(protocol->set_diagnostic_trouble_code_active(dtc, true));
	advance_ms(1001);
	drain_frames();

	CANMessageFrame suspendRequest = {};
	suspendRequest.dataLength = CAN_DATA_LENGTH;
	suspendRequest.identifier = test_helpers::create_ext_can_id_broadcast(6, 0xDF00, partneredECU);
	suspendRequest.data[0] = 0xFC;
	suspendRequest.data[1] = 0xFF;
	suspendRequest.data[2] = 0xFF;
	suspendRequest.data[3] = 0x03;
	suspendRequest.data[4] = 0x0A;
	suspendRequest.data[5] = 0x00;
	suspendRequest.data[6] = 0xFF;
	suspendRequest.data[7] = 0xFF;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(suspendRequest);
	advance_ms(1);
	ASSERT_FALSE(protocol->get_broadcast_state());

	protocol->clear_active_diagnostic_trouble_codes();
	advance_ms(2000);
	EXPECT_FALSE(read_frame_with_pgn(0xFECA));

	advance_ms(10001);
	ASSERT_TRUE(protocol->get_broadcast_state());
	advance_ms(1001);

	expect_dm1_with_no_faults();
}

TEST_F(DiagnosticProtocolTroubleCodeTest, DM1IsSentOnAFixedOneSecondSchedule)
{
	// With an update every 9 ms, scheduling each DM1 1 s after the previous one was sent made the period 1008 ms,
	// so the DM1s fell further behind every second
	constexpr std::uint32_t UPDATE_PERIOD_MS = 9;
	const auto dm1_was_sent = [this]() {
		// Checks the queue first, because read_frame() waits for a frame
		bool found = false;
		while (!testPlugin.get_queue_empty())
		{
			found = read_frame_with_pgn(0xFECA) || found;
		}
		return found;
	};

	EXPECT_TRUE(protocol->set_diagnostic_trouble_code_active(dtc, true));
	bool firstDM1Sent = false;
	for (std::uint32_t i = 0; (i < 1000) && (!firstDM1Sent); i++)
	{
		advance_ms(1);
		firstDM1Sent = dm1_was_sent();
	}
	ASSERT_TRUE(firstDM1Sent);
	const std::uint32_t firstDM1Time = SystemTiming::get_timestamp_ms();

	std::uint32_t numberOfDM1s = 0;
	while (SystemTiming::get_time_elapsed_ms(firstDM1Time) < 5500)
	{
		advance_ms(UPDATE_PERIOD_MS);
		if (dm1_was_sent())
		{
			numberOfDM1s++;
			const std::uint32_t dueTime = firstDM1Time + (numberOfDM1s * 1000);
			EXPECT_LE(dueTime, SystemTiming::get_timestamp_ms());
			EXPECT_GT(dueTime + UPDATE_PERIOD_MS, SystemTiming::get_timestamp_ms());
		}
	}
	EXPECT_EQ(5u, numberOfDM1s);
}

TEST_F(DiagnosticProtocolTroubleCodeTest, DM1AfterALateOneWaitsAtLeastNineTenthsOfASecond)
{
	const auto dm1_was_sent = [this]() {
		bool found = false;
		while (!testPlugin.get_queue_empty())
		{
			found = read_frame_with_pgn(0xFECA) || found;
		}
		return found;
	};

	EXPECT_TRUE(protocol->set_diagnostic_trouble_code_active(dtc, true));
	bool firstDM1Sent = false;
	for (std::uint32_t i = 0; (i < 1000) && (!firstDM1Sent); i++)
	{
		advance_ms(1);
		firstDM1Sent = dm1_was_sent();
	}
	ASSERT_TRUE(firstDM1Sent);

	// The DM1 due 1 s later goes out 950 ms late, at 1950 ms
	advance_ms(1950);
	ASSERT_TRUE(dm1_was_sent());

	// On the old grid the next one was due at 2000 ms, only 50 ms later. Now it comes 1 s after the late one.
	bool sentTooEarly = false;
	for (std::uint32_t elapsed = 10; elapsed < 1000; elapsed += 10)
	{
		advance_ms(10);
		sentTooEarly = dm1_was_sent() || sentTooEarly;
	}
	EXPECT_FALSE(sentTooEarly);
	advance_ms(10);
	EXPECT_TRUE(dm1_was_sent());
}

static CANMessageFrame create_request_frame(std::uint32_t parameterGroupNumber, std::shared_ptr<ControlFunction> destination, std::shared_ptr<ControlFunction> source)
{
	CANMessageFrame request = {};
	request.dataLength = 3;
	request.identifier = test_helpers::create_ext_can_id(6, 0xEA00, destination, source);
	request.data[0] = static_cast<std::uint8_t>(parameterGroupNumber);
	request.data[1] = static_cast<std::uint8_t>(parameterGroupNumber >> 8);
	request.data[2] = static_cast<std::uint8_t>(parameterGroupNumber >> 16);
	return request;
}

TEST_F(DiagnosticProtocolTroubleCodeTest, RequestsForDM2AndDM3AreNackedWhenNotSupported)
{
	protocol->set_diagnostic_trouble_code_active(dtc, true);
	protocol->set_diagnostic_trouble_code_active(dtc, false);
	EXPECT_TRUE(protocol->get_previously_active_dtc_messages_supported());
	protocol->set_previously_active_dtc_messages_supported(false);
	EXPECT_FALSE(protocol->get_previously_active_dtc_messages_supported());

	for (const std::uint32_t parameterGroupNumber : { 0xFECBu, 0xFECCu })
	{
		drain_frames();
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(create_request_frame(parameterGroupNumber, internalECU, partneredECU));
		advance_ms(5);

		ASSERT_TRUE(read_frame_with_pgn(0xE800));
		EXPECT_EQ(0x01, receivedFrame.data[0]); // Negative acknowledgement
		EXPECT_EQ(parameterGroupNumber & 0xFF, receivedFrame.data[5]);
		EXPECT_EQ((parameterGroupNumber >> 8) & 0xFF, receivedFrame.data[6]);
		EXPECT_EQ(0x00, receivedFrame.data[7]);
	}
	drain_frames();

	// Supported again: DM2 is answered
	protocol->set_previously_active_dtc_messages_supported(true);
	request_dm2();
	EXPECT_TRUE(read_frame_with_pgn(0xFECB));
}

TEST_F(DiagnosticProtocolTroubleCodeTest, DM2CanBeDeclaredUnsupportedBeforeInitialization)
{
	protocol->terminate();
	protocol.reset(new DiagnosticProtocol(internalECU));
	protocol->set_previously_active_dtc_messages_supported(false);
	protocol->initialize();

	request_dm2();

	ASSERT_TRUE(read_frame_with_pgn(0xE800));
	EXPECT_EQ(0x01, receivedFrame.data[0]);
}

TEST_F(DiagnosticProtocolTroubleCodeTest, AddressViolationCodeBecomesInactiveAfterTheViolationEnds)
{
	const DiagnosticProtocol::DiagnosticTroubleCode addressViolationDTC(2000 + 0xC0, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::None);

	// Another CF sends from our address
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x18EFFFC0, { 0, 0, 0, 0, 0, 0, 0, 0 }));
	advance_ms(1);
	ASSERT_TRUE(protocol->get_diagnostic_trouble_code_active(addressViolationDTC));

	advance_ms(10000);
	EXPECT_TRUE(protocol->get_diagnostic_trouble_code_active(addressViolationDTC));
	drain_frames();

	advance_ms(1000);
	EXPECT_FALSE(protocol->get_diagnostic_trouble_code_active(addressViolationDTC));
	expect_dm1_with_no_faults();
}

TEST_F(DiagnosticProtocolTroubleCodeTest, AddressViolationAtAnotherAddressEndsThePreviousOne)
{
	const DiagnosticProtocol::DiagnosticTroubleCode firstViolationDTC(2000 + 0xC0, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::None);
	const DiagnosticProtocol::DiagnosticTroubleCode secondViolationDTC(2000 + 0xC2, DiagnosticProtocol::FailureModeIdentifier::ConditionExists, DiagnosticProtocol::LampStatus::None);
	auto secondInternalECU = test_helpers::claim_internal_control_function(0xC2, 0, time_source);

	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x18EFFFC0, { 0, 0, 0, 0, 0, 0, 0, 0 }));
	advance_ms(1);
	ASSERT_TRUE(protocol->get_diagnostic_trouble_code_active(firstViolationDTC));

	CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame_raw(0x18EFFFC2, { 0, 0, 0, 0, 0, 0, 0, 0 }));
	advance_ms(1);
	EXPECT_FALSE(protocol->get_diagnostic_trouble_code_active(firstViolationDTC));
	EXPECT_TRUE(protocol->get_diagnostic_trouble_code_active(secondViolationDTC));

	CANNetworkManager::CANNetwork.deactivate_control_function(secondInternalECU);
}

#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
TEST_F(DiagnosticProtocolTroubleCodeTest, ReceiveThreadDoesNotRaceTroubleCodeCalls)
{
	std::atomic<bool> done = { false };
	std::thread receiver([this, &done]() {
		feed_dm22_clear_requests(200);
		done = true;
	});

	while (!done)
	{
		protocol->set_diagnostic_trouble_code_active(dtc, true);
		protocol->get_diagnostic_trouble_code_active(dtc);
		protocol->update();
	}
	receiver.join();

	protocol->set_diagnostic_trouble_code_active(dtc, false);
	EXPECT_FALSE(protocol->get_diagnostic_trouble_code_active(dtc));
}
#endif
