#include <gtest/gtest.h>

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/isobus/isobus_functionalities.hpp"
#include "isobus/utility/system_timing.hpp"

#include "helpers/control_function_helpers.hpp"
#include "helpers/messaging_helpers.hpp"
#include "helpers/test_fixture.hpp"

using namespace isobus;

struct TractorImplementManagementOptionBit
{
	ControlFunctionFunctionalities::TractorImplementManagementOptions option;
	std::uint8_t byteIndex;
	std::uint8_t mask;
};

// isobus.net functionality 15 and 16 option bytes 10 to 15, which are byte indices 9 to 14 here
const std::vector<TractorImplementManagementOptionBit> TIM_OPTION_BITS = {
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::FrontPTODisengagementIsSupported, 9, 0x01 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::FrontPTOEngagementCCWIsSupported, 9, 0x02 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::FrontPTOengagementCWIsSupported, 9, 0x04 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::FrontPTOspeedCCWIsSupported, 9, 0x08 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::FrontPTOspeedCWIsSupported, 9, 0x10 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::RearPTODisengagementIsSupported, 10, 0x01 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::RearPTOEngagementCCWIsSupported, 10, 0x02 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::RearPTOEngagementCWIsSupported, 10, 0x04 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::RearPTOSpeedCCWIsSupported, 10, 0x08 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::RearPTOSpeedCWIsSupported, 10, 0x10 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::FrontHitchMotionIsSupported, 11, 0x01 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::FrontHitchPositionIsSupported, 11, 0x02 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::RearHitchMotionIsSupported, 12, 0x01 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::RearHitchPositionIsSupported, 12, 0x02 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::VehicleSpeedInForwardDirectionIsSupported, 13, 0x01 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::VehicleSpeedInReverseDirectionIsSupported, 13, 0x02 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::VehicleSpeedStartMotionIsSupported, 13, 0x04 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::VehicleSpeedStopMotionIsSupported, 13, 0x08 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::VehicleSpeedForwardSetByServerIsSupported, 13, 0x10 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::VehicleSpeedReverseSetByServerIsSupported, 13, 0x20 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::VehicleSpeedChangeDirectionIsSupported, 13, 0x40 },
	{ ControlFunctionFunctionalities::TractorImplementManagementOptions::GuidanceCurvatureIsSupported, 14, 0x01 }
};

class TestControlFunctionFunctionalities : public ControlFunctionFunctionalities
{
public:
	explicit TestControlFunctionFunctionalities(std::shared_ptr<InternalControlFunction> sourceControlFunction) :
	  ControlFunctionFunctionalities(sourceControlFunction)
	{
	}

	void test_wrapper_get_message_content(std::vector<std::uint8_t> &messageData)
	{
		ControlFunctionFunctionalities::get_message_content(messageData);
	}
};

class ErrorCountingLogger : public CANStackLogger
{
public:
	void sink_CAN_stack_log(CANStackLogger::LoggingLevel level, const std::string &) override
	{
		if (CANStackLogger::LoggingLevel::Error == level)
		{
			errors++;
		}
	}

	std::uint32_t errors = 0;
};

class ControlFunctionFunctionalitiesTest : public AgIsoStackTestFixture
{
public:
	void SetUp() override
	{
		AgIsoStackTestFixture::SetUp();
		CANHardwareInterface::set_number_of_can_channels(1);
		CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
		CANHardwareInterface::start(false);
		internalECU = test_helpers::claim_internal_control_function(0x01, 0, time_source);
		cfFunctionalitiesUnderTest = std::make_unique<TestControlFunctionFunctionalities>(internalECU);
	}

	void TearDown() override
	{
		// Removes its PGN request callback, so it goes before the base deactivates the control function
		cfFunctionalitiesUnderTest.reset();
		AgIsoStackTestFixture::TearDown();
	}

	std::shared_ptr<InternalControlFunction> internalECU;
	std::unique_ptr<TestControlFunctionFunctionalities> cfFunctionalitiesUnderTest;
};

TEST_F(ControlFunctionFunctionalitiesTest, OnlyMinimumControlFunctionIsSupportedByDefault)
{
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::MinimumControlFunction));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::UniversalTerminalServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::UniversalTerminalWorkingSet));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxOInputs));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxOFunctions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxNInputs));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxNFunctions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerBasicServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerBasicClient));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerGeoServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerGeoClient));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerSectionControlServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerSectionControlClient));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::BasicTractorECUServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::BasicTractorECUImplementClient));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementClient));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::FileServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::FileServerClient));

	// Min CF functionality should still be enabled by default
	EXPECT_EQ(1, cfFunctionalitiesUnderTest->get_functionality_generation(ControlFunctionFunctionalities::Functionalities::MinimumControlFunction));
}

TEST_F(ControlFunctionFunctionalitiesTest, OptionsAreIgnoredUntilTheFunctionalityIsSupported)
{
	// None of these options should do anything when the functionality hasn't been enabled
	cfFunctionalitiesUnderTest->set_aux_N_functions_option_state(ControlFunctionFunctionalities::AuxNOptions::SupportsType8Function, true);
	cfFunctionalitiesUnderTest->set_aux_N_inputs_option_state(ControlFunctionFunctionalities::AuxNOptions::SupportsType9Function, true);
	cfFunctionalitiesUnderTest->set_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function, true);
	cfFunctionalitiesUnderTest->set_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function, true);
	cfFunctionalitiesUnderTest->set_basic_tractor_ECU_implement_client_option_state(ControlFunctionFunctionalities::BasicTractorECUOptions::Class2NoOptions, true);
	cfFunctionalitiesUnderTest->set_basic_tractor_ECU_server_option_state(ControlFunctionFunctionalities::BasicTractorECUOptions::Class1NoOptions, true);
	cfFunctionalitiesUnderTest->set_task_controller_geo_client_option(123);
	cfFunctionalitiesUnderTest->set_task_controller_geo_server_option_state(ControlFunctionFunctionalities::TaskControllerGeoServerOptions::PolygonBasedPrescriptionMapsAreSupported, true);
	cfFunctionalitiesUnderTest->set_tractor_implement_management_client_aux_valve_option(4, true, true);
	cfFunctionalitiesUnderTest->set_tractor_implement_management_client_option_state(ControlFunctionFunctionalities::TractorImplementManagementOptions::FrontPTOengagementCWIsSupported, true);
	cfFunctionalitiesUnderTest->set_tractor_implement_management_server_aux_valve_option(6, true, true);
	cfFunctionalitiesUnderTest->set_tractor_implement_management_server_option_state(ControlFunctionFunctionalities::TractorImplementManagementOptions::FrontPTOEngagementCCWIsSupported, true);

	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::MinimumControlFunction));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::UniversalTerminalServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::UniversalTerminalWorkingSet));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxOInputs));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxOFunctions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxNInputs));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxNFunctions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerBasicServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerBasicClient));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerGeoServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerGeoClient));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerSectionControlServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerSectionControlClient));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::BasicTractorECUServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::BasicTractorECUImplementClient));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementClient));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::FileServer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::FileServerClient));

	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_N_functions_option_state(ControlFunctionFunctionalities::AuxNOptions::SupportsType8Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_N_inputs_option_state(ControlFunctionFunctionalities::AuxNOptions::SupportsType9Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function));
	EXPECT_EQ(0, cfFunctionalitiesUnderTest->get_task_controller_geo_client_option());
	EXPECT_EQ(0, cfFunctionalitiesUnderTest->get_task_controller_section_control_server_number_supported_booms());
	EXPECT_EQ(0, cfFunctionalitiesUnderTest->get_task_controller_section_control_server_number_supported_sections());
	EXPECT_EQ(0, cfFunctionalitiesUnderTest->get_tractor_implement_management_client_aux_valve_flow_supported(4));
	EXPECT_EQ(0, cfFunctionalitiesUnderTest->get_tractor_implement_management_client_aux_valve_state_supported(4));
	EXPECT_EQ(0, cfFunctionalitiesUnderTest->get_tractor_implement_management_server_aux_valve_flow_supported(6));
	EXPECT_EQ(0, cfFunctionalitiesUnderTest->get_tractor_implement_management_server_aux_valve_state_supported(6));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_tractor_implement_management_client_option_state(ControlFunctionFunctionalities::TractorImplementManagementOptions::FrontPTOengagementCWIsSupported));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_tractor_implement_management_server_option_state(ControlFunctionFunctionalities::TractorImplementManagementOptions::FrontPTOEngagementCCWIsSupported));
}

TEST_F(ControlFunctionFunctionalitiesTest, MinimumControlFunctionOptions)
{
	// Pretend we have weak internal termination
	cfFunctionalitiesUnderTest->set_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type1ECUInternalWeakTermination, true);

	// Our weak termination should be supported
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type1ECUInternalWeakTermination));

	// Setting an already supported functionality again should update its generation and keep its options
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::MinimumControlFunction, 2, true);
	EXPECT_EQ(2, cfFunctionalitiesUnderTest->get_functionality_generation(ControlFunctionFunctionalities::Functionalities::MinimumControlFunction));
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type1ECUInternalWeakTermination));
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::MinimumControlFunction, 1, true);
	EXPECT_EQ(1, cfFunctionalitiesUnderTest->get_functionality_generation(ControlFunctionFunctionalities::Functionalities::MinimumControlFunction));

	// Test Min CF functionalities
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatConsumer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatProducer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type2ECUInternalEndPointTermination));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::NoOptions));

	cfFunctionalitiesUnderTest->set_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type1ECUInternalWeakTermination, false);
	cfFunctionalitiesUnderTest->set_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type2ECUInternalEndPointTermination, true);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatConsumer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatProducer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type1ECUInternalWeakTermination));
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type2ECUInternalEndPointTermination));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::NoOptions));

	cfFunctionalitiesUnderTest->set_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type2ECUInternalEndPointTermination, false);
	cfFunctionalitiesUnderTest->set_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatConsumer, true);
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatConsumer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatProducer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type1ECUInternalWeakTermination));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type2ECUInternalEndPointTermination));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::NoOptions));

	cfFunctionalitiesUnderTest->set_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatConsumer, false);
	cfFunctionalitiesUnderTest->set_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatProducer, true);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatConsumer));
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatProducer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type1ECUInternalWeakTermination));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type2ECUInternalEndPointTermination));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::NoOptions));

	cfFunctionalitiesUnderTest->set_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatProducer, false);
	cfFunctionalitiesUnderTest->set_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type2ECUInternalEndPointTermination, true);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatConsumer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatProducer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type1ECUInternalWeakTermination));
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type2ECUInternalEndPointTermination));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::NoOptions));

	cfFunctionalitiesUnderTest->set_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type2ECUInternalEndPointTermination, false);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatConsumer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::SupportOfHeartbeatProducer));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type1ECUInternalWeakTermination));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Type2ECUInternalEndPointTermination));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_minimum_control_function_option_state(ControlFunctionFunctionalities::MinimumControlFunctionOptions::NoOptions));
}

TEST_F(ControlFunctionFunctionalitiesTest, AuxOInputsOptions)
{
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxOInputs, 1, true);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::NoOptions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function));

	cfFunctionalitiesUnderTest->set_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function, true);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::NoOptions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::Reserved));
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function));

	cfFunctionalitiesUnderTest->set_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function, false);
	cfFunctionalitiesUnderTest->set_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function, true);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::NoOptions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function));
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function));

	cfFunctionalitiesUnderTest->set_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function, false);
	cfFunctionalitiesUnderTest->set_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function, true);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::NoOptions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function));
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function));

	cfFunctionalitiesUnderTest->set_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function, false);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::NoOptions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_inputs_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function));
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxOInputs, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, AuxOFunctionsOptions)
{
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxOFunctions, 1, true);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::NoOptions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function));

	cfFunctionalitiesUnderTest->set_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function, true);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::NoOptions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::Reserved));
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function));

	cfFunctionalitiesUnderTest->set_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function, false);
	cfFunctionalitiesUnderTest->set_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function, true);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::NoOptions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function));
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function));

	cfFunctionalitiesUnderTest->set_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function, false);
	cfFunctionalitiesUnderTest->set_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function, true);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::NoOptions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function));
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function));

	cfFunctionalitiesUnderTest->set_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function, false);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::NoOptions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::Reserved));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType0Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType1Function));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_O_functions_option_state(ControlFunctionFunctionalities::AuxOOptions::SupportsType2Function));
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxOFunctions, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, AuxNInputsOptions)
{
	auto aux_n_inputs_test_wrapper = [this](ControlFunctionFunctionalities::AuxNOptions functionalityOption) {
		bool retVal = true;

		// Types 0 to 7 are in the first option byte, types 8 to 14 in the second
		for (std::uint32_t i = 1; i <= static_cast<std::uint32_t>(ControlFunctionFunctionalities::AuxNOptions::SupportsType14Function); i = i << 1)
		{
			if (static_cast<ControlFunctionFunctionalities::AuxNOptions>(i) == functionalityOption)
			{
				EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_aux_N_inputs_option_state(static_cast<ControlFunctionFunctionalities::AuxNOptions>(i)));
			}
			else
			{
				EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_N_inputs_option_state(static_cast<ControlFunctionFunctionalities::AuxNOptions>(i)));
			}
		}
		return retVal;
	};

	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxNInputs, 1, true);
	for (std::uint16_t i = static_cast<std::uint16_t>(ControlFunctionFunctionalities::AuxNOptions::SupportsType0Function); i <= static_cast<std::uint16_t>(ControlFunctionFunctionalities::AuxNOptions::SupportsType14Function); i = static_cast<std::uint16_t>(i << 1))
	{
		cfFunctionalitiesUnderTest->set_aux_N_inputs_option_state(static_cast<ControlFunctionFunctionalities::AuxNOptions>(i), true);
		aux_n_inputs_test_wrapper(static_cast<ControlFunctionFunctionalities::AuxNOptions>(i));
		cfFunctionalitiesUnderTest->set_aux_N_inputs_option_state(static_cast<ControlFunctionFunctionalities::AuxNOptions>(i), false);
	}
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxNInputs, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, AuxNFunctionsOptions)
{
	auto aux_n_functions_test_wrapper = [this](ControlFunctionFunctionalities::AuxNOptions functionalityOption) {
		bool retVal = true;

		// Types 0 to 7 are in the first option byte, types 8 to 14 in the second
		for (std::uint32_t i = 1; i <= static_cast<std::uint32_t>(ControlFunctionFunctionalities::AuxNOptions::SupportsType14Function); i = i << 1)
		{
			if (static_cast<ControlFunctionFunctionalities::AuxNOptions>(i) == functionalityOption)
			{
				EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_aux_N_functions_option_state(static_cast<ControlFunctionFunctionalities::AuxNOptions>(i)));
			}
			else
			{
				EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_aux_N_functions_option_state(static_cast<ControlFunctionFunctionalities::AuxNOptions>(i)));
			}
		}
		return retVal;
	};

	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxNFunctions, 1, true);
	for (std::uint16_t i = static_cast<std::uint16_t>(ControlFunctionFunctionalities::AuxNOptions::SupportsType0Function); i <= static_cast<std::uint16_t>(ControlFunctionFunctionalities::AuxNOptions::SupportsType14Function); i = static_cast<std::uint16_t>(i << 1))
	{
		cfFunctionalitiesUnderTest->set_aux_N_functions_option_state(static_cast<ControlFunctionFunctionalities::AuxNOptions>(i), true);
		aux_n_functions_test_wrapper(static_cast<ControlFunctionFunctionalities::AuxNOptions>(i));
		cfFunctionalitiesUnderTest->set_aux_N_functions_option_state(static_cast<ControlFunctionFunctionalities::AuxNOptions>(i), false);
	}
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxNFunctions, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, TaskControllerGeoServerOptionGetters)
{
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerGeoServer, 1, true);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_task_controller_geo_server_option_state(ControlFunctionFunctionalities::TaskControllerGeoServerOptions::NoOptions));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_task_controller_geo_server_option_state(ControlFunctionFunctionalities::TaskControllerGeoServerOptions::PolygonBasedPrescriptionMapsAreSupported));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_task_controller_geo_server_option_state(ControlFunctionFunctionalities::TaskControllerGeoServerOptions::Reserved));

	cfFunctionalitiesUnderTest->set_task_controller_geo_server_option_state(ControlFunctionFunctionalities::TaskControllerGeoServerOptions::PolygonBasedPrescriptionMapsAreSupported, true);
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_task_controller_geo_server_option_state(ControlFunctionFunctionalities::TaskControllerGeoServerOptions::NoOptions));
	EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_task_controller_geo_server_option_state(ControlFunctionFunctionalities::TaskControllerGeoServerOptions::PolygonBasedPrescriptionMapsAreSupported));
	EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_task_controller_geo_server_option_state(ControlFunctionFunctionalities::TaskControllerGeoServerOptions::Reserved));
	cfFunctionalitiesUnderTest->set_task_controller_geo_server_option_state(ControlFunctionFunctionalities::TaskControllerGeoServerOptions::PolygonBasedPrescriptionMapsAreSupported, false);
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerGeoServer, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, TaskControllerGeoClientOptions)
{
	EXPECT_EQ(0, cfFunctionalitiesUnderTest->get_task_controller_geo_client_option());
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerGeoClient, 1, true);
	EXPECT_EQ(0, cfFunctionalitiesUnderTest->get_task_controller_geo_client_option());
	cfFunctionalitiesUnderTest->set_task_controller_geo_client_option(125);
	EXPECT_EQ(125, cfFunctionalitiesUnderTest->get_task_controller_geo_client_option());
	// A client that only logs data has no control channels
	cfFunctionalitiesUnderTest->set_task_controller_geo_client_option(0);
	EXPECT_EQ(0, cfFunctionalitiesUnderTest->get_task_controller_geo_client_option());
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerGeoClient, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, TaskControllerSectionControlServerOptions)
{
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerSectionControlServer, 1, true);
	EXPECT_EQ(1, cfFunctionalitiesUnderTest->get_task_controller_section_control_server_number_supported_booms());
	EXPECT_EQ(1, cfFunctionalitiesUnderTest->get_task_controller_section_control_server_number_supported_sections());
	cfFunctionalitiesUnderTest->set_task_controller_section_control_server_option_state(123, 211);
	EXPECT_EQ(123, cfFunctionalitiesUnderTest->get_task_controller_section_control_server_number_supported_booms());
	EXPECT_EQ(211, cfFunctionalitiesUnderTest->get_task_controller_section_control_server_number_supported_sections());
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerSectionControlServer, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, TaskControllerSectionControlClientOptions)
{
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerSectionControlClient, 1, true);
	EXPECT_EQ(1, cfFunctionalitiesUnderTest->get_task_controller_section_control_client_number_supported_booms());
	EXPECT_EQ(1, cfFunctionalitiesUnderTest->get_task_controller_section_control_client_number_supported_sections());
	cfFunctionalitiesUnderTest->set_task_controller_section_control_client_option_state(123, 211);
	EXPECT_EQ(123, cfFunctionalitiesUnderTest->get_task_controller_section_control_client_number_supported_booms());
	EXPECT_EQ(211, cfFunctionalitiesUnderTest->get_task_controller_section_control_client_number_supported_sections());
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerSectionControlClient, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, BasicTractorECUServerOptions)
{
	auto basic_tecu_server_test_wrapper = [this](ControlFunctionFunctionalities::BasicTractorECUOptions functionalityOption) {
		bool retVal = true;

		for (std::uint32_t i = 1; i <= 0x20; i = i << 1)
		{
			if (static_cast<ControlFunctionFunctionalities::BasicTractorECUOptions>(i) == functionalityOption)
			{
				EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_basic_tractor_ECU_server_option_state(static_cast<ControlFunctionFunctionalities::BasicTractorECUOptions>(i)));
			}
			else
			{
				EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_basic_tractor_ECU_server_option_state(static_cast<ControlFunctionFunctionalities::BasicTractorECUOptions>(i)));
			}
		}
		return retVal;
	};

	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::BasicTractorECUServer, 1, true);
	for (std::uint8_t i = static_cast<std::uint8_t>(ControlFunctionFunctionalities::BasicTractorECUOptions::Class1NoOptions); i <= 0x20; i = i << 1)
	{
		cfFunctionalitiesUnderTest->set_basic_tractor_ECU_server_option_state(static_cast<ControlFunctionFunctionalities::BasicTractorECUOptions>(i), true);
		basic_tecu_server_test_wrapper(static_cast<ControlFunctionFunctionalities::BasicTractorECUOptions>(i));
		cfFunctionalitiesUnderTest->set_basic_tractor_ECU_server_option_state(static_cast<ControlFunctionFunctionalities::BasicTractorECUOptions>(i), false);
	}
	EXPECT_TRUE(cfFunctionalitiesUnderTest->get_basic_tractor_ECU_server_option_state(ControlFunctionFunctionalities::BasicTractorECUOptions::TECUNotMeetingCompleteClass1Requirements));
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::BasicTractorECUServer, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, BasicTractorECUImplementClientOptions)
{
	auto basic_tecu_client_test_wrapper = [this](ControlFunctionFunctionalities::BasicTractorECUOptions functionalityOption) {
		bool retVal = true;

		for (std::uint32_t i = 1; i <= 0x20; i = i << 1)
		{
			if (static_cast<ControlFunctionFunctionalities::BasicTractorECUOptions>(i) == functionalityOption)
			{
				EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_basic_tractor_ECU_implement_client_option_state(static_cast<ControlFunctionFunctionalities::BasicTractorECUOptions>(i)));
			}
			else
			{
				EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_basic_tractor_ECU_implement_client_option_state(static_cast<ControlFunctionFunctionalities::BasicTractorECUOptions>(i)));
			}
		}
		return retVal;
	};

	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::BasicTractorECUImplementClient, 1, true);
	for (std::uint8_t i = static_cast<std::uint8_t>(ControlFunctionFunctionalities::BasicTractorECUOptions::Class1NoOptions); i <= 0x20; i = i << 1)
	{
		cfFunctionalitiesUnderTest->set_basic_tractor_ECU_implement_client_option_state(static_cast<ControlFunctionFunctionalities::BasicTractorECUOptions>(i), true);
		basic_tecu_client_test_wrapper(static_cast<ControlFunctionFunctionalities::BasicTractorECUOptions>(i));
		cfFunctionalitiesUnderTest->set_basic_tractor_ECU_implement_client_option_state(static_cast<ControlFunctionFunctionalities::BasicTractorECUOptions>(i), false);
	}
	EXPECT_TRUE(cfFunctionalitiesUnderTest->get_basic_tractor_ECU_implement_client_option_state(ControlFunctionFunctionalities::BasicTractorECUOptions::TECUNotMeetingCompleteClass1Requirements));
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::BasicTractorECUImplementClient, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, TractorImplementManagementServerOptions)
{
	auto tim_server_options_test_wrapper = [this](ControlFunctionFunctionalities::TractorImplementManagementOptions functionalityOption) {
		bool retVal = true;

		for (std::uint_fast8_t i = 1; i <= static_cast<std::uint_fast8_t>(ControlFunctionFunctionalities::TractorImplementManagementOptions::GuidanceCurvatureIsSupported); i++)
		{
			if (static_cast<ControlFunctionFunctionalities::TractorImplementManagementOptions>(i) == functionalityOption)
			{
				EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_tractor_implement_management_server_option_state(static_cast<ControlFunctionFunctionalities::TractorImplementManagementOptions>(i)));
			}
			else
			{
				EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_tractor_implement_management_server_option_state(static_cast<ControlFunctionFunctionalities::TractorImplementManagementOptions>(i)));
			}
		}
		return retVal;
	};

	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementServer, 1, true);
	for (std::uint8_t i = static_cast<std::uint8_t>(ControlFunctionFunctionalities::TractorImplementManagementOptions::NoOptions); i <= static_cast<std::uint8_t>(ControlFunctionFunctionalities::TractorImplementManagementOptions::GuidanceCurvatureIsSupported); i++)
	{
		cfFunctionalitiesUnderTest->set_tractor_implement_management_server_option_state(static_cast<ControlFunctionFunctionalities::TractorImplementManagementOptions>(i), true);
		tim_server_options_test_wrapper(static_cast<ControlFunctionFunctionalities::TractorImplementManagementOptions>(i));
		cfFunctionalitiesUnderTest->set_tractor_implement_management_server_option_state(static_cast<ControlFunctionFunctionalities::TractorImplementManagementOptions>(i), false);
	}
	EXPECT_TRUE(cfFunctionalitiesUnderTest->get_tractor_implement_management_server_option_state(ControlFunctionFunctionalities::TractorImplementManagementOptions::NoOptions));
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementServer, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, TractorImplementManagementClientOptions)
{
	auto tim_client_options_test_wrapper = [this](ControlFunctionFunctionalities::TractorImplementManagementOptions functionalityOption) {
		bool retVal = true;

		for (std::uint_fast8_t i = 1; i <= static_cast<std::uint_fast8_t>(ControlFunctionFunctionalities::TractorImplementManagementOptions::GuidanceCurvatureIsSupported); i++)
		{
			if (static_cast<ControlFunctionFunctionalities::TractorImplementManagementOptions>(i) == functionalityOption)
			{
				EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_tractor_implement_management_client_option_state(static_cast<ControlFunctionFunctionalities::TractorImplementManagementOptions>(i)));
			}
			else
			{
				EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_tractor_implement_management_client_option_state(static_cast<ControlFunctionFunctionalities::TractorImplementManagementOptions>(i)));
			}
		}
		return retVal;
	};

	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementClient, 1, true);
	for (std::uint8_t i = static_cast<std::uint8_t>(ControlFunctionFunctionalities::TractorImplementManagementOptions::NoOptions); i <= static_cast<std::uint8_t>(ControlFunctionFunctionalities::TractorImplementManagementOptions::GuidanceCurvatureIsSupported); i++)
	{
		cfFunctionalitiesUnderTest->set_tractor_implement_management_client_option_state(static_cast<ControlFunctionFunctionalities::TractorImplementManagementOptions>(i), true);
		tim_client_options_test_wrapper(static_cast<ControlFunctionFunctionalities::TractorImplementManagementOptions>(i));
		cfFunctionalitiesUnderTest->set_tractor_implement_management_client_option_state(static_cast<ControlFunctionFunctionalities::TractorImplementManagementOptions>(i), false);
	}
	EXPECT_TRUE(cfFunctionalitiesUnderTest->get_tractor_implement_management_client_option_state(ControlFunctionFunctionalities::TractorImplementManagementOptions::NoOptions));
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementClient, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, TractorImplementManagementClientAuxValves)
{
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementClient, 1, true);

	for (std::uint8_t i = 0; i < 32; i++)
	{
		cfFunctionalitiesUnderTest->set_tractor_implement_management_client_aux_valve_option(i, true, true);
		for (std::uint8_t j = 0; j < 32; j++)
		{
			if (i == j)
			{
				EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_tractor_implement_management_client_aux_valve_flow_supported(j));
				EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_tractor_implement_management_client_aux_valve_state_supported(j));
			}
			else
			{
				EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_tractor_implement_management_client_aux_valve_flow_supported(j));
				EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_tractor_implement_management_client_aux_valve_state_supported(j));
			}
		}
		cfFunctionalitiesUnderTest->set_tractor_implement_management_client_aux_valve_option(i, false, false);
	}
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementClient, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, TractorImplementManagementServerAuxValves)
{
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementServer, 1, true);

	for (std::uint8_t i = 0; i < 32; i++)
	{
		cfFunctionalitiesUnderTest->set_tractor_implement_management_server_aux_valve_option(i, true, true);
		for (std::uint8_t j = 0; j < 32; j++)
		{
			if (i == j)
			{
				EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_tractor_implement_management_server_aux_valve_flow_supported(j));
				EXPECT_EQ(true, cfFunctionalitiesUnderTest->get_tractor_implement_management_server_aux_valve_state_supported(j));
			}
			else
			{
				EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_tractor_implement_management_server_aux_valve_flow_supported(j));
				EXPECT_EQ(false, cfFunctionalitiesUnderTest->get_tractor_implement_management_server_aux_valve_state_supported(j));
			}
		}
		cfFunctionalitiesUnderTest->set_tractor_implement_management_server_aux_valve_option(i, false, false);
	}
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementServer, 1, false);
}

TEST_F(ControlFunctionFunctionalitiesTest, RespondsToRequest)
{
	VirtualCANPlugin requesterPlugin;
	requesterPlugin.open();
	auto otherECU = test_helpers::force_claim_partnered_control_function(0x12, 0);
	time_source.update_for_ms(50);

	// Get the virtual CAN plugin back to a known state
	CANMessageFrame testFrame = {};
	while (!requesterPlugin.get_queue_empty())
	{
		requesterPlugin.read_frame(testFrame);
	}
	ASSERT_TRUE(requesterPlugin.get_queue_empty());

	// Simulate a request for the message
	testFrame.identifier = test_helpers::create_ext_can_id(6, 0xEA00, otherECU, internalECU);
	testFrame.data[0] = 0x8E;
	testFrame.data[1] = 0xFC;
	testFrame.data[2] = 0x00;
	testFrame.dataLength = 3;
	CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	CANNetworkManager::CANNetwork.update();

	cfFunctionalitiesUnderTest->update(); // Updating manually since we're not integrated with the diagnostic protocol inside this test
	time_source.update_for_ms(5);

	ASSERT_TRUE(requesterPlugin.read_frame(testFrame));
	ASSERT_TRUE(testFrame.isExtendedFrame);
}

TEST_F(ControlFunctionFunctionalitiesTest, MessageContentListsEachSupportedFunctionality)
{
	std::vector<std::uint8_t> testMessageData;

	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(testMessageData);

	// We should just have the minimum CF functionalities.
	// ISO 11783-12 A.12: a functionality without options reports 0 option bytes.
	ASSERT_EQ(8, testMessageData.size());
	EXPECT_EQ(0xFF, testMessageData.at(0)); // Each control function shall respond with byte 1 set to FF16
	EXPECT_EQ(1, testMessageData.at(1)); // We are reporting 1 functionality
	EXPECT_EQ(0, testMessageData.at(2)); // Functionality 0 is min CF
	EXPECT_EQ(1, testMessageData.at(3)); // We specify generation 1 by default
	EXPECT_EQ(0, testMessageData.at(4)); // No options, so no option bytes
	EXPECT_EQ(0xFF, testMessageData.at(5)); // 0xFF Padding to 8 bytes
	EXPECT_EQ(0xFF, testMessageData.at(6)); // 0xFF Padding to 8 bytes
	EXPECT_EQ(0xFF, testMessageData.at(7)); // 0xFF Padding to 8 bytes

	// Say we are a UT working set
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::UniversalTerminalWorkingSet, 1, true);
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(testMessageData);

	// We should just have the minimum CF functionalities PLUS the UT client
	ASSERT_EQ(8, testMessageData.size());
	EXPECT_EQ(0xFF, testMessageData.at(0)); // Each control function shall respond with byte 1 set to FF16
	EXPECT_EQ(2, testMessageData.at(1)); // We are reporting 2 functionalities
	EXPECT_EQ(0, testMessageData.at(2)); // Functionality 0 is min CF
	EXPECT_EQ(1, testMessageData.at(3)); // We specify generation 1 by default
	EXPECT_EQ(0, testMessageData.at(4)); // No option bytes
	EXPECT_EQ(2, testMessageData.at(5)); // UT working set
	EXPECT_EQ(1, testMessageData.at(6)); // Generation 1. These generations are seemingly user defined and arbitrary, not the ISO standard version... no SPN defined...
	EXPECT_EQ(0, testMessageData.at(7)); // No option bytes

	// Add Aux-N
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::AuxNFunctions, 1, true);
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(testMessageData);
	ASSERT_EQ(11, testMessageData.size());
	EXPECT_EQ(0xFF, testMessageData.at(0)); // Each control function shall respond with byte 1 set to FF16
	EXPECT_EQ(3, testMessageData.at(1)); // We are reporting 3 functionalities
	EXPECT_EQ(0, testMessageData.at(2)); // Functionality 0 is min CF
	EXPECT_EQ(1, testMessageData.at(3)); // We specify generation 1 by default
	EXPECT_EQ(0, testMessageData.at(4)); // No option bytes
	EXPECT_EQ(2, testMessageData.at(5)); // UT working set
	EXPECT_EQ(1, testMessageData.at(6)); // Generation 1
	EXPECT_EQ(0, testMessageData.at(7)); // No option bytes
	EXPECT_EQ(6, testMessageData.at(8)); // Functionality 6 is AUX N functions
	EXPECT_EQ(1, testMessageData.at(9)); // We specify generation 1
	EXPECT_EQ(0, testMessageData.at(10)); // No options, so neither of its 2 option bytes is sent

	// A trailing zero option byte is omitted, an earlier one is kept
	cfFunctionalitiesUnderTest->set_aux_N_functions_option_state(ControlFunctionFunctionalities::AuxNOptions::SupportsType1Function, true);
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(testMessageData);
	ASSERT_EQ(12, testMessageData.size());
	EXPECT_EQ(1, testMessageData.at(10)); // Only the first option byte is set
	EXPECT_EQ(0x02, testMessageData.at(11)); // Type 1 function
	// The stored options are unchanged, so the getters still see them
	EXPECT_TRUE(cfFunctionalitiesUnderTest->get_aux_N_functions_option_state(ControlFunctionFunctionalities::AuxNOptions::SupportsType1Function));
	cfFunctionalitiesUnderTest->set_aux_N_functions_option_state(ControlFunctionFunctionalities::AuxNOptions::SupportsType1Function, false);
	cfFunctionalitiesUnderTest->set_aux_N_functions_option_state(ControlFunctionFunctionalities::AuxNOptions::SupportsType9Function, true);
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(testMessageData);
	ASSERT_EQ(13, testMessageData.size());
	EXPECT_EQ(2, testMessageData.at(10)); // The second option byte is set, so the first is sent too
	EXPECT_EQ(0x00, testMessageData.at(11));
	EXPECT_EQ(0x02, testMessageData.at(12)); // Type 9 function
	cfFunctionalitiesUnderTest->set_aux_N_functions_option_state(ControlFunctionFunctionalities::AuxNOptions::SupportsType9Function, false);

	// Add Task controller Client
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerSectionControlClient, 1, true);
	cfFunctionalitiesUnderTest->set_task_controller_section_control_client_option_state(1, 255); // 1 Boom, 255 sections
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(testMessageData);

	ASSERT_EQ(16, testMessageData.size());
	EXPECT_EQ(0xFF, testMessageData.at(0)); // Each control function shall respond with byte 1 set to FF16
	EXPECT_EQ(4, testMessageData.at(1)); // We are reporting 4 functionalities
	EXPECT_EQ(0, testMessageData.at(2)); // Functionality 0 is min CF
	EXPECT_EQ(1, testMessageData.at(3)); // We specify generation 1 by default
	EXPECT_EQ(0, testMessageData.at(4)); // No option bytes
	EXPECT_EQ(2, testMessageData.at(5)); // UT working set
	EXPECT_EQ(1, testMessageData.at(6)); // Generation 1
	EXPECT_EQ(0, testMessageData.at(7)); // No option bytes
	EXPECT_EQ(6, testMessageData.at(8)); // Functionality 6 is AUX N functions
	EXPECT_EQ(1, testMessageData.at(9)); // We specify generation 1
	EXPECT_EQ(0, testMessageData.at(10)); // No option bytes
	EXPECT_EQ(12, testMessageData.at(11)); // Functionality 12 is TC section control client
	EXPECT_EQ(1, testMessageData.at(12)); // We specify generation 1
	EXPECT_EQ(2, testMessageData.at(13)); // 2 Option bytes
	EXPECT_EQ(1, testMessageData.at(14)); // 1 Boom
	EXPECT_EQ(255, testMessageData.at(15)); // 255 Sections
}

TEST_F(ControlFunctionFunctionalitiesTest, FunctionalitiesNineteenToTwentyEightHaveNoDefaultOptions)
{
	using Functionalities = ControlFunctionFunctionalities::Functionalities;
	const std::vector<std::pair<Functionalities, std::uint8_t>> expectedIds = {
		{ Functionalities::SequenceControllerServer, 19 },
		{ Functionalities::SequenceControllerClient, 20 },
		{ Functionalities::ShortcutButtonServer, 21 },
		{ Functionalities::ShortcutButtonClient, 22 },
		{ Functionalities::DiagnosticTool, 23 },
		{ Functionalities::DataLoggerServer, 24 },
		{ Functionalities::DataLoggerClient, 25 },
		{ Functionalities::SystemInformationServer, 26 },
		{ Functionalities::TaskControllerTramlineServer, 27 },
		{ Functionalities::TaskControllerTramlineClient, 28 }
	};

	ErrorCountingLogger logger;
	CANStackLogger::set_can_stack_logger_sink(&logger);

	for (const auto &expected : expectedIds)
	{
		std::vector<std::uint8_t> messageData;

		cfFunctionalitiesUnderTest->set_functionality_is_supported(expected.first, 1, true);
		cfFunctionalitiesUnderTest->test_wrapper_get_message_content(messageData);
		// 0xFF, 2 functionalities, then minimum CF and the one under test, each as ID, generation 1, no option bytes
		EXPECT_EQ((std::vector<std::uint8_t>{ 0xFF, 2, 0, 1, 0, expected.second, 1, 0 }), messageData);

		cfFunctionalitiesUnderTest->set_functionality_is_supported(expected.first, 1, false);
	}

	// The fixture's TearDown logs through the sink after this local logger is gone
	CANStackLogger::set_can_stack_logger_sink(&discardingLogger);
	EXPECT_EQ(0u, logger.errors);
}

TEST_F(ControlFunctionFunctionalitiesTest, TramlineClientOptions)
{
	using Options = ControlFunctionFunctionalities::TaskControllerTramlineClientOptions;
	std::vector<std::uint8_t> messageData;

	// Options can't be set before the functionality is supported
	cfFunctionalitiesUnderTest->set_task_controller_tramline_client_option_state(Options::TramlineControl, true);
	EXPECT_FALSE(cfFunctionalitiesUnderTest->get_task_controller_tramline_client_option_state(Options::TramlineControl));

	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerTramlineClient, 1, true);
	EXPECT_FALSE(cfFunctionalitiesUnderTest->get_task_controller_tramline_client_option_state(Options::TramlineRhythmTransition));
	EXPECT_FALSE(cfFunctionalitiesUnderTest->get_task_controller_tramline_client_option_state(Options::StorageOfImplementTrackParameters));
	EXPECT_FALSE(cfFunctionalitiesUnderTest->get_task_controller_tramline_client_option_state(Options::TramlineControl));

	// Each option is its own bit of the option byte (isobus.net functionality 28)
	const std::vector<std::pair<Options, std::uint8_t>> expectedBits = {
		{ Options::TramlineRhythmTransition, 0x01 },
		{ Options::StorageOfImplementTrackParameters, 0x02 },
		{ Options::TramlineControl, 0x04 }
	};
	for (const auto &expected : expectedBits)
	{
		cfFunctionalitiesUnderTest->set_task_controller_tramline_client_option_state(expected.first, true);
		EXPECT_TRUE(cfFunctionalitiesUnderTest->get_task_controller_tramline_client_option_state(expected.first));
		cfFunctionalitiesUnderTest->test_wrapper_get_message_content(messageData);
		// 0xFF, 2 functionalities, then minimum CF and TRACK client, each as ID, generation and number of option bytes
		EXPECT_EQ((std::vector<std::uint8_t>{ 0xFF, 2, 0, 1, 0, 28, 1, 1, expected.second }), messageData);
		cfFunctionalitiesUnderTest->set_task_controller_tramline_client_option_state(expected.first, false);
	}

	// All three together, and the reserved bits are never set
	cfFunctionalitiesUnderTest->set_task_controller_tramline_client_option_state(Options::TramlineRhythmTransition, true);
	cfFunctionalitiesUnderTest->set_task_controller_tramline_client_option_state(Options::StorageOfImplementTrackParameters, true);
	cfFunctionalitiesUnderTest->set_task_controller_tramline_client_option_state(Options::TramlineControl, true);
	cfFunctionalitiesUnderTest->set_task_controller_tramline_client_option_state(Options::Reserved, true);
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(messageData);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFF, 2, 0, 1, 0, 28, 1, 1, 0x07 }), messageData);
	EXPECT_FALSE(cfFunctionalitiesUnderTest->get_task_controller_tramline_client_option_state(Options::Reserved));
}

TEST_F(ControlFunctionFunctionalitiesTest, TractorImplementManagementServerOptionBits)
{
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementServer, 1, true);

	std::vector<std::uint8_t> messageData;
	for (const auto &expected : TIM_OPTION_BITS)
	{
		SCOPED_TRACE(static_cast<int>(expected.option));
		cfFunctionalitiesUnderTest->set_tractor_implement_management_server_option_state(expected.option, true);
		EXPECT_TRUE(cfFunctionalitiesUnderTest->get_tractor_implement_management_server_option_state(expected.option));

		std::vector<std::uint8_t> expectedMessage = { 0xFF, 2, 0, 1, 0, 15, 1, static_cast<std::uint8_t>(expected.byteIndex + 1) };
		expectedMessage.insert(expectedMessage.end(), expected.byteIndex, 0x00);
		expectedMessage.push_back(expected.mask);
		cfFunctionalitiesUnderTest->test_wrapper_get_message_content(messageData);
		EXPECT_EQ(expectedMessage, messageData);

		cfFunctionalitiesUnderTest->set_tractor_implement_management_server_option_state(expected.option, false);
	}
}

TEST_F(ControlFunctionFunctionalitiesTest, TractorImplementManagementClientOptionBits)
{
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementClient, 1, true);

	std::vector<std::uint8_t> messageData;
	for (const auto &expected : TIM_OPTION_BITS)
	{
		SCOPED_TRACE(static_cast<int>(expected.option));
		cfFunctionalitiesUnderTest->set_tractor_implement_management_client_option_state(expected.option, true);
		EXPECT_TRUE(cfFunctionalitiesUnderTest->get_tractor_implement_management_client_option_state(expected.option));

		std::vector<std::uint8_t> expectedMessage = { 0xFF, 2, 0, 1, 0, 16, 1, static_cast<std::uint8_t>(expected.byteIndex + 1) };
		expectedMessage.insert(expectedMessage.end(), expected.byteIndex, 0x00);
		expectedMessage.push_back(expected.mask);
		cfFunctionalitiesUnderTest->test_wrapper_get_message_content(messageData);
		EXPECT_EQ(expectedMessage, messageData);

		cfFunctionalitiesUnderTest->set_tractor_implement_management_client_option_state(expected.option, false);
	}
}

TEST_F(ControlFunctionFunctionalitiesTest, TractorImplementManagementAuxValveCount)
{
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementServer, 1, true);

	std::vector<std::uint8_t> messageData;

	// Valve 0 with state only and valve 5 with flow only are two valves
	cfFunctionalitiesUnderTest->set_tractor_implement_management_server_aux_valve_option(0, true, false);
	cfFunctionalitiesUnderTest->set_tractor_implement_management_server_aux_valve_option(5, false, true);
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(messageData);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFF, 2, 0, 1, 0, 15, 1, 9, 0x01, 0x08, 0, 0, 0, 0, 0, 0, 2 }), messageData);

	cfFunctionalitiesUnderTest->set_tractor_implement_management_server_aux_valve_option(0, false, false);
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(messageData);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFF, 2, 0, 1, 0, 15, 1, 9, 0x00, 0x08, 0, 0, 0, 0, 0, 0, 1 }), messageData);

	cfFunctionalitiesUnderTest->set_tractor_implement_management_server_aux_valve_option(31, true, true);
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(messageData);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFF, 2, 0, 1, 0, 15, 1, 9, 0x00, 0x08, 0, 0, 0, 0, 0, 0xC0, 2 }), messageData);

	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TractorImplementManagementClient, 1, true);
	cfFunctionalitiesUnderTest->set_tractor_implement_management_client_aux_valve_option(3, true, true);
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(messageData);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFF, 3, 0, 1, 0, 15, 1, 9, 0x00, 0x08, 0, 0, 0, 0, 0, 0xC0, 2, 16, 1, 9, 0xC0, 0, 0, 0, 0, 0, 0, 0, 1 }), messageData);
}

TEST_F(ControlFunctionFunctionalitiesTest, TaskControllerGeoServerOptions)
{
	using Options = ControlFunctionFunctionalities::TaskControllerGeoServerOptions;
	std::vector<std::uint8_t> messageData;

	// Options can't be set before the functionality is supported
	cfFunctionalitiesUnderTest->set_task_controller_geo_server_number_of_control_channels(3);
	cfFunctionalitiesUnderTest->set_task_controller_geo_server_option_state(Options::PolygonBasedPrescriptionMapsAreSupported, true);
	EXPECT_EQ(0, cfFunctionalitiesUnderTest->get_task_controller_geo_server_number_of_control_channels());
	EXPECT_FALSE(cfFunctionalitiesUnderTest->get_task_controller_geo_server_option_state(Options::PolygonBasedPrescriptionMapsAreSupported));

	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerGeoServer, 1, true);
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(messageData);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFF, 2, 0, 1, 0, 9, 1, 1, 0x01 }), messageData);
	EXPECT_EQ(1, cfFunctionalitiesUnderTest->get_task_controller_geo_server_number_of_control_channels());

	// Option byte 1 is the number of control channels, option byte 2 holds the polygon bit
	cfFunctionalitiesUnderTest->set_task_controller_geo_server_option_state(Options::PolygonBasedPrescriptionMapsAreSupported, true);
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(messageData);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFF, 2, 0, 1, 0, 9, 1, 2, 0x01, 0x01 }), messageData);

	cfFunctionalitiesUnderTest->set_task_controller_geo_server_number_of_control_channels(3);
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(messageData);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFF, 2, 0, 1, 0, 9, 1, 2, 0x03, 0x01 }), messageData);

	cfFunctionalitiesUnderTest->set_task_controller_geo_server_option_state(Options::PolygonBasedPrescriptionMapsAreSupported, false);
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(messageData);
	EXPECT_EQ((std::vector<std::uint8_t>{ 0xFF, 2, 0, 1, 0, 9, 1, 1, 0x03 }), messageData);
	EXPECT_EQ(3, cfFunctionalitiesUnderTest->get_task_controller_geo_server_number_of_control_channels());

	// A TC-GEO server can't report zero control channels
	cfFunctionalitiesUnderTest->set_task_controller_geo_server_number_of_control_channels(0);
	EXPECT_EQ(3, cfFunctionalitiesUnderTest->get_task_controller_geo_server_number_of_control_channels());
}

TEST_F(ControlFunctionFunctionalitiesTest, AnswersEveryDestinationSpecificRequester)
{
	// More than one frame of content, so a destination-specific request is answered with RTS/CTS to its requester
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::UniversalTerminalWorkingSet, 4, true);
	cfFunctionalitiesUnderTest->set_functionality_is_supported(ControlFunctionFunctionalities::Functionalities::TaskControllerBasicClient, 4, true);
	std::vector<std::uint8_t> content;
	cfFunctionalitiesUnderTest->test_wrapper_get_message_content(content);
	ASSERT_GT(content.size(), CAN_DATA_LENGTH);

	VirtualCANPlugin requesterPlugin;
	requesterPlugin.open();
	auto firstRequester = test_helpers::force_claim_partnered_control_function(0x12, 0);
	auto secondRequester = test_helpers::force_claim_partnered_control_function(0x13, 0);
	time_source.update_for_ms(50);

	CANMessageFrame testFrame = {};
	while (!requesterPlugin.get_queue_empty())
	{
		requesterPlugin.read_frame(testFrame);
	}

	// Both requests arrive before the first one is answered
	for (const auto &requester : { firstRequester, secondRequester })
	{
		testFrame = {};
		testFrame.identifier = test_helpers::create_ext_can_id(6, 0xEA00, internalECU, requester);
		testFrame.data[0] = 0x8E;
		testFrame.data[1] = 0xFC;
		testFrame.data[2] = 0x00;
		testFrame.dataLength = 3;
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(testFrame);
	}
	CANNetworkManager::CANNetwork.update();
	cfFunctionalitiesUnderTest->update();
	for (std::uint8_t i = 0; i < 3; i++)
	{
		CANNetworkManager::CANNetwork.update();
		CANHardwareInterface::update();
		time_source.update_for_ms(5);
	}

	bool firstGotRequestToSend = false;
	bool secondGotRequestToSend = false;
	while (requesterPlugin.read_frame(testFrame))
	{
		const std::uint32_t pgn = (testFrame.identifier >> 8) & 0x3FF00;
		const std::uint8_t destination = (testFrame.identifier >> 8) & 0xFF;
		if ((0xEC00 == pgn) && (0x10 == testFrame.data[0]) && (0x8E == testFrame.data[5]) && (0xFC == testFrame.data[6]))
		{
			firstGotRequestToSend = firstGotRequestToSend || (firstRequester->get_address() == destination);
			secondGotRequestToSend = secondGotRequestToSend || (secondRequester->get_address() == destination);
		}
	}
	EXPECT_TRUE(firstGotRequestToSend);
	EXPECT_TRUE(secondGotRequestToSend);
}
