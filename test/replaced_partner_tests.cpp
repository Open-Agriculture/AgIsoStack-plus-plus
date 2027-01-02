#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <vector>

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/isobus_task_controller_client.hpp"
#include "isobus/isobus/isobus_virtual_terminal_client.hpp"

#include "helpers/control_function_helpers.hpp"
#include "helpers/test_fixture.hpp"

using namespace isobus;

// A server on the bus: it answers requests for address claim, and sends its status message every second
struct TestServer
{
	std::uint8_t address;
	NAME name;
	bool answersRequests;
	bool sendsStatus;
};

template<class Client>
struct ServerTraits;

template<>
struct ServerTraits<VirtualTerminalClient>
{
	static constexpr NAME::Function FUNCTION = NAME::Function::VirtualTerminal;
	static constexpr std::uint32_t STATUS_IDENTIFIER = 0x1CE6FF00;

	static std::shared_ptr<VirtualTerminalClient> create_client(std::shared_ptr<PartneredControlFunction> partner, std::shared_ptr<InternalControlFunction> internalECU)
	{
		return std::make_shared<VirtualTerminalClient>(partner, internalECU);
	}
};

template<>
struct ServerTraits<TaskControllerClient>
{
	static constexpr NAME::Function FUNCTION = NAME::Function::TaskController;
	static constexpr std::uint32_t STATUS_IDENTIFIER = 0x1CCBFF00;

	static std::shared_ptr<TaskControllerClient> create_client(std::shared_ptr<PartneredControlFunction> partner, std::shared_ptr<InternalControlFunction> internalECU)
	{
		return std::make_shared<TaskControllerClient>(partner, internalECU, nullptr);
	}
};

template<class Client>
class ReplacedPartnerTest : public AgIsoStackTestFixture
{
protected:
	void SetUp() override
	{
		AgIsoStackTestFixture::SetUp();
		bus.open();
		CANHardwareInterface::set_number_of_can_channels(1);
		CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
		CANHardwareInterface::start(false);
		internalECU = test_helpers::claim_internal_control_function(0x80, 0, time_source);
		partner = CANNetworkManager::CANNetwork.create_partnered_control_function(
		  0,
		  { NAMEFilter(NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(ServerTraits<Client>::FUNCTION)) });
		client = ServerTraits<Client>::create_client(partner, internalECU);
		client->initialize(false);
		CANNetworkManager::CANNetwork.add_control_function_status_change_callback(record_partner_state);
		partnerStates.clear();

		// The ECU requests address claims itself when it starts, which is not what these tests count
		run_for_seconds(1, {});
		requestCount = 0;
	}

	void TearDown() override
	{
		CANNetworkManager::CANNetwork.remove_control_function_status_change_callback(record_partner_state);
		client->terminate();
		client.reset();
		bus.close();
		partner.reset();
		internalECU.reset();
		AgIsoStackTestFixture::TearDown();
	}

	static void record_partner_state(std::shared_ptr<ControlFunction> controlFunction, ControlFunctionState state)
	{
		if (ControlFunction::Type::Partnered == controlFunction->get_type())
		{
			partnerStates.push_back(state);
		}
	}

	static TestServer create_server(std::uint8_t address, std::uint8_t functionInstance)
	{
		NAME name(0);
		name.set_function_code(static_cast<std::uint8_t>(ServerTraits<Client>::FUNCTION));
		name.set_function_instance(functionInstance);
		name.set_identity_number(1);
		return { address, name, true, true };
	}

	static void receive(std::uint32_t identifier, const std::vector<std::uint8_t> &data)
	{
		CANMessageFrame frame = {};
		frame.channel = 0;
		frame.identifier = identifier;
		frame.isExtendedFrame = true;
		frame.dataLength = static_cast<std::uint8_t>(data.size());
		std::copy(data.begin(), data.end(), frame.data);
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(frame);
	}

	static void claim(const TestServer &server)
	{
		std::vector<std::uint8_t> data;
		for (std::uint8_t i = 0; i < 8; i++)
		{
			data.push_back(static_cast<std::uint8_t>(server.name.get_full_name() >> (8 * i)));
		}
		receive(0x18EEFF00 | server.address, data);
	}

	void run_for_seconds(std::uint32_t seconds, const std::vector<TestServer> &servers)
	{
		for (std::uint32_t i = 0; i < seconds * 10; i++)
		{
			for (const auto &server : servers)
			{
				if (server.sendsStatus && (0 == (i % 10)))
				{
					receive(ServerTraits<Client>::STATUS_IDENTIFIER | server.address, { 0xFE, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00 });
				}
			}
			time_source.simulate_delay_ms(100);
			CANNetworkManager::CANNetwork.update();
			client->update();
			CANHardwareInterface::update();

			CANMessageFrame frame = {};
			while (bus.read_frame(frame, 0))
			{
				if ((0x00EAFF00 == (frame.identifier & 0x00FFFF00)) && (0x00 == frame.data[0]) && (0xEE == frame.data[1]) && (0x00 == frame.data[2]))
				{
					requestCount++;
					for (const auto &server : servers)
					{
						if (server.answersRequests)
						{
							claim(server);
						}
					}
				}
			}
		}
	}

	static std::vector<ControlFunctionState> partnerStates;
	VirtualCANPlugin bus;
	std::shared_ptr<InternalControlFunction> internalECU;
	std::shared_ptr<PartneredControlFunction> partner;
	std::shared_ptr<Client> client;
	std::uint32_t requestCount = 0;
};

template<class Client>
std::vector<ControlFunctionState> ReplacedPartnerTest<Client>::partnerStates;

using Clients = ::testing::Types<VirtualTerminalClient, TaskControllerClient>;
TYPED_TEST_SUITE(ReplacedPartnerTest, Clients, );

TYPED_TEST(ReplacedPartnerTest, AnotherServerReplacesThePartner)
{
	const auto first = this->create_server(0x26, 0);
	const auto second = this->create_server(0x27, 1);
	this->claim(first);
	this->run_for_seconds(10, { first });
	this->claim(second);
	this->run_for_seconds(10, { first, second });
	ASSERT_EQ(first.name, this->partner->get_NAME());
	EXPECT_EQ(0u, this->requestCount); // Both are fine, so there is nothing to ask

	// The first leaves without a word
	this->run_for_seconds(25, { second });
	EXPECT_EQ(second.name, this->partner->get_NAME());
	EXPECT_EQ(0x27, this->partner->get_address());

	// Nothing more to ask once the partner is back
	const auto requestsUntilReplaced = this->requestCount;
	this->run_for_seconds(120, { second });
	EXPECT_EQ(requestsUntilReplaced, this->requestCount);
}

TYPED_TEST(ReplacedPartnerTest, PartnerReturnsWithAnotherNameAtTheSameAddress)
{
	const auto before = this->create_server(0x26, 0);
	const auto after = this->create_server(0x26, 1);
	this->claim(before);
	this->run_for_seconds(10, { before });
	ASSERT_EQ(before.name, this->partner->get_NAME());

	this->run_for_seconds(1, {});
	this->claim(after);
	this->run_for_seconds(15, { after });
	EXPECT_EQ(after.name, this->partner->get_NAME());
	EXPECT_EQ(0x26, this->partner->get_address());
	EXPECT_EQ(1u, this->requestCount);

	// The partner was offline from the moment it lost its address
	const std::vector<ControlFunctionState> expectedStates{ ControlFunctionState::Online, ControlFunctionState::Offline, ControlFunctionState::Online };
	EXPECT_EQ(expectedStates, this->partnerStates);
}

TYPED_TEST(ReplacedPartnerTest, ReplacementWhoseClaimWasMissedIsFound)
{
	const auto first = this->create_server(0x26, 0);
	const auto second = this->create_server(0x27, 1);
	this->claim(first);
	this->run_for_seconds(10, { first });
	ASSERT_EQ(first.name, this->partner->get_NAME());

	// The second claimed its address while we could not hear it
	this->run_for_seconds(25, { second });
	EXPECT_EQ(second.name, this->partner->get_NAME());
	EXPECT_EQ(0x27, this->partner->get_address());
}

TYPED_TEST(ReplacedPartnerTest, ClaimsAreRequestedEveryFiveSecondsOnlyWhileSilent)
{
	const auto server = this->create_server(0x26, 0);
	this->run_for_seconds(60, {});
	EXPECT_GE(this->requestCount, 11u);
	EXPECT_LE(this->requestCount, 12u);

	this->claim(server);
	this->requestCount = 0;
	this->run_for_seconds(60, { server });
	EXPECT_EQ(0u, this->requestCount);
}

TYPED_TEST(ReplacedPartnerTest, SilentPartnerThatAnswersIsKept)
{
	auto silent = this->create_server(0x26, 0);
	silent.sendsStatus = false;
	const auto other = this->create_server(0x27, 1);
	this->claim(silent);
	this->claim(other);
	this->run_for_seconds(60, { silent, other });
	EXPECT_GT(this->requestCount, 0u);
	EXPECT_EQ(silent.name, this->partner->get_NAME());
	EXPECT_EQ(0x26, this->partner->get_address());
}
