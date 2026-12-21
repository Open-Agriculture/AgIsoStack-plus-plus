//================================================================================================
/// @file vt_server_graphics_context_tests.cpp
///
/// @brief Unit tests for the Graphics Context command of the VirtualTerminalServer class.
/// @author Open-Agriculture
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include <gtest/gtest.h>

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_general_parameter_group_numbers.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/isobus_virtual_terminal_server.hpp"

#include "helpers/control_function_helpers.hpp"
#include "helpers/messaging_helpers.hpp"
#include "helpers/test_fixture.hpp"

using namespace isobus;

namespace
{
	/// @brief A VT server that keeps nothing, with a settable version and graphic mode
	class GraphicsContextTestVTServer : public VirtualTerminalServer
	{
	public:
		explicit GraphicsContextTestVTServer(std::shared_ptr<InternalControlFunction> controlFunctionToUse) :
		  VirtualTerminalServer(controlFunctionToUse)
		{
		}

		bool get_is_enough_memory(std::uint32_t) const override
		{
			return true;
		}

		VTVersion get_version() const override
		{
			return version;
		}

		GraphicMode get_graphic_mode() const override
		{
			return graphicMode;
		}

		std::uint8_t get_number_of_navigation_soft_keys() const override
		{
			return 0;
		}

		std::uint8_t get_soft_key_descriptor_x_pixel_width() const override
		{
			return 0;
		}

		std::uint8_t get_soft_key_descriptor_y_pixel_height() const override
		{
			return 0;
		}

		std::uint8_t get_number_of_possible_virtual_soft_keys_in_soft_key_mask() const override
		{
			return 0;
		}

		std::uint8_t get_number_of_physical_soft_keys() const override
		{
			return 0;
		}

		std::uint16_t get_data_mask_area_size_x_pixels() const override
		{
			return 480;
		}

		std::uint16_t get_data_mask_area_size_y_pixels() const override
		{
			return 480;
		}

		void suspend_working_set(std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, std::uint8_t, std::uint16_t, std::uint16_t, std::uint8_t) override
		{
		}

		SupportedWideCharsErrorCode get_supported_wide_chars(std::uint8_t, std::uint16_t, std::uint16_t, std::uint8_t &numberOfRanges, std::vector<std::uint8_t> &wideCharRangeArray) override
		{
			numberOfRanges = 0;
			wideCharRangeArray.clear();
			return SupportedWideCharsErrorCode::AnyOtherError;
		}

		std::vector<std::array<std::uint8_t, 7>> get_versions(NAME) override
		{
			return {};
		}

		std::vector<std::array<std::uint8_t, 32>> get_extended_versions(NAME) override
		{
			return {};
		}

		std::vector<std::uint8_t> get_supported_objects() const override
		{
			return {};
		}

		std::vector<std::uint8_t> load_version(const std::vector<std::uint8_t> &, NAME) override
		{
			return {};
		}

		bool save_version(const std::vector<std::uint8_t> &, const std::vector<std::uint8_t> &, NAME) override
		{
			return false;
		}

		bool delete_version(const std::vector<std::uint8_t> &, NAME) override
		{
			return false;
		}

		bool delete_all_versions(std::uint8_t, NAME) override
		{
			return false;
		}

		bool delete_object_pool(NAME) override
		{
			return true;
		}

		void handle_unexpected_working_set_shutdown(std::shared_ptr<VirtualTerminalServerManagedWorkingSet>, UnexpectedShutdownReason) override
		{
		}

		std::uint16_t abort_input(std::shared_ptr<VirtualTerminalServerManagedWorkingSet>) override
		{
			return NULL_OBJECT_ID;
		}

		void run_update()
		{
			update();
		}

		using VirtualTerminalServer::managedWorkingSetList;
		using VirtualTerminalServer::process_rx_messages;

		VTVersion version = VTVersion::Version4;
		GraphicMode graphicMode = GraphicMode::TwoHundredFiftySixColour;
	};

	constexpr std::uint8_t GC_COMMAND = 0xB8;
	constexpr std::uint16_t GRAPHICS_CONTEXT_ID = 0x24;
	constexpr std::uint16_t RECTANGLE_ID = 0x31;
	constexpr std::uint16_t LINE_ATTRIBUTES_ID = 0x40;
	constexpr std::uint16_t FILL_ATTRIBUTES_ID = 0x41;
	constexpr std::uint16_t FONT_ATTRIBUTES_ID = 0x42;
	constexpr std::uint16_t COLOUR_PICTURE_ID = 0x50;
	constexpr std::uint16_t MACRO_ID = 0x60;

	/// @brief The Object Pool Transfer message with a selectable Working Set and:
	/// - Graphics Context 0x24: viewport 50x50 at 5,5, canvas 100x100, zoom 1.0, cursor 0,0, background 10, 4 bit colour, no attribute objects
	/// - Container 0x30 (10x10) holding the Graphics Context
	/// - Output Rectangle 0x31 (20x10) with Line Attributes 0x40
	/// - Line Attributes 0x40, Fill Attributes 0x41, Font Attributes 0x42 (8x12)
	/// - Picture Graphic 0x50 (8 bit colour, 2x2) and Picture Graphic 0x51 (monochrome, 8x1)
	/// - Macro 0x60: Set Graphics Cursor to 7,9, then Draw Polygon with the points 3,4 and 0,0
	const std::vector<std::uint8_t> GRAPHICS_CONTEXT_OBJECT_POOL = { 0x11, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE8, 0x03, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x1B, 0xFF, 0xFF, 0x24, 0x00, 0x24, 0x32, 0x00, 0x32, 0x00, 0x05, 0x00, 0x05, 0x00, 0x64, 0x00, 0x64, 0x00, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0A, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x01, 0x00, 0x00, 0x30, 0x00, 0x03, 0x0A, 0x00, 0x0A, 0x00, 0x00, 0x01, 0x00, 0x24, 0x00, 0x00, 0x00, 0x00, 0x00, 0x31, 0x00, 0x0E, 0x40, 0x00, 0x14, 0x00, 0x0A, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x40, 0x00, 0x18, 0x01, 0x01, 0xFF, 0xFF, 0x00, 0x41, 0x00, 0x19, 0x01, 0x02, 0xFF, 0xFF, 0x00, 0x42, 0x00, 0x17, 0x01, 0x02, 0x00, 0x00, 0x00, 0x50, 0x00, 0x14, 0x02, 0x00, 0x02, 0x00, 0x02, 0x00, 0x02, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02, 0x03, 0x04, 0x51, 0x00, 0x14, 0x08, 0x00, 0x08, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x60, 0x00, 0x1C, 0x15, 0x00, GC_COMMAND, 0x24, 0x00, 0x00, 0x07, 0x00, 0x09, 0x00, GC_COMMAND, 0x24, 0x00, 0x0C, 0x02, 0x03, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00 };
} // namespace

class VirtualTerminalServerGraphicsContextTest : public AgIsoStackTestFixture
{
protected:
	void SetUp() override
	{
		AgIsoStackTestFixture::SetUp();
		testPlugin.open();

		CANHardwareInterface::set_number_of_can_channels(1);
		CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<VirtualCANPlugin>());
		CANHardwareInterface::start(false);

		internalECU = test_helpers::claim_internal_control_function(0x26, 0, time_source);
		client = test_helpers::force_claim_partnered_control_function(0x81, 0);
		server.reset(new GraphicsContextTestVTServer(internalECU));
		server->initialize();
		server->get_on_graphics_context_draw_event_dispatcher().add_listener([this](const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &, const std::shared_ptr<GraphicsContext> &graphicsContext, const VirtualTerminalServer::GraphicsContextDrawOperation &operation) {
			drawnOn.push_back(graphicsContext);
			operations.push_back(operation);
		});
		server->get_on_repaint_event_dispatcher().add_listener([this](const std::shared_ptr<VirtualTerminalServerManagedWorkingSet> &) { repaints++; });
		testPlugin.clear_queue();
	}

	void TearDown() override
	{
		CANHardwareInterface::stop();
		server->join_parsing_threads();
		server.reset();
		AgIsoStackTestFixture::TearDown();
	}

	void receive_frame(std::initializer_list<std::uint8_t> data)
	{
		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(7,
		                                                                                                   static_cast<std::uint32_t>(CANLibParameterGroupNumber::ECUtoVirtualTerminal),
		                                                                                                   internalECU,
		                                                                                                   client,
		                                                                                                   data));
		CANNetworkManager::CANNetwork.update();
		server->process_rx_messages();
	}

	void receive_tp(const std::vector<std::uint8_t> &payload)
	{
		const auto size = static_cast<std::uint16_t>(payload.size());
		const auto numberOfPackets = static_cast<std::uint8_t>((size + 6) / 7);

		CANNetworkManager::CANNetwork.process_receive_can_message_frame(test_helpers::create_message_frame(7,
		                                                                                                   static_cast<std::uint32_t>(CANLibParameterGroupNumber::TransportProtocolConnectionManagement),
		                                                                                                   internalECU,
		                                                                                                   client,
		                                                                                                   { 0x10, static_cast<std::uint8_t>(size & 0xFF), static_cast<std::uint8_t>(size >> 8), numberOfPackets, 0xFF, 0x00, 0xE7, 0x00 }));
		CANNetworkManager::CANNetwork.update();

		for (std::uint8_t packet = 0; packet < numberOfPackets; packet++)
		{
			auto frame = test_helpers::create_message_frame(7,
			                                                static_cast<std::uint32_t>(CANLibParameterGroupNumber::TransportProtocolDataTransfer),
			                                                internalECU,
			                                                client,
			                                                { static_cast<std::uint8_t>(packet + 1), 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
			for (std::size_t i = 0; (i < 7) && ((packet * 7U + i) < size); i++)
			{
				frame.data[i + 1] = payload[packet * 7U + i];
			}
			CANNetworkManager::CANNetwork.process_receive_can_message_frame(frame);
			CANNetworkManager::CANNetwork.update();
		}
		server->process_rx_messages();
	}

	/// @brief Runs update() a few times and returns the first VT to ECU frame with the function code
	bool poll_for_response(std::uint8_t function, CANMessageFrame &response)
	{
		bool found = false;

		for (std::uint_fast8_t attempt = 0; (attempt < 50) && (!found); attempt++)
		{
			server->run_update();
			time_source.update_for_ms(5);

			while ((!found) && testPlugin.read_frame(response, 10))
			{
				found = (0xE6 == static_cast<std::uint8_t>(response.identifier >> 16)) && (function == response.data[0]);
			}
		}
		return found;
	}

	/// @brief Connects the client and uploads GRAPHICS_CONTEXT_OBJECT_POOL, returns true when it was accepted
	bool upload_pool()
	{
		CANMessageFrame response = {};

		receive_frame({ 0xFF, 0x01, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		receive_tp(GRAPHICS_CONTEXT_OBJECT_POOL);
		receive_frame({ 0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
		const bool accepted = poll_for_response(0x12, response) && (0x00 == response.data[1]);
		testPlugin.clear_queue();
		repaints = 0;
		return accepted;
	}

	/// @brief Sends a single frame Graphics Context command and returns the error code byte of the response, or -1 without a response
	int send_command(std::initializer_list<std::uint8_t> command)
	{
		CANMessageFrame response = {};

		receive_frame(command);
		return poll_for_response(GC_COMMAND, response) ? check_response(command.begin()[1], command.begin()[2], command.begin()[3], response) : -1;
	}

	/// @brief Sends a Graphics Context command through the transport protocol and returns the error code byte of the response, or -1 without a response
	int send_tp_command(const std::vector<std::uint8_t> &command)
	{
		CANMessageFrame response = {};

		receive_tp(command);
		return poll_for_response(GC_COMMAND, response) ? check_response(command[1], command[2], command[3], response) : -1;
	}

	/// @brief Checks the response layout of ISO 11783-6 F.57 and returns its error code byte
	static int check_response(std::uint8_t objectIDLow, std::uint8_t objectIDHigh, std::uint8_t subCommand, const CANMessageFrame &response)
	{
		EXPECT_EQ(8U, response.dataLength);
		EXPECT_EQ(GC_COMMAND, response.data[0]);
		EXPECT_EQ(objectIDLow, response.data[1]);
		EXPECT_EQ(objectIDHigh, response.data[2]);
		EXPECT_EQ(subCommand, response.data[3]);
		EXPECT_EQ(0xFF, response.data[5]);
		EXPECT_EQ(0xFF, response.data[6]);
		EXPECT_EQ(0xFF, response.data[7]);
		return response.data[4];
	}

	std::shared_ptr<GraphicsContext> graphics_context() const
	{
		return std::static_pointer_cast<GraphicsContext>(server->managedWorkingSetList.front()->get_object_by_id(GRAPHICS_CONTEXT_ID));
	}

	void expect_cursor(std::int16_t x, std::int16_t y) const
	{
		EXPECT_EQ(x, graphics_context()->get_graphics_cursor_x());
		EXPECT_EQ(y, graphics_context()->get_graphics_cursor_y());
	}

	VirtualCANPlugin testPlugin;
	std::shared_ptr<InternalControlFunction> internalECU;
	std::shared_ptr<PartneredControlFunction> client;
	std::unique_ptr<GraphicsContextTestVTServer> server;
	std::vector<std::shared_ptr<GraphicsContext>> drawnOn;
	std::vector<VirtualTerminalServer::GraphicsContextDrawOperation> operations;
	std::uint32_t repaints = 0;
};

TEST_F(VirtualTerminalServerGraphicsContextTest, ObjectThatIsNoGraphicsContextIsAnsweredWithBit0)
{
	ASSERT_TRUE(upload_pool());

	EXPECT_EQ(0x01, send_command({ GC_COMMAND, 0xD0, 0x07, 0x00, 0x01, 0x00, 0x01, 0x00 }));
	EXPECT_EQ(0x01, send_command({ GC_COMMAND, 0x31, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00 }));
	EXPECT_EQ(0x01, send_command({ GC_COMMAND, 0x31, 0x00, 0x15, 0xFF, 0xFF, 0xFF, 0xFF }));
	expect_cursor(0, 0);
	EXPECT_TRUE(operations.empty());
}

TEST_F(VirtualTerminalServerGraphicsContextTest, UnknownSubCommandIsAnsweredWithBit1)
{
	ASSERT_TRUE(upload_pool());

	EXPECT_EQ(0x02, send_command({ GC_COMMAND, 0x24, 0x00, 0x15, 0xFF, 0xFF, 0xFF, 0xFF }));
	EXPECT_EQ(0x02, send_command({ GC_COMMAND, 0x24, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	EXPECT_TRUE(operations.empty());
}

TEST_F(VirtualTerminalServerGraphicsContextTest, VersionThreeVTDoesNotAnswer)
{
	ASSERT_TRUE(upload_pool());
	server->version = VirtualTerminalBase::VTVersion::Version3;

	EXPECT_EQ(-1, send_command({ GC_COMMAND, 0x24, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00 }));
	expect_cursor(0, 0);
}

TEST_F(VirtualTerminalServerGraphicsContextTest, SetAndMoveGraphicsCursor)
{
	ASSERT_TRUE(upload_pool());

	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x00, 0x0A, 0x00, 0xFB, 0xFF }));
	expect_cursor(10, -5);
	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x01, 0x05, 0x00, 0x05, 0x00 }));
	expect_cursor(15, 0);
	// 15 + 32767 does not fit the signed 16 bit cursor
	EXPECT_EQ(0x08, send_command({ GC_COMMAND, 0x24, 0x00, 0x01, 0xFF, 0x7F, 0x00, 0x00 }));
	expect_cursor(15, 0);
	EXPECT_TRUE(operations.empty());
	EXPECT_EQ(0U, repaints);
}

TEST_F(VirtualTerminalServerGraphicsContextTest, SetColoursWithinTheColourDepth)
{
	ASSERT_TRUE(upload_pool());

	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x02, 0xC8, 0xFF, 0xFF, 0xFF }));
	EXPECT_EQ(200, graphics_context()->get_foreground_colour());
	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x03, 0x03, 0xFF, 0xFF, 0xFF }));
	EXPECT_EQ(3, graphics_context()->get_background_color());

	server->graphicMode = VirtualTerminalBase::GraphicMode::SixteenColour;
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x02, 0x10, 0xFF, 0xFF, 0xFF }));
	EXPECT_EQ(200, graphics_context()->get_foreground_colour());
	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x02, 0x0F, 0xFF, 0xFF, 0xFF }));
	EXPECT_EQ(15, graphics_context()->get_foreground_colour());

	server->graphicMode = VirtualTerminalBase::GraphicMode::Monochrome;
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x03, 0x02, 0xFF, 0xFF, 0xFF }));
	EXPECT_EQ(3, graphics_context()->get_background_color());
	expect_cursor(0, 0);
}

TEST_F(VirtualTerminalServerGraphicsContextTest, SetAttributeObjectsOfTheRightTypeOrNull)
{
	ASSERT_TRUE(upload_pool());

	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x04, 0x40, 0x00, 0xFF, 0xFF }));
	EXPECT_EQ(LINE_ATTRIBUTES_ID, graphics_context()->get_line_attributes());
	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x05, 0x41, 0x00, 0xFF, 0xFF }));
	EXPECT_EQ(FILL_ATTRIBUTES_ID, graphics_context()->get_fill_attributes());
	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x06, 0x42, 0x00, 0xFF, 0xFF }));
	EXPECT_EQ(FONT_ATTRIBUTES_ID, graphics_context()->get_font_attributes());

	// Wrong types and unknown objects keep the old reference
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x04, 0x41, 0x00, 0xFF, 0xFF }));
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x05, 0x42, 0x00, 0xFF, 0xFF }));
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x06, 0xD0, 0x07, 0xFF, 0xFF }));
	EXPECT_EQ(LINE_ATTRIBUTES_ID, graphics_context()->get_line_attributes());
	EXPECT_EQ(FILL_ATTRIBUTES_ID, graphics_context()->get_fill_attributes());
	EXPECT_EQ(FONT_ATTRIBUTES_ID, graphics_context()->get_font_attributes());

	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x04, 0xFF, 0xFF, 0xFF, 0xFF }));
	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x05, 0xFF, 0xFF, 0xFF, 0xFF }));
	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x06, 0xFF, 0xFF, 0xFF, 0xFF }));
	EXPECT_EQ(NULL_OBJECT_ID, graphics_context()->get_line_attributes());
	EXPECT_EQ(NULL_OBJECT_ID, graphics_context()->get_fill_attributes());
	EXPECT_EQ(NULL_OBJECT_ID, graphics_context()->get_font_attributes());
	EXPECT_TRUE(operations.empty());
}

TEST_F(VirtualTerminalServerGraphicsContextTest, RectanglesMoveTheCursorToTheirBottomRightPixel)
{
	ASSERT_TRUE(upload_pool());
	ASSERT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x00, 0x02, 0x00, 0x03, 0x00 }));

	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x0A, 0x14, 0x00, 0x0A, 0x00 }));
	expect_cursor(21, 12);
	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x07, 0x02, 0x00, 0x03, 0x00 }));
	expect_cursor(22, 14);
	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x0B, 0x00, 0x00, 0x00, 0x00 }));
	expect_cursor(22, 14);

	ASSERT_EQ(3U, operations.size());
	EXPECT_EQ(graphics_context(), drawnOn.at(0));
	EXPECT_EQ(VirtualTerminalBase::GraphicsContextSubCommandID::DrawRectangle, operations[0].subCommand);
	EXPECT_EQ(2, operations[0].cursorBefore.x);
	EXPECT_EQ(3, operations[0].cursorBefore.y);
	EXPECT_EQ(21, operations[0].cursorAfter.x);
	EXPECT_EQ(12, operations[0].cursorAfter.y);
	EXPECT_EQ(20, operations[0].width);
	EXPECT_EQ(10, operations[0].height);
	EXPECT_EQ(VirtualTerminalBase::GraphicsContextSubCommandID::EraseRectangle, operations[1].subCommand);
	EXPECT_EQ(2, operations[1].width);
	EXPECT_EQ(3, operations[1].height);
	EXPECT_EQ(VirtualTerminalBase::GraphicsContextSubCommandID::DrawClosedEllipse, operations[2].subCommand);
	EXPECT_EQ(0, operations[2].width);
	EXPECT_EQ(3U, repaints);

	// A rectangle whose last pixel is outside the signed 16 bit range is refused and not drawn
	ASSERT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x00, 0xFF, 0x7F, 0x00, 0x00 }));
	EXPECT_EQ(0x08, send_command({ GC_COMMAND, 0x24, 0x00, 0x0A, 0x02, 0x00, 0x01, 0x00 }));
	expect_cursor(32767, 0);
	EXPECT_EQ(3U, operations.size());
}

TEST_F(VirtualTerminalServerGraphicsContextTest, PointAndLineMoveTheCursorByTheirOffset)
{
	ASSERT_TRUE(upload_pool());
	ASSERT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x00, 0x0A, 0x00, 0x0A, 0x00 }));

	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x08, 0xFE, 0xFF, 0x03, 0x00 }));
	expect_cursor(8, 13);
	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x09, 0x14, 0x00, 0xF6, 0xFF }));
	expect_cursor(28, 3);

	ASSERT_EQ(2U, operations.size());
	EXPECT_EQ(VirtualTerminalBase::GraphicsContextSubCommandID::DrawPoint, operations[0].subCommand);
	EXPECT_EQ(8, operations[0].cursorAfter.x);
	EXPECT_EQ(13, operations[0].cursorAfter.y);
	EXPECT_EQ(VirtualTerminalBase::GraphicsContextSubCommandID::DrawLine, operations[1].subCommand);
	EXPECT_EQ(8, operations[1].cursorBefore.x);
	EXPECT_EQ(13, operations[1].cursorBefore.y);
	EXPECT_EQ(28, operations[1].cursorAfter.x);
	EXPECT_EQ(3, operations[1].cursorAfter.y);
}

TEST_F(VirtualTerminalServerGraphicsContextTest, PolygonPointsAreOffsetsToTheStartCursor)
{
	ASSERT_TRUE(upload_pool());
	ASSERT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x00, 0x0A, 0x00, 0x0A, 0x00 }));

	EXPECT_EQ(0x00, send_tp_command({ GC_COMMAND, 0x24, 0x00, 0x0C, 0x03, 0x05, 0x00, 0x00, 0x00, 0x05, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00 }));
	expect_cursor(10, 10);
	// An open polygon ends at its last point
	EXPECT_EQ(0x00, send_tp_command({ GC_COMMAND, 0x24, 0x00, 0x0C, 0x02, 0x05, 0x00, 0x00, 0x00, 0x05, 0x00, 0x05, 0x00 }));
	expect_cursor(15, 15);
	// Three points announced, one sent
	EXPECT_EQ(0x04, send_tp_command({ GC_COMMAND, 0x24, 0x00, 0x0C, 0x03, 0x05, 0x00, 0x00, 0x00 }));
	expect_cursor(15, 15);

	ASSERT_EQ(2U, operations.size());
	EXPECT_EQ(VirtualTerminalBase::GraphicsContextSubCommandID::DrawPolygon, operations[0].subCommand);
	ASSERT_EQ(3U, operations[0].points.size());
	EXPECT_EQ(15, operations[0].points[0].x);
	EXPECT_EQ(10, operations[0].points[0].y);
	EXPECT_EQ(15, operations[0].points[1].x);
	EXPECT_EQ(15, operations[0].points[1].y);
	EXPECT_EQ(10, operations[0].points[2].x);
	EXPECT_EQ(10, operations[0].points[2].y);
	EXPECT_TRUE(operations[0].polygonClosed);
	EXPECT_FALSE(operations[1].polygonClosed);
	EXPECT_EQ(2U, operations[1].points.size());
}

TEST_F(VirtualTerminalServerGraphicsContextTest, TextNeedsAFontAndMovesTheCursorOverItsExtent)
{
	ASSERT_TRUE(upload_pool());
	ASSERT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x00, 0x04, 0x00, 0x06, 0x00 }));

	// Without a Font Attributes object the text cannot be drawn
	EXPECT_EQ(0x08, send_command({ GC_COMMAND, 0x24, 0x00, 0x0D, 0x00, 0x02, 'A', 'B' }));
	expect_cursor(4, 6);

	ASSERT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x06, 0x42, 0x00, 0xFF, 0xFF }));
	// Two 8x12 characters
	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x0D, 0x00, 0x02, 'A', 'B' }));
	expect_cursor(19, 17);
	// A transparency byte other than 0 or 1, and fewer bytes than announced
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x0D, 0x02, 0x02, 'A', 'B' }));
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x0D, 0x01, 0x03, 'A', 'B' }));
	expect_cursor(19, 17);
	// A transparent WideString of three characters
	EXPECT_EQ(0x00, send_tp_command({ GC_COMMAND, 0x24, 0x00, 0x0D, 0x01, 0x08, 0xFF, 0xFE, 'x', 0x00, 'y', 0x00, 'z', 0x00 }));
	expect_cursor(42, 28);

	ASSERT_EQ(2U, operations.size());
	EXPECT_EQ(VirtualTerminalBase::GraphicsContextSubCommandID::DrawText, operations[0].subCommand);
	EXPECT_FALSE(operations[0].transparent);
	EXPECT_EQ("AB", operations[0].text);
	EXPECT_EQ(16, operations[0].width);
	EXPECT_EQ(12, operations[0].height);
	EXPECT_EQ(4, operations[0].cursorBefore.x);
	EXPECT_EQ(6, operations[0].cursorBefore.y);
	EXPECT_TRUE(operations[1].transparent);
	EXPECT_EQ(8U, operations[1].text.size());
	EXPECT_EQ(24, operations[1].width);
}

TEST_F(VirtualTerminalServerGraphicsContextTest, ViewportCommandsChangeTheObjectAndRepaint)
{
	ASSERT_TRUE(upload_pool());

	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x0E, 0xFD, 0xFF, 0x04, 0x00 }));
	EXPECT_EQ(-3, graphics_context()->get_viewport_x());
	EXPECT_EQ(4, graphics_context()->get_viewport_y());
	// Zoom 2.0
	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x40 }));
	EXPECT_FLOAT_EQ(2.0f, graphics_context()->get_viewport_zoom());
	// Zoom 33.0 is out of range
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x0F, 0x00, 0x00, 0x04, 0x42 }));
	EXPECT_FLOAT_EQ(2.0f, graphics_context()->get_viewport_zoom());
	// Pan to 1,2 and zoom 0.5
	EXPECT_EQ(0x00, send_tp_command({ GC_COMMAND, 0x24, 0x00, 0x10, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x3F }));
	EXPECT_EQ(1, graphics_context()->get_viewport_x());
	EXPECT_EQ(2, graphics_context()->get_viewport_y());
	EXPECT_FLOAT_EQ(0.5f, graphics_context()->get_viewport_zoom());
	// Pan and zoom with a zoom out of range changes nothing
	EXPECT_EQ(0x04, send_tp_command({ GC_COMMAND, 0x24, 0x00, 0x10, 0x07, 0x00, 0x07, 0x00, 0x00, 0x00, 0x04, 0xC2 }));
	EXPECT_EQ(1, graphics_context()->get_viewport_x());
	EXPECT_FLOAT_EQ(0.5f, graphics_context()->get_viewport_zoom());

	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x11, 0x3C, 0x00, 0x46, 0x00 }));
	EXPECT_EQ(60, graphics_context()->get_width());
	EXPECT_EQ(70, graphics_context()->get_height());
	EXPECT_EQ(100, graphics_context()->get_canvas_width());
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x11, 0x00, 0x80, 0x46, 0x00 }));
	EXPECT_EQ(60, graphics_context()->get_width());

	EXPECT_EQ(4U, repaints);
	EXPECT_TRUE(operations.empty());
	expect_cursor(0, 0);
}

TEST_F(VirtualTerminalServerGraphicsContextTest, DrawVTObjectRefusesTheGraphicsContextItselfAndItsParents)
{
	ASSERT_TRUE(upload_pool());
	ASSERT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00 }));

	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x12, 0x31, 0x00, 0xFF, 0xFF }));
	expect_cursor(20, 10);
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x12, 0x24, 0x00, 0xFF, 0xFF }));
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x12, 0x30, 0x00, 0xFF, 0xFF }));
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x12, 0x42, 0x00, 0xFF, 0xFF }));
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x12, 0xFF, 0xFF, 0xFF, 0xFF }));
	expect_cursor(20, 10);

	ASSERT_EQ(1U, operations.size());
	EXPECT_EQ(VirtualTerminalBase::GraphicsContextSubCommandID::DrawVTObject, operations[0].subCommand);
	EXPECT_EQ(RECTANGLE_ID, operations[0].objectID);
	EXPECT_EQ(1, operations[0].cursorBefore.x);
	EXPECT_EQ(1, operations[0].cursorBefore.y);
}

TEST_F(VirtualTerminalServerGraphicsContextTest, CopyToPictureGraphicNeedsEnoughColours)
{
	ASSERT_TRUE(upload_pool());

	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x13, 0x50, 0x00, 0xFF, 0xFF }));
	EXPECT_EQ(0x00, send_command({ GC_COMMAND, 0x24, 0x00, 0x14, 0x50, 0x00, 0xFF, 0xFF }));
	// The monochrome picture has fewer colours than the 4 bit Graphics Context
	EXPECT_EQ(0x08, send_command({ GC_COMMAND, 0x24, 0x00, 0x13, 0x51, 0x00, 0xFF, 0xFF }));
	EXPECT_EQ(0x04, send_command({ GC_COMMAND, 0x24, 0x00, 0x14, 0x31, 0x00, 0xFF, 0xFF }));

	ASSERT_EQ(2U, operations.size());
	EXPECT_EQ(VirtualTerminalBase::GraphicsContextSubCommandID::CopyCanvasToPictureGraphic, operations[0].subCommand);
	EXPECT_EQ(COLOUR_PICTURE_ID, operations[0].objectID);
	EXPECT_EQ(VirtualTerminalBase::GraphicsContextSubCommandID::CopyViewportToPictureGraphic, operations[1].subCommand);
	EXPECT_EQ(COLOUR_PICTURE_ID, operations[1].objectID);
	expect_cursor(0, 0);
}

TEST_F(VirtualTerminalServerGraphicsContextTest, MacroRunsGraphicsContextCommandsWithoutResponses)
{
	ASSERT_TRUE(upload_pool());
	CANMessageFrame response = {};

	receive_frame({ 0xBE, static_cast<std::uint8_t>(MACRO_ID), 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF });
	ASSERT_TRUE(poll_for_response(0xBE, response));
	EXPECT_EQ(0x00, response.data[2]);
	testPlugin.clear_queue();
	EXPECT_FALSE(poll_for_response(GC_COMMAND, response));

	// Set Graphics Cursor 7,9 then a closed polygon through 10,13 back to 7,9
	expect_cursor(7, 9);
	ASSERT_EQ(1U, operations.size());
	EXPECT_EQ(VirtualTerminalBase::GraphicsContextSubCommandID::DrawPolygon, operations[0].subCommand);
	ASSERT_EQ(2U, operations[0].points.size());
	EXPECT_EQ(10, operations[0].points[0].x);
	EXPECT_EQ(13, operations[0].points[0].y);
	EXPECT_TRUE(operations[0].polygonClosed);
}
