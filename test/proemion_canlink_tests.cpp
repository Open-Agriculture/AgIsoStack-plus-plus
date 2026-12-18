//================================================================================================
/// @file proemion_canlink_tests.cpp
///
/// @brief Unit tests for the connection handling of the Proemion CANlink driver, against a
/// device that a local TCP server pretends to be
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include <gtest/gtest.h>

#include "isobus/hardware_integration/proemion_canlink_interface.hpp"

#include <atomic>
#include <chrono>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

using namespace isobus;

namespace
{
#ifdef _WIN32
	using TestSocket = SOCKET;
	const TestSocket NO_SOCKET = INVALID_SOCKET;

	void close_test_socket(TestSocket socketHandle)
	{
		closesocket(socketHandle);
	}

	int poll_test_socket(pollfd *descriptor, int timeoutMs)
	{
		return WSAPoll(descriptor, 1, timeoutMs);
	}
#else
	using TestSocket = int;
	const TestSocket NO_SOCKET = -1;

	void close_test_socket(TestSocket socketHandle)
	{
		::close(socketHandle);
	}

	int poll_test_socket(pollfd *descriptor, int timeoutMs)
	{
		return poll(descriptor, 1, timeoutMs);
	}
#endif

	/// A CANlink on 127.0.0.1 that answers every bitrate request with 250 kbit/s
	class FakeCANlink
	{
	public:
		FakeCANlink()
		{
#ifdef _WIN32
			WSADATA wsaData;
			WSAStartup(MAKEWORD(2, 2), &wsaData);
#endif
			listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
			sockaddr_in address = {};
			address.sin_family = AF_INET;
			address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
			address.sin_port = 0; // Any free port
			bind(listener, reinterpret_cast<sockaddr *>(&address), sizeof(address));
			listen(listener, 1);

			socklen_t addressLength = sizeof(address);
			getsockname(listener, reinterpret_cast<sockaddr *>(&address), &addressLength);
			port = ntohs(address.sin_port);

			worker = std::thread([this]() { run(); });
		}

		~FakeCANlink()
		{
			stopping = true;
			worker.join();
			close_test_socket(listener);
#ifdef _WIN32
			WSACleanup();
#endif
		}

		std::string get_interface() const
		{
			return "127.0.0.1:" + std::to_string(port);
		}

		/// Closes the connection the driver has, like a device that loses its WiFi
		void drop_connection()
		{
			dropRequested = true;
		}

		/// While false, a new connection is closed straight away, like a device that is still starting
		void set_answering(bool answer)
		{
			answering = answer;
		}

		std::uint16_t port = 0;
		std::atomic<int> connectionsAccepted{ 0 };

	private:
		void run()
		{
			TestSocket client = NO_SOCKET;
			std::vector<std::uint8_t> received;

			while (!stopping)
			{
				if (NO_SOCKET == client)
				{
					pollfd descriptor = {};
					descriptor.fd = listener;
					descriptor.events = POLLIN;
					if (poll_test_socket(&descriptor, 20) > 0)
					{
						client = accept(listener, nullptr, nullptr);
						received.clear();
						if (!answering)
						{
							close_test_socket(client);
							client = NO_SOCKET;
							continue;
						}
						connectionsAccepted++;
					}
					continue;
				}

				if (dropRequested)
				{
					dropRequested = false;
					close_test_socket(client);
					client = NO_SOCKET;
					continue;
				}

				pollfd descriptor = {};
				descriptor.fd = client;
				descriptor.events = POLLIN;
				if (poll_test_socket(&descriptor, 20) <= 0)
				{
					continue;
				}

				char buffer[256];
				const auto length = recv(client, buffer, sizeof(buffer), 0);
				if (length <= 0)
				{
					close_test_socket(client);
					client = NO_SOCKET;
					continue;
				}
				received.insert(received.end(), buffer, buffer + length);
				answer_bitrate_requests(client, received);
			}

			if (NO_SOCKET != client)
			{
				close_test_socket(client);
			}
		}

		static void answer_bitrate_requests(TestSocket client, std::vector<std::uint8_t> &received)
		{
			// A request to get or set the bitrate is SOF, length, command, [rate,] checksum, EOF
			for (std::size_t i = 0; (i + 2) < received.size(); i++)
			{
				if ((0x43 == received[i]) && ((0x56 == received[i + 2]) || (0x57 == received[i + 2])))
				{
					const std::uint8_t command = received[i + 2];
					const std::uint8_t reply[] = { 0x43, 0x02, command, 0x04, static_cast<std::uint8_t>(0x43 ^ 0x02 ^ command ^ 0x04), 0x0D };
					send(client, reinterpret_cast<const char *>(reply), sizeof(reply), 0);
				}
			}
			received.clear();
		}

		TestSocket listener = NO_SOCKET;
		std::thread worker;
		std::atomic<bool> stopping{ false };
		std::atomic<bool> dropRequested{ false };
		std::atomic<bool> answering{ true };
	};

	/// Calls read_frame() like the receive thread does, until the condition holds or the time runs out
	template<typename Condition>
	bool read_until(ProemionCANLinkInterface &driver, Condition condition, int timeoutMs)
	{
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
		while (std::chrono::steady_clock::now() < deadline)
		{
			CANMessageFrame frame = {};
			driver.read_frame(frame);
			if (condition())
			{
				return true;
			}
		}
		return false;
	}
}

TEST(PROEMION_CANLINK_TESTS, NotValidWhenTheNameDoesNotResolve)
{
	// Names under .invalid never resolve (RFC 6761)
	ProemionCANLinkInterface driver("canlink.invalid");
	driver.open();

	EXPECT_FALSE(driver.get_is_valid());
	EXPECT_NE(std::string::npos, driver.get_last_error().find("Unable to resolve canlink.invalid"));

	// It does not keep trying in the background
	CANMessageFrame frame = {};
	EXPECT_FALSE(driver.read_frame(frame));
	EXPECT_FALSE(driver.get_is_valid());
}

TEST(PROEMION_CANLINK_TESTS, NotValidWhenNothingListensOnThePort)
{
	std::string interfaceName;
	{
		FakeCANlink closedDevice;
		interfaceName = closedDevice.get_interface();
	}

	ProemionCANLinkInterface driver(interfaceName);
	driver.open();

	EXPECT_FALSE(driver.get_is_valid());
	EXPECT_NE(std::string::npos, driver.get_last_error().find("Failed to connect to " + interfaceName));
}

TEST(PROEMION_CANLINK_TESTS, ALostConnectionIsMadeAgainAndItsErrorIsCleared)
{
	FakeCANlink device;
	ProemionCANLinkInterface driver(device.get_interface());
	driver.open();

	ASSERT_TRUE(driver.get_is_valid());
	EXPECT_TRUE(driver.get_last_error().empty());

	// While the lost connection is made again, the driver stays valid and tells why it was lost
	device.drop_connection();
	ASSERT_TRUE(read_until(driver, [&driver]() { return !driver.get_last_error().empty(); }, 2000));
	EXPECT_TRUE(driver.get_is_valid());
	EXPECT_NE(std::string::npos, driver.get_last_error().find("Lost the connection to " + device.get_interface()));

	ASSERT_TRUE(read_until(driver, [&device]() { return device.connectionsAccepted >= 2; }, 5000));
	EXPECT_TRUE(read_until(driver, [&driver]() { return driver.get_last_error().empty(); }, 3000));
	EXPECT_TRUE(driver.get_is_valid());

	driver.close();
	EXPECT_FALSE(driver.get_is_valid());
}

TEST(PROEMION_CANLINK_TESTS, ADeviceThatRestartsIsConnectedAgainWithoutOpeningTheDriverAgain)
{
	FakeCANlink device;
	ProemionCANLinkInterface driver(device.get_interface());
	driver.open();
	ASSERT_TRUE(driver.get_is_valid());

	// The device restarts: the connection is lost, and for a while new connections fail
	device.set_answering(false);
	device.drop_connection();
	ASSERT_TRUE(read_until(driver, [&driver]() { return !driver.get_last_error().empty(); }, 2000));

	// Each failed attempt keeps the driver valid, so the application does not have to stop and start it
	EXPECT_FALSE(read_until(driver, [&driver]() { return !driver.get_is_valid(); }, 2500));
	EXPECT_EQ(1, device.connectionsAccepted);

	device.set_answering(true);
	ASSERT_TRUE(read_until(driver, [&device]() { return device.connectionsAccepted >= 2; }, 5000));
	EXPECT_TRUE(read_until(driver, [&driver]() { return driver.get_last_error().empty(); }, 3000));
	EXPECT_TRUE(driver.get_is_valid());
}
