//================================================================================================
/// @file candlelight_windows_plugin.cpp
///
/// @copyright 2026 Mauricio. Distributed under the MIT license.
///
/// @brief Windows/WinUSB implementation of the candleLight/gs_usb protocol (see header for the
/// protocol references).
///
/// Wire protocol summary (classic CAN only):
///  - Device is found via SetupAPI using its WinUSB device interface GUID
///    {c15b4308-04d3-11e6-b3ea-6057189e6443}. If WinUSB was installed by hand, Windows can have
///    registered another GUID, so devices with the USB IDs of candleLight are looked up as well.
///  - Setup is a handful of vendor control transfers: tell the device the host's byte order, read
///    back its bit-timing capabilities (clock rate), compute + send a bit-timing table for the
///    requested bitrate, then set the device mode to "start" with hardware timestamps enabled.
///  - Frames flow as 24-byte "host frame" structs over one bulk IN and one bulk OUT endpoint,
///    discovered dynamically rather than hardcoded (endpoint numbers aren't part of the protocol
///    contract, only their direction/type are).
//================================================================================================
#include "isobus/hardware_integration/candlelight_windows_plugin.hpp"
#include "candlelight_bittiming.hpp"
#include "candlelight_device_list.hpp"
#include "candlelight_discovery.hpp"
#include "candlelight_overlapped.hpp"
#include "candlelight_protocol.hpp"

#include "isobus/isobus/can_stack_logger.hpp"

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <cfgmgr32.h>
#include <devpropdef.h>
#include <setupapi.h>
#include <usb100.h>
#include <winusb.h>

#include <cstring>
#include <iomanip>
#include <sstream>

#include <vector>

/// @cond INTERNAL_CANDLELIGHT_TRANSPORT
namespace isobus
{
	// The device interface GUID used by candleLight firmware with WinUSB descriptors.
	static const GUID CANDLE_DEVICE_GUID = { 0xc15b4308, 0x04d3, 0x11e6, { 0xb3, 0xea, 0x60, 0x57, 0x18, 0x9e, 0x64, 0x43 } };

	static constexpr DWORD READ_TIMEOUT_MS = 20;
	static constexpr DWORD WRITE_TIMEOUT_MS = 100;
	static constexpr DWORD CONTROL_TIMEOUT_MS = 1000;

	using detail::BitTiming;
	using detail::BitTimingConst;
	using detail::BM_REQUEST_IN;
	using detail::BM_REQUEST_OUT;
	using detail::BREQ_BITTIMING;
	using detail::BREQ_BT_CONST;
	using detail::BREQ_DEVICE_CONFIG;
	using detail::BREQ_HOST_FORMAT;
	using detail::BREQ_MODE;
	using detail::DeviceConfig;
	using detail::DeviceMode;
	using detail::FEATURE_HW_TIMESTAMP;
	using detail::HOST_FORMAT_LITTLE_ENDIAN;
	using detail::HostConfig;
	using detail::HostFrame;
	using detail::HostFrameKind;
	using detail::ID_FLAG_ERR;
	using detail::MODE_FLAG_HW_TIMESTAMP;
	using detail::MODE_RESET;
	using detail::MODE_START;
	using detail::RX_ECHO_ID;

	/// @brief Returns the device instance ID of a device node, like "USB\VID_1D50&PID_606F\0042003A"
	static std::string get_instance_id(DEVINST deviceNode)
	{
		char instanceId[MAX_DEVICE_ID_LEN + 1] = {};

		if (CR_SUCCESS != CM_Get_Device_IDA(deviceNode, instanceId, MAX_DEVICE_ID_LEN, 0))
		{
			return std::string();
		}
		return instanceId;
	}

	/// @brief Owns a SetupAPI device information set
	class DeviceInfoSet
	{
	public:
		/// @brief Takes over a device information set
		/// @param[in] handle The set, or INVALID_HANDLE_VALUE
		explicit DeviceInfoSet(HDEVINFO handle) :
		  handle(handle)
		{
		}

		/// @brief Destroys the set
		~DeviceInfoSet()
		{
			if (INVALID_HANDLE_VALUE != handle)
			{
				SetupDiDestroyDeviceInfoList(handle);
			}
		}

		DeviceInfoSet(const DeviceInfoSet &) = delete;
		DeviceInfoSet &operator=(const DeviceInfoSet &) = delete;

		const HDEVINFO handle; ///< The set, or INVALID_HANDLE_VALUE
	};

	/// @brief The attached candleLight adapters
	struct AdapterList
	{
		std::vector<detail::DiscoveredAdapter> adapters; ///< The adapters, whose positions are the device indexes
		std::string error; ///< Why Windows could not list the adapters, or empty
		std::vector<std::string> unusable; ///< The adapters that can't be opened, with the reason
	};

	/// @brief Reads the strings of a device registry property
	/// @param[in] infoSet The set that has the device
	/// @param[in] deviceData The device
	/// @param[in] property The property, like SPDRP_SERVICE
	/// @param[out] errorOut The Windows error if the property could not be read; unchanged on success, also if the device doesn't have the property
	/// @returns The strings, or an empty list
	static std::vector<std::string> get_device_property(HDEVINFO infoSet, SP_DEVINFO_DATA &deviceData, DWORD property, DWORD &errorOut)
	{
		DWORD size = 0;
		std::vector<char> buffer;
		BOOL succeeded = SetupDiGetDeviceRegistryPropertyA(infoSet, &deviceData, property, nullptr, nullptr, 0, &size);

		if ((!succeeded) && (ERROR_INSUFFICIENT_BUFFER == GetLastError()))
		{
			buffer.resize(size);
			succeeded = SetupDiGetDeviceRegistryPropertyA(infoSet, &deviceData, property, nullptr, reinterpret_cast<PBYTE>(buffer.data()), size, nullptr);
		}
		if (!succeeded)
		{
			// ERROR_INVALID_DATA means that the device doesn't have the property
			const DWORD error = GetLastError();
			if (ERROR_INVALID_DATA != error)
			{
				errorOut = error;
			}
			return {};
		}
		return detail::parse_multi_string(buffer.data(), buffer.size());
	}

	/// @brief Returns why an adapter without the WinUSB driver can't be used
	/// @param[in] instanceId The device instance ID of the adapter
	/// @param[in] service The driver service, or an empty string without a driver
	/// @returns The reason
	static std::string describe_wrong_driver(const std::string &instanceId, const std::string &service)
	{
		return instanceId + " is not bound to the WinUSB driver (" + (service.empty() ? std::string("it has no driver") : ("its driver is " + service)) + ")";
	}

	/// @brief Lists the adapters that have the candleLight device interface GUID
	/// @param[out] errorOut Why Windows could not list all of them; unchanged on success
	/// @returns The adapters in the order in which Windows lists them
	static std::vector<detail::DiscoveredAdapter> list_standard_adapters(std::string &errorOut)
	{
		std::vector<detail::DiscoveredAdapter> retVal;
		const DeviceInfoSet infoSet(SetupDiGetClassDevsA(&CANDLE_DEVICE_GUID, nullptr, nullptr, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE));

		if (INVALID_HANDLE_VALUE == infoSet.handle)
		{
			errorOut = "SetupDiGetClassDevs failed (error " + std::to_string(GetLastError()) + ")";
			return retVal;
		}

		for (DWORD index = 0;; index++)
		{
			SP_DEVICE_INTERFACE_DATA interfaceData = {};
			interfaceData.cbSize = sizeof(interfaceData);

			if (!SetupDiEnumDeviceInterfaces(infoSet.handle, nullptr, &CANDLE_DEVICE_GUID, index, &interfaceData))
			{
				const DWORD error = GetLastError();
				if (ERROR_NO_MORE_ITEMS != error)
				{
					errorOut = "SetupDiEnumDeviceInterfaces failed (error " + std::to_string(error) + ")";
				}
				break;
			}

			SP_DEVINFO_DATA deviceData = {};
			deviceData.cbSize = sizeof(deviceData);
			DWORD requiredSize = 0;
			SetupDiGetDeviceInterfaceDetailA(infoSet.handle, &interfaceData, nullptr, 0, &requiredSize, &deviceData);
			std::vector<std::uint8_t> buffer(requiredSize > sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_A) ? requiredSize : sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_A));
			auto *interfaceDetail = reinterpret_cast<PSP_DEVICE_INTERFACE_DETAIL_DATA_A>(buffer.data());
			interfaceDetail->cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_A);

			// An adapter whose path can't be read stays in the list, so the others keep their index
			// The size query above already told the device, so an unreadable adapter isn't found a second time by its USB IDs
			detail::DiscoveredAdapter adapter = { get_instance_id(deviceData.DevInst), std::string(), std::string(), false };
			DWORD serviceError = ERROR_SUCCESS;
			const std::vector<std::string> service = get_device_property(infoSet.handle, deviceData, SPDRP_SERVICE, serviceError);
			if ((ERROR_SUCCESS == serviceError) && (service.empty() || ("WINUSB" != detail::to_upper_ascii(service.front()))))
			{
				adapter.error = describe_wrong_driver(adapter.instanceId, service.empty() ? std::string() : service.front());
			}
			else if (SetupDiGetDeviceInterfaceDetailA(infoSet.handle, &interfaceData, interfaceDetail, static_cast<DWORD>(buffer.size()), nullptr, &deviceData))
			{
				adapter.path = interfaceDetail->DevicePath;
			}
			else
			{
				adapter.error = "SetupDiGetDeviceInterfaceDetail failed (error " + std::to_string(GetLastError()) + ")";
			}
			retVal.push_back(adapter);
		}
		return retVal;
	}

	/// @brief Reads the device interface GUIDs that a device has in the registry
	/// @param[in] infoSet The set that has the device
	/// @param[in] deviceData The device
	/// @param[out] errorOut The Windows error if the registry could not be read; unchanged on success, also if there are no GUIDs
	/// @returns The texts of the GUIDs, which can be malformed
	static std::vector<std::string> read_interface_guids(HDEVINFO infoSet, SP_DEVINFO_DATA &deviceData, DWORD &errorOut)
	{
		std::vector<std::string> retVal;
		const HKEY key = SetupDiOpenDevRegKey(infoSet, &deviceData, DICS_FLAG_GLOBAL, 0, DIREG_DEV, KEY_READ);

		if (INVALID_HANDLE_VALUE == key)
		{
			const DWORD error = GetLastError();
			if ((ERROR_KEY_DOES_NOT_EXIST != error) && (ERROR_FILE_NOT_FOUND != error))
			{
				errorOut = error;
			}
			return retVal;
		}
		for (const char *valueName : { "DeviceInterfaceGUIDs", "DeviceInterfaceGUID" })
		{
			DWORD type = REG_NONE;
			DWORD size = 0;
			std::vector<char> buffer;
			LONG result = RegQueryValueExA(key, valueName, nullptr, &type, nullptr, &size);

			if ((ERROR_SUCCESS == result) && (0 != size) && ((REG_MULTI_SZ == type) || (REG_SZ == type)))
			{
				buffer.resize(size);
				result = RegQueryValueExA(key, valueName, nullptr, &type, reinterpret_cast<LPBYTE>(buffer.data()), &size);
			}
			if (ERROR_SUCCESS == result)
			{
				const std::vector<std::string> guids = detail::parse_multi_string(buffer.data(), buffer.empty() ? 0 : size);
				retVal.insert(retVal.end(), guids.begin(), guids.end());
			}
			else if (ERROR_FILE_NOT_FOUND != result)
			{
				errorOut = static_cast<DWORD>(result);
			}
		}
		RegCloseKey(key);
		return retVal;
	}

	/// @brief Returns the path of an active device interface
	/// @param[in] instanceId The device instance ID
	/// @param[in] guidText The text of the device interface GUID
	/// @returns The path, or an empty string if the GUID is malformed or the device has no such active interface
	static std::string find_interface_path(const std::string &instanceId, const std::string &guidText)
	{
		detail::GuidParts parts = {};

		if (!detail::parse_guid(guidText, parts))
		{
			return std::string();
		}

		GUID guid = { parts.data1, parts.data2, parts.data3, {} };
		std::memcpy(guid.Data4, parts.data4, sizeof(guid.Data4));
		std::vector<char> deviceId(instanceId.c_str(), instanceId.c_str() + instanceId.size() + 1);

		// The list can grow between the two calls
		for (int attempt = 0; attempt < 3; attempt++)
		{
			ULONG length = 0;
			if ((CR_SUCCESS != CM_Get_Device_Interface_List_SizeA(&length, &guid, deviceId.data(), CM_GET_DEVICE_INTERFACE_LIST_PRESENT)) || (0 == length))
			{
				break;
			}

			std::vector<char> buffer(length);
			const CONFIGRET result = CM_Get_Device_Interface_ListA(&guid, deviceId.data(), buffer.data(), length, CM_GET_DEVICE_INTERFACE_LIST_PRESENT);
			if (CR_SUCCESS == result)
			{
				const std::vector<std::string> paths = detail::parse_multi_string(buffer.data(), buffer.size());
				return paths.empty() ? std::string() : paths.front();
			}
			if (CR_BUFFER_SMALL != result)
			{
				break;
			}
		}
		return std::string();
	}

	/// @brief Finds the adapters whose WinUSB interface has another device interface GUID
	/// @param[in] standard The adapters that were found already
	/// @param[out] unusable Gets the adapters that can't be opened, with the reason
	/// @param[in,out] error Gets why Windows could not list all USB devices, after the text it already has
	/// @returns The adapters that are not in `standard`, in the order in which Windows lists them
	static std::vector<detail::DiscoveredAdapter> list_fallback_adapters(const std::vector<detail::DiscoveredAdapter> &standard, std::vector<std::string> &unusable, std::string &error)
	{
		std::vector<detail::DiscoveredAdapter> retVal;
		const DeviceInfoSet infoSet(SetupDiGetClassDevsA(nullptr, "USB", nullptr, DIGCF_PRESENT | DIGCF_ALLCLASSES));

		if (INVALID_HANDLE_VALUE == infoSet.handle)
		{
			const DWORD lastError = GetLastError();
			error += (error.empty() ? "" : ", ") + std::string("SetupDiGetClassDevs failed for the USB devices (error ") + std::to_string(lastError) + ")";
			return retVal;
		}

		SP_DEVINFO_DATA deviceData = {};
		deviceData.cbSize = sizeof(deviceData);
		for (DWORD index = 0;; index++)
		{
			if (!SetupDiEnumDeviceInfo(infoSet.handle, index, &deviceData))
			{
				const DWORD lastError = GetLastError();
				if (ERROR_NO_MORE_ITEMS != lastError)
				{
					error += (error.empty() ? "" : ", ") + std::string("SetupDiEnumDeviceInfo failed (error ") + std::to_string(lastError) + ")";
				}
				break;
			}

			detail::UsbDeviceProperties device;
			device.instanceId = get_instance_id(deviceData.DevInst);

			if ((!detail::is_candlelight_id(device.instanceId)) || detail::contains_adapter(standard, device.instanceId))
			{
				continue;
			}

			DWORD queryError = ERROR_SUCCESS;
			const std::vector<std::string> service = get_device_property(infoSet.handle, deviceData, SPDRP_SERVICE, queryError);
			device.service = service.empty() ? std::string() : service.front();
			device.compatibleIds = get_device_property(infoSet.handle, deviceData, SPDRP_COMPATIBLEIDS, queryError);
			if (ERROR_SUCCESS != queryError)
			{
				unusable.push_back(device.instanceId + " could not be checked, reading its properties failed (error " + std::to_string(queryError) + ")");
				continue;
			}

			const detail::DeviceMatch match = detail::match_device(device);
			if (detail::DeviceMatch::NotWinUSB == match)
			{
				unusable.push_back(describe_wrong_driver(device.instanceId, device.service));
			}
			if (detail::DeviceMatch::Candidate != match)
			{
				continue;
			}

			// The registry can also have GUIDs that were never activated, so take the first one that works
			std::string path;
			for (const std::string &guid : read_interface_guids(infoSet.handle, deviceData, queryError))
			{
				path = find_interface_path(device.instanceId, guid);
				if (!path.empty())
				{
					break;
				}
			}

			if (path.empty() && (ERROR_SUCCESS != queryError))
			{
				unusable.push_back(device.instanceId + " is bound to WinUSB, but reading its device interface GUIDs failed (error " + std::to_string(queryError) + ")");
			}
			else if (path.empty())
			{
				unusable.push_back(device.instanceId + " is bound to WinUSB, but has no usable device interface GUID");
			}
			else
			{
				retVal.push_back({ device.instanceId, path, std::string(), true });
			}
		}
		return retVal;
	}

	/// @brief Lists the attached candleLight adapters
	/// @details Opening and listing adapters both use this, so an index always means the same adapter.
	/// @returns The adapters, and what went wrong
	static AdapterList list_adapters()
	{
		AdapterList retVal;
		const std::vector<detail::DiscoveredAdapter> standard = list_standard_adapters(retVal.error);
		retVal.adapters = detail::merge_adapters(standard, list_fallback_adapters(standard, retVal.unusable, retVal.error));
		return retVal;
	}

	struct CandleLightWindowsPlugin::Impl
	{
		HANDLE fileHandle = INVALID_HANDLE_VALUE;
		WINUSB_INTERFACE_HANDLE winusb = nullptr;
		HANDLE readEvent = nullptr;
		HANDLE writeEvent = nullptr;
		HANDLE controlEvent = nullptr;
		OVERLAPPED readOperation = {};
		std::uint8_t readBuffer[sizeof(HostFrame)] = {};
		bool readPending = false;
		std::uint8_t pipeIn = 0;
		std::uint8_t pipeOut = 0;
		std::atomic<std::uint32_t> nextEchoId = { 0 };
		std::atomic_bool ioError = { false };
		std::string lastError;

		~Impl()
		{
			release();
		}

		void release()
		{
			// CANHardwareInterface has stopped its receive thread before close().
			// The persistent read's storage must outlive cancellation/completion.
			if (readPending)
			{
				DWORD ignored = 0;
				detail::cancel_and_reap(fileHandle, readOperation, ignored);
				readPending = false;
			}
			if (nullptr != winusb)
			{
				WinUsb_Free(winusb);
				winusb = nullptr;
			}
			if (INVALID_HANDLE_VALUE != fileHandle)
			{
				CloseHandle(fileHandle);
				fileHandle = INVALID_HANDLE_VALUE;
			}
			if (nullptr != readEvent)
			{
				CloseHandle(readEvent);
				readEvent = nullptr;
			}
			if (nullptr != writeEvent)
			{
				CloseHandle(writeEvent);
				writeEvent = nullptr;
			}
			if (nullptr != controlEvent)
			{
				CloseHandle(controlEvent);
				controlEvent = nullptr;
			}
		}

		/// @brief Finds the deviceIndex'th candleLight device path, or empty string if not found
		static std::string find_device_path(std::uint8_t deviceIndex, std::string &errorOut)
		{
			const AdapterList list = list_adapters();

			if (deviceIndex < list.adapters.size())
			{
				const detail::DiscoveredAdapter &adapter = list.adapters[deviceIndex];
				if (adapter.isFallback)
				{
					LOG_INFO("[candleLight] Device index " + std::to_string(deviceIndex) + " was found by its USB IDs, without the candleLight interface GUID: " + adapter.instanceId);
				}
				errorOut = adapter.error;
				return adapter.path;
			}
			if (!list.error.empty())
			{
				errorOut = list.error;
			}
			else if (!list.unusable.empty())
			{
				errorOut = "No usable candleLight/gs_usb device at index " + std::to_string(deviceIndex);
				for (const std::string &reason : list.unusable)
				{
					errorOut += ". " + reason;
				}
				errorOut += ". Check that the WinUSB driver is installed for it.";
			}
			else
			{
				errorOut = "No candleLight/gs_usb WinUSB device found at index " + std::to_string(deviceIndex) +
				  ". Check Device Manager for the adapter under \"Universal Serial Bus devices\".";
			}
			return {};
		}

		bool find_bulk_pipes(std::string &errorOut)
		{
			USB_INTERFACE_DESCRIPTOR interfaceDescriptor = {};
			if (!WinUsb_QueryInterfaceSettings(winusb, 0, &interfaceDescriptor))
			{
				errorOut = "WinUsb_QueryInterfaceSettings failed (error " + std::to_string(GetLastError()) + ")";
				return false;
			}

			bool foundIn = false;
			bool foundOut = false;
			for (UCHAR i = 0; i < interfaceDescriptor.bNumEndpoints; i++)
			{
				WINUSB_PIPE_INFORMATION pipeInfo = {};
				if (!WinUsb_QueryPipe(winusb, 0, i, &pipeInfo))
				{
					continue;
				}
				if (UsbdPipeTypeBulk == pipeInfo.PipeType)
				{
					if (0 != (pipeInfo.PipeId & 0x80)) // USB_ENDPOINT_DIRECTION_MASK bit: IN
					{
						pipeIn = pipeInfo.PipeId;
						foundIn = true;
					}
					else
					{
						pipeOut = pipeInfo.PipeId;
						foundOut = true;
					}
				}
			}
			if (!foundIn || !foundOut)
			{
				errorOut = "Could not find both a bulk IN and bulk OUT endpoint on this device";
				return false;
			}
			return true;
		}

		/// @brief Synchronous vendor control transfer (the open()-time handshake is not perf sensitive)
		bool control_transfer(std::uint8_t bmRequestType, std::uint8_t bRequest, std::uint16_t value, std::uint16_t index, void *buffer, std::uint16_t length, std::string &errorOut)
		{
			WINUSB_SETUP_PACKET setup = {};
			setup.RequestType = bmRequestType;
			setup.Request = bRequest;
			setup.Value = value;
			setup.Index = index;
			setup.Length = length;

			OVERLAPPED overlapped = {};
			overlapped.hEvent = controlEvent;
			ResetEvent(controlEvent);

			DWORD transferred = 0;
			if (!WinUsb_ControlTransfer(winusb, setup, static_cast<PUCHAR>(buffer), length, &transferred, &overlapped))
			{
				if (ERROR_IO_PENDING != GetLastError())
				{
					errorOut = "Control transfer (request " + std::to_string(bRequest) + ") failed to start (error " + std::to_string(GetLastError()) + ")";
					return false;
				}
				if (WAIT_OBJECT_0 != WaitForSingleObject(controlEvent, CONTROL_TIMEOUT_MS))
				{
					if (!detail::cancel_and_reap(fileHandle, overlapped, transferred))
					{
						errorOut = "Control transfer (request " + std::to_string(bRequest) + ") did not complete before cancellation (error " + std::to_string(GetLastError()) + ")";
						return false;
					}
				}
				else if (!GetOverlappedResult(fileHandle, &overlapped, &transferred, FALSE))
				{
					errorOut = "Control transfer (request " + std::to_string(bRequest) + ") failed (error " + std::to_string(GetLastError()) + ")";
					return false;
				}
			}
			if (transferred != length)
			{
				errorOut = "Control transfer returned an unexpected length";
				return false;
			}
			return true;
		}

		/// @brief Polls one persistent USB read. A timeout leaves the request pending.
		/// @details Host frames may contain 20-24 bytes; absent timestamp bytes are zeroed.
		bool fill_rx(HostFrame &frame)
		{
			DWORD received = 0;
			if (!readPending)
			{
				readOperation = {};
				readOperation.hEvent = readEvent;
				ResetEvent(readEvent);
				if (!WinUsb_ReadPipe(winusb, pipeIn, readBuffer, static_cast<ULONG>(sizeof(readBuffer)), &received, &readOperation))
				{
					const DWORD error = GetLastError();
					if (ERROR_IO_PENDING != error)
					{
						LOG_ERROR("[candleLight] USB read failed to start (Windows error " + std::to_string(error) + ")");
						ioError = true;
						return false;
					}
					readPending = true;
				}
			}
			if (readPending)
			{
				DWORD error = 0;
				const auto result = detail::poll_overlapped(fileHandle, readOperation, READ_TIMEOUT_MS, received, error);
				if (detail::TransferPollResult::Pending == result)
				{
					return false;
				}
				if (detail::TransferPollResult::Failed == result && !detail::cancel_and_reap(fileHandle, readOperation, received))
				{
					readPending = false;
					LOG_ERROR("[candleLight] USB read completion failed (Windows error " + std::to_string(error) + ")");
					ioError = true;
					return false;
				}
				readPending = false;
			}
			if (debugRawDump)
			{
				std::ostringstream dump;
				dump << "[candleLight RAW] received=" << received << " bytes:" << std::hex << std::setfill('0');
				for (DWORD i = 0; i < received; i++)
				{
					dump << ' ' << std::setw(2) << static_cast<unsigned>(readBuffer[i]);
				}
				LOG_DEBUG("%s", dump.str().c_str());
			}

			return detail::read_host_frame(readBuffer, received, frame);
		}

		/// Enabled by CANDLELIGHT_RAW_DUMP in open(); raw reads use the stack debug logger.
		bool debugRawDump = false;
	};

	CandleLightWindowsPlugin::CandleLightWindowsPlugin(std::uint8_t deviceIndex, std::uint32_t bitrate, std::uint8_t channel) :
	  deviceIndex(deviceIndex),
	  bitrate(bitrate),
	  channel(channel),
	  valid(false)
	{
	}

	CandleLightWindowsPlugin::~CandleLightWindowsPlugin()
	{
		close();
	}

	std::string CandleLightWindowsPlugin::get_name() const
	{
		return "candleLight/gs_usb (WinUSB)";
	}

	bool CandleLightWindowsPlugin::get_is_valid() const
	{
		return valid;
	}

	std::string CandleLightWindowsPlugin::get_last_error() const
	{
		return lastError;
	}

	void CandleLightWindowsPlugin::close()
	{
		if ((nullptr != impl) && valid && !impl->ioError)
		{
			DeviceMode stopMode = { MODE_RESET, 0 };
			std::string ignored;
			impl->control_transfer(BM_REQUEST_OUT, BREQ_MODE, channel, 0, &stopMode, sizeof(stopMode), ignored);
		}
		valid = false;
		impl.reset();
	}

	void CandleLightWindowsPlugin::open()
	{
		if (valid)
		{
			return;
		}
		impl.reset(new Impl());

		{
			char envValue[8] = {};
			DWORD envLen = GetEnvironmentVariableA("CANDLELIGHT_RAW_DUMP", envValue, sizeof(envValue));
			impl->debugRawDump = (envLen > 0) && ('0' != envValue[0]);
		}

		const std::string devicePath = Impl::find_device_path(deviceIndex, impl->lastError);
		if (devicePath.empty())
		{
			lastError = impl->lastError;
			LOG_ERROR("[candleLight] " + lastError);
			impl.reset();
			return;
		}

		impl->fileHandle = CreateFileA(devicePath.c_str(),
		                               GENERIC_READ | GENERIC_WRITE,
		                               0, // One process owns the adapter and CAN channel.
		                               nullptr,
		                               OPEN_EXISTING,
		                               FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OVERLAPPED,
		                               nullptr);
		if (INVALID_HANDLE_VALUE == impl->fileHandle)
		{
			lastError = "Could not open the device (error " + std::to_string(GetLastError()) + "). Is another program already using it?";
			LOG_ERROR("[candleLight] " + lastError);
			impl.reset();
			return;
		}

		if (!WinUsb_Initialize(impl->fileHandle, &impl->winusb))
		{
			lastError = "WinUsb_Initialize failed (error " + std::to_string(GetLastError()) + ")";
			LOG_ERROR("[candleLight] " + lastError);
			impl.reset();
			return;
		}

		impl->readEvent = CreateEvent(nullptr, TRUE, FALSE, nullptr);
		impl->writeEvent = CreateEvent(nullptr, TRUE, FALSE, nullptr);
		impl->controlEvent = CreateEvent(nullptr, TRUE, FALSE, nullptr);
		if (!impl->readEvent || !impl->writeEvent || !impl->controlEvent)
		{
			lastError = "Could not create USB I/O events (error " + std::to_string(GetLastError()) + ")";
			LOG_ERROR("[candleLight] " + lastError);
			impl.reset();
			return;
		}

		if (!impl->find_bulk_pipes(impl->lastError))
		{
			lastError = impl->lastError;
			LOG_ERROR("[candleLight] " + lastError);
			impl.reset();
			return;
		}

		// A previous process may have exited without stopping the channel.
		// Reset it before changing bit timing, including after an I/O failure.
		DeviceMode resetMode = { MODE_RESET, 0 };
		if (!impl->control_transfer(BM_REQUEST_OUT, BREQ_MODE, channel, 0, &resetMode, sizeof(resetMode), impl->lastError))
		{
			lastError = "Resetting the CAN channel failed: " + impl->lastError;
			LOG_ERROR("[candleLight] " + lastError);
			impl.reset();
			return;
		}

		// --- The setup handshake, matching candle_api's sequence ---
		HostConfig hostConfig = { HOST_FORMAT_LITTLE_ENDIAN };
		if (!impl->control_transfer(BM_REQUEST_OUT, BREQ_HOST_FORMAT, 1, 0, &hostConfig, sizeof(hostConfig), impl->lastError))
		{
			lastError = "Host format handshake failed: " + impl->lastError;
			LOG_ERROR("[candleLight] " + lastError);
			impl.reset();
			return;
		}

		BitTimingConst btConst = {};
		if (!impl->control_transfer(BM_REQUEST_IN, BREQ_BT_CONST, channel, 0, &btConst, sizeof(btConst), impl->lastError))
		{
			lastError = "Reading bit-timing capabilities failed: " + impl->lastError;
			LOG_ERROR("[candleLight] " + lastError);
			impl.reset();
			return;
		}
		if (0 == btConst.fclkCan)
		{
			lastError = "Device reported a 0 Hz CAN clock; refusing to compute a bit-timing table";
			LOG_ERROR("[candleLight] " + lastError);
			impl.reset();
			return;
		}

		BitTiming bitTiming = {};
		if (!detail::calculate_bit_timing(btConst, bitrate, bitTiming))
		{
			lastError = "No supported exact CAN bit timing for " + std::to_string(bitrate) + " bit/s";
			LOG_ERROR("[candleLight] " + lastError);
			impl.reset();
			return;
		}

		if (!impl->control_transfer(BM_REQUEST_OUT, BREQ_BITTIMING, channel, 0, &bitTiming, sizeof(bitTiming), impl->lastError))
		{
			lastError = "Setting bit timing failed: " + impl->lastError;
			LOG_ERROR("[candleLight] " + lastError);
			impl.reset();
			return;
		}

		const bool hasTimestamps = (0 != (btConst.feature & FEATURE_HW_TIMESTAMP));
		DeviceMode startMode = { MODE_START, hasTimestamps ? MODE_FLAG_HW_TIMESTAMP : 0u };
		if (!impl->control_transfer(BM_REQUEST_OUT, BREQ_MODE, channel, 0, &startMode, sizeof(startMode), impl->lastError))
		{
			lastError = "Starting the CAN channel failed: " + impl->lastError;
			LOG_ERROR("[candleLight] " + lastError);
			impl.reset();
			return;
		}

		lastError.clear();
		valid = true;
		LOG_INFO("[candleLight] Opened device index " + std::to_string(static_cast<int>(deviceIndex)) + " at " + std::to_string(bitrate) + " bit/s (brp=" + std::to_string(bitTiming.brp) + ")");
	}

	bool CandleLightWindowsPlugin::read_frame(isobus::CANMessageFrame &canFrame)
	{
		if (!valid || (nullptr == impl))
		{
			return false;
		}

		HostFrame frame;
		const auto readStarted = GetTickCount64();
		while (GetTickCount64() - readStarted < READ_TIMEOUT_MS)
		{
			if (!impl->fill_rx(frame))
			{
				if (impl->ioError)
				{
					LOG_ERROR("[candleLight] Lost connection to the adapter");
					valid = false;
				}
				return false;
			}

			const HostFrameKind kind = detail::decode_host_frame(frame, channel, canFrame);

			if (HostFrameKind::Echo == kind)
			{
				if (impl->debugRawDump)
				{
					LOG_DEBUG("[candleLight RAW] discarded as TX echo: echoID=%u canID=%08X canDLC=%u channel=%u", frame.echoID, frame.canID, frame.canDLC, frame.channel);
				}
				continue; // This is a TX-confirmation echo of our own earlier write_frame(), not incoming data
			}

			if (HostFrameKind::Error == kind)
			{
				// This is a CAN controller error report (bus-off, no-ACK, arbitration loss, etc.),
				// not a real received message -- AgIsoStack has no concept of an "error frame", so
				// passing this through as if it were real data with identifier 0 would corrupt the
				// stack's view of the bus. The low bits of canID are SocketCAN-style error flags
				// (e.g. 0x20 = no ACK received -- expected if nothing else is transmitting on the
				// bus yet) and are logged for visibility, then the frame is discarded.
				if (impl->debugRawDump)
				{
					LOG_DEBUG("[candleLight RAW] discarded as CAN error frame: errorBits=%08X data=%02X %02X %02X %02X %02X %02X %02X %02X", frame.canID & ~ID_FLAG_ERR, frame.data[0], frame.data[1], frame.data[2], frame.data[3], frame.data[4], frame.data[5], frame.data[6], frame.data[7]);
				}
				continue;
			}

			// The stack accepts classic data frames only, from this adapter channel.
			if (HostFrameKind::Data != kind)
			{
				continue;
			}
			return true;
		}
		return false;
	}

	bool CandleLightWindowsPlugin::write_frame(const isobus::CANMessageFrame &canFrame)
	{
		if (!valid || (nullptr == impl))
		{
			return false;
		}

		HostFrame frame;
		if (!detail::encode_host_frame(canFrame, channel, frame))
		{
			return false;
		}
		frame.echoID = impl->nextEchoId.fetch_add(1);
		if (RX_ECHO_ID == frame.echoID)
		{
			frame.echoID = impl->nextEchoId.fetch_add(1); // Skip the one reserved value, extremely rare
		}

		DWORD written = 0;
		OVERLAPPED overlapped = {};
		overlapped.hEvent = impl->writeEvent;
		ResetEvent(impl->writeEvent);

		if (!WinUsb_WritePipe(impl->winusb, impl->pipeOut, reinterpret_cast<PUCHAR>(&frame), sizeof(frame) - sizeof(frame.timestampUs), &written, &overlapped))
		{
			if (ERROR_IO_PENDING != GetLastError())
			{
				const DWORD error = GetLastError();
				LOG_ERROR("[candleLight] USB write failed to start (Windows error " + std::to_string(error) + ")");
				impl->ioError = true;
				valid = false;
				return false;
			}
			const DWORD waitResult = WaitForSingleObject(impl->writeEvent, WRITE_TIMEOUT_MS);
			const bool completed = (WAIT_OBJECT_0 == waitResult) ? (0 != GetOverlappedResult(impl->fileHandle, &overlapped, &written, FALSE)) : detail::cancel_and_reap(impl->fileHandle, overlapped, written);
			if (!completed)
			{
				const DWORD error = GetLastError();
				if (WAIT_TIMEOUT == waitResult && ERROR_OPERATION_ABORTED == error)
				{
					return false;
				}
				LOG_ERROR("[candleLight] USB write completion failed (Windows error " + std::to_string(error) + ")");
				impl->ioError = true;
				valid = false;
				return false;
			}
		}
		return written == sizeof(frame) - sizeof(frame.timestampUs);
	}

	/// @brief Returns the name the USB device gives itself, or an empty string if Windows doesn't know it
	static std::string get_usb_product_name(DEVINST deviceNode)
	{
		// DEVPKEY_Device_BusReportedDeviceDesc, defined here so no GUID has to be instantiated from devpkey.h
		static const DEVPROPKEY BUS_REPORTED_DEVICE_DESC = { { 0x540b947e, 0x8b40, 0x45bc, { 0xa8, 0xa2, 0x6a, 0x0b, 0x89, 0x4c, 0xbd, 0xa2 } }, 4 };
		DEVPROPTYPE type = DEVPROP_TYPE_EMPTY;
		wchar_t name[256] = {};
		ULONG size = sizeof(name) - sizeof(wchar_t);
		std::string retVal;

		if ((CR_SUCCESS == CM_Get_DevNode_PropertyW(deviceNode, &BUS_REPORTED_DEVICE_DESC, &type, reinterpret_cast<PBYTE>(name), &size, 0)) &&
		    (DEVPROP_TYPE_STRING == type))
		{
			const int length = WideCharToMultiByte(CP_UTF8, 0, name, -1, nullptr, 0, nullptr, nullptr);

			if (length > 1)
			{
				std::vector<char> utf8(static_cast<std::size_t>(length));
				WideCharToMultiByte(CP_UTF8, 0, name, -1, utf8.data(), length, nullptr, nullptr);
				retVal = utf8.data();
			}
		}
		return retVal;
	}

	std::vector<CANDeviceInfo> CandleLightWindowsPlugin::get_available_devices()
	{
		std::vector<CANDeviceInfo> retVal;
		const AdapterList list = list_adapters();

		if (!list.error.empty())
		{
			LOG_ERROR("[candleLight] Unable to list all adapters: " + list.error);
		}

		for (const std::string &reason : list.unusable)
		{
			LOG_DEBUG("[candleLight] Not listed: " + reason);
		}

		// The constructor takes the position in the list as the device index, which has 8 bits
		for (std::size_t index = 0; (index < list.adapters.size()) && (index <= 0xFF); index++)
		{
			const detail::DiscoveredAdapter &adapter = list.adapters[index];

			if (adapter.path.empty())
			{
				LOG_WARNING("[candleLight] Skipping adapter " + std::to_string(index) + ": " + adapter.error);
				continue;
			}

			if (adapter.isFallback)
			{
				LOG_DEBUG("[candleLight] Device index " + std::to_string(index) + " was found by its USB IDs, without the candleLight interface GUID: " + adapter.instanceId);
			}

			// The WinUSB interface of a composite device is a child of the USB device, which has the serial number
			std::string usbInstanceId = adapter.instanceId;
			std::vector<char> locateId(usbInstanceId.c_str(), usbInstanceId.c_str() + usbInstanceId.size() + 1);
			DEVINST usbDevice = 0;
			std::string productName;
			if ((!usbInstanceId.empty()) && (CR_SUCCESS == CM_Locate_DevNodeA(&usbDevice, locateId.data(), CM_LOCATE_DEVNODE_NORMAL)))
			{
				DEVINST parent = 0;
				if (detail::is_composite_interface_id(usbInstanceId) && (CR_SUCCESS == CM_Get_Parent(&parent, usbDevice, 0)))
				{
					usbDevice = parent;
					usbInstanceId = get_instance_id(usbDevice);
				}
				productName = get_usb_product_name(usbDevice);
			}

			const std::string serial = detail::serial_from_instance_id(usbInstanceId);
			if (productName.empty())
			{
				productName = "candleLight adapter";
			}

			// Opening the adapter for a moment is the only way to ask it how many channels it has
			unsigned channelCount = 1;
			bool inUse = false;
			Impl probe;
			probe.fileHandle = CreateFileA(adapter.path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OVERLAPPED, nullptr);

			if (INVALID_HANDLE_VALUE == probe.fileHandle)
			{
				const DWORD error = GetLastError();
				inUse = (ERROR_ACCESS_DENIED == error) || (ERROR_SHARING_VIOLATION == error);
			}
			else if (WinUsb_Initialize(probe.fileHandle, &probe.winusb) &&
			         (nullptr != (probe.controlEvent = CreateEvent(nullptr, TRUE, FALSE, nullptr))))
			{
				HostConfig hostConfig = { HOST_FORMAT_LITTLE_ENDIAN };
				DeviceConfig deviceConfig = {};
				std::string ignored;

				if (probe.control_transfer(BM_REQUEST_OUT, BREQ_HOST_FORMAT, 1, 0, &hostConfig, sizeof(hostConfig), ignored) &&
				    probe.control_transfer(BM_REQUEST_IN, BREQ_DEVICE_CONFIG, 1, 0, &deviceConfig, sizeof(deviceConfig), ignored))
				{
					channelCount = static_cast<unsigned>(deviceConfig.interfaceCount) + 1;
				}
			}
			probe.release();

			for (unsigned channelOnDevice = 0; channelOnDevice < channelCount; channelOnDevice++)
			{
				CANDeviceInfo info;
				info.name = detail::make_candlelight_name(static_cast<std::uint8_t>(index), static_cast<std::uint8_t>(channelOnDevice));
				info.serial = serial;

				if ((!serial.empty()) && (0 != channelOnDevice))
				{
					info.serial += ":" + std::to_string(channelOnDevice);
				}
				info.description = productName;

				if (channelCount > 1)
				{
					info.description += ", channel " + std::to_string(channelOnDevice + 1);
				}
				if (inUse)
				{
					info.description += " (in use)";
				}
				retVal.push_back(info);
			}
		}
		return retVal;
	}

	bool CandleLightWindowsPlugin::parse_device_name(const std::string &name, std::uint8_t &deviceIndex, std::uint8_t &channel)
	{
		const std::size_t colon = name.find(':');
		std::uint8_t parsedIndex = 0;
		std::uint8_t parsedChannel = 0;

		if (!detail::parse_byte(name.substr(0, colon), parsedIndex))
		{
			return false;
		}
		if ((std::string::npos != colon) &&
		    ((!detail::parse_byte(name.substr(colon + 1), parsedChannel)) || (0 == parsedChannel)))
		{
			return false;
		}
		deviceIndex = parsedIndex;
		channel = parsedChannel;
		return true;
	}
}
/// @endcond
