//================================================================================================
/// @file candlelight_usb_descriptors.hpp
///
/// @brief Finds the gs_usb interface in raw USB descriptors, kept free of platform headers so it
/// can be unit tested.
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
/// @cond INTERNAL_CANDLELIGHT_USB_DESCRIPTORS
#ifndef CANDLELIGHT_USB_DESCRIPTORS_HPP
#define CANDLELIGHT_USB_DESCRIPTORS_HPP

#include <cstddef>
#include <cstdint>

namespace isobus
{
	namespace detail
	{
		constexpr std::uint8_t USB_DESCRIPTOR_CONFIGURATION = 2;
		constexpr std::uint8_t USB_DESCRIPTOR_INTERFACE = 4;
		constexpr std::uint8_t USB_DESCRIPTOR_ENDPOINT = 5;
		constexpr std::uint8_t USB_ENDPOINT_IN = 0x80;
		constexpr std::uint8_t USB_TRANSFER_TYPE_MASK = 0x03;
		constexpr std::uint8_t USB_TRANSFER_TYPE_BULK = 0x02;

		/// @brief An interface with a bulk IN and a bulk OUT endpoint
		struct BulkInterface
		{
			std::uint8_t number;
			std::uint8_t endpointIn;
			std::uint8_t endpointOut;
		};

		/// @brief Finds the first interface with a bulk IN and a bulk OUT endpoint
		/// @details Only looks at the first configuration and at alternate setting 0, the ones in
		/// use unless somebody selects others.
		/// @param[in] data The device descriptor, followed by the configuration descriptors
		/// @param[in] size The number of bytes
		/// @param[out] result The interface; only valid if the function returns `true`
		/// @returns `true` if there is such an interface
		inline bool find_bulk_interface(const std::uint8_t *data, std::size_t size, BulkInterface &result)
		{
			bool inConfiguration = false;
			bool inInterface = false;
			std::size_t offset = 0;

			while (offset + 2 <= size)
			{
				const std::uint8_t *descriptor = data + offset;
				const std::size_t length = descriptor[0];
				const std::uint8_t type = descriptor[1];

				if ((length < 2) || (offset + length > size))
				{
					return false;
				}
				if (USB_DESCRIPTOR_CONFIGURATION == type)
				{
					if (inConfiguration)
					{
						return false;
					}
					inConfiguration = true;
				}
				else if ((USB_DESCRIPTOR_INTERFACE == type) && (length >= 9))
				{
					inInterface = (0 == descriptor[3]);
					result = { descriptor[2], 0, 0 };
				}
				else if ((USB_DESCRIPTOR_ENDPOINT == type) && (length >= 7) && inInterface &&
				         (USB_TRANSFER_TYPE_BULK == (descriptor[3] & USB_TRANSFER_TYPE_MASK)))
				{
					std::uint8_t &endpoint = (0 != (descriptor[2] & USB_ENDPOINT_IN)) ? result.endpointIn : result.endpointOut;
					endpoint = (0 == endpoint) ? descriptor[2] : endpoint;

					if ((0 != result.endpointIn) && (0 != result.endpointOut))
					{
						return true;
					}
				}
				offset += length;
			}
			return false;
		}
	} // namespace detail
} // namespace isobus

#endif // CANDLELIGHT_USB_DESCRIPTORS_HPP
/// @endcond
