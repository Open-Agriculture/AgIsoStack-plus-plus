//================================================================================================
/// @file isobus_diagnostic_protocol.hpp
///
/// @brief A protocol that handles the ISO 11783-12 Diagnostic Protocol and some J1939 DMs.
/// @details This protocol manages many of the messages defined in ISO 11783-12
/// and a subset of the messages defined in SAE J1939-73 and SAE J1939-71.
/// The ISO-11783 definition of some of these is based on the J1939 definition with some tweaks.
/// You can select if you want the protocol to behave like J1939 by calling set_j1939_mode.
/// One of the messages this protocol supports is the DM1 message.
/// The DM1 is sent via BAM, which has some implications to your application,
/// as only 1 BAM can be active at a time. This message
/// is sent at 1 Hz. In ISOBUS mode, unlike in J1939, the message is discontinued when no DTCs are active to
/// minimize bus load. Also, ISO-11783 does not utilize or support lamp status.
/// Other messages this protocol supports include: DM2, DM3, DM11, DM13, DM22, software ID, and Product ID.
///
/// @note DM13 has two primary functions. It may be used as a command, from either a tool or an
/// ECU, directed to a single controller or to all controllers to request the receiving
/// controller(s) to stop or start broadcast messages. Additionally, it may be used by an ECU
/// to inform other nodes that the sender is about to suspend its normal broadcast due to
/// commands other than a SAE J1939 DM13 command received on that same network segment.
/// The broadcast messages stopped, started, or suspended may be on networks other than SAE J1939.
/// This is not a message to ignore all communications. It is a message to minimize network traffic.
///
/// @attention It is recognized that some network messages may be required to continue even during
/// the "stop broadcast" condition. You MUST handle this in your application, as the stack cannot
/// decide what messages are required without context. In other words, you must opt-in to make
/// your application layer messages adhere to DM13 requests by explicitly calling the functions
/// on this protocol (using get_diagnostic_protocol_by_internal_control_function)
/// to check if you should send it.
///
/// @author Adrian Del Grosso
///
/// @copyright 2022 The Open-Agriculture Developers
//================================================================================================

#ifndef ISOBUS_DIAGNOSTIC_PROTOCOL_HPP
#define ISOBUS_DIAGNOSTIC_PROTOCOL_HPP

#include "isobus/isobus/can_internal_control_function.hpp"
#include "isobus/isobus/isobus_functionalities.hpp"
#include "isobus/utility/processing_flags.hpp"
#include "isobus/utility/thread_synchronization.hpp"

#include <array>
#include <list>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace isobus
{
	//================================================================================================
	/// @class DiagnosticProtocol
	/// @brief Manages the DM1, DM2, and DM3 messages for ISO11783 or J1939
	//================================================================================================
	class DiagnosticProtocol
	{
	public:
		/// @brief Enumerates the different fields in the ECU identification message
		enum class ECUIdentificationFields : std::uint8_t
		{
			PartNumber = 0, ///< The part number of the physical ECU
			SerialNumber, ///< The serial number of the physical ECU
			Location, ///< The location of the ECU within a network
			Type, ///< The type of ECU. One example of a use of the ECU type could be for classifying ECU capabilities, such as I/O.
			ManufacturerName, ///< Manufacturer name string
			HardwareID, ///< ISO 11783 only, This parameter is used to associate the hardware version of an ECU connected to the ISO 11783 network to a conformance test report of that hardware
			NumberOfFields ///< The number of fields currently defined in the ISO standard
		};

		/// @brief The diagnostic protocols a control function can support in addition to ISO 11783 (ISO 11783-12:2019, A.6)
		enum class DiagnosticProtocolIdentificationBit : std::uint8_t
		{
			J1939_73 = 0x01, ///< SAE J1939-73
			ISO14230 = 0x02, ///< ISO 14230 (KWP 2000 using ISO 15765-3 transport protocol)
			ISO14229_3 = 0x04 ///< ISO 14229-3 (UDS on CAN)
		};

		/// @brief The approving body of the laboratory that certified the control function (ISO 11783-7, SPN 4315)
		enum class CertificationLaboratoryType : std::uint8_t
		{
			NonCertifiedLaboratoryOrSelfCertification = 0, ///< Non-certified laboratory, or self-certification
			AEFCertifiedLaboratory = 1, ///< AEF certified laboratory
			SelfCertifiedBasedOnExistingCertification = 2, ///< Self-certified based on an existing certification
			NotAvailable = 3 ///< Not available (not certified)
		};

		/// @brief The DTC lamp status as defined in J1939-73. Not used when in ISO11783 mode
		enum class LampStatus
		{
			None,
			MalfunctionIndicatorLampSolid, ///< A lamp used to relay only emissions-related trouble code information
			MalfunctionIndicatorLampSlowFlash, ///< A lamp used to relay only emissions-related trouble code information
			MalfunctionIndicatorLampFastFlash, ///< A lamp used to relay only emissions-related trouble code information
			RedStopLampSolid, ///< This lamp is used to relay trouble code information that is of a severe-enough condition that it warrants stopping the vehicle
			RedStopLampSlowFlash, ///< This lamp is used to relay trouble code information that is of a severe-enough condition that it warrants stopping the vehicle
			RedStopLampFastFlash, ///< This lamp is used to relay trouble code information that is of a severe-enough condition that it warrants stopping the vehicle
			AmberWarningLampSolid, ///< This lamp is used to relay trouble code information that is reporting a problem with the vehicle system but the vehicle need not be immediately stopped.
			AmberWarningLampSlowFlash, ///< This lamp is used to relay trouble code information that is reporting a problem with the vehicle system but the vehicle need not be immediately stopped.
			AmberWarningLampFastFlash, ///< This lamp is used to relay trouble code information that is reporting a problem with the vehicle system but the vehicle need not be immediately stopped.
			EngineProtectLampSolid, ///< This lamp is used to relay trouble code information that is reporting a problem with a vehicle system that is most probably not electronic sub-system related
			EngineProtectLampSlowFlash, ///< This lamp is used to relay trouble code information that is reporting a problem with a vehicle system that is most probably not electronic sub-system related
			EngineProtectLampFastFlash ///< This lamp is used to relay trouble code information that is reporting a problem with a vehicle system that is most probably not electronic sub-system related
		};

		/// @brief FMI as defined in ISO11783-12 Annex E
		enum class FailureModeIdentifier
		{
			DataValidAboveNormalMostSevere = 0, ///< Condition is above normal as determined by the predefined most severe level limits for that particular measure of the condition
			DataValidBelowNormalMostSevere = 1, ///< Condition is below normal as determined by the predefined most severe level limits for that particular measure of the condition
			DataErratic = 2, ///< Erratic or intermittent data include all measurements that change at a rate not considered possible in real - world conditions
			VoltageAboveNormal = 3, ///< A voltage signal, data or otherwise, is above the predefined limits that bound the range
			VoltageBelowNormal = 4, ///< A voltage signal, data or otherwise, is below the predefined limits that bound the range
			CurrentBelowNormal = 5, ///< A current signal, data or otherwise, is below the predefined limits that bound the range
			CurrentAboveNormal = 6, ///< A current signal, data or otherwise, is above the predefined limits that bound the range
			MechanicalSystemNotResponding = 7, ///< Any fault that is detected as the result of an improper mechanical adjustment, an improper response or action of a mechanical system
			AbnormalFrequency = 8, ///< Any frequency or PWM signal that is outside the predefined limits which bound the signal range for frequency or duty cycle
			AbnormalUpdateRate = 9, ///< Any failure that is detected when receipt of data through the data network is not at the update rate expected or required
			AbnormalRateOfChange = 10, ///< Any data, exclusive of FMI 2, that are considered valid but which are changing at a rate that is outside the predefined limits that bound the rate of change for the system
			RootCauseNotKnown = 11, ///< It has been detected that a failure has occurred in a particular subsystem but the exact nature of the fault is not known
			BadIntelligentDevice = 12, ///< Internal diagnostic procedures have determined that the failure is one which requires the replacement of the ECU
			OutOfCalibration = 13, ///< A failure that can be identified as the result of improper calibration
			SpecialInstructions = 14, ///< Used when the on-board system can isolate the failure to a small number of choices but not to a single point of failure. See 11783-12 Annex E
			DataValidAboveNormalLeastSevere = 15, ///< Condition is above what would be considered normal as determined by the predefined least severe level limits for that particular measure of the condition
			DataValidAboveNormalModeratelySevere = 16, ///< Condition is above what would be considered normal as determined by the predefined moderately severe level limits for that particular measure of the condition
			DataValidBelowNormalLeastSevere = 17, ///< Condition is below what would be considered normal as determined by the predefined least severe level limits for that particular measure of the condition
			DataValidBelowNormalModeratelySevere = 18, ///< Condition is below what would be considered normal as determined by the predefined moderately severe level limits for that particular measure of the condition
			ReceivedNetworkDataInError = 19, ///< Any failure that is detected when the data received through the network are found replaced by the �error indicator� value 0xFE
			ConditionExists = 31 ///< The condition that is identified by the SPN exists when no applicable FMI exists (any other error)
		};

		/// @brief A set of transmit flags to manage sending DM1, DM2, and protocol ID
		enum class TransmitFlags
		{
			DM1 = 0, ///< A flag to manage sending the DM1 message
			DM2, ///< A flag to manage sending the DM2 message
			DiagnosticProtocolID, ///< A flag to manage sending the Diagnostic protocol ID message
			ProductIdentification, ///< A flag to manage sending the product identification message
			DM22, ///< Process queued up DM22 responses
			ECUIdentification, ///< A flag to manage sending the ECU ID message
			SoftwareIdentification, ///< A flag to manage sending the software ID message
			ComplianceCertification, ///< A flag to manage sending the ISOBUS compliance certification message

			NumberOfFlags ///< The number of flags in the enum
		};

		/// @brief Enumerates the different networks in the DM13
		enum class NetworkType : std::uint8_t
		{
			SAEJ1939Network1PrimaryVehicleNetwork = 0,
			SAEJ1922Network = 1,
			SAEJ1587Network = 2,
			CurrentDataLink = 3,
			OtherManufacturerSpecifiedPort = 4,
			SAEJ1850Network = 5,
			ISO9141Network = 6,
			SAEJ1939Network2 = 7,
			SAEJ1939Network4 = 8,
			ProprietaryNetwork2 = 9,
			ProprietaryNetwork1 = 10,
			SAEJ1939Network3 = 11,
			SAEJ1939Network5 = 25,
			SAEJ1939Network6 = 26,
			SAEJ1939Network7 = 27,
			SAEJ1939Network8 = 28,
			SAEJ1939Network11 = 29,
			SAEJ1939Network10 = 30,
			SAEJ1939Network9 = 31,
			Reserved = 32
		};

		/// @brief Enumerates the commands in the DM13
		enum class StopStartCommand : std::uint8_t
		{
			StopBroadcast = 0, ///< Stop broadcast
			StartBroadcast = 1, ///< Start broadcast
			Reserved = 2, ///< SAE Reserved
			DontCareNoAction = 3 ///< Don’t Care/take no action (leave as is)
		};

		/// @brief Enumerates the different suspend signals for DM13
		enum class SuspendSignalState : std::uint8_t
		{
			IndefiniteSuspension = 0, ///< Indefinite suspension of all broadcasts
			PartialIndefiniteSuspension = 1, ///< Indefinite suspension of some messages
			TemporarySuspension = 2, ///< Temporary suspension of all broadcasts
			PartialTemporarySuspension = 3, ///< Temporary suspension of some messages
			Resuming = 4, ///< Resuming normal broadcast pattern
			NotAvailable = 15 /// < N/A
		};

		//================================================================================================
		/// @class DiagnosticTroubleCode
		/// @brief A storage class for describing a complete DTC
		//================================================================================================
		class DiagnosticTroubleCode
		{
		public:
			/// @brief Constructor for a DTC, sets default values at construction time
			DiagnosticTroubleCode() = default;

			/// @brief Constructor for a DTC, sets all values explicitly
			/// @param[in] spn The suspect parameter number
			/// @param[in] fmi The failure mode indicator
			/// @param[in] lamp The J1939 lamp status. Set to `None` if you don't care about J1939
			DiagnosticTroubleCode(std::uint32_t spn, FailureModeIdentifier fmi, LampStatus lamp);

			/// @brief A useful way to compare DTC objects to each other for equality
			/// @param[in] obj The "rhs" of the comparison
			/// @returns `true` if the SPN and FMI match. The lamp is not compared, because it does not identify a DTC
			bool operator==(const DiagnosticTroubleCode &obj) const;

			/// @brief Returns the occurrence count, which will be kept track of by the protocol
			/// @returns The occurrence count (0 to 126 with 127 being not available)
			std::uint8_t get_occurrence_count() const;

			/// @brief Returns the suspect parameter number
			/// @returns The suspect parameter number
			std::uint32_t get_suspect_parameter_number() const;

			/// @brief Returns the failure mode indicator
			/// @returns The failure mode indicator
			FailureModeIdentifier get_failure_mode_identifier() const;

		private:
			friend class DiagnosticProtocol; ///< Allows the protocol to set the occurrence count
			std::uint32_t suspectParameterNumber = 0xFFFFFFFF; ///< This 19-bit number is used to identify the item for which diagnostics are being reported
			FailureModeIdentifier failureModeIdentifier = FailureModeIdentifier::ConditionExists; ///< The FMI defines the type of failure detected in the sub-system identified by an SPN
			LampStatus lampState = LampStatus::None; ///< The J1939 lamp state for this DTC
			std::uint8_t occurrenceCount = 0; ///< Number of times the DTC has been active (0 to 126 with 127 being not available)
		};

		/// @brief The constructor for this protocol
		/// @param[in] internalControlFunction The internal control function that owns this protocol and will be used to send messages
		/// @param[in] networkType The type of diagnostic network that this protocol will reflect
		DiagnosticProtocol(std::shared_ptr<InternalControlFunction> internalControlFunction,
		                   NetworkType networkType = NetworkType::ProprietaryNetwork1);

		/// @brief The destructor for this protocol
		~DiagnosticProtocol();

		/// @brief The protocol's initializer function
		/// @returns true if the protocol was initialized, false if it was already initialized
		bool initialize();

		/// @brief Returns if the protocol has been initialized
		/// @returns true if the protocol has been initialized, otherwise false
		bool get_initialized() const;

		/// @brief The protocol's terminate function
		void terminate();

		/// @brief Updates the diagnostic protocol
		void update();

		/// @brief Enables the protocol to run in J1939 mode instead of ISO11783 mode
		/// @details See ISO11783-12 and J1939-73 for a complete explanation of the differences
		/// @param[in] value The desired mode. `true` for J1939 mode, `false` for ISO11783 mode
		void set_j1939_mode(bool value);

		/// @brief Returns `true` if the protocol is in J1939 mode instead of ISO11783 mode, `false` if using ISO11783 mode
		/// @returns `true` if the protocol is in J1939 mode instead of ISO11783 mode, `false` if using ISO11783 mode
		bool get_j1939_mode() const;

		/// @brief Sets whether the CF supports DM2 and DM3 (previously active DTCs). If not, requests for them
		/// are not answered by this protocol, so a destination specific request gets a NACK.
		/// @param[in] supported `true` to answer DM2 and DM3 requests (the default), `false` to NACK them
		void set_previously_active_dtc_messages_supported(bool supported);

		/// @brief Returns whether the CF supports DM2 and DM3 (previously active DTCs)
		/// @returns `true` if DM2 and DM3 requests are answered, otherwise `false`
		bool get_previously_active_dtc_messages_supported() const;

		/// @brief Use this interface to configure your CF's functionalities.
		/// This info will be reported to any ECU that requests it and you are
		/// required to support it on an ISOBUS.
		/// @note By default, this interface will only report that your ECU is a
		/// "Minimum Control Function".
		ControlFunctionFunctionalities ControlFunctionFunctionalitiesMessageInterface;

		/// @brief Clears the list of active DTCs and makes them all inactive
		void clear_active_diagnostic_trouble_codes();

		/// @brief Clears the list of inactive DTCs and clears occurrence counts
		void clear_inactive_diagnostic_trouble_codes();

		/// @brief Clears all previously configured software ID fields set with set_software_id_field
		void clear_software_id_fields();

		/// @brief Sets one of the ECU identification strings for the ECU ID message
		/// @details See ECUIdentificationFields for a brief description of the fields
		/// @note The fields in this message are optional and separated by an ASCII "*". It is not necessary to include parametric
		/// data for all fields. Any additional ECU identification fields defined in the future will be appended at the end.
		/// @attention Only use HardwareID when not in J1939 mode.
		/// @param[in] field The field to set
		/// @param[in] value The string value associated with the ECU ID field. It must not contain the "*" delimiter or a control character. HardwareID may contain "#", as in the AEF database format "<number>#<model>".
		/// @returns true if the value was set, false if the field or value is invalid
		bool set_ecu_id_field(ECUIdentificationFields field, const std::string &value);

		/// @brief Adds a DTC to the active list, or removes one from the active list
		/// @details When you call this function with a DTC and `true`, it will be added to the DM1 message.
		/// When you call it with a DTC and `false` it will be moved to the inactive list.
		/// If you get `false` as a return value, either the DTC was already in the target state or the data was not valid
		/// @param[in] dtc A diagnostic trouble code whose state should be altered
		/// @param[in] active Sets if the DTC is currently active or not
		/// @returns True if the DTC was added/removed from the list or the lamp of an active DTC changed, false if DTC was not valid or target state is invalid
		bool set_diagnostic_trouble_code_active(const DiagnosticTroubleCode &dtc, bool active);

		/// @brief Returns if a DTC is active
		/// @param[in] dtc A diagnostic trouble code whose state should be altered
		/// @returns `true` if the DTC was in the active list
		bool get_diagnostic_trouble_code_active(const DiagnosticTroubleCode &dtc);

		/// @brief Sets the product ID code used in the diagnostic protocol "Product Identification" message (PGN 0xFC8D)
		/// @details The product identification code, as assigned by the manufacturer, corresponds with the number on the
		/// type plate of a product. For vehicles, this number can be the same as the VIN. For stand-alone systems, such as VTs,
		/// this number can be the same as the ECU ID number. The combination of the product identification code and brand shall
		/// make the product globally unique.
		/// @param value The ascii product identification code, up to 50 characters long, without a "*" or a control character
		/// @returns true if the value was set, false if the string is too long or contains a "*" or a control character
		bool set_product_identification_code(const std::string &value);

		/// @brief Sets the product identification brand used in the diagnostic protocol "Product Identification" message (PGN 0xFC8D)
		/// @details The product identification brand specifies the brand of a product. The combination of the product ID code and brand
		/// shall make the product unique in the world.
		/// @param value The ascii product brand, up to 50 characters long, without a "*" or a control character
		/// @returns true if the value was set, false if the string is too long or contains a "*" or a control character
		bool set_product_identification_brand(const std::string &value);

		/// @brief Sets the product identification model used in the diagnostic protocol "Product Identification" message (PGN 0xFC8D)
		/// @details The product identification model specifies a unique product within a brand.
		/// @param value The ascii model string, up to 50 characters, without a "*" or a control character
		/// @returns true if the value was set, false if the string is too long or contains a "*" or a control character
		bool set_product_identification_model(const std::string &value);

		/// @brief Sets the diagnostic protocols that this control function supports in addition to ISO 11783,
		/// reported in the "Diagnostic Protocol Identification" message (PGN 0xFD32)
		/// @details By default none are reported in ISO 11783 mode (ISO 11783-12:2019, A.6). In J1939 mode
		/// J1939-73 is always reported as well.
		/// @param[in] protocols The protocols, a combination of DiagnosticProtocolIdentificationBit values
		void set_additional_diagnostic_protocols(std::uint8_t protocols);

		/// @brief Returns the value sent in the "Diagnostic Protocol Identification" message (PGN 0xFD32)
		/// @returns The additional diagnostic protocols, plus J1939-73 in J1939 mode
		std::uint8_t get_diagnostic_protocol_identification() const;

		/// @brief Sets the certification data of the "ISOBUS Compliance Certification" message (PGN 0xFD42, ISO 11783-7)
		/// @details The message is sent in the format of the 3rd and later editions of ISO 11783-7 (SPN 7446).
		/// Until this is called, every field is sent as "not available".
		/// @param[in] year The year of the compliance test protocol the certification test was performed to, 2000 to 2061
		/// @param[in] revision The revision of that test protocol within the year, 0 to 30
		/// @param[in] laboratoryType The approving body of the certification laboratory
		/// @param[in] laboratoryID The manufacturer code of the laboratory, or of this ECU when it is self-certified, 0 to 2047
		/// @param[in] referenceNumber The certification reference number assigned by the laboratory
		/// @returns true if the values were set, false if any of them is out of range
		bool set_compliance_certification(std::uint16_t year,
		                                  std::uint8_t revision,
		                                  CertificationLaboratoryType laboratoryType,
		                                  std::uint16_t laboratoryID,
		                                  std::uint16_t referenceNumber);

		/// @brief Adds an ascii string to this internal control function's software ID
		/// @details Use this to identify the software version of your application.
		/// Separate fields will be transmitted with a `*` delimeter.
		/// For example, if your main application's version is 1.00, and you have a bootloader
		/// that is version 2.00, you could set field `0` to be "App v1.00" and
		/// field `1` to be "Bootloader v2.00", and it will be transmitted on request as:
		/// "App v1.00*Bootloader v2.00*" in accordance with ISO 11783-12
		/// You can clear a field by setting it to "". Cleared fields at the end of the list are removed, so they aren't sent.
		/// @param[in] index The field index to set, 0 to 124, as the message has at most 125 fields (ISO 11783-12:2019 A.3)
		/// @param[in] value The software ID string to add. It must not contain the "*" delimiter or a control character.
		/// @returns true if the value was set, false if the index is out of range, the value contains a "*" or a control character,
		/// or the software ID would be longer than 200 characters counting the "*" after each field (ISO 11783-12:2019 A.4)
		bool set_software_id_field(std::uint32_t index, const std::string &value);

		/// @brief Informs the diagnostic protocol that you are going to suspend broadcasts
		/// @details When you call this, DM1 and other broadcasts that come from this protocol will be stopped for the duration specified.
		/// @param[in] suspendTime_seconds If you know the time for which broadcasts will be suspended, put it here, otherwise 0xFFFF
		/// @returns `true` if the message was sent, otherwise `false`
		bool suspend_broadcasts(std::uint16_t suspendTime_seconds = 0xFFFF);

		/// @brief Gets the current broadcast state for the connected network type
		/// @returns True if broadcasts are currently allowed, false if broadcasts are suspended for the connected network
		bool get_broadcast_state() const;

	private:
		/// @brief Outcome of processing a batch of pending PGN requests
		enum class PendingRequestResult
		{
			NoRequests, ///< No reply was needed
			Sent, ///< All replies were accepted for transmission
			Retry ///< At least one reply still needs to be sent
		};

		/// @brief Lists the different lamps in J1939-73
		enum class Lamps
		{
			MalfunctionIndicatorLamp, ///< The "MIL"
			RedStopLamp, ///< The "RSL"
			AmberWarningLamp, ///< The "AWL"
			ProtectLamp ///< The engine protect lamp
		};

		/// @brief Enumerates lamp flash states in J1939
		enum class FlashState
		{
			Solid, ///< Solid / no flash
			Slow, ///< Slow flash
			Fast ///< Fast flash
		};

		/// @brief The DM22 multiplexer bytes. All bytes not given a value here are reserved by SAE
		enum class DM22ControlByte : std::uint8_t
		{
			RequestToClearPreviouslyActiveDTC = 0x01, ///< Clear a previously active DTC
			PositiveAcknowledgeOfPreviouslyActiveDTCClear = 0x02, ///< ACK for clearing a previously active DTC
			NegativeAcknowledgeOfPreviouslyActiveDTCClear = 0x03, ///< NACK for clearing a previously active DTC
			RequestToClearActiveDTC = 0x11, ///< Clear an active DTC
			PositiveAcknowledgeOfActiveDTCClear = 0x12, ///< ACK clearing an active DTC
			NegativeAcknowledgeOfActiveDTCClear = 0x13 ///< NACK clearing an active DTC
		};

		/// @brief The negative acknowledge (NACK) reasons for a DM22 message
		enum class DM22NegativeAcknowledgeIndicator : std::uint8_t
		{
			General = 0x00, ///< General negative acknowledge
			AccessDenied = 0x01, ///< Security denied access
			UnknownOrDoesNotExist = 0x02, ///< The DTC is unknown or does not exist
			DTCNoLongerPreviouslyActive = 0x03, ///< The DTC in in the active list but it was requested to clear from inactive list
			DTCNoLongerActive = 0x04 ///< DTC is inactive, not active, but active was requested to be cleared
		};

		/// @brief A structure to hold data about DM22 responses we need to send
		struct DM22Data
		{
			std::shared_ptr<ControlFunction> destination; ///< Destination for the DM22 message
			std::uint32_t suspectParameterNumber; ///< SPN of the DTC for the DM22
			std::uint8_t failureModeIdentifier; ///< FMI of the DTC for the DM22
			std::uint8_t nackIndicator; ///< The NACK reason, if applicable
			bool clearActive; ///< true if the DM22 was for an active DTC, false for previously active
			bool nack; ///< true if we are sending a NACK instead of PACK. Determines if we use nackIndicator
		};

		/// @brief Moves the periodic DM1 schedule on by one period, without adding the update latency
		void schedule_next_dm1();

		static constexpr std::uint32_t DM_MAX_FREQUENCY_MS = 1000; ///< You are technically allowed to send more than this under limited circumstances, but a hard limit saves 4 RAM bytes per DTC and has BAM benefits
		static constexpr std::uint32_t ADDRESS_VIOLATION_CLEAR_TIME_MS = 10500; ///< The address violation DTC becomes inactive this long after the last violation (the AEF conformance test expects 10 to 11 s)
		static constexpr std::uint32_t DM13_HOLD_SIGNAL_TRANSMIT_INTERVAL_MS = 5000; ///< Defined in 5.7.13.13 SPN 1236
		static constexpr std::uint32_t DM13_TIMEOUT_MS = 6000; ///< The timeout in 5.7.13 after which nodes shall revert back to the normal broadcast state
		static constexpr std::uint16_t MAX_PAYLOAD_SIZE_BYTES = 1785; ///< DM 1 and 2 are limited to the BAM message max, because ETP does not allow global destinations
		static constexpr std::uint16_t MAX_DM13_CUSTOM_SUSPEND_TIME_MS = 64255; ///< The max valid value for a DM13 suspension time in milliseconds
		static constexpr std::uint8_t DM_PAYLOAD_BYTES_PER_DTC = 4; ///< The number of payload bytes per DTC that gets encoded into the messages
		static constexpr std::uint8_t PRODUCT_IDENTIFICATION_MAX_STRING_LENGTH = 50; ///< The max string length allowed in the fields of product ID, as defined in ISO 11783-12
		static constexpr std::uint8_t DM13_NUMBER_OF_J1939_NETWORKS = 11; ///< The number of networks in DM13 that are set aside for J1939
		static constexpr std::uint8_t DM13_NETWORK_BITMASK = 0x03; ///< Used to mask the network SPN values
		static constexpr std::uint8_t DM13_BITS_PER_NETWORK = 2; ///< Number of bits for the network SPNs

		/// @brief A utility function to get the CAN representation of a FlashState
		/// @param flash The flash state to convert
		/// @returns The two bit lamp state for CAN
		std::uint8_t convert_flash_state_to_byte(FlashState flash) const;

		/// @brief This is a way to find the overall lamp states to report
		/// @details This searches the active DTC list to find if a lamp is on or off, and to find the overall flash state for that lamp.
		/// Basically, since the lamp states are global to the CAN message, we need a way to resolve the "total" lamp state from the list.
		/// @param[in] targetLamp The lamp to find the status of
		/// @param[out] flash How the lamp should be flashing
		/// @param[out] lampOn If the lamp state is on for any DTC
		void get_active_list_lamp_state_and_flash_state(Lamps targetLamp, FlashState &flash, bool &lampOn) const;

		/// @brief This is a way to find the overall lamp states to report
		/// @details This searches the inactive DTC list to find if a lamp is on or off, and to find the overall flash state for that lamp.
		/// Basically, since the lamp states are global to the CAN message, we need a way to resolve the "total" lamp state from the list.
		/// @param[in] targetLamp The lamp to find the status of
		/// @param[out] flash How the lamp should be flashing
		/// @param[out] lampOn If the lamp state is on for any DTC
		void get_inactive_list_lamp_state_and_flash_state(Lamps targetLamp, FlashState &flash, bool &lampOn) const;

		/// @brief A callback function used to consume address violation events and activate a DTC
		/// as required in ISO11783-5.
		/// @param[in] affectedControlFunction The control function affected by an address violation
		void on_address_violation(std::shared_ptr<InternalControlFunction> affectedControlFunction);

		/// @brief Sends a DM1 encoded CAN message
		/// @returns true if no retry is needed, otherwise false
		bool send_diagnostic_message_1();

		/// @brief Sends a DM2 encoded CAN message
		/// @returns true if no retry is needed, otherwise false
		bool send_diagnostic_message_2();

		/// @brief Sends a message that identifies which diagnostic protocols are supported
		/// @returns true if the message was sent, otherwise false
		bool send_diagnostic_protocol_identification() const;

		/// @brief Sends the ISOBUS compliance certification message (PGN 0xFD42)
		/// @returns true if the message was sent, otherwise false
		bool send_compliance_certification() const;

		/// @brief Sends the DM13 to alert network devices of impending suspended broadcasts
		/// @param suspendTime_seconds The number of seconds that the broadcast will be suspended for
		/// @returns `true` if the message was sent, otherwise `false`
		bool send_dm13_announce_suspension(std::uint16_t suspendTime_seconds) const;

		/// @brief Remembers who asked for a PGN so the reply can go to them
		/// @param[in] parameterGroupNumber The requested PGN
		/// @param[in] destination Who to reply to, or nullptr for the global address
		void queue_pending_request(std::uint32_t parameterGroupNumber, std::shared_ptr<ControlFunction> destination);

		/// @brief Sends a reply for a PGN to everyone that is waiting for it
		/// @details A multi-frame reply goes to each requester. Requesters whose send fails stay queued for the retry.
		/// @param[in] parameterGroupNumber The PGN to send
		/// @param[in] buffer The message data
		/// @returns The result of processing the pending requests
		PendingRequestResult send_to_pending_requesters(std::uint32_t parameterGroupNumber, const std::vector<std::uint8_t> &buffer);

		/// @brief Sends the ECU ID message
		/// @returns true if no retry is needed, otherwise false
		bool send_ecu_identification();

		/// @brief Sends the product identification message (PGN 0xFC8D)
		/// @returns true if no retry is needed, otherwise false
		bool send_product_identification();

		/// @brief Sends the software ID message
		/// @returns true if no retry is needed, otherwise false
		bool send_software_identification();

		/// @brief Processes any DM22 responses from the queue
		/// @details We queue responses so that we can do Tx retries if needed
		/// @returns true if queue was completely processed, false if messages remain that could not be sent
		bool process_all_dm22_responses();

		/// @brief A generic way for a protocol to process a received message
		/// @param[in] message A received CAN message
		void process_message(const CANMessage &message);

		/// @brief A generic way for a protocol to process a received message
		/// @param[in] message A received CAN message
		/// @param[in] parent Provides the context to the actual TP manager object
		static void process_message(const CANMessage &message, void *parent);

		/// @brief Parses out the DM13 J1939 network states from a CAN message
		/// @param[in] message The message to parse from
		/// @returns `true` if the message was parsed, `false` if the message was invalid
		bool parse_j1939_network_states(const CANMessage &message);

		/// @brief Handles PGN requests for the diagnostic protocol
		/// @param[in] parameterGroupNumber The PGN being requested
		/// @param[in] requestingControlFunction The control function that is requesting the PGN
		/// @param[in] destinationControlFunction Where the request was sent, nullptr for a global request
		/// @param[out] acknowledge Tells the PGN request protocol if it should respond to the request
		/// @param[out] acknowledgementType The type of acknowledgement to send to the requestor
		/// @returns true if any callback was able to handle the PGN request
		bool process_parameter_group_number_request(std::uint32_t parameterGroupNumber,
		                                            std::shared_ptr<ControlFunction> requestingControlFunction,
		                                            std::shared_ptr<ControlFunction> destinationControlFunction,
		                                            bool &acknowledge,
		                                            AcknowledgementType &acknowledgementType);

		/// @brief Checks that a value can be used as a field in the identification messages
		/// @param[in] value The value to check
		/// @returns true if the value contains neither the "*" field delimiter nor a control character (0x00 to 0x1F, 0x7F to 0x9F)
		static bool is_valid_identification_field(const std::string &value);

		// @brief Handles PGN requests for the diagnostic protocol
		/// @param[in] parameterGroupNumber The PGN being requested
		/// @param[in] requestingControlFunction The control function that is requesting the PGN
		/// @param[in] destinationControlFunction Where the request was sent, nullptr for a global request
		/// @param[out] acknowledge Tells the PGN request protocol if it should respond to the request
		/// @param[out] acknowledgementType The type of acknowledgement to send to the requestor
		/// @param[in] parentPointer Generic context variable, usually a pointer to the class that the callback was registered for
		/// @returns true if any callback was able to handle the PGN request
		static bool process_parameter_group_number_request(std::uint32_t parameterGroupNumber,
		                                                   std::shared_ptr<ControlFunction> requestingControlFunction,
		                                                   std::shared_ptr<ControlFunction> destinationControlFunction,
		                                                   bool &acknowledge,
		                                                   AcknowledgementType &acknowledgementType,
		                                                   void *parentPointer);

		/// @brief A generic callback for a the class to process flags from the `ProcessingFlags`
		/// @param[in] flag The flag to process
		/// @param[in] parentPointer A generic context pointer to reference a specific instance of this protocol in the callback
		static void process_flags(std::uint32_t flag, void *parentPointer);

		std::shared_ptr<InternalControlFunction> myControlFunction; ///< The internal control function that this protocol will send from
		std::map<std::uint32_t, std::vector<std::shared_ptr<isobus::ControlFunction>>> pendingRequests; ///< Keeps track of who is waiting for a reply to each pending PGN request
		Mutex pendingRequestsMutex; ///< Requests arrive on the network thread and are answered from update()
		EventCallbackHandle addressViolationEventHandle; ///< Stores the handle from registering for address violation events
		NetworkType networkType; ///< The diagnostic network type that this protocol will use
		std::vector<DiagnosticTroubleCode> activeDTCList; ///< Keeps track of all the active DTCs
		std::vector<DiagnosticTroubleCode> inactiveDTCList; ///< Keeps track of all the previously active DTCs
		mutable Mutex dtcMutex; ///< Protects the DTC lists, the DM22 response queue and the DM13 broadcast state, which the network thread and the application both use
		std::vector<DM22Data> dm22ResponseQueue; ///< Maintaining a list of DM22 responses we need to send to allow for retrying in case of Tx failures
		std::vector<std::string> ecuIdentificationFields; ///< Stores the ECU ID fields so we can transmit them when ECU ID's PGN is requested
		std::vector<std::string> softwareIdentificationFields; ///< Stores the Software ID fields so we can transmit them when the PGN is requested
		ProcessingFlags txFlags; ///< An instance of the processing flags to handle retries of some messages
		std::string productIdentificationCode; ///< The product identification code for sending the product identification message
		std::string productIdentificationBrand; ///< The product identification brand for sending the product identification message
		std::string productIdentificationModel; ///< The product identification model name for sending the product identification message
		std::uint8_t additionalDiagnosticProtocols = 0; ///< The diagnostic protocols supported in addition to ISO 11783, see DiagnosticProtocolIdentificationBit
		std::uint8_t certificationYear = 0x3F; ///< The compliance certification year, as years since 2000, or 0x3F for not available
		std::uint8_t certificationRevision = 0x1F; ///< The compliance certification revision, or 0x1F for not available
		CertificationLaboratoryType certificationLaboratoryType = CertificationLaboratoryType::NotAvailable; ///< The approving body of the certification laboratory
		std::uint16_t certificationLaboratoryID = 0x7FF; ///< The manufacturer code of the certification laboratory, or 0x7FF for not available
		std::uint16_t certificationReferenceNumber = 0xFFFF; ///< The certification reference number
		std::uint32_t lastDM1SentTimestamp = 0; ///< A timestamp in milliseconds of when the last periodic DM1 was due
		std::uint32_t lastDM13ReceivedTimestamp = 0; ///< A timestamp in milliseconds when we last got a DM13 message
		std::uint32_t lastAddressViolationTimestamp_ms = 0; ///< A timestamp in milliseconds of the last address violation
		std::uint32_t addressViolationSPN = 0; ///< The SPN of the active address violation DTC
		std::uint16_t customDM13SuspensionTime = 0; ///< If using a non-standard DM13 suspension time, this tracks that duration in milliseconds
		bool broadcastState = true; ///< Bitfield for tracking the network broadcast state for DM13
		bool noFaultsDM1Pending = false; ///< Set when the last active DTC clears, so one DM1 with no faults goes out at the next 1 s tick
		bool j1939Mode = false; ///< Tells the protocol to operate according to J1939 instead of ISO11783
		bool previouslyActiveDTCMessagesSupported = true; ///< Tells if DM2 and DM3 requests are answered
		bool addressViolationActive = false; ///< Tells if the address violation DTC is active
		bool initialized = false; ///< Stores if the interface has been initialized
	};
}

#endif // ISOBUS_DIAGNOSTIC_PROTOCOL_HPP
