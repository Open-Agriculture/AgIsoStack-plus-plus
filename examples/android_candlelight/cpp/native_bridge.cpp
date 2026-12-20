//================================================================================================
/// @file native_bridge.cpp
///
/// @brief JNI glue between the test app and AndroidCandleLightPlugin, run through
/// CANHardwareInterface like a real app would.
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/candlelight_android_plugin.hpp"
#include "isobus/isobus/can_stack_logger.hpp"

#include <android/log.h>
#include <jni.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

/// @brief Sends the stack's log to logcat, tag AgIsoStack
class LogcatLogger : public isobus::CANStackLogger
{
public:
	void sink_CAN_stack_log(LoggingLevel level, const std::string &text) override
	{
		__android_log_write(to_priority(level), "AgIsoStack", text.c_str());
	}

private:
	static int to_priority(LoggingLevel level)
	{
		switch (level)
		{
			case LoggingLevel::Debug:
				return ANDROID_LOG_DEBUG;
			case LoggingLevel::Info:
				return ANDROID_LOG_INFO;
			case LoggingLevel::Warning:
				return ANDROID_LOG_WARN;
			default:
				return ANDROID_LOG_ERROR;
		}
	}
};

/// @brief Runs one adapter and keeps what the screen shows
class CandleLightTest
{
public:
	/// @brief Opens the adapter on the app's USB file descriptor
	bool start(int fileDescriptor, std::uint32_t bitrate)
	{
		stop();
		frameCount = 0;
		bitCount = 0;
		startTime = std::chrono::steady_clock::now();
		haveDeviceTime = false;
		deviceElapsedUs = 0;
		{
			std::lock_guard<std::mutex> lock(framesMutex);
			newFrames.clear();
		}
		plugin = std::make_shared<isobus::AndroidCandleLightPlugin>(fileDescriptor, bitrate);
		isobus::CANHardwareInterface::set_number_of_can_channels(1);
		isobus::CANHardwareInterface::assign_can_channel_frame_handler(0, plugin);
		isobus::CANHardwareInterface::get_can_frame_received_event_dispatcher().add_unsafe_listener<CandleLightTest>(&CandleLightTest::on_frame, this);

		const bool started = isobus::CANHardwareInterface::start() && plugin->get_is_valid();
		if (!started)
		{
			stop();
		}
		return started;
	}

	/// @brief Stops the stack's threads and closes the plugin; the fd stays open
	void stop()
	{
		if (isobus::CANHardwareInterface::is_running())
		{
			isobus::CANHardwareInterface::stop();
		}
	}

	bool is_valid() const
	{
		return (nullptr != plugin) && plugin->get_is_valid();
	}

	std::string get_last_error() const
	{
		return (nullptr != plugin) ? plugin->get_last_error() : std::string();
	}

	std::uint64_t get_frame_count() const
	{
		return frameCount;
	}

	std::uint64_t get_bit_count() const
	{
		return bitCount;
	}

	/// @brief Returns the frames received since the last call, oldest first
	std::vector<std::string> take_frames()
	{
		std::lock_guard<std::mutex> lock(framesMutex);
		std::vector<std::string> frames(newFrames.begin(), newFrames.end());
		newFrames.clear();
		return frames;
	}

private:
	static constexpr std::size_t MAX_NEW_FRAMES = 100;

	static void on_frame(const isobus::CANMessageFrame &frame, CandleLightTest *self)
	{
		self->add_frame(frame);
	}

	static std::string format(double seconds, const isobus::CANMessageFrame &frame)
	{
		char text[80];
		int length = std::snprintf(text, sizeof(text), frame.isExtendedFrame ? "%8.2f  %08X [%u]" : "%8.2f       %03X [%u]", seconds, frame.identifier, frame.dataLength);
		for (std::uint8_t i = 0; (i < frame.dataLength) && (i < 8); i++)
		{
			length += std::snprintf(text + length, sizeof(text) - length, " %02X", frame.data[i]);
		}
		return text;
	}

	/// @brief Seconds since the first frame on the adapter's clock, or since start without one
	double elapsed_seconds(const isobus::CANMessageFrame &frame)
	{
		if (0 == frame.timestamp_us)
		{
			return std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count();
		}

		const std::uint32_t deviceTime = static_cast<std::uint32_t>(frame.timestamp_us);
		if (!haveDeviceTime)
		{
			haveDeviceTime = true;
			lastDeviceTime = deviceTime;
		}
		deviceElapsedUs += static_cast<std::uint32_t>(deviceTime - lastDeviceTime); // The 32 bit µs counter wraps every 71 minutes
		lastDeviceTime = deviceTime;
		return static_cast<double>(deviceElapsedUs) / 1000000.0;
	}

	void add_frame(const isobus::CANMessageFrame &frame)
	{
		frameCount++;
		bitCount += frame.get_number_bits_in_message();
		const std::string text = format(elapsed_seconds(frame), frame);
		std::lock_guard<std::mutex> lock(framesMutex);
		if (newFrames.size() >= MAX_NEW_FRAMES)
		{
			newFrames.pop_front();
		}
		newFrames.push_back(text);
	}

	std::shared_ptr<isobus::AndroidCandleLightPlugin> plugin; ///< Kept after stop for its last error
	std::atomic<std::uint64_t> frameCount = { 0 }; ///< Frames received since start
	std::atomic<std::uint64_t> bitCount = { 0 }; ///< Their bits on the bus, with average stuffing
	std::chrono::steady_clock::time_point startTime; ///< For adapters without timestamps
	bool haveDeviceTime = false; ///< lastDeviceTime is set
	std::uint32_t lastDeviceTime = 0; ///< Adapter clock of the last frame, µs
	std::uint64_t deviceElapsedUs = 0; ///< Adapter time since the first frame
	std::mutex framesMutex; ///< Guards newFrames
	std::deque<std::string> newFrames; ///< Not shown yet
};

static LogcatLogger logger;
static CandleLightTest test;

extern "C" JNIEXPORT jboolean JNICALL Java_org_openagriculture_candlelighttest_NativeBridge_start(JNIEnv *, jobject, jint fileDescriptor, jint bitrate)
{
	isobus::CANStackLogger::set_can_stack_logger_sink(&logger);
	isobus::CANStackLogger::set_log_level(isobus::CANStackLogger::LoggingLevel::Info);
	return test.start(fileDescriptor, static_cast<std::uint32_t>(bitrate)) ? JNI_TRUE : JNI_FALSE;
}

extern "C" JNIEXPORT void JNICALL Java_org_openagriculture_candlelighttest_NativeBridge_stop(JNIEnv *, jobject)
{
	test.stop();
}

extern "C" JNIEXPORT jboolean JNICALL Java_org_openagriculture_candlelighttest_NativeBridge_isValid(JNIEnv *, jobject)
{
	return test.is_valid() ? JNI_TRUE : JNI_FALSE;
}

extern "C" JNIEXPORT jstring JNICALL Java_org_openagriculture_candlelighttest_NativeBridge_lastError(JNIEnv *env, jobject)
{
	return env->NewStringUTF(test.get_last_error().c_str());
}

extern "C" JNIEXPORT jlong JNICALL Java_org_openagriculture_candlelighttest_NativeBridge_frameCount(JNIEnv *, jobject)
{
	return static_cast<jlong>(test.get_frame_count());
}

extern "C" JNIEXPORT jlong JNICALL Java_org_openagriculture_candlelighttest_NativeBridge_bitCount(JNIEnv *, jobject)
{
	return static_cast<jlong>(test.get_bit_count());
}

extern "C" JNIEXPORT jobjectArray JNICALL Java_org_openagriculture_candlelighttest_NativeBridge_takeFrames(JNIEnv *env, jobject)
{
	const std::vector<std::string> frames = test.take_frames();
	jobjectArray result = env->NewObjectArray(static_cast<jsize>(frames.size()), env->FindClass("java/lang/String"), nullptr);

	for (std::size_t i = 0; i < frames.size(); i++)
	{
		jstring text = env->NewStringUTF(frames[i].c_str());
		env->SetObjectArrayElement(result, static_cast<jsize>(i), text);
		env->DeleteLocalRef(text);
	}
	return result;
}
