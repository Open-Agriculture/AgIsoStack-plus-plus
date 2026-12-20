package org.openagriculture.candlelighttest

/** The native side: AndroidCandleLightPlugin run through CANHardwareInterface. */
object NativeBridge {
    init {
        System.loadLibrary("candlelight_test")
    }

    /** Opens the adapter on a UsbDeviceConnection's file descriptor; the caller keeps it open. */
    @JvmStatic external fun start(fileDescriptor: Int, bitrate: Int): Boolean

    /** Stops native use of the file descriptor; call before closing the connection. */
    @JvmStatic external fun stop()

    @JvmStatic external fun isValid(): Boolean

    @JvmStatic external fun lastError(): String

    @JvmStatic external fun frameCount(): Long

    /** Bits on the bus of the received frames, with average bit stuffing. */
    @JvmStatic external fun bitCount(): Long

    /** Frames received since the last call, oldest first. */
    @JvmStatic external fun takeFrames(): Array<String>
}
