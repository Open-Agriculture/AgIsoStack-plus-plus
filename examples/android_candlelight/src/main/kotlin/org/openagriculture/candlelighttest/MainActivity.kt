package org.openagriculture.candlelighttest

import android.app.Activity
import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.graphics.Typeface
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbInterface
import android.hardware.usb.UsbManager
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.util.TypedValue
import android.view.View
import android.view.WindowInsets
import android.widget.AdapterView
import android.widget.ArrayAdapter
import android.widget.Button
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.Spinner
import android.widget.TextView

/** One screen: connect to a candleLight adapter and show what it receives. */
class MainActivity : Activity() {
    private lateinit var usbManager: UsbManager
    private lateinit var devicesText: TextView
    private lateinit var stateText: TextView
    private lateinit var errorText: TextView
    private lateinit var rateText: TextView
    private lateinit var framesText: TextView
    private lateinit var connectButton: Button
    private lateinit var bitrateSpinner: Spinner

    private var device: UsbDevice? = null
    private var connection: UsbDeviceConnection? = null
    private var claimedInterface: UsbInterface? = null
    private var waitingForPermission = false
    private var bitrate = BITRATES[DEFAULT_BITRATE_INDEX]
    private val frames = ArrayDeque<String>()
    private var lastCount = 0L
    private var lastBits = 0L
    private var lastTime = 0L

    private val handler = Handler(Looper.getMainLooper())
    private val refresher = Runnable { onRefreshTick() }
    private val usbReceiver = object : BroadcastReceiver() {
        override fun onReceive(context: Context, intent: Intent) = onUsbBroadcast(intent)
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        usbManager = getSystemService(Context.USB_SERVICE) as UsbManager
        setContentView(buildLayout())

        val filter = IntentFilter(ACTION_USB_PERMISSION)
        filter.addAction(UsbManager.ACTION_USB_DEVICE_DETACHED)
        if (Build.VERSION.SDK_INT >= 33) {
            registerReceiver(usbReceiver, filter, Context.RECEIVER_NOT_EXPORTED)
        } else {
            registerReceiver(usbReceiver, filter)
        }
        connect(deviceExtra(intent) ?: findAdapter())
        handler.post(refresher)
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        connect(deviceExtra(intent) ?: findAdapter())
    }

    override fun onDestroy() {
        handler.removeCallbacks(refresher)
        disconnect()
        unregisterReceiver(usbReceiver)
        super.onDestroy()
    }

    /** Fixed controls and status at the top, the frame list scrolls below them. */
    private fun buildLayout(): LinearLayout {
        val layout = LinearLayout(this)
        layout.orientation = LinearLayout.VERTICAL
        layout.setPadding(32, 32, 32, 32)
        bitrateSpinner = Spinner(this)
        val bitrates = ArrayAdapter(this, android.R.layout.simple_spinner_item, BITRATES.map { "${it / 1000} kbit/s" })
        bitrates.setDropDownViewResource(android.R.layout.simple_spinner_dropdown_item)
        bitrateSpinner.adapter = bitrates
        bitrateSpinner.setSelection(DEFAULT_BITRATE_INDEX)
        bitrateSpinner.onItemSelectedListener = object : AdapterView.OnItemSelectedListener {
            override fun onItemSelected(parent: AdapterView<*>?, view: View?, position: Int, id: Long) = onBitrateSelected(position)
            override fun onNothingSelected(parent: AdapterView<*>?) {
                // The selection can't be cleared, so there's nothing to do
            }
        }
        devicesText = TextView(this)
        stateText = TextView(this)
        errorText = TextView(this)
        rateText = TextView(this)
        connectButton = Button(this)
        connectButton.setOnClickListener { onConnectClicked() }
        framesText = TextView(this)
        framesText.typeface = Typeface.MONOSPACE
        framesText.setTextSize(TypedValue.COMPLEX_UNIT_SP, FRAME_TEXT_SP) // One frame per line on a phone
        for (view in listOf(bitrateSpinner, devicesText, stateText, errorText, rateText, connectButton)) {
            layout.addView(view)
        }
        val scroll = ScrollView(this)
        scroll.addView(framesText)
        layout.addView(scroll, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f))

        val root = LinearLayout(this)
        root.addView(layout, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.MATCH_PARENT))
        root.setOnApplyWindowInsetsListener { view, insets -> padForSystemBars(view, insets) }
        return root
    }

    /** Keeps the content clear of the status bar, navigation bar and camera cutout. */
    private fun padForSystemBars(view: View, insets: WindowInsets): WindowInsets {
        if (Build.VERSION.SDK_INT >= 30) {
            val bars = insets.getInsets(WindowInsets.Type.systemBars() or WindowInsets.Type.displayCutout())
            view.setPadding(bars.left, bars.top, bars.right, bars.bottom)
        }
        return insets
    }

    /** Reconnects at the new bitrate if connected. */
    private fun onBitrateSelected(position: Int) {
        if (BITRATES[position] == bitrate) {
            return
        }
        bitrate = BITRATES[position]
        if (connection != null) {
            disconnect()
            connect(device ?: findAdapter())
        }
    }

    private fun onConnectClicked() {
        if (connection == null) connect(findAdapter()) else disconnect()
    }

    /** The first attached device with the candleLight vendor ID, whatever its product ID. */
    private fun findAdapter(): UsbDevice? =
        usbManager.deviceList.values.firstOrNull { it.vendorId == CANDLELIGHT_VENDOR_ID }

    private fun connect(adapter: UsbDevice?) {
        if (adapter == null || connection != null) {
            return
        }
        device = adapter
        if (usbManager.hasPermission(adapter)) {
            open(adapter)
            return
        }
        val flags = if (Build.VERSION.SDK_INT >= 31) PendingIntent.FLAG_MUTABLE else 0
        val request = Intent(ACTION_USB_PERMISSION).setPackage(packageName)
        waitingForPermission = true
        usbManager.requestPermission(adapter, PendingIntent.getBroadcast(this, 0, request, flags))
    }

    private fun open(adapter: UsbDevice) {
        val opened = usbManager.openDevice(adapter)
        if (opened == null) {
            errorText.text = "Last error: UsbManager.openDevice failed"
            return
        }
        val usbInterface = adapter.getInterface(0)
        if (!opened.claimInterface(usbInterface, true)) {
            opened.close()
            errorText.text = "Last error: claimInterface failed"
            return
        }
        connection = opened
        claimedInterface = usbInterface
        frames.clear()
        lastCount = 0
        lastBits = 0
        lastTime = SystemClock.elapsedRealtime()
        // The connection stays open until disconnect(), after native code stopped using the fd
        NativeBridge.start(opened.fileDescriptor, bitrate)
    }

    private fun disconnect() {
        NativeBridge.stop()
        val opened = connection ?: return
        claimedInterface?.let { opened.releaseInterface(it) }
        opened.close()
        connection = null
        claimedInterface = null
    }

    private fun onUsbBroadcast(intent: Intent) {
        val adapter = deviceExtra(intent)
        if (ACTION_USB_PERMISSION == intent.action) {
            waitingForPermission = false
            if (adapter != null && intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)) {
                open(adapter)
            } else {
                errorText.text = "Last error: USB permission denied"
            }
        } else if (UsbManager.ACTION_USB_DEVICE_DETACHED == intent.action &&
            adapter != null && adapter.deviceName == device?.deviceName
        ) {
            disconnect()
        }
    }

    private fun onRefreshTick() {
        refresh()
        handler.postDelayed(refresher, REFRESH_MS)
    }

    private fun refresh() {
        devicesText.text = usbManager.deviceList.values.joinToString("\n", "USB devices:\n") {
            String.format("  %04X:%04X %s %s", it.vendorId, it.productId, it.manufacturerName ?: "", it.productName ?: "")
        }
        stateText.text = when {
            waitingForPermission -> "State: waiting for USB permission"
            connection == null -> "State: disconnected"
            NativeBridge.isValid() -> "State: open at ${bitrate / 1000} kbit/s"
            else -> "State: not valid"
        }
        val error = NativeBridge.lastError()
        if (error.isNotEmpty() || connection != null) {
            errorText.text = "Last error: $error"
        }
        connectButton.text = if (connection == null) "Connect" else "Disconnect"

        val now = SystemClock.elapsedRealtime()
        val count = NativeBridge.frameCount()
        val bits = NativeBridge.bitCount()
        if (now > lastTime) {
            val load = (bits - lastBits) * 100000.0 / ((now - lastTime) * bitrate.toDouble())
            rateText.text = String.format("Frames/s: %d  Bus load: %.1f %%  (total %d)", (count - lastCount) * 1000 / (now - lastTime), load, count)
        }
        lastCount = count
        lastBits = bits
        lastTime = now

        for (frame in NativeBridge.takeFrames()) {
            frames.addFirst(frame)
        }
        while (frames.size > MAX_FRAMES) {
            frames.removeLast()
        }
        framesText.text = frames.joinToString("\n")
    }

    private fun deviceExtra(intent: Intent?): UsbDevice? =
        if (Build.VERSION.SDK_INT >= 33) {
            intent?.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
        } else {
            @Suppress("DEPRECATION")
            intent?.getParcelableExtra(UsbManager.EXTRA_DEVICE)
        }

    companion object {
        private const val ACTION_USB_PERMISSION = "org.openagriculture.candlelighttest.USB_PERMISSION"
        private const val CANDLELIGHT_VENDOR_ID = 0x1D50
        private val BITRATES = intArrayOf(125000, 250000, 500000, 1000000)
        private const val DEFAULT_BITRATE_INDEX = 1 // 250 kbit/s, ISOBUS
        private const val REFRESH_MS = 250L
        private const val MAX_FRAMES = 100
        private const val FRAME_TEXT_SP = 12f
    }
}
