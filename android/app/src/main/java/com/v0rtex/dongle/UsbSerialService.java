package com.v0rtex.dongle;

import android.app.Notification;
import android.app.NotificationChannel;
import android.app.NotificationManager;
import android.app.Service;
import android.content.Context;
import android.content.Intent;
import android.content.pm.ServiceInfo;
import android.hardware.usb.UsbConstants;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbEndpoint;
import android.hardware.usb.UsbInterface;
import android.hardware.usb.UsbManager;
import android.os.Build;
import android.os.IBinder;
import android.util.Log;

import org.json.JSONObject;

import java.io.IOException;
import java.io.InputStream;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.ScheduledFuture;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicLong;

/**
 * V0rtexOS Dongle — UsbSerialService  (EROFS/ISO edition)
 *
 * Foreground service that:
 *  1. Opens the USB Serial port on the attached ESP8266 dongle (115200 baud).
 *  2. Reads newline-delimited JSON frames from the serial stream.
 *  3. On {"action":"BOOT_LINUX"}: parses the embedded payload JSON to extract
 *     `iso_url` and `checksum_sha256`, then fires boot_v0rtex_erofs.sh.
 *  4. On {"status":"HEARTBEAT"}: resets the watchdog timer.
 *  5. On USB IOException OR heartbeat gap > 4000 ms: fires kill_v0rtex_erofs.sh,
 *     which unmounts the EROFS filesystem and wipes the ISO from RAM.
 *
 * Serial communication uses the raw Android USB Host API (bulk transfer +
 * CDC-ACM control transfers).  For production, substitute usb-serial-for-android
 * which abstracts CH340/CP2102/FTDI chip-specific init sequences.
 */
public class UsbSerialService extends Service {

    private static final String TAG      = "V0rtexUSB";
    private static final String CHAN_ID  = "v0rtex_dongle";
    private static final int    NOTIF_ID = 1;

    // Serial settings
    private static final int  BAUD_RATE        = 115200;
    private static final int  READ_TIMEOUT_MS  = 200;
    private static final int  READ_BUFFER_BYTES = 256;

    // Kill-switch: maximum heartbeat gap (ms)
    private static final long HEARTBEAT_TIMEOUT_MS = 4000L;

    // Shell and script paths on the rooted Android device
    private static final String SH_BIN      = "/system/bin/sh";
    private static final String BOOT_SCRIPT = "/data/local/tmp/boot_v0rtex_erofs.sh";
    private static final String KILL_SCRIPT = "/data/local/tmp/kill_v0rtex_erofs.sh";

    // -----------------------------------------------------------------------
    // State
    // -----------------------------------------------------------------------
    private UsbDeviceConnection usbConnection;
    private UsbEndpoint         bulkIn;
    private Thread              readerThread;

    private final AtomicBoolean running       = new AtomicBoolean(false);
    private final AtomicLong    lastHeartbeat = new AtomicLong(0);
    private       boolean       bootTriggered = false;

    private ScheduledExecutorService watchdogExecutor;
    private ScheduledFuture<?>       watchdogFuture;

    // -----------------------------------------------------------------------
    // Service lifecycle
    // -----------------------------------------------------------------------

    @Override
    public void onCreate() {
        super.onCreate();
        createNotificationChannel();
        Notification notif = buildNotification("Waiting for V0rtex dongle…");
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.UPSIDE_DOWN_CAKE) {
            startForeground(NOTIF_ID, notif, ServiceInfo.FOREGROUND_SERVICE_TYPE_SPECIAL_USE);
        } else {
            startForeground(NOTIF_ID, notif);
        }
    }

    @Override
    public int onStartCommand(Intent intent, int flags, int startId) {
        if (intent == null) { stopSelf(); return START_NOT_STICKY; }

        UsbDevice device = intent.getParcelableExtra(UsbManager.EXTRA_DEVICE);
        if (device == null) {
            Log.e(TAG, "No UsbDevice in intent — stopping.");
            stopSelf();
            return START_NOT_STICKY;
        }

        Log.i(TAG, "Starting EROFS serial listener for: " + device.getDeviceName());
        openSerialPort(device);
        return START_NOT_STICKY;
    }

    @Override
    public IBinder onBind(Intent intent) { return null; }

    @Override
    public void onDestroy() {
        triggerKillSwitch("Service destroyed");
        super.onDestroy();
    }

    // -----------------------------------------------------------------------
    // USB Serial — open bulk-IN endpoint + CDC-ACM line coding
    // -----------------------------------------------------------------------

    private void openSerialPort(UsbDevice device) {
        UsbManager mgr = (UsbManager) getSystemService(Context.USB_SERVICE);

        if (!mgr.hasPermission(device)) {
            Log.e(TAG, "No USB permission — cannot open serial port.");
            stopSelf();
            return;
        }

        usbConnection = mgr.openDevice(device);
        if (usbConnection == null) {
            Log.e(TAG, "openDevice() returned null.");
            stopSelf();
            return;
        }

        // Locate the first bulk-IN endpoint across all interfaces.
        bulkIn = null;
        outer:
        for (int i = 0; i < device.getInterfaceCount(); i++) {
            UsbInterface iface = device.getInterface(i);
            usbConnection.claimInterface(iface, true);
            for (int e = 0; e < iface.getEndpointCount(); e++) {
                UsbEndpoint ep = iface.getEndpoint(e);
                if (ep.getType() == UsbConstants.USB_ENDPOINT_XFER_BULK
                        && ep.getDirection() == UsbConstants.USB_DIR_IN) {
                    bulkIn = ep;
                    break outer;
                }
            }
        }

        if (bulkIn == null) {
            Log.e(TAG, "No bulk-IN endpoint found.");
            usbConnection.close();
            stopSelf();
            return;
        }

        // CDC-ACM SET_LINE_CODING: 115200 baud, 1 stop bit, no parity, 8 data bits.
        // bmRequestType = 0x21  (class, interface, host→device)
        // bRequest      = 0x20  (SET_LINE_CODING)
        byte[] lineCoding = {
            (byte) 0x00, (byte) 0xC2, (byte) 0x01, (byte) 0x00,  // 115200 LE
            (byte) 0x00,  // 1 stop bit
            (byte) 0x00,  // no parity
            (byte) 0x08   // 8 data bits
        };
        usbConnection.controlTransfer(0x21, 0x20, 0, 0, lineCoding, lineCoding.length, 200);

        // SET_CONTROL_LINE_STATE: raise DTR + RTS so the bridge chip activates.
        usbConnection.controlTransfer(0x21, 0x22, 0x03, 0, null, 0, 200);

        Log.i(TAG, "Serial port open at " + BAUD_RATE + " baud — EROFS boot mode.");
        updateNotification("Dongle connected — awaiting AUTHORIZED…");

        startWatchdog();
        startReaderThread();
    }

    // -----------------------------------------------------------------------
    // Reader thread — accumulates bytes into lines, dispatches to parseFrame()
    // -----------------------------------------------------------------------

    private void startReaderThread() {
        running.set(true);
        readerThread = new Thread(this::readLoop, "V0rtex-Reader");
        readerThread.setDaemon(true);
        readerThread.start();
    }

    private void readLoop() {
        byte[]        buf = new byte[READ_BUFFER_BYTES];
        StringBuilder sb  = new StringBuilder();

        while (running.get()) {
            int len;
            try {
                len = usbConnection.bulkTransfer(bulkIn, buf, buf.length, READ_TIMEOUT_MS);
            } catch (Exception ex) {
                Log.e(TAG, "USB read exception: " + ex.getMessage());
                triggerKillSwitch("USB IOException: " + ex.getMessage());
                return;
            }

            if (len <= 0) continue;     // timeout — try again

            for (int i = 0; i < len; i++) {
                char c = (char) (buf[i] & 0xFF);
                if (c == '\n') {
                    String line = sb.toString().trim();
                    sb.setLength(0);
                    if (!line.isEmpty()) parseFrame(line);
                } else {
                    sb.append(c);
                }
            }
        }
        Log.i(TAG, "Reader thread exiting.");
    }

    // -----------------------------------------------------------------------
    // JSON frame dispatcher
    // -----------------------------------------------------------------------

    /**
     * Parses one newline-delimited JSON frame from the ESP8266.
     *
     * Frame types:
     *   {"status":"AUTHORIZED","action":"BOOT_LINUX","payload":"<escaped-json>"}
     *   {"status":"HEARTBEAT","time":<millis>}
     *   {"status":"ERROR","msg":"..."}
     *
     * For AUTHORIZED frames the "payload" field is itself a JSON string
     * (whitespace-stripped by the firmware) containing at minimum:
     *   {"iso_url":"https://...","checksum_sha256":"<hex>", ...}
     */
    private void parseFrame(String line) {
        Log.d(TAG, "RX: " + line);
        try {
            JSONObject frame  = new JSONObject(line);
            String     status = frame.optString("status", "");

            switch (status) {

                case "AUTHORIZED": {
                    String action = frame.optString("action", "");
                    if (!"BOOT_LINUX".equals(action) || bootTriggered) break;

                    // The payload field is the cleaned config JSON string
                    // downloaded by the ESP8266 from GitHub.
                    String payloadStr = frame.optString("payload", "");
                    if (payloadStr.isEmpty()) {
                        Log.e(TAG, "AUTHORIZED frame has empty payload — ignoring.");
                        break;
                    }

                    // Extract only the SHA-256 token from the config.
                    // The ISO (2.6 GB) is pre-staged on device; we do NOT download it.
                    JSONObject config = new JSONObject(payloadStr);
                    String sha256 = config.optString("checksum_sha256", "");

                    if (sha256.isEmpty()) {
                        Log.e(TAG, "Config JSON missing checksum_sha256 — cannot validate ISO.");
                        break;
                    }

                    Log.i(TAG, "AUTHORIZED — SHA-256 token received, booting local EROFS ISO.");
                    bootTriggered = true;
                    updateNotification("V0rtexOS EROFS booting…");
                    triggerErofsParasiteBoot(sha256);
                    break;
                }

                case "HEARTBEAT": {
                    lastHeartbeat.set(System.currentTimeMillis());
                    Log.v(TAG, "Heartbeat at " + lastHeartbeat.get());
                    break;
                }

                case "ERROR": {
                    Log.e(TAG, "ESP8266 error: " + frame.optString("msg", "unknown"));
                    break;
                }

                default:
                    Log.w(TAG, "Unknown frame status: " + status);
            }

        } catch (Exception ex) {
            Log.w(TAG, "Frame parse error: " + ex.getMessage() + "  raw=" + line);
        }
    }

    // -----------------------------------------------------------------------
    // Heartbeat watchdog — fires kill switch if gap > HEARTBEAT_TIMEOUT_MS
    // -----------------------------------------------------------------------

    private void startWatchdog() {
        lastHeartbeat.set(System.currentTimeMillis());  // grace period
        watchdogExecutor = Executors.newSingleThreadScheduledExecutor();
        watchdogFuture   = watchdogExecutor.scheduleAtFixedRate(() -> {
            if (!running.get()) return;
            long gap = System.currentTimeMillis() - lastHeartbeat.get();
            if (gap > HEARTBEAT_TIMEOUT_MS) {
                Log.w(TAG, "Heartbeat timeout — gap=" + gap + " ms");
                triggerKillSwitch("Heartbeat timeout after " + gap + " ms");
            }
        }, HEARTBEAT_TIMEOUT_MS, 1000L, TimeUnit.MILLISECONDS);
    }

    // -----------------------------------------------------------------------
    // EROFS Parasite Boot — execute boot_v0rtex_erofs.sh
    // -----------------------------------------------------------------------

    /**
     * Executes the boot script in a daemon thread, passing only the SHA-256
     * token received from the dongle.  The ISO (2.6 GB) is pre-staged on the
     * device at /data/local/tmp/v0rtex_os.iso — it is never downloaded at runtime.
     *
     * Script signature:
     *   boot_v0rtex_erofs.sh "<sha256_expected>"
     *
     * @param sha256  Expected SHA-256 hex digest for local ISO validation.
     */
    private void triggerErofsParasiteBoot(final String sha256) {
        new Thread(() -> {
            try {
                // Single-quote-escape the SHA-256 to be safe inside sh -c
                String safeSha256 = sha256.replace("'", "'\\''");

                String cmd = SH_BIN + " " + BOOT_SCRIPT
                           + " '" + safeSha256 + "'";

                Log.i(TAG, "Executing EROFS local boot (ISO pre-staged on device).");

                Process proc = new ProcessBuilder(SH_BIN, "-c", cmd)
                        .redirectErrorStream(true)
                        .start();

                // Drain output to logcat line by line
                try (InputStream is = proc.getInputStream()) {
                    byte[] outBuf = is.readAllBytes();
                    if (outBuf.length > 0) {
                        Log.i(TAG, "boot_v0rtex_erofs output:\n" + new String(outBuf));
                    }
                }

                int exit = proc.waitFor();
                Log.i(TAG, "boot_v0rtex_erofs.sh exited — code=" + exit);

            } catch (IOException | InterruptedException ex) {
                Log.e(TAG, "Boot script launch failed: " + ex.getMessage());
            }
        }, "V0rtex-BootThread").start();
    }

    // -----------------------------------------------------------------------
    // Kill switch — idempotent, thread-safe
    // -----------------------------------------------------------------------

    /**
     * Stops the serial reader, cancels the watchdog, then synchronously
     * executes kill_v0rtex_erofs.sh which:
     *   • Kills the chroot/proot PID
     *   • Lazy-unmounts EROFS + pseudo-filesystems
     *   • Detaches loop device
     *   • Wipes the ISO from RAM via rm -f
     *
     * @param reason  Human-readable reason for logcat.
     */
    private synchronized void triggerKillSwitch(String reason) {
        if (!running.compareAndSet(true, false)) return;  // already stopping

        Log.w(TAG, "KILL SWITCH: " + reason);
        updateNotification("Kill switch — wiping EROFS from RAM…");

        if (watchdogFuture   != null) watchdogFuture.cancel(false);
        if (watchdogExecutor != null) watchdogExecutor.shutdownNow();

        try { if (usbConnection != null) usbConnection.close(); }
        catch (Exception ignored) { }

        // Run the kill script synchronously — must finish before we stop
        try {
            Process proc = new ProcessBuilder(SH_BIN, KILL_SCRIPT)
                    .redirectErrorStream(true)
                    .start();
            byte[] out = proc.getInputStream().readAllBytes();
            if (out.length > 0) Log.i(TAG, "kill_v0rtex_erofs output:\n" + new String(out));
            proc.waitFor();
            Log.i(TAG, "Kill script finished.");
        } catch (IOException | InterruptedException ex) {
            Log.e(TAG, "Kill script error: " + ex.getMessage());
        }

        bootTriggered = false;
        stopSelf();
    }

    // -----------------------------------------------------------------------
    // Foreground notification helpers
    // -----------------------------------------------------------------------

    private void createNotificationChannel() {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O) {
            NotificationChannel ch = new NotificationChannel(
                    CHAN_ID, "V0rtexOS Dongle", NotificationManager.IMPORTANCE_LOW);
            ch.setDescription("EROFS USB Serial monitoring service");
            ((NotificationManager) getSystemService(Context.NOTIFICATION_SERVICE))
                    .createNotificationChannel(ch);
        }
    }

    @SuppressWarnings("deprecation")
    private Notification buildNotification(String text) {
        Notification.Builder b = (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O)
                ? new Notification.Builder(this, CHAN_ID)
                : new Notification.Builder(this);
        return b.setContentTitle("V0rtexOS Dongle (EROFS)")
                .setContentText(text)
                .setSmallIcon(android.R.drawable.ic_lock_lock)
                .setOngoing(true)
                .build();
    }

    private void updateNotification(String text) {
        ((NotificationManager) getSystemService(Context.NOTIFICATION_SERVICE))
                .notify(NOTIF_ID, buildNotification(text));
    }
}
