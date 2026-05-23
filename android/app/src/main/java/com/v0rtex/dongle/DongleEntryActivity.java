package com.v0rtex.dongle;

import android.app.Activity;
import android.content.Intent;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbManager;
import android.os.Build;
import android.os.Bundle;
import android.util.Log;

/**
 * V0rtexOS Dongle — DongleEntryActivity
 *
 * A completely transparent (invisible) Activity whose only job is to receive
 * the USB_DEVICE_ATTACHED system broadcast, extract the UsbDevice object, and
 * hand it off to UsbSerialService before immediately finishing itself.
 *
 * The Activity is declared with Theme.NoDisplay so it never flashes on screen.
 * launchMode="singleTask" ensures only one instance exists if the user plugs
 * and unplugs rapidly.
 */
public class DongleEntryActivity extends Activity {

    private static final String TAG = "V0rtexEntry";

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);

        // Retrieve the UsbDevice that triggered this Activity.
        UsbDevice device = getIntent().getParcelableExtra(UsbManager.EXTRA_DEVICE);

        if (device == null) {
            Log.w(TAG, "USB_DEVICE_ATTACHED received but no UsbDevice in extras — ignoring.");
            finish();
            return;
        }

        Log.i(TAG, String.format(
                "Dongle attached: %s  VID=0x%04X  PID=0x%04X",
                device.getDeviceName(),
                device.getVendorId(),
                device.getProductId()
        ));

        // Build the service intent and pass the device along.
        Intent serviceIntent = new Intent(this, UsbSerialService.class);
        serviceIntent.putExtra(UsbManager.EXTRA_DEVICE, device);

        // On API 26+ foreground services must be started with startForegroundService().
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O) {
            startForegroundService(serviceIntent);
        } else {
            startService(serviceIntent);
        }

        // Transparent activity is no longer needed.
        finish();
    }
}
