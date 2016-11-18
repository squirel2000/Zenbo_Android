package com.asus.robot.motionservice;

import android.Manifest;
import android.app.Activity;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.os.Bundle;
import android.support.annotation.NonNull;
import android.util.Log;

import com.asus.robotframework.API.RobotAPI;
import com.asus.robotframework.API.RobotFace;

/**
 * Created by Justin_Liang on 2016/9/8.
 */
public class GetPermissionGranted extends Activity{

    private final String TAG = getClass().getName();

    private static final int REQUEST_READ_EXTERNAL_PERMISSION = 1;
    private String[] permissions = new String[] {
            Manifest.permission.READ_EXTERNAL_STORAGE,
            Manifest.permission.WRITE_EXTERNAL_STORAGE
    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        RobotAPI mRobotAPI = new RobotAPI(getApplicationContext());
        mRobotAPI.robot.setExpression(RobotFace.HIDEFACE);

        Log.i(TAG, "onCreate: ");

    }

    @Override
    protected void onStart() {
        super.onStart();
        requestPermission();
    }

    private void requestPermission() {
        Log.i(TAG, "requestPermission: ");
        requestPermissions(permissions, REQUEST_READ_EXTERNAL_PERMISSION);
    }

    @Override
    public void onRequestPermissionsResult(int requestCode, @NonNull String[] permissions,
                                           @NonNull int[] grantResults) {
        Log.i(TAG, "onRequestPermissionsResult: ");
        Intent intentBroadcast = new Intent("com.asus.robot.motionservice.permission");
        if (requestCode == REQUEST_READ_EXTERNAL_PERMISSION) {
            if (grantResults.length != 1 || grantResults[0] != PackageManager.PERMISSION_GRANTED) {
                intentBroadcast.putExtra("PERMISSION", "pass");
                sendBroadcast(intentBroadcast);
                finish();
            }
        } else {
            intentBroadcast.putExtra("PERMISSION", "fail");
            sendBroadcast(intentBroadcast);
            super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        }
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
    }
}
