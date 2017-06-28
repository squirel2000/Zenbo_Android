package com.asus.robot.motionservice.controlclient.ControlActivity;


import android.content.Context;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.os.RemoteException;
import android.support.v4.app.Fragment;
import android.util.Log;
import android.view.LayoutInflater;
import android.view.Menu;
import android.view.View;
import android.view.ViewGroup;
import android.widget.AdapterView;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.CompoundButton;
import android.widget.EditText;
import android.widget.ImageButton;
import android.widget.Spinner;
import android.widget.TextView;
import android.widget.Toast;

import com.asus.robot.motionservice.aidl.MotionControl;
import com.asus.robot.motionservice.controlclient.R;
import com.asus.robot.motionservice.controlclient.constant.e_CmdID;
import com.asus.robot.motionservice.controlclient.constant.e_MCUIndex;
import com.asus.robot.motionservice.controlclient.constant.e_Sensor;
import com.asus.robot.motionservice.controlclient.constant.e_Status;

import java.io.File;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;


/**
 * A simple {@link Fragment} subclass.
 */
public class Setting_Frag extends Fragment {
    private final static String TAG = "Setting_Frag";
    private final static String TAG_SensorLog = "SensorManager";

    private static String msgs = "";
    private View mSettingView;
    private MotionControl mControlInterface;
    ControlActivity activity = new ControlActivity();
    BumpDetection mBumpDetection = new BumpDetection();

    public Setting_Frag() {
        // Required empty public constructor
    }

    /**
     * Parse data packet recevied from MCU. Note that "aa55"
     * TimeStamp, DropIRFlag, SonarFlag, currentFlag, TempFlag, NeckStatus, BaseStatus, BatteryStatus
     * LeftWheelEnc, RightWheelEnc, NeckYawEnc, NeckPitchEnc,
     */
    private Handler mHandlerSensor = new Handler();

    @Override
    public View onCreateView(LayoutInflater inflater, ViewGroup container,
                             Bundle savedInstanceState) {
        // Inflate the layout for this fragment
        mSettingView = inflater.inflate(R.layout.setting_frag, container, false);
        mControlInterface = ((ControlActivity) getActivity()).getControlInterface();

        findViews();
        setButtonOnClick();
        mHandlerSensor.postDelayed(SensorRunnable, 1000);

        return mSettingView;
    }

    @Override
    public void onDestroyView() {
        bCBStatus = bCBSonar = bCBDropIR = bCBOdometry = false;
        super.onDestroyView();
    }


    Runnable updateThread = new Runnable() {
        @Override
        public void run() {
            if (msgs != null) {
                mTxtStatusUpdate.setText(msgs);
            } else {
                mTxtStatusUpdate.setText("Null message!");
            }
        }

    };

    // For updating sensor information every 100 msec
    private static String SensorLog;
    private static int LogRate = 1000;
    private Runnable SensorRunnable = new Runnable(){
        @Override
        public void run() {
            mHandlerSensor.postDelayed(this, LogRate);  // Update rate 100 msec
            float [] mSensorData = ((ControlActivity) getActivity()).getSensorData();
            int [] mSensorStatus = ((ControlActivity) getActivity()).getSensorStatus();
            // int [] mFirmwareInfo = ((ControlActivity) getActivity()).getFirmwareStatus();

            if ( bCBStatus || bCBSonar || bCBDropIR  || bCBOdometry ) {
                SensorLog = String.format("Time: %.3f; ", (float) mSensorStatus[e_Status.TimeStamp] / 1000);
                if (bCBStatus) SensorLog += String.format("Status: %d, %d, %d, %d, %d, %d, %d, %d, %d; ", mSensorStatus[e_Status.CurrentFlag], mSensorStatus[e_Status.DropIRFlag], mSensorStatus[e_Status.SonarFlag], mSensorStatus[e_Status.TempFlag], mSensorStatus[e_Status.NeckStatus], mSensorStatus[e_Status.BaseStatus], mSensorStatus[e_Status.DockingStatus], mSensorStatus[e_Status.NeckBufferFlag], mSensorStatus[e_Status.ExceedVelBound]);
                if (bCBSonar)  SensorLog += String.format("Sonar(m): %.2f, %.2f, %.2f, %.2f, %.2f, %.2f; ", mSensorData[e_Sensor.Sonar_Right], mSensorData[e_Sensor.Sonar_FR], mSensorData[e_Sensor.Sonar_FC], mSensorData[e_Sensor.Sonar_FL], mSensorData[e_Sensor.Sonar_Left], mSensorData[e_Sensor.Sonar_Rear]);
                if (bCBDropIR) SensorLog += String.format("DropIR(m): %.2f, %.2f, %.2f, %.2f, %.2f; ", mSensorData[e_Sensor.DropIR_Dist_R45], mSensorData[e_Sensor.DropIR_Dist_R70], mSensorData[e_Sensor.DropIR_Dist_L45], mSensorData[e_Sensor.DropIR_Dist_L70], mSensorData[e_Sensor.DropIR_Dist_B60]);
                if (bCBOdometry) SensorLog += String.format("Odometry: %.3f, %.3f, %.3f", mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], Math.toDegrees(mSensorData[e_Sensor.Odometry_Theta]));

                Log.i(TAG_SensorLog, SensorLog);
            }

        }
    };


    private View.OnClickListener mBtnCommandSendOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            final short iCmdID = (short) Integer.parseInt(mEdt_CmdID.getText().toString());
            final short iCmdSize = 10;
            final byte iCmdData0 = (byte) Integer.parseInt(mEdt_CmdData0.getText().toString());
            final byte iCmdData1 = (byte) Integer.parseInt(mEdt_CmdData1.getText().toString());
            final byte iCmdData2 = (byte) Integer.parseInt(mEdt_CmdData2.getText().toString());
            final byte iCmdData3 = (byte) Integer.parseInt(mEdt_CmdData3.getText().toString());
            final byte iCmdData4 = (byte) Integer.parseInt(mEdt_CmdData4.getText().toString());
            final byte iCmdData5 = (byte) Integer.parseInt(mEdt_CmdData5.getText().toString());
            final byte iCmdData6 = (byte) Integer.parseInt(mEdt_CmdData6.getText().toString());
            final byte iCmdData7 = (byte) Integer.parseInt(mEdt_CmdData7.getText().toString());
            final byte iCmdData8 = (byte) Integer.parseInt(mEdt_CmdData8.getText().toString());
            final byte iCmdData9 = (byte) Integer.parseInt(mEdt_CmdData9.getText().toString());

            final byte[] iCmdData = {iCmdData0, iCmdData1, iCmdData2, iCmdData3, iCmdData4, iCmdData5, iCmdData6, iCmdData7, iCmdData8, iCmdData9};
            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        msgs = String.format("SendCommand(%d) (%d, %d, %d, %d, %d, %d, %d, %d, %d, %d)", iCmdID, iCmdData[0], iCmdData[1], iCmdData[2], iCmdData[3], iCmdData[4], iCmdData[5], iCmdData[6], iCmdData[7], iCmdData[8], iCmdData[9]);
                        getActivity().runOnUiThread(updateThread);
                        mControlInterface.directSend(iCmdID, iCmdSize, iCmdData);
                        Log.i(TAG, msgs);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };


    // Set Drop Mode, Avoidance Mode and set max. velocity
    private View.OnClickListener btnDropEnableOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            try {
                byte SelDropIR = (byte) Integer.parseInt(mEdt_SelDropIR.getText().toString());

                final byte[] iCmdData = {00, 03, 00, 01, 01, SelDropIR, 00, 00};    // 00: Enable the Anti-Dropping mechanism
                msgs = String.format("Enable Drop IR(%d) %d, %d, %d, %d, %d, %d, %d", e_CmdID.VendorCmd, iCmdData[0], iCmdData[1], iCmdData[2], iCmdData[3], iCmdData[4], iCmdData[5], iCmdData[6]);
                getActivity().runOnUiThread(updateThread);
                mControlInterface.directSend(e_CmdID.VendorCmd, iCmdData.length, iCmdData);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnDropDisableOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            try {
                byte SelDropIR = (byte) Integer.parseInt(mEdt_SelDropIR.getText().toString());

                final byte[] iCmdData = {00, 03, 00, 01, 01, SelDropIR, 01, 00};    // 00: Disable the Andi-Dropping mechanism
                msgs = String.format("Disable Drop IR(%d) %d, %d, %d, %d, %d, %d, %d", e_CmdID.VendorCmd, iCmdData[0], iCmdData[1], iCmdData[2], iCmdData[3], iCmdData[4], iCmdData[5], iCmdData[6]);
                getActivity().runOnUiThread(updateThread);
                mControlInterface.directSend(e_CmdID.VendorCmd, iCmdData.length, iCmdData);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnAvoidModeOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            try {
                int Mode = Integer.parseInt(mEdt_AvoidMode.getText().toString());
                msgs = String.format("Avoid Mode (%d)", Mode);
                getActivity().runOnUiThread(updateThread);
                mControlInterface.setAvoidanceMode(Mode);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };
    
    private View.OnClickListener btnSetBaseVelocity = new View.OnClickListener() {
        @Override
        public void onClick(View v) {

            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        float MaxBaseVel = Float.parseFloat(mEdt_MaxBaseVel.getText().toString());
                        msgs = String.format("Set Base Velocity (%.3f)", MaxBaseVel);
                        getActivity().runOnUiThread(updateThread);
                        mControlInterface.setBaseVelocity(MaxBaseVel);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };
    
    private View.OnClickListener btnSetOdometryOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {

            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        float OdometryX = Float.parseFloat(mEdt_Odometry_X.getText().toString());
                        float OdometryY = Float.parseFloat(mEdt_Odometry_Y.getText().toString());
                        float OdometryTheta = Float.parseFloat(mEdt_Odometry_Theta.getText().toString());

                        msgs = String.format("SetOdometry(%.3f, %.3f, %.3f) in (m, m, deg)", OdometryX, OdometryY, OdometryTheta);
                        getActivity().runOnUiThread(updateThread);
                        mControlInterface.resetOdometry(OdometryX, OdometryY, (float) Math.toRadians(OdometryTheta));
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };

    

    private View.OnClickListener mBtnClearOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {

            // clear the previous logcat and then write the new one to the file
            try {
                LogRate = Integer.parseInt(mEdtLogRate.getText().toString());
                if ( LogRate<20 )   LogRate = 20;
                Runtime.getRuntime().exec( "logcat -c");
            } catch ( IOException e ) {
                e.printStackTrace();
            }
        }
    };


    private View.OnClickListener mBtnSaveLogsOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {

            File logDirectory = new File( Environment.getExternalStorageDirectory() + "/Motion" );
            File logFile_Motion = new File( logDirectory, "Log" + (new SimpleDateFormat("yyyyMMdd_HHmm").format(new Date())) + ".txt" );
            if ( isExternalStorageWritable() ) {
                // create log folder
                if ( !logDirectory.exists() ) {
                    if ( !logDirectory.mkdir() ) {
                        msgs = String.format("Fail to create the folder of /sdcard/Motion, please check permission!");
                        getActivity().runOnUiThread(updateThread);
                        Log.d(TAG, msgs);
                    }
                }

                // clear the previous logcat and then write the new one to the file
                try {
                    if (bCBBump) {
                        Runtime.getRuntime().exec( "logcat -v time -f " + logFile_Motion + " *:S BumpDetection:I");
                    } else {
                    Runtime.getRuntime().exec( "logcat -v time -f " + logFile_Motion + " *:S MotionAPI:I SensorManager:I");
                    }
                } catch ( IOException e ) {
                    e.printStackTrace();
                }

            } else if ( isExternalStorageReadable() ) {
                // only readable
            } else {
                // not accessible
            }
        }
    };


    /* Checks if external storage is available for read and write */
    public boolean isExternalStorageWritable() {
        String state = Environment.getExternalStorageState();
        if ( Environment.MEDIA_MOUNTED.equals( state ) ) {
            return true;
        }
        return false;
    }

    /* Checks if external storage is available to at least read */
    public boolean isExternalStorageReadable() {
        String state = Environment.getExternalStorageState();
        if ( Environment.MEDIA_MOUNTED.equals( state ) ||
                Environment.MEDIA_MOUNTED_READ_ONLY.equals( state ) ) {
            return true;
        }
        return false;
    }

    private static boolean bCBBump = false, bCBStatus = false, bCBSonar = false, bCBDropIR = false, bCBOdometry = false;
    private CompoundButton.OnCheckedChangeListener CheckboxListener = new CompoundButton.OnCheckedChangeListener() {
        @Override
        public void onCheckedChanged(CompoundButton buttonView, boolean isChecked) {
            switch (buttonView.getId()) {
                case R.id.cbBump:
                    bCBBump = isChecked;
                    break;
                case R.id.cbAll:
                    if ( bCBBump ) {
                        mBumpDetection.switchBumpInfo( isChecked );
                    } else {
                    if ( isChecked ) {
                        bCBStatus = bCBSonar = bCBDropIR = bCBOdometry = true;
                        mCBStatus.setChecked(true);
                        mCBSonar.setChecked(true);
                        mCBDropIR.setChecked(true);
                        mCBOdometry.setChecked(true);
                    } else {
                        bCBStatus = bCBSonar = bCBDropIR = bCBOdometry = false;
                        mCBStatus.setChecked(false);
                        mCBSonar.setChecked(false);
                        mCBDropIR.setChecked(false);
                        mCBOdometry.setChecked(false);
                    }
                    }
                    break;
                case R.id.cbStatus:
                    if ( isChecked ) {
                        bCBStatus = true;
                    } else {
                        mCBAll.setChecked(false);
                        bCBStatus = false;
                    }
                    break;
                case R.id.cbSonar:
                    if ( isChecked ) {
                        bCBSonar = true;
                    } else {
                        mCBAll.setChecked(false);
                        bCBSonar = false;
                    }
                    break;
                case R.id.cbDropIR:
                    if ( isChecked ) {
                        bCBDropIR = true;
                    } else {
                        mCBAll.setChecked(false);
                        bCBDropIR = false;
                    }
                    break;
                case R.id.cbOdometry:
                    if ( isChecked ) {
                        bCBOdometry = true;
                    } else {
                        mCBAll.setChecked(false);
                        bCBOdometry = false;
                    }
                    break;
                default:
                    break;
            }
        }
    };

    private View.OnClickListener btnSetParaOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {

            final int CmdID = Integer.parseInt(mEdtSetParaID.getText().toString());
            final float[] CmdData = {Float.parseFloat(mEdtSetParaData0.getText().toString()),
                    Float.parseFloat(mEdtSetParaData1.getText().toString()),
                    Float.parseFloat(mEdtSetParaData2.getText().toString()),
                    Float.parseFloat(mEdtSetParaData3.getText().toString()),
                    Float.parseFloat(mEdtSetParaData4.getText().toString()),
                    Float.parseFloat(mEdtSetParaData5.getText().toString()),
                    Float.parseFloat(mEdtSetParaData6.getText().toString()),
                    Float.parseFloat(mEdtSetParaData7.getText().toString())};
            try {
                Log.i(TAG, String.format("setParameter %d, %3.2f, %3.2f, %3.2f, %3.2f, %3.2f", CmdID, CmdData[0], CmdData[1], CmdData[2], CmdData[3], CmdData[4]));
                if (CmdID == 17) {
                    float[] temp;
                    if (CmdData[0] < 2) {
                        temp = new float[]{(float) Math.toRadians(CmdData[2]), (float) Math.toRadians(CmdData[3])};
                    } else {
                        temp = new float[]{CmdData[2], CmdData[3]};
                    }
                    msgs = String.format("SetMotorPara(%.1f, %.1f, %.1f) in (MotorNo, Type, deg)", CmdData[0], CmdData[1], CmdData[2]);
                    getActivity().runOnUiThread(updateThread);
                    mControlInterface.setMotorParameter(CmdID, (int) CmdData[0], (int) CmdData[1], temp);
                }else {
                    mControlInterface.setParameters(CmdID, CmdData);
                }
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnSetTaskSpaceOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {
                    float Vel = Float.parseFloat(mEdtTaskVel.getText().toString());
                    float Omega = Float.parseFloat(mEdtTaskOmega.getText().toString());
                    float Time = Float.parseFloat(mEdtTaskTime.getText().toString());
                    try {
                        mControlInterface.setTaskSpaceVel(Vel, Omega, Time);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };
    private View.OnClickListener btnFirmwareOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {
                    int CmdID = 37;
                    int CmdSize = 10;
                    if(msFirmware.equals(getString(R.string.neck_log_on))){
                        byte[] CmdData = {(byte) 255, 7, 1, 1, 0, 0, 0, 0, 0, 0};
                        try {
                            mControlInterface.directSend(CmdID, CmdSize, CmdData);
                            msgs = String.format("Neck Log ON set Success!");
                            getActivity().runOnUiThread(updateThread);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                    }else if(msFirmware.equals(getString(R.string.neck_log_off))) {
                        byte[] CmdData = {(byte) 255, 7, 0, 1, 0, 0, 0, 0, 0, 0};
                        try {
                            mControlInterface.directSend(CmdID, CmdSize, CmdData);
                            msgs = String.format("Neck Log OFF set Success!");
                            getActivity().runOnUiThread(updateThread);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                    }else if(msFirmware.equals(getString(R.string.wheel_log_on))) {
                        byte[] CmdData = {(byte) 255, 7, 1, 2, 0, 0, 0, 0, 0, 0};
                        try {
                            mControlInterface.directSend(CmdID, CmdSize, CmdData);
                            msgs = String.format("Wheel Log ON set Success!");
                            getActivity().runOnUiThread(updateThread);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                    }else if(msFirmware.equals(getString(R.string.wheel_log_off))) {
                        byte[] CmdData = {(byte) 255, 7, 0, 2, 0, 0, 0, 0, 0, 0};
                        try {
                            mControlInterface.directSend(CmdID, CmdSize, CmdData);
                            msgs = String.format("Wheel Log OFF set Success!");
                            getActivity().runOnUiThread(updateThread);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                    }else if(msFirmware.equals(getString(R.string.command_log_on))) {
                        byte[] CmdData = {(byte) 255, 6, 1, 0, 0, 0, 0, 0, 0, 0};
                        try {
                            mControlInterface.directSend(CmdID, CmdSize, CmdData);
                            msgs = String.format("Command Log ON set Success!");
                            getActivity().runOnUiThread(updateThread);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                    }else if(msFirmware.equals(getString(R.string.command_log_off))) {
                        byte[] CmdData = {(byte) 255, 6, 0, 0, 0, 0, 0, 0, 0, 0};
                        try {
                            mControlInterface.directSend(CmdID, CmdSize, CmdData);
                            msgs = String.format("Command Log OFF set Success!");
                            getActivity().runOnUiThread(updateThread);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                    }else if(msFirmware.equals(getString(R.string.motion_log_on))) {
                        byte[] CmdData = {(byte) 255, 5, 1, 0, 0, 0, 0, 0, 0, 0};
                        try {
                            mControlInterface.directSend(CmdID, CmdSize, CmdData);
                            msgs = String.format("Motion Log ON set Success!");
                            getActivity().runOnUiThread(updateThread);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                    }else if(msFirmware.equals(getString(R.string.motion_log_off))) {
                        byte[] CmdData = {(byte) 255, 5, 0, 0, 0, 0, 0, 0, 0, 0};
                        try {
                            mControlInterface.directSend(CmdID, CmdSize, CmdData);
                            msgs = String.format("Motion Log OFF set Success!");
                            getActivity().runOnUiThread(updateThread);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                    }else if(msFirmware.equals(getString(R.string.api_log_on))) {
                        byte[] CmdData = {(byte) 255, 4, 1, 0, 0, 0, 0, 0, 0, 0};
                        try {
                            mControlInterface.directSend(CmdID, CmdSize, CmdData);
                            msgs = String.format("Api Log ON set Success!");
                            getActivity().runOnUiThread(updateThread);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                    }else if(msFirmware.equals(getString(R.string.api_log_off))) {
                        byte[] CmdData = {(byte) 255, 4, 0, 0, 0, 0, 0, 0, 0, 0};
                        try {
                            mControlInterface.directSend(CmdID, CmdSize, CmdData);
                            msgs = String.format("Api Log OFF set Success!");
                            getActivity().runOnUiThread(updateThread);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                    }else if(msFirmware.equals(getString(R.string.gyrodometry_log_on))) {
                        CmdID = 26;
                        byte[] CmdData = {4, 0, 1, 2, 1, 0, 0, 0, 0, 0};
                        try {
                            mControlInterface.directSend(CmdID, CmdSize, CmdData);
                            msgs = String.format("Gyrodometry Log ON set Success!");
                            getActivity().runOnUiThread(updateThread);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                    }else if(msFirmware.equals(getString(R.string.gyrodometry_log_off))){
                        CmdID = 26;
                        byte[] CmdData = {4, 0, 1, 2, 0, 0, 0, 0, 0, 0};
                        try {
                            mControlInterface.directSend(CmdID, CmdSize, CmdData);
                            msgs = String.format("Gyrodometry Log OFF set Success!");
                            getActivity().runOnUiThread(updateThread);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                    }else{
                        msgs = String.format("There is no such choice!");
                        getActivity().runOnUiThread(updateThread);
                    }
                }
            }).start();
        }
    };
    private AdapterView.OnItemSelectedListener spnFirmwareOnItemSelected = new AdapterView.OnItemSelectedListener(){
        @Override
        public void onItemSelected(AdapterView<?> parent, View view, int position, long id) {
            msFirmware = parent.getSelectedItem().toString();
        }

        @Override
        public void onNothingSelected(AdapterView<?> parent) {

        }
    };

    TextView mTxtStatusUpdate;
    EditText mEdt_CmdID, mEdt_CmdData0, mEdt_CmdData1, mEdt_CmdData2, mEdt_CmdData3, mEdt_CmdData4, mEdt_CmdData5, mEdt_CmdData6, mEdt_CmdData7, mEdt_CmdData8, mEdt_CmdData9, mEdtStopTime;
    Button mBtnCommandSend;
    // Set
    EditText mEdt_SelDropIR, mEdt_AvoidMode, mEdt_MaxBaseVel;
    Button mBtnDropEnable, mBtnDropDisable, mBtnAvoidMode, mBtnSetBaseVelocity;
    // Set odometry
    EditText mEdt_Odometry_X, mEdt_Odometry_Y, mEdt_Odometry_Theta;
    Button mBtnSetOdometry;
    //
    private EditText mEdtSetParaID, mEdtSetParaData0, mEdtSetParaData1, mEdtSetParaData2, mEdtSetParaData3, mEdtSetParaData4, mEdtSetParaData5, mEdtSetParaData6, mEdtSetParaData7;
    private Button mBtnSetPara;
    // Save Logs
    EditText mEdtLogRate;
    CheckBox mCBBump, mCBAll, mCBStatus, mCBSonar, mCBDropIR, mCBOdometry;
    ImageButton mBtnClear, mBtnSaveLogs;
    // Set task velocity and omega
    EditText mEdtTaskVel, mEdtTaskOmega, mEdtTaskTime;
    Button mBtnSetTaskSpace;

    // Choose firmware information(spinner)
    private Spinner mSpnFirmware;
    private String msFirmware;
    Button mBtnFirmware;
    private void findViews() {
        mTxtStatusUpdate = (TextView) mSettingView.findViewById(R.id.txtSetting_StatusUpdate);

        // Send Command
        mEdt_CmdID = (EditText) mSettingView.findViewById(R.id.edt_CmdID);
        mEdt_CmdData0 = (EditText) mSettingView.findViewById(R.id.edt_CmdData0);
        mEdt_CmdData1 = (EditText) mSettingView.findViewById(R.id.edt_CmdData1);
        mEdt_CmdData2 = (EditText) mSettingView.findViewById(R.id.edt_CmdData2);
        mEdt_CmdData3 = (EditText) mSettingView.findViewById(R.id.edt_CmdData3);
        mEdt_CmdData4 = (EditText) mSettingView.findViewById(R.id.edt_CmdData4);
        mEdt_CmdData5 = (EditText) mSettingView.findViewById(R.id.edt_CmdData5);
        mEdt_CmdData6 = (EditText) mSettingView.findViewById(R.id.edt_CmdData6);
        mEdt_CmdData7 = (EditText) mSettingView.findViewById(R.id.edt_CmdData7);
        mEdt_CmdData8 = (EditText) mSettingView.findViewById(R.id.edt_CmdData8);
        mEdt_CmdData9 = (EditText) mSettingView.findViewById(R.id.edt_CmdData9);
        mBtnCommandSend = (Button) mSettingView.findViewById(R.id.btnCmdSend);

        // Set Drop Mode, Avoidance Mode and set max. velocity
        mEdt_SelDropIR = (EditText) mSettingView.findViewById(R.id.edt_SelDropIR);
        mBtnDropEnable = (Button) mSettingView.findViewById(R.id.btnDropEnable);
        mBtnDropDisable = (Button) mSettingView.findViewById(R.id.btnDropDisable);

        mEdt_AvoidMode = (EditText) mSettingView.findViewById(R.id.edt_AvoidMode);
        mEdt_MaxBaseVel = (EditText) mSettingView.findViewById(R.id.edt_MaxBaseVel);
        mBtnAvoidMode = (Button) mSettingView.findViewById(R.id.btnAvoidMode);
        mBtnSetBaseVelocity = (Button) mSettingView.findViewById(R.id.btnSetBaseVel); 
                
        // Reset Odometry
        mEdt_Odometry_X = (EditText) mSettingView.findViewById(R.id.edt_Odometry_X);
        mEdt_Odometry_Y = (EditText) mSettingView.findViewById(R.id.edt_Odometry_Y);
        mEdt_Odometry_Theta = (EditText) mSettingView.findViewById(R.id.edt_Odometry_Theta);
        mBtnSetOdometry = (Button) mSettingView.findViewById(R.id.btnSetOdometry);

        // Save Log
        mCBBump = (CheckBox) mSettingView.findViewById(R.id.cbBump);
        mEdtLogRate = (EditText) mSettingView.findViewById(R.id.edtLogRate);
        mBtnClear = (ImageButton) mSettingView.findViewById(R.id.btnClear);
        mCBAll = (CheckBox) mSettingView.findViewById(R.id.cbAll);
        mCBStatus = (CheckBox) mSettingView.findViewById(R.id.cbStatus);
        mCBSonar = (CheckBox) mSettingView.findViewById(R.id.cbSonar);
        mCBDropIR = (CheckBox) mSettingView.findViewById(R.id.cbDropIR);
        mCBOdometry = (CheckBox) mSettingView.findViewById(R.id.cbOdometry);
        mBtnSaveLogs = (ImageButton) mSettingView.findViewById(R.id.btnSaveLogs);

        // Set Parameters
        mEdtSetParaID = (EditText) mSettingView.findViewById(R.id.edt_setParaID);
        mEdtSetParaData0 = (EditText) mSettingView.findViewById(R.id.edt_setParaData0);
        mEdtSetParaData1 = (EditText) mSettingView.findViewById(R.id.edt_setParaData1);
        mEdtSetParaData2 = (EditText) mSettingView.findViewById(R.id.edt_setParaData2);
        mEdtSetParaData3 = (EditText) mSettingView.findViewById(R.id.edt_setParaData3);
        mEdtSetParaData4 = (EditText) mSettingView.findViewById(R.id.edt_setParaData4);
        mEdtSetParaData5 = (EditText) mSettingView.findViewById(R.id.edt_setParaData5);
        mEdtSetParaData6 = (EditText) mSettingView.findViewById(R.id.edt_setParaData6);
        mEdtSetParaData7 = (EditText) mSettingView.findViewById(R.id.edt_setParaData7);
        mBtnSetPara = (Button) mSettingView.findViewById(R.id.btnSetPara);

        // Set Task space velocity, omega, anf time
        mEdtTaskVel = (EditText) mSettingView.findViewById(R.id.edt_TaskVel);
        mEdtTaskOmega = (EditText) mSettingView.findViewById(R.id.edt_TaskOmega);
        mEdtTaskTime = (EditText) mSettingView.findViewById(R.id.edt_TaskTime);
        mBtnSetTaskSpace = (Button) mSettingView.findViewById(R.id.btnSetTaskSpace);

        // Choose firmware information(spinner)
        mSpnFirmware = (Spinner) mSettingView.findViewById(R.id.spnFirmware);
        mBtnFirmware = (Button) mSettingView.findViewById(R.id.btnFirmware);
    }

    private void setButtonOnClick() {
        // Send Command
        mBtnCommandSend.setOnClickListener(mBtnCommandSendOnClick);

        // Set Avoidance Mode and set max. velocity
        mBtnDropEnable.setOnClickListener(btnDropEnableOnClick);
        mBtnDropDisable.setOnClickListener(btnDropDisableOnClick);
        mBtnAvoidMode.setOnClickListener(btnAvoidModeOnClick);
        mBtnSetBaseVelocity.setOnClickListener(btnSetBaseVelocity);
        
        // Reset Odometry
        mBtnSetOdometry.setOnClickListener(btnSetOdometryOnClick);

        // Save Logs
        mCBBump.setOnCheckedChangeListener(CheckboxListener);
        mCBAll.setOnCheckedChangeListener(CheckboxListener);
        mCBStatus.setOnCheckedChangeListener(CheckboxListener);
        mCBSonar.setOnCheckedChangeListener(CheckboxListener);
        mCBDropIR.setOnCheckedChangeListener(CheckboxListener);
        mCBOdometry.setOnCheckedChangeListener(CheckboxListener);
        mBtnClear.setOnClickListener(mBtnClearOnClick);
        mBtnSaveLogs.setOnClickListener(mBtnSaveLogsOnClick);

        // Set Parameters
        mBtnSetPara.setOnClickListener(btnSetParaOnClick);

        // Set Task space
        mBtnSetTaskSpace.setOnClickListener(btnSetTaskSpaceOnClick);

        // Choose firmware information(spinner)
        mBtnFirmware.setOnClickListener(btnFirmwareOnClick);
        mSpnFirmware.setOnItemSelectedListener(spnFirmwareOnItemSelected);

    }

}
