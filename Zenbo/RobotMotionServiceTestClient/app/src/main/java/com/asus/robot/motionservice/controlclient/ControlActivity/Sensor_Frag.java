package com.asus.robot.motionservice.controlclient.ControlActivity;


import android.content.Context;
import android.os.Bundle;
import android.os.Handler;
import android.os.RemoteException;
import android.support.v4.app.Fragment;
import android.util.Log;
import android.view.LayoutInflater;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.ProgressBar;
import android.widget.TextView;
import android.widget.Toast;
import android.widget.ToggleButton;

import com.asus.robot.motionservice.aidl.MotionControl;
import com.asus.robot.motionservice.controlclient.R;
import com.asus.robot.motionservice.controlclient.constant.e_MCUIndex;
import com.asus.robot.motionservice.controlclient.constant.e_Sensor;
import com.asus.robot.motionservice.controlclient.constant.e_Status;

/**
 * A simple {@link Fragment} subclass.
 */
public class Sensor_Frag extends Fragment {
    private final static String TAG = "Sensor_Frag";

    private View mSensorView;
    private static String msgs = "";
    private MotionControl mControlInterface;
    ControlActivity activity = new ControlActivity();
    private static String SocketUpdate;
    private static String SensorInfo;


    public Sensor_Frag() {
        // Required empty public constructor
    }

    public String getSensorInfo() {
        return SensorInfo;
    }
    public void setStatusUpdate(String mSocketUpdate) {
        SocketUpdate = mSocketUpdate;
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
        mSensorView = inflater.inflate(R.layout.sensor_frag, container, false);
        mControlInterface = ((ControlActivity) getActivity()).getControlInterface();
//        getRawDataFromMCU();
        findViews();
        setButtonOnClick();
        mHandlerSensor.postDelayed(SensorRunnable, 1000);

        return mSensorView;
    }

    @Override
    public void onDestroyView() {
        mHandlerSensor.removeCallbacks(SensorRunnable); //for Sensor timer
        super.onDestroyView();
    }

    // Rebind Client Service
    private View.OnClickListener btnBindOnclick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {

            ((ControlActivity) getActivity()).bindServerService();
            Context context = getActivity().getApplicationContext();
            Toast.makeText(context, "Rebind the Server Service!", Toast.LENGTH_LONG).show();
        }
    };

    // Unbind Client Service
    private View.OnClickListener btnUnBindOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {

            ((ControlActivity) getActivity()).unbindServerService();
            Context context = getActivity().getApplicationContext();
            Toast.makeText(context, "Unbind the Server Service!", Toast.LENGTH_LONG).show();
        }
    };

    private View.OnClickListener btnFirmwareInfoOnClick = new View.OnClickListener(){
        @Override
        public void onClick(View v){

            int CmdID = 9;
            int CmdSize = 10;
            byte[] CmdData = {2, 0, 0, 0, 0, 0, 0, 0, 0, 0};
            try {
                mControlInterface.directSend(CmdID, CmdSize,CmdData);
                CmdData = new byte[]{4, 0, 0, 0, 0, 0, 0, 0, 0, 0}; // 0x04: Require DropIR Type
                mControlInterface.directSend(CmdID, CmdSize,CmdData);
                Thread.sleep(100);
            } catch (RemoteException e) {
                e.printStackTrace();
            } catch (InterruptedException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnEnableDataScience = new View.OnClickListener(){
        @Override
        public void onClick(View v) {
            // click this button first
            if (mToggleBtnEnableDataScience.isChecked()) {
                try {
                    mControlInterface.enableDataScienceService(false);
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
            // click this again
            else {
                try {
                    mControlInterface.enableDataScienceService(true);
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
        }
    };

    private void getRawDataFromMCU(){
        int CmdSize = 10; byte[] CmdData;int CmdID;
        Log.i(TAG,String.format("Parse gSensor Data!"));
        CmdID = 8;
        CmdData = new byte[] {(byte)155, 1, 0, 0, 0, 0, 0, 0, 0, 0}; // 1+2+8+16+128
        try {
                mControlInterface.directSend(CmdID, CmdSize, CmdData);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
//        Log.i(TAG,String.format("Parse Gyroscope Data!"));
//        CmdID = 8;
//        CmdData = new byte[] {16, 0, 0, 0, 0, 0, 0, 0, 0, 0};
//        try {
//            mControlInterface.directSend(CmdID, CmdSize, CmdData);
//        } catch (RemoteException e) {
//            e.printStackTrace();
//        }
//        Log.i(TAG,String.format("Parse Motor Current Data!"));
//        CmdID = 8;
//        CmdData = new byte[] {0, 1, 0, 0, 0, 0, 0, 0, 0, 0};
//        try {
//            mControlInterface.directSend(CmdID, CmdSize, CmdData);
//        } catch (RemoteException e) {
//            e.printStackTrace();
//        }
//        Log.i(TAG,String.format("Parse DropIR Rate Data!"));
//        CmdID = 8;
//        CmdData = new byte[] {(byte)128, 0, 0, 0, 0, 0, 0, 0, 0, 0};
//        try {
//            mControlInterface.directSend(CmdID, CmdSize, CmdData);
//        } catch (RemoteException e) {
//            e.printStackTrace();
//        }
        Log.i(TAG,String.format("Parse Reference Speed Data!"));
        CmdID = 27;
        CmdData = new byte[] {7, 0, 0, 0, 0, 0, 0, 0, 0, 0}; // 1+2+4
        try {
            mControlInterface.directSend(CmdID, CmdSize, CmdData);
        } catch (RemoteException e) {
            e.printStackTrace();
        }
//        Log.i(TAG,String.format("Parse PWM Data!"));
//        CmdID = 27;
//        CmdData = new byte[] {4, 0, 0, 0, 0, 0, 0, 0, 0, 0};
//        try {
//            mControlInterface.directSend(CmdID, CmdSize, CmdData);
//        } catch (RemoteException e) {
//            e.printStackTrace();
//        }
    }


    public Button mBtnBind, mBtnUnBind, mBtnFirmwareInfo;
    public static TextView mTxtStatusUpdate, mTxtSocketUpdate, mTxtSensorInfo;
    private ProgressBar mProgressBar_SonarLeft, mProgressBar_SonarFL, mProgressBar_SonarFC, mProgressBar_SonarFR, mProgressBar_SonarRight, mProgressBar_SonarRear;
    private TextView mTxtSonarRight, mTxtSonarFR, mTxtSonarFC, mTxtSonarFL, mTxtSonarLeft, mTxtSonarRear;
    private ToggleButton mToggleBtnEnableDataScience;
    private void findViews() {
        mBtnBind = (Button) mSensorView.findViewById(R.id.btnBind);
        mBtnUnBind = (Button) mSensorView.findViewById(R.id.btnUnbind);
        mBtnFirmwareInfo = (Button) mSensorView.findViewById(R.id.btnFirmwareInfo);
        mTxtStatusUpdate = (TextView) mSensorView.findViewById(R.id.txtSensor_StatusUpdate);
        mTxtSocketUpdate = (TextView) mSensorView.findViewById(R.id.txtSocketUpdate);
        mTxtSensorInfo = (TextView) mSensorView.findViewById(R.id.txtSensorInfo);
        mToggleBtnEnableDataScience = (ToggleButton) mSensorView.findViewById(R.id.togglebtnEnableDataScience);

        // Sonar data display
        mProgressBar_SonarLeft = (ProgressBar) mSensorView.findViewById(R.id.progressBar_SonarLeft);
        mProgressBar_SonarFL = (ProgressBar) mSensorView.findViewById(R.id.progressBar_SonarFL);
        mProgressBar_SonarFC = (ProgressBar) mSensorView.findViewById(R.id.progressBar_SonarFC);
        mProgressBar_SonarFR = (ProgressBar) mSensorView.findViewById(R.id.progressBar_SonarFR);
        mProgressBar_SonarRight = (ProgressBar) mSensorView.findViewById(R.id.progressBar_SonarRight);
        mProgressBar_SonarRear = (ProgressBar) mSensorView.findViewById(R.id.progressBar_SonarRear);

        mTxtSonarRight = (TextView) mSensorView.findViewById(R.id.txtSonarRight);
        mTxtSonarFR = (TextView) mSensorView.findViewById(R.id.txtSonarFR);
        mTxtSonarFC = (TextView) mSensorView.findViewById(R.id.txtSonarFC);
        mTxtSonarFL = (TextView) mSensorView.findViewById(R.id.txtSonarFL);
        mTxtSonarLeft = (TextView) mSensorView.findViewById(R.id.txtSonarLeft);
        mTxtSonarRear = (TextView) mSensorView.findViewById(R.id.txtSonarRear);
    }

    private void setButtonOnClick() {
        mBtnBind.setOnClickListener(btnBindOnclick);
        mBtnUnBind.setOnClickListener(btnUnBindOnClick);
        mBtnFirmwareInfo.setOnClickListener(btnFirmwareInfoOnClick);
        mToggleBtnEnableDataScience.setOnClickListener(btnEnableDataScience);

    }

    // For updating sensor information every 100 msec
    private float[] mSensorData;
    private int [] mSensorStatus;
    private float [] mFirmwareInfo;
    private Runnable SensorRunnable = new Runnable(){
        @Override
        public void run() {
            mHandlerSensor.postDelayed(this, 100);  // Update rate 100 msec
            mSensorData = activity.getSensorData();
            mSensorStatus = activity.getSensorStatus();
            mFirmwareInfo = activity.getFirmwareStatus();

            SensorInfo = String.format(" TimeStamp: %.3f(sec)\n" +
                            " OverCurrent: %d, Drop: %d, Sonar: %d, OverTemp: %d, Neck: %d, Mobile: %d, Power: %d, Docking: %d, Buffer: %d, EVB: %d\n" +
                            " LeftWheel: %3.1f(deg), RightWheel: %3.1f(deg), NeckYaw: %3.1f(deg), NeckPitch: %3.1f(deg)\n" +
                            " Task.x: %3.3f(m), Task.y: %3.3f(m), Task.theta: %3.1f(deg), AvoidTarget.x: %3.3f(m), AvoidTarget.y: %3.3f(m)\n" +
                            //" Sonar: Right: %.2f(m), FR: %.2f(m), FC: %.2f(m), FL: %.2f(m), Left: %.2f(m), Rear: %.2f(m)\n" +
                            " IR_Dist: R45: %.3f(m), R70: %.3f(m), L45: %.3f(m), L70: %.3f(m), B60: %.3f(m)\n" +
//                            " IR_Rate: R45: %.2f, R70: %.2f, L45: %.2f, L70: %.2f, B60: %.2f\n" +
//                            " AcceX: %.0f(mG), AcceY: %.0f(mG), AcceZ: %.0f(mG), GyroX: %.0f(DPS), GyroY: %.0f(DPS), GyroZ: %.0f(DPS)\n" +
//                            " YawCurrent: %3.0f(mA), PitchCurrent: %3.0f(mA), LeftWheelCurrent: %3.0f(mA), RightWheelCurrent: %3.0f(mA)\n" +
//                            " RSYaw: %3.2f(deg), RSPitch: %3.2f(deg), RSLeftWheel: %1.2f(m/s), RSRightWheel: %1.2f(m/s)\n" +
//                            " PWMYaw: %4.0f(count), PWMPitch: %4.0f(count), PWMLeftWheel: %4.0f(count), PWMRightWheel: %4.0f(count)\n" +
                            " FW.No: %.0f.%.0f.%.0f.%.0f, Limit: %.0f.%.0f.%.0f.%.0f.%.0f.%.0f, Offset: %.0f.%.0f.%.0f.%.0f, PID: %.0f.%.0f.%.0f.%.0f.%.0f.%.0f.%.0f.%.0f, DropIR.type: %.0f\n",
                    (float) mSensorStatus[e_Status.TimeStamp] / 1000,
                    mSensorStatus[e_Status.CurrentFlag], mSensorStatus[e_Status.DropIRFlag], mSensorStatus[e_Status.SonarFlag], mSensorStatus[e_Status.TempFlag], mSensorStatus[e_Status.NeckStatus], mSensorStatus[e_Status.BaseStatus], mSensorStatus[e_Status.BatteryStatus], mSensorStatus[e_Status.DockingStatus], mSensorStatus[e_Status.NeckBufferFlag], mSensorStatus[e_Status.ExceedVelBound],
                    Math.toDegrees(mSensorData[e_Sensor.LeftWheelEnc]), Math.toDegrees(mSensorData[e_Sensor.RightWheelEnc]), Math.toDegrees(mSensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(mSensorData[e_Sensor.NeckPitchEnc]),
                    mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], Math.toDegrees(mSensorData[e_Sensor.Odometry_Theta]), mSensorData[e_Sensor.AvoidTarget_X], mSensorData[e_Sensor.AvoidTarget_Y],
                    //mSensorData[e_Sensor.Sonar_Right], mSensorData[e_Sensor.Sonar_FR], mSensorData[e_Sensor.Sonar_FC], mSensorData[e_Sensor.Sonar_FL], mSensorData[e_Sensor.Sonar_Left], mSensorData[e_Sensor.Sonar_Rear],
                    mSensorData[e_Sensor.DropIR_Dist_R45], mSensorData[e_Sensor.DropIR_Dist_R70], mSensorData[e_Sensor.DropIR_Dist_L45], mSensorData[e_Sensor.DropIR_Dist_L70], mSensorData[e_Sensor.DropIR_Dist_B60],
//                    mFirmwareInfo[e_MCUIndex.DropIRStrength_R45], mFirmwareInfo[e_MCUIndex.DropIRStrength_R70], mFirmwareInfo[e_MCUIndex.DropIRStrength_L45], mFirmwareInfo[e_MCUIndex.DropIRStrength_L70], mFirmwareInfo[e_MCUIndex.DropIRStrength_B60],
//                    mFirmwareInfo[e_MCUIndex.gSensor_X], mFirmwareInfo[e_MCUIndex.gSensor_Y], mFirmwareInfo[e_MCUIndex.gSensor_Z], mFirmwareInfo[e_MCUIndex.Gyroscope_X], mFirmwareInfo[e_MCUIndex.Gyroscope_Y], mFirmwareInfo[e_MCUIndex.Gyroscope_Z],
//                    mFirmwareInfo[e_MCUIndex.MotorCurrent_Yaw], mFirmwareInfo[e_MCUIndex.MotorCurrent_Pitch], mFirmwareInfo[e_MCUIndex.MotorCurrent_LeftWheel], mFirmwareInfo[e_MCUIndex.MotorCurrent_RightWheel],
//                    mFirmwareInfo[e_MCUIndex.ReferenceSpeed_Yaw], mFirmwareInfo[e_MCUIndex.ReferenceSpeed_Pitch], mFirmwareInfo[e_MCUIndex.ReferenceSpeed_LeftWheel], mFirmwareInfo[e_MCUIndex.ReferenceSpeed_RightWheel],
//                    mFirmwareInfo[e_MCUIndex.PWM_Yaw], mFirmwareInfo[e_MCUIndex.PWM_Pitch], mFirmwareInfo[e_MCUIndex.PWM_LeftWheel], mFirmwareInfo[e_MCUIndex.PWM_RightWheel],
                    mFirmwareInfo[e_MCUIndex.Firmware0], mFirmwareInfo[e_MCUIndex.Firmware1], mFirmwareInfo[e_MCUIndex.Firmware2], mFirmwareInfo[e_MCUIndex.Firmware3], mFirmwareInfo[e_MCUIndex.Limit0], mFirmwareInfo[e_MCUIndex.Limit1], mFirmwareInfo[e_MCUIndex.Limit2], mFirmwareInfo[e_MCUIndex.Limit3], mFirmwareInfo[e_MCUIndex.Limit4], mFirmwareInfo[e_MCUIndex.Limit5], mFirmwareInfo[e_MCUIndex.Offset0], mFirmwareInfo[e_MCUIndex.Offset1], mFirmwareInfo[e_MCUIndex.Offset2], mFirmwareInfo[e_MCUIndex.Offset3], mFirmwareInfo[e_MCUIndex.PID0], mFirmwareInfo[e_MCUIndex.PID1], mFirmwareInfo[e_MCUIndex.PID2], mFirmwareInfo[e_MCUIndex.PID3],
                    mFirmwareInfo[e_MCUIndex.PID4], mFirmwareInfo[e_MCUIndex.PID5], mFirmwareInfo[e_MCUIndex.PID6], mFirmwareInfo[e_MCUIndex.PID7], mFirmwareInfo[e_MCUIndex.DropIRInfo]);

            mTxtStatusUpdate.setText(activity.getMessage());
            mTxtSocketUpdate.setText(SocketUpdate);
            mTxtSensorInfo.setText(SensorInfo);
            displaySonarBar(mSensorData);
        }
    };


    private void displaySonarBar(float [] SensorData) {

        mProgressBar_SonarLeft.setProgress((int) (SensorData[e_Sensor.Sonar_Left] * 100) );
        mProgressBar_SonarFL.setProgress((int) (SensorData[e_Sensor.Sonar_FL] * 100));
        mProgressBar_SonarFC.setProgress((int) (SensorData[e_Sensor.Sonar_FC] * 100));
        mProgressBar_SonarFR.setProgress((int) (SensorData[e_Sensor.Sonar_FR] * 100));
        mProgressBar_SonarRight.setProgress((int) (SensorData[e_Sensor.Sonar_Right] * 100));
        mProgressBar_SonarRear.setProgress((int) (SensorData[e_Sensor.Sonar_Rear] * 100));

        mTxtSonarRight.setText(String.format("%.2f (m)", (SensorData[e_Sensor.Sonar_Right])) );
        mTxtSonarFR.setText(String.format("%.2f (m)", (SensorData[e_Sensor.Sonar_FR])) );
        mTxtSonarFC.setText(String.format("%.2f (m)", (SensorData[e_Sensor.Sonar_FC])) );
        mTxtSonarFL.setText(String.format("%.2f (m)", (SensorData[e_Sensor.Sonar_FL])) );
        mTxtSonarLeft.setText(String.format("%.2f (m)", (SensorData[e_Sensor.Sonar_Left])) );
        mTxtSonarRear.setText(String.format("%.2f (m)", (SensorData[e_Sensor.Sonar_Rear])) );
    }
}
