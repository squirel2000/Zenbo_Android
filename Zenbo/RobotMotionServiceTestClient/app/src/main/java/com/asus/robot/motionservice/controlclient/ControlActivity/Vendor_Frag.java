package com.asus.robot.motionservice.controlclient.ControlActivity;


import android.os.Bundle;
import android.os.Handler;
import android.os.RemoteException;
import android.support.v4.app.Fragment;
import android.util.Log;
import android.view.LayoutInflater;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.EditText;
import android.widget.ImageButton;
import android.widget.ImageView;
import android.widget.ProgressBar;
import android.widget.TextView;

import com.asus.robot.motionservice.aidl.MotionControl;
import com.asus.robot.motionservice.controlclient.R;
import com.asus.robot.motionservice.controlclient.constant.e_CmdID;
import com.asus.robot.motionservice.controlclient.constant.e_Docking;
import com.asus.robot.motionservice.controlclient.constant.e_MotorNo;
import com.asus.robot.motionservice.controlclient.constant.e_Sensor;
import com.asus.robot.motionservice.controlclient.constant.e_Status;
import com.asus.robot.motionservice.controlclient.constant.e_rtn;

/**
 * A simple {@link Fragment} subclass.
 * Use the {@link Vendor_Frag#newInstance} factory method to
 * create an instance of this fragment.
 */
public class Vendor_Frag extends Fragment  implements View.OnClickListener {
    private final static String TAG = "Vendor_Frag";
    private static String msgs = "", msgs_QTRNeck = "", msgs_QTRBase = "";
    private View mVendorView;
    private MotionControl mControlInterface;
    ControlActivity activity = new ControlActivity();

    private static boolean sensorUpdateFlag = false;
    private static float [] mSensorData;
    private static int[] mSensorStatus;
    // QTR Test
    private static boolean QTRFlag = false;
    public static int QTRCount;

    // TODO: Rename parameter arguments, choose names that match
    // the fragment initialization parameters, e.g. ARG_ITEM_NUMBER
    private static final String ARG_PARAM1 = "param1";
    private static final String ARG_PARAM2 = "param2";

    // TODO: Rename and change types of parameters
    private String mParam1;
    private String mParam2;


    public Vendor_Frag() {
        // Required empty public constructor
    }

    /**
     * Use this factory method to create a new instance of
     * this fragment using the provided parameters.
     *
     * @param param1 Parameter 1.
     * @param param2 Parameter 2.
     * @return A new instance of fragment Vendor_Frag.
     */
    // TODO: Rename and change types and number of parameters
    public static Vendor_Frag newInstance(String param1, String param2) {
        Vendor_Frag fragment = new Vendor_Frag();
        Bundle args = new Bundle();
        args.putString(ARG_PARAM1, param1);
        args.putString(ARG_PARAM2, param2);
        fragment.setArguments(args);
        return fragment;
    }

    @Override
    public void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        if (getArguments() != null) {
            mParam1 = getArguments().getString(ARG_PARAM1);
            mParam2 = getArguments().getString(ARG_PARAM2);
        }
    }

    private Handler mHandlerSensor = new Handler();
    @Override
    public View onCreateView(LayoutInflater inflater, ViewGroup container,
                             Bundle savedInstanceState) {
        // Inflate the layout for this fragment
        mVendorView = inflater.inflate(R.layout.vendor_frag, container, false);
        mControlInterface = ((ControlActivity) getActivity()).getControlInterface();

        findViews();
        setButtonOnClick();
        mHandlerSensor.postDelayed(SensorRunnable, 1000);

        return mVendorView;
    }


    // For updating sensor information every 100 msec
    private static String SensorInfo;
    private static int countSensorInfo = 0;
    private Runnable SensorRunnable = new Runnable(){
        @Override
        public void run() {
            mHandlerSensor.postDelayed(this, 20);  // Update rate 20 msec
            if ( sensorUpdateFlag ) {
                mSensorData = activity.getSensorData();
                mSensorStatus = activity.getSensorStatus();

                if ( countSensorInfo >= 10) {
                    countSensorInfo = 0;
                    SensorInfo = String.format(" TimeStamp: %.3f(sec), OverCurrent: %d, Drop: %d, Sonar: %d, OverTemp: %d, Neck: %d, Mobile: %d, Power: %d, Docking: %d, Buffer: %d, EVB: %d\n" +
                                    " Task.x: %3.3f(m), y: %3.3f(m), theta: %3.1f(deg), IR_Dist: R45: %.3f(m), R70: %.3f(m), L45: %.3f(m), L70: %.3f(m), B60: %.3f(m), QTR: %d",
                            (float) mSensorStatus[e_Status.TimeStamp] / 1000,
                            mSensorStatus[e_Status.CurrentFlag], mSensorStatus[e_Status.DropIRFlag], mSensorStatus[e_Status.SonarFlag], mSensorStatus[e_Status.TempFlag], mSensorStatus[e_Status.NeckStatus], mSensorStatus[e_Status.BaseStatus], mSensorStatus[e_Status.BatteryStatus], mSensorStatus[e_Status.DockingStatus], mSensorStatus[e_Status.NeckBufferFlag], mSensorStatus[e_Status.ExceedVelBound],
                            mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], Math.toDegrees(mSensorData[e_Sensor.Odometry_Theta]),
                            mSensorData[e_Sensor.DropIR_Dist_R45], mSensorData[e_Sensor.DropIR_Dist_R70], mSensorData[e_Sensor.DropIR_Dist_L45], mSensorData[e_Sensor.DropIR_Dist_L70], mSensorData[e_Sensor.DropIR_Dist_B60], QTRCount);
                    mTxtSensorInfo.setText(SensorInfo);
                    displaySonarBar(mSensorData);
                    if((mSensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L45) > 0){
                        mImageViewJoker_L45.setVisibility(View.VISIBLE);
                    }else{
                        mImageViewJoker_L45.setVisibility(View.INVISIBLE);
                    }
                    if((mSensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L70) > 0){
                        mImageViewJoker_L70.setVisibility(View.VISIBLE);
                    }else{
                        mImageViewJoker_L70.setVisibility(View.INVISIBLE);
                    }
                    if((mSensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R45) > 0){
                        mImageViewJoker_R45.setVisibility(View.VISIBLE);
                    }else{
                        mImageViewJoker_R45.setVisibility(View.INVISIBLE);
                    }
                    if((mSensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R70) > 0){
                        mImageViewJoker_R70.setVisibility(View.VISIBLE);
                    }else{
                        mImageViewJoker_R70.setVisibility(View.INVISIBLE);
                    }
                    if((mSensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60) > 0){
                        mImageViewJoker_B60.setVisibility(View.VISIBLE);
                    }else{
                        mImageViewJoker_B60.setVisibility(View.INVISIBLE);
                    }
                }


                countSensorInfo++;
            }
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


    private View.OnClickListener mBtnMETestCWOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {

                    try {
                        mControlInterface.resetOdometry(0, 0, 0);
                        mSensorData = activity.getSensorData();
                        float UMBWidth = 1.5f;
                        float [][] PoseArray;
                        int ArrayLength = 8;
                        for (int index = 0; index < ArrayLength; index++) {
                            mSensorData = activity.getSensorData();
                            PoseArray = new float[][]{{UMBWidth, 0, 0, 0},
                            { mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], (float) Math.toRadians(-90), 0},
                            { UMBWidth, -UMBWidth, mSensorData[e_Sensor.Odometry_Theta], 0},
                            { mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], (float) Math.toRadians(-180), 0},
                            { 0, -UMBWidth, mSensorData[e_Sensor.Odometry_Theta], 0},
                            { mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], (float) Math.toRadians(-270), 0},
                            { 0, 0, mSensorData[e_Sensor.Odometry_Theta], 0},
                            { mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], 0, 0}};

                            mControlInterface.absMoveTo(PoseArray[index][0], PoseArray[index][1], PoseArray[index][2], PoseArray[index][3]);
                        }
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };

    private View.OnClickListener mBtnMETestCCWOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        mControlInterface.resetOdometry(0, 0, 0);
                        mSensorData = activity.getSensorData();
                        float UMBWidth = 1.5f;
                        float[][] PoseArray;
                        int ArrayLength = 8;
                        for (int index = 0; index < ArrayLength; index++) {
                            mSensorData = activity.getSensorData();
                            PoseArray = new float[][]{{UMBWidth, 0, 0, 0},
                                    {mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], (float) Math.toRadians(90), 0},
                                    {UMBWidth, UMBWidth, mSensorData[e_Sensor.Odometry_Theta], 0},
                                    {mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], (float) Math.toRadians(180), 0},
                                    {0, UMBWidth, mSensorData[e_Sensor.Odometry_Theta], 0},
                                    {mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], (float) Math.toRadians(270), 0},
                                    {0, 0, mSensorData[e_Sensor.Odometry_Theta], 0},
                                    {mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], 0, 0}};

                            mControlInterface.absMoveTo(PoseArray[index][0], PoseArray[index][1], PoseArray[index][2], PoseArray[index][3]);
                        }
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };

    private View.OnClickListener mBtnCESMotionTest50OnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {

                    try {
                        float MaxBaseVel = 0.5f;
                        mControlInterface.setBaseVelocity(MaxBaseVel);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }

                    // disable drop mechanism
                    try {
                        byte SelDropIR = 5;
                        final byte[] iCmdData = {00, 03, 00, 01, 01, SelDropIR, 01, 00};    // 00: Disable the Andi-Dropping mechanism
                        mControlInterface.directSend(e_CmdID.VendorCmd, iCmdData.length, iCmdData);
                        Thread.sleep(100);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }

                    // disable obstacle avoidance
                    try {
                        int Mode = 0;
                        mControlInterface.setAvoidanceMode(Mode);
                        Thread.sleep(100);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }

                    // set neck posture
                    try {
                        mControlInterface.ctrlNeckJoint(0.0f, 3.0f, 0.0f, 3.0f);
                        Thread.sleep(200);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }

                    // relMove, backward
                    try {
                        mControlInterface.relMoveTo(-1.0f, 0.0f, 0.0f, 0.0f);
                        Thread.sleep(200);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }

                    // relMove, forward
                    try {
                        mControlInterface.relMoveTo(1.0f, 0.0f, 0.0f, 0.0f);
                        Thread.sleep(200);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }

                    // set neck posture
                    try {
                        mControlInterface.ctrlNeckJoint(0.0f, 3.0f, (float) Math.toDegrees(40.0f), 3.0f);
                        Thread.sleep(200);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }

                }
            }).start();
        }
    };

    private View.OnClickListener mBtnCESMotionTest30OnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {

                    try {
                        float MaxBaseVel = 0.3f;
                        mControlInterface.setBaseVelocity(MaxBaseVel);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }

                    // disable drop mechanism
                    try {
                        byte SelDropIR = 5;
                        final byte[] iCmdData = {00, 03, 00, 01, 01, SelDropIR, 01, 00};    // 00: Disable the Andi-Dropping mechanism
                        mControlInterface.directSend(e_CmdID.VendorCmd, iCmdData.length, iCmdData);
                        Thread.sleep(100);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }

                    // disable obstacle avoidance
                    try {
                        int Mode = 0;
                        mControlInterface.setAvoidanceMode(Mode);
                        Thread.sleep(100);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }

                    // set neck posture
                    try {
                        mControlInterface.ctrlNeckJoint(0.0f, 3.0f, 0.0f, 3.0f);
                        Thread.sleep(200);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }

                    // relMove
                    try {
                        mControlInterface.relMoveTo(-1.0f, 0.0f, 0.0f, 0.0f);
                        Thread.sleep(200);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }

                    // relMove, forward
                    try {
                        mControlInterface.relMoveTo(1.0f, 0.0f, 0.0f, 0.0f);
                        Thread.sleep(200);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }

                    // set neck posture
                    try {
                        mControlInterface.ctrlNeckJoint(0.0f, 3.0f, (float) Math.toDegrees(40.0f), 3.0f);
                        Thread.sleep(200);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }

                }
            }).start();
        }
    };

    // QTR Test
    private final static float widthOfTrack = 1.6f;
    private final static float ForwardDist = 0.35f;         // 0.55f+0.5f = 0.35 + 0.375/2 + 0.5 (buffer)
    private final static float RotateSpeed = 0.75f;                             // Assume 0.5 rad/sec ~ 28.6 deg/sec ~ 5cm/sec
    private static float [] targetPoseA, targetPoseB;

    private View.OnClickListener mBtnQTRStopOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {

            new Thread(new Runnable() {
                @Override
                public void run() {
                    QTRFlag = sensorUpdateFlag = false;
                    float iStopTime = 1.0f;
                    try {
                        enableAntiDropping(true);
                        enableFourSegmentDropIR(true);
                        enableGyrodometry(true);
                        mControlInterface.Stop(e_MotorNo.AllWheel, iStopTime);
                        mControlInterface.ctrlNeckJoint(0, iStopTime, (float) Math.toRadians(50), iStopTime);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();

        }
    };


    private View.OnClickListener mBtnQTRTestOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {

            QTRNeckProcess();
            QTRBaseProcess();
        }
    };

    private void QTRNeckProcess() {

        // QTR for neck joints
        new Thread(new Runnable() {
            @Override
            public void run() {
                QTRFlag = true;
                int QTRNeckCount = 0;
                int QTRCycle = Integer.parseInt(mEdt_QTRNeckCycle.getText().toString());
                float[][] NeckArray = { {(float) Math.toRadians(Float.parseFloat(mEdt_QTRYaw0.getText().toString())), (float) Math.toRadians(Float.parseFloat(mEdt_QTRPitch0.getText().toString()))},
                        {(float) Math.toRadians(Float.parseFloat(mEdt_QTRYaw1.getText().toString())), (float) Math.toRadians(Float.parseFloat(mEdt_QTRPitch1.getText().toString()))},
                        {(float) Math.toRadians(Float.parseFloat(mEdt_QTRYaw2.getText().toString())), (float) Math.toRadians(Float.parseFloat(mEdt_QTRPitch2.getText().toString()))},
                        {(float) Math.toRadians(Float.parseFloat(mEdt_QTRYaw3.getText().toString())), (float) Math.toRadians(Float.parseFloat(mEdt_QTRPitch3.getText().toString()))}, };
                float QTRNecktime = Float.parseFloat(mEdt_QTRNeckTime.getText().toString());
                try {
                    while (QTRFlag && mCB_NeckCheck.isChecked() && QTRNeckCount<QTRCycle) {
                        int i = 0;
                        while (i<NeckArray.length && QTRFlag) {
                            msgs_QTRNeck = String.format("(%d) NeckJoint = (%.1f, %.1f, %.1f, %.1f)", QTRNeckCount, Math.toDegrees(NeckArray[i%NeckArray.length][0]), QTRNecktime, Math.toDegrees(NeckArray[i%NeckArray.length][1]), QTRNecktime);
                            msgs = msgs_QTRNeck + " ; " + msgs_QTRBase;
                            activity.runOnUiThread(updateThread);
                            mControlInterface.ctrlNeckJoint(NeckArray[i%NeckArray.length][0], QTRNecktime, NeckArray[i%NeckArray.length][1], QTRNecktime);
                            i++;
                        }
                        QTRNeckCount++;
                    }
                    mControlInterface.ctrlNeckJoint(0, 2.0f, (float) Math.toRadians(50), 2.0f);     // Return back to the original direction
                } catch (RemoteException e) {
                    msgs = "NeckOnClick " + "RemoteException : " + e.toString();
                    activity.runOnUiThread(updateThread);
                    e.printStackTrace();
                }
            }
        }).start();
    }

    private void QTRBaseProcess() {
        new Thread(new Runnable() {
            @Override
            public void run() {
                int result, I2C_Counter;
                QTRCount = 0;
                QTRFlag = sensorUpdateFlag = true;
                targetPoseA = new float[] {Float.parseFloat(mEdt_xA.getText().toString()), Float.parseFloat(mEdt_yA.getText().toString()), (float) Math.toRadians(Float.parseFloat(mEdt_thetaA.getText().toString()))};
                targetPoseB = new float[] {Float.parseFloat(mEdt_xB.getText().toString()), Float.parseFloat(mEdt_yB.getText().toString()), (float) Math.toRadians(Float.parseFloat(mEdt_thetaB.getText().toString()))};

                // Initialization by resetting the current odometry
                try {
                    enableAntiDropping(true);
                    enableFourSegmentDropIR(true);
                    enableGyrodometry(true);
                    mControlInterface.setAvoidanceMode(1);
                    mControlInterface.setBaseVelocity(0.5f);
                    mControlInterface.resetOdometry(targetPoseA[0], targetPoseA[1], targetPoseA[2]);

                    //
                    while ( QTRFlag && mCB_BaseCheck.isChecked() && (QTRCount < Integer.parseInt(mEdt_QTRCycle.getText().toString())) ) {
                        QTRCount++;
                        I2C_Counter = 0;

                        // Go from A to B
                        targetPoseA = new float[] {mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], mSensorData[e_Sensor.Odometry_Theta]};
                        msgs_QTRBase = String.format("0. QTR Test: (%d) from A(%.3f, %.3f, %.1f) in (m, m, deg)", QTRCount, targetPoseA[0], targetPoseA[1], (float) Math.toDegrees(targetPoseA[2]));
                        msgs = msgs_QTRBase + " ; " + msgs_QTRNeck ;
                        activity.runOnUiThread(updateThread);
                        Log.i(TAG, msgs);

                        result = mControlInterface.goFromAToB(targetPoseA[0], targetPoseA[1], targetPoseA[2], targetPoseB[0], targetPoseB[1], targetPoseA[2]);
                        Log.i(TAG, String.format("1. Result = %d :Stop at B(%.3f, %.3f, %.1f) in (m, m, deg)", result, mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], (float) Math.toDegrees(mSensorData[e_Sensor.Odometry_Theta]) ));

                        // Check the return value and do some calculation
                        if ( result>e_rtn.Initial ) {
                            QTRCount--;
                            enableAntiDropping(true);
                            mControlInterface.resetOdometry( targetPoseA[0], targetPoseB[1], 0);
                            msgs_QTRBase = "No anti-dropping mechanism is triggered. Please check the Drop IR sensors first!";
                            msgs = msgs_QTRBase + " ; " + msgs_QTRNeck;
                            activity.runOnUiThread(updateThread);
                            Log.i(TAG, msgs);
                        } else if ( result == e_rtn.FailDropIR_Lifted) {
                            while( (mSensorStatus[e_Status.DropIRFlag] == 31) && QTRFlag) {
                                I2C_Counter++;
                                msgs_QTRBase = String.format("I2C bus is hanged up for %d (sec) with DropIRFlag: %d", I2C_Counter*5, mSensorStatus[e_Status.DropIRFlag]);
                                msgs = msgs_QTRBase + " ; " + msgs_QTRNeck;
                                activity.runOnUiThread(updateThread);
                                Log.i(TAG, msgs_QTRBase);
                                Thread.sleep(5000);
                            }
                            if ( QTRFlag ) {    // set the odometry as ( 1.3<x<3.5, y=1.8, theta), and then retry the whole process again
                                QTRCount--;
                                enableAntiDropping(true);
                                mControlInterface.resetOdometry( Math.max(Math.min(mSensorData[e_Sensor.Odometry_X], targetPoseB[0]-2), targetPoseA[0]), targetPoseB[1], mSensorData[e_Sensor.Odometry_Theta]);
                            } else {
                                break;
                            }
                        } else if ( result == e_rtn.FailDropIR_LR70 || result == e_rtn.FailDropIR_L70 || result == e_rtn.FailDropIR_R70) {
                            targetPoseA = recoverFromAntiDrop();
                            mControlInterface.resetOdometry(targetPoseA[0], targetPoseA[1], targetPoseA[2]);
                            Log.i(TAG, String.format("5. targetPoseA(%.3f, %.3f, %.3f)", targetPoseA[0], targetPoseA[1], targetPoseA[2]));
                        } else if ( result == e_rtn.FailTimeout || result == e_rtn.ResetStartPoint ) {
                            QTRCount--;
                            mControlInterface.setBaseVelocity(0.3f);
                            mControlInterface.relMoveTo(-0.1f, 0, (float) Math.toRadians(90), 0);
                            Thread.sleep(1000);
                            mControlInterface.resetOdometry( 1.3f, targetPoseB[1], 0 );
                            msgs_QTRBase = String.format("Recover from FailTimeout or ResetStartPoint state at (%.3f, %.3f, 0)", targetPoseA[0], targetPoseB[1]);
                            msgs = msgs_QTRBase + " ; " + msgs_QTRNeck;
                            activity.runOnUiThread(updateThread);
                            Log.i(TAG, msgs);
                        } else if ( result == e_rtn.FailObstacle ) {
                            msgs_QTRBase = "Zenbo is stopped due to the StopCondition -> Check A and B locations";
                            msgs = msgs_QTRBase + " ; " + msgs_QTRNeck;
                            activity.runOnUiThread(updateThread);
                            Log.i(TAG, msgs);
                            break;
                        } else if ( result == e_rtn.FailLoadMap) {
                            msgs_QTRBase = String.format("Error(%d): Fail to load map.bmp, and please check the map.", result);
                            msgs = msgs_QTRBase + " ; " + msgs_QTRNeck;
                            activity.runOnUiThread(updateThread);
                            Log.i(TAG, String.format("Stop QTR at %d times with ", QTRCount) + msgs);
                        } else {    // result < 0
                            msgs_QTRBase = String.format("QTR testing is failed with error code: %d", result);
                            msgs = msgs_QTRBase + " ; " + msgs_QTRNeck;
                            activity.runOnUiThread(updateThread);
                            Log.i(TAG, msgs);
                        }
                    }
                } catch (RemoteException e) {
                    msgs_QTRBase = "RemoteException : " + e.toString();
                    msgs = msgs_QTRBase + " ; " + msgs_QTRNeck;
                    activity.runOnUiThread(updateThread);
                    e.printStackTrace();
                } catch (InterruptedException e) {
                    e.printStackTrace();
                }
            }
        }).start();
    }

    private float[] recoverFromAntiDrop() {

        // Move backward a little bit first and then rotate in the opposite direction to detect the rear DropIR_B60
        try {
            /**
             * Align the rear caster to parallel the central line
             */
            mControlInterface.setBaseVelocity(0.2f);
            // 1. Select the starting point by detecting the rising edge of the DropIR_Flag_B60
            mControlInterface.ctrlBaseVel(0, RotateSpeed, 1);   // (vx, wz, time) Rotate in CCW
            float startAngle = detectEdge_B60(e_Status.DropIR_Flag_B60);           // Find the left side edge in CCW
            enableAntiDropping(false);              // Disable the anti-drop mechanism, and turn around in CW / CCW

            // 2. Select the ending point by detecting the falling edge of the DropIR_Flag_B60
            mControlInterface.ctrlBaseVel(0, -RotateSpeed, 1);     // (vx, wz, time) Rotate in CW
            Thread.sleep(1500);         // Make sure the rear caster is out of the dropping zone.
            float stopAngle = detectEdge_B60(e_Status.DropIR_Flag_B60);           // Find the left side edge in CCW enableAntiDropping(true);  // Enable the anti-drop mechanism after 500 msec

            // 3. Align the caster toward the other-side target, move forward a little bit (10 cm) to avoid the caster dropping down to the cliff
            float rotateAngle = (float) ((startAngle - stopAngle)/2 - Math.PI);
            Log.i(TAG, String.format("2. Align the caster at %.3f deg in CCW and at %.3f deg in CW, Rotate: %.3f", Math.toDegrees(startAngle), Math.toDegrees(stopAngle), Math.toDegrees(rotateAngle)));

            // 4. Move forward a little bit. This one should be done by a coordinate transformation matrix.
            mControlInterface.relMoveTo((float) (ForwardDist*Math.cos(rotateAngle)), (float) (ForwardDist*Math.sin(rotateAngle)), rotateAngle, 0 );
            Thread.sleep(500);
            mControlInterface.setBaseVelocity(0.5f);
            Log.i(TAG, String.format("3. Align the caster at (%.3f, %.3f, %.3f) with relMoveTo(%.3f, %.3f, %.3f)", mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], Math.toDegrees(mSensorData[e_Sensor.Odometry_Theta]), ForwardDist*Math.cos(rotateAngle), ForwardDist*Math.sin(rotateAngle), Math.toDegrees(rotateAngle)) );

        } catch (RemoteException e) {
            e.printStackTrace();
        } catch (InterruptedException e) {
            e.printStackTrace();
        }

        // 5. Estimate the current pose of the robot based on both sides of sonars.
        return new float[]{targetPoseA[0], estimateCurrentPose_iyA(), 0};
    }


    private void enableFourSegmentDropIR(boolean mode) {
        byte[] iCmdData;

        if ( mode ) iCmdData = new byte[]{03, 00, 01, 02, 01, 00, 00, 00};    // 01: Enable the four-segment algorithm for the dropping IR
        else        iCmdData = new byte[]{03, 00, 01, 02, 00, 00, 00, 00};    // 00: Disable the four-segment algorithm for the dropping IR

        try {
            mControlInterface.directSend(e_CmdID.SetOdometry, iCmdData.length, iCmdData);   // CmdID:0x1A, setOdometry, is the same with the enableGyrodometry.
            Thread.sleep(100);
        } catch (RemoteException e) {
            e.printStackTrace();
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
    }

    private void enableGyrodometry(boolean mode) {
        byte[] iCmdData;

        if ( mode ) iCmdData = new byte[]{04, 00, 01, 02, 01, 00, 00, 00};    // 01: Enable the Gyrodometry mechanism
        else        iCmdData = new byte[]{04, 00, 01, 02, 00, 00, 00, 00};    // 00: Disable the Gyrodometry mechanism

        try {
            mControlInterface.directSend(e_CmdID.SetOdometry, iCmdData.length, iCmdData);   // CmdID:0x1A, setOdometry, is the same with the enableGyrodometry.
            Thread.sleep(100);
        } catch (RemoteException e) {
            e.printStackTrace();
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
    }

    private void enableAntiDropping(boolean mode) {
        byte SelDropIR = 5; // All drop IR sensors
        byte[] iCmdData;

        if (mode) { // Enable the anti-dropping mechanism
            iCmdData = new byte[]{00, 03, 00, 01, 01, SelDropIR, 00, 00};    // 00: Enable the Anti-Dropping mechanism
            //Log.i(TAG, String.format("Enable Drop IR(%d) %d, %d, %d, %d, %d, %d, %d", e_CmdID.VendorCmd, iCmdData[0], iCmdData[1], iCmdData[2], iCmdData[3], iCmdData[4], iCmdData[5], iCmdData[6]) );
        } else {
            iCmdData = new byte[]{00, 03, 00, 01, 01, SelDropIR, 01, 00};    // 01: Disable the Drop IR functions
            //Log.i(TAG, String.format("Disable Drop IR(%d) %d, %d, %d, %d, %d, %d, %d", e_CmdID.VendorCmd, iCmdData[0], iCmdData[1], iCmdData[2], iCmdData[3], iCmdData[4], iCmdData[5], iCmdData[6]) );
        }

        try {
            mControlInterface.directSend(e_CmdID.VendorCmd, iCmdData.length, iCmdData);
            Thread.sleep(100);
        } catch (RemoteException e) {
            e.printStackTrace();
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
    }

    private float estimateCurrentPose_iyA() {
        float iy = targetPoseB[1];  // Since the target pose B will not be changed

        mSensorData = activity.getSensorData();
        if ( mSensorData[e_Sensor.Sonar_Left]<0.8 && mSensorData[e_Sensor.Sonar_Right]<0.8) {   // 1.6/2 - 0.375/2 = 0.615 m
            iy = iy + (mSensorData[e_Sensor.Sonar_Right] - mSensorData[e_Sensor.Sonar_Left])/2;
        } else if ( mSensorData[e_Sensor.Sonar_Left]<0.8 ) {
            iy = iy + (widthOfTrack/2 - mSensorData[e_Sensor.Sonar_Left]);
        } else if ( mSensorData[e_Sensor.Sonar_Right]<0.8 ) {
            iy = iy + (mSensorData[e_Sensor.Sonar_Right] - widthOfTrack/2);
        }
        Log.i(TAG, String.format("4. estimateCurrentPose iy = %.3f with Sonar_L/R = (%.3f, %.3f)", iy, mSensorData[e_Sensor.Sonar_Left], mSensorData[e_Sensor.Sonar_Right]));

        return iy ;   // Since the map is expanded,
    }

    private float detectEdge_B60(int mDropIR_Flag) {    // The DropIR_Flag_B60 is triggered, and the position is defined as the edge of the DropIR
        int Timeout_detectEdge = 500;                   // 10 sec = 20 msec * 500 cycles
        int Count_detectEdge = 0, count_debounce = 0;

        try {
            enableAntiDropping(true);
            while ( count_debounce<3 ) {                // Set three cycles as the debounce window

                Thread.sleep(20);
                if ( Count_detectEdge >= Timeout_detectEdge ) {
                    msgs_QTRBase = "Timeout (>=10 sec) in detectEdge_B60! (Maybe zenbo is not close to the edge!)";
                    msgs = msgs_QTRBase + " ; " + msgs_QTRNeck;
                    activity.runOnUiThread(updateThread);
                    Log.i(TAG, msgs);
                    break;
                } else if ( (mSensorStatus[e_Status.DropIRFlag] & mDropIR_Flag)<=0 ) {
                    count_debounce = 0;
                } else if ( (mSensorStatus[e_Status.DropIRFlag] & mDropIR_Flag)>0 ) {
                    count_debounce++;
                    // Log.i(TAG, String.format("count_debounce = %d", count_debounce));
                }
                Count_detectEdge++;
            }
            mControlInterface.remoteCtrlBase(0);    // Emergency stop
            Thread.sleep(500);

        } catch (InterruptedException e) {
            e.printStackTrace();
        } catch (RemoteException e1) {
            e1.printStackTrace();
        }
        return mSensorData[e_Sensor.Odometry_Theta];
    }



    private static TextView mTxtStatusUpdate, mTxtSensorInfo;
    private ProgressBar mProgressBar_SonarLeft, mProgressBar_SonarFL, mProgressBar_SonarFC, mProgressBar_SonarFR, mProgressBar_SonarRight, mProgressBar_SonarRear;
    private TextView mTxtSonarRight, mTxtSonarFR, mTxtSonarFC, mTxtSonarFL, mTxtSonarLeft, mTxtSonarRear;
    // ME Test
    private ImageButton mBtnMETestCW, mBtnMETestCCW;
    // QTR Test
    private CheckBox mCB_NeckCheck, mCB_BaseCheck;
    private EditText mEdt_QTRNeckCycle, mEdt_QTRYaw0, mEdt_QTRPitch0, mEdt_QTRYaw1, mEdt_QTRPitch1, mEdt_QTRYaw2, mEdt_QTRPitch2, mEdt_QTRYaw3, mEdt_QTRPitch3, mEdt_QTRNeckTime;
    private EditText mEdt_QTRCycle, mEdt_xA, mEdt_yA, mEdt_thetaA, mEdt_xB, mEdt_yB, mEdt_thetaB;
    private ImageButton mBtnQTRStop, mBtnQTRTest;
    private ImageView mImageViewJoker_L45, mImageViewJoker_L70, mImageViewJoker_R45, mImageViewJoker_R70, mImageViewJoker_B60;
    // Q / SQ / QTC Test
    private ImageButton mBtnGoAwayDockingStation_Q, mBtnGoBackDockingStation_Q, mBtnStopDocking_Q, mBtnReleaseBase_Q, mBtnResetOdometry_Q, mBtnGoFromAToB_Q, mBtnAntiDrop_Q;
    // CES ME Test
    private Button mBtnCESMotionTest50, mBtnCESMotionTest30;

    private void findViews() {
        mTxtStatusUpdate = (TextView) mVendorView.findViewById(R.id.txtVendor_StatusUpdate);
        mTxtSensorInfo = (TextView) mVendorView.findViewById(R.id.txtSensorInfo);

        // Sonar data display
        mProgressBar_SonarLeft = (ProgressBar) mVendorView.findViewById(R.id.progressBar_SonarLeft);
        mProgressBar_SonarFL = (ProgressBar) mVendorView.findViewById(R.id.progressBar_SonarFL);
        mProgressBar_SonarFC = (ProgressBar) mVendorView.findViewById(R.id.progressBar_SonarFC);
        mProgressBar_SonarFR = (ProgressBar) mVendorView.findViewById(R.id.progressBar_SonarFR);
        mProgressBar_SonarRight = (ProgressBar) mVendorView.findViewById(R.id.progressBar_SonarRight);
        mProgressBar_SonarRear = (ProgressBar) mVendorView.findViewById(R.id.progressBar_SonarRear);
        mTxtSonarRight = (TextView) mVendorView.findViewById(R.id.txtSonarRight);
        mTxtSonarFR = (TextView) mVendorView.findViewById(R.id.txtSonarFR);
        mTxtSonarFC = (TextView) mVendorView.findViewById(R.id.txtSonarFC);
        mTxtSonarFL = (TextView) mVendorView.findViewById(R.id.txtSonarFL);
        mTxtSonarLeft = (TextView) mVendorView.findViewById(R.id.txtSonarLeft);
        mTxtSonarRear = (TextView) mVendorView.findViewById(R.id.txtSonarRear);

        // QTR test
        mCB_NeckCheck = (CheckBox) mVendorView.findViewById(R.id.CB_NeckCheck);
        mCB_BaseCheck = (CheckBox) mVendorView.findViewById(R.id.CB_BaseCheck);
        mEdt_QTRNeckCycle = (EditText) mVendorView.findViewById(R.id.edt_QTRNeckCycle);
        mEdt_QTRYaw0 = (EditText) mVendorView.findViewById(R.id.edt_QTRYaw0);
        mEdt_QTRPitch0 = (EditText) mVendorView.findViewById(R.id.edt_QTRPitch0);
        mEdt_QTRYaw1 = (EditText) mVendorView.findViewById(R.id.edt_QTRYaw1);
        mEdt_QTRPitch1 = (EditText) mVendorView.findViewById(R.id.edt_QTRPitch1);
        mEdt_QTRYaw2 = (EditText) mVendorView.findViewById(R.id.edt_QTRYaw2);
        mEdt_QTRPitch2 = (EditText) mVendorView.findViewById(R.id.edt_QTRPitch2);
        mEdt_QTRYaw3 = (EditText) mVendorView.findViewById(R.id.edt_QTRYaw3);
        mEdt_QTRPitch3 = (EditText) mVendorView.findViewById(R.id.edt_QTRPitch3);
        mEdt_QTRNeckTime = (EditText) mVendorView.findViewById(R.id.edt_QTRNeckTime);

        mEdt_QTRCycle = (EditText) mVendorView.findViewById(R.id.edt_QTRCycle);
        mEdt_xA = (EditText) mVendorView.findViewById(R.id.edt_xA);
        mEdt_yA = (EditText) mVendorView.findViewById(R.id.edt_yA);
        mEdt_thetaA = (EditText) mVendorView.findViewById(R.id.edt_thetaA);
        mEdt_xB = (EditText) mVendorView.findViewById(R.id.edt_xB);
        mEdt_yB = (EditText) mVendorView.findViewById(R.id.edt_yB);
        mEdt_thetaB = (EditText) mVendorView.findViewById(R.id.edt_thetaB);
        mBtnQTRTest = (ImageButton) mVendorView.findViewById(R.id.btnQTRTest);
        mBtnQTRStop = (ImageButton) mVendorView.findViewById(R.id.btnQTRNeckStop);

        mImageViewJoker_L45 = (ImageView) mVendorView.findViewById(R.id.imageView_Joker_L45);
        mImageViewJoker_L70 = (ImageView) mVendorView.findViewById(R.id.imageView_Joker_L70);
        mImageViewJoker_R45 = (ImageView) mVendorView.findViewById(R.id.imageView_Joker_R45);
        mImageViewJoker_R70 = (ImageView) mVendorView.findViewById(R.id.imageView_Joker_R70);
        mImageViewJoker_B60 = (ImageView) mVendorView.findViewById(R.id.imageView_Joker_B60);

        // Q / SQ / QTC
        mBtnGoAwayDockingStation_Q = (ImageButton) mVendorView.findViewById(R.id.btnGoAwayDockingStation_Q);
        mBtnGoBackDockingStation_Q = (ImageButton) mVendorView.findViewById(R.id.btnGoBackDockingStation_Q);
        mBtnStopDocking_Q = (ImageButton) mVendorView.findViewById(R.id.btnStopDocking_Q);
        mBtnReleaseBase_Q = (ImageButton) mVendorView.findViewById(R.id.btnReleaseBase_Q);
        mBtnResetOdometry_Q = (ImageButton) mVendorView.findViewById(R.id.btnResetOdometry_Q);
        mBtnGoFromAToB_Q = (ImageButton) mVendorView.findViewById(R.id.btnGoFromAToB_Q);
        mBtnAntiDrop_Q = (ImageButton) mVendorView.findViewById(R.id.btnAntiDrop_Q);

        // ME test
        mBtnMETestCW = (ImageButton) mVendorView.findViewById(R.id.btnMETestCW);
        mBtnMETestCCW = (ImageButton) mVendorView.findViewById(R.id.btnMETestCCW);

        // CES ME test
        mBtnCESMotionTest50 = (Button) mVendorView.findViewById(R.id.btnCESMotionTest50);
        mBtnCESMotionTest30 = (Button) mVendorView.findViewById(R.id.btnCESMotionTest30);
    }

    private void setButtonOnClick() {
        // QTR test
        mBtnQTRStop.setOnClickListener(mBtnQTRStopOnClick);
        mBtnQTRTest.setOnClickListener(mBtnQTRTestOnClick);

        // Q / SQ / QTC
        mBtnGoAwayDockingStation_Q.setOnClickListener(this);
        mBtnGoBackDockingStation_Q.setOnClickListener(this);
        mBtnStopDocking_Q.setOnClickListener(this);  // mBtnStopDocking_Q.setOnClickListener(mBtnBtnStopDocking_QOnClick);
        mBtnReleaseBase_Q.setOnClickListener(this);
        mBtnResetOdometry_Q.setOnClickListener(this);
        mBtnGoFromAToB_Q.setOnClickListener(this);
        mBtnAntiDrop_Q.setOnClickListener(this);

        // ME
        mBtnMETestCW.setOnClickListener(mBtnMETestCWOnClick);
        mBtnMETestCCW.setOnClickListener(mBtnMETestCCWOnClick);

        // CES ME test
        mBtnCESMotionTest50.setOnClickListener(mBtnCESMotionTest50OnClick);
        mBtnCESMotionTest30.setOnClickListener(mBtnCESMotionTest30OnClick);
    }

    @Override
    public void onClick(View mVendorView) {

        switch (mVendorView.getId()) {
            case R.id.btnGoAwayDockingStation_Q:
                sensorUpdateFlag = true;
                GoAwayDockingStation();
                break;
            case R.id.btnGoBackDockingStation_Q:
                sensorUpdateFlag = true;
                GoBackDockingStation();
                break;
            case R.id.btnStopDocking_Q:
                StopDocking();
                sensorUpdateFlag = false;
                break;
            case R.id.btnReleaseBase_Q:
                sensorUpdateFlag = true;
                ReleaseBase();
                break;
            case R.id.btnResetOdometry_Q:
                sensorUpdateFlag = true;
                ResetOdometry();
                break;
            case R.id.btnGoFromAToB_Q:
                sensorUpdateFlag = true;
                GoFromAToB();
                break;
            case R.id.btnAntiDrop_Q:
                sensorUpdateFlag = true;
                AntiDrop();
                break;
            default:
                break;
        }
    }


    private void GoAwayDockingStation() {
        new Thread(new Runnable() {
            @Override
            public void run() {

                try {
                    msgs = String.format("Go Away Docking Station:");
                    activity.runOnUiThread(updateThread);
                    mControlInterface.goBackAwayStation(e_Docking.Mode_Away);
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
        }).start();
    }

    private void GoBackDockingStation() {
        new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    // Reset the settings including obstacle-avoidance mode and anti-dropping mode based on the 4-segment algorithm
                    mControlInterface.setAvoidanceMode(0);
                    enableFourSegmentDropIR(true);
                    enableAntiDropping(true);

                    // Near-field docking algorithm
                    msgs = String.format("Start the near-Field searching process ...");
                    activity.runOnUiThread(updateThread);
                    Log.i(TAG, msgs);

                    int result = mControlInterface.goBackAwayStation(e_Docking.Mode_Back);
                    if ( result==e_rtn.FailDocking_3Times ) {
                        msgs = String.format("Retry Near-Field Docking more than 3 times ...");
                    } else {
                        msgs = String.format("Near-Field searching algorithm with Result: %d ", result );
                    }
                    activity.runOnUiThread(updateThread);
                    Log.i(TAG, msgs);
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
        }).start();
    }

    private void StopDocking() {
        new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    msgs = "Stop Docking Process!";
                    activity.runOnUiThread(updateThread);
                    mControlInterface.goBackAwayStation(e_Docking.Mode_Stop);
                    enableFourSegmentDropIR(false);
                    enableAntiDropping(false);
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
        }).start();
    }

    private void ReleaseBase() {
        try {
            msgs = "Release the Base!";
            activity.runOnUiThread(updateThread);
            mControlInterface.Stop(e_MotorNo.ReleaseBase, 0);
        } catch (RemoteException e) {
            e.printStackTrace();
        }
    }

    private void ResetOdometry() {
        try {
            msgs = "Reset odometry as (2.0, 1.0, 90)!";
            activity.runOnUiThread(updateThread);
            mControlInterface.resetOdometry(2.0f, 1.0f, (float) Math.toRadians(90));
        } catch (RemoteException e) {
            e.printStackTrace();
        }
    }

    private void GoFromAToB() {
        new Thread(new Runnable() {
            @Override
            public void run() {
                float [] mSensorData = activity.getSensorData();

                try {
                    mControlInterface.setAvoidanceMode(1);
                    byte[] iCmdData = {00, 03, 00, 01, 01, 05, 01, 00};    // 01: Disable the Anti-Dropping mechanism
                    mControlInterface.directSend(e_CmdID.VendorCmd, iCmdData.length, iCmdData);
                    mControlInterface.setBaseVelocity(0.5f);
                    msgs = String.format("Go Away Docking Station: A(%.3f, %.3f, %.1f) -> B(%.3f, %.3f, %.1f)", mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], Math.toDegrees(mSensorData[e_Sensor.Odometry_Theta]), 2.0f, 3.0f, 90.0f);
                    activity.runOnUiThread(updateThread);
                    mControlInterface.ctrlNeckJoint(0, 1, 0, 1);
                    mControlInterface.goFromAToB(mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], mSensorData[e_Sensor.Odometry_Theta], 2.0f, 3.0f, (float) Math.toRadians(-90));
                    mControlInterface.ctrlNeckJoint(0, 1, (float) Math.toRadians(50), 1);    // Let the head face to the
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
        }).start();
    }

    private void AntiDrop() {
        new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    // Enable the anti-dropping mechanism
                    mControlInterface.setAvoidanceMode(0);
                    enableFourSegmentDropIR(true);
                    enableAntiDropping(true);
                    mControlInterface.setBaseVelocity(0.5f);

                    msgs = String.format("Start Anti-Dropping Mechanism: (%.3f, %.3f, %.1f, %.1f) ", 3.0f, 0.0f, 0.0f, 0.0f);
                    activity.runOnUiThread(updateThread);
                    mControlInterface.ctrlNeckJoint(0, 1, 0, 1);
                    int result = mControlInterface.relMoveTo(3, 0, 0, 0);
                    mControlInterface.ctrlNeckJoint(0, 1, (float) Math.toRadians(50), 1);    // Let the head face to the user
//
                    Log.i(TAG, String.format("DropIR Status = %d", result));
                    // Enable the anti-dropping mechanism
//                    enableFourSegmentDropIR(false);
//                    enableAntiDropping(false);
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
        }).start();
    }

}
