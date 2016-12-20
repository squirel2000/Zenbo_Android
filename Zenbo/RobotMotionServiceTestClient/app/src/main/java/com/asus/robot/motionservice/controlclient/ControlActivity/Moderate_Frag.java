package com.asus.robot.motionservice.controlclient.ControlActivity;


import android.graphics.Color;
import android.graphics.PorterDuff;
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
import android.widget.CompoundButton;
import android.widget.EditText;
import android.widget.ImageButton;
import android.widget.ImageView;
import android.widget.ProgressBar;
import android.widget.Switch;
import android.widget.TextView;

import com.asus.robot.motionservice.aidl.MotionControl;
import com.asus.robot.motionservice.controlclient.R;
import com.asus.robot.motionservice.controlclient.constant.e_Sensor;
import com.asus.robot.motionservice.controlclient.constant.e_Status;
import com.asus.robot.motionservice.controlclient.constant.e_rtn;

/**
 * A simple {@link Fragment} subclass.
 */
public class Moderate_Frag extends Fragment {
    private final static String TAG = "Moderate_Frag";
    private static String msgs = "";
    private View mModerateView;
    private MotionControl mControlInterface;
    private static float [] mSensorData;
    private static int[] mSensorStatus;
    private BumpDetection mBumpDetection = new BumpDetection();
    ControlActivity activity = new ControlActivity();

    private boolean isBreak = false;

    public Moderate_Frag() {
        // Required empty public constructor
    }

    private Handler mHandlerSensor = new Handler();
    @Override
    public View onCreateView(LayoutInflater inflater, ViewGroup container,
                             Bundle savedInstanceState) {
        // Inflate the layout for this fragment
        mModerateView = inflater.inflate(R.layout.moderate_frag, container, false);
        mControlInterface = ((ControlActivity) getActivity()).getControlInterface();

        findViews();
        setButtonOnClick();
        mHandlerSensor.postDelayed(SensorRunnable, 1000);
        mSwt_dummyCoordinate.setOnCheckedChangeListener(new CompoundButton.OnCheckedChangeListener() {
            @Override
            public void onCheckedChanged(CompoundButton buttonView, boolean isChecked) {
                if(isChecked){
                    try {
                        mControlInterface.createDummyCoordinate(true);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                    mSensorData = activity.getSensorData();
                    msgs = String.format("Create Dummy Coordinate(%3.1f, %3.1f, %3.1f)", mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], Math.toDegrees(mSensorData[e_Sensor.Odometry_Theta]));
                    activity.runOnUiThread(updateThread);
                } else{
                    try {
                        mControlInterface.createDummyCoordinate(false);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                    msgs = String.format("Default Dummy Coordinate(%d, %d, %d)",0, 0, 0);
                    activity.runOnUiThread(updateThread);
                }
            }
        });

        return mModerateView;
    }

    @Override
    public void onDestroyView() {
        mHandlerSensor.removeCallbacks(SensorRunnable); //for Sensor timer
        super.onDestroyView();
    }

    // For updating sensor information every 100 msec
    private static String SensorInfo;
    private Runnable SensorRunnable = new Runnable(){
        @Override
        public void run() {
            mHandlerSensor.postDelayed(this, 100);  // Update rate 20 msec
            mSensorData = activity.getSensorData();
            mSensorStatus = activity.getSensorStatus();

            SensorInfo = String.format(" Time: %.2f(sec), OCP: %d, OTP: %d, Drop: %d, Sonar: %d, Neck: %d, Mobile: %d, EVB: %d, PWM(Y/P): %d, %d, (L/R): %d, %d\n" +
                            " Task.x/y/theta: %.3f(m), %.3f(m), %.1f(deg), IR_45/70: R: %.3f(%.2f), %.3f(%.2f); L: %.3f(%.2f), %.3f(%.2f); B: %.3f(%.2f)",
                    mSensorData[e_Sensor.TimeStamp],
                    mSensorStatus[e_Status.CurrentFlag], mSensorStatus[e_Status.TempFlag], mSensorStatus[e_Status.DropIRFlag], mSensorStatus[e_Status.SonarFlag], mSensorStatus[e_Status.NeckStatus], mSensorStatus[e_Status.BaseStatus], mSensorStatus[e_Status.ExceedVelBound],
                    (int) mSensorData[e_Sensor.MotorPWM_Yaw], (int) mSensorData[e_Sensor.MotorPWM_Pitch], (int) mSensorData[e_Sensor.MotorPWM_LeftWheel], (int) mSensorData[e_Sensor.MotorPWM_RightWheel],
                    mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], Math.toDegrees(mSensorData[e_Sensor.Odometry_Theta]),
                    mSensorData[e_Sensor.DropIR_Dist_R45], mSensorData[e_Sensor.DropIR_Rate_R45], mSensorData[e_Sensor.DropIR_Dist_R70], mSensorData[e_Sensor.DropIR_Rate_R70], mSensorData[e_Sensor.DropIR_Dist_L45], mSensorData[e_Sensor.DropIR_Rate_L45], mSensorData[e_Sensor.DropIR_Dist_L70], mSensorData[e_Sensor.DropIR_Rate_L70], mSensorData[e_Sensor.DropIR_Dist_B60], mSensorData[e_Sensor.DropIR_Rate_B60]);
            mTxtSensorInfo.setText(SensorInfo);
            displaySonarBar(mSensorData);
            displayDropIRImage();
            displayBumpDetection(mBumpDetection.getBumpDetectionResult());

        }
    };

    private void displaySonarBar(float [] SensorData) {
        ProgressBar[] mProgressBar = new ProgressBar[]{mProgressBar_SonarFL, mProgressBar_SonarFC, mProgressBar_SonarFR, mProgressBar_SonarLeft, mProgressBar_SonarRight, mProgressBar_SonarRear};
        TextView[] mTextSonar = new TextView[]{mTxtSonarFL, mTxtSonarFC, mTxtSonarFR, mTxtSonarLeft, mTxtSonarRight, mTxtSonarRear};

        for (int i = 0; i<6; i++) {
            mTextSonar[i].setText(String.format("%.2f (m)", (SensorData[e_Sensor.Sonar_FL+i])) );
            mProgressBar[i].setProgress((int) (SensorData[e_Sensor.Sonar_FL+i] * 100) );

            if ( SensorData[e_Sensor.Sonar_FL+i] <= 0.35)
                mProgressBar[i].getProgressDrawable().setColorFilter(Color.RED, PorterDuff.Mode.SRC_IN);
            else if ( SensorData[e_Sensor.Sonar_FL+i] > 0.60)
                mProgressBar[i].getProgressDrawable().setColorFilter(Color.LTGRAY, PorterDuff.Mode.SRC_IN);
            else
                mProgressBar[i].getProgressDrawable().setColorFilter(Color.GREEN, PorterDuff.Mode.SRC_IN);
        }
    }

    private void displayDropIRImage() {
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

    private void displayBumpDetection(int BumpStatus) {

        if (BumpStatus >= e_rtn.Initial) {
            mTxtBumpStatus.setText("None");
            mTxtBumpStatus.setTextColor(Color.LTGRAY);
        } else if ( BumpStatus == e_rtn.BumpDetect_Kidnap ) {
            mTxtBumpStatus.setText("KN");
            mTxtBumpStatus.setTextColor(Color.BLACK);
        } else if ( BumpStatus >= e_rtn.BumpDetect_OverProtection ) {       // Note that e_rtn.BumpDetect_OverProtection = -501
            mTxtBumpStatus.setText("OP");
            mTxtBumpStatus.setTextColor(Color.BLUE);
        } else if ( BumpStatus >= e_rtn.BumpDetect_DynamicOverPWMWheel ) {
            mTxtBumpStatus.setText("PWM");
            mTxtBumpStatus.setTextColor(Color.GREEN);
        } else {
            mTxtBumpStatus.setText("Bump");
            mTxtBumpStatus.setTextColor(Color.RED);
        }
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

    private View.OnClickListener mBtnNeckOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            final float iYawAngle = (float) Math.toRadians(Float.parseFloat(mEdtYawAngle.getText().toString()));
            final float iYawTime = Float.parseFloat(mEdtYawTime.getText().toString());
            final float iPitchAngle = (float) Math.toRadians(Float.parseFloat(mEdtPitchAngle.getText().toString()));
            final float iPitchTime = Float.parseFloat(mEdtPitchTime.getText().toString());

            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        msgs = String.format("CtrlNeckJoint(Yaw, YawTime, Pitch, PitchTime) = (%3.1f, %3.1f, %3.1f, %3.1f)", Math.toDegrees(iYawAngle), iYawTime, Math.toDegrees(iPitchAngle), iPitchTime);
                        activity.runOnUiThread(updateThread);
                        mControlInterface.ctrlNeckJoint(iYawAngle, iYawTime, iPitchAngle, iPitchTime);
                    } catch (RemoteException e) {
                        msgs = "NeckOnClick " + "RemoteException : " + e.toString();
                        activity.runOnUiThread(updateThread);
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };

    private static int AvoidMode = 1;
    private static boolean relMoveTo_flag;
    private View.OnClickListener btnRelMoveToOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            final int iRelCycles = Integer.parseInt(mEdt_relCycles.getText().toString());
            final float iRelX = Float.parseFloat(mEdt_relX.getText().toString());
            final float iRelY = Float.parseFloat(mEdt_relY.getText().toString());
            final float iRelTheta = (float) Math.toRadians(Float.parseFloat(mEdt_relTheta.getText().toString()));
            final float iRelTime = Float.parseFloat(mEdt_relTime.getText().toString());
            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        relMoveTo_flag = true;
                        int index=0;
                        while ( index<iRelCycles && relMoveTo_flag) {
                            msgs = String.format("(%d/%d) relMoveTo(%3.1f, %3.1f, %3.1f, %3.1f)",  index+1, iRelCycles, iRelX, iRelY, Math.toDegrees(iRelTheta), iRelTime);
                            activity.runOnUiThread(updateThread);
                            mControlInterface.relMoveTo(iRelX, iRelY, iRelTheta, iRelTime, AvoidMode);
                            Log.i(TAG, msgs);
                            if ( iRelCycles>1 ) {
                                Thread.sleep(1000);
                            }
                            index++;
                        }
                    } catch (RemoteException e) {
                        msgs = "RelMoveToOnClick " + "RemoteException! Please rebind the motion service";
                        activity.runOnUiThread(updateThread);
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };

    private View.OnClickListener btnRelMoveStopOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            try {
                mControlInterface.remoteCtrlBase(0, AvoidMode);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
            relMoveTo_flag = false;
        }
    };

    private View.OnClickListener CB_AvoidModeOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            if (((CheckBox) v).isChecked())
                AvoidMode = 1;
            else
                AvoidMode = 0;
        }
    };

    private int absAvoidMode = 1;
    private View.OnClickListener CB_absAvoidModeOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            if (((CheckBox) v).isChecked())
                absAvoidMode = 1;
            else
                absAvoidMode = 0;
        }
    };


    private View.OnClickListener btnAbsMoveToOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {
                    float absX = Float.parseFloat(mEdt_absX.getText().toString());   // Integer.parseInt
                    float absY = Float.parseFloat(mEdt_absY.getText().toString());
                    float absTheta = (float) Math.toRadians(Float.parseFloat(mEdt_absTheta.getText().toString()));
                    float absTime = Float.parseFloat(mEdt_absTime.getText().toString());

                    msgs = String.format("absMoveTo(%3.1f, %3.1f, %3.1f, %3.1f, %d)",absX, absY, absTheta, absTime, absAvoidMode);
                    activity.runOnUiThread(updateThread);
                    try {
                        mControlInterface.absMoveTo(absX, absY, absTheta, absTime, absAvoidMode);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }

    };


    private View.OnClickListener mBtnPathFindingOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
//            Toast.makeText(activity, String.format("Find path from (%3.1f m, %3.1f m, %3.1f deg) to (%3.1f m, %3.1f m, %3.1f deg)", ixA, iyA, Math.toDegrees(ithetaA), ixB, iyB, Math.toDegrees(ithetaB)), Toast.LENGTH_LONG).show();

            new Thread(new Runnable() {
                @Override
                public void run() {
                    int iSessionA = Integer.parseInt(mEdt_SessionA.getText().toString());
                    int iSubmapA = Integer.parseInt(mEdt_SubmapA.getText().toString());
                    float ixA = Float.parseFloat(mEdt_xA.getText().toString());   // Integer.parseInt
                    float iyA = Float.parseFloat(mEdt_yA.getText().toString());
                    float ithetaA = (float) Math.toRadians(Float.parseFloat(mEdt_thetaA.getText().toString()));
                    int iSessionB = Integer.parseInt(mEdt_SessionB.getText().toString());
                    int iSubmapB = Integer.parseInt(mEdt_SubmapB.getText().toString());
                    float ixB = Float.parseFloat(mEdt_xB.getText().toString());
                    float iyB = Float.parseFloat(mEdt_yB.getText().toString());
                    float ithetaB = (float) Math.toRadians(Float.parseFloat(mEdt_thetaB.getText().toString()));
                    boolean execute = false;
                    if ( mCB_Execute.isChecked() )  execute = true;

                    try {
                        msgs = String.format("PathFinding from (%3.1f, %3.1f, %3.1f) to (%3.1f, %3.1f, %3.1f) in (m, m, deg)", ixA, iyA, Math.toDegrees(ithetaA), ixB, iyB, Math.toDegrees(ithetaB));
                        activity.runOnUiThread(updateThread);
                        // mControlInterface.goFromAToB(ixA, iyA, ithetaA, ixB, iyB, ithetaB);
                        mControlInterface.goFromAToBSubmap(iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute);
                    } catch (RemoteException e) {
                        msgs = "PathFindingOnClick" + "RemoteException! Please rebind the motion service";
                        activity.runOnUiThread(updateThread);
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };



    private View.OnClickListener btnPocketMonOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {

            new Thread(new Runnable() {
                @Override
                public void run() {
                    // open android default application
//                    Intent intent = new Intent(Intent.ACTION_MAIN);
//                    intent.setPackage("com.google.android.youtube");
//                    intent.setFlags(Intent.FLAG_ACTIVITY_NEW_TASK);
//                    startActivity(intent);
                    // open other application
//                    Intent intent = getActivity().getPackageManager().getLaunchIntentForPackage("com.asus.testrobotvision");
//                    startActivity(intent);
                    try {
                        float [][] PoseArray =  new float[][]{{0, 0, (float) Math.toRadians(60), 1.5f},
                                {0, 0, (float) Math.toRadians(120), 1.5f},
                                {0, 0, (float) Math.toRadians(180), 1.5f},
                                {0, 0, (float) Math.toRadians(240), 1.5f},
                                {0, 0, (float) Math.toRadians(300), 1.5f},
                                {0, 0, (float) Math.toRadians(360), 1.5f}};
                        int ArrayLength = 6;
                        mControlInterface.createDummyCoordinate(true);
                        for (int index = 0; index < ArrayLength; index++) {
                            mControlInterface.absMoveTo(PoseArray[index][0], PoseArray[index][1], PoseArray[index][2], PoseArray[index][3], 1); // AvoidMode is nonsense for relMoveTo.
                            Thread.sleep(1000);
                        }

                    } catch (RemoteException e) {
                        e.printStackTrace();
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }

    };

    private View.OnClickListener btnTestPassingDoorOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            final int iRelCycles = Integer.parseInt(mEdt_relCycles.getText().toString());
            final float iRelX = Float.parseFloat(mEdt_relX.getText().toString());
            final float iRelY = Float.parseFloat(mEdt_relY.getText().toString());
            final float iRelTheta = (float) Math.toRadians(Float.parseFloat(mEdt_relTheta.getText().toString()));
            final float iRelTime = Float.parseFloat(mEdt_relTime.getText().toString());
            new Thread(new Runnable() {
                @Override
                public void run() {
                try {
                    relMoveTo_flag = true;
                    int index=0;
                    while ( index<iRelCycles && relMoveTo_flag) {
                        msgs = String.format("(%d/%d) relMoveTo(%3.1f, %3.1f, %3.1f, %3.1f)",  index+1, iRelCycles, iRelX, iRelY, Math.toDegrees(iRelTheta), iRelTime);
                        activity.runOnUiThread(updateThread);
                        mControlInterface.testPassingDoor(iRelX, iRelY, iRelTheta, iRelTime, AvoidMode);
                        Log.i(TAG, msgs);
                        if ( iRelCycles>1 ) {
                            Thread.sleep(1000);
                        }
                        index++;
                    }
                } catch (RemoteException e) {
                    msgs = "RelMoveToOnClick " + "RemoteException! Please rebind the motion service";
                    activity.runOnUiThread(updateThread);
                    e.printStackTrace();
                } catch (InterruptedException e) {
                    e.printStackTrace();
                }
                }
            }).start();
        }
    };

    private View.OnClickListener btnVel30OnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            Log.i(TAG, "btnVel30OnClick");
            isBreak = false;
            new Thread(new Runnable() {
                @Override
                public void run() {
                    // set velocity
                    try {
                        mControlInterface.setBaseVelocity(0.3f);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                    for(int i = 0; i < 500; i++) {
                        if(isBreak == false) {
                            // start relMoveTo, long
                            final float iRelX1 = (float) Math.random() * 20.0f - 10.0f;
                            final float iRelY1 = (float) Math.random() * 20.0f - 10.0f;
                            final float iRelTheta1 = (float) Math.random() * 6.28f - 3.14f;
                            try {
                                mControlInterface.relMoveTo(iRelX1, iRelY1, iRelTheta1, 0.0f, 0);
                                Log.i(TAG, String.format("#%d, relMoveTo(%3.4f, %3.4f, %3.4f)", i, iRelX1, iRelY1, iRelTheta1));
                            } catch (RemoteException e) {
                                e.printStackTrace();
                            }
                            // start relMoveTo, med
                            final float iRelX2 = (float) Math.random() * 10.0f - 5.0f;
                            final float iRelY2 = (float) Math.random() * 10.0f - 5.0f;
                            final float iRelTheta2 = (float) Math.random() * 6.28f - 3.14f;
                            try {
                                mControlInterface.relMoveTo(iRelX2, iRelY2, iRelTheta2, 0.0f, 0);
                                Log.i(TAG, String.format("#%d, relMoveTo(%3.4f, %3.4f, %3.4f)", i, iRelX2, iRelY2, iRelTheta2));
                            } catch (RemoteException e) {
                                e.printStackTrace();
                            }
                            // start relMoveTo, short
                            final float iRelX3 = (float) Math.random() * 5.0f - 2.5f;
                            final float iRelY3 = (float) Math.random() * 5.0f - 2.5f;
                            final float iRelTheta3 = (float) Math.random() * 6.28f - 3.14f;
                            try {
                                mControlInterface.relMoveTo(iRelX3, iRelY3, iRelTheta3, 0.0f, 0);
                                Log.i(TAG, String.format("#%d, relMoveTo(%3.4f, %3.4f, %3.4f)", i, iRelX3, iRelY3, iRelTheta3));
                            } catch (RemoteException e) {
                                e.printStackTrace();
                            }
                            // start relMoveTo, very short
                            final float iRelX4 = (float) Math.random() * 2.0f - 1.0f;
                            final float iRelY4 = (float) Math.random() * 2.0f - 1.0f;
                            final float iRelTheta4 = (float) Math.random() * 6.28f - 3.14f;
                            try {
                                mControlInterface.relMoveTo(iRelX4, iRelY4, iRelTheta4, 0.0f, 0);
                                Log.i(TAG, String.format("#%d, relMoveTo(%3.4f, %3.4f, %3.4f)", i, iRelX4, iRelY4, iRelTheta4));
                            } catch (RemoteException e) {
                                e.printStackTrace();
                            }
                        }
                    }
                }
            }).start();
        }
    };

    private View.OnClickListener btnVel50OnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            Log.i(TAG, "btnVel50OnClick");
            isBreak = false;
            new Thread(new Runnable() {
                @Override
                public void run() {
                    // set velocity
                    try {
                        mControlInterface.setBaseVelocity(0.5f);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                    for(int i = 0; i < 500; i++) {
                        if(isBreak == false) {
                            // start relMoveTo, long
                            final float iRelX1 = (float) Math.random() * 20.0f - 10.0f;
                            final float iRelY1 = (float) Math.random() * 20.0f - 10.0f;
                            final float iRelTheta1 = (float) Math.random() * 6.28f - 3.14f;
                            try {
                                mControlInterface.relMoveTo(iRelX1, iRelY1, iRelTheta1, 0.0f, 0);
                                Log.i(TAG, String.format("#%d, relMoveTo(%3.4f, %3.4f, %3.4f)", i, iRelX1, iRelY1, iRelTheta1));
                            } catch (RemoteException e) {
                                e.printStackTrace();
                            }
                            // start relMoveTo, med
                            final float iRelX2 = (float) Math.random() * 10.0f - 5.0f;
                            final float iRelY2 = (float) Math.random() * 10.0f - 5.0f;
                            final float iRelTheta2 = (float) Math.random() * 6.28f - 3.14f;
                            try {
                                mControlInterface.relMoveTo(iRelX2, iRelY2, iRelTheta2, 0.0f, 0);
                                Log.i(TAG, String.format("#%d, relMoveTo(%3.4f, %3.4f, %3.4f)", i, iRelX2, iRelY2, iRelTheta2));
                            } catch (RemoteException e) {
                                e.printStackTrace();
                            }
                            // start relMoveTo, short
                            final float iRelX3 = (float) Math.random() * 5.0f - 2.5f;
                            final float iRelY3 = (float) Math.random() * 5.0f - 2.5f;
                            final float iRelTheta3 = (float) Math.random() * 6.28f - 3.14f;
                            try {
                                mControlInterface.relMoveTo(iRelX3, iRelY3, iRelTheta3, 0.0f, 0);
                                Log.i(TAG, String.format("#%d, relMoveTo(%3.4f, %3.4f, %3.4f)", i, iRelX3, iRelY3, iRelTheta3));
                            } catch (RemoteException e) {
                                e.printStackTrace();
                            }
                            // start relMoveTo, very short
                            final float iRelX4 = (float) Math.random() * 2.0f - 1.0f;
                            final float iRelY4 = (float) Math.random() * 2.0f - 1.0f;
                            final float iRelTheta4 = (float) Math.random() * 6.28f - 3.14f;
                            try {
                                mControlInterface.relMoveTo(iRelX4, iRelY4, iRelTheta4, 0.0f, 0);
                                Log.i(TAG, String.format("#%d, relMoveTo(%3.4f, %3.4f, %3.4f)", i, iRelX4, iRelY4, iRelTheta4));
                            } catch (RemoteException e) {
                                e.printStackTrace();
                            }
                        }
                    }
                }
            }).start();
        }
    };

    private View.OnClickListener btnStopTestOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            Log.i(TAG, "btnStopTestOnClick");
            isBreak = true;
        }
    };



    private static TextView mTxtStatusUpdate, mTxtSensorInfo;
    private Button mBtnNeck, mBtnRelMoveTo, mBtnRelMoveStop, mBtnAbsMoveTo, mBtnRunStory, mBtnStopStory, mBtnTestPassingDoor, mBtnVel30, mBtnVel50, mBtnStopTest;
    private EditText mEdt_relCycles, mEdt_relX, mEdt_relY, mEdt_relTheta, mEdt_relTime, mEdtYawAngle, mEdtYawTime, mEdtPitchAngle, mEdtPitchTime;
    private CheckBox mCB_Execute, mCB_AvoidMode, mCB_absAvoidMode;
    private EditText mEdt_SessionA, mEdt_SubmapA, mEdt_xA, mEdt_yA, mEdt_thetaA, mEdt_SessionB, mEdt_SubmapB, mEdt_xB, mEdt_yB, mEdt_thetaB;
    private ImageButton mBtnPathFinding, mPocketMon;
    private EditText mEdt_absX, mEdt_absY, mEdt_absTheta, mEdt_absTime;
    private Switch mSwt_dummyCoordinate;
    private ProgressBar mProgressBar_SonarLeft, mProgressBar_SonarFL, mProgressBar_SonarFC, mProgressBar_SonarFR, mProgressBar_SonarRight, mProgressBar_SonarRear;
    private TextView mTxtSonarRight, mTxtSonarFR, mTxtSonarFC, mTxtSonarFL, mTxtSonarLeft, mTxtSonarRear, mTxtBumpStatus;
    private ImageView mImageViewJoker_L45, mImageViewJoker_L70, mImageViewJoker_R45, mImageViewJoker_R70, mImageViewJoker_B60;
    private void findViews() {
        mTxtStatusUpdate = (TextView) mModerateView.findViewById(R.id.txtModerate_StatusUpdate);
        mTxtSensorInfo = (TextView) mModerateView.findViewById(R.id.txtSensorInfo);

        // Neck control joint
        mEdtYawAngle = (EditText) mModerateView.findViewById(R.id.edtYawAngle);
        mEdtYawTime = (EditText) mModerateView.findViewById(R.id.edtYawTime);
        mEdtPitchAngle = (EditText) mModerateView.findViewById(R.id.edtPitchAngle);
        mEdtPitchTime = (EditText) mModerateView.findViewById(R.id.edtPitchTime);
        mBtnNeck = (Button) mModerateView.findViewById(R.id.btnNeck);

        // relMoveTo
        mEdt_relCycles = (EditText) mModerateView.findViewById(R.id.edt_relCycles);
        mEdt_relX = (EditText) mModerateView.findViewById(R.id.edt_relX);
        mEdt_relY = (EditText) mModerateView.findViewById(R.id.edt_relY);
        mEdt_relTheta = (EditText) mModerateView.findViewById(R.id.edt_relTheta);
        mEdt_relTime = (EditText) mModerateView.findViewById(R.id.edt_relTime);
        mBtnRelMoveTo = (Button) mModerateView.findViewById(R.id.btnRelMoveTo);
        mBtnRelMoveStop = (Button) mModerateView.findViewById(R.id.btnRelMoveStop);
        mCB_AvoidMode = (CheckBox) mModerateView.findViewById(R.id.CB_AvoidMode);


        // absMoveTo
        mCB_absAvoidMode = (CheckBox) mModerateView.findViewById(R.id.CB_absAvoidMode);
        mEdt_absX = (EditText) mModerateView.findViewById(R.id.edt_absX);
        mEdt_absY = (EditText) mModerateView.findViewById(R.id.edt_absY);
        mEdt_absTheta = (EditText) mModerateView.findViewById(R.id.edt_absTheta);
        mEdt_absTime = (EditText) mModerateView.findViewById(R.id.edt_absTime);
        mBtnAbsMoveTo = (Button) mModerateView.findViewById(R.id.btnAbsMoveTo);
        mSwt_dummyCoordinate = (Switch) mModerateView.findViewById(R.id.swt_dummyCoordinate);

        // A* Path-finding
        mCB_Execute = (CheckBox) mModerateView.findViewById(R.id.CB_Execute);
        mEdt_SessionA = (EditText) mModerateView.findViewById(R.id.edt_SessionA);
        mEdt_SubmapA = (EditText) mModerateView.findViewById(R.id.edt_SubmapA);
        mEdt_xA = (EditText) mModerateView.findViewById(R.id.edt_xA);
        mEdt_yA = (EditText) mModerateView.findViewById(R.id.edt_yA);
        mEdt_thetaA = (EditText) mModerateView.findViewById(R.id.edt_thetaA);
        mEdt_SessionB = (EditText) mModerateView.findViewById(R.id.edt_SessionB);
        mEdt_SubmapB = (EditText) mModerateView.findViewById(R.id.edt_SubmapB);
        mEdt_xB = (EditText) mModerateView.findViewById(R.id.edt_xB);
        mEdt_yB = (EditText) mModerateView.findViewById(R.id.edt_yB);
        mEdt_thetaB = (EditText) mModerateView.findViewById(R.id.edt_thetaB);
        mBtnPathFinding = (ImageButton) mModerateView.findViewById(R.id.btnPathFinding);


        // Sonar data display
        mProgressBar_SonarLeft = (ProgressBar) mModerateView.findViewById(R.id.progressBar_SonarLeft);
        mProgressBar_SonarFL = (ProgressBar) mModerateView.findViewById(R.id.progressBar_SonarFL);
        mProgressBar_SonarFC = (ProgressBar) mModerateView.findViewById(R.id.progressBar_SonarFC);
        mProgressBar_SonarFR = (ProgressBar) mModerateView.findViewById(R.id.progressBar_SonarFR);
        mProgressBar_SonarRight = (ProgressBar) mModerateView.findViewById(R.id.progressBar_SonarRight);
        mProgressBar_SonarRear = (ProgressBar) mModerateView.findViewById(R.id.progressBar_SonarRear);
        mTxtSonarRight = (TextView) mModerateView.findViewById(R.id.txtSonarRight);
        mTxtSonarFR = (TextView) mModerateView.findViewById(R.id.txtSonarFR);
        mTxtSonarFC = (TextView) mModerateView.findViewById(R.id.txtSonarFC);
        mTxtSonarFL = (TextView) mModerateView.findViewById(R.id.txtSonarFL);
        mTxtSonarLeft = (TextView) mModerateView.findViewById(R.id.txtSonarLeft);
        mTxtSonarRear = (TextView) mModerateView.findViewById(R.id.txtSonarRear);

        //
        mImageViewJoker_L45 = (ImageView) mModerateView.findViewById(R.id.imageView_Joker_L45);
        mImageViewJoker_L70 = (ImageView) mModerateView.findViewById(R.id.imageView_Joker_L70);
        mImageViewJoker_R45 = (ImageView) mModerateView.findViewById(R.id.imageView_Joker_R45);
        mImageViewJoker_R70 = (ImageView) mModerateView.findViewById(R.id.imageView_Joker_R70);
        mImageViewJoker_B60 = (ImageView) mModerateView.findViewById(R.id.imageView_Joker_B60);
        mTxtBumpStatus = (TextView) mModerateView.findViewById(R.id.txtBumpStatus);

        // test
        mPocketMon = (ImageButton) mModerateView.findViewById(R.id.btnPocketMon);

        mBtnTestPassingDoor = (Button) mModerateView.findViewById(R.id.btnTestPassingDoor);
        mBtnVel30 = (Button) mModerateView.findViewById(R.id.btnVel30);
        mBtnVel50 = (Button) mModerateView.findViewById(R.id.btnVel50);
        mBtnStopTest = (Button) mModerateView.findViewById(R.id.btnStopTest);

    }


    private void setButtonOnClick() {
        // Neck control joint
        mBtnNeck.setOnClickListener(mBtnNeckOnClick);

        // relMoveTo
        mBtnRelMoveTo.setOnClickListener(btnRelMoveToOnClick);
        mBtnRelMoveStop.setOnClickListener(btnRelMoveStopOnClick);
        mCB_AvoidMode.setOnClickListener(CB_AvoidModeOnClick);

        // absMoveTo
        mBtnAbsMoveTo.setOnClickListener(btnAbsMoveToOnClick);
        mCB_absAvoidMode.setOnClickListener(CB_absAvoidModeOnClick);

        // A* path-finding
        mBtnPathFinding.setOnClickListener(mBtnPathFindingOnClick);

        // test
        mPocketMon.setOnClickListener(btnPocketMonOnClick);

        mBtnTestPassingDoor.setOnClickListener(btnTestPassingDoorOnClick);
        mBtnVel30.setOnClickListener(btnVel30OnClick);
        mBtnVel50.setOnClickListener(btnVel50OnClick);
        mBtnStopTest.setOnClickListener(btnStopTestOnClick);

    }
}
