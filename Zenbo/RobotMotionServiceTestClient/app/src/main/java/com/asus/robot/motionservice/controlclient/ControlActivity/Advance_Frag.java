package com.asus.robot.motionservice.controlclient.ControlActivity;


import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.graphics.Color;
import android.graphics.PorterDuff;
import android.os.BatteryManager;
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
import android.widget.ProgressBar;
import android.widget.TextView;

import com.asus.robot.motionservice.aidl.MotionControl;
import com.asus.robot.motionservice.controlclient.R;
import com.asus.robot.motionservice.controlclient.constant.e_AvoidMode;
import com.asus.robot.motionservice.controlclient.constant.e_Docking;
import com.asus.robot.motionservice.controlclient.constant.e_Sensor;
import com.asus.robot.motionservice.controlclient.constant.e_Status;
import com.asus.robot.motionservice.controlclient.constant.e_rtn;

/**
 * A simple {@link Fragment} subclass.
 */
public class Advance_Frag extends Fragment {
    private final static String TAG = "Advance_Frag";
    private static String msgs = "";
    private View mAdvanceView;
    private MotionControl mControlInterface;

    private static float [] mSensorData;
    private static int[] mSensorStatus;

    public static int moveForwardSearchAgain_count;
    public static int goBackDockingCount;
    public static int contactPinFailed_count;
    public static int overContactPin_count;
    public static int result;
    public static int previousResult;

    // AC Flag
    public boolean ACFlag = false;

    public Advance_Frag() {
        // Required empty public constructor
    }

    private Handler mHandlerSensor = new Handler();
    @Override
    public View onCreateView(LayoutInflater inflater, ViewGroup container,
                             Bundle savedInstanceState) {
        // Inflate the layout for this fragment
        mAdvanceView = inflater.inflate(R.layout.advance_frag, container, false);
        mControlInterface = ((ControlActivity) getActivity()).getControlInterface();

        findViews();
        setButtonOnClick();
        mHandlerSensor.postDelayed(SensorRunnable, 1000);

        getActivity().registerReceiver(this.batteryInfoReceiver, new IntentFilter(Intent.ACTION_BATTERY_CHANGED));
        return mAdvanceView;
    }

    // For updating sensor information every 100 msec
    private static String SensorInfo;
    private static int countSensorInfo = 0;
    private Runnable SensorRunnable = new Runnable(){
        @Override
        public void run() {
            mHandlerSensor.postDelayed(this, 100);  // Update rate 20 msec
            if(getActivity() != null){
                mSensorData = ((ControlActivity) getActivity()).getSensorData();
                mSensorStatus = ((ControlActivity) getActivity()).getSensorStatus();
            }

//            if ( countSensorInfo >= 10) {
                countSensorInfo = 0;
                SensorInfo = String.format(" TimeStamp: %.3f(sec), OverCurrent: %d, Drop: %d, Sonar: %d, OverTemp: %d, Neck: %d, Mobile: %d, Docking: %d, Buffer: %d, EVB: %d\n" +
                                " Task.x: %3.3f(m), y: %3.3f(m), theta: %3.1f(deg), IR_Dist: R45: %.3f(m), R70: %.3f(m), L45: %.3f(m), L70: %.3f(m), B60: %.3f(m)\n" +
                                "GoBackCount: %d, moveForwardSearchAgain_count: %d, contactPinFail_count: %d, overContactPin_count: %d, result: %d",
                        (float)(mSensorStatus[e_Status.TimeStamp] * 0.001),
                        mSensorStatus[e_Status.CurrentFlag], mSensorStatus[e_Status.DropIRFlag], mSensorStatus[e_Status.SonarFlag], mSensorStatus[e_Status.TempFlag], mSensorStatus[e_Status.NeckStatus], mSensorStatus[e_Status.BaseStatus], mSensorStatus[e_Status.DockingStatus], mSensorStatus[e_Status.NeckBufferFlag], mSensorStatus[e_Status.ExceedVelBound],
                        mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], Math.toDegrees(mSensorData[e_Sensor.Odometry_Theta]),
                        mSensorData[e_Sensor.DropIR_Dist_R45], mSensorData[e_Sensor.DropIR_Dist_R70], mSensorData[e_Sensor.DropIR_Dist_L45], mSensorData[e_Sensor.DropIR_Dist_L70], mSensorData[e_Sensor.DropIR_Dist_B60],
                        goBackDockingCount, moveForwardSearchAgain_count, contactPinFailed_count, overContactPin_count, result);

                mTxtSensorInfo.setText(SensorInfo);
                displayDockIRBar(mSensorData);
//            }

            countSensorInfo++;
        }
    };


    private void displayDockIRBar(float [] SensorData) {
        ProgressBar[][] mProgressBar = new ProgressBar[][]{
                {mProgressBar_DockIR_R_L, mProgressBar_DockIR_R_C, mProgressBar_DockIR_R_R},
                {mProgressBar_DockIR_C_L, mProgressBar_DockIR_C_C, mProgressBar_DockIR_C_R},
                {mProgressBar_DockIR_L_L, mProgressBar_DockIR_L_C, mProgressBar_DockIR_L_R}};

        for (int i = 0; i<3; i++) {
            for (int j = 0; j<3; j++) {
                if ( ( (int)(SensorData[e_Sensor.DockIR_Right + i])>>j & 0x01 ) >0 )
                    mProgressBar[i][j].getProgressDrawable().setColorFilter(Color.RED, PorterDuff.Mode.SRC_IN);
                else
                    mProgressBar[i][j].getProgressDrawable().setColorFilter(Color.LTGRAY, PorterDuff.Mode.SRC_IN);
            }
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

    private BroadcastReceiver batteryInfoReceiver = new BroadcastReceiver(){
        @Override
        public void onReceive(Context ctxt, Intent intent) {

            String acOrUSB = "";
            int plugged = intent.getIntExtra(BatteryManager.EXTRA_PLUGGED,0);
            int voltage = intent.getIntExtra(BatteryManager.EXTRA_VOLTAGE, 0);

            switch (plugged) {
                case BatteryManager.BATTERY_PLUGGED_AC:
                    acOrUSB = "AC";
                    ACFlag = true;
                    break;
                case BatteryManager.BATTERY_PLUGGED_USB:
                    acOrUSB = "USB";
                    ACFlag = false;
                    break;
                default:
                    acOrUSB = "None";
                    ACFlag = false;
                    break;
            }
        }
    };

    private View.OnClickListener btnSpecificAction = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            final int iNeckItemNo = Integer.parseInt(mEdtSpecificAction.getText().toString());
            final int ChargingStatus = Integer.parseInt(mEdtChargingStatus.getText().toString());
            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        msgs = String.format("Specific Action: # %d", iNeckItemNo);
                        getActivity().runOnUiThread(updateThread);
                        if(ChargingStatus > 0) mControlInterface.controlSpecificAction(iNeckItemNo, true);
                        else mControlInterface.controlSpecificAction(iNeckItemNo, false);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }

            }).start();
        }
    };

    private View.OnClickListener btnCanStop = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            try {
                mControlInterface.controlSpecificActionStop(true);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    public View.OnClickListener btnGoBackDockingStationCycleOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            GoBackDockingCycleProcess();
        }
    };

    private void GoBackDockingCycleProcess() {
        final int radius_min = Integer.parseInt(mEdtDocking_radiusMin.getText().toString()); //centermeter
        final int radius_max = Integer.parseInt(mEdtDocking_radiusMax.getText().toString());
        final int radius_step = Integer.parseInt(mEdtDocking_radiusStep.getText().toString());
        final int angle_min = Integer.parseInt(mEdtDocking_angleMin.getText().toString());  //degree
        final int angle_max = Integer.parseInt(mEdtDocking_angleMax.getText().toString());
        final int angle_step = Integer.parseInt(mEdtDocking_angleStep.getText().toString());
        final int test_round = Integer.parseInt(mEdtDocking_cycles.getText().toString());
        final int retry_times = Integer.parseInt(mEdtDocking_retry.getText().toString());

        new Thread(new Runnable() {
            @Override
            public void run() {
                float pos_radius = 0, pos_theta = 0;
                boolean isClosedDockingStation;
                goBackDockingCount = 0;
                contactPinFailed_count = 0; overContactPin_count = 0; moveForwardSearchAgain_count = 0;
                previousResult = 0;

                Log.i(TAG, String.format("retry_times = %d", retry_times));
                int test_cycles = checkStressTestInput(radius_min, radius_max, radius_step, angle_min, angle_max, angle_step, test_round);
                Log.i(TAG, String.format("test_cycles = %d", test_cycles));
                try {
                    mControlInterface.setDockingRetryTime(retry_times);
                    mControlInterface.resetIMU();
                } catch (RemoteException e) {
                    e.printStackTrace();
                }

                try {
                    while (goBackDockingCount < (test_cycles*test_round) && moveForwardSearchAgain_count <= 0) {
                        mControlInterface.resetOdometry(0.0f, 0.0f, 0.0f);
                        mControlInterface.ctrlNeckJoint(0, 2, 0, 2);
                        mControlInterface.relMoveTo(0.3f, 0, 0, 4, e_AvoidMode.ByPass);
                        Thread.sleep(1000);
                        if(angle_step != 0 && radius_step != 0) {
                            pos_radius = (goBackDockingCount % test_cycles) / ((angle_max - angle_min) / angle_step + 1) * (radius_step/100.0f) + (radius_min/100.0f);
                            pos_theta = ((goBackDockingCount % test_cycles) % ((angle_max - angle_min) / angle_step + 1)) * angle_step + angle_min;
                        } else if(angle_step == 0 && radius_step != 0) {
                            pos_radius = (goBackDockingCount % test_cycles) * (radius_step/100.0f) + (radius_min/100.0f);
                            pos_theta = angle_min;
                        } else if(angle_step != 0 && radius_step == 0) {
                            pos_radius = radius_min/100.0f;
                            pos_theta = ((goBackDockingCount % test_cycles) % ((angle_max - angle_min) / angle_step + 1)) * angle_step + angle_min;
                        } else if(angle_step == 0 && radius_step == 0) {
                            pos_radius = radius_min/100.0f;
                            pos_theta = angle_min;
                        }

                        float dist_x = pos_radius * (float) Math.cos(pos_theta * Math.PI / 180.0f);
                        float dist_y = pos_radius * (float) Math.sin(pos_theta * Math.PI / 180.0f);
                        Log.i(TAG, String.format("Cycle = %d, dist_x = %.3f, dist_y = %.3f, moveForwardSearchAgain = %d, contactPinFailed = %d, overContactPin = %d", goBackDockingCount, dist_x, dist_y, moveForwardSearchAgain_count, contactPinFailed_count, overContactPin_count));
                        mControlInterface.relMoveTo(dist_x, dist_y, 0, pos_radius/0.25f, e_AvoidMode.ByPass);

                        isClosedDockingStation = false;

                        GoBackDockingStation();
                        while (mSensorStatus[e_Status.DockingStatus] != 173) {
                            if (mSensorStatus[e_Status.DockingStatus] == 28) isClosedDockingStation = true;
                            if (result < e_rtn.Initial && previousResult != result && previousResult == e_rtn.Initial) {
                                if (mSensorStatus[e_Status.DockingStatus] == 2 && isClosedDockingStation == false) {
                                    moveForwardSearchAgain_count++;
                                } else if (mSensorStatus[e_Status.DockingStatus] == 45) overContactPin_count++;

                                previousResult = result;
                                if (mSensorStatus[e_Status.DockingStatus] == 2 && isClosedDockingStation == true) contactPinFailed_count++;
                                else break;
                            } else if (result >= e_rtn.Initial) previousResult = result;
                        }
                        if (mSensorStatus[e_Status.DockingStatus] == 173) {
                            mControlInterface.ctrlNeckJoint(0, 2, 40, 2);
                        }

                        Thread.sleep(3000);
                        goBackDockingCount++;
                    }
                } catch (RemoteException e) {
                    e.printStackTrace();
                } catch (InterruptedException e) {
                    e.printStackTrace();
                }
            }
        }).start();
    }

    private int checkStressTestInput(int radius_min, int radius_max, int radius_step, int angle_min, int angle_max, int angle_step, int test_round) {
        int test_cycles = 0;

        if(angle_step != 0 && radius_step != 0) {
            if (radius_max >= radius_min && angle_max >= angle_min && test_round > 0 && radius_step >= 0 && angle_step >= 0 && (angle_max - angle_min) % angle_step == 0 && (radius_max - radius_min) % radius_step == 0) {
                test_cycles = ((angle_max - angle_min) / angle_step + 1) * ((radius_max - radius_min) / radius_step + 1);
            }
            else {
                msgs = String.format("Docking stress test input command error");
                getActivity().runOnUiThread(updateThread);
            }
        } else if(angle_step == 0 && radius_step != 0) {
            if (radius_max >= radius_min && angle_max == angle_min && test_round > 0 && radius_step >= 0 && angle_step >= 0 && (radius_max - radius_min) % radius_step == 0) {
                test_cycles = (radius_max - radius_min) / radius_step + 1;
            }
            else {
                msgs = String.format("Docking stress test input command error");
                getActivity().runOnUiThread(updateThread);
            }
        } else if(angle_step != 0 && radius_step == 0) {
            if (radius_max == radius_min && angle_max >= angle_min && test_round > 0 && radius_step >= 0 && angle_step >= 0 && (angle_max - angle_min) % angle_step == 0) {
                test_cycles = (angle_max - angle_min) / angle_step + 1;
            }
            else {
                msgs = String.format("Docking stress test input command error");
                getActivity().runOnUiThread(updateThread);
            }
        } else if(angle_step == 0 && radius_step == 0) {
            if (radius_max == radius_min && angle_max == angle_min && test_round > 0 && radius_step >= 0 && angle_step >= 0) {
                test_cycles = 1;
            }
            else {
                msgs = String.format("Docking stress test input command error");
                getActivity().runOnUiThread(updateThread);
            }
        }

        return test_cycles;
    }

    public View.OnClickListener btnGoBackDockingStationOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            Log.i(TAG, String.format("Docking"));
            GoBackDockingStation();
        }
    };
    private void GoBackDockingStation() {
        new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    result = e_rtn.Initial;
                    // Far-field path-planning
                    float [] mSensorData = ((ControlActivity) getActivity()).getSensorData();
                    if ( mCBGoToB.isChecked() ) {
                        msgs = String.format("Go Back Docking Station: A(%.3f, %.3f, %.3f) -> B(%.3f, %.3f, %.3f)", mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], mSensorData[e_Sensor.Odometry_Theta],
                                Float.parseFloat(mEdtDocking_ixB.getText().toString()), Float.parseFloat(mEdtDocking_iyB.getText().toString()), Float.parseFloat(mEdtDocking_ithetaB.getText().toString()) );
                        getActivity().runOnUiThread(updateThread);
                        result = mControlInterface.goFromAToB(mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], mSensorData[e_Sensor.Odometry_Theta], Float.parseFloat(mEdtDocking_ixB.getText().toString()), Float.parseFloat(mEdtDocking_iyB.getText().toString()), Float.parseFloat(mEdtDocking_ithetaB.getText().toString()));
                    }
                    // Near-field docking algorithm
                    if ( result>=e_rtn.Initial ) {
                        result = mControlInterface.goBackAwayStation(e_Docking.Mode_Back);
                        msgs = String.format("Near-Field searching algorithm with Result: %d ", result );
                        getActivity().runOnUiThread(updateThread);
                    } else {    //
                        msgs = String.format("Fail to Go From A To B with Error: %d ", result );
                        getActivity().runOnUiThread(updateThread);
                    }
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
        }).start();
    }

    private View.OnClickListener btnGoAwayDockingStationOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {

            GoAwayDockingStation();
        }
    };
    private void GoAwayDockingStation() {
        new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    float [] mSensorData = ((ControlActivity) getActivity()).getSensorData();
                    msgs = String.format("Go Away Docking Station: A(%.3f, %.3f, %.3f) -> B(%.3f, %.3f, %.3f)", mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], mSensorData[e_Sensor.Odometry_Theta],
                            Float.parseFloat(mEdtDocking_ixB.getText().toString()), Float.parseFloat(mEdtDocking_iyB.getText().toString()), Float.parseFloat(mEdtDocking_ithetaB.getText().toString()) );
                    getActivity().runOnUiThread(updateThread);
                    mControlInterface.goBackAwayStation(e_Docking.Mode_Away);
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
        }).start();
    }


    private View.OnClickListener btnStopDockingOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            StopDocking();
        }
    };
    private void StopDocking() {

        new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    msgs = "Stop Docking Process!";
                    getActivity().runOnUiThread(updateThread);
                    mControlInterface.goBackAwayStation(e_Docking.Mode_Stop);
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
        }).start();
    }


    private View.OnClickListener btnInitFollowUser = new View.OnClickListener() {
        @Override
        public void onClick(View v) {

            try {
                msgs = "Initialize the user-following API";
                getActivity().runOnUiThread(updateThread);
                mControlInterface.initFollowUser();
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnAdjustTempo = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            final float Tempo = Float.parseFloat(mEdtTempo.getText().toString());
            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        mControlInterface.adjustTempo(Tempo);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }

            }).start();
        }
    };

    private CheckBox mCBGoToB;
    private TextView mTxtStatusUpdate, mTxtSensorInfo;
    private Button mBtnSpecificAction, mBtnCanStop, mBtnTempo;
    private EditText mEdtSpecificAction, mEdtDocking_ixB, mEdtDocking_iyB, mEdtDocking_ithetaB, mEdtTempo, mEdtChargingStatus, mEdtDocking_radiusMin, mEdtDocking_radiusMax, mEdtDocking_radiusStep, mEdtDocking_angleMin, mEdtDocking_angleMax, mEdtDocking_angleStep, mEdtDocking_cycles, mEdtDocking_retry;
    public ImageButton mBtnGoBackDockingStation, mBtnGoBackDockingStationCycle, mBtnGoAwayDockingStation, mBtnStopDocking, mBtnInitFollowUser;
    private ProgressBar mProgressBar_DockIR_R_R, mProgressBar_DockIR_R_C, mProgressBar_DockIR_R_L, mProgressBar_DockIR_C_R, mProgressBar_DockIR_C_C, mProgressBar_DockIR_C_L, mProgressBar_DockIR_L_R, mProgressBar_DockIR_L_C, mProgressBar_DockIR_L_L;
    private void findViews() {
        mTxtStatusUpdate = (TextView) mAdvanceView.findViewById(R.id.txtAdvance_StatusUpdate);
        mTxtSensorInfo = (TextView) mAdvanceView.findViewById(R.id.txtSensorInfo);

        // Specific Action
        mBtnSpecificAction = (Button) mAdvanceView.findViewById(R.id.btnSpecificAction);
        mBtnCanStop = (Button) mAdvanceView.findViewById(R.id.btnCanStop);
        mEdtSpecificAction = (EditText) mAdvanceView.findViewById(R.id.edtSpecificItemNo);
        mEdtChargingStatus = (EditText) mAdvanceView.findViewById(R.id.edtChargingStatus);
        mBtnTempo = (Button) mAdvanceView.findViewById(R.id.btnTempo);
        mEdtTempo = (EditText) mAdvanceView.findViewById(R.id.edtTempo);


        // Docking
        mCBGoToB = (CheckBox) mAdvanceView.findViewById(R.id.cbGoToB);
        mEdtDocking_ixB = (EditText) mAdvanceView.findViewById(R.id.edtDocking_ixB);
        mEdtDocking_iyB = (EditText) mAdvanceView.findViewById(R.id.edtDocking_iyB);
        mEdtDocking_ithetaB = (EditText) mAdvanceView.findViewById(R.id.edtDocking_ithetaB);
        mBtnGoBackDockingStation = (ImageButton) mAdvanceView.findViewById(R.id.btnGoBackDockingStation);
        mBtnGoBackDockingStationCycle = (ImageButton) mAdvanceView.findViewById(R.id.btnGoBackDockingStationCycle);
        mBtnGoAwayDockingStation = (ImageButton) mAdvanceView.findViewById(R.id.btnGoAwayDockingStation);
        mBtnStopDocking = (ImageButton) mAdvanceView.findViewById(R.id.btnStopDocking);

        mEdtDocking_radiusMin = (EditText) mAdvanceView.findViewById(R.id.edtDocking_radiusMin);
        mEdtDocking_radiusMax = (EditText) mAdvanceView.findViewById(R.id.edtDocking_radiusMax);
        mEdtDocking_radiusStep = (EditText) mAdvanceView.findViewById(R.id.edtDocking_radiusStep);
        mEdtDocking_angleMin = (EditText) mAdvanceView.findViewById(R.id.edtDocking_angleMin);
        mEdtDocking_angleMax = (EditText) mAdvanceView.findViewById(R.id.edtDocking_angleMax);
        mEdtDocking_angleStep = (EditText) mAdvanceView.findViewById(R.id.edtDocking_angleStep);
        mEdtDocking_cycles = (EditText) mAdvanceView.findViewById(R.id.edtDocking_Cycles);
        mEdtDocking_retry = (EditText) mAdvanceView.findViewById(R.id.edtDocking_Retry);

        // FollowUser
        mBtnInitFollowUser = (ImageButton) mAdvanceView.findViewById(R.id.btnInitFollowUser);


        // Docking IR display
        mProgressBar_DockIR_R_R = (ProgressBar) mAdvanceView.findViewById(R.id.progressBar_DockIR_R_R);
        mProgressBar_DockIR_R_R.setProgress(90);
        mProgressBar_DockIR_R_C = (ProgressBar) mAdvanceView.findViewById(R.id.progressBar_DockIR_R_C);
        mProgressBar_DockIR_R_C.setProgress(90);
        mProgressBar_DockIR_R_L = (ProgressBar) mAdvanceView.findViewById(R.id.progressBar_DockIR_R_L);
        mProgressBar_DockIR_R_L.setProgress(90);
        mProgressBar_DockIR_C_R = (ProgressBar) mAdvanceView.findViewById(R.id.progressBar_DockIR_C_R);
        mProgressBar_DockIR_C_R.setProgress(90);
        mProgressBar_DockIR_C_C = (ProgressBar) mAdvanceView.findViewById(R.id.progressBar_DockIR_C_C);
        mProgressBar_DockIR_C_C.setProgress(90);
        mProgressBar_DockIR_C_L = (ProgressBar) mAdvanceView.findViewById(R.id.progressBar_DockIR_C_L);
        mProgressBar_DockIR_C_L.setProgress(90);
        mProgressBar_DockIR_L_R = (ProgressBar) mAdvanceView.findViewById(R.id.progressBar_DockIR_L_R);
        mProgressBar_DockIR_L_R.setProgress(90);
        mProgressBar_DockIR_L_C = (ProgressBar) mAdvanceView.findViewById(R.id.progressBar_DockIR_L_C);
        mProgressBar_DockIR_L_C.setProgress(90);
        mProgressBar_DockIR_L_L = (ProgressBar) mAdvanceView.findViewById(R.id.progressBar_DockIR_L_L);
        mProgressBar_DockIR_L_L.setProgress(90);
    }

    private void setButtonOnClick() {

        // SpecificAction
        mBtnSpecificAction.setOnClickListener(btnSpecificAction);
        mBtnCanStop.setOnClickListener(btnCanStop);
        mBtnTempo.setOnClickListener(btnAdjustTempo);

        // Docking
        mBtnGoBackDockingStationCycle.setOnClickListener(btnGoBackDockingStationCycleOnClick);
        mBtnGoBackDockingStation.setOnClickListener(btnGoBackDockingStationOnClick);
        mBtnGoAwayDockingStation.setOnClickListener(btnGoAwayDockingStationOnClick);
        mBtnStopDocking.setOnClickListener(btnStopDockingOnClick);

        // Follow User
        mBtnInitFollowUser.setOnClickListener(btnInitFollowUser);
    }
}
