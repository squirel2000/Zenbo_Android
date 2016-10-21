package com.asus.robot.motionservice.controlclient.ControlActivity;


import android.os.Bundle;
import android.os.RemoteException;
import android.support.v4.app.Fragment;
import android.view.LayoutInflater;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.EditText;
import android.widget.ImageButton;
import android.widget.TextView;

import com.asus.robot.motionservice.aidl.MotionControl;
import com.asus.robot.motionservice.controlclient.R;
import com.asus.robot.motionservice.controlclient.constant.e_Docking;
import com.asus.robot.motionservice.controlclient.constant.e_Sensor;
import com.asus.robot.motionservice.controlclient.constant.e_rtn;

/**
 * A simple {@link Fragment} subclass.
 */
public class Advance_Frag extends Fragment {
    private final static String TAG = "Advance_Frag";
    private static String msgs = "";
    private View mAdvanceView;
    private MotionControl mControlInterface;
    ControlActivity activity = new ControlActivity();

    public Advance_Frag() {
        // Required empty public constructor
    }


    @Override
    public View onCreateView(LayoutInflater inflater, ViewGroup container,
                             Bundle savedInstanceState) {
        // Inflate the layout for this fragment
        mAdvanceView = inflater.inflate(R.layout.advance_frag, container, false);
        mControlInterface = ((ControlActivity) getActivity()).getControlInterface();

        findViews();
        setButtonOnClick();

        return mAdvanceView;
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
                        activity.runOnUiThread(updateThread);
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


    public View.OnClickListener btnGoBackDockingStationOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {

            GoBackDockingStation();
        }
    };
    private void GoBackDockingStation() {
        new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    int result = e_rtn.Initial;
                    // Far-field path-planning
                    float [] mSensorData = activity.getSensorData();
                    if ( mCBGoToB.isChecked() ) {
                        msgs = String.format("Go Back Docking Station: A(%.3f, %.3f, %.3f) -> B(%.3f, %.3f, %.3f)", mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], mSensorData[e_Sensor.Odometry_Theta],
                                Float.parseFloat(mEdtDocking_ixB.getText().toString()), Float.parseFloat(mEdtDocking_iyB.getText().toString()), Float.parseFloat(mEdtDocking_ithetaB.getText().toString()) );
                        activity.runOnUiThread(updateThread);
                        result = mControlInterface.goFromAToB(mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], mSensorData[e_Sensor.Odometry_Theta], Float.parseFloat(mEdtDocking_ixB.getText().toString()), Float.parseFloat(mEdtDocking_iyB.getText().toString()), Float.parseFloat(mEdtDocking_ithetaB.getText().toString()));
                    }
                    // Near-field docking algorithm
                    if ( result>=e_rtn.Initial ) {
                        result = mControlInterface.goBackAwayStation(e_Docking.Mode_Back);
                        msgs = String.format("Near-Field searching algorithm with Result: %d ", result );
                        activity.runOnUiThread(updateThread);
                    } else {    //
                        msgs = String.format("Fail to Go From A To B with Error: %d ", result );
                        activity.runOnUiThread(updateThread);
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
                    float [] mSensorData = activity.getSensorData();
                    msgs = String.format("Go Away Docking Station: A(%.3f, %.3f, %.3f) -> B(%.3f, %.3f, %.3f)", mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], mSensorData[e_Sensor.Odometry_Theta],
                            Float.parseFloat(mEdtDocking_ixB.getText().toString()), Float.parseFloat(mEdtDocking_iyB.getText().toString()), Float.parseFloat(mEdtDocking_ithetaB.getText().toString()) );
                    activity.runOnUiThread(updateThread);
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
                    activity.runOnUiThread(updateThread);
                    mControlInterface.goBackAwayStation(e_Docking.Mode_Stop);
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
        }).start();
    }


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
    private TextView mTxtStatusUpdate;
    private Button mBtnSpecificAction, mBtnCanStop, mBtnTempo;
    private EditText mEdtSpecificAction, mEdtDocking_ixB, mEdtDocking_iyB, mEdtDocking_ithetaB, mEdtTempo, mEdtChargingStatus;
    public ImageButton mBtnGoBackDockingStation, mBtnGoAwayDockingStation, mBtnStopDocking;
    private void findViews() {
        mTxtStatusUpdate = (TextView) mAdvanceView.findViewById(R.id.txtAdvance_StatusUpdate);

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
        mBtnGoAwayDockingStation = (ImageButton) mAdvanceView.findViewById(R.id.btnGoAwayDockingStation);
        mBtnStopDocking = (ImageButton) mAdvanceView.findViewById(R.id.btnStopDocking);

    }

    private void setButtonOnClick() {

        // SpecificAction
        mBtnSpecificAction.setOnClickListener(btnSpecificAction);
        mBtnCanStop.setOnClickListener(btnCanStop);
        mBtnTempo.setOnClickListener(btnAdjustTempo);

        // Docking
        mBtnGoBackDockingStation.setOnClickListener(btnGoBackDockingStationOnClick);
        mBtnGoAwayDockingStation.setOnClickListener(btnGoAwayDockingStationOnClick);
        mBtnStopDocking.setOnClickListener(btnStopDockingOnClick);

    }
}
