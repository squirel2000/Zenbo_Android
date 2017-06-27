package com.asus.robot.motionservice.controlclient.ControlActivity;


import android.os.Bundle;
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
import android.widget.TextView;

import com.asus.robot.motionservice.aidl.MotionControl;
import com.asus.robot.motionservice.controlclient.R;
import com.asus.robot.motionservice.controlclient.constant.e_MotorNo;

/**
 * A simple {@link Fragment} subclass.
 */
public class Basic_Frag extends Fragment {
    private final static String TAG = "Basic_Frag";
    private static String msgs = "";
    private View mBasicView;
    private MotionControl mControlInterface;
    ControlActivity activity = new ControlActivity();

    public Basic_Frag() {
        // Required empty public constructor
    }

    @Override
    public View onCreateView(LayoutInflater inflater, ViewGroup container, Bundle savedInstanceState) {
        // Inflate the layout for this fragment
        mBasicView = inflater.inflate(R.layout.basic_frag, container, false);
        mControlInterface = ((ControlActivity) getActivity()).getControlInterface();

        findViews();
        setButtonOnClick();

        return mBasicView;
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



    static float VelYaw = 0, VelPitch = 0;
    // remoteCtrlBaseVelYaw
    private static boolean BaseStopFlag, NeckStopFlag, DockingFlag;
    private static int AvoidMode = 1;
    private final static int dirStop = 0, dirForward = 1, dirBackward = 2, dirTurnLeft = 3, dirTurnRight = 4;
    private View.OnClickListener btnChevronDoubleDownOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            try {
                if (mControlInterface.remoteCtrlBase(dirStop, AvoidMode) < 0) {
                    Log.i(TAG, "--remoteBaseCtrl-->Stop Failed!");
                    msgs = String.format("--remoteBaseCtrl-->Stop Failed!");
                    getActivity().runOnUiThread(updateThread);
                }
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnArrowUpOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            try {
                if (mControlInterface.remoteCtrlBase(dirForward, AvoidMode) < 0) {
                    Log.i(TAG, "--remoteBaseCtrl-->Forward Failed!");
                }
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnArrowDownOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            try {
                if (mControlInterface.remoteCtrlBase(dirBackward, AvoidMode) < 0) {
                    Log.i(TAG, "--remoteBaseCtrl-->dirBackward Failed!");
                }
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnArrowLeftOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            try {
                if (mControlInterface.remoteCtrlBase(dirTurnLeft, AvoidMode) < 0) {
                    Log.i(TAG, "--remoteBaseCtrl-->dirTurnLeft Failed!");
                }
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnArrowRightOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            try {
                if (mControlInterface.remoteCtrlBase(dirTurnRight, AvoidMode) < 0) {
                    Log.i(TAG, "--remoteBaseCtrl-->dirTurnRight Failed!");
                }
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };


    private View.OnClickListener btnBaseStopOnclick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            BaseStopFlag = true;
            float iStopTime = Float.parseFloat(mEdtStopTime.getText().toString());
            try {
                if (mControlInterface.Stop(e_MotorNo.AllWheel, iStopTime) < 0) {
                    Log.i(TAG, "--btnBaseStopOnClick--> Stop Base !");
                }
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnReleaseNeckOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            Log.i(TAG, "--btnReleaseNeckOnClick--> Release Neck !");
            try {
                mControlInterface.Stop(e_MotorNo.ReleaseNeck, 0);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }

    };

    private View.OnClickListener btnReleaseBaseOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            Log.i(TAG, "--btnReleaseBaseOnClick--> Release Base !");
            try {
                mControlInterface.Stop(e_MotorNo.ReleaseBase, 0);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };


    private View.OnClickListener btnNeckStopOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            NeckStopFlag = true;
            float iStopTime = Float.parseFloat(mEdtStopTime.getText().toString());
            try {
                VelYaw = 0;
                VelPitch = 0;
                mControlInterface.Stop(e_MotorNo.NeckAll, iStopTime);
            } catch (RemoteException e) {
                e.printStackTrace();
            }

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


    private TextView mTxtStatusUpdate;
    private ImageButton mBtnArrowLeft, mBtnArrowRight, mBtnArrowUp, mBtnArrowDown, mBtnChevronDoubleDown, mBtnNeckStop, mBtnBaseStop, mBtnReleaseNeck, mBtnReleaseBase;
    private EditText mEdtStopTime;
    private CheckBox mCB_AvoidMode;
    private void findViews() {
        mTxtStatusUpdate = (TextView) mBasicView.findViewById(R.id.txtBasic_StatusUpdate);

        // RemoteCtrlBase
        mBtnArrowLeft = (ImageButton) mBasicView.findViewById(R.id.btnArrowLeft);
        mBtnArrowRight = (ImageButton) mBasicView.findViewById(R.id.btnArrowRight);
        mBtnArrowUp = (ImageButton) mBasicView.findViewById(R.id.btnArrowUp);
        mBtnArrowDown = (ImageButton) mBasicView.findViewById(R.id.btnArrowDown);
        mBtnChevronDoubleDown = (ImageButton) mBasicView.findViewById(R.id.btnChevronDoubleDown);
        mBtnReleaseNeck = (ImageButton) mBasicView.findViewById(R.id.btnReleaseNeck);
        mBtnReleaseBase = (ImageButton) mBasicView.findViewById(R.id.btnReleaseBase);

        mBtnNeckStop = (ImageButton) mBasicView.findViewById(R.id.btnNeckStop);
        mBtnBaseStop = (ImageButton) mBasicView.findViewById(R.id.btnBaseStop);
        mEdtStopTime = (EditText) mBasicView.findViewById(R.id.edt_stopTime);
        mCB_AvoidMode = (CheckBox) mBasicView.findViewById(R.id.CB_AvoidMode);
    }

    private void setButtonOnClick() {

        // RemoteCtrlBase
        mBtnArrowLeft.setOnClickListener(btnArrowLeftOnClick);
        mBtnArrowRight.setOnClickListener(btnArrowRightOnClick);
        mBtnArrowUp.setOnClickListener(btnArrowUpOnClick);
        mBtnArrowDown.setOnClickListener(btnArrowDownOnClick);
        mBtnChevronDoubleDown.setOnClickListener(btnChevronDoubleDownOnClick);
        mBtnNeckStop.setOnClickListener(btnNeckStopOnClick);
        mBtnBaseStop.setOnClickListener(btnBaseStopOnclick);
        mBtnReleaseNeck.setOnClickListener(btnReleaseNeckOnClick);
        mBtnReleaseBase.setOnClickListener(btnReleaseBaseOnClick);
        mCB_AvoidMode.setOnClickListener(CB_AvoidModeOnClick);
    }

}
