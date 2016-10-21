package com.asus.socketclient;


import android.os.AsyncTask;
import android.os.Bundle;
import android.os.RemoteException;
import android.support.v4.app.Fragment;
import android.util.Log;
import android.view.LayoutInflater;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.EditText;
import android.widget.ImageButton;
import android.widget.TextView;

import com.asus.socketclient.constant.e_Socket;


/**
 * A simple {@link Fragment} subclass.
 * Use the {@link Moderate_Frag#newInstance} factory method to
 * create an instance of this fragment.
 */
public class Moderate_Frag extends Fragment {

    private View mModerateView;

    SocketClientTask mSocketClientTask;
    private static String ClientMsg = "";
    Sensor_Frag mSensor_Frag = new Sensor_Frag();

    // TODO: Rename parameter arguments, choose names that match
    // the fragment initialization parameters, e.g. ARG_ITEM_NUMBER
    private static final String ARG_PARAM1 = "param1";
    private static final String ARG_PARAM2 = "param2";

    // TODO: Rename and change types of parameters
    private String mParam1;
    private String mParam2;


    public Moderate_Frag() {
        // Required empty public constructor
    }

    /**
     * Use this factory method to create a new instance of
     * this fragment using the provided parameters.
     *
     * @param param1 Parameter 1.
     * @param param2 Parameter 2.
     * @return A new instance of fragment Moderate_Frag.
     */
    // TODO: Rename and change types and number of parameters
    public static Moderate_Frag newInstance(String param1, String param2) {
        Moderate_Frag fragment = new Moderate_Frag();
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

    @Override
    public View onCreateView(LayoutInflater inflater, ViewGroup container,
                             Bundle savedInstanceState) {
        // Inflate the layout for this fragment
        mModerateView = inflater.inflate(R.layout.moderate_frag, container, false);
        Log.i("TAG1", mSensor_Frag.SocketServerAddr);
        findViews();
        setButtonOnClick();

        return mModerateView;
    }


    EditText editTextAddress;
    Button buttonConnect;


    private View.OnClickListener mBtnNeckToOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            Log.i("TAG", mSensor_Frag.SocketServerAddr);

            ClientMsg = String.valueOf(e_Socket.ctrlNeckJoint) + "," + mEdtYawAngle.getText().toString() + "," + mEdtYawTime.getText().toString()
                    + "," + mEdtPitchAngle.getText().toString() + "," + mEdtPitchTime.getText().toString();

            mSocketClientTask = new SocketClientTask(mSensor_Frag.SocketServerAddr, mSensor_Frag.SocketServerPORT, ClientMsg);
            mSocketClientTask.executeOnExecutor(AsyncTask.THREAD_POOL_EXECUTOR);
        }
    };


    private View.OnClickListener btnRelMoveToOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            ClientMsg = String.valueOf(e_Socket.relMoveTo) + "," + mEdt_relX.getText().toString() + "," + mEdt_relY.getText().toString()
                    + "," + mEdt_relTheta.getText().toString() + "," + mEdt_relTime.getText().toString();

            mSocketClientTask = new SocketClientTask(mSensor_Frag.SocketServerAddr, mSensor_Frag.SocketServerPORT, ClientMsg);
            mSocketClientTask.executeOnExecutor(AsyncTask.THREAD_POOL_EXECUTOR);
        }
    };


    private View.OnClickListener mBtnPathFindingOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            ClientMsg = String.valueOf(e_Socket.goFromAToB) + "," + mEdt_xA.getText().toString() + "," + mEdt_yA.getText().toString()
                    + "," + mEdt_thetaA.getText().toString() + "," + mEdt_xB.getText().toString() + "," + mEdt_yB.getText().toString() + "," + mEdt_thetaB.getText().toString();

            mSocketClientTask = new SocketClientTask(mSensor_Frag.SocketServerAddr, mSensor_Frag.SocketServerPORT, ClientMsg);
            mSocketClientTask.executeOnExecutor(AsyncTask.THREAD_POOL_EXECUTOR);
        }
    };


    private Button mBtnNeckTo, mBtnRelMoveTo;
    private EditText mEdt_relX, mEdt_relY, mEdt_relTheta, mEdt_relTime, mEdtYawAngle, mEdtYawTime, mEdtPitchAngle, mEdtPitchTime;
    private EditText mEdt_xA, mEdt_yA, mEdt_thetaA, mEdt_xB, mEdt_yB, mEdt_thetaB;
    private ImageButton mBtnPathFinding;


    private void findViews() {
        editTextAddress = (EditText) mModerateView.findViewById(R.id.address);
        buttonConnect = (Button) mModerateView.findViewById(R.id.connect);

        // Neck control joint
        mEdtYawAngle = (EditText) mModerateView.findViewById(R.id.edtYawAngle);
        mEdtYawTime = (EditText) mModerateView.findViewById(R.id.edtYawTime);
        mEdtPitchAngle = (EditText) mModerateView.findViewById(R.id.edtPitchAngle);
        mEdtPitchTime = (EditText) mModerateView.findViewById(R.id.edtPitchTime);
        mBtnNeckTo = (Button) mModerateView.findViewById(R.id.btnNeckTo);

        mEdt_relX = (EditText) mModerateView.findViewById(R.id.edt_relX);
        mEdt_relY = (EditText) mModerateView.findViewById(R.id.edt_relY);
        mEdt_relTheta = (EditText) mModerateView.findViewById(R.id.edt_relTheta);
        mEdt_relTime = (EditText) mModerateView.findViewById(R.id.edt_relTime);
        mBtnRelMoveTo = (Button) mModerateView.findViewById(R.id.btnRelMoveTo);

        // A* Path-finding
        mEdt_xA = (EditText) mModerateView.findViewById(R.id.edt_xA);
        mEdt_yA = (EditText) mModerateView.findViewById(R.id.edt_yA);
        mEdt_thetaA = (EditText) mModerateView.findViewById(R.id.edt_thetaA);
        mEdt_xB = (EditText) mModerateView.findViewById(R.id.edt_xB);
        mEdt_yB = (EditText) mModerateView.findViewById(R.id.edt_yB);
        mEdt_thetaB = (EditText) mModerateView.findViewById(R.id.edt_thetaB);
        mBtnPathFinding = (ImageButton) mModerateView.findViewById(R.id.btnPathFinding);
    }


    private void setButtonOnClick() {
        // Neck control joint
        mBtnNeckTo.setOnClickListener(mBtnNeckToOnClick);

        // relMoveTo
        mBtnRelMoveTo.setOnClickListener(btnRelMoveToOnClick);

        // A* path-finding
        mBtnPathFinding.setOnClickListener(mBtnPathFindingOnClick);
    }


}
