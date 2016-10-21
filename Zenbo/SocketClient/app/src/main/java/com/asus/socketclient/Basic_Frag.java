package com.asus.socketclient;


import android.os.AsyncTask;
import android.os.Bundle;
import android.support.v4.app.Fragment;
import android.util.Log;
import android.view.LayoutInflater;
import android.view.View;
import android.view.ViewGroup;
import android.widget.TextView;

import com.asus.socketclient.constant.e_Socket;


/**
 * A simple {@link Fragment} subclass.
 * Use the {@link Basic_Frag#newInstance} factory method to
 * create an instance of this fragment.
 */
public class Basic_Frag extends Fragment {
    private String TAG = "Basic_Frag";
    private View mBasicView;

    SocketClientTask mSocketClientTask;
    private static String ClientMsg = "";
    Sensor_Frag mSensor_Frag = new Sensor_Frag();
    private Long currentTimeStamp = 0l;

    // TODO: Rename parameter arguments, choose names that match
    // the fragment initialization parameters, e.g. ARG_ITEM_NUMBER
    private static final String ARG_PARAM1 = "param1";
    private static final String ARG_PARAM2 = "param2";

    // TODO: Rename and change types of parameters
    private String mParam1;
    private String mParam2;


    public Basic_Frag() {
        // Required empty public constructor
    }

    /**
     * Use this factory method to create a new instance of
     * this fragment using the provided parameters.
     *
     * @param param1 Parameter 1.
     * @param param2 Parameter 2.
     * @return A new instance of fragment Basic_Frag.
     */
    // TODO: Rename and change types and number of parameters
    public static Basic_Frag newInstance(String param1, String param2) {
        Basic_Frag fragment = new Basic_Frag();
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
    public View onCreateView(LayoutInflater inflater, ViewGroup container, Bundle savedInstanceState) {
        // Inflate the layout for this fragment
        mBasicView = inflater.inflate(R.layout.basic_frag, container, false);

        findView();
        setJoystickMove();

        return mBasicView;
    }


    private TextView angleTextView,  powerTextView;
    // Importing as others views
    private JoystickView joystick;

    private void findView() {
        angleTextView = (TextView) mBasicView.findViewById(R.id.angleTextView);
        powerTextView = (TextView) mBasicView.findViewById(R.id.powerTextView);
        // referring as others views
        joystick = (JoystickView) mBasicView.findViewById(R.id.joystickView);
    }

    private void setJoystickMove() {
        // Listener of events, it'll return the angle in degrees and power in percents
        joystick.setOnJoystickMoveListener(new JoystickView.OnJoystickMoveListener() {
            @Override
            public void onValueChanged(int angle, int power) {
//                angleTextView.setText("Angle: " + String.valueOf(angle) + "°");
//                powerTextView.setText("Strength: " + String.valueOf(power) + "%");

                if ( ((System.currentTimeMillis() - currentTimeStamp)>1000) || power==0 ) {   // Make the update rate is slower than 1 Hz.
                    currentTimeStamp = System.currentTimeMillis();
                    ctrlBaseVel(angle, power);
                }

            }
        }, JoystickView.DEFAULT_LOOP_INTERVAL);
    }


    private void ctrlBaseVel(int angle, int power) {

        // Assume the max. vx = 0.5 m/sec and max. wz = 2*pi rad/sec (half circle)
        float maxVx = 0.5f;
        if ( angle<-90 && angle>90 ) {
            maxVx = 0.25f;
        }

        float vx = (float) (maxVx*power/100 * Math.cos(Math.toRadians(angle)));
        float wz = (float) (maxVx*power/100 * Math.sin(Math.toRadians(angle)));
        angleTextView.setText(String.format("Vx: %.3f (m/sec)", vx));
        powerTextView.setText(String.format("Wz: %.3f (rad/sec)", wz));


        ClientMsg = String.valueOf(e_Socket.remoteCtrlBase) + "," + vx + "," + wz + "," + String.valueOf((float) (JoystickView.DEFAULT_LOOP_INTERVAL/1000));    // Assume Time = 1 sec;
        mSocketClientTask = new SocketClientTask(mSensor_Frag.SocketServerAddr, mSensor_Frag.SocketServerPORT, ClientMsg);
        mSocketClientTask.executeOnExecutor(AsyncTask.THREAD_POOL_EXECUTOR);
        Log.i(TAG, ClientMsg);
    }

}
