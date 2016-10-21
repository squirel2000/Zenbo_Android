package com.asus.socketclient;


import android.os.AsyncTask;
import android.os.Bundle;
import android.os.Handler;
import android.os.RemoteException;
import android.support.v4.app.Fragment;
import android.util.Log;
import android.view.LayoutInflater;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.EditText;
import android.widget.TextView;

import com.asus.socketclient.constant.e_Socket;


/**
 * A simple {@link Fragment} subclass.
 * Use the {@link Sensor_Frag#newInstance} factory method to
 * create an instance of this fragment.
 */
public class Sensor_Frag extends Fragment {
    private final static String TAG = "Sensor_Frag";
    private Handler mHandlerSensor = new Handler();

    SocketClientTask mSocketClientTask;
    private static boolean isConnect = false;
    private static int count = 0;
    private static String ClientMsg = "";
    public static String SocketServerAddr = "";
    public static int SocketServerPORT = 8080;

    private static View mSensorView;
    // TODO: Rename parameter arguments, choose names that match
    // the fragment initialization parameters, e.g. ARG_ITEM_NUMBER
    private static final String ARG_PARAM1 = "param1";
    private static final String ARG_PARAM2 = "param2";

    // TODO: Rename and change types of parameters
    private String mParam1;
    private String mParam2;


    public Sensor_Frag() {
        // Required empty public constructor
    }

    /**
     * Use this factory method to create a new instance of
     * this fragment using the provided parameters.
     *
     * @param param1 Parameter 1.
     * @param param2 Parameter 2.
     * @return A new instance of fragment Sensor_Frag.
     */
    // TODO: Rename and change types and number of parameters
    public static Sensor_Frag newInstance(String param1, String param2) {
        Sensor_Frag fragment = new Sensor_Frag();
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
        mSensorView = inflater.inflate(R.layout.sensor_frag, container, false);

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


    // For updating sensor information every 2000 msec
    private Runnable SensorRunnable = new Runnable(){
        @Override
        public void run() {
            mHandlerSensor.postDelayed(this, 3000);  // Update rate 2000 msec

            if ( isConnect == true ) {
                ClientMsg = String.valueOf(e_Socket.Update) + "," + String.valueOf(++count);  // count = 0;
                mSocketClientTask = new SocketClientTask(SocketServerAddr, SocketServerPORT, ClientMsg);
                mSocketClientTask.executeOnExecutor(AsyncTask.THREAD_POOL_EXECUTOR);
                mTxtSensorInfo.setText( mSocketClientTask.getSensorInfo() );
            }

        }
    };


    private View.OnClickListener btnConnectOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            isConnect = true;
            SocketServerAddr = editTextAddress.getText().toString();
            count = 0;
            ClientMsg = String.valueOf(e_Socket.Update) + "," + String.valueOf(count);  // count = 0;

            mSocketClientTask = new SocketClientTask(SocketServerAddr, SocketServerPORT, ClientMsg);
            mSocketClientTask.executeOnExecutor(AsyncTask.THREAD_POOL_EXECUTOR);
            mTxtSensorInfo.setText( mSocketClientTask.getSensorInfo() );
            mTxtStatusUpdate.setText("Try to connect to " + SocketServerAddr + ":" + SocketServerPORT);
        }
    };


    private TextView  mTxtSensorInfo, mTxtStatusUpdate;
    EditText editTextAddress;
    Button mBtnConnect;

    private void findViews() {
        mTxtStatusUpdate = (TextView) mSensorView.findViewById(R.id.txtStatusUpdate);
        editTextAddress = (EditText) mSensorView.findViewById(R.id.address);
        mBtnConnect = (Button) mSensorView.findViewById(R.id.connect);
        mTxtSensorInfo = (TextView) mSensorView.findViewById(R.id.txtSensorInfo);
    }

    private void setButtonOnClick() {
        mBtnConnect.setOnClickListener(btnConnectOnClick);
    }

}
