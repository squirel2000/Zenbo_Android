package com.asus.robot.motionservice.controlclient.ControlActivity;

import android.content.ComponentName;
import android.content.Intent;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Color;
import android.net.Uri;
import android.os.Bundle;
import android.os.Handler;
import android.os.Message;
import android.os.ParcelFileDescriptor;
import android.os.RemoteException;
import android.support.v4.app.Fragment;
import android.util.Log;
import android.view.LayoutInflater;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.EditText;
import android.widget.ImageView;

import com.asus.robot.motionservice.aidl.MotionControl;
import com.asus.robot.motionservice.controlclient.R;

import java.io.FileDescriptor;
import java.io.FileInputStream;
import java.io.FileNotFoundException;
import java.io.IOException;
import java.util.ArrayList;

/**
 * Created by Justin_Liang on 2016/12/14.
 */

public class Option_Frag extends Fragment{
    private final static String TAG = "Option_Frag";
    private View mOptionView;
    private MotionControl mControlInterface;
    ArrayList<Uri> maps;
    public Option_Frag() {
        // Required empty public constructor
    }

    @Override
    public View onCreateView(LayoutInflater inflater, ViewGroup container,
                             Bundle savedInstanceState) {
        mOptionView = inflater.inflate(R.layout.option_frag, container, false);
        mControlInterface = ((ControlActivity) getActivity()).getControlInterface();
//        requestMapPermission();
        findViews();
        setButtonOnClick();
        return mOptionView;

    }

    @Override
    public void onDestroyView() {
        super.onDestroyView();
    }

    @Override
    public void onResume() {
        Log.i(TAG,String.format("Connect to Sampling"));
        Intent intent = getActivity().getIntent();
        if(intent.getBooleanExtra("Activity", false)){
            switch (intent.getAction()){
                case "REPLY_MAP_PERMISSION" :
//                    getMapPermission(intent);
                    break;
                default:
                    break;
            }
        }else {
            requestMapPermission();
        }
        super.onResume();
    }

    private void requestMapPermission(){
        Log.i(TAG,String.format("requestMapPermission !"));
        Log.i(TAG, String.format("Package Name: %s, Class Name: %s", getActivity().getPackageName(), getActivity().getLocalClassName()));
        Intent requestFileIntent = new Intent();
        requestFileIntent.setComponent(new ComponentName("com.asus.robotframework.sampling",
                "com.asus.robotframework.sampling.sampling"));
        requestFileIntent.setAction("REQUEST_MAP");
        Bundle bundle = new Bundle();
        bundle.putString("PACKAGENAME", "com.asus.robot.motionservice.controlclient");
        bundle.putString("CLASSNAME", "com.asus.robot.motionservice.controlclient.ControlActivity.ControlActivity");
        bundle.putString("TYPE","Activity");
        requestFileIntent.putExtras(bundle);
        getActivity().startService(requestFileIntent);
        try {
            Thread.sleep(100);
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
    }

    private void getMapPermission(Intent intent) {
        maps = intent.getParcelableArrayListExtra("Maps");
        Log.i(TAG,String.format("maps: %s", maps.get(0)));
    }

    private View.OnClickListener btnLoadMapOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {
                requestMapPermission();
                }
            }).start();
        }

    };

    private View.OnClickListener btnShowMapOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {
                    int submapID = Integer.parseInt(mEdtSubmapID.getText().toString());   // Integer.parseInt
                    float startPose_X = Float.parseFloat(mEdtStart_X.getText().toString());   // Integer.parseInt
                    float startPose_Y = Float.parseFloat(mEdtStart_Y.getText().toString());
                    float startPose_Theta = Float.parseFloat(mEdtStart_Theta.getText().toString());
                    mBitmap = UriToBitmap(maps.get(submapID));
                    int height = mBitmap.getHeight();
                    int pixel_X = Math.round(startPose_X*20); // convert meter to pixel
                    int pixel_Y = height - Math.round(startPose_Y*20); // convert meter to pixel, and make origin in left-bottom
                    Log.i(TAG,String.format("(pixel_X, pixel_Y) = (%d, %d)", pixel_X, pixel_Y));
                    mutableBitmap = mBitmap.copy(Bitmap.Config.ARGB_8888, true);
                    mutableBitmap.setPixel(pixel_X, pixel_Y, Color.RED);
                    Message msg = new Message();
                    msg.what = 1;
                    mHandler.sendMessage(msg);

                }
            }).start();
        }

    };

    Bitmap mBitmap;
    Bitmap mutableBitmap;
    Handler mHandler = new Handler(){
        @Override public void handleMessage(Message msg) {

            switch(msg.what){
                case 1:
                    mImageViewMap.setImageBitmap(mutableBitmap);
                    break;
            }
        }
    };

    private Button mBtnShowMap, mBtnLoadMap;
    private ImageView mImageViewMap;
    private EditText  mEdtSubmapID, mEdtStart_X, mEdtStart_Y, mEdtStart_Theta;

    private void findViews() {

        mBtnLoadMap = (Button) mOptionView.findViewById(R.id.btnLoadMap);
        mBtnShowMap = (Button) mOptionView.findViewById(R.id.btnShowMap);
        mEdtSubmapID = (EditText) mOptionView.findViewById(R.id.edtMapNo);
        mEdtStart_X = (EditText) mOptionView.findViewById(R.id.edtStart_X);
        mEdtStart_Y = (EditText) mOptionView.findViewById(R.id.edtStart_Y);
        mEdtStart_Theta = (EditText) mOptionView.findViewById(R.id.edtStart_Theta);
        mImageViewMap = (ImageView) mOptionView.findViewById(R.id.imageView_map);
    }

    private void setButtonOnClick() {

        mBtnShowMap.setOnClickListener(btnShowMapOnClick);
        mBtnLoadMap.setOnClickListener(btnLoadMapOnClick);
    }

    private Bitmap UriToBitmap(Uri uri){
        Log.i(TAG,String.format("UriToBitmap"));
        ParcelFileDescriptor mFileDescriptor = null;
        try {
            mFileDescriptor = getActivity().getContentResolver().openFileDescriptor(uri, "r");
        } catch (FileNotFoundException e) {
            e.printStackTrace();
        }
        FileDescriptor fd = mFileDescriptor.getFileDescriptor();
        FileInputStream mFileInputStream = new FileInputStream(fd);
        Bitmap mBitmap;
        mBitmap = BitmapFactory.decodeStream(mFileInputStream);
        try {
            mFileInputStream.close();
        } catch (IOException e) {
            e.printStackTrace();
        }
        return mBitmap;
    }
}
