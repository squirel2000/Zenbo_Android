package com.asus.robot.motionservice.controlclient.ControlActivity;

import android.content.ComponentName;
import android.content.Context;
import android.content.Intent;
import android.content.ServiceConnection;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.IBinder;
import android.os.RemoteException;
import android.support.design.widget.TabLayout;
import android.support.v7.app.AppCompatActivity;
import android.support.v7.widget.Toolbar;

import android.support.v4.app.FragmentPagerAdapter;
import android.support.v4.view.ViewPager;
import android.os.Bundle;
import android.util.Log;
import android.view.Menu;
import android.view.MenuItem;
import android.view.WindowManager;


import com.asus.android.robot.RobotControlCallback;
import com.asus.android.robot.RobotControlManager;
import com.asus.robot.motionservice.aidl.ICallBack;
import com.asus.robot.motionservice.aidl.MotionControl;
import com.asus.robot.motionservice.controlclient.R;
import com.asus.robot.motionservice.controlclient.constant.e_CmdID;
import com.asus.robot.motionservice.controlclient.constant.e_Sensor;
import com.asus.robot.motionservice.controlclient.constant.e_SensorManager;
import com.asus.robot.motionservice.controlclient.constant.e_Socket;
import com.asus.robot.motionservice.controlclient.constant.e_rtn;
import com.asus.robot.motionservice.controlclient.constant.e_MCUIndex;

import java.io.IOException;
import java.nio.ByteBuffer;

public class ControlActivity extends AppCompatActivity  implements SensorEventListener {
    final static String TAG = "ControlActivity";
    private RobotControlManager mRobotControlManager;
    private SensorManager mSensorManager;
    private MotionControl mControlInterface;

    Server server;
    private static String msgs = "";

    public MotionControl getControlInterface() {
        return mControlInterface;
    }
    public String getMessage() {
        return msgs;
    }


    // Service Connection and service binder
    private boolean mIsBound;
    private ServiceConnection ServerConn = new ServiceConnection() {
        @Override
        public void onServiceConnected(ComponentName name, IBinder service) {
            mControlInterface = MotionControl.Stub.asInterface(service);
            Log.i(TAG, "Service Connected");
//            mTxtSensorInfo.setText("Attached.");

            try {
                mControlInterface.registerCallback(mCallback);
//                sensorManagerRegister();
//                mTxtSensorInfo.setText("Attached registerCallback.");
                Log.i(TAG, "mControlInterface.registerCallback(mCallback)");
            } catch (RemoteException e) {
//                mTxtSensorInfo.setText("Attached RemoteException.");
            }
        }

        @Override
        public void onServiceDisconnected(ComponentName name) {
            Log.i(TAG, "Service Disconnected");
            mControlInterface = null;
//            mTxtSensorInfo.setText("Disconnected.");
        }
    };

    private ICallBack.Stub mCallback = new ICallBack.Stub() {
        @Override
        public void outSensorStatus(String StatusMsg) throws RemoteException {
        }

    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
//        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        setContentView(R.layout.activity_control);
        findView();
        bindServerService();
        setPermission();

        mRobotControlManager = (RobotControlManager) getSystemService(Context.ROBOTCONTROL_SERVICE);
        mSensorManager = (SensorManager) getSystemService(Context.SENSOR_SERVICE);
        mRobotControlManager.registerFeedbackPacketCallback(robotControlCallback);
        initSensorManager();
        sensorManagerRegister();

        server = new Server(this);
        msgs = server.getIpAddress();
        Log.i(TAG, msgs);

    }

    @Override
    public boolean onCreateOptionsMenu(Menu menu) {
        // Inflate the menu; this adds items to the action bar if it is present.
        getMenuInflater().inflate(R.menu.menu_control_activity, menu);
        return true;
    }

    @Override
    public boolean onOptionsItemSelected(MenuItem item) {
        // Handle action bar item clicks here. The action bar will
        // automatically handle clicks on the Home/Up button, so long
        // as you specify a parent activity in AndroidManifest.xml.
        int id = item.getItemId();

        //noinspection SimplifiableIfStatement
        if (id == R.id.action_settings) {
            return true;
        }

        return super.onOptionsItemSelected(item);
    }

    @Override
    protected void onDestroy() {
        mRobotControlManager.unregisterFeedbackPacketCallback(robotControlCallback);
        mSensorManager.unregisterListener(this);
        unbindServerService();
        server.onDestroy();
        super.onDestroy();
    }

    private void setPermission() {

        // permission access for READ/WRITE_EXTERNAL_STORAGE
        try {
            Runtime.getRuntime().exec("pm grant com.asus.robot.motionservice android.permission.READ_EXTERNAL_STORAGE");

            Runtime.getRuntime().exec("pm grant com.asus.robot.motionservice.controlclient android.permission.READ_LOGS");
            Runtime.getRuntime().exec("pm grant com.asus.robot.motionservice.controlclient android.permission.WRITE_EXTERNAL_STORAGE");
            Runtime.getRuntime().exec("pm grant com.asus.robot.motionservice.controlclient android.permission.READ_EXTERNAL_STORAGE");
        } catch ( IOException e ) {
            e.printStackTrace();
        }
    }

    public void executeSocketCommand(final String[] tokens) {

        new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    switch ( Integer.parseInt(tokens[0]) ){
                        case e_Socket.Update:
                            break;

                        case e_Socket.remoteCtrlNeck:
                            msgs = String.format("remoteCtrlNeck %d", Integer.parseInt(tokens[1]));
                            mControlInterface.remoteCtrlNeck( Integer.parseInt(tokens[1]) );
                            break;

                        case e_Socket.remoteCtrlBase:
                            msgs = String.format("ctrlBaseVel(%.3f, %.3f, %.3f) in (m/s, rad/s, sec)", Float.parseFloat(tokens[1]), Float.parseFloat(tokens[2]), Float.parseFloat(tokens[3]));
                            mControlInterface.setTaskSpaceVel(Float.parseFloat(tokens[1]), Float.parseFloat(tokens[2]), Float.parseFloat(tokens[3]));
                            break;

                        case e_Socket.ctrlNeckJoint:
                            msgs = String.format("ctrlNeckJoint(%.1f, %.1f, %.1f, %.1f) (deg, sec, deg, sec)", Float.parseFloat(tokens[1]), Float.parseFloat(tokens[2]), Float.parseFloat(tokens[3]), Float.parseFloat(tokens[4]));
                            mControlInterface.ctrlNeckJoint((float) Math.toRadians(Float.parseFloat(tokens[1])), Float.parseFloat(tokens[2]), (float) Math.toRadians(Float.parseFloat(tokens[3])), Float.parseFloat(tokens[4]));
                            break;

                        case e_Socket.relMoveTo:    // include relMoveTo and BasePosCtrl
                            msgs = String.format("relMoveTo(%.1f, %.1f, %.1f) (m, m, deg)", Float.parseFloat(tokens[1]), Float.parseFloat(tokens[2]), Float.parseFloat(tokens[3]));
                            mControlInterface.relMoveTo(Float.parseFloat(tokens[1]), Float.parseFloat(tokens[2]), (float) Math.toRadians(Float.parseFloat(tokens[3])), Float.parseFloat(tokens[4]), 1);
                            break;

                        case e_Socket.goFromAToB:
                            break;

                        case e_Socket.ctrlSpecificAction:
                            break;

                        case e_Socket.goBackAwayDockingStation:
                            float ixA = SensorData[e_Sensor.Odometry_X];
                            float iyA = SensorData[e_Sensor.Odometry_Y];
                            float ithetaA = SensorData[e_Sensor.Odometry_Theta];

                            Log.i(TAG, String.format("goBackAwayStation from A(%.3f, %.3f, %.3f) to B(%.3f, %.3f, %.3f) (m, m, deg)", ixA, iyA, Math.toDegrees(ithetaA), Float.parseFloat(tokens[2]), Float.parseFloat(tokens[3]), Math.toDegrees(Float.parseFloat(tokens[4]))) );
                            //mControlInterface.goBackAwayStation(e_Docking.Mode_Back, ixA, iyA, ithetaA, ixB, iyB, ithetaB);
                            mControlInterface.goBackAwayStation(Integer.parseInt(tokens[1]));
                            break;

                        default:
                            Log.i(TAG, "Not defined yet!");
                    }
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
        }).start();
    }


    /**
     * The {@link android.support.v4.view.PagerAdapter} that will provide
     * fragments for each of the sections. We use a
     * {@link FragmentPagerAdapter} derivative, which will keep every
     * loaded fragment in memory. If this becomes too memory intensive, it
     * may be best to switch to a
     * {@link android.support.v4.app.FragmentStatePagerAdapter}.
     */
    // Create the adapter that will return a fragment for each of the three primary sections of the activity.
    private int NumOfTabs = 6;
    final TabPagerAdapter mTabPagerAdapter = new TabPagerAdapter(getSupportFragmentManager(), NumOfTabs);//tabLayout.getTabCount()

    /**
     * The {@link ViewPager} that will host the section contents.
     */
    private Toolbar toolbar;
    private TabLayout tabLayout;
    private ViewPager mViewPager;
    private void findView() {
        toolbar = (Toolbar) findViewById(R.id.toolbar);
        setSupportActionBar(toolbar);

        tabLayout = (TabLayout) findViewById(R.id.tab_layout);
        tabLayout.addTab(tabLayout.newTab().setText("Sensor Info."));
        tabLayout.addTab(tabLayout.newTab().setText("Basic"));
        tabLayout.addTab(tabLayout.newTab().setText("Moderate"));
        tabLayout.addTab(tabLayout.newTab().setText("Advance"));
        tabLayout.addTab(tabLayout.newTab().setText("Vendor"));
        tabLayout.addTab(tabLayout.newTab().setText("Setting"));
        tabLayout.setTabGravity(TabLayout.GRAVITY_FILL);
        //tabLayout.setupWithViewPager(mViewPager);


        mViewPager = (ViewPager) findViewById(R.id.container);
        // Set up the ViewPager with the sections adapter.
        mViewPager.setAdapter(mTabPagerAdapter);
        mViewPager.addOnPageChangeListener(new TabLayout.TabLayoutOnPageChangeListener(tabLayout));
        tabLayout.setOnTabSelectedListener(new TabLayout.OnTabSelectedListener() {
            @Override
            public void onTabSelected(TabLayout.Tab tab) {
                mViewPager.setCurrentItem(tab.getPosition());
            }

            @Override
            public void onTabUnselected(TabLayout.Tab tab) {

            }

            @Override
            public void onTabReselected(TabLayout.Tab tab) {

            }
        });

    }


    public void bindServerService() {
        Log.i(TAG, "onCreate | IService.class.getName() = " + MotionControl.class.getName());
        Intent intent = new Intent("android.intent.action.MotionControl");
        //for android 5.0 and later, service intent must be explicit
        intent.setPackage("com.asus.robot.motionservice");
        bindService(intent, ServerConn, Context.BIND_AUTO_CREATE);
        mIsBound = true;
//        mBtnHello.setEnabled(true);
    }


    public void unbindServerService() {
        Log.i(TAG, "unbind - Unbinding activity");
        if (mIsBound) {

            if (mControlInterface != null) {
                try {
                    mControlInterface.unregisterCallback(mCallback);
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
            //Unbind ServerService
            unbindService(ServerConn);
            mIsBound = false;
//            mBtnHello.setEnabled(false);
        }
    }


    // MCU manager: Basic sensor data
    private short[] index = {5, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18};
    private short[] dataLength = {4, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};

    // Request feedback sensor RAW data type
    private static final int receivedSensorDataSize = 50;
    private static int[] SensorStatus = new int[receivedSensorDataSize];
    private static float[] FirmwareInfo = new float[receivedSensorDataSize];
    private static float[] SensorData = new float[receivedSensorDataSize];
    private final static int FirmwareNo = 0x11, DropIRtype = 0x12, ControllerLimit = 0x13, ControllerOffset = 0x14, ControllerPID = 0x15;
    private final static int gSensor = 0x05, Gyroscope = 0x06, DropIRRate = 0x0D, MotorCurrent = 0x0E, ReferenceSpeed_Neck = 0x30, ReferenceSpeed_Base = 0x31, PWM = 0x32;
    private final static int CalibrationValue = 0x18;

    public float[] getSensorData() {
        return SensorData;
    }

    public int[] getSensorStatus() { return SensorStatus; }

    public float[] getFirmwareStatus() { return FirmwareInfo; }


    private RobotControlCallback.Stub robotControlCallback = new RobotControlCallback.Stub() {

        @Override
        public void onFeedbackPacket(byte [] buffer) {  // buffer is the original packet including "aa55"
            SensorStatus = sensorParser(buffer);
            getFirmwareInfo(buffer);
        }
    };

    private int[] sensorParser(byte[] mBuffer) {

        byte[] arr;
        int[] mSensorStatus = new int[receivedSensorDataSize];
        for (int i = 0; i < dataLength.length; i++) {
            if (dataLength[i] == 1) {
                arr = new byte[]{0, 0, 0, mBuffer[index[i]]};
            } else if (dataLength[i] == 2) {
                arr = new byte[]{0, 0, mBuffer[index[i] + 1], mBuffer[index[i]]};
            } else if (dataLength[i] == 4) {
                arr = new byte[]{mBuffer[index[i] + 3], mBuffer[index[i] + 2], mBuffer[index[i] + 1], mBuffer[index[i]]};
            } else {
                break;
            }
            ByteBuffer wrapped = ByteBuffer.wrap(arr);
            mSensorStatus[i] = wrapped.getInt();
        }
        return mSensorStatus;
    }


    public void getFirmwareInfo(byte[] mBuffer) {
        int index = 3, size = 0, count = 0; // aa | 55 | total size | ID | size | data
        byte arr[];
        short temp_low = 0, temp_high = 0;
        while ((index < mBuffer.length - 1)) {
            switch (mBuffer[index]) {
                case FirmwareNo:
                    size = 4;
                    count = 0;
                    arr = new byte[]{mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        FirmwareInfo[count + i] = arr[i];
                    }
                    index = index + size + 2;
                    break;

                case ControllerLimit:
                    size = 6;
                    count = 4;
                    arr = new byte[]{mBuffer[index + size - 4], mBuffer[index + size - 3], mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        FirmwareInfo[count + i] = arr[i];
                    }
                    index = index + size + 2;
                    break;

                case ControllerOffset:
                    size = 4;
                    count = 10;
                    arr = new byte[]{mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        FirmwareInfo[count + i] = arr[i];
                    }
                    index = index + size + 2;
                    break;

                case ControllerPID:
                    size = 8;
                    count = 14;
                    arr = new byte[]{mBuffer[index + size - 6], mBuffer[index + size - 5], mBuffer[index + size - 4], mBuffer[index + size - 3], mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        FirmwareInfo[count + i] = arr[i];
                    }
                    index = index + size + 2;
                    break;
//                case gSensor:
//                    size = 6;
//                    count = 22;
//                    arr = new byte[]{mBuffer[index + size - 4], mBuffer[index + size - 3], mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
//                    for(int i = 0; i < arr.length/2; i++){
//                        if(arr[2*i]<0) temp_low = (short) (arr[2*i] + 256);
//                        else temp_low = arr[2*i];
//                        temp_high = arr[2*i+1];
//                        FirmwareInfo[count + i] = (temp_low + temp_high*256);
//                    }
//                    index = index + size + 2;
//                    break;
//                case Gyroscope:
//                    size = 6;
//                    count = 25;
//                    arr = new byte[]{mBuffer[index + size - 4], mBuffer[index + size - 3], mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
//                    for(int i = 0; i < arr.length/2; i++){
//                        if(arr[2*i]<0) temp_low = (short) (arr[2*i] + 256);
//                        else temp_low = arr[2*i];
//                        temp_high = arr[2*i+1];
//                        FirmwareInfo[count + i] = (temp_low + temp_high*256);
//                    }
//                    index = index + size + 2;
//                    break;
//                case MotorCurrent:
//                    size = 8;
//                    count = 28;
//                    arr = new byte[]{mBuffer[index + size - 6], mBuffer[index + size - 5], mBuffer[index + size - 4], mBuffer[index + size - 3], mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
//                    for(int i = 0; i < arr.length/2; i++){
//                        if(arr[2*i]<0) temp_low = (short) (arr[2*i] + 256);
//                        else temp_low = arr[2*i];
//                        temp_high = arr[2*i+1];
//                        FirmwareInfo[count + i] = (temp_low + temp_high*256);
//                    }
//                    index = index + size + 2;
//                    break;
//                case DropIRRate:
//                    size = 10;
//                    count = 32;
//                    arr = new byte[]{mBuffer[index + size - 8], mBuffer[index + size - 7], mBuffer[index + size - 6], mBuffer[index + size - 5], mBuffer[index + size - 4], mBuffer[index + size - 3], mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
//                    for(int i = 0; i < arr.length/2; i++){
//                        if(arr[2*i]<0) temp_low = (short) (arr[2*i] + 256);
//                        else temp_low = arr[2*i];
//                        if(arr[2*i + 1]<0) temp_high = (short) (arr[2*i + 1] + 256);
//                        else temp_high = arr[2*i+1];
//
//                        FirmwareInfo[count + i] = (temp_low + temp_high*256)*0.01f;
//                    }
//                    index = index + size + 2;
//                    break;
//                case ReferenceSpeed_Neck:
//                    size = 4;
//                    count = 37;
//                    arr = new byte[]{mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
//                    for(int i = 0; i < arr.length/2; i++){
//                        if(arr[2*i]<0) temp_low = (short) (arr[2*i] + 256);
//                        temp_high = arr[2*i+1];
//                        FirmwareInfo[count + i] = (temp_low + temp_high*256)*0.1f;
//                    }
//                    index = index + size + 2;
//                    break;
//                case ReferenceSpeed_Base:
//                    size = 4;
//                    count = 39;
//                    arr = new byte[]{mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
//                    for(int i = 0; i < arr.length/2; i++){
//                        if(arr[2*i]<0) temp_low = (short) (arr[2*i] + 256);
//                        else temp_low = arr[2*i];
//                        temp_high = arr[2*i+1];
//                        FirmwareInfo[count + i] = (temp_low + temp_high*256)*0.001f;
//                    }
//                    index = index + size + 2;
//                    break;
//                case PWM:
//                    size = 8;
//                    count = 41;
//                    arr = new byte[]{mBuffer[index + size - 6], mBuffer[index + size - 5], mBuffer[index + size - 4], mBuffer[index + size - 3], mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
//                    for(int i = 0; i < arr.length/2; i++){
//                        if(arr[2*i]<0) temp_low = (short) (arr[2*i] + 256);
//                        else temp_low = arr[2*i];
//                        temp_high = arr[2*i+1];
//                        FirmwareInfo[count + i] = (temp_low + temp_high*256);
//                    }
//                    index = index + size + 2;
//                    break;
                case DropIRtype:
                    Log.i(TAG, String.format("DropIRtype"));
                    size = 1;
                    count = 45;
                    arr = new byte[]{mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        FirmwareInfo[count + i] = arr[i]|1<<5; // 1<<5: receive checking flag
                    }
                    index = index + size + 2;
                    break;
                case CalibrationValue:
                    size = 5;
//                    count = e_MCUIndex.CalibrationType;
                    arr = new byte[]{mBuffer[index + size - 3], mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
                    FirmwareInfo[e_MCUIndex.CalibrationType] = arr[0];
                    FirmwareInfo[e_MCUIndex.CalibrationNumber] = arr[1];
                    FirmwareInfo[e_MCUIndex.CalibrationStatus] = arr[2];
                    if(arr[3]<0) {
                        if (arr[4] < 0)
                            FirmwareInfo[e_MCUIndex.CalibrationData] = (arr[3] + 256) + (arr[4] + 256) * 256;
                        else
                            FirmwareInfo[e_MCUIndex.CalibrationData] = (arr[3] + 256) + arr[4] * 256;
                    }
                    else {
                        if (arr[4] < 0)
                            FirmwareInfo[e_MCUIndex.CalibrationData] = (arr[3] + 256) + (arr[4] + 256) * 256;
                        else
                            FirmwareInfo[e_MCUIndex.CalibrationData] = arr[3] + arr[4] * 256;
                    }
                    index = index + size + 2;
                    break;
                default:
                    size = (mBuffer[index + 1] & 0x000000FF);
//                    size = mBuffer[index+1];
                    index = index + size + 2;
                    if (index < 0)
//                        Log.i(TAG,String.format("mBuffer.size: %x",size));
                        index = mBuffer.length;
                    break;
            }
        }

    }


    BumpDetection mBumpDetection = new BumpDetection();
    @Override
    public void onSensorChanged(SensorEvent event) {
        // Notice that the timestamp is placed in "e_sensorManger.TYPE_WHEEL_EnCoder", that is because the burden in this case is lower

        if (event.sensor.getType() == e_SensorManager.TYPE_CAPACITY) {
//            Log.d(TAG, String.format("Cap touch: %d", (int)event.values[0]));
        } else if (event.sensor.getType() == e_SensorManager.TYPE_DROP_LASER) {
            SensorData[e_Sensor.TimeStamp] = (float) event.timestamp*0.001f;      // The type of event.timestamp is long
            mBumpDetection.catlogSensorInformation(SensorStatus, SensorData);
            SensorData[e_Sensor.DropIR_Dist_B60] = event.values[0];    // Distance of the drop IR
            SensorData[e_Sensor.DropIR_Dist_R70] = event.values[1];
            SensorData[e_Sensor.DropIR_Dist_R45] = event.values[2];
            SensorData[e_Sensor.DropIR_Dist_L70] = event.values[3];
            SensorData[e_Sensor.DropIR_Dist_L45] = event.values[4];
            SensorData[e_Sensor.DropIR_Rate_B60] = event.values[5];     // Reflection rate of the drop IR (mcps)
            SensorData[e_Sensor.DropIR_Rate_R70] = event.values[6];
            SensorData[e_Sensor.DropIR_Rate_R45] = event.values[7];
            SensorData[e_Sensor.DropIR_Rate_L70] = event.values[8];
            SensorData[e_Sensor.DropIR_Rate_L45] = event.values[9];
            // Bump detection (Since the event is set as OnChanged, the BumpDetection should be placed in a case of the sensor values changed at each sample time.)
            // mBumpDetection.BumpCalculation(SensorStatus, SensorData);
        } else if (event.sensor.getType() == e_SensorManager.TYPE_SONAR) {
            SensorData[e_Sensor.Sonar_FC] = event.values[5];    // The original unit is meter.
            SensorData[e_Sensor.Sonar_FL] = event.values[4];
            SensorData[e_Sensor.Sonar_FR] = event.values[3];
            SensorData[e_Sensor.Sonar_Rear] = event.values[2];
            SensorData[e_Sensor.Sonar_Left] = event.values[1];
            SensorData[e_Sensor.Sonar_Right] = event.values[0];
        } else if (event.sensor.getType() == e_SensorManager.TYPE_WHEEL_ENCODER) {  // Wheel position in degree
            SensorData[e_Sensor.LeftWheelEnc] = event.values[0];
            SensorData[e_Sensor.RightWheelEnc] = event.values[1];
        } else if (event.sensor.getType() == e_SensorManager.TYPE_NECK_ENCODER) {   // Neck position in degree
            SensorData[e_Sensor.NeckYawEnc] = event.values[0];
            SensorData[e_Sensor.NeckPitchEnc] = event.values[1];
        } else if (event.sensor.getType() == e_SensorManager.TYPE_ODOMETRY) {
            SensorData[e_Sensor.Odometry_X] = event.values[0];
            SensorData[e_Sensor.Odometry_Y] = event.values[1];
            SensorData[e_Sensor.Odometry_Theta] = event.values[2];  // radians
        } else if (event.sensor.getType() == e_SensorManager.TYPE_AVOID_TARGET) {
            SensorData[e_Sensor.AvoidTarget_X] = event.values[0];
            SensorData[e_Sensor.AvoidTarget_Y] = event.values[1];
        } else if (event.sensor.getType() == Sensor.TYPE_ROBOT_BODY_ACCELEROMETER_RAW) {
            SensorData[e_Sensor.AccelBody_X] = event.values[0];                     // Accelerometer in m/s^2
            SensorData[e_Sensor.AccelBody_Y] = event.values[1];
            SensorData[e_Sensor.AccelBody_Z] = event.values[2];
        } else if (event.sensor.getType() == Sensor.TYPE_ROBOT_BODY_GYROSCOPE_RAW) {
            SensorData[e_Sensor.GyroBody_X] = event.values[0];                      // Gyroscope in rad/s
            SensorData[e_Sensor.GyroBody_Y] = event.values[1];
            SensorData[e_Sensor.GyroBody_Z] = event.values[2];
        } else if (event.sensor.getType() == Sensor.TYPE_ROBOT_MOTOR) {
            SensorData[e_Sensor.MotorCurrent_Yaw] = event.values[0];
            SensorData[e_Sensor.MotorCurrent_Pitch] = event.values[1];
            SensorData[e_Sensor.MotorCurrent_LeftWheel] = event.values[2];
            SensorData[e_Sensor.MotorCurrent_RightWheel] = event.values[3];
            SensorData[e_Sensor.MotorPWM_Yaw] = event.values[4];
            SensorData[e_Sensor.MotorPWM_Pitch] = event.values[5];
            SensorData[e_Sensor.MotorPWM_LeftWheel] = event.values[6];
            SensorData[e_Sensor.MotorPWM_RightWheel] = event.values[7];
        } else if (event.sensor.getType() == Sensor.TYPE_ROBOT_DOCK_IR) {
            SensorData[e_Sensor.DockIR_Right] = event.values[0];
            SensorData[e_Sensor.DockIR_Center] = event.values[1];
            SensorData[e_Sensor.DockIR_Left] = event.values[2];


        } else if (event.sensor.getType() == Sensor.TYPE_ROBOT_NECK_TRAJECTORY) {   // Ref. trajectory of yaw and pitch in rad
            SensorData[e_Sensor.RefTraj_Yaw] = event.values[0];
            SensorData[e_Sensor.RefTraj_Pitch] = event.values[1];
        } else if (event.sensor.getType() == Sensor.TYPE_ROBOT_WHEEL_TRAJECTORY) {
            SensorData[e_Sensor.RefSpeed_LeftWheel] = event.values[0];              // Ref. speed of wheels in m/s
            SensorData[e_Sensor.RefSpeed_RightWheel] = event.values[1];
        }

    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {

    }

    // Sensor manager
    Sensor mCap, mSonar, mDropIR, mOdometry, mNeckEncoder, mWheelEncoder, mAvoidTarget;
    Sensor mAccelerometerRaw, mGyroscopeRaw, mMotor, mDockIR, mNeckTrajectory, mWheelTrajectory;
    public void initSensorManager() {

        mCap = mSensorManager.getDefaultSensor(Sensor.TYPE_CAPACITY_TOUCH);
        mDropIR = mSensorManager.getDefaultSensor(Sensor.TYPE_DROP_LASER);
        mSonar = mSensorManager.getDefaultSensor(Sensor.TYPE_SONAR);
        mOdometry = mSensorManager.getDefaultSensor(Sensor.TYPE_ODOMETRY);
        mNeckEncoder = mSensorManager.getDefaultSensor(Sensor.TYPE_NECK_ENCODER);
        mWheelEncoder = mSensorManager.getDefaultSensor(Sensor.TYPE_WHEEL_ENCODER);
        mAvoidTarget = mSensorManager.getDefaultSensor(Sensor.TYPE_AVOID_TARGET);
        mAccelerometerRaw = mSensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_BODY_ACCELEROMETER_RAW);
        mGyroscopeRaw = mSensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_BODY_GYROSCOPE_RAW);
        mMotor = mSensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_MOTOR);
        mDockIR = mSensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_DOCK_IR);
        mNeckTrajectory = mSensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_NECK_TRAJECTORY);
        mWheelTrajectory = mSensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_WHEEL_TRAJECTORY);
    }

    public void sensorManagerRegister() {

        mSensorManager.registerListener(this, mCap, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mDropIR, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mSonar, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mOdometry, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mNeckEncoder, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mWheelEncoder, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mAvoidTarget, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mAccelerometerRaw, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mGyroscopeRaw, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mMotor, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mDockIR, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mNeckTrajectory, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mWheelTrajectory, SensorManager.SENSOR_DELAY_FASTEST);

    }

}
