package com.asus.robot.motionservice.controlclient.ControlActivity;

import android.app.Activity;
import android.content.ComponentName;
import android.content.Context;
import android.content.Intent;
import android.content.ServiceConnection;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.Handler;
import android.os.IBinder;
import android.os.RemoteException;
import android.os.Bundle;
import android.util.Log;
import android.view.Menu;
import android.view.MenuItem;
import android.view.View;
import android.widget.Button;
import android.widget.EditText;
import android.widget.ImageButton;
import android.widget.ProgressBar;
import android.widget.TabHost;
import android.widget.TextView;
import android.widget.Toast;

import com.asus.android.robot.RobotControlCallback;
import com.asus.android.robot.RobotControlManager;
import com.asus.robot.motionservice.aidl.ICallBack;
import com.asus.robot.motionservice.aidl.MotionControl;
import com.asus.robot.motionservice.aidl.ResultCallback;
import com.asus.robot.motionservice.controlclient.R;
import com.asus.robot.motionservice.controlclient.constant.e_Docking;
import com.asus.robot.motionservice.controlclient.constant.e_MCUIndex;
import com.asus.robot.motionservice.controlclient.constant.e_MotorNo;
import com.asus.robot.motionservice.controlclient.constant.e_Sensor;
import com.asus.robot.motionservice.controlclient.constant.e_Status;

import java.nio.ByteBuffer;

public class ControlActivity3 extends Activity implements SensorEventListener {

    private final static String TAG = "ControlActivity3";
    private RobotControlManager mRobotControlManager;
    private SensorManager mSensorManager;
    private MotionControl mControlInterface;

    private boolean mIsBound;
    // For User Tracking and Following
    private boolean NeckStopFlag = false;   // If true, stop all the neck functions and (slowly) stop the motors at neck
    private boolean BaseStopFlag = false;   // If true, stop all the base functions and (slowly) stop the motors at base
    private boolean DockingFlag = false;

    // Hardware, mechanical parameters matched with those defined in MCU
    float stepYawVel = 0.1745f * 2, stepPitchVel = 0.1745f * 2;   // 0.01745f (rad/sec) = 1 (deg/sec) ;
    private final static float maxYawAngle = (float) Math.toRadians(45), minYawAngle = (float) (-45), maxYawVel = (float) Math.toRadians(120);   // Not confirm yet
    private final static float maxPitchAngle = (float) Math.toRadians(55), minPitchAngle = (float) (-15), maxPitchVel = (float) Math.toRadians(240);
    static float VelYaw = 0, VelPitch = 0;
    private final static float WHEELBASEBy2_m = 0.10735f;       // WHEELBASEBy2_m = 0.10735 (m) = 0.2147/2 m


    /**
     * Parse data packet recevied from MCU. Note that "aa55"
     * TimeStamp, DropIRFlag, SonarFlag, currentFlag, TempFlag, NeckStatus, BaseStatus, BatteryStatus
     * LeftWheelEnc, RightWheelEnc, NeckYawEnc, NeckPitchEnc,
     */
    private Handler mHandlerSensor = new Handler();
    private String SensorInfo = "";

    Sensor mCap, mSonar, mDropIR, mOdometry, mNeckEncoder, mWheelEncoder, mAvoidTarget;
    private static final int TYPE_CAPACITY = 65537;
    private static final int TYPE_DROP_LASER = 65538;
    private static final int TYPE_SONAR = 65539;
    private static final int TYPE_ODOMETRY = 65540;
    private static final int TYPE_NECK_ENCODER = 65541;
    private static final int TYPE_WHEEL_ENCODER = 65542;
    private static final int TYPE_AVOID_TARGET = 65543;
    int Sonar_Left = 0, Sonar_FL = 0, Sonar_FC = 0, Sonar_FR = 0, Sonar_Right = 0;

    private short[] index = {5, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18};
    private short[] dataLength = {4, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};

    // Request feedback sensor RAW data type
    static final int receivedSensorDataSize = 28;
    public int[] SensorStatus = new int[receivedSensorDataSize];
    public int[] FirmwareInfo = new int[receivedSensorDataSize];
    public int[] mFirmwareInfo = new int[receivedSensorDataSize];
    public float[] SensorData = new float[receivedSensorDataSize];
    public final static int FirmwareNo = 0x11, ControllerLimit = 0x13, ControllerOffset = 0x14, ControllerPID = 0x15;



    // Random relMoveTo
    private int randomCount = 0;
    private float[][] RandomArray = {{0, 0, 90}, {0, 0, 180}, {0, 0, 270}, {-1, 0, 0}, {-1, 0, 180}, {0, 1, 0}, {0, 1, 180}};
    private ServiceConnection ServerConn = new ServiceConnection() {
        @Override
        public void onServiceConnected(ComponentName name, IBinder service) {
            mControlInterface = MotionControl.Stub.asInterface(service);
            Log.i(TAG, "Service Connected");
            mCallbackText.setText("Attached.");

            try {

                mControlInterface.registerCallback(mCallback);
                sensorManagerRegister();
                mCallbackText.setText("Attached registerCallback.");
                Log.i(TAG, "mControlInterface.registerCallback(mCallback)");
            } catch (RemoteException e) {
                mCallbackText.setText("Attached RemoteException.");
            }
        }

        @Override
        public void onServiceDisconnected(ComponentName name) {
            Log.i(TAG, "Service Disconnected");
            mControlInterface = null;
            mCallbackText.setText("Disconnected.");
        }
    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_control3);

        findViews();
        setButtonOnClick();
        bindServerService();

        mRobotControlManager = (RobotControlManager) getSystemService(Context.ROBOTCONTROL_SERVICE);
        mSensorManager = (SensorManager) getSystemService(Context.SENSOR_SERVICE);
        mRobotControlManager.registerFeedbackPacketCallback(robotControlCallback);
        initSensorManager();
        mHandlerSensor.postDelayed(SensorRunnable, 1000);

        TabHost host = (TabHost) findViewById(R.id.tabHost);
        host.setup();
        // Tab1
        TabHost.TabSpec spec = host.newTabSpec("Tab One");
        spec.setContent(R.id.tab1);
        spec.setIndicator("Tab One");
        host.addTab(spec);
        //Tab 2
        spec = host.newTabSpec("Tab Two");
        spec.setContent(R.id.tab2);
        spec.setIndicator("Tab Two");
        host.addTab(spec);
    }

    @Override
    public boolean onCreateOptionsMenu(Menu menu) {
        getMenuInflater().inflate(R.menu.menu_main, menu);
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
        mHandlerSensor.removeCallbacks(SensorRunnable); //for Sensor timer
        unbindServerService();
        super.onDestroy();
    }


    // For updating sensor information every 100 msec
    private Runnable SensorRunnable = new Runnable(){
        @Override
        public void run() {
            mHandlerSensor.postDelayed(this, 100);  // Update rate 100 msec
            float [] mSensorData = getSensorData();
            int [] mSensorStatus = getSensorStatus();
            int [] mFirmwareInfo = getFirmwareStatus();

            SensorInfo = String.format(" TimeStamp: %.3f(sec)\n" +
                            " OverCurrent: %d, Drop: %d, Sonar: %d, OverTemp: %d, Neck: %d, Mobile: %d, Power: %d, Docking: %d, Buffer: %d, EVB: %d\n" +
                            " LeftWheel: %3.1f(deg), RightWheel: %3.1f(deg), NeckYaw: %3.1f(deg), NeckPitch: %3.1f(deg)\n" +
                            " Task.x: %3.3f(m), Task.y: %3.3f(m), Task.theta: %3.1f(deg)\n" +
                            " AvoidTarget.x: %3.3f(m), AvoidTarget.y: %3.3f(m)\n" +
                            "Sonar_FL: %3.2f(m), Sonar_FC: %3.2f(m), Sonar_FR: %3.2f(m), Sonar_Left: %3.2f(m), Sonar_Right: %3.2f(m)\n" +
                            "FW.No: %d.%d.%d.%d, Limit: %d.%d.%d.%d.%d.%d, Offset: %d.%d.%d.%d, PID: %d.%d.%d.%d.%d.%d.%d.%d",
                    (float) mSensorStatus[e_Status.TimeStamp] / 1000,
                    mSensorStatus[e_Status.CurrentFlag], mSensorStatus[e_Status.DropIRFlag], mSensorStatus[e_Status.SonarFlag], mSensorStatus[e_Status.TempFlag], mSensorStatus[e_Status.NeckStatus], mSensorStatus[e_Status.BaseStatus], mSensorStatus[e_Status.BatteryStatus], mSensorStatus[e_Status.DockingStatus], mSensorStatus[e_Status.NeckBufferFlag], mSensorStatus[e_Status.ExceedVelBound],
                    Math.toDegrees(mSensorData[e_Sensor.LeftWheelEnc]), Math.toDegrees(mSensorData[e_Sensor.RightWheelEnc]), Math.toDegrees(mSensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(mSensorData[e_Sensor.NeckPitchEnc]),
                    mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], Math.toDegrees(mSensorData[e_Sensor.Odometry_Theta]),
                    mSensorData[e_Sensor.AvoidTarget_X], mSensorData[e_Sensor.AvoidTarget_Y],
                    mSensorData[e_Sensor.Sonar_FL], mSensorData[e_Sensor.Sonar_FC], mSensorData[e_Sensor.Sonar_FR], mSensorData[e_Sensor.Sonar_Left], mSensorData[e_Sensor.Sonar_Right],
                    mFirmwareInfo[e_MCUIndex.Firmware0], mFirmwareInfo[e_MCUIndex.Firmware1], mFirmwareInfo[e_MCUIndex.Firmware2], mFirmwareInfo[e_MCUIndex.Firmware3], mFirmwareInfo[e_MCUIndex.Limit0], mFirmwareInfo[e_MCUIndex.Limit1], mFirmwareInfo[e_MCUIndex.Limit2], mFirmwareInfo[e_MCUIndex.Limit3], mFirmwareInfo[e_MCUIndex.Limit4], mFirmwareInfo[e_MCUIndex.Limit5], mFirmwareInfo[e_MCUIndex.Offset0], mFirmwareInfo[e_MCUIndex.Offset1], mFirmwareInfo[e_MCUIndex.Offset2], mFirmwareInfo[e_MCUIndex.Offset3], mFirmwareInfo[e_MCUIndex.PID0], mFirmwareInfo[e_MCUIndex.PID1], mFirmwareInfo[e_MCUIndex.PID2], mFirmwareInfo[e_MCUIndex.PID3],
                    mFirmwareInfo[e_MCUIndex.PID4], mFirmwareInfo[e_MCUIndex.PID5], mFirmwareInfo[e_MCUIndex.PID6], mFirmwareInfo[e_MCUIndex.PID7]);

            mCallbackText.setText(SensorInfo);
            displaySonarBar();
        }
    };

    private float[] getSensorData() {
        return SensorData;
    }

    private int[] getSensorStatus() {
        return SensorStatus;
    }

    public int[] getFirmwareStatus() {
        return FirmwareInfo;
    }

    private void bindServerService() {
        Log.i(TAG, "onCreate | IService.class.getName() = " + MotionControl.class.getName());
        Intent intent = new Intent("android.intent.action.MotionControl");
        //for android 5.0 and later, service intent must be explicit
        intent.setPackage("com.asus.robot.motionservice");
        bindService(intent, ServerConn, Context.BIND_AUTO_CREATE);
        mIsBound = true;

//        mBtnHello.setEnabled(true);

    }


    private void unbindServerService() {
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


    private final ResultCallback.Stub result = new ResultCallback.Stub() {
//        @Override
//        public void response(Person person) throws RemoteException {
//            Log.i(TAG, "response(Person person) = name: " + person.name + ", age: " + person.age);
//            Toast.makeText(MainActivity.this, person.gender, Toast.LENGTH_LONG).show();
//        }
//
//        @Override
//        public String success(String result) throws RemoteException {
//            Log.i(TAG, "success(String result): " + result);
//            return result;
//        }
//
//        @Override
//        public String failure(String error) throws RemoteException {
//            Log.i(TAG, "failure(String error): " + error);
//            return error;
//        }
    };


    private ICallBack.Stub mCallback = new ICallBack.Stub() {
        @Override
        public void outSensorStatus(String StatusMsg) throws RemoteException {
        }

    };


    // Rebind Client Service
    private View.OnClickListener btnBindOnclick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            bindServerService();
            Toast.makeText(ControlActivity3.this, "The server is bind!", Toast.LENGTH_SHORT).show();

        }
    };

    // Rebind Client Service
    private View.OnClickListener btnUnBindOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            unbindServerService();
            Toast.makeText(ControlActivity3.this, "The server is unbind!", Toast.LENGTH_SHORT).show();
        }
    };


    // RemoteCtrlNeck
    private View.OnClickListener btnFaceUpOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            if (VelPitch < maxPitchVel)
                VelPitch += stepPitchVel;
            else
                VelPitch = 0;

            try {
                if (mControlInterface.ctrlNeckVel(VelYaw, VelPitch) > 0) {
                    Log.i(TAG, String.format("(VelYaw, VelPitch) = (%.3f, %.3f)", Math.toDegrees(VelYaw), Math.toDegrees(VelPitch)));
                    Toast.makeText(ControlActivity3.this, String.format("(VelYaw, VelPitch) = (%.3f, %.3f)", Math.toDegrees(VelYaw), Math.toDegrees(VelPitch)), Toast.LENGTH_SHORT).show();
                }
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnFaceDownOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            if (VelPitch > -maxPitchVel)    // max. velocity = 400 mm/sec
                VelPitch -= stepPitchVel;
            else
                VelPitch = 0;
            try {
                if (mControlInterface.ctrlNeckVel(VelYaw, VelPitch) > 0) {
                    Log.i(TAG, String.format("(VelYaw, VelPitch) = (%.3f, %.3f) (deg/sec)", Math.toDegrees(VelYaw), Math.toDegrees(VelPitch)));
                    Toast.makeText(ControlActivity3.this, String.format("(VelYaw, VelPitch) = (%.3f, %.3f) (deg/sec)", Math.toDegrees(VelYaw), Math.toDegrees(VelPitch)), Toast.LENGTH_SHORT).show();
                }
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnFaceLeftOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            if (VelYaw < maxYawVel)
                VelYaw += stepYawVel;
            else
                VelYaw = 0;
            try {
                if (mControlInterface.ctrlNeckVel(VelYaw, VelPitch) > 0) {
                    Log.i(TAG, String.format("(VelYaw, VelPitch) = (%.3f, %.3f)", Math.toDegrees(VelYaw), Math.toDegrees(VelPitch)));
                    Toast.makeText(ControlActivity3.this, String.format("(VelYaw, VelPitch) = (%.3f, %.3f)", Math.toDegrees(VelYaw), Math.toDegrees(VelPitch)), Toast.LENGTH_SHORT).show();
                }
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnFaceRightOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            if (VelYaw > -maxYawVel)
                VelYaw -= stepYawVel;
            else
                VelYaw = 0;
            try {
                if (mControlInterface.ctrlNeckVel(VelYaw, VelPitch) > 0) {
                    Log.i(TAG, String.format("(VelYaw, VelPitch) = (%.3f, %.3f)", Math.toDegrees(VelYaw), Math.toDegrees(VelPitch)));
                    Toast.makeText(ControlActivity3.this, String.format("(VelYaw, VelPitch) = (%.3f, %.3f)", Math.toDegrees(VelYaw), Math.toDegrees(VelPitch)), Toast.LENGTH_SHORT).show();
                }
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


    // remoteCtrlBase
    private final static int dirStop = 0, dirForward = 1, dirBackward = 2, dirTurnLeft = 3, dirTurnRight = 4, AvoidMode = 1;
    private View.OnClickListener btnChevronDoubleDownOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            try {
                if (mControlInterface.remoteCtrlBase(dirStop, AvoidMode) < 0) {
                    Log.i(TAG, "--remoteBaseCtrl-->Stop Failed!");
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
                if (mControlInterface.remoteCtrlBase(dirTurnLeft, AvoidMode) > 0) {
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

            try {
                mControlInterface.Stop(e_MotorNo.ReleaseBase, 0);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };


    private View.OnClickListener btnDockBackOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {

            final float ixA = SensorData[e_Sensor.Odometry_X];
            final float iyA = SensorData[e_Sensor.Odometry_Y];
            final float ithetaA = SensorData[e_Sensor.Odometry_Theta];
            final float ixB = Float.parseFloat(mEdt_Dock_xB.getText().toString()); // Float.parseFloat(mEditText.getText().toString()); // Float.parseFloat(mEdt_relZ.getText().toString());
            final float iyB = Float.parseFloat(mEdt_Dock_yB.getText().toString());
            final float ithetaB = (float) Math.toRadians(Float.parseFloat(mEdt_Dock_thetaB.getText().toString()));

            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        Log.i(TAG, String.format("goBackAwayStation from A(%.3f, %.3f, %.3f) to B(%.3f, %.3f, %.3f) (m, m, deg)", ixA, iyA, Math.toDegrees(ithetaA), ixB, iyB, Math.toDegrees(ithetaB)));
                        mControlInterface.goBackAwayStation(e_Docking.Mode_Back);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };


//    private View.OnClickListener btnHelloOnClick = new OnClickListener() {
//        @Override
//        public void onClick(View v) {
////            try {
//                String helloText = mControlInterface.greet("Rimon");
//                String niceText = mControlInterface.introduce(person, result);
//                Toast.makeText(MainActivity.this, helloText, Toast.LENGTH_SHORT).show();
//                Toast.makeText(MainActivity.this, niceText, Toast.LENGTH_SHORT).show();
//                Log.i(TAG, "helloButton: result = " + result + "helloText = " + helloText + ", niceText = " + niceText);
//
//            } catch (RemoteException e) {
//                Toast.makeText(MainActivity.this, "error", Toast.LENGTH_SHORT).show();
//            }
//        }
//    };



    private View.OnClickListener btnRelMoveToOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            final float iRelX = Float.parseFloat(mEdt_relX.getText().toString());
            final float iRelY = Float.parseFloat(mEdt_relY.getText().toString());
            final float iRelTheta = (float) Math.toRadians(Float.parseFloat(mEdt_relTheta.getText().toString()));
            final float iRelTime = Float.parseFloat(mEdt_relTime.getText().toString());
            Toast.makeText(ControlActivity3.this, String.format("relMoveTo(x, y, theta) = (%3.1f, %3.1f, %3.1f)", iRelX, iRelY, Math.toDegrees(iRelTheta)), Toast.LENGTH_LONG).show();
            new Thread(new Runnable() {
                @Override
                public void run() {
                    Log.i(TAG, String.format("before action"));
                    try {
                        mControlInterface.relMoveTo(iRelX, iRelY, iRelTheta, iRelTime, AvoidMode);
                        Log.i(TAG, String.format("relMoveTo(%3.1f, %3.1f, %3.1f, %3.1f)", iRelX, iRelY, Math.toDegrees(iRelTheta), iRelTime));
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                    Log.i(TAG, String.format("after action"));
                }
            }).start();
        }
    };

    // ++ Benjamin Tsai ++
    private View.OnClickListener btnSetBaseVelocity = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            final float velocityMax = Float.parseFloat(mEdtVelocityMax.getText().toString());

            Toast.makeText(ControlActivity3.this, String.format("setBaseVelocity(VelocityMax) = (%3.1f)", velocityMax), Toast.LENGTH_LONG).show();
            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        mControlInterface.setBaseVelocity(velocityMax);
                        Log.i(TAG, String.format("setBaseVelocity(%3.1f)", velocityMax));
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };


    private View.OnClickListener btnRandomResetOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            randomCount = 0;
        }
    };

    private View.OnClickListener btnRandomTestToOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            textViewX.setText(String.format("%.2f", (Math.random() - 0.5) * 2));
            textViewY.setText(String.format("%.2f", (Math.random() - 0.5) * 2));
            textViewTheta.setText(String.format("%.2f", (Math.random() - 0.5) * 360));
        }
    };

    private View.OnClickListener btnRandomRelMoveToToOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            final float iRelX, iRelY, iRelTheta;
            if (randomCount < 7) {
                iRelX = RandomArray[randomCount][0];
                iRelY = RandomArray[randomCount][1];
                iRelTheta = (float) Math.toRadians(RandomArray[randomCount][2]);
                randomCount++;
            } else {
                iRelX = Float.parseFloat(textViewX.getText().toString());
                iRelY = Float.parseFloat(textViewY.getText().toString());
                iRelTheta = (float) Math.toRadians(Float.parseFloat(textViewTheta.getText().toString()));
            }

            Toast.makeText(ControlActivity3.this, String.format("RandomRelMoveTo(x, y, theta) = (%3.1f, %3.1f, %3.1f)", iRelX, iRelY, Math.toDegrees(iRelTheta)), Toast.LENGTH_LONG).show();
            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        mControlInterface.relMoveTo(iRelX, iRelY, iRelTheta, 0, AvoidMode);
                        Log.i(TAG, String.format("relMoveTo(%3.1f, %3.1f, %3.1f)", iRelX, iRelY, Math.toDegrees(iRelTheta)));
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };

    private View.OnClickListener btnRelMoveToPolarOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            final float iRho = Float.parseFloat(mEdt_relRho.getText().toString());
            final float iAlpha = (float) Math.toRadians(Float.parseFloat(mEdt_relAlpha.getText().toString()));
            final float iBeta = (float) Math.toRadians(Float.parseFloat(mEdt_relBeta.getText().toString()));

            Toast.makeText(ControlActivity3.this, String.format("relMoveToPolar(rho, alpha, beta) = (%3.1f, %3.1f, %3.1f)", iRho, Math.toDegrees(iAlpha), Math.toDegrees(iBeta)), Toast.LENGTH_LONG).show();
            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        mControlInterface.relMoveToPolar(iRho, iAlpha, iBeta);
                        Log.i(TAG, String.format("relMoveToPolar(%3.1f, %3.2f, %3.2f)", iRho, iAlpha, iBeta));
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
            final int iSessionA = 99;
            final int iSubmapA = 99;
            final float ixA = Float.parseFloat(mEdt_xA.getText().toString());   // Integer.parseInt
            final float iyA = Float.parseFloat(mEdt_yA.getText().toString());
            final float ithetaA = (float) Math.toRadians(Float.parseFloat(mEdt_thetaA.getText().toString()));
            final int iSessionB = 99;
            final int iSubmapB = 99;
            final float ixB = Float.parseFloat(mEdt_xB.getText().toString());
            final float iyB = Float.parseFloat(mEdt_yB.getText().toString());
            final float ithetaB = (float) Math.toRadians(Float.parseFloat(mEdt_thetaB.getText().toString()));
            final boolean execute = true;
            Toast.makeText(ControlActivity3.this, String.format("Find path from (%3.1f m, %3.1f m, %3.1f deg) to (%3.1f m, %3.1f m, %3.1f deg)", ixA, iyA, Math.toDegrees(ithetaA), ixB, iyB, Math.toDegrees(ithetaB)), Toast.LENGTH_LONG).show();

            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        mControlInterface.goFromAToB(ixA, iyA, ithetaA, ixB, iyB, ithetaB);
                        Log.i(TAG, String.format("PathFinding from (%3.1f, %3.1f, %3.1f) to (%3.1f, %3.1f, %3.1f)", ixA, iyA, Math.toDegrees(ithetaA), ixB, iyB, Math.toDegrees(ithetaB)));
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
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
                        mControlInterface.ctrlNeckJoint(iYawAngle, iYawTime, iPitchAngle, iPitchTime);
                        Log.i(TAG, String.format("CtrlNeckJoint(Yaw, YawTime, Pitch, PitchTime) = (%3.1f, %3.1f, %3.1f, %3.1f)", Math.toDegrees(iYawAngle), iYawTime, Math.toDegrees(iPitchAngle), iPitchTime));
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };


    private View.OnClickListener mBtnCommandSendOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            final short iCmdID = (short) Integer.parseInt(mEdt_CmdID.getText().toString());
            final short iCmdSize = 10;
            final byte iCmdData0 = (byte) Integer.parseInt(mEdt_CmdData0.getText().toString());
            final byte iCmdData1 = (byte) Integer.parseInt(mEdt_CmdData1.getText().toString());
            final byte iCmdData2 = (byte) Integer.parseInt(mEdt_CmdData2.getText().toString());
            final byte iCmdData3 = (byte) Integer.parseInt(mEdt_CmdData3.getText().toString());
            final byte iCmdData4 = (byte) Integer.parseInt(mEdt_CmdData4.getText().toString());
            final byte iCmdData5 = (byte) Integer.parseInt(mEdt_CmdData5.getText().toString());
            final byte iCmdData6 = (byte) Integer.parseInt(mEdt_CmdData6.getText().toString());
            final byte iCmdData7 = (byte) Integer.parseInt(mEdt_CmdData7.getText().toString());
            final byte iCmdData8 = (byte) Integer.parseInt(mEdt_CmdData8.getText().toString());
            final byte iCmdData9 = (byte) Integer.parseInt(mEdt_CmdData9.getText().toString());

            final byte[] iCmdData = {iCmdData0, iCmdData1, iCmdData2, iCmdData3, iCmdData4, iCmdData5, iCmdData6, iCmdData7, iCmdData8, iCmdData9};
            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        mControlInterface.directSend(iCmdID, iCmdSize, iCmdData);
                        Log.i(TAG, String.format("sendCommand %d, %d, %d %d %d %d %d %d", iCmdID, iCmdSize, iCmdData[0], iCmdData[1], iCmdData[2], iCmdData[3], iCmdData[4], iCmdData[5]));
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };


    // User Tracking
    private View.OnClickListener btnTrackOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            final int cycle = 10;   // How many cycles
            final float sampleTime = 0.1f;  // Assume the command is updated by vision team every 100 msec
            new Thread(new Runnable() {
                @Override
                public void run() {
                    final float cvYawAngle = (float) Math.toRadians(Float.parseFloat(mEdtYawAngleTrk.getText().toString()));
                    final float cvPitchAngle = (float) Math.toRadians(Float.parseFloat(mEdtPitchAngleTrk.getText().toString()));
                    try {
                        mControlInterface.trackUser(cvYawAngle, cvPitchAngle);
                        Log.i(TAG, String.format("btnTrackUserOnClick(cvYawAngle, cvPitchAngle) = %3.1f, %3.1f", Math.toDegrees(cvYawAngle), Math.toDegrees(cvPitchAngle)));
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }

//                    Log.i(TAG, "before for loop");
//                    for (int iTimeStamp = 0 ; iTimeStamp< (int)(cycle*(Frequency/sampleTime)) ; iTimeStamp++) {
//                        if (BaseStopFlag || NeckStopFlag) {
//                            BaseStopFlag = NeckStopFlag = false;
//                            break;
//                        } else {
//                            final float cvYawAngle = Float.parseFloat(mEdtYawAngleTrk.getText().toString());
//                            final float cvPitchAngle = Float.parseFloat(mEdtPitchAngleTrk.getText().toString());
////                            float cvYawAngle = (float) (AmpYaw * Math.sin( iTimeStamp*sampleTime/Frequency * 2*Math.PI));
////                            float cvPitchAngle = (float) (AmpPitch * Math.sin( iTimeStamp*sampleTime/Frequency * 2*Math.PI + PhaseDiff/(2*Math.PI)));
//                            try {
//                                mControlInterface.trackUser(cvYawAngle, cvPitchAngle);
//                            } catch (RemoteException e) {
//                                e.printStackTrace();
//                            }
//
//                            Log.i(TAG, String.format("Track User -> Send command time"));
//                            try {
//                                Thread.sleep((int) (sampleTime*1000) );
//                            } catch (InterruptedException e) {
//                                e.printStackTrace();
//                            }
//                        }
//                    }
                }
            }).start();
        }
    };


    private View.OnClickListener btnFollowOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {

            final int cycle = 10;   // How many cycles
            final float sampleTime = 0.1f;  // Assume the command is updated by vision team every 100 msec
            new Thread(new Runnable() {
                @Override
                public void run() {
                    final float cvYawAngle = (float) Math.toRadians(Float.parseFloat(mEdtYawAngleFlw.getText().toString()));
                    final float cvPitchAngle = (float) Math.toRadians(Float.parseFloat(mEdtPitchFlwAngleFlw.getText().toString()));
                    final float cvRadius = Float.parseFloat(mEdtRadiusFlw.getText().toString());

                    try {
                        mControlInterface.followUser(cvYawAngle, cvPitchAngle, cvRadius, true);
                        Log.i(TAG, String.format("btnFollowUserOnClick(cvYawAngle, cvPitchAngle, cvRadius) = %3.1f, %3.1f, %3.1f", Math.toDegrees(cvYawAngle), Math.toDegrees(cvPitchAngle), cvRadius));
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }

//                    for (int iTimeStamp = 0 ; iTimeStamp< (int)(cycle*(Frequency/sampleTime)) ; iTimeStamp++) {
//
//                        if (BaseStopFlag || NeckStopFlag) {
//                            BaseStopFlag = NeckStopFlag = false;
//
//                            break;
//                        } else {

//                            final float cvYawAngle = Float.parseFloat(mEdtYawAngleFlw.getText().toString());
//                            final float cvPitchAngle = Float.parseFloat(mEdtPitchFlwAngleFlw.getText().toString());
//                            final float cvRadius = Float.parseFloat(mEdtRadiusFlw.getText().toString());
//                            float cvYawAngle = (float) (AmpYaw * Math.sin( iTimeStamp*sampleTime/Frequency * 2*Math.PI));
//                            float cvPitchAngle = (float) (AmpPitch * Math.sin( iTimeStamp*sampleTime/Frequency * 2*Math.PI + PhaseDiff/(2*Math.PI)));
//                            float cvRadius = (float) (AmpRadius * Math.sin( iTimeStamp*sampleTime/(Frequency*0.5f) * 2*Math.PI));
////
//                            try {
//                                mControlInterface.followUser(cvYawAngle, cvPitchAngle, cvRadius);
//                            } catch (RemoteException e) {
//                                e.printStackTrace();
//                            }
//
//                            try {
//                                Thread.sleep((int) (sampleTime*1000) );
//                            } catch (InterruptedException e) {
//                                e.printStackTrace();
//                            }
//                        }
//                    }
                }
            }).start();
        }
    };


    // Auto Framing
    private View.OnClickListener btnAutoFrameOnClick = new View.OnClickListener() {
        @Override
        public void onClick(View v) {
            final float iRelX = Float.parseFloat(mEdt_AF_X.getText().toString());
            final float iRelY = Float.parseFloat(mEdt_AF_Y.getText().toString());
            final float iRelTheta = (float) Math.toRadians(Float.parseFloat(mEdt_AF_Theta.getText().toString()));

            Toast.makeText(ControlActivity3.this, String.format("AutoFrame(x, y, theta) = (%3.1f, %3.1f, %3.1f)", iRelX, iRelY, iRelTheta), Toast.LENGTH_LONG).show();
            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        int rtnAutoFrame = mControlInterface.relMoveTo(iRelX, iRelY, iRelTheta, 0, AvoidMode);
                        Log.i(TAG, String.format("AutoFrame(%f, %f, %f)", iRelX, iRelY, Math.toDegrees(iRelTheta)));
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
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

    private View.OnClickListener btnTrajectory = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            final int Num = Integer.parseInt(mEdtTrajectory.getText().toString());

            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        mControlInterface.TrajectoryPlanning(Num);
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }

            }).start();
        }
    };

    private View.OnClickListener btnSetParaOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {

            final int CmdID = Integer.parseInt(mEdtSetParaID.getText().toString());
            final float[] CmdData = {Float.parseFloat(mEdtSetParaData0.getText().toString()),
                    Float.parseFloat(mEdtSetParaData1.getText().toString()),
                    Float.parseFloat(mEdtSetParaData2.getText().toString()),
                    Float.parseFloat(mEdtSetParaData3.getText().toString()),
                    Float.parseFloat(mEdtSetParaData4.getText().toString()),
                    Float.parseFloat(mEdtSetParaData5.getText().toString()),
                    Float.parseFloat(mEdtSetParaData6.getText().toString()),
                    Float.parseFloat(mEdtSetParaData7.getText().toString())};
            try {
                Log.i(TAG, String.format("setParameter %d, %3.2f, %3.2f, %3.2f, %3.2f, %3.2f", CmdID, CmdData[0], CmdData[1], CmdData[2], CmdData[3], CmdData[4]));
                if (CmdID == 17) {
                    float[] temp;
                    if (CmdData[0] < 2) {
                        temp = new float[]{(float) Math.toRadians(CmdData[2]), (float) Math.toRadians(CmdData[3])};
                    } else {
                        temp = new float[]{CmdData[2], CmdData[3]};
                    }
                    mControlInterface.setMotorParameter(CmdID, (int) CmdData[0], (int) CmdData[1], temp);
                } else if (CmdID == 26) {
                    float[] temp;
                    temp = new float[]{CmdData[2], CmdData[3], (float) Math.toRadians(CmdData[4])};
                    mControlInterface.setMotorParameter(CmdID, (int) CmdData[0], (int) CmdData[1], temp);
                } else {
                    mControlInterface.setParameters(CmdID, CmdData);
                }
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnTaskSpaceOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {

            float PosX = Float.parseFloat(mEdtPosX.getText().toString());
            float PosY = Float.parseFloat(mEdtPosY.getText().toString());
            float Time = Float.parseFloat(mEdtTime.getText().toString());
            try {
                Log.i(TAG, String.format("TaskSpace: %3.1f, %3.1f, %3.1f", PosX, PosY, Time * 1000));
                mControlInterface.smoothInTask(PosX, PosY, Time);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };
    private View.OnClickListener btnVersionOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {

            try {
                final String VersionNO = mControlInterface.getVersionNO();
                Toast.makeText(ControlActivity3.this, VersionNO, Toast.LENGTH_SHORT).show();
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private View.OnClickListener btnMETestCW = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {
                    short Status = 0;
                    do {
                        switch (Status) {
                            case 0:
                                try {
                                    mControlInterface.relMoveTo(1.5f, 0, 0, 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = 1;
                                break;
                            case 1:
                                try {
                                    mControlInterface.relMoveTo(0, 0, (float) Math.toRadians(-90), 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = 2;
                                break;
                            case 2:
                                try {
                                    mControlInterface.relMoveTo(1.5f, 0, 0, 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = 3;
                                break;
                            case 3:
                                try {
                                    mControlInterface.relMoveTo(0, 0, (float) Math.toRadians(-90), 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = 4;
                                break;
                            case 4:
                                try {
                                    mControlInterface.relMoveTo(1.5f, 0, 0, 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = 5;
                                break;
                            case 5:
                                try {
                                    mControlInterface.relMoveTo(0, 0, (float) Math.toRadians(-90), 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = 6;
                                break;
                            case 6:
                                try {
                                    mControlInterface.relMoveTo(1.5f, 0, 0, 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = -1;
                                break;
                        }
                    } while (Status > 0);
                }
            }).start();
        }
    };

    private View.OnClickListener btnMETestCCW = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {
                    short Status = 0;
                    do {
                        switch (Status) {
                            case 0:
                                try {
                                    mControlInterface.relMoveTo(1.5f, 0, 0, 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = 1;
                                break;
                            case 1:
                                try {
                                    mControlInterface.relMoveTo(0, 0, (float) Math.toRadians(90), 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = 2;
                                break;
                            case 2:
                                try {
                                    mControlInterface.relMoveTo(1.5f, 0, 0, 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = 3;
                                break;
                            case 3:
                                try {
                                    mControlInterface.relMoveTo(0, 0, (float) Math.toRadians(90), 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = 4;
                                break;
                            case 4:
                                try {
                                    mControlInterface.relMoveTo(1.5f, 0, 0, 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = 5;
                                break;
                            case 5:
                                try {
                                    mControlInterface.relMoveTo(0, 0, (float) Math.toRadians(90), 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = 6;
                                break;
                            case 6:
                                try {
                                    mControlInterface.relMoveTo(1.5f, 0, 0, 0, AvoidMode);
                                    Thread.sleep(1500);
                                } catch (RemoteException e) {
                                    e.printStackTrace();
                                } catch (InterruptedException e) {
                                    e.printStackTrace();
                                }
                                Status = -1;
                                break;
                        }
                    } while (Status > 0);
                }
            }).start();
        }
    };


    private View.OnClickListener btnResetPara = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            float[] targetPose;
            int CmdID = 17;
            int[] Array_Type = {e_MotorNo.Wheel_R, e_MotorNo.Wheel_L, e_MotorNo.NeckPitch, e_MotorNo.NeckYaw};
            float[] Array_Vel = {0.5f, 0.5f, (float) Math.toRadians(800), (float) Math.toRadians(400)};  // {wheelRight, wheelLeft, pitch, yaw}
            float[] Array_Acc = {0.5f, 0.5f, (float) Math.toRadians(500), (float) Math.toRadians(120)};  // {wheelRight, wheelLeft, pitch, yaw}
            for (int i = 0; i < 2; i++) {
                for (int j = 0; j < 4; j++) {
                    if (i == 0) {
                        targetPose = new float[]{Array_Vel[j], Array_Vel[j]};
                        try {
                            mControlInterface.setMotorParameter(CmdID, Array_Type[j], i, targetPose);
                            Log.i(TAG, String.format("ResetMCUPara_Vel: %d, %d, %d, %3.1f, %3.1f", CmdID, Array_Type[j], i, Array_Vel[j], Array_Vel[j]));
                            Thread.sleep(100);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        } catch (InterruptedException e) {
                            e.printStackTrace();
                        }
                    } else {
                        targetPose = new float[]{Array_Acc[j], Array_Acc[j]};
                        try {
                            mControlInterface.setMotorParameter(CmdID, Array_Type[j], i + 1, targetPose);
                            Log.i(TAG, String.format("ResetMCUPara_Acc: %d, %d, %d, %3.1f, %3.1f", CmdID, Array_Type[j], i + 1, Array_Acc[j], Array_Acc[j]));
                            Thread.sleep(100);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        } catch (InterruptedException e) {
                            e.printStackTrace();
                        }
                    }
                }
            }
        }
    };


    private View.OnClickListener btnAvoidModeOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            final int Mode = Integer.parseInt(mEdt_avoidMode.getText().toString());
            try {
                mControlInterface.setAvoidanceMode(Mode);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };


    private View.OnClickListener btnComputexOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
//            Log.i(TAG, "Load route from the ComputexRoute file.");
//            final int [][] TargetPoseArray = mComputex.loadFile();
//            final int [][] abc = mComputexTest.loadFile();
//            Log.i(TAG, "After Load route from the ComputexRoute file.");

            final float[][] TargetPoseArray = {    // Mode: 0 is relMoveTo, 1 is goFromAToB, 2 is BasePosCtrl, 3 is multiSegment
                    {0, 8.5f, 0, 70, 0},     // (index, x, y, theta, Interval)
                    {0, 0.0f, 2.3f, 0, 0},     // Note that interval is only used for BasePosCtrl
                    {0, 0.0f, 3.9f, 0, 0},
                    {3, -2.3f, -3.9f, 0, 0},
                    {3, -1.3f, -4.9f, 0, 0},
                    {3, -0.3f, -3.9f, 0, 0},
                    {3, -1.11f, -2.7f, -90, 0},
                    {3, -1.22f, -2.77f, -90, 0},
                    {3, -1.3f, -2.9f, -90, 0},
                    {2, 0, 1, 0, 3}
            };

            final short ComputexStart = (short) Integer.parseInt(mEdt_ComputexStart.getText().toString());
            final short ComputexVolume = (short) Integer.parseInt(mEdt_ComputexVlume.getText().toString());
            final int MultiSegRow = 4;                  // 4 segments
            final int MultiSegSize = MultiSegRow * 3;     // (x, y, theta)
            final float[] TargetPose1DArray = new float[MultiSegSize];   // Assume the

            new Thread(new Runnable() {
                @Override
                public void run() {
                    short index = ComputexStart;
                    do {
                        Log.i(TAG, String.format("(Volume, index, x, y, theta) = (%d, %d, %.3f, %.3f, %.3f deg)", ComputexVolume, index, TargetPoseArray[index][1], TargetPoseArray[index][2], TargetPoseArray[index][3]));
                        try {   // Mode: 0 is relMoveTo, 1 is goFromAToB, 2 is BasePosCtrl, 3 is multiSegment
                            if (TargetPoseArray[index][0] == 1) {               // goToB
                                // mControlInterface.goToB(TargetPoseArray[index][1], TargetPoseArray[index][2], (float) Math.toRadians(TargetPoseArray[index][3]));
                                index++;
                            } else if (TargetPoseArray[index][0] == 2) {    // BasePosCtrl
                                mControlInterface.relMoveTo(TargetPoseArray[index][1], TargetPoseArray[index][2], (float) Math.toRadians(TargetPoseArray[index][3]), TargetPoseArray[index][4] / 1000, AvoidMode);
                                index++;
                            } else if (TargetPoseArray[index][0] == 3) {     // multisegment
                                for (int i = 0; i < MultiSegRow; i++) {
                                    TargetPose1DArray[i * 3] = TargetPoseArray[index][1];   // x
                                    TargetPose1DArray[i * 3 + 1] = TargetPoseArray[index][2];   // y
                                    TargetPose1DArray[i * 3 + 2] = (float) Math.toRadians(TargetPoseArray[index][3]);   // theta
                                    index++;
                                }
                                mControlInterface.MultiSegments(TargetPose1DArray);
                            } else { // ( TargetPoseArray[index][0]==0 )  // relMoveTo
                                mControlInterface.relMoveTo(TargetPoseArray[index][1], TargetPoseArray[index][2], (float) Math.toRadians(TargetPoseArray[index][3]), 0, AvoidMode);
                                index++;
                            }
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                        // Log.i(TAG, String.format("(index, (ComputexStart+ComputexVolume)) = (%d, %d)", index, (ComputexStart+ComputexVolume)));
                    } while (index < (ComputexStart + ComputexVolume));
                }
            }).start();
        }
    };

    private View.OnClickListener btnSetOdometryOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            final float OdometryX = Float.parseFloat(mEdt_Odometry_X.getText().toString());
            final float OdometryY = Float.parseFloat(mEdt_Odometry_Y.getText().toString());
            final float OdometryTheta = Float.parseFloat(mEdt_Odometry_Theta.getText().toString());

            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        mControlInterface.resetOdometry(OdometryX, OdometryY, (float) Math.toRadians(OdometryTheta));
                        Log.i(TAG, String.format("SetOdometry(%.3f, %.3f, %.3f) in (m, m, deg)", OdometryX, OdometryY, OdometryTheta));
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };

    private View.OnClickListener btnSetTaskSpaceOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            final float Vel = Float.parseFloat(mEdt_TaskVel.getText().toString());
            final float Omega = Float.parseFloat(mEdt_TaskOmega.getText().toString());
            final float Time = Float.parseFloat(mEdt_TaskTime.getText().toString());

            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        mControlInterface.setTaskSpaceVel(Vel, (float) Math.toRadians(Omega), Time);
                        Log.i(TAG, String.format("setTaskSpaceVel(%.3f, %.3f, %.3f) in (m/s, deg/s, s)", Vel, Omega, Time));
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };

    private View.OnClickListener btnMoveInPreciseWayOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            final float absX = Float.parseFloat(mEdt_absX.getText().toString());
            final float absY = Float.parseFloat(mEdt_absY.getText().toString());
            final float absTheta = Float.parseFloat(mEdt_absTheta.getText().toString());
            final float absTime = Float.parseFloat(mEdt_absTime.getText().toString());
            new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        mControlInterface.absMoveTo(absX, absY, (float) Math.toRadians(absTheta), absTime, 0);
                        Log.i(TAG, String.format("moveInPreciseWay(%.2f, %.2f, %.2f, %.2f) in (m, m, degree, s)", absX, absY, absTheta, absTime));
                    } catch (RemoteException e) {
                        e.printStackTrace();
                    }
                }
            }).start();
        }
    };

    private View.OnClickListener btnPrecise30OnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {
                    int count = 0;
                    final float Time = Float.parseFloat(mEdt_absTime.getText().toString());
                    float absTheta = 30;
                    while (count < 4) {
                        Log.i(TAG, String.format("count_cycle: %d", count));
                        while (absTheta < ((count + 1) * 360 + 1)) {
                            try {
                                Log.i(TAG, String.format("moveInPreciseWay(%d, %d, %.2f, %d) in (m, m, degree, ms)", 0, 0, absTheta, (short) Time * 1000));
                                mControlInterface.absMoveTo(0, 0, (float) Math.toRadians(absTheta), Time, 0);
                            } catch (RemoteException e) {
                                e.printStackTrace();
                            }
                            absTheta += 30;
                        }
                        count++;
                    }
                }
            }).start();
        }
    };

    private View.OnClickListener btnRelMovetTo30OnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {
                    int count_deg = 0, count_cycle = 0;
                    while (count_cycle < 4) {
                        float relTheta = 30;
                        count_deg = 0;
                        Log.i(TAG, String.format("count_cycle: %d", count_cycle));
                        while (count_deg < 12) {
                            try {
                                Log.i(TAG, String.format("before action"));
                                Log.i(TAG, String.format("relMoveTo30(%d, %d, %.2f) in (m, m, degree)", 0, 0, relTheta));
                                mControlInterface.relMoveTo(0, 0, (float) Math.toRadians(relTheta), 0, AvoidMode);
                                Log.i(TAG, String.format("after action"));
                            } catch (RemoteException e) {
                                e.printStackTrace();
                            }
                            count_deg++;
                        }
                        count_cycle++;
                    }
                }
            }).start();
        }
    };

    private View.OnClickListener btnRelhexagonOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {
                    float theta = (float) Math.toRadians(60);
                    float r = 1;
                    long timeStamp0 = 0;
                    double[][] ActionArray = new double[][]{{r * Math.cos(theta), r * Math.sin(theta), 0}, {r, 0, -theta}, {r, 0, -theta},
                            {r, 0, -theta}, {r, 0, -theta}, {r, 0, -2 * theta}};
                    int index = 0;
                    while (index < 6) {
                        try {
                            Log.i(TAG, String.format("The point of the hexagon: %d", index));
                            Log.i(TAG, String.format("Relhexagon (%.2f, %.2f, %.2f)", ActionArray[index][0], ActionArray[index][1], Math.toDegrees(ActionArray[index][2])));
                            mControlInterface.relMoveTo((float) ActionArray[index][0], (float) ActionArray[index][1], (float) ActionArray[index][2], 0, AvoidMode);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                        index++;
                        timeStamp0 = System.currentTimeMillis();
                        while (System.currentTimeMillis() - timeStamp0 < 1000) {
                        }
                    }
                }
            }).start();
        }
    };

    private View.OnClickListener btnPrecisehexagonOnClick = new View.OnClickListener() {

        @Override
        public void onClick(View v) {
            new Thread(new Runnable() {
                @Override
                public void run() {
                    final float Time = Float.parseFloat(mEdt_absTime.getText().toString());
                    float wait = 1;
                    long timeStamp0 = 0;
                    float theta = (float) Math.toRadians(60);
                    float r = 1;
                    double[][] ActionArray = new double[][]{{r * Math.cos(theta), r * Math.sin(theta), 0}, {r * (1 + Math.cos(theta)), r * Math.sin(theta), -theta}, {r * (1 + 2 * Math.cos(theta)), 0, -2 * theta},
                            {r * (1 + Math.cos(theta)), -r * Math.sin(theta), -3 * theta}, {r * Math.cos(theta), -r * Math.sin(theta), 2 * theta}, {0, 0, 0}};
                    int index = 0;
                    while (index < 6) {
                        try {
                            Log.i(TAG, String.format("The point of the hexagon: %d", index));
                            Log.i(TAG, String.format("Precisehexagon (%.2f, %.2f, %.2f, %d)", ActionArray[index][0], ActionArray[index][1], Math.toDegrees(ActionArray[index][2]), (short) Time * 1000));
                            mControlInterface.absMoveTo((float) ActionArray[index][0], (float) ActionArray[index][1], (float) ActionArray[index][2], Time, 0);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                        index++;
                        timeStamp0 = System.currentTimeMillis();
                        while (System.currentTimeMillis() - timeStamp0 < 1000) {
                        }
                    }
                }
            }).start();
        }
    };

    private Button mBtnBind, mBtnUnBind, mBtnHello, mBtnCanStop, mBtnVersion, mBtnBasePosCtrl, mBtnMETestCW, mBtnMETestCCW, mBtnResetPara;
    //Command Package Input
    private ImageButton mBtnFaceLeft, mBtnFaceRight, mBtnFaceUp, mBtnFaceDown;
    private ImageButton mBtnArrowLeft, mBtnArrowRight, mBtnArrowUp, mBtnArrowDown, mBtnChevronDoubleDown, mBtnNeckStop, mBtnBaseStop, mBtnReleaseNeck, mBtnReleaseBase;
    private Button mBtnRelMoveTo, mBtnRelMoveToPolar, mBtnNeck, mBtnTrack, mBtnAutoFrame, mBtnFollow, mBtnSpecificAction, mBtnTrajectory;
    // ++ Benjamin Tsai ++
    private Button mBtnSetBaseVelocity;
    private EditText mEdtVelocityMax;

    private TextView mCallbackText, textViewX, textViewY, textViewTheta;
    private EditText mEdt_relX, mEdt_relY, mEdt_relTheta, mEdt_relTime, mEdt_relRho, mEdt_relAlpha, mEdt_relBeta, mEdtYawAngle, mEdtYawTime, mEdtPitchAngle, mEdtPitchTime, mEdtSpecificAction, mEdtTrajectory;
    private EditText mEdt_xA, mEdt_yA, mEdt_thetaA, mEdt_xB, mEdt_yB, mEdt_thetaB, mEdt_AF_X, mEdt_AF_Y, mEdt_AF_Theta, mEdtYawAngleTrk, mEdtPitchAngleTrk, mEdtYawAngleFlw, mEdtPitchFlwAngleFlw, mEdtRadiusFlw;

    private ImageButton mBtnPathFinding, mBtnGoToB;
    private EditText mEdt_CmdID, mEdt_CmdData0, mEdt_CmdData1, mEdt_CmdData2, mEdt_CmdData3, mEdt_CmdData4, mEdt_CmdData5, mEdt_CmdData6, mEdt_CmdData7, mEdt_CmdData8, mEdt_CmdData9, mEdtStopTime;
    private Button mBtnCommandSend, mBtnRelMoveTo30, mBtnPrecise30, mBtnRelhexagon, mBtnPrecisehexagon;
    private EditText mEdtBasePosCtrlX, mEdtBasePosCtrlY, mEdtBasePosCtrlTheta, mEdtBasePosCtrlTime, mEdtChargingStatus;
    private EditText mEdtSetParaID, mEdtSetParaData0, mEdtSetParaData1, mEdtSetParaData2, mEdtSetParaData3, mEdtSetParaData4, mEdtSetParaData5, mEdtSetParaData6, mEdtSetParaData7, mEdtPosX, mEdtPosY, mEdtTime, mEdtBaseSpecificAction;
    private Button mBtnSetPara, mBtnTask, mBtnRandomTest, mBtnRandomRelMoveTo, mBtnRandomReset;
    private ProgressBar mProgressBar_SonarLeft, mProgressBar_SonarFL, mProgressBar_SonarFC, mProgressBar_SonarFR, mProgressBar_SonarRight;
    private Button mBtnAvoidMode, mBtnMovePrecise;
    private EditText mEdt_avoidMode, mEdt_absX, mEdt_absY, mEdt_absTheta, mEdt_absTime;

    private EditText mEdt_ComputexStart, mEdt_ComputexVlume;
    private ImageButton mBtnComputex, mBtnComputexRemote;

    private EditText mEdt_Odometry_X, mEdt_Odometry_Y, mEdt_Odometry_Theta, mEdt_TaskVel, mEdt_TaskOmega, mEdt_TaskTime;
    private Button mBtnSetOdometry, mBtnSetTaspSpace;

    // Docking
    private EditText mEdt_Dock_xB, mEdt_Dock_yB, mEdt_Dock_thetaB;
    private ImageButton mBtnDockBack;


    private void findViews() {
        mBtnBind = (Button) findViewById(R.id.btnBind);
        mBtnUnBind = (Button) findViewById(R.id.btnUnbind);
        mCallbackText = (TextView) findViewById(R.id.callback);

        // RemoteCtrlNeck
        mBtnFaceUp = (ImageButton) findViewById(R.id.btnFaceUp);
        mBtnFaceDown = (ImageButton) findViewById(R.id.btnFaceDown);
        mBtnFaceLeft = (ImageButton) findViewById(R.id.btnFaceLeft);
        mBtnFaceRight = (ImageButton) findViewById(R.id.btnFaceRight);

        // RemoteCtrlBase
        mBtnArrowLeft = (ImageButton) this.findViewById(R.id.btnArrowLeft);
        mBtnArrowRight = (ImageButton) this.findViewById(R.id.btnArrowRight);
        mBtnArrowUp = (ImageButton) this.findViewById(R.id.btnArrowUp);
        mBtnArrowDown = (ImageButton) this.findViewById(R.id.btnArrowDown);
        mBtnChevronDoubleDown = (ImageButton) this.findViewById(R.id.btnChevronDoubleDown);
        mBtnReleaseNeck = (ImageButton) this.findViewById(R.id.btnDockingStart);
        mBtnReleaseBase = (ImageButton) this.findViewById(R.id.btnDockingStop);

        mBtnNeckStop = (ImageButton) findViewById(R.id.btnNeckStop);
        mBtnBaseStop = (ImageButton) findViewById(R.id.btnBaseStop);
        mEdtStopTime = (EditText) this.findViewById(R.id.edt_stopTime);

        // relMoveTo
        mEdt_relX = (EditText) this.findViewById(R.id.edt_relX);
        mEdt_relY = (EditText) this.findViewById(R.id.edt_relY);
        mEdt_relTheta = (EditText) this.findViewById(R.id.edt_relTheta);
        mEdt_relTime = (EditText) this.findViewById(R.id.edt_relTime);
        mBtnRelMoveTo = (Button) findViewById(R.id.btnRelMoveTo);

        // ++ Benjamin Tsai ++
        mBtnSetBaseVelocity = (Button) findViewById(R.id.btnSetBaseVelocity);
        mEdtVelocityMax = (EditText) this.findViewById(R.id.edt_VelocityMax);

        // relMoveToPolar
        mEdt_relRho = (EditText) this.findViewById(R.id.edt_rho);
        mEdt_relAlpha = (EditText) this.findViewById(R.id.edt_alpha);
        mEdt_relBeta = (EditText) this.findViewById(R.id.edt_beta);
        mBtnRelMoveToPolar = (Button) this.findViewById(R.id.btnRelMoveToPolar);


        // A* Path-finding
        mEdt_xA = (EditText) this.findViewById(R.id.edt_xA);
        mEdt_yA = (EditText) this.findViewById(R.id.edt_yA);
        mEdt_thetaA = (EditText) this.findViewById(R.id.edt_thetaA);
        mEdt_xB = (EditText) this.findViewById(R.id.edt_xB);
        mEdt_yB = (EditText) this.findViewById(R.id.edt_yB);
        mEdt_thetaB = (EditText) this.findViewById(R.id.edt_thetaB);
        mBtnPathFinding = (ImageButton) this.findViewById(R.id.btnPathFinding);

        // Neck control joint
        mEdtYawAngle = (EditText) this.findViewById(R.id.edtYawAngle);
        mEdtYawTime = (EditText) this.findViewById(R.id.edtYawTime);
        mEdtPitchAngle = (EditText) this.findViewById(R.id.edtPitchAngle);
        mEdtPitchTime = (EditText) this.findViewById(R.id.edtPitchTime);
        mBtnNeck = (Button) this.findViewById(R.id.btnNeck);

        // Send Command
        mEdt_CmdID = (EditText) this.findViewById(R.id.edt_CmdID);
        mEdt_CmdData0 = (EditText) this.findViewById(R.id.edt_CmdData0);
        mEdt_CmdData1 = (EditText) this.findViewById(R.id.edt_CmdData1);
        mEdt_CmdData2 = (EditText) this.findViewById(R.id.edt_CmdData2);
        mEdt_CmdData3 = (EditText) this.findViewById(R.id.edt_CmdData3);
        mEdt_CmdData4 = (EditText) this.findViewById(R.id.edt_CmdData4);
        mEdt_CmdData5 = (EditText) this.findViewById(R.id.edt_CmdData5);
        mEdt_CmdData6 = (EditText) this.findViewById(R.id.edt_CmdData6);
        mEdt_CmdData7 = (EditText) this.findViewById(R.id.edt_CmdData7);
        mEdt_CmdData8 = (EditText) this.findViewById(R.id.edt_CmdData8);
        mEdt_CmdData9 = (EditText) this.findViewById(R.id.edt_CmdData9);
        mBtnCommandSend = (Button) this.findViewById(R.id.CB_Send);

        // User Tracking
        mBtnTrack = (Button) this.findViewById(R.id.btnTrack);
        mEdtYawAngleTrk = (EditText) this.findViewById(R.id.edtYawAngleTrk);
        mEdtPitchAngleTrk = (EditText) this.findViewById(R.id.edtPitchAngleTrk);
        // User Following
        mBtnFollow = (Button) this.findViewById(R.id.btnFollow);
        mEdtYawAngleFlw = (EditText) this.findViewById(R.id.edtYawAngleFlw);
        mEdtPitchFlwAngleFlw = (EditText) this.findViewById(R.id.edtPitchAngleFlw);
        mEdtRadiusFlw = (EditText) this.findViewById(R.id.edtRadiusFlw);
        // Auto Framing
        mEdt_AF_X = (EditText) findViewById(R.id.edt_AF_X);
        mEdt_AF_Y = (EditText) findViewById(R.id.edt_AF_Y);
        mEdt_AF_Theta = (EditText) findViewById(R.id.edt_AF_Theta);
        mBtnAutoFrame = (Button) findViewById(R.id.btnAutoFraming);

        // Specific Action
        mBtnSpecificAction = (Button) this.findViewById(R.id.btnSpecificAction);
        mBtnCanStop = (Button) this.findViewById(R.id.btnCanStop);
        mEdtSpecificAction = (EditText) this.findViewById(R.id.edtSpecificItemNo);
        mEdtChargingStatus = (EditText) this.findViewById(R.id.edtChargingStatus);
        mEdtBaseSpecificAction = (EditText) this.findViewById(R.id.edtBaseSpecificItemNo);

        // Trajectory Planing
        mBtnTrajectory = (Button) this.findViewById(R.id.btnTrajectory);
        mEdtTrajectory = (EditText) this.findViewById(R.id.edt_Num);

        // Set Parameters
        mEdtSetParaID = (EditText) this.findViewById(R.id.edt_setParaID);
        mEdtSetParaData0 = (EditText) this.findViewById(R.id.edt_setParaData0);
        mEdtSetParaData1 = (EditText) this.findViewById(R.id.edt_setParaData1);
        mEdtSetParaData2 = (EditText) this.findViewById(R.id.edt_setParaData2);
        mEdtSetParaData3 = (EditText) this.findViewById(R.id.edt_setParaData3);
        mEdtSetParaData4 = (EditText) this.findViewById(R.id.edt_setParaData4);
        mEdtSetParaData5 = (EditText) this.findViewById(R.id.edt_setParaData5);
        mEdtSetParaData6 = (EditText) this.findViewById(R.id.edt_setParaData6);
        mEdtSetParaData7 = (EditText) this.findViewById(R.id.edt_setParaData7);
        mBtnSetPara = (Button) this.findViewById(R.id.btnSetPara);

        // Task space
        mBtnTask = (Button) this.findViewById(R.id.btnTask);
        mEdtPosX = (EditText) this.findViewById(R.id.edt_PosX);
        mEdtPosY = (EditText) this.findViewById(R.id.edt_PosY);
        mEdtTime = (EditText) this.findViewById(R.id.edt_Time);

        // Version number
        mBtnVersion = (Button) this.findViewById(R.id.btnVersion);

        // Random relMoveTo
        mBtnRandomRelMoveTo = (Button) findViewById(R.id.btnRandomRelMoveTo);
        mBtnRandomReset = (Button) findViewById(R.id.btnRandomReset);
        mBtnRandomTest = (Button) findViewById(R.id.btnRandomTest);
        textViewX = (TextView) findViewById(R.id.textViewX);
        textViewY = (TextView) findViewById(R.id.textViewY);
        textViewTheta = (TextView) findViewById(R.id.textViewTheta);

        // ME Test
        mBtnMETestCW = (Button) findViewById(R.id.btnMETestCW);
        mBtnMETestCCW = (Button) findViewById(R.id.btnMETestCCW);

        // Reset MCU Parameters
        mBtnResetPara = (Button) findViewById(R.id.btnResetPara);

        // Sonar data display
        mProgressBar_SonarLeft = (ProgressBar) this.findViewById(R.id.progressBar_SonarLeft);
        mProgressBar_SonarFL = (ProgressBar) this.findViewById(R.id.progressBar_SonarFL);
        mProgressBar_SonarFC = (ProgressBar) this.findViewById(R.id.progressBar_SonarFC);
        mProgressBar_SonarFR = (ProgressBar) this.findViewById(R.id.progressBar_SonarFR);
        mProgressBar_SonarRight = (ProgressBar) this.findViewById(R.id.progressBar_SonarRight);

        // Set avoidance mode
        mEdt_avoidMode = (EditText) findViewById(R.id.edt_avoidMode);
        mBtnAvoidMode = (Button) findViewById(R.id.btnAvoidMode);

        // Created only for computex
        mEdt_ComputexStart = (EditText) findViewById(R.id.edt_ComputexStart);
        mEdt_ComputexVlume = (EditText) findViewById(R.id.edt_ComputexVolume);
        mBtnComputex = (ImageButton) findViewById(R.id.btnComputex);
        mBtnComputexRemote = (ImageButton) findViewById(R.id.btnComputexRemote);

        // Created only for computex
        mEdt_Odometry_X = (EditText) findViewById(R.id.edt_Odometry_X);
        mEdt_Odometry_Y = (EditText) findViewById(R.id.edt_Odometry_Y);
        mEdt_Odometry_Theta = (EditText) findViewById(R.id.edt_Odometry_Theta);
        mBtnSetOdometry = (Button) findViewById(R.id.btnSetOdometry);

        // Set task space vel, omega and time
        mEdt_TaskVel = (EditText) findViewById(R.id.edt_TaskVel);
        mEdt_TaskOmega = (EditText) findViewById(R.id.edt_TaskOmega);
        mEdt_TaskTime = (EditText) findViewById(R.id.edt_TaskTime);
        mBtnSetTaspSpace = (Button) findViewById(R.id.btnSetTaskSpace);

        // Move in a precise way
        mEdt_absX = (EditText) findViewById(R.id.edt_absX);
        mEdt_absY = (EditText) findViewById(R.id.edt_absY);
        mEdt_absTheta = (EditText) findViewById(R.id.edt_absTheta);
        mEdt_absTime = (EditText) findViewById(R.id.edt_absTime);
        mBtnMovePrecise = (Button) findViewById(R.id.btnMovePrecise);

        // test
        mBtnRelMoveTo30 = (Button) findViewById(R.id.btnRelMoveTo30);
        mBtnPrecise30 = (Button) findViewById(R.id.btnPrecise30);
        mBtnRelhexagon = (Button) findViewById(R.id.btnRelhexagon);
        mBtnPrecisehexagon = (Button) findViewById(R.id.btnPrecisehexagon);

        // Docking
        mEdt_Dock_xB = (EditText) findViewById(R.id.edt_Dock_xB);
        mEdt_Dock_yB = (EditText) findViewById(R.id.edt_Dock_yB);
        mEdt_Dock_thetaB = (EditText) findViewById(R.id.edt_Dock_thetaB);
        mBtnDockBack = (ImageButton) findViewById(R.id.btnDockBack);
    }


    private void setButtonOnClick() {
        mBtnBind.setOnClickListener(btnBindOnclick);
        mBtnUnBind.setOnClickListener(btnUnBindOnClick);

        // RemoteCtrlNeck
        mBtnFaceUp.setOnClickListener(btnFaceUpOnClick);
        mBtnFaceDown.setOnClickListener(btnFaceDownOnClick);
        mBtnFaceLeft.setOnClickListener(btnFaceLeftOnClick);
        mBtnFaceRight.setOnClickListener(btnFaceRightOnClick);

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

        // relMoveTo
        mBtnRelMoveTo.setOnClickListener(btnRelMoveToOnClick);

        // ++ Benjamin Tsai ++
        mBtnSetBaseVelocity.setOnClickListener(btnSetBaseVelocity);

        // relMoveToPolar
        mBtnRelMoveToPolar.setOnClickListener(btnRelMoveToPolarOnClick);

        // A* path-finding
        mBtnPathFinding.setOnClickListener(mBtnPathFindingOnClick);

        // Neck control joint
        mBtnNeck.setOnClickListener(mBtnNeckOnClick);

        // Send command
        mBtnCommandSend.setOnClickListener(mBtnCommandSendOnClick);

        // User Tracking
        mBtnTrack.setOnClickListener(btnTrackOnClick);

        // User Following
        mBtnFollow.setOnClickListener(btnFollowOnClick);

        // Auto Framing
        mBtnAutoFrame.setOnClickListener(btnAutoFrameOnClick);

        // SpecificAction
        mBtnSpecificAction.setOnClickListener(btnSpecificAction);
        mBtnCanStop.setOnClickListener(btnCanStop);
        // Trajectory Planing
        mBtnTrajectory.setOnClickListener(btnTrajectory);

        // Set parameters
        mBtnSetPara.setOnClickListener(btnSetParaOnClick);

        // Task space
        mBtnTask.setOnClickListener(btnTaskSpaceOnClick);

        // Version number
        mBtnVersion.setOnClickListener(btnVersionOnClick);

        // Random relMoveto
        mBtnRandomReset.setOnClickListener(btnRandomResetOnClick);
        mBtnRandomTest.setOnClickListener(btnRandomTestToOnClick);
        mBtnRandomRelMoveTo.setOnClickListener(btnRandomRelMoveToToOnClick);

        // ME Test
        mBtnMETestCW.setOnClickListener(btnMETestCW);
        mBtnMETestCCW.setOnClickListener(btnMETestCCW);

        // Reset MCU Parameters
        mBtnResetPara.setOnClickListener(btnResetPara);

        // display sonar data
        mProgressBar_SonarLeft.setProgress(Sonar_Left);
        mProgressBar_SonarFL.setProgress(Sonar_FL);
        mProgressBar_SonarFC.setProgress(Sonar_FC);
        mProgressBar_SonarFR.setProgress(Sonar_FR);
        mProgressBar_SonarRight.setProgress(Sonar_Right);

        // Avoidance Mode
        mBtnAvoidMode.setOnClickListener(btnAvoidModeOnClick);

        // Only for computext
        mBtnComputex.setOnClickListener(btnComputexOnClick);
        mBtnSetOdometry.setOnClickListener(btnSetOdometryOnClick);

        // set Task space vel, omega, time
        mBtnSetTaspSpace.setOnClickListener(btnSetTaskSpaceOnClick);

        // Move in a precise way
        mBtnMovePrecise.setOnClickListener(btnMoveInPreciseWayOnClick);

        // Test
        mBtnRelMoveTo30.setOnClickListener(btnRelMovetTo30OnClick);
        mBtnPrecise30.setOnClickListener(btnPrecise30OnClick);
        mBtnRelhexagon.setOnClickListener(btnRelhexagonOnClick);
        mBtnPrecisehexagon.setOnClickListener(btnPrecisehexagonOnClick);

        // Docking
        mBtnDockBack.setOnClickListener(btnDockBackOnClick);
    }

    private void displaySonarBar() {
        Sonar_Left = (int) (SensorData[e_Sensor.Sonar_Left] * 100);
        Sonar_FL = (int) (SensorData[e_Sensor.Sonar_FL] * 100);
        Sonar_FC = (int) (SensorData[e_Sensor.Sonar_FC] * 100);
        Sonar_FR = (int) (SensorData[e_Sensor.Sonar_FR] * 100);
        Sonar_Right = (int) (SensorData[e_Sensor.Sonar_Right] * 100);
        mProgressBar_SonarLeft.setProgress(Sonar_Left);
        mProgressBar_SonarFL.setProgress(Sonar_FL);
        mProgressBar_SonarFC.setProgress(Sonar_FC);
        mProgressBar_SonarFR.setProgress(Sonar_FR);
        mProgressBar_SonarRight.setProgress(Sonar_Right);
    }



    private RobotControlCallback.Stub robotControlCallback = new RobotControlCallback.Stub() {

        @Override
        public void onFeedbackPacket(byte [] buffer) {  // buffer is the original packet including "aa55"
            SensorStatus = sensorParser(buffer);
            FirmwareInfo = getFirmwareInfo(buffer);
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


    public int[] getFirmwareInfo(byte[] mBuffer) {
        int index = 3, size = 0, count = 0; // first ID
        byte arr[];
        while ((index < mBuffer.length - 1)) {
            switch (mBuffer[index]) {
                case FirmwareNo:
                    size = 4;
                    count = 0;
                    arr = new byte[]{mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        mFirmwareInfo[count + i] = arr[i];
                    }
                    index = index + size + 2;
                    break;

                case ControllerLimit:
                    size = 6;
                    count = 4;
                    arr = new byte[]{mBuffer[index + size - 4], mBuffer[index + size - 3], mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        mFirmwareInfo[count + i] = arr[i];
                    }
                    index = index + size + 2;
                    break;

                case ControllerOffset:
                    size = 4;
                    count = 10;
                    arr = new byte[]{mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        mFirmwareInfo[count + i] = arr[i];
                    }
                    index = index + size + 2;
                    break;

                case ControllerPID:
                    size = 8;
                    count = 14;
                    arr = new byte[]{mBuffer[index + size - 6], mBuffer[index + size - 5], mBuffer[index + size - 4], mBuffer[index + size - 3], mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        mFirmwareInfo[count + i] = arr[i];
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
        return mFirmwareInfo;
    }


    @Override
    public void onSensorChanged(SensorEvent event) {

        if (event.sensor.getType() == TYPE_CAPACITY) {
//            Log.d(TAG, String.format("Cap touch: %d", (int)event.values[0]));
        } else if (event.sensor.getType() == TYPE_DROP_LASER) {
            SensorData[e_Sensor.DropIR_Dist_B60] = event.values[0] / 100;    // The original unit is cm which will be converted into m.
            SensorData[e_Sensor.DropIR_Dist_R70] = event.values[1] / 100;
            SensorData[e_Sensor.DropIR_Dist_R45] = event.values[2] / 100;
        } else if (event.sensor.getType() == TYPE_SONAR) {
            SensorData[e_Sensor.Sonar_FC] = event.values[5];    // The original unit is cm which will be converted into m.
            SensorData[e_Sensor.Sonar_FL] = event.values[4];    // The original unit is cm which will be converted into m.
            SensorData[e_Sensor.Sonar_FR] = event.values[3];    // The original unit is cm which will be converted into m.
            SensorData[e_Sensor.Sonar_Rear] = event.values[2];
            SensorData[e_Sensor.Sonar_Left] = event.values[1];
            SensorData[e_Sensor.Sonar_Right] = event.values[0];
        } else if (event.sensor.getType() == TYPE_WHEEL_ENCODER) {
            SensorData[e_Sensor.LeftWheelEnc] = event.values[0];
            SensorData[e_Sensor.RightWheelEnc] = event.values[1];
        } else if (event.sensor.getType() == TYPE_NECK_ENCODER) {
            SensorData[e_Sensor.NeckYawEnc] = event.values[0];
            SensorData[e_Sensor.NeckPitchEnc] = event.values[1];
        } else if (event.sensor.getType() == TYPE_ODOMETRY) {
            SensorData[e_Sensor.Odometry_X] = event.values[0];
            SensorData[e_Sensor.Odometry_Y] = event.values[1];
            SensorData[e_Sensor.Odometry_Theta] = event.values[2];
        } else if (event.sensor.getType() == TYPE_AVOID_TARGET) {
            SensorData[e_Sensor.AvoidTarget_X] = event.values[0];
            SensorData[e_Sensor.AvoidTarget_Y] = event.values[1];
        }
    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {

    }


    public void initSensorManager() {

        mCap = mSensorManager.getDefaultSensor(TYPE_CAPACITY);
        mDropIR = mSensorManager.getDefaultSensor(TYPE_DROP_LASER);
        mSonar = mSensorManager.getDefaultSensor(TYPE_SONAR);
        mOdometry = mSensorManager.getDefaultSensor(TYPE_ODOMETRY);
        mNeckEncoder = mSensorManager.getDefaultSensor(TYPE_NECK_ENCODER);
        mWheelEncoder = mSensorManager.getDefaultSensor(TYPE_WHEEL_ENCODER);
        mAvoidTarget = mSensorManager.getDefaultSensor(TYPE_AVOID_TARGET);
    }

    public void sensorManagerRegister() {

        mSensorManager.registerListener(this, mCap, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mDropIR, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mSonar, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mOdometry, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mNeckEncoder, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mWheelEncoder, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mAvoidTarget, SensorManager.SENSOR_DELAY_FASTEST);
    }

}
