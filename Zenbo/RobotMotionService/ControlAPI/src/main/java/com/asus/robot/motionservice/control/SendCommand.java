package com.asus.robot.motionservice.control;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.RemoteException;
import android.util.Log;

import com.asus.android.robot.RobotControlManager;
import com.asus.robot.motionservice.control.Class.RobotSpec;
import com.asus.robot.motionservice.control.Constant.e_rtn;

import java.nio.ByteBuffer;

/**
 * Created by Lucas_Lin on 2017/03/15.
 */


public class SendCommand {
    private final String TAG = this.getClass().getSimpleName();

    // for sendBroadcast(intent);
    private Context context;

    public Context getContext() {
        return this.context;
    }

    public void setContext(Context context) {
        this.context = context;
    }

    MotionUtil mMotionUtil = new MotionUtil();
    public RobotControlManager sendCommandRobotControlManager;

    private final static int MCU_unit_M = 1000, MCU_unit_Deg = 10, MCU_unit_msec = 1000;


    /**
     * Set robot control manager.
     */
    public void setRobotControlManager(RobotControlManager robotControlManager) {
        sendCommandRobotControlManager = robotControlManager;
    }


    /**
     * Send a byte-array command given by user to MCU. This command is not used or defined in MotionService.
     *
     * @param CmdID   Command ID defined by MCU
     * @param CmdSize Command size of the transmitted data
     * @param CmdData Command data in byte array (less than 10 bytes) defined in MCU
     * @return >0 Pass; <0 Fail
     */
    public int sendCommandDirect(int CmdID, int CmdSize, byte[] CmdData) throws RemoteException {
        short[] temp_CmdData = new short[CmdSize];
        short[] mCmdData = new short[CmdSize / 2];
        String str = "";

        for (int i = 0; i < CmdSize; i++) {
            temp_CmdData[i] = (short) (CmdData[i] & 0xFF); // In order to be unsigned byte
        }
        for (int i = 0; i < CmdSize / 2; i++) {
            mCmdData[i] = (short) (temp_CmdData[2 * i + 1] << 8 | temp_CmdData[2 * i]);
            str += String.format("%d, ", mCmdData[i]);
        }
//        short[] mCmdData = new short[]{(short) (temp_CmdData[1] << 8 | temp_CmdData[0]), (short) (temp_CmdData[3] << 8 | temp_CmdData[2]), (short) (temp_CmdData[5] << 8 | temp_CmdData[4]), (short) (temp_CmdData[7] << 8 | temp_CmdData[6]), (short) (temp_CmdData[9] << 8 | temp_CmdData[8])};
        Log.i(TAG, String.format("sendCommand = CmdID: %d; CmdSize: %d; mCmdData(short): ", CmdID, CmdSize) + str);
        return sendCommand(sendCommandDirect((short) CmdID, (short) CmdSize / 2, mCmdData));
    }


    /**
     * Send a command given by user to MCU
     *
     * @param CmdID
     * @param CmdSize
     * @param CmdData
     * @return
     */
    public String sendCommandDirect(int CmdID, int CmdSize, short CmdData[]) {
        String cmdHex = mMotionUtil.cmdBytesToHex((short) CmdID, CmdData);
        return (cmdHex);
    }


    public int blockNonsenseCommand(float x, float y, float theta) {
        int result = e_rtn.Initial;
        short x_Cmd = (short) (MCU_unit_M * x), y_Cmd = (short) (MCU_unit_M * y), theta_Cmd = (short) (MCU_unit_Deg * theta);
        if (Math.abs(x_Cmd) >= Short.MAX_VALUE - 1 || Math.abs(y_Cmd) >= Short.MAX_VALUE - 1 || Math.abs(theta_Cmd) >= Short.MAX_VALUE - 1) {
            Log.i(TAG, String.format("The input command is overflow!"));
            result = e_rtn.FailOverflow;
        } else {
            float distance_Cmd = (float) Math.sqrt(x * x + y * y);
            if (distance_Cmd <= RobotSpec.distance_min && Math.abs(theta) <= RobotSpec.angle_min) {
                Log.i(TAG, String.format("The input command is too small!"));
                result = e_rtn.BlockCommand;
            } else result = e_rtn.Pass;
        }
        return result;
    }


    /**
     * aa55 + LengthByte + (CmdID + CmdSize + CmdData) + CheckSum, where CheckSum = bytesToHex( XOR(textCommandPacket) ).substring(6, 8)
     *
     * @param CmdPacket
     * @return e_rtn
     */
    public int sendCommand(String CmdPacket) {
        int count = 0, result;
        String LengthByte = mMotionUtil.bytesToHex((ByteBuffer.allocate(4).putInt(CmdPacket.length() / 2).array())).substring(6, 8);    // Only take the last two byte, that is, 0xFFFFFFFF -> 0xFF
        String textCommandPacket = LengthByte + CmdPacket;
        String sendCommandPacket = "aa55" + textCommandPacket + mMotionUtil.bytesToHex(mMotionUtil.CheckSum(textCommandPacket)).substring(6, 8);
        do {
            try {
                sendCommandRobotControlManager.writeCommand(mMotionUtil.hexStringToByteArray(sendCommandPacket));
                Log.d(TAG, "--sendCommand()--> Success: " + sendCommandPacket);
                result = e_rtn.Pass;
            } catch (Exception e) {
                count++;
                Log.d(TAG, String.format("--sendCommand()--> failed: " + sendCommandPacket + ", retry = %d", count));
                result = e_rtn.FailSendCmdData;

                try {
                    Thread.sleep(5);
                } catch (InterruptedException e1) {
                    e1.printStackTrace();
                }
            }
        } while (count > 0 && count < 3); //Fail and retry 3 times
        Log.d(TAG, String.format("--sendCommand()--> " + sendCommandPacket + ", result = %d", result));
        return result;
    }
}