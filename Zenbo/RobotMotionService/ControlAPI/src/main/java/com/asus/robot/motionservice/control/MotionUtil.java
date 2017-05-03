package com.asus.robot.motionservice.control;

import android.util.Log;

import com.asus.robot.motionservice.control.Class.Pose2D;
import com.asus.robot.motionservice.control.Class.RobotSpec;
import com.asus.robot.motionservice.control.Class.SensorInfo;
import com.asus.robot.motionservice.control.Class.SessionID;
import com.asus.robot.motionservice.control.Class.SubmapID;
import com.asus.robot.motionservice.control.Constant.e_Sensor;
import com.asus.robot.motionservice.control.Constant.e_Status;

import java.math.BigDecimal;
import java.nio.ByteBuffer;
import java.util.Arrays;

/**
 * Created by TingYing_Wu on 2016/11/21.
 */

public class MotionUtil {

    private final static char[] hexArray = "0123456789ABCDEF".toCharArray();

    public static String cmdBytesToHex(short CmdID, short[] CmdData) {
        byte[] bytes = new byte[1 + 1 + CmdData.length * 2];
        bytes[0] = (byte) CmdID;
        bytes[1] = (byte) (CmdData.length * 2);
        for (int i = 0; i < CmdData.length; i++) {
            bytes[2 + i * 2] = (byte) (CmdData[i]);
            bytes[3 + i * 2] = (byte) (CmdData[i] >> 8);
        }

        char[] hexChars = new char[bytes.length * 2];   // CmdID, CmdSize, CmdData
        for (int j = 0; j < bytes.length; j++) {
            int v = bytes[j] & 0xFF;
            hexChars[j * 2] = hexArray[v >>> 4];
            hexChars[j * 2 + 1] = hexArray[v & 0x0F];
        }
        return new String(hexChars);
    }

    public String bytesToHex(byte[] bytes) {
        char[] hexChars = new char[bytes.length * 2];
        for (int j = 0; j < bytes.length; j++) {
            int v = bytes[j] & 0xFF;
            hexChars[j * 2] = hexArray[v >>> 4];
            hexChars[j * 2 + 1] = hexArray[v & 0x0F];
        }
        return new String(hexChars);
    }

    public byte[] CheckSum(String CommandPacket) {
        int Value = 0;
        for (int i = 0; i < CommandPacket.length(); i += 2)
            Value ^= hexStringToByteArray(CommandPacket.substring(i, i + 2))[0];
        return ByteBuffer.allocate(4).putInt(Value).array();
    }

    public byte[] hexStringToByteArray(String s) {
        int len = s.length();
        byte[] data = new byte[len / 2];
        for (int i = 0; i < len; i += 2) {
            data[i / 2] = (byte) ((Character.digit(s.charAt(i), 16) << 4)
                    + Character.digit(s.charAt(i + 1), 16));
        }
        return data;
    }

    /**
     * Bound the input value in the upper limit Upper and the lower limit Lower
     *
     * @param x
     * @param Upper
     * @param Lower
     * @return
     */
    public static double Bound(double x, double Lower, double Upper) {
        if (x > Upper) {
            return (Upper);
        } else if (x < Lower) {
            return Lower;
        } else {
            return x;
        }
    }

    public static float Bound(float x, float Lower, float Upper) {
        if (x > Upper) {
            return (Upper);
        } else if (x < Lower) {
            return Lower;
        } else {
            return x;
        }
    }


    public float Donut(float x, float Min, float Max) {
        if (x > Max) {
            return Max;
        } else if (x < Min && x > 0) {
            return Min;
        } else if (x < 0 && x > -Min) {
            return -Min;
        } else if (x <= -Max) {
            return -Max;
        } else {    // ( x<=Upper && x>=Lower) || ( x<=-Lower && x>=-Upper) || x==0
            return x;
        }
    }

    /**
     * Generate a nonlinear output like the backlash behavior, in which y = 0 if min<x<max. (Gain = 1)
     *
     * @param x   input
     * @param Min
     * @param Max
     * @return y
     */
    public float Backlash(float x, float Min, float Max) {
        if (x > Max)
            return x - Max;
        else if (x < Min)
            return x - Min;
        else
            return 0;
    }

    /**
     * Normalize the rotational angle in (base, base + 2*pi]
     */
    public float normAngle(float angle, float base) {

        while (angle >= base + 2 * Math.PI) angle -= 2 * Math.PI;
        while (angle <= base) angle += 2 * Math.PI;

        return angle;
    }

    public double normAngle(double angle, double base) {

        while (angle >= base + 2 * Math.PI) angle -= 2 * Math.PI;
        while (angle <= base) angle += 2 * Math.PI;

        return angle;
    }

    /**
     * This function is to solve the float / float problem and return int type
     *
     * @param a        dividend
     * @param b        divisor
     * @param multiple multiple factor
     * @return
     */
    public int FloatDiv(float a, float b, int multiple) {
        int Dividend = new BigDecimal(String.valueOf(a)).multiply(new BigDecimal(multiple)).intValue();
        int divisor = new BigDecimal(String.valueOf(b)).multiply(new BigDecimal(multiple)).intValue();
        return Dividend / divisor;
    }

    /**
     * Generate a common String for sensor info. including odometry(x, y, theta), sonar sensors, Drop IR dist./rate
     *
     * @param mSensorInfo
     * @return
     */
    public String generateSensorInfoString(SensorInfo mSensorInfo) {
        float Vel = (mSensorInfo.SensorData[e_Sensor.RefSpeed_LeftWheel] + mSensorInfo.SensorData[e_Sensor.RefSpeed_RightWheel]) * 0.5f;
        float Omega = (mSensorInfo.SensorData[e_Sensor.RefSpeed_RightWheel] - mSensorInfo.SensorData[e_Sensor.RefSpeed_LeftWheel]) / RobotSpec.WHEELBASE_m;
        return (String.format("; OCP/OTP(%d, %d)", mSensorInfo.SensorStatus[e_Status.CurrentFlag], mSensorInfo.SensorStatus[e_Status.TempFlag]) +
                String.format("; Odo(%.3f, %.3f, %.3f)", mSensorInfo.SensorData[e_Sensor.Odometry_X], mSensorInfo.SensorData[e_Sensor.Odometry_Y], mSensorInfo.SensorData[e_Sensor.Odometry_Theta]) +
                String.format("; Sonar(%.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", mSensorInfo.SensorData[e_Sensor.Sonar_FL], mSensorInfo.SensorData[e_Sensor.Sonar_FC], mSensorInfo.SensorData[e_Sensor.Sonar_FR], mSensorInfo.SensorData[e_Sensor.Sonar_Left], mSensorInfo.SensorData[e_Sensor.Sonar_Right], mSensorInfo.SensorData[e_Sensor.Sonar_Rear]) +
                String.format("; IR_45 70(Dist/Rate): R: %.3f(%.2f), %.3f(%.2f); L: %.3f(%.2f), %.3f(%.2f); B: %.3f(%.2f)", mSensorInfo.SensorData[e_Sensor.DropIR_Dist_R45], mSensorInfo.SensorData[e_Sensor.DropIR_Rate_R45], mSensorInfo.SensorData[e_Sensor.DropIR_Dist_R70], mSensorInfo.SensorData[e_Sensor.DropIR_Rate_R70], mSensorInfo.SensorData[e_Sensor.DropIR_Dist_L45], mSensorInfo.SensorData[e_Sensor.DropIR_Rate_L45], mSensorInfo.SensorData[e_Sensor.DropIR_Dist_L70], mSensorInfo.SensorData[e_Sensor.DropIR_Rate_L70], mSensorInfo.SensorData[e_Sensor.DropIR_Dist_B60], mSensorInfo.SensorData[e_Sensor.DropIR_Rate_B60]) +
                String.format("; Ref L/R SPD(%.3f, %.3f); Vel/Omega(%.3f, %.3f)", mSensorInfo.SensorData[e_Sensor.RefSpeed_LeftWheel], mSensorInfo.SensorData[e_Sensor.RefSpeed_RightWheel], Vel, Omega));
    }

    public String generateSensorInfoStringForDocking(SensorInfo mSensorInfo) {
        float Vel = (mSensorInfo.SensorData[e_Sensor.RefSpeed_LeftWheel] + mSensorInfo.SensorData[e_Sensor.RefSpeed_RightWheel]) * 0.5f;
        float Omega = (mSensorInfo.SensorData[e_Sensor.RefSpeed_RightWheel] - mSensorInfo.SensorData[e_Sensor.RefSpeed_LeftWheel]) / RobotSpec.WHEELBASE_m;
        return (String.format("; DockIR_L/C/R(%.0f, %.0f, %.0f)", mSensorInfo.SensorData[e_Sensor.DockIR_Left], mSensorInfo.SensorData[e_Sensor.DockIR_Center], mSensorInfo.SensorData[e_Sensor.DockIR_Right]) +
                String.format("; Ref L/R SPD(%.3f, %.3f); Vel/Omega(%.3f, %.3f)", mSensorInfo.SensorData[e_Sensor.RefSpeed_LeftWheel], mSensorInfo.SensorData[e_Sensor.RefSpeed_RightWheel], Vel, Omega) +
                String.format("; OCP/OTP(%d, %d)", mSensorInfo.SensorStatus[e_Status.CurrentFlag], mSensorInfo.SensorStatus[e_Status.TempFlag]) +
                String.format("; Odo(%.3f, %.3f, %.3f)", mSensorInfo.SensorData[e_Sensor.Odometry_X], mSensorInfo.SensorData[e_Sensor.Odometry_Y], mSensorInfo.SensorData[e_Sensor.Odometry_Theta]) +
                String.format("; Sonar(%.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", mSensorInfo.SensorData[e_Sensor.Sonar_FL], mSensorInfo.SensorData[e_Sensor.Sonar_FC], mSensorInfo.SensorData[e_Sensor.Sonar_FR], mSensorInfo.SensorData[e_Sensor.Sonar_Left], mSensorInfo.SensorData[e_Sensor.Sonar_Right], mSensorInfo.SensorData[e_Sensor.Sonar_Rear]) +
                String.format("; IR_45 70(Dist/Rate): R: %.3f(%.2f), %.3f(%.2f); L: %.3f(%.2f), %.3f(%.2f); B: %.3f(%.2f)", mSensorInfo.SensorData[e_Sensor.DropIR_Dist_R45], mSensorInfo.SensorData[e_Sensor.DropIR_Rate_R45], mSensorInfo.SensorData[e_Sensor.DropIR_Dist_R70], mSensorInfo.SensorData[e_Sensor.DropIR_Rate_R70], mSensorInfo.SensorData[e_Sensor.DropIR_Dist_L45], mSensorInfo.SensorData[e_Sensor.DropIR_Rate_L45], mSensorInfo.SensorData[e_Sensor.DropIR_Dist_L70], mSensorInfo.SensorData[e_Sensor.DropIR_Rate_L70], mSensorInfo.SensorData[e_Sensor.DropIR_Dist_B60], mSensorInfo.SensorData[e_Sensor.DropIR_Rate_B60]));
    }

    public String outputPathInfoString(SessionID Session, SubmapID Submap, Pose2D Start, Pose2D Target) {

        return String.format("(%d, %d); start: %3.3f, %3.3f, %3.3f, target: %3.3f, %3.3f, %3.3f", Session.ID, Submap.ID, Start.x, Start.y, Start.theta, Target.x, Target.y, Target.theta);
    }
}
