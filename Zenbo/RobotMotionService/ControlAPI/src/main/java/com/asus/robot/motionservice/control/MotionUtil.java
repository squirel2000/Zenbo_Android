package com.asus.robot.motionservice.control;

import java.nio.ByteBuffer;

/**
 * Created by TingYing_Wu on 2016/11/21.
 */

public class MotionUtil {


    private final static char[] hexArray = "0123456789ABCDEF".toCharArray();

    public static String cmdBytesToHex(short CmdID, short[] CmdData) {
        byte[] bytes = new byte[1 + 1 + CmdData.length*2];
        bytes[0] = (byte) CmdID;
        bytes[1] = (byte) (CmdData.length*2);
        for (int i = 0; i<CmdData.length; i++) {
            bytes[2 + i*2] = (byte) (CmdData[i]);
            bytes[3 + i*2] = (byte) (CmdData[i]>>8);
        }

        char[] hexChars = new char[bytes.length * 2];   // CmdID, CmdSize, CmdData
        for ( int j = 0; j < bytes.length; j++ ) {
            int v = bytes[j] & 0xFF;
            hexChars[j * 2] = hexArray[v >>> 4];
            hexChars[j * 2 + 1] = hexArray[v & 0x0F];
        }
        return new String(hexChars);
    }

    private String bytesToHex(byte[] bytes) {
        char[] hexChars = new char[bytes.length * 2];
        for ( int j = 0; j < bytes.length; j++ ) {
            int v = bytes[j] & 0xFF;
            hexChars[j * 2] = hexArray[v >>> 4];
            hexChars[j * 2 + 1] = hexArray[v & 0x0F];
        }
        return new String(hexChars);
    }

    private byte[] CheckSum(String CommandPacket) {
        int Value = 0;
        for(int i = 0; i < CommandPacket.length(); i+=2)
            Value ^= hexStringToByteArray(CommandPacket.substring(i, i+2))[0];
        return ByteBuffer.allocate(4).putInt(Value).array();
    }

    private byte[] hexStringToByteArray(String s) {
        int len = s.length();
        byte[] data = new byte[len / 2];
        for (int i = 0; i < len; i += 2) {
            data[i / 2] = (byte) ((Character.digit(s.charAt(i), 16) << 4)
                    + Character.digit(s.charAt(i+1), 16));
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
    public static double Bound(double x, double Upper, double Lower) {
        if ( x>Upper) {
            return(Upper);
        } else if ( x<Lower ) {
            return Lower;
        } else {
            return x;
        }
    }
    public static float Bound(float x, float Upper, float Lower) {
        if ( x>Upper) {
            return(Upper);
        } else if ( x<Lower ) {
            return Lower;
        } else {
            return x;
        }
    }


    public float Donut(float x, float Min, float Max) {
        if ( x>Max ) {
            return Max;
        }  else if ( x<Min && x>0) {
            return Min;
        } else if ( x<0 && x>-Min) {
            return -Min;
        }  else if ( x<=-Max ) {
            return -Max;
        } else {    // ( x<=Upper && x>=Lower) || ( x<=-Lower && x>=-Upper) || x==0
            return x;
        }
    }

}
