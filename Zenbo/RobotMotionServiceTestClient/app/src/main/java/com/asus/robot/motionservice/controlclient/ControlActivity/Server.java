package com.asus.robot.motionservice.controlclient.ControlActivity;

import android.util.Log;

import com.asus.robot.motionservice.controlclient.constant.e_Socket;

import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.IOException;
import java.net.InetAddress;
import java.net.NetworkInterface;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.SocketException;
import java.util.Enumeration;

/**
 * Created by asus on 7/3/16.
 */
public class Server {
    private final static String TAG = "Server";
    ControlActivity activity;
    ServerSocket mServerSocket;
    String delims = "[ ,]+";
    Sensor_Frag mSensor_Frag = new Sensor_Frag();
    Basic_Frag mBasic_frag = new Basic_Frag();


    String MsgFromClient = "", MsgToClient = "";
    private final static int SocketServerPORT = 8080;

    public Server(ControlActivity activity) {
        this.activity = activity;
        Thread socketServerThread = new Thread(new SocketServerThread());
        socketServerThread.start();
    }


    public void onDestroy() {
        if (mServerSocket != null) {
            try {
                mServerSocket.close();
            } catch (IOException e) {
                // TODO Auto-generated catch block
                e.printStackTrace();
            }
        }
    }


    public class SocketServerThread extends Thread {
        int count = 0;

        @Override
        public void run() {
            Socket socket = null;
            DataInputStream dataInputStream = null;
            DataOutputStream dataOutputStream = null;

            try {
                mServerSocket = new ServerSocket(SocketServerPORT);

                while (true) {
                    socket = mServerSocket.accept();
                    dataInputStream = new DataInputStream(socket.getInputStream());
                    dataOutputStream = new DataOutputStream(socket.getOutputStream());

                    String messageFromClient = "";
                    //Check available() before readUTF(), to prevent program blocked if dataInputStream is empty
                    if( dataInputStream.available()>0 ){
                        messageFromClient = dataInputStream.readUTF();

                        // Log.i(TAG, messageFromClient);

                        String[] tokens = messageFromClient.split(delims);
                        activity.executeSocketCommand(tokens);
                        if ( Integer.parseInt(tokens[0]) == e_Socket.Update ) {
                            count++;
                            MsgToClient =  count + ":" + mSensor_Frag.getSensorInfo();
                            dataOutputStream.writeUTF(MsgToClient);
                        } else {    //
                            // Display the input message from client
                            MsgFromClient = "Msg from client (" +  socket.getInetAddress() + ":" + socket.getPort() + ") : " + messageFromClient ;
                            mSensor_Frag.setStatusUpdate(MsgFromClient);
                            Log.i(TAG, MsgFromClient);
                        }
                    }

                }
            } catch (IOException e) {
                // TODO Auto-generated catch block
                e.printStackTrace();
                final String errMsg = e.toString();
                Log.i(TAG, errMsg);
//                getActivity().runOnUiThread(new Runnable() {
//
//                    @Override
//                    public void run() {
//                        activity.msg.setText(errMsg);
//                    }
//                });

            } finally {
                if (socket != null) {
                    try {
                        socket.close();
                    } catch (IOException e) {
                        // TODO Auto-generated catch block
                        e.printStackTrace();
                    }
                }

                if (dataInputStream != null) {
                    try {
                        dataInputStream.close();
                    } catch (IOException e) {
                        // TODO Auto-generated catch block
                        e.printStackTrace();
                    }
                }

                if (dataOutputStream != null) {
                    try {
                        dataOutputStream.close();
                    } catch (IOException e) {
                        // TODO Auto-generated catch block
                        e.printStackTrace();
                    }
                }
            }
        }

    }

    public String getIpAddress() {
        String ip = "";
        try {
            Enumeration<NetworkInterface> enumNetworkInterfaces = NetworkInterface.getNetworkInterfaces();
            while (enumNetworkInterfaces.hasMoreElements()) {
                NetworkInterface networkInterface = enumNetworkInterfaces.nextElement();
                Enumeration<InetAddress> enumInetAddress = networkInterface.getInetAddresses();
                while (enumInetAddress.hasMoreElements()) {
                    InetAddress inetAddress = enumInetAddress.nextElement();

                    if (inetAddress.isSiteLocalAddress()) {
                        ip += "Site Local Address: " + inetAddress.getHostAddress() + ":" + SocketServerPORT + "\n";
                    }

                }

            }

        } catch (SocketException e) {
            // TODO Auto-generated catch block
            e.printStackTrace();
            ip += "Something Wrong! " + e.toString() + "\n";
        }

        return ip;
    }
}
