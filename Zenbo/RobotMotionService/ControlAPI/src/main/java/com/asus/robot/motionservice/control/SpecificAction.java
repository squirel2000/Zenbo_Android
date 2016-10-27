package com.asus.robot.motionservice.control;

import android.content.Context;
import android.util.Log;

import com.asus.control.R;

import java.io.File;
import java.io.FileNotFoundException;
import java.util.ArrayList;
import java.util.List;
import java.util.Scanner;

/**
 * Created on 2/3/16.
 */
public class SpecificAction {
    //  ++ Benjamin Tsai ++
    private Context context;

    public Context getContext() {
        return context;
    }

    public void setContext(Context context) {
        this.context = context;
    }
    //  -- Benjamin Tsai --
    private final static String TAG = "SpecificAction";
    private String filePath = "/sdcard/SpecificAction.txt";
    private String filePath_Neck = "/sdcard/NeckSpecificAction.txt";
    private String filePath_Base = "/sdcard/BaseSpecificAction.txt";
    private int rowSize = 9, colSize = 128; // Size of the file
    private int[][] ActionArray = new int[rowSize][colSize];
    private StringBuffer sb = new StringBuffer();
/*
    public int[][] loadFile() {
        // Load file, SpecificAction.txt, and insert into the array
        try {
            int row = 0;
            // ++ Benjamin Tsai ++
            Scanner inFile;
            try {
                inFile = new Scanner(new File(filePath)); // point to the directory
            } catch (FileNotFoundException e) {
                inFile = new Scanner( this.getContext().getResources().openRawResource(R.raw.specific_action)); // point to the default res dir file
                Log.i(TAG, "Default SpecificAction file.");
            }
            // --  Benjamin Tsai --
            while (inFile.hasNextLine()) {    // Is there more data to process? return true if there is a line terminator in the input
                int col = 0;
                String Line = inFile.nextLine();
                Scanner inLine = new Scanner(Line);
                while (inLine.hasNextInt()) {
                    ActionArray[row][col] = inLine.nextInt();
                    // sb.append(ActionArray[row][col] + ", ");
                    //Log.i(TAG, "[" + Integer.toString(row) + " , " + Integer.toString(col) + " ] = " + Integer.toString(ActionArray[row][col]));
                    col++;
                }
                sb.append("\n");
                row++;
            }
            // Log.i(TAG, String.valueOf(sb));
            Log.i(TAG, "Successfully load action from the Specific Action file.");
            inFile.close();
            return ActionArray;
        } catch (Exception e) {
            Log.i(TAG, "Fail to open the file, SpecificAction.txt!");
            e.printStackTrace();
            return null;
        }
    }

*/

//    public void checkStatus(int mTimeDuration){
//        int[] SensorStatus;                     // = GetSensorData(0x01);
//        int count = 0;
//        do {
//            try {
//                Thread.sleep(100);
//            } catch (InterruptedException e) {
//                e.printStackTrace();
//            }
//            count++;
//            SensorStatus = mControlAPI.GetSensorData(0x01);
//            // Log.i(TAG, String.format("Duration = %d, count = %d", (ActionArray[e_Specific.Duration][ItemNo] / 100), count));
//        } while ( count < mTimeDuration && (SensorStatus[e_Status.NeckStatus]&0x03)>0 );    // In the future, check the status of ( Neck_status = posCtrlBusy[Neck_Yaw] &  posCtrlBusy[Neck_Pitch]<<1 )
//    }


    public void pauseDuration(int mPauseTime) {
        if ( mPauseTime > 5000 ) {   // Assume the pause time is less than 5000 msec.
            mPauseTime = 5000;
        } else if ( mPauseTime <= 0 ) {
            mPauseTime = 0;
        }
        Log.i(TAG, String.format("Finish 1st cycle, and wait for PauseTime = %d", mPauseTime));
        try {
            Thread.sleep(mPauseTime);
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
    }

    List<ArrayList<Integer>> NeckList = new ArrayList<ArrayList<Integer>>();
    private StringBuffer neck = new StringBuffer();
    public int[] loadNeckFile(int ItemNo){
        // Load file, SpecificAction.txt, and insert into the array
        try {
            Scanner inFile;
            try {
                inFile = new Scanner(new File(filePath_Neck)); // point to the directory
            } catch (FileNotFoundException e) {
                inFile = new Scanner( this.getContext().getResources().openRawResource(R.raw.specific_action_neck)); // point to the default res dir file
                Log.i(TAG, "Default NeckSpecificAction file.");
            }
            while (inFile.hasNextLine()) {    // Is there more data to process? return true if there is a line terminator in the input
                ArrayList<Integer> aDataList = new ArrayList<>();
                String Line = inFile.nextLine();
                Scanner inLine = new Scanner(Line);
                while (inLine.hasNextInt()) {
                    aDataList.add(inLine.nextInt());
                }
                NeckList.add(aDataList);
                neck.append("\n");
            }
            Log.i(TAG, String.format("Successfully load action from the Neck Specific Action file with size: %d ", NeckList.size()));
            inFile.close();

            if ( ItemNo <= NeckList.size() ) {
                Log.i(TAG, String.format("NeckList.get(ItemNo).size(): %d",NeckList.get(ItemNo).size()));
                int[] ActionArray1D = new int[NeckList.get(ItemNo).size()];
                for(int i = 0;i<NeckList.get(ItemNo).size();i++){
                    ActionArray1D[i] = NeckList.get(ItemNo).get(i);
                }
                return ActionArray1D;
            } else {
                return null;        // ItemNo is out of definition.
            }

        } catch (Exception e) {
            Log.i(TAG, "Fail to open the file, NeckSpecificAction.txt!");
            e.printStackTrace();
            return null;
        }
    }

    List<ArrayList<Integer>> BaseList = new ArrayList<ArrayList<Integer>>();
    private StringBuffer base = new StringBuffer();
    public int[] loadBaseFile(int ItemNo){
        // Load file, SpecificAction.txt, and insert into the array
        try {
            Scanner inFile;
            try {
                inFile = new Scanner(new File(filePath_Base)); // point to the directory
            } catch (FileNotFoundException e) {
                inFile = new Scanner( this.getContext().getResources().openRawResource(R.raw.specific_action_base)); // point to the default res dir file
                Log.i(TAG, "Default BaseSpecificAction file.");
            }
            while (inFile.hasNextLine()) {    // Is there more data to process? return true if there is a line terminator in the input
                ArrayList<Integer> aDataList = new ArrayList<>();
                String Line = inFile.nextLine();
                Scanner inLine = new Scanner(Line);
                while (inLine.hasNextInt()) {
                    aDataList.add(inLine.nextInt());
                }
                BaseList.add(aDataList);
                base.append("\n");
            }
            Log.i(TAG, String.format("Successfully load action from the base Specific Action file with size: %d ", BaseList.size()));
            inFile.close();

            if ( ItemNo <= BaseList.size() ) {
                Log.i(TAG,String.format("BaseList.get(ItemNo).size(): %d",BaseList.get(ItemNo).size()));
                int[] ActionArray1D = new int[BaseList.get(ItemNo).size()];
                for(int i = 0;i<BaseList.get(ItemNo).size();i++){
                    ActionArray1D[i] = BaseList.get(ItemNo).get(i);
                }
                return ActionArray1D;
            } else {
                return null;
            }
        } catch (Exception e) {
            Log.i(TAG, "Fail to open the file, BaseSpecificAction.txt!");
            e.printStackTrace();
            return null;
        }
    }
}