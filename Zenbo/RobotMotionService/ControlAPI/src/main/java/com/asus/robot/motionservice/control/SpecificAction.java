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
    private String filePath_Neck = "/sdcard/NeckSpecificAction.txt";
    private String filePath_Base = "/sdcard/BaseSpecificAction.txt";
    private StringBuffer sb = new StringBuffer();

    List<ArrayList<Integer>> NeckList = new ArrayList<ArrayList<Integer>>();
    private StringBuffer neck = new StringBuffer();
    public int[] loadNeckFile(int ItemNo){
        NeckList.clear();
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
        BaseList.clear();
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