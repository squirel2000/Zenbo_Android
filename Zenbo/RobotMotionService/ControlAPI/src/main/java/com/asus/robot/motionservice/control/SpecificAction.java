package com.asus.robot.motionservice.control;

import android.content.Context;
import android.util.Log;

import java.io.File;
import java.io.FileNotFoundException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Scanner;

import com.asus.control.R;

/**
 * Created on 2/3/16.
 */
public class SpecificAction {
    private final static String TAG = "SpecificAction";
    //  ++ Benjamin Tsai ++
    private Context context;

    public Context getContext() {
        return context;
    }

    public void setContext(Context context) {
        this.context = context;
    }

    /**
     * Load the specific-action file, /sdcard/NeckSpecificAction.txt or specific_action_neck, and transfer the data as integers and insert them into a 1D array
     *
     * @param ItemNo Number of the specific action
     * @param Type   "Neck" or "Base"
     * @return
     */
    public int[] loadSpecificFile(int ItemNo, String Type) {
        String filePath = "/sdcard/" + Type + "SpecificAction.txt";

        try {
            Scanner inFile;
            try {
                inFile = new Scanner(new File(filePath)); // point to the directory
            } catch (FileNotFoundException e) {
                if (Type == "Neck")
                    inFile = new Scanner(this.getContext().getResources().openRawResource(R.raw.specific_action_neck)); // point to the default res dir file
                else
                    inFile = new Scanner(this.getContext().getResources().openRawResource(R.raw.specific_action_base)); // point to the default res dir file
                Log.i(TAG, "Load the default file: " + "specific_action_" + Type.toLowerCase() + ".txt");
            }

            // Acquire the data from a specific ItemNo of line, and transfer these strings as integers
            ArrayList<Integer> aDataList = new ArrayList<>();
            int counter = 0;
            while (inFile.hasNextLine()) {
                String Line = inFile.nextLine();
                if (counter == ItemNo) {
                    Scanner inLine = new Scanner(Line);
                    while (inLine.hasNextInt()) aDataList.add(inLine.nextInt());
                    break;
                }
                counter++;  // Note that the index of the txt file start from "1" instead of "0".
            }
            inFile.close();

            // Assign these integers to a 1D array and return it.
            int[] ActionArray1D = {};
            if (counter < ItemNo) {
                Log.i(TAG, String.format("Fail: ItemNo = %d, but the max. row is %d in specific_action_neck.txt", ItemNo, counter));
                return ActionArray1D;
            } else if (aDataList.isEmpty()) {
                Log.i(TAG, String.format("No data at this line, ItemNo = %d", ItemNo));
                return ActionArray1D;
            } else {
                ActionArray1D = new int[aDataList.size()];
                for (int i = 0; i < aDataList.size(); i++) ActionArray1D[i] = aDataList.get(i);

                Log.i(TAG, "Success: Load " + Type + String.format(" (#%d) = ", ItemNo) + Arrays.toString(ActionArray1D));
                return ActionArray1D;
            }
        } catch (Exception e) {
            Log.i(TAG, "Fail to open the file: " + "specific_action_" + Type.toLowerCase() + ".txt");
            e.printStackTrace();
            return null;
        }
    }

}