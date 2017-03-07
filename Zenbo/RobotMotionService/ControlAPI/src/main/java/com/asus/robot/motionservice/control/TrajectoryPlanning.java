package com.asus.robot.motionservice.control;

import android.util.Log;

import java.io.File;
import java.util.Scanner;

/**
 * Created by Justin on 3/3/16.
 */
public class TrajectoryPlanning {
    private final static String TAG = "TrajectoryPlanning";
    private String filePath = "/sdcard/curvePath.txt";
    private int rowSize = 9, colSize = 3; // Size of the file
    //    private String filePath = "/sdcard/Triangle.txt";
//    private int rowSize = 3, colSize = 3; // Size of the file
    private int[][] ActionArray = new int[rowSize][colSize];
    private StringBuffer sb = new StringBuffer();

    public int[][] loadFile() {
        // Load file, curvePath.txt, and insert into the array
        try {
            int row = 0;
            Scanner inFile = new Scanner(new File(filePath)); // point to the directory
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
            Log.i(TAG, "Successfully load trajectory from the file.");
            inFile.close();
            return ActionArray;
        } catch (Exception e) {
            Log.i(TAG, "Fail to open the file, curvePath.txt!");
            e.printStackTrace();
            return null;
        }
    }
}
