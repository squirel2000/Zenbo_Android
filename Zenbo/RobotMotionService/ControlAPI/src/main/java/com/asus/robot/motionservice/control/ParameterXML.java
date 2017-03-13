package com.asus.robot.motionservice.control;

import android.content.Context;
import android.util.Log;
import android.util.Xml;

import com.asus.control.R;

import org.xmlpull.v1.XmlPullParser;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileNotFoundException;
import java.io.InputStream;
import java.util.ArrayList;


/**
 * Created by Justin_Liang on 2016/8/4.
 */
public class ParameterXML {
    private String TAG = "ParameterXML";
    private String filePath = "/sdcard/MotionParameter.xml";
    private Context context;

    public Context getContext() {
        return context;
    }

    public void setContext(Context context) {
        this.context = context;
    }

    InputStream xml;
    ArrayList<String> ZenboMotionParaList = new ArrayList<String>();

    public void getMotionParameter() {
        try {
            File file = new File(filePath);
            try {
                xml = new FileInputStream(file.getPath()); // point to the directory
                Log.i(TAG, "Get Motion Parameter file from SD card!");
            } catch (FileNotFoundException e) {
                xml = this.getContext().getResources().openRawResource(R.raw.motion_parameter); // point to the default res dir file
                Log.i(TAG, "Default Motion Parameter file!");
            }
            Log.i(TAG, "Successfully load action from the Motion Parameter file.");
            XmlPullParser pullParser = Xml.newPullParser();
            pullParser.setInput(xml, "UTF-8");
            int event = pullParser.getEventType();
            while (event != XmlPullParser.END_DOCUMENT) {
                String name = pullParser.getName();
                switch (event) {
                    case XmlPullParser.START_DOCUMENT:
                        break;
                    case XmlPullParser.START_TAG:
                        if (name.equals("mechanism")) {
                            ZenboMotionParaList.add(pullParser.getAttributeValue(null, "base"));
                        }
                        break;
                    case XmlPullParser.END_TAG:
                        break;
                }
                event = pullParser.next();
            }
            Log.i(TAG, String.format("ZenboMotionParaList: %s", ZenboMotionParaList.get(0)));
        } catch (Exception e) {
            Log.i(TAG, "Fail to open the file, Motion Parameter.xml!");
            e.printStackTrace();
        }

    }
}
