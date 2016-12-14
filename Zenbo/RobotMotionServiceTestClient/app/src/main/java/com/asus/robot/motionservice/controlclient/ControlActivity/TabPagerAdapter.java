package com.asus.robot.motionservice.controlclient.ControlActivity;

import android.support.v4.app.Fragment;
import android.support.v4.app.FragmentManager;
import android.support.v4.app.FragmentPagerAdapter;

/**
 * Created by gaujei on 6/5/16.
 */
public class TabPagerAdapter extends FragmentPagerAdapter {
    private int mNumOfTabs;

    public TabPagerAdapter(FragmentManager fm, int NumOfTabs) {
        super(fm);
        this.mNumOfTabs = NumOfTabs;
    }

    @Override
    public Fragment getItem(int position) {
        switch (position){
            case 0:
                Sensor_Frag mSensor_Frag = new Sensor_Frag();
                return mSensor_Frag;
            case 1:
                Basic_Frag mBasic_Frag = new Basic_Frag();
                return mBasic_Frag;
            case 2:
                Moderate_Frag mModerate_Frag = new Moderate_Frag();
                return mModerate_Frag;
            case 3:
                Advance_Frag mAdvance_Frag = new Advance_Frag();
                return mAdvance_Frag;
            case 4:
                Vendor_Frag mVendor_Frag = new Vendor_Frag();
                return mVendor_Frag;
            case 5:
                Setting_Frag mSetting_Frag = new Setting_Frag();
                return mSetting_Frag;
            case 6:
                Option_Frag mOption_Frag = new Option_Frag();
                return mOption_Frag;
            default:
                return null;
        }

    }

    @Override
    public int getCount() {
        return mNumOfTabs;
    }

    @Override
    public CharSequence getPageTitle(int position) {
        switch (position) {
            case 0:
                return "Sensor_Frag";
            case 1:
                return "Basic_Frag";
            case 2:
                return "Moderate_Frag";
            case 3:
                return "Advance_Frag";
            case 4:
                return "Vendor_Frag";
            case 5:
                return "Setting_Frag";
            case 6:
                return "Option_Frag";
        }
        return super.getPageTitle(position);
    }


}
