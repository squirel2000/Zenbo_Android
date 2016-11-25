package com.asus.robot.motionservice.control;

/**
 * Created by TingYing_Wu on 2016/11/21.
 */

public class MotionUtil {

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
