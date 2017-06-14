package com.asus.robot.motionservice.controlclient.ControlActivity;

import android.util.Log;

import com.asus.robot.motionservice.controlclient.constant.e_MotorNo;
import com.asus.robot.motionservice.controlclient.constant.e_Sensor;
import com.asus.robot.motionservice.controlclient.constant.e_Status;
import com.asus.robot.motionservice.controlclient.constant.e_rtn;

/**
 * Created by TingYing_Wu on 2016/10/13.
 */

public class BumpDetection {
    private final static String TAG = "BumpDetection";


    public BumpDetection() {
    }

    public void switchBumpInfo(boolean BumpInfoSwitch) {
        this.BumpInfoSwitch = BumpInfoSwitch;
    }

    private static boolean BumpInfoSwitch = false;
    private String SensorInfo = "";
    public void catlogSensorInformation(int[] mSensorStatus, float[] mSensorData){

        if ( BumpInfoSwitch ) {
            // TimeStamp, OverCurrent, DropFlag, LeftWheel (deg), RightWheel (deg), NeckYaw(deg), NeckPitch(deg)
            // Task.x: %3.3f(m), Task.y: %3.3f(m), Task.theta: %3.1f(deg), AcceX: %.0f(mG), AcceY: %.0f(mG), AcceZ: %.0f(mG), GyroX: %.0f(DPS), GyroY: %.0f(DPS), GyroZ: %.0f(DPS)
            // MotorCurrent_Yaw: %.3f(A), MotorCurrent_Pitch: %.3f(A), MotorCurrent_LeftWheel: %.3f(A), MotorCurrent_RightWheel: %.3f(A)
            // MotorCurrent_Yaw: %3.2f(deg), MotorCurrent_Pitch: %3.2f(deg), RefSpeed_LeftWheel: %1.2f(m/s), RefSpeed_RightWheel: %1.2f(m/s)
            // MotorPWM_Yaw: %4.0f(count), MotorPWM_Pitch: %4.0f(count), MotorPWM_LeftWheel: %4.0f(count), MotorPWM_RightWheel: %4.0f(count)
            SensorInfo = String.format(",%.3f, %d, %d," +           //
                    " %.3f, %.3f, %.1f, %.1f," +                 // Measured distance of left/right wheel (0.1mm) and measured angle of the neck joints (degree)
                    // " %.3f, %.3f, %.3f," +                      // Odometry (x, y, theta)
                    " %.3f, %.3f, %.3f, %.3f, %.3f, %.3f," +    // Accel(m/s^2), Gyro (rad/s)
                    " %.3f, %.3f, %.3f, %.3f," +                // Motor Current (A)
                    " %.3f, %.3f, %.3f, %.3f," +                // Ref. position trajectories for pitch and yaw (rad); Ref. speeds for both wheels (rad/sec)
                    " %.0f, %.0f, %.0f, %.0f" +                 // PWM signals
                    " %.3f, %.3f, %.3f, %.3f, %.3f" +           // Sonar sensors (m)
                    " %.3f, %.3f",                              // (m)
                    (float)(mSensorStatus[e_Status.TimeStamp] * 0.001), mSensorStatus[e_Status.CurrentFlag], mSensorStatus[e_Status.DropIRFlag],
                    Math.toDegrees(mSensorData[e_Sensor.LeftWheelEnc]), Math.toDegrees(mSensorData[e_Sensor.RightWheelEnc]), mSensorData[e_Sensor.NeckYawEnc], mSensorData[e_Sensor.NeckPitchEnc],
                    // mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], mSensorData[e_Sensor.Odometry_Theta],
                    mSensorData[e_Sensor.AccelBody_X], mSensorData[e_Sensor.AccelBody_Y], mSensorData[e_Sensor.AccelBody_Z], mSensorData[e_Sensor.GyroBody_X], mSensorData[e_Sensor.GyroBody_Y], mSensorData[e_Sensor.GyroBody_Z],
                    mSensorData[e_Sensor.MotorCurrent_Yaw], mSensorData[e_Sensor.MotorCurrent_Pitch], mSensorData[e_Sensor.MotorCurrent_LeftWheel], mSensorData[e_Sensor.MotorCurrent_RightWheel],
                    mSensorData[e_Sensor.RefTraj_Yaw], mSensorData[e_Sensor.RefTraj_Pitch], mSensorData[e_Sensor.RefSpeed_LeftWheel], mSensorData[e_Sensor.RefSpeed_RightWheel],
                    mSensorData[e_Sensor.MotorPWM_Yaw], mSensorData[e_Sensor.MotorPWM_Pitch], mSensorData[e_Sensor.MotorPWM_LeftWheel], mSensorData[e_Sensor.MotorPWM_RightWheel],
                    mSensorData[e_Sensor.Sonar_FC], mSensorData[e_Sensor.Sonar_FL], mSensorData[e_Sensor.Sonar_FR], mSensorData[e_Sensor.Sonar_Left], mSensorData[e_Sensor.Sonar_Right],
                    mSensorData[e_Sensor.DropIR_Dist_L45], mSensorData[e_Sensor.DropIR_Dist_R45]
            );
            Log.i(TAG, SensorInfo);
        }
    }


    private int BumpDisplayCounter = 160;
    private static int BumpStatus = e_rtn.Pass;
    public static int getBumpDetectionResult() {
        return BumpStatus;
    }


    // Declare constants
    private final static int Statics = 0, Dynamics = 1;
    private final static float DropIR_Dist_Kidnap = 0.150f; // 0.15 (m)
    private final float Threshold_MotorPWMSingle = 2300;
    private final float Threshold_MotorPWMBoth = 2100;
    private final float[][] Threshold_MotorPWM = new float[][]{{600, 750, 500, 500}, {1500, 1500, 1900, 1900}};   // [Statics/Dynamics][Yaw/Pitch/Left/Right]
    private final float[] TH_BumpSonar = {0.30f, 0.30f, 0.30f, 0.20f, 0.20f};   // Order: FL / FC / FR / Left / Right (/ Rear)
    private final float TH_BumpVirtualBump = 0.15f;                             // DropIR_Dist_R45, DropIR_Dist_L45

    private int Counter_StaticPWMNeck = 0, Counter_StaticPWMWheel = 0, Counter_DynamicPWMNeck = 0, Counter_DynamicPWMWheel = 0;
    private byte BumpCandidate = 0, SonarCandidate = 0, VirtualBumpCandidate = 0;
    /**
     * Check the following cases, Kidnap, OverProtection,
     * Bumping Detection:
     * @param mSensorStatus
     * @param mSensorData
     * @return
     */
    public int BumpCalculation(int[] mSensorStatus, float[] mSensorData) {
        int Status = e_rtn.Initial;

        // Initialization: shift one bit for the SonarCandidate and VirtualBumpCandidate (Only consider vel==0 ???)
        BumpCandidate = (byte) (BumpCandidate >>> 1);
        SonarCandidate = (byte) (SonarCandidate >>> 1);
        VirtualBumpCandidate = (byte) (VirtualBumpCandidate >>> 1);

        if ( checkKidnap(mSensorData) ) {                   // Kidnap
            Status = e_rtn.BumpDetect_Kidnap;
        } else if ( checkOverProtection(mSensorStatus) ) {  // OverLoad, OverCurrent, OverTemperature
            Status = e_rtn.BumpDetect_OverProtection;
        } else if ( mSensorData[e_Sensor.RefSpeed_LeftWheel]==0 && mSensorData[e_Sensor.RefSpeed_RightWheel]==0 ) {     // Static state
            // Clear dynamic counters
            Counter_DynamicPWMNeck = Counter_DynamicPWMWheel = 0;
            Status = checkStaticPWM(mSensorData);
        } else {    // ( mSensorData[e_Sensor.RefSpeed_LeftWheel]!=0 || mSensorData[e_Sensor.RefSpeed_RightWheel]!=0 ) {     // Dynamics
            // Clear static counters
            Counter_StaticPWMNeck = Counter_StaticPWMWheel = 0;
            Status = analizeNeuralNetwork(mSensorData);
        }


        // Post-processing for displaying the result on the screen
        if ( Status < e_rtn.Initial) {
            BumpStatus = Status;
            BumpDisplayCounter = 0;
        } else if ( BumpDisplayCounter<=150 ) {    // Pass, 150*20 = 3000 msec
            BumpDisplayCounter++;
        } else {
            BumpStatus = e_rtn.Pass;
        }

        // Log.i(TAG, String.format("Counter=%d, Status=%d, BumpStatus = %d", BumpDisplayCounter, Status, BumpStatus));
        return Status;
    }


    /**
     *  Check if all distances of L70/R70/B60 are larger than 150 mm, then kidnap is triggered.
     */
    private boolean checkKidnap(float[] mSensorData) {
        if ( mSensorData[e_Sensor.DropIR_Dist_L70]> DropIR_Dist_Kidnap && mSensorData[e_Sensor.DropIR_Dist_R70]> DropIR_Dist_Kidnap && mSensorData[e_Sensor.DropIR_Dist_B60]> DropIR_Dist_Kidnap )
            return true;
        else
            return false;
    }

    /**
     * Check OCP, OLP, OTP status in mSensorStatus[]; The corresponding OCP/OLP/OTP status are defined in e_Status.java
     * @return
     */
    private boolean checkOverProtection(int[] mSensorStatus) {
        if ( (mSensorStatus[e_Status.CurrentFlag]!=0) || (mSensorStatus[e_Status.TempFlag]!=0))     // OCP / OLP / OTP
            return true;
        else
            return false;
    }



    private int analizeNeuralNetwork(float[] mSensorData) {

        int result = checkDynamicPWM(mSensorData);
        if ( result>e_rtn.Initial && ( checkSonarCase(mSensorData) || checkVirtualBumpCase(mSensorData) ||
                mSensorData[e_Sensor.MotorPWM_LeftWheel]>Threshold_MotorPWM[Dynamics][e_MotorNo.Wheel_L] || mSensorData[e_Sensor.MotorPWM_RightWheel]>Threshold_MotorPWM[Dynamics][e_MotorNo.Wheel_R]) ) {

            if ( ANNEstimation(mSensorData)>0 )
                BumpCandidate |= 0x10;
            if ( sumBytes(BumpCandidate) )
                result = e_rtn.BumpDetect_Bump;
        }

        return result;
    }


    private int checkStaticPWM(float[] mSensorData) {
        // 1. Over current for a while -> Warning!
        if ( Math.abs(mSensorData[e_Sensor.MotorPWM_Yaw])>Threshold_MotorPWM[Statics][e_MotorNo.NeckYaw] || Math.abs(mSensorData[e_Sensor.MotorPWM_Pitch])>Threshold_MotorPWM[Statics][e_MotorNo.NeckPitch])
            Counter_StaticPWMNeck++;
        else
            Counter_StaticPWMNeck = 0;
        if ( Math.abs(mSensorData[e_Sensor.MotorPWM_LeftWheel])>Threshold_MotorPWM[Statics][e_MotorNo.Wheel_L] || Math.abs(mSensorData[e_Sensor.MotorPWM_RightWheel])>Threshold_MotorPWM[Statics][e_MotorNo.Wheel_R])
            Counter_StaticPWMWheel++;
        else
            Counter_StaticPWMWheel = 0;

        int result = e_rtn.Pass;
        if ( Counter_StaticPWMWheel>=5 )
            result = e_rtn.BumpDetect_StaticOverPWMWheel;
        else if ( Counter_StaticPWMNeck>=5 ) {
            result = e_rtn.BumpDetect_StaticOverPWMNeck;
        }
        return result;
    }

    // Replace the status with moving average or average (3 mean values)
    private int checkDynamicPWM(float[] mSensorData) {

        // 1. Over current for a while -> Warning!
        if ( Math.abs(mSensorData[e_Sensor.MotorPWM_Yaw])>Threshold_MotorPWM[Dynamics][e_MotorNo.NeckYaw] || Math.abs(mSensorData[e_Sensor.MotorPWM_Pitch])>Threshold_MotorPWM[Dynamics][e_MotorNo.NeckPitch])
            Counter_DynamicPWMNeck++;
        else
            Counter_DynamicPWMNeck = 0;

        if ( (Math.abs(mSensorData[e_Sensor.MotorPWM_LeftWheel])>Threshold_MotorPWMBoth && Math.abs(mSensorData[e_Sensor.MotorPWM_RightWheel])>Threshold_MotorPWMBoth) ||
             (Math.abs(mSensorData[e_Sensor.MotorPWM_LeftWheel])>Threshold_MotorPWMSingle || Math.abs(mSensorData[e_Sensor.MotorPWM_RightWheel])>Threshold_MotorPWMSingle) )
            Counter_DynamicPWMWheel++;
        else
            Counter_DynamicPWMWheel = 0;

        int result = e_rtn.Pass;
        if ( Counter_DynamicPWMWheel>=5 )
            result = e_rtn.BumpDetect_DynamicOverPWMWheel;
        else if ( Counter_DynamicPWMNeck>=5 )
            result = e_rtn.BumpDetect_DynamicOverPWMNeck;

        return result;
    }

    /**
     * 5 bits (sample times) are used to determine the bumping candidate. Note that SonarCandidate is possibly update to 0x10 only when Ref. vel!=0
     * @param mSensorData
     * @return
     */
    private boolean checkSonarCase(float[] mSensorData) {

        for (int i = 0; i<TH_BumpSonar.length; i++) {
            if ( mSensorData[e_Sensor.Sonar_FL+i]<TH_BumpSonar[i] ) {
                SonarCandidate |= 0x10;
                break;
            }
        }

        if ( SonarCandidate != 0 )  return true;
        else return false;
    }

    private boolean checkVirtualBumpCase(float[] mSensorData) {

        if ( mSensorData[e_Sensor.DropIR_Dist_L45]<TH_BumpVirtualBump || mSensorData[e_Sensor.DropIR_Dist_R45]<TH_BumpVirtualBump )
            VirtualBumpCandidate |= 0x10;

        if ( VirtualBumpCandidate != 0 ) return true;
        else                             return false;
    }


    // ===== NEURAL NETWORK CONSTANTS =====
    // mapminmax : y = gain * (x + xoffset) + ymin , in which gain = (ymax-ymin)/(xmax-xmin)
    double[] xoffset = {-12.773, -17.03, -1.326, -2.182, -0.26, -0.214, -1921, -2638, -0.311, -0.16};
    double[] gain = {0.0815162013450173, 0.0542799761168105, 0.848896434634975, 0.454648783814503, 2.6281208935611, 2.7972027972028, 0.000362253214997283, 0.000320615581917281, 0.351802990325418, 0.342114266164899};
    double ymin = -1;     // Add the bias (ymin) to input

    // Layer 1
    double[] b1 = {-0.92571547995197168, -1.5756530526790851, -0.019940448221128053, -0.41951187880664242, -0.76312431944390358, 1.2996667260035624, -0.066964048258238984, 0.7747368096780286, -1.1137981334554561, 2.1139944931968584};
    double[][] IW1_1 = {{2.1084661298510881, 0.42980066900342406, -5.931069201541777, -0.067304372077480898, -0.76882688145624589, -0.4451517732409776, 0.95316739048125765, 0.82538712319943519, -0.02231089211606568, -0.02991073774085154},
            {0.028046997262747966, -1.1731096544200748, -0.31698986630642867, -0.90437161389661735, -1.4222453703574724, 0.53421699678989154, 1.6064767404651235, -1.0840771099250162, 2.3696214152402457, -1.5019841264382294},
            {0.60682943286910207, -0.13655955453218688, 0.30309587710311764, -2.4408283565165911, -0.98886189937887914, 3.2431656033658092, -1.3795915905739426, -0.69002832717567752, -0.42407082319494438, -1.1800990120270733},
            {0.04165026643705546, -0.45475263810805078, 0.30739832807665718, -2.2560653445007119, 1.4243672219576686, 1.9767232218843438, 1.4564913526142187, 0.67419289607759514, -1.3839784837449034, 0.65523663904856277},
            {0.74958007569733731, 0.19336160506624578, 5.4200560826096655, -0.1262593080847402, -0.23288562620655062, 0.74200791975857849, 1.2120324944155048, -0.34262585151966496, 0.99012857106092589, 0.69334679145634093},
            {2.3484748652453731, 1.5772314863554353, -1.0123029649022988, -0.41906748044998204, -1.4680162480842323, 0.42885379483615754, 3.3706038267485168, -1.162904494121511, 0.78587606809158672, -1.7345752426941261},
            {-0.086649194304721011, 0.26712879716582805, 5.047362858951006, -0.48260132022707974, -0.29019966496872474, 1.1415754853160087, -2.2731764879751672, -1.6883798117749231, -0.23645014370725151, -0.57495885548713765},
            {0.34628545135395866, -0.23704161823897038, -0.89475087097632611, -0.2524347170888907, 0.4787324014374969, 0.61399515542965644, 0.45098152409368802, -1.0289937474884074, -0.44277932708567741, -1.4065819674130089},
            {-0.67988605460835305, 0.1670620138738991, 0.46493094857784839, 0.48980229902712363, -0.43088386018951985, -0.69457299348574775, -0.42029405302874784, -0.39310647079607136, 0.28031866011430534, 1.2347112213198266},
            {0.15185841816161258, -0.13549825552645001, -0.28667529505390466, 1.0858360499272388, 0.73379296047447184, -0.42583945847741972, 0.77326095282592311, -0.051285036613867394, -0.016482256358801291, -0.16141556765581655}};

    // Layer 2
    double[] b2 = {-2.1047546875196259, 1.698104471651626, 0.44008982257039331, -0.32814124367611164};
    double[][] LW2_1 = {{-2.7905072707587535, -1.8112846653926895, 1.3282321167608047, -1.2749517175472254, -4.0086323759706444, 3.3246428644162664, 0.958232597203593, -0.72671688274158242, -0.34387984929303722, -0.59479482009983253},
            {-1.7544916129818227, 2.3360438731393498, -4.1188400475302078, -0.84551373530773988, 1.4524944216917097, -4.3043973383897338, -0.94557215057404631, -1.5763513648930747, -0.23290765846903611, 1.375201308024286},
            {3.4078987517507207, -0.16578840866560624, -1.0918820542752838, 2.3189776658803982, 0.0011291021600324613, -0.8242732073853366, 3.5360501098149646, 0.43196450459060753, -0.87632030757516088, 0.0046647548231284822},
            {0.4701005773370352, -1.3418621410159768, 4.4964034350134989, -1.4621222443179296, 0.99134664725643873, 0.43560427373852628, -2.9678939934332766, -0.048480400524517388, 0.058927865717573601, -1.4662629922201431} };
    int Neuron = 10;
    int QIn = 10;       // x1.length() ;
    int QOut = 4;       //
    float ANNThreshold = 0.9f;
    /**
     * Neural Network
     * @param mSensorData
     * @return
     */

    private float ANNEstimation(float[] mSensorData) {
        // Input 1 by data pre-processing
        int y = 0;
        float[] x1 = {  mSensorData[e_Sensor.AccelBody_Y], mSensorData[e_Sensor.AccelBody_Z], mSensorData[e_Sensor.GyroBody_Y], mSensorData[e_Sensor.GyroBody_Z],
                mSensorData[e_Sensor.RefSpeed_LeftWheel], mSensorData[e_Sensor.RefSpeed_RightWheel], mSensorData[e_Sensor.MotorPWM_LeftWheel], mSensorData[e_Sensor.MotorPWM_RightWheel],
                mSensorData[e_Sensor.MotorCurrent_LeftWheel], mSensorData[e_Sensor.MotorCurrent_RightWheel]};
        double[] xp1 = mapminmax_apply(x1);

        // Layer 1,
        double[] a1 = tansig_apply(xp1);

        // Layer 2 and output y1
        double[] y1 = softmax_apply(a1);

        for (int i=1; i<4; i++) {
            if ( y1[i] > ANNThreshold ) {
                y = i;
                break;
            }
        }

        return y;
    }


    private double[] mapminmax_apply(float[] x1) {
        double[] xp1 = new double[]{0};
        for (int i = 0; i<QIn; i++)
            xp1[i] = gain[i] * (x1[i] + xoffset[i]) + ymin;

        return xp1;
    }


    private double[] tansig_apply(double[] xp1) {
        double product = 0;
        double[] a1 = new double[]{0};

        for (int i = 0; i<Neuron; i++) {
            for (int j = 0; j<QIn; j++)
                product += IW1_1[i][j]*xp1[j];
            a1[i] = 2 / (1 + Math.exp(-2*(product + b1[i]))) - 1 ;
        }
        return a1;
    }


    private double[] softmax_apply(double[] a1) {
        double product = 0;
        double[] a2 = new double[]{0};

        for (int i = 0; i<QOut ; i++) {
            for (int j = 0; j<Neuron; j++)
                product += LW2_1[i][j]*a1[j];
            a2[i] = product + b2[i];
        }
        return a2;
    }


    private boolean sumBytes(int mBumpCandidate) {
        int size = 5, sum = 0;
        for (int i = 1; i<=size; i++)
            sum += (mBumpCandidate>>i) & 0x01;

        if (sum>=4) return true;
        else return false;
    }
}
