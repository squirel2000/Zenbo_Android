package com.asus.robot.motionservice.control;

import android.content.ContentResolver;
import android.content.Context;
import android.database.Cursor;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.net.Uri;
import android.os.Environment;
import android.os.ParcelFileDescriptor;
import android.provider.MediaStore;
import android.util.Log;

import com.asus.robot.motionservice.control.Class.Path2D;
import com.asus.robot.motionservice.control.Class.Pose2D;
import com.asus.robot.motionservice.control.Class.Section;
import com.asus.robot.motionservice.control.Class.SessionID;
import com.asus.robot.motionservice.control.Class.SubmapID;
import com.asus.robot.motionservice.control.Constant.e_AvoidMode;
import com.asus.robot.motionservice.control.Constant.e_rtn;
import com.asus.robotmap.PathSection;
import com.asus.robotmap.RobotMap;
import com.asus.transformation.Motion2DPose;

import java.io.File;
import java.io.FileDescriptor;
import java.io.FileInputStream;
import java.io.FileNotFoundException;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.List;

/**
 * Created by Asus on 2016/10/2.
 */

public class AstarPathPlanning {
    private final static String TAG = "AstarPathPlanning";

    static {
        System.loadLibrary("Asusdriver");
        Log.i(TAG, "Finish load Library in AstarPathPlanning ......");
    }

    private Context context;

    // Motion control for the neck joint and the wheel base
    // private native int NativeReloadMapFile();                         // Initialization: Load the specific-action file
    private native int[] NativeGoFromAToB2(int initPose[], int targetPose[], String FilePath);
    private native int[] NativeGetCorrectedDoorOrientation(int initPose[], int targetPose[], int table[][]);
    private native int[] NativeGoFromAToB3(int initPose[], int targetPose[], int table[][]);

    private final static float AwayDoorDistance = 0.4f;     // (m)
    private final static float gridWidth = 0.05f;           // (m)

    private Pose2D start;
    private SubmapID SubmapA;
    private SessionID SessionA;
    private Pose2D target;
    private SubmapID SubmapB;
    private SessionID SessionB;
    private List<Path2D> LocalSegPath = new ArrayList<>();
    private List<Path2D> RelSegPath = new ArrayList<>();
    private static final int BMP_WIDTH_OF_TIMES = 4;
    private static final int BYTE_PER_PIXEL = 3;
    private ArrayList<Uri> UriList = new ArrayList<>();

    public Context getContext() {
        return context;
    }
    public void setContext(Context context) {
        Log.i(TAG,String.format("Context: %s", context));
        this.context = context;
    }

    public AstarPathPlanning() {
    }

    public AstarPathPlanning(SessionID SessionA, SubmapID SubmapA, Pose2D start, SessionID SessionB, SubmapID SubmapB, Pose2D target) {
        this.SessionA = SessionA;
        this.SubmapA = SubmapA;
        this.start = start;
        this.SessionB = SessionB;
        this.SubmapB = SubmapB;
        this.target = target;
    }

    public void setAstarPathPlanning(SessionID SessionA, SubmapID SubmapA, Pose2D start, SessionID SessionB, SubmapID SubmapB, Pose2D target){
        this.SessionA = SessionA;
        this.SubmapA = SubmapA;
        this.start = start;
        this.SessionB = SessionB;
        this.SubmapB = SubmapB;
        this.target = target;
    }

    public void setUriList(ArrayList<Uri> uri){
        UriList.clear();
        for(int i = 0; i < uri.size(); i++){
            Log.i(TAG,String.format("uri[%d]: %s", i, uri.get(i)));
        }
        UriList = uri;
        for(int i = 0; i < UriList.size(); i++){
            Log.i(TAG,String.format("UriList[%d]: %s", i, UriList.get(i)));
        }
    }


    public List<Path2D> getRelSegPath() {
        return this.RelSegPath;
    }

    // CV team will provide this API
    private List<Section> shortestPath(SessionID sessionA, SubmapID submapA, Pose2D PoseA, SessionID sessionB, SubmapID submapB, Pose2D PoseB) {
        Log.i(TAG, "API, shortestPath, provided by CV team.");
        List<Section> arrSection = new ArrayList<>();
        arrSection.add(new Section(new SessionID(1), new SubmapID(1), new Pose2D(3.00f, 3.00f, (float) Math.toRadians(0)), new Pose2D(2.55f, 0.35f, (float) Math.toRadians(-45))));
        arrSection.add(new Section(new SessionID(1), new SubmapID(2), new Pose2D(0.55f, 2.00f, (float) Math.toRadians(90)), new Pose2D(5.45f, 2.00f, (float) Math.toRadians(90))));
        arrSection.add(new Section(new SessionID(1), new SubmapID(3), new Pose2D(3.95f, 2.25f, (float) Math.toRadians(-60)), new Pose2D(2.00f, 2.00f, (float) Math.toRadians(0))));
        return arrSection;
    }


    public int calculatePathFromAToB() {
        int result = e_rtn.Initial;
        RelSegPath.clear();
        Log.i(TAG,String.format("calculatePathFromAToB"));
        if (start.x < 0 || start.y < 0)             result = e_rtn.StartPointOutOfMap;
        else if (target.x < 0 || target.y < 0)      result = e_rtn.EndPointOutOfMap;
        else if ( SessionA.ID != SessionB.ID )      result = -200;      // Non-sense for path finding but not define yet.
        else if ( SubmapA.ID==SubmapB.ID ) {
            if ((Math.abs(target.x - start.x) < gridWidth) && (Math.abs(target.y - start.y) < gridWidth)) {
                RelSegPath.add( rotateAxes(new Path2D(target.x, target.y, target.theta, e_AvoidMode.Normal), start) );
                result = e_rtn.Pass;
            } else {
                result = executeAstarAlgorithm(start, target, SubmapA, SessionA);    // (mm, mm, 0.1 deg)
                if ( result>e_rtn.Initial ) {
                    for (int i = 0; i<LocalSegPath.size(); i++)
                        RelSegPath.add( rotateAxes(LocalSegPath.get(i), start) );
                }
            }
        } else {    // Pass through more than 2 sub-maps
			
//            List<Section> arrSection = shortestPath(SessionA, SubmapA, start, SessionB, SubmapB, target);
            RobotMap mRobotMap = new RobotMap.Builder().build(getContext());
            mRobotMap.loadMapCreatedBySLAMService();
            List<Section> arrSection = PathSection2Section(mRobotMap.computePathSections(SessionA.ID, SubmapA.ID, Pose2D2Motion2DPose(start), SessionB.ID, SubmapB.ID, Pose2D2Motion2DPose(target)));
            for(int i = 0;i < arrSection.size(); i++){
                Log.i(TAG,String.format("arrSection(%d): StartPose(%3.3f, %3.3f, %3.3f) and TargetPose(%3.3f, %3.3f, %3.3f)", i, arrSection.get(i).start.x, arrSection.get(i).start.y, arrSection.get(i).start.theta
                        , arrSection.get(i).target.x, arrSection.get(i).target.y, arrSection.get(i).target.theta));
            }
            //Modified arrSection here
            arrSection = getCorrectedDoorOrientation(arrSection);
            result = calculateRelSegPath(arrSection);
        }

        return result;
    }

    private Motion2DPose Pose2D2Motion2DPose(Pose2D a){
        return new Motion2DPose(a.x, a.y, a.theta);
    }

    private Pose2D Motion2DPose2Pose2D(Motion2DPose a){
        return new Pose2D((float)a.tx, (float)a.ty, (float)a.theta);
    }

    private List<Section> PathSection2Section(List<PathSection> a){
        List<Section> arrSection  = new ArrayList<>();
        for(int i = 0; i < a.size(); i++){
            SessionID mSession = new SessionID(a.get(i).getSessionId());
            SubmapID mSubmap = new SubmapID(a.get(i).getSubmapId());
            Section mSection = new Section(mSession, mSubmap, Motion2DPose2Pose2D(a.get(i).getStartPose()), Motion2DPose2Pose2D(a.get(i).getEndPose()));
            arrSection.add(mSection);
        }
        return arrSection;
    }

    private List<Section> getCorrectedDoorOrientation(List<Section> mArrSection){
        int result[] = null;
        String FilePath;
        int[] Start, Target;
        for(int i = 0; i < mArrSection.size(); i++){
//            FilePath = Environment.getExternalStorageDirectory() + File.separator + "submap_" + Integer.toString(mArrSection.get(i).session.ID) + "_" + Integer.toString(mArrSection.get(i).submap.ID) + ".bmp";
//            FilePath = Environment.getExternalStorageDirectory() + File.separator + Integer.toString(mArrSection.get(i).session.ID) + "_" + Integer.toString(mArrSection.get(i).submap.ID) + ".bmp";
            // maybe check points in here
            if (mArrSection.get(i).start.x == 0 || mArrSection.get(i).start.y == 0) {
                Start = new int[]{ Math.round(mArrSection.get(i).start.x / gridWidth), Math.round(mArrSection.get(i).start.y / gridWidth), Math.round(mArrSection.get(i).start.theta*1000)};     // int Start[] = {(int) xA, (int) yA, (int) thetaA}; //
            } else {
                Start = new int[]{Math.round(mArrSection.get(i).start.x / gridWidth) - 1, Math.round(mArrSection.get(i).start.y / gridWidth) - 1, Math.round(mArrSection.get(i).start.theta*1000)};     // int Start[] = {(int) xA, (int) yA, (int) thetaA}; //
            }
            if (mArrSection.get(i).target.x == 0 || mArrSection.get(i).target.y == 0) {
                Target = new int[]{Math.round(mArrSection.get(i).target.x / gridWidth), Math.round(mArrSection.get(i).target.y / gridWidth), Math.round(mArrSection.get(i).target.theta*1000)};     // int Target[] = {(int) xB, (int) yB, (int) thetaB};
            } else {
                Target = new int[]{Math.round(mArrSection.get(i).target.x / gridWidth) - 1, Math.round(mArrSection.get(i).target.y / gridWidth) - 1, Math.round(mArrSection.get(i).target.theta*1000)};     // int Target[] = {(int) xB, (int) yB, (int) thetaB};
            }
            Log.i(TAG,String.format("mArrSection(%d): StartPose(%d, %d, %d) and TargetPose(%d, %d, %d)", i, Start[0], Start[1], Start[2], Target[0], Target[1], Target[2]));
            result = NativeGetCorrectedDoorOrientation(Start, Target, UriToMapTable(UriList, mArrSection.get(i).session, mArrSection.get(i).submap));
            if(result[0] < e_rtn.Initial){
                Log.i(TAG,String.format("Error happened: %d",result[0]));
            }else{
                if(result[1] != 1 && i > 0){
                    mArrSection.get(i).start.theta = (float) (mArrSection.get(i).start.theta + Math.PI);
                    if(mArrSection.get(i).start.theta > 2*Math.PI){
                        mArrSection.get(i).start.theta = (float) (mArrSection.get(i).start.theta - 2*Math.PI);
                    }
                    Log.i(TAG,String.format("Submap_%d_%d: StartPose.theta is wrong! It should be %3.3f", mArrSection.get(i).session.ID, mArrSection.get(i).submap.ID, mArrSection.get(i).start.theta));
                }
                if(result[2] != 1 && i < mArrSection.size()-1){
                    mArrSection.get(i).target.theta = (float) (mArrSection.get(i).target.theta + Math.PI);
                    if(mArrSection.get(i).target.theta > 2*Math.PI){
                        mArrSection.get(i).target.theta = (float) (mArrSection.get(i).target.theta - 2*Math.PI);
                    }
                    Log.i(TAG,String.format("Submap_%d_%d: TargetPose.theta is wrong! It should be %3.3f", mArrSection.get(i).session.ID, mArrSection.get(i).submap.ID, mArrSection.get(i).target.theta));
                }
            }
        }
        return mArrSection;
    }

	
    /**
     * Plan the shortest route, in case the start and target points are located in different sub-maps, that is, mSection.size()>=2
     * @param mSection
     * @return
     */
    // List<Section> list = new ArrayList<Section>();
    private int calculateRelSegPath(List<Section> mSection) {
        float AlignedAngle;
        int result = e_rtn.Initial;

        Pose2D BasePose = new Pose2D(0, 0, 0);
        Pose2D subStartPosInner = new Pose2D();
        Pose2D subTargetPosInner = new Pose2D();
        Pose2D subTargetPosOuter = new Pose2D(0, 0, 0);

        for (int index=0; index<mSection.size(); index++) {   // Since the first and last section are designed for start and target points respectively

            // The starting point/pose of each section
            if ( index == 0 ) { // AlignedAngle = 0;
                BasePose.setPose2D(0, 0, 0);
                subStartPosInner.setPose2D( mSection.get(index).start.x, mSection.get(index).start.y, mSection.get(index).start.theta );            // Pose2D subStartPoseInner = mSection.
            } else {
                AlignedAngle = alignTwoDoors(mSection.get(index-1).target.theta, mSection.get(index).start.theta);
                float temp = BasePose.theta;
                BasePose.setPose2D(RelSegPath.get(RelSegPath.size()-1).x, RelSegPath.get(RelSegPath.size()-1).y, (BasePose.theta + AlignedAngle));
                // Log.i(TAG, String.format("(%d) BasePose(%.3f, %.3f, %.3f) (BasePose.theta + AlignedAngle) = (%.3f + %.3f)", index, BasePose.x, BasePose.y, Math.toDegrees(BasePose.theta), Math.toDegrees(temp), Math.toDegrees(AlignedAngle)));
                subStartPosInner.shiftDoor(mSection.get(index).start, -AwayDoorDistance, -1);    //
            }

            // The target point/pose of each section
            if ( index != mSection.size()-1 ) {
                subTargetPosInner.shiftDoor(mSection.get(index).target, -AwayDoorDistance, 1);
                subTargetPosOuter.shiftDoor(mSection.get(index).target, AwayDoorDistance,  1);
                result = executeAstarAlgorithm(subStartPosInner, subTargetPosInner, mSection.get(index).submap, mSection.get(index).session);

                if ( result>e_rtn.Initial ) {  // Check if the paths are found
                    Pose2D relPose = Pose2D.sub(subTargetPosOuter, subStartPosInner);
                    LocalSegPath.add(new Path2D(relPose.x, relPose.y, relPose.theta, e_AvoidMode.Corridor));    // Pass through the door only if ( index != mSection.size()-1 )
                } else {
                    break;
                }
            } else {    // ( index == mSection.size()-1 ) , the last/target point, in which    subTargetPosInner = mSection.get(index).target
                subTargetPosInner.setPose2D(mSection.get(index).target.x, mSection.get(index).target.y, mSection.get(index).target.theta);
                result = executeAstarAlgorithm(subStartPosInner, subTargetPosInner, mSection.get(index).submap, mSection.get(index).session);
                if ( result<=e_rtn.Initial ) {
                    break;
                }
            }

            // Log.i(TAG, String.format("subStartPoseInner (%.3f, %.3f, %.3f)", subStartPosInner.x, subStartPosInner.y, Math.toDegrees(subStartPosInner.theta)));
            // Log.i(TAG, String.format("subTargetPoseInner (%.3f, %.3f, %.3f)", subTargetPosInner.x, subTargetPosInner.y, Math.toDegrees(subTargetPosInner.theta)));
            // Log.i(TAG, String.format("subTargetPoseOuter (%.3f, %.3f, %.3f)", subTargetPosOuter.x, subTargetPosOuter.y, Math.toDegrees(subTargetPosOuter.theta)));
            for (int i=0; i<LocalSegPath.size(); i++) {
                Path2D tempPath2D = transformCoordToBase(LocalSegPath.get(i), BasePose);
                Log.i(TAG, String.format("SubmapID: %d, LocalSegPath: %.3f, %.3f, %.3f  -> %.3f, %.3f, %.3f", index, LocalSegPath.get(i).x, LocalSegPath.get(i).y, Math.toDegrees(LocalSegPath.get(i).theta), tempPath2D.x, tempPath2D.y, Math.toDegrees(tempPath2D.theta)));
                RelSegPath.add(tempPath2D);
            }

        }

        for (int i=0; i<RelSegPath.size(); i++) {
            RelSegPath.set(i, rotateAxes(RelSegPath.get(i), new Pose2D(0, 0, mSection.get(0).start.theta)));
            Log.i(TAG, String.format("(%d) %.3f, %.3f, %.3f ", i, RelSegPath.get(i).x, RelSegPath.get(i).y, RelSegPath.get(i).theta));
        }


        return result;
    }



    private Path2D rotateAxes(Path2D OldPath, Pose2D BasePose) {        // Rotational matrix = [cos(theta) sin(theta); -sin(theta) cos(theta)]
        return new Path2D(  (float) ( Math.cos(BasePose.theta)*OldPath.x + Math.sin(BasePose.theta)*OldPath.y),
                            (float) (-Math.sin(BasePose.theta)*OldPath.x + Math.cos(BasePose.theta)*OldPath.y),
                            OldPath.theta - BasePose.theta, OldPath.Mode);
    }


    /**
     * Transform the pose including translation and rotation with respect to the base pose, BasePose
     */
    private Path2D transformCoordToBase(Path2D OldPath, Pose2D BasePose) {        // Rotational matrix = [cos(theta) -sin(theta); sin(theta) cos(theta)]
        return new Path2D(  (float) (Math.cos(BasePose.theta)*OldPath.x - Math.sin(BasePose.theta)*OldPath.y + BasePose.x),
                            (float) (Math.sin(BasePose.theta)*OldPath.x + Math.cos(BasePose.theta)*OldPath.y + BasePose.y),
                            OldPath.theta - BasePose.theta, OldPath.Mode);
    }


    /**
     * Align two maps by rotating the direction of door 2 to match the heading direction of door 1, in which the heading direction is defined as towards outside of the door
     * @param AngleOfDoor1 the heading direction of the door is defined as outside
     * @param AngleOfDoor2
     * @return AlignedAngle
     */
    private float alignTwoDoors(float AngleOfDoor1, float AngleOfDoor2) {
        return (float) (AngleOfDoor1 - (AngleOfDoor2-Math.PI)); //
    }


    /**
     * Only create for testing.
     * @param mInitPose
     * @param mTargetPose
     * @param mSubmap
     * @param mSession
     * @return
     */
    private int executeAstarAlgorithm2(Pose2D mInitPose, Pose2D mTargetPose, SubmapID mSubmap, SessionID mSession) {
        float Mode = e_AvoidMode.Normal;
        LocalSegPath.clear();

        LocalSegPath.add(new Path2D((mTargetPose.x - mInitPose.x)/2, (mTargetPose.y - mInitPose.y)/2 + 0.1f, (mTargetPose.theta - mInitPose.theta)/2, Mode));
        LocalSegPath.add(new Path2D((mTargetPose.x - mInitPose.x), (mTargetPose.y - mInitPose.y), (mTargetPose.theta - mInitPose.theta), Mode) );
        return e_rtn.Pass;
    }


    private int executeAstarAlgorithm(Pose2D mStart, Pose2D mTarget, SubmapID mSubmap, SessionID mSession) {
        // For the A* path-finding, the basic unit used in algorithm is (grid, grid) instead of (mm, mm)
        int FailMap = -4452, ResetStartPoint = 123456789, EndPointOutOfMap = 135792468, ResetEndPoint = -123456789, StartPointOutOfMap = -135792468;
        int[] Start, Target;
        int result = e_rtn.Initial;
        LocalSegPath.clear();


        if (mStart.x == 0 || mStart.y == 0) {
            Start = new int[]{ Math.round(mStart.x / gridWidth), Math.round(mStart.y / gridWidth)};     // int Start[] = {(int) xA, (int) yA, (int) thetaA}; //
        } else {
            Start = new int[]{Math.round(mStart.x / gridWidth) - 1, Math.round(mStart.y / gridWidth) - 1};     // int Start[] = {(int) xA, (int) yA, (int) thetaA}; //
        }
        if (mTarget.x == 0 || mTarget.y == 0) {
            Target = new int[]{Math.round(mTarget.x / gridWidth), Math.round(mTarget.y / gridWidth)};     // int Target[] = {(int) xB, (int) yB, (int) thetaB};
        } else {
            Target = new int[]{Math.round(mTarget.x / gridWidth) - 1, Math.round(mTarget.y / gridWidth) - 1};     // int Target[] = {(int) xB, (int) yB, (int) thetaB};
        }
        Log.i(TAG, String.format("getAstarPath From (%d, %d, %.3f deg) to (%d, %d, %.3f deg)", Start[0], Start[1], Math.toDegrees(mStart.theta), Target[0], Target[1], Math.toDegrees(mTarget.theta)) );

//        String FilePath = Environment.getExternalStorageDirectory() + File.separator + Integer.toString(mSession.ID) + "_" + Integer.toString(mSubmap.ID) + ".bmp";

        // Check if the sub-map.bmp is existed or not. If not, load the bitmap and save it as the sub-map.bmp
//        int[] gridPath = null;
        int[] gridPath = NativeGoFromAToB3(Start, Target, UriToMapTable(UriList, mSession, mSubmap));
//        try {
//            if(checkBitmapExist(mSubmap, mSession)){
//                gridPath  = NativeGoFromAToB3(Start, Target, UriToMapTable(uri));  // relative path reference to (xA, yA, thetaA) instead of global position
//            }
//            else{
//                result = e_rtn.NoSLAMMap;
//            }
//        } catch (IOException e) {
//            e.printStackTrace();
//        }

        // Check the points if not in the map or in the obstacle
        if (gridPath == null) {
            if(result != e_rtn.NoSLAMMap){
                Log.i(TAG, String.format("No route found from (%d, %d, %3.3f) to (%d, %d, %3.3f)!", Start[0], Start[1], mStart.theta, Target[0], Target[1], mTarget.theta));
                result = e_rtn.NoRoute;
            }
        } else if ( gridPath[0] == FailMap ) {
            result = e_rtn.FailLoadMap;
        } else if ( gridPath[0] == ResetStartPoint ) {
            result = e_rtn.ResetStartPoint;
        } else if ( gridPath[0] == ResetEndPoint ) {
            result = e_rtn.ResetEndPoint;
        } else if ( gridPath[0] == EndPointOutOfMap ) {
            result = e_rtn.EndPointOutOfMap;
        } else if ( gridPath[0] == StartPointOutOfMap ) {
            result = e_rtn.StartPointOutOfMap;
        } else {
            for (int index = 0; index < (gridPath.length/3); index++) {
                LocalSegPath.add(index, new Path2D( gridWidth * gridPath[index * 3], gridWidth * gridPath[index * 3 + 1], mTarget.theta, gridPath[index * 3 + 2]) );   // gridPath*0.05m))
                Log.i(TAG, String.format("X = %.3f(m), Y = %.3f(m), Theta = %.3f(rad), AvoidMode = %d", LocalSegPath.get(index).x, LocalSegPath.get(index).y, LocalSegPath.get(index).theta, (int) LocalSegPath.get(index).Mode));
            }
            result = e_rtn.Pass;

//                int Volume = (gridPath.length) / 3;
//                float[][] gridPathArray = new float[Volume][4];     // (x, y, theta, AvoidMode)
//                for (int index = 0; index < Volume; index++) {
//                    gridPathArray[index][0] = (float) (gridWidth * ( gridPath[index * 3] * Math.cos(mStart[2]) + gridPath[index * 3 + 1] * Math.sin(mStart[2])));   // gridPath*0.05m
//                    gridPathArray[index][1] = (float) (gridWidth * (-gridPath[index * 3] * Math.sin(mStart[2]) + gridPath[index * 3 + 1] * Math.cos(mStart[2])));
//                    gridPathArray[index][2] = mTarget[2] - mStart[2];    // radian
//                    gridPathArray[index][3] = (float) gridPath[index * 3 + 2];
//                    Log.i(TAG, String.format("X = %3.3f(mm), Y = %3.3f(mm), Theta = %3.3f(0.1deg), AvoidMode = %d", gridPathArray[index][0] * 1000, gridPathArray[index][1] * 1000, Math.toDegrees(gridPathArray[index][2]) * 10, (short) gridPathArray[index][3]));
//                }
        }
        return result;
    }

    private boolean checkBitmapExist(SubmapID mSubmap, SessionID mSession) throws IOException {

        boolean result = true;
        RobotMap mRobotMap = new RobotMap.Builder().build(getContext());
        mRobotMap.loadMapCreatedBySLAMService();
        // check sessionID and submapID are smaller than last sessionID and submapID
        if(mSession.ID > mRobotMap.getAllSessionIds().size() || mSubmap.ID > mRobotMap.getAllSubmapIds(mSession.ID).size()){
            result = false;
        }else{
//            String FilePath = Environment.getExternalStorageDirectory() + File.separator + "submap_" + Integer.toString(mSession.ID) + "_" + Integer.toString(mSubmap.ID) + ".bmp";
            String FilePath = Environment.getExternalStorageDirectory() + File.separator + Integer.toString(mSession.ID) + "_" + Integer.toString(mSubmap.ID) + ".bmp";
            File file = new File(FilePath);
            if(!file.exists()){
                Log.i(TAG,String.format("map does not exist in sdcard!"));
                Log.i(TAG,String.format("All Session: %d, All SubmapKey: %d", mRobotMap.getAllSessionIds().size()-1, mRobotMap.getAllSubmapIds(mRobotMap.getAllSessionIds().size()-1).size()));
                Bitmap mBitmap = mRobotMap.getDilatedCorrectedOccupancyGrid(mSession.ID, mSubmap.ID);
                result = saveBitmapToBMP(mBitmap, FilePath);
            }
        }
        return result;
    }

    private boolean saveBitmapToBMP(Bitmap mBitmap, String FilePath) throws IOException {

        if(mBitmap == null){
            return false;
        }

        if(FilePath == null){
            return false;
        }

        boolean isSaveSuccess = true;

        //image size
        int width = mBitmap.getWidth();
        int height = mBitmap.getHeight();

        //image dummy data size
        //reason : the amount of bytes per image row must be a multiple of 4 (requirements of bmp format)
        byte[] dummyBytesPerRow = null;
        boolean hasDummy = false;
        int rowWidthInBytes = BYTE_PER_PIXEL * width; //source image width * number of bytes to encode one pixel.
        if(rowWidthInBytes%BMP_WIDTH_OF_TIMES>0){
            hasDummy=true;
            //the number of dummy bytes we need to add on each row
            dummyBytesPerRow = new byte[(BMP_WIDTH_OF_TIMES-(rowWidthInBytes%BMP_WIDTH_OF_TIMES))];
            //just fill an array with the dummy bytes we need to append at the end of each row
            for(int i = 0; i < dummyBytesPerRow.length; i++){
                dummyBytesPerRow[i] = (byte)0xFF;
            }
        }

        //an array to receive the pixels from the source image
        int[] pixels = new int[width * height];

        //the number of bytes used in the file to store raw image data (excluding file headers)
        int imageSize = (rowWidthInBytes+(hasDummy?dummyBytesPerRow.length:0)) * height;
        //file headers size
        int imageDataOffset = 0x36;

        //final size of the file
        int fileSize = imageSize + imageDataOffset;

        //Android Bitmap Image Data
        pixels = dumpBitmapInfo(mBitmap);
//        orgBitmap.getPixels(pixels, 0, width, 0, 0, width, height);
//        for(int i = 0; i< width*height;i++){
//            Log.i(TAG,String.format("pixels[%d]: %d", i, pixels[i]));
//            try {
//                Thread.sleep(10);
//            } catch (InterruptedException e) {
//                e.printStackTrace();
//            }
//        }
        //ByteArrayOutputStream baos = new ByteArrayOutputStream(fileSize);
        ByteBuffer buffer = ByteBuffer.allocate(fileSize);

        /**
         * BITMAP FILE HEADER Write Start
         **/
        buffer.put((byte)0x42);
        buffer.put((byte)0x4D);

        //size
        buffer.put(writeInt(fileSize));

        //reserved
        buffer.put(writeShort((short)0));
        buffer.put(writeShort((short)0));

        //image data start offset
        buffer.put(writeInt(imageDataOffset));

        /** BITMAP FILE HEADER Write End */

        //*******************************************

        /** BITMAP INFO HEADER Write Start */
        //size
        buffer.put(writeInt(0x28));

        //width, height
        //if we add 3 dummy bytes per row : it means we add a pixel (and the image width is modified.
        buffer.put(writeInt(width+(hasDummy?(dummyBytesPerRow.length==3?1:0):0)));
        buffer.put(writeInt(height));

        //planes
        buffer.put(writeShort((short)1));

        //bit count
        buffer.put(writeShort((short)24));

        //bit compression
        buffer.put(writeInt(0));

        //image data size
        buffer.put(writeInt(imageSize));

        //horizontal resolution in pixels per meter
        buffer.put(writeInt(0));

        //vertical resolution in pixels per meter (unreliable)
        buffer.put(writeInt(0));

        buffer.put(writeInt(0));

        buffer.put(writeInt(0));

        /** BITMAP INFO HEADER Write End */

        int row = height;
        int col = width;
        int startPosition = (row - 1) * col;
        int endPosition = row * col;
        while( row > 0 ){
            for(int i = startPosition; i < endPosition; i++ ){
                buffer.put((byte)(pixels[i] & 0x000000FF));
                buffer.put((byte)((pixels[i] & 0x0000FF00) >> 8));
                buffer.put((byte)((pixels[i] & 0x00FF0000) >> 16));
            }
            if(hasDummy){
                buffer.put(dummyBytesPerRow);
            }
            row--;
            endPosition = startPosition;
            startPosition = startPosition - col;
        }

        FileOutputStream fos = new FileOutputStream(FilePath);
        fos.write(buffer.array());
        fos.close();

        return isSaveSuccess;
    }

    /**
     * Write integer to little-endian
     * @param value
     * @return
     * @throws IOException
     */
    private static byte[] writeInt(int value) throws IOException {
        byte[] b = new byte[4];

        b[0] = (byte)(value & 0x000000FF);
        b[1] = (byte)((value & 0x0000FF00) >> 8);
        b[2] = (byte)((value & 0x00FF0000) >> 16);
        b[3] = (byte)((value & 0xFF000000) >> 24);

        return b;
    }

    /**
     * Write short to little-endian byte array
     * @param value
     * @return
     * @throws IOException
     */
    private static byte[] writeShort(short value) throws IOException {
        byte[] b = new byte[2];

        b[0] = (byte)(value & 0x00FF);
        b[1] = (byte)((value & 0xFF00) >> 8);

        return b;
    }

    private int[] dumpBitmapInfo(Bitmap bitmap){

        Log.i(TAG,String.format("bitmap width: %d", bitmap.getWidth()));
        Log.i(TAG,String.format("bitmap height: %d", bitmap.getHeight()));
        Log.i(TAG,String.format("bitmap Config: %s", bitmap.getConfig()));
        ByteBuffer buf = ByteBuffer.allocate(bitmap.getWidth()*bitmap.getHeight()*4);
        bitmap.copyPixelsToBuffer(buf);
        final int width = bitmap.getWidth();
        final int height = bitmap.getHeight();
        int[] rawData = new int[width*height];
        int pixel_idx, index = 0;
        int colorA, colorR, colorG, colorB;
        byte[] bytes = buf.array();
        for(int y = 0; y < height; y++){
            for(int x = 0; x < width; x++){
                pixel_idx = y*width + x;
                colorB = (bytes[4 * pixel_idx] & 0xFF);
                colorG = (bytes[4 * pixel_idx + 1] & 0xFF);
                colorR = (bytes[4 * pixel_idx + 2] & 0xFF);
                colorA = (bytes[4 * pixel_idx + 3] & 0xFF);
                rawData[index] = colorA << 24 | colorR << 16 | colorG << 8 |colorB;
                index++;
            }
        }
        return rawData;
    }

    private int[][] UriToMapTable(ArrayList<Uri> UriList, SessionID mSessionID, SubmapID mSubmapID){
        RobotMap mRobotMap = new RobotMap.Builder().build(getContext());
        mRobotMap.loadMapCreatedBySLAMService();
        // calculate the start map index in specific sessionID
        int index = 0;
        if(mSessionID.ID > 0){
            for(int i = 0; i < mSessionID.ID; i++){
                index += mRobotMap.getAllSubmapIds(i).size();
            }
        }else{
            index = mSubmapID.ID;
        }
        Log.i(TAG,String.format("UriToMapTable"));
        Uri uri = UriList.get(index);
        Log.i(TAG,String.format("Uri: %s", uri));
        ParcelFileDescriptor mFileDescriptor = null;
        try {
            mFileDescriptor = context.getContentResolver().openFileDescriptor(uri, "r");
        } catch (FileNotFoundException e) {
            e.printStackTrace();
        }
        FileDescriptor fd = mFileDescriptor.getFileDescriptor();
        FileInputStream mFileInputStream = new FileInputStream(fd);
        Bitmap mBitmap;
        mBitmap = BitmapFactory.decodeStream(mFileInputStream);
//        String FilePath = Environment.getExternalStorageDirectory() + File.separator + "test.png";
//        File file = new File(FilePath);
//        try {
//            FileOutputStream out = new FileOutputStream(file);
//            mBitmap.compress(Bitmap.CompressFormat.PNG, 100, out);
//        } catch (FileNotFoundException e) {
//            e.printStackTrace();
//        }
        try {
            mFileInputStream.close();
        } catch (IOException e) {
            e.printStackTrace();
        }
        int width = mBitmap.getWidth();
        int height = mBitmap.getHeight();
        int[] pixels = new int[width * height];
        int[][] table = new int[width][height];
        int pixelsIndex = 0;
        mBitmap.getPixels(pixels, 0, width, 0, 0, width, height);
        // fill bitmap raw data into array
        for(int i = 0; i < height; i++){
            for(int j = 0; j < width; j++){
                String color = Integer.toHexString(pixels[pixelsIndex]);
                if(color.equals("ffffffff")){
                    // white
                    table[j][i] = 0;
                }else {
                    // grey or black
                    table[j][i] = 1;
                }
                pixelsIndex++;
            }
        }
        // let origin in left-bottom
        for (int i = 0; i < height/2; i++) {
            for (int j = 0; j < width; j++) {
                char value = (char) table[j][i];
                table[j][i] = table[j][height-i-1];
                table[j][height-i-1] = value;
            }
        }
        return table;
    }
}
