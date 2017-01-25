package com.asus.robot.motionservice.control;

import android.content.ContentResolver;
import android.content.Context;
import android.database.Cursor;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Color;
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
import java.math.BigDecimal;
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
    private native int NativeGetCorrectedDoorOrientation(int initPose[], int targetPose[], int table[][]);
    private native int[] NativeGoFromAToB3(int initPose[], int targetPose[], int table[][]);

    private final static float AwayDoorDistance = 0.6f;     // (m)
    private final static float gridWidth = 0.05f;           // (cm)
    private final static int FactorM2CM = 100;

    private Pose2D start;
    private SubmapID SubmapA;
    private SessionID SessionA;
    private Pose2D target;
    private SubmapID SubmapB;
    private SessionID SessionB;
    private List<Path2D> LocalSegPath = new ArrayList<>();
    private List<Path2D> RelSegPath = new ArrayList<>();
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
        arrSection.add(new Section(new SessionID(0), new SubmapID(0), new Pose2D(9.850f, 10.050f, 0.000f), new Pose2D(11.723f, 9.559f, -0.711f)));
        arrSection.add(new Section(new SessionID(0), new SubmapID(1), new Pose2D(10.232f, 14.482f, -0.644f), new Pose2D(9.728f, 11.217f, 0.743f)));
        arrSection.add(new Section(new SessionID(0), new SubmapID(2), new Pose2D(10.470f, 13.138f, 0.743f), new Pose2D(8.550f, 10.800f, 0.000f)));
        return arrSection;
    }


    public int calculatePathFromAToB() {
        int result = e_rtn.Initial;
        RelSegPath.clear();
        Log.i(TAG,String.format("calculatePathFromAToB"));
        Bitmap mBitmapA = UriToBitmap(UriList, SessionA, SubmapA);
        Bitmap mBitmapB = UriToBitmap(UriList, SessionB, SubmapB);
        if ( SessionA.ID != SessionB.ID )      result = -200;      // Non-sense for path finding but not define yet.
        else{
            result = checkStartAndTargetPoint(mBitmapA, start, mBitmapB, target);
            Log.i(TAG,String.format("checkStartAndTargetPoint result: %d", result));
            if(result > e_rtn.Initial){
                if ( SubmapA.ID == SubmapB.ID ) {
                    if ((Math.abs(target.x - start.x) < gridWidth) && (Math.abs(target.y - start.y) < gridWidth)) {
                        RelSegPath.add(rotateAxes(new Path2D(target.x - start.x, target.y - start.y, target.theta - start.theta, e_AvoidMode.Normal, SessionA.ID, SubmapA.ID), start));
                        result = e_rtn.Pass;
                    } else {
                        result = executeAstarAlgorithm(start, target, SubmapA, SessionA);    // (mm, mm, 0.1 deg)
                        if ( result>e_rtn.Initial ) {
                            for (int i = 0; i<LocalSegPath.size(); i++)
                                RelSegPath.add( rotateAxes(LocalSegPath.get(i), start) );
                        }
                    }
                }else{
                    RobotMap mRobotMap = new RobotMap.Builder().build(getContext());
                    mRobotMap.loadMapCreatedBySLAMService();
                    List<Section> arrSection = PathSection2Section(mRobotMap.computePathSections(SessionA.ID, SubmapA.ID, Pose2D2Motion2DPose(start), SessionB.ID, SubmapB.ID, Pose2D2Motion2DPose(target)));
//                    List<Section> arrSection = shortestPath(SessionA, SubmapA, start, SessionB, SubmapB, target);
                    if(arrSection.isEmpty()){
                        Log.i(TAG,String.format("Empty arrSection from CV"));
                       result = e_rtn.NoSectionPath;
                    }else{
                        for(int i = 0;i < arrSection.size(); i++){
                            Log.i(TAG,String.format("CV DataStructure: StartPose: (%3.3f, %3.3f, %3.3f) and TargetPose: (%3.3f, %3.3f, %3.3f)", arrSection.get(i).start.x, arrSection.get(i).start.y, arrSection.get(i).start.theta
                                    , arrSection.get(i).target.x, arrSection.get(i).target.y, arrSection.get(i).target.theta));
                        }
                        //Modified arrSection here
                        arrSection = getCorrectedDoorOrientation(arrSection);
                        for(int i = 0;i < arrSection.size(); i++){
                            Log.i(TAG,String.format("SubmapID: %d, StartPose: %3.3f, %3.3f, %3.3f and TargetPose: %3.3f, %3.3f, %3.3f", arrSection.get(i).submap.ID, arrSection.get(i).start.x, arrSection.get(i).start.y, arrSection.get(i).start.theta
                                    , arrSection.get(i).target.x, arrSection.get(i).target.y, arrSection.get(i).target.theta));
                        }
                        result = calculateRelSegPath(arrSection);
                    }
                    mRobotMap.release();
                }
            }
        }
        /*
        else if ( SubmapA.ID == SubmapB.ID ) {

            if(result > e_rtn.Initial){
                if ((Math.abs(target.x - start.x) < gridWidth) && (Math.abs(target.y - start.y) < gridWidth)) {
                RelSegPath.add( rotateAxes(new Path2D(target.x, target.y, target.theta, e_AvoidMode.Normal, SessionA.ID, SubmapA.ID), start) );
                    result = e_rtn.Pass;
                } else {
                    result = executeAstarAlgorithm(start, target, SubmapA, SessionA);    // (mm, mm, 0.1 deg)
                    if ( result>e_rtn.Initial ) {
                        for (int i = 0; i<LocalSegPath.size(); i++)
                            RelSegPath.add( rotateAxes(LocalSegPath.get(i), start) );
                    }
                }
            }
        } else {    // Pass through more than 2 sub-maps
			
//            List<Section> arrSection = shortestPath(SessionA, SubmapA, start, SessionB, SubmapB, target);
            RobotMap mRobotMap = new RobotMap.Builder().build(getContext());
            mRobotMap.loadMapCreatedBySLAMService();
            List<Section> arrSection = PathSection2Section(mRobotMap.computePathSections(SessionA.ID, SubmapA.ID, Pose2D2Motion2DPose(start), SessionB.ID, SubmapB.ID, Pose2D2Motion2DPose(target)));
            for(int i = 0;i < arrSection.size(); i++){
                Log.i(TAG,String.format("CV DataStructure: StartPose: (%3.3f, %3.3f, %3.3f) and TargetPose: (%3.3f, %3.3f, %3.3f)", arrSection.get(i).start.x, arrSection.get(i).start.y, arrSection.get(i).start.theta
                        , arrSection.get(i).target.x, arrSection.get(i).target.y, arrSection.get(i).target.theta));
            }
            //Modified arrSection here
            arrSection = getCorrectedDoorOrientation(arrSection);
            if(arrSection == null) result = e_rtn.CheckDoorLabel;
            else {
                for(int i = 0;i < arrSection.size(); i++){
                    Log.i(TAG,String.format("SubmapID: %d, StartPose: %3.3f, %3.3f, %3.3f and TargetPose: %3.3f, %3.3f, %3.3f", arrSection.get(i).submap.ID, arrSection.get(i).start.x, arrSection.get(i).start.y, arrSection.get(i).start.theta
                            , arrSection.get(i).target.x, arrSection.get(i).target.y, arrSection.get(i).target.theta));
                }
                result = calculateRelSegPath(arrSection);
            }
        }
        */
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
        int result = 0;
        int[] Start, Target;
        boolean ReviseDoorOrientation = false;
        Pose2D subStartPosInner = new Pose2D();
        for(int i = 0; i < mArrSection.size(); i++){
            // maybe check points in here
            if(i == 0){
                Start = new int[]{(int) Math.floor(mArrSection.get(i).start.x / gridWidth), (int) Math.floor(mArrSection.get(i).start.y / gridWidth), Math.round(mArrSection.get(i).start.theta*1000)};     // int Start[] = {(int) xA, (int) yA, (int) thetaA}; //
            }else{
                // check previous orientation of connected door is revised or not.
                // find the start point inside the sub-map
                if(ReviseDoorOrientation){
                    subStartPosInner.shiftDoor(mArrSection.get(i).start, -AwayDoorDistance, 1);
                }else{
                    subStartPosInner.shiftDoor(mArrSection.get(i).start, AwayDoorDistance, 1);
                }
                Start = new int[]{ Math.round(subStartPosInner.x / gridWidth), Math.round(subStartPosInner.y / gridWidth), Math.round(subStartPosInner.theta*1000)};     // int Start[] = {(int) xA, (int) yA, (int) thetaA}; //
            }
            Target = new int[]{Math.round(mArrSection.get(i).target.x / gridWidth), Math.round(mArrSection.get(i).target.y / gridWidth), Math.round(mArrSection.get(i).target.theta*1000)};     // int Target[] = {(int) xB, (int) yB, (int) thetaB};
            Log.i(TAG,String.format("mArrSection(%d): StartPose(%d, %d, %d) and TargetPose(%d, %d, %d)", i, Start[0], Start[1], Start[2], Target[0], Target[1], Target[2]));
//            result = NativeGetCorrectedDoorOrientation(Start, Target, UriToMapTable(UriList, mArrSection.get(i).session, mArrSection.get(i).submap));
            result = NativeGetCorrectedDoorOrientation(Start, Target, BitmapToArray(UriToBitmap(UriList, mArrSection.get(i).session, mArrSection.get(i).submap)));
            // if result equals zero that means no route in path-planning
            Log.i(TAG,String.format("getCorrectedDoorOrientation result: %d", result));
            if(!ReviseDoorOrientation && i > 0){
                mArrSection.get(i).start.theta = (float) (mArrSection.get(i).start.theta + Math.PI);
                if(mArrSection.get(i).start.theta > 2*Math.PI){
                    mArrSection.get(i).start.theta = (float) (mArrSection.get(i).start.theta - 2*Math.PI);
                }
                Log.i(TAG,String.format("Submap_%d_%d: StartPose.theta is wrong! It should be %3.3f", mArrSection.get(i).session.ID, mArrSection.get(i).submap.ID, mArrSection.get(i).start.theta));
            }
            if(result != 1 && i < mArrSection.size()-1){
                mArrSection.get(i).target.theta = (float) (mArrSection.get(i).target.theta + Math.PI);
                if(mArrSection.get(i).target.theta > 2*Math.PI){
                    mArrSection.get(i).target.theta = (float) (mArrSection.get(i).target.theta - 2*Math.PI);
                }
                ReviseDoorOrientation = true;
                Log.i(TAG,String.format("Submap_%d_%d: TargetPose.theta is wrong! It should be %3.3f", mArrSection.get(i).session.ID, mArrSection.get(i).submap.ID, mArrSection.get(i).target.theta));
            }else{
                ReviseDoorOrientation = false;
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
                // check there is a route or not
                if(index == 0){
                    if(result == e_rtn.NoRoute) result = e_rtn.NoRouteA;
                }
                if ( result>e_rtn.Initial ) {  // Check if the paths are found
                    Pose2D relPose = Pose2D.sub(subTargetPosOuter, subStartPosInner);
                    LocalSegPath.add(new Path2D(relPose.x, relPose.y, relPose.theta, e_AvoidMode.Door, mSection.get(index).session.ID, mSection.get(index).submap.ID));    // Pass through the door only if ( index != mSection.size()-1 )
                } else {
                    break;
                }
            } else {    // ( index == mSection.size()-1 ) , the last/target point, in which    subTargetPosInner = mSection.get(index).target
                subTargetPosInner.setPose2D(mSection.get(index).target.x, mSection.get(index).target.y, mSection.get(index).target.theta);
                result = executeAstarAlgorithm(subStartPosInner, subTargetPosInner, mSection.get(index).submap, mSection.get(index).session);
                if(result == e_rtn.NoRoute) result = e_rtn.NoRouteB;
                if ( result<=e_rtn.Initial ) {
                    break;
                }
            }

            // Log.i(TAG, String.format("subStartPoseInner (%.3f, %.3f, %.3f)", subStartPosInner.x, subStartPosInner.y, Math.toDegrees(subStartPosInner.theta)));
            // Log.i(TAG, String.format("subTargetPoseInner (%.3f, %.3f, %.3f)", subTargetPosInner.x, subTargetPosInner.y, Math.toDegrees(subTargetPosInner.theta)));
            // Log.i(TAG, String.format("subTargetPoseOuter (%.3f, %.3f, %.3f)", subTargetPosOuter.x, subTargetPosOuter.y, Math.toDegrees(subTargetPosOuter.theta)));
            for (int i=0; i<LocalSegPath.size(); i++) {
                Path2D tempPath2D = transformCoordToBase(LocalSegPath.get(i), BasePose);
                Log.i(TAG, String.format("SubmapID: %d, LocalSegPath: %.3f, %.3f, %.3f  -> %.3f, %.3f, %.3f", LocalSegPath.get(i).submapID, LocalSegPath.get(i).x, LocalSegPath.get(i).y, Math.toDegrees(LocalSegPath.get(i).theta), tempPath2D.x, tempPath2D.y, Math.toDegrees(tempPath2D.theta)));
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
                            OldPath.theta - BasePose.theta, OldPath.Mode, OldPath.sessionID, OldPath.submapID);
    }


    /**
     * Transform the pose including translation and rotation with respect to the base pose, BasePose
     */
    private Path2D transformCoordToBase(Path2D OldPath, Pose2D BasePose) {        // Rotational matrix = [cos(theta) -sin(theta); sin(theta) cos(theta)]
        return new Path2D(  (float) (Math.cos(BasePose.theta)*OldPath.x - Math.sin(BasePose.theta)*OldPath.y + BasePose.x),
                            (float) (Math.sin(BasePose.theta)*OldPath.x + Math.cos(BasePose.theta)*OldPath.y + BasePose.y),
                            OldPath.theta - BasePose.theta, OldPath.Mode, OldPath.sessionID, OldPath.submapID);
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

    private int executeAstarAlgorithm(Pose2D mStart, Pose2D mTarget, SubmapID mSubmap, SessionID mSession) {
        // For the A* path-finding, the basic unit used in algorithm is (grid, grid) instead of (mm, mm)
//        int FailMap = -4452, ResetStartPoint = 123456789, EndPointOutOfMap = 135792468, ResetEndPoint = -123456789, StartPointOutOfMap = -135792468;
        int[] Start, Target;
        int result = e_rtn.Initial;
        LocalSegPath.clear();
        int startTemp_x = new BigDecimal(String.valueOf(mStart.x)).multiply(new BigDecimal(FactorM2CM)).intValue();
        int startTemp_y = new BigDecimal(String.valueOf(mStart.y)).multiply(new BigDecimal(FactorM2CM)).intValue();
        int targetTemp_x = new BigDecimal(String.valueOf(mTarget.x)).multiply(new BigDecimal(FactorM2CM)).intValue();
        int targetTemp_y = new BigDecimal(String.valueOf(mTarget.y)).multiply(new BigDecimal(FactorM2CM)).intValue();
        int SlamScale = new BigDecimal(String.valueOf(gridWidth)).multiply(new BigDecimal(FactorM2CM)).intValue();
        Start = new int[]{ startTemp_x / SlamScale, startTemp_y / SlamScale};     // int Start[] = {(int) xA, (int) yA, (int) thetaA}; //
        Target = new int[]{ targetTemp_x / SlamScale, targetTemp_y / SlamScale};     // int Target[] = {(int) xB, (int) yB, (int) thetaB};
        Log.i(TAG, String.format("getAstarPath From (%d, %d, %.3f deg) to (%d, %d, %.3f deg)", Start[0], Start[1], Math.toDegrees(mStart.theta), Target[0], Target[1], Math.toDegrees(mTarget.theta)) );

        // Check if the sub-map.bmp is existed or not. If not, load the bitmap and save it as the sub-map.bmp
        int[] gridPath = NativeGoFromAToB3(Start, Target, BitmapToArray(UriToBitmap(UriList, mSession, mSubmap)));


        // Check the points if not in the map or in the obstacle
        if (gridPath == null) {
            Log.i(TAG, String.format("No route found from (%d, %d, %3.3f) to (%d, %d, %3.3f)!", Start[0], Start[1], mStart.theta, Target[0], Target[1], mTarget.theta));
            result = e_rtn.NoRoute;
        }
        /*else if ( gridPath[0] == FailMap ) {
            result = e_rtn.FailLoadMap;
        } else if ( gridPath[0] == ResetStartPoint ) {
            result = e_rtn.ResetStartPoint;
        } else if ( gridPath[0] == ResetEndPoint ) {
            result = e_rtn.ResetEndPoint;
        } else if ( gridPath[0] == EndPointOutOfMap ) {
            result = e_rtn.EndPointOutOfMap;
        } else if ( gridPath[0] == StartPointOutOfMap ) {
            result = e_rtn.StartPointOutOfMap;
        }*/
        else {
            for (int index = 0; index < (gridPath.length/3); index++) {
                LocalSegPath.add(index, new Path2D( gridWidth * gridPath[index * 3], gridWidth * gridPath[index * 3 + 1], mTarget.theta, gridPath[index * 3 + 2], mSession.ID, mSubmap.ID) );   // gridPath*0.05m))
                Log.i(TAG, String.format("X = %.3f(m), Y = %.3f(m), Theta = %.3f(rad), AvoidMode = %d, Session: %d, Submap: %d", LocalSegPath.get(index).x, LocalSegPath.get(index).y, LocalSegPath.get(index).theta, (int) LocalSegPath.get(index).Mode, LocalSegPath.get(index).sessionID, LocalSegPath.get(index).submapID));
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
        mRobotMap.release();
        return table;
    }

    private Bitmap UriToBitmap(ArrayList<Uri> UriList, SessionID mSessionID, SubmapID mSubmapID){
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
        Log.i(TAG,String.format("UriToBitmap"));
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
        Bitmap mBitmap = BitmapFactory.decodeStream(mFileInputStream);
        try {
            mFileInputStream.close();
        } catch (IOException e) {
            e.printStackTrace();
        }
        mRobotMap.release();
        return mBitmap;
    }

    private int[][] BitmapToArray(Bitmap mBitmap){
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

    /** check start and target point is reachable and reasonable in sub-map
     *
     * @param mBitmapA
     * @param start
     * @param mBitmapB
     * @param target
     * @return
     */

    private int checkStartAndTargetPoint(Bitmap mBitmapA, Pose2D start, Bitmap mBitmapB, Pose2D target){
        int result = e_rtn.Pass;
        int startTemp_x = new BigDecimal(String.valueOf(start.x)).multiply(new BigDecimal(FactorM2CM)).intValue();
        int startTemp_y = new BigDecimal(String.valueOf(start.y)).multiply(new BigDecimal(FactorM2CM)).intValue();
        int targetTemp_x = new BigDecimal(String.valueOf(target.x)).multiply(new BigDecimal(FactorM2CM)).intValue();
        int targetTemp_y = new BigDecimal(String.valueOf(target.y)).multiply(new BigDecimal(FactorM2CM)).intValue();
        int SlamScale = new BigDecimal(String.valueOf(gridWidth)).multiply(new BigDecimal(FactorM2CM)).intValue();
        int StartXPixel = startTemp_x/SlamScale, StartYPixel = (mBitmapA.getHeight() - 1 - startTemp_y/SlamScale);
        int TargetXPixel = targetTemp_x/SlamScale, TargetYPixel = (mBitmapB.getHeight() - 1 - targetTemp_y/SlamScale);
        int colorA = 0, colorB = 0;
        Log.i(TAG, String.format("BitmapA height: %d, BitmapB height: %d", mBitmapA.getHeight(), mBitmapB.getHeight()));
        Log.i(TAG,String.format("start point: (%3.3f, %3.3f) in meter to (%d, %d) in pixel", start.x, start.y, StartXPixel, StartYPixel));
        Log.i(TAG,String.format("target point: (%3.3f, %3.3f) in meter to (%d, %d) in pixel", target.x, target.y, TargetXPixel, TargetYPixel));
        if (StartXPixel < 0 || StartYPixel < 0 || StartXPixel >= mBitmapA.getWidth() || StartYPixel >= mBitmapA.getHeight()){
            result = e_rtn.StartPointOutOfMap;
        }
        else if (TargetXPixel < 0 || TargetYPixel < 0 || TargetXPixel >= mBitmapB.getWidth() || TargetYPixel >= mBitmapB.getHeight()){
            result = e_rtn.EndPointOutOfMap;
        }
        else{
            //Bitmap.getPixel range 0 ~ width-1, 0 ~ height-1
            colorA = mBitmapA.getPixel(StartXPixel, StartYPixel);
            colorB = mBitmapB.getPixel(TargetXPixel, TargetYPixel);
            if(colorA != Color.WHITE) result = e_rtn.ResetStartPoint;
            if(colorB != Color.WHITE) result = e_rtn.ResetEndPoint;
        }
        return result;
    }
}
