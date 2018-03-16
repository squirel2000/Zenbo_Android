package com.asus.robot.motionservice.control;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Color;
import android.net.Uri;
import android.os.ParcelFileDescriptor;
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

import java.io.FileDescriptor;
import java.io.FileInputStream;
import java.io.FileNotFoundException;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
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

    private final static float AwayDoorDistance = 0.5f;     // (m)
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
    private int[][] indexTable;
    // save all maps in 2d array list
    private ArrayList<int[][]> MapList = new ArrayList<>();
    MotionUtil mMotionUtil = new MotionUtil();

    public Context getContext() {
        return context;
    }

    public void setContext(Context context) {
        Log.i(TAG, String.format("Context: %s", context));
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

    public void setAstarPathPlanning(SessionID SessionA, SubmapID SubmapA, Pose2D start, SessionID SessionB, SubmapID SubmapB, Pose2D target) {
        this.SessionA = SessionA;
        this.SubmapA = SubmapA;
        this.start = start;
        this.SessionB = SessionB;
        this.SubmapB = SubmapB;
        this.target = target;
    }

    /**
     * save all the submaps into MapList
     */
    public int initMap() {
//        Log.i(TAG, String.format("initMap start!"));
//        for (int i = 0; i < UriList.size(); i++) {
//            Bitmap mBitmap = UriToBitmap(UriList.get(i));
//            if(mBitmap != null){
//                MapList.add(BitmapToArray(mBitmap));
//            }
//            else{
//                Log.i(TAG, String.format("initMap failed!"));
//                return e_rtn.FailLoadMap;
//            }
//        }
//        Log.i(TAG, String.format("initMap end!"));
        Log.i(TAG, String.format("initMap start!"));
        initTable();
        int row, col;
        for (int i = 0; i < UriList.size(); i++) {
            Bitmap mBitmap = UriToBitmap(UriList.get(i));
            if (mBitmap != null) {
                MapList.add(BitmapToArray(mBitmap));
                row = parseSessionID(UriList.get(i));
                col = parseSubmapID(UriList.get(i));
                indexTable[row][col] = i;
            } else {
                Log.i(TAG, String.format("initMap failed!"));
                return e_rtn.FailLoadMap;
            }
        }
//        // Debug
//        for (int i = 0; i < sessionIDMax; i++) {
//            for (int j = 0; j < submapIDMax; j++) {
//                Log.i(TAG, String.format("MapIndexTable[%d][%d]: %d", i, j, indexTable[i][j]));
//            }
//        }
//
//        Uri uri_test = Uri.parse("content://com.asus.robotframework.sampling.sharefile/imagefiles/1_3.bmp");
//        Log.i(TAG,String.format("uri_test: %s", uri_test));
//        updateMapTable(uri_test);
        Log.i(TAG, String.format("initMap end!"));
        return e_rtn.Pass;
    }

    private void initTable() {
        int sessionIDMax, submapIDMax;
        int[] arrSession = new int[UriList.size()];
        int[] arrSubmap = new int[UriList.size()];
        // Finds the max of SessionID and SubmapID
        for (int i = 0; i < UriList.size(); i++) {
            arrSession[i] = parseSessionID(UriList.get(i));
            arrSubmap[i] = parseSubmapID(UriList.get(i));
        }
        Arrays.sort(arrSession);
        Arrays.sort(arrSubmap);
        // Because index is starting from 0,therefore, plus 1
        sessionIDMax = arrSession[arrSession.length - 1] + 1;
        submapIDMax = arrSubmap[arrSubmap.length - 1] + 1;

        // Initialize table with -1
        indexTable = new int[sessionIDMax][submapIDMax];
        for (int i = 0; i < sessionIDMax; i++) {
            for (int j = 0; j < submapIDMax; j++) {
                indexTable[i][j] = -1;
            }
        }
    }

    public int updateMapTable(Uri uri) {
        Bitmap mBitmap = UriToBitmap(uri);
        if (mBitmap == null)
            return e_rtn.FailLoadMap;

        int sessionID = parseSessionID(uri);
        int submapID = parseSubmapID(uri);
        if (sessionID > indexTable.length || submapID > indexTable[0].length) {
            UriList.add(uri);
            initTable();
            MapList.add(BitmapToArray(mBitmap));
            int row, col;
            for (int i = 0; i < UriList.size(); i++) {
                row = parseSessionID(UriList.get(i));
                col = parseSubmapID(UriList.get(i));
                indexTable[row][col] = i;
            }
            Log.i(TAG, String.format("Add a new map with SessionID: %d, SubmapID: %d", sessionID, submapID));
        } else {
            int iUpdate = indexTable[sessionID][submapID];
            MapList.remove(iUpdate);
            MapList.add(iUpdate, BitmapToArray(mBitmap));
            Log.i(TAG, String.format("Update map with SessionID: %d, SubmapID: %d", sessionID, submapID));
        }

        return e_rtn.Pass;
    }

    /**
     * check MapList is empty ot not
     *
     * @return if MapList is empty, then return true, else false
     */
    private boolean isMapListEmpty() {
        boolean result = false;
        if (MapList.isEmpty()) result = true;

        return result;
    }

    /**
     * set uri from sampling service in array list
     *
     * @param uri
     */
    public void setUriList(ArrayList<Uri> uri) {
        UriList = uri;
        for (int i = 0; i < UriList.size(); i++) {
            Log.i(TAG, String.format("UriList[%d]: %s", i, UriList.get(i)));
        }
    }

    /**
     * check uri list is empty or not
     *
     * @return if yes return false, else return true
     */
    public boolean isUriListEmpty() {
        boolean result = false;
        if (UriList.isEmpty()) result = true;

        return result;
    }

    /**
     * return RelSegPath
     *
     * @return path2D in list
     */
    public List<Path2D> getRelSegPath() {

        for (int i = 0; i < RelSegPath.size(); i++)
            Log.i(TAG, String.format("RelSegPath SubmapID: %d, %d, %.3f, %.3f, %.3f, %d",
                    RelSegPath.get(i).sessionID, RelSegPath.get(i).submapID, RelSegPath.get(i).x, RelSegPath.get(i).y, RelSegPath.get(i).theta, RelSegPath.get(i).Mode));
        return this.RelSegPath;
    }

    /**
     * calculate the path from start pose to target pose
     *
     * @return
     */
    public int calculatePathFromAToB() {
        int result = e_rtn.Initial;
        RelSegPath.clear();
        Log.i(TAG, String.format("calculatePathFromAToB"));
//        Bitmap mBitmapA = UriToBitmap(UriList.get(MapIDToListIndex(SessionA, SubmapA)));
//        Bitmap mBitmapB = UriToBitmap(UriList.get(MapIDToListIndex(SessionB, SubmapB)));
        if (indexTable.length <= SessionA.ID || indexTable.length <= SessionB.ID
                || indexTable[SessionA.ID].length <= SubmapA.ID || indexTable[SessionB.ID].length <= SubmapB.ID
                || indexTable[SessionA.ID][SubmapA.ID] == -1 || indexTable[SessionB.ID][SubmapB.ID] == -1)
            return e_rtn.NoSLAMMap;

        Bitmap mBitmapA = UriToBitmap(UriList.get(indexTable[SessionA.ID][SubmapA.ID]));
        Bitmap mBitmapB = UriToBitmap(UriList.get(indexTable[SessionB.ID][SubmapB.ID]));

        if (SessionA.ID != SessionB.ID)
            result = -200;      // Non-sense for path finding but not define yet.
        else {
            result = checkStartAndTargetPoint(mBitmapA, start, mBitmapB, target);
            Log.i(TAG, String.format("checkStartAndTargetPoint result: %d", result));

            if (result > e_rtn.Initial) {
                if (SubmapA.ID == SubmapB.ID) {
                    if ((Math.abs(target.x - start.x) < gridWidth) && (Math.abs(target.y - start.y) < gridWidth)) {
                        Log.i(TAG, "UniMap SubmapID: " + mMotionUtil.outputPathInfoString(SessionA, SubmapA, start, target));

                        RelSegPath.add(rotateAxes(new Path2D(target.x - start.x, target.y - start.y, target.theta, e_AvoidMode.Normal, SessionA.ID, SubmapA.ID), start));
                        result = e_rtn.Pass;
                    } else {
                        result = executeAstarAlgorithm(start, target, SubmapA, SessionA);    // (mm, mm, 0.1 deg)
                        if (result > e_rtn.Initial) {
                            Log.i(TAG, "UniMap SubmapID: " + mMotionUtil.outputPathInfoString(SessionA, SubmapA, start, target));

                            for (int i = 0; i < LocalSegPath.size(); i++)
                                RelSegPath.add(rotateAxes(LocalSegPath.get(i), start));
                        }
                    }
                } else {    // In different submaps, the routes from one section to another section is calculated by CV's PathSection2Section
                    RobotMap mRobotMap = new RobotMap.Builder().build(getContext());
                    mRobotMap.loadMapCreatedBySLAMService();
                    List<Section> arrSection = PathSection2Section(mRobotMap.computePathSections(SessionA.ID, SubmapA.ID, Pose2D2Motion2DPose(start), SessionB.ID, SubmapB.ID, Pose2D2Motion2DPose(target)));
                    if (arrSection.isEmpty()) {
                        Log.i(TAG, String.format("Empty arrSection from CV"));
                        result = e_rtn.NoSectionPath;
                    } else {
                        for (int i = 0; i < arrSection.size(); i++)
                            Log.i(TAG, "CV_arrSection: " + mMotionUtil.outputPathInfoString(arrSection.get(i).session, arrSection.get(i).submap, arrSection.get(i).start, arrSection.get(i).target));

                        // Check the door orientation by A* path planning algorithm, and rotate with 180 deg
                        result = getCorrectedDoorOrientation(arrSection);
                        if (result > e_rtn.Initial) {
                            for (int i = 0; i < arrSection.size(); i++)
                                Log.i(TAG, "DoorCorrected SubmapID: " + mMotionUtil.outputPathInfoString(arrSection.get(i).session, arrSection.get(i).submap, arrSection.get(i).start, arrSection.get(i).target));

                            result = calculateRelSegPath(arrSection);
                        }
                    }
                    mRobotMap.release();
                }
            }
        }

        return result;
    }


    private Motion2DPose Pose2D2Motion2DPose(Pose2D a) {
        return new Motion2DPose(a.x, a.y, a.theta);
    }

    private Pose2D Motion2DPose2Pose2D(Motion2DPose a) {
        return new Pose2D((float) a.tx, (float) a.ty, (float) a.theta);
    }

    private List<Section> PathSection2Section(List<PathSection> a) {
        List<Section> arrSection = new ArrayList<>();
        for (int i = 0; i < a.size(); i++) {
            SessionID mSession = new SessionID(a.get(i).getSessionId());
            SubmapID mSubmap = new SubmapID(a.get(i).getSubmapId());
            Section mSection = new Section(mSession, mSubmap, Motion2DPose2Pose2D(a.get(i).getStartPose()), Motion2DPose2Pose2D(a.get(i).getEndPose()));
            arrSection.add(mSection);
        }

        return arrSection;
    }

    /**
     * Check the orientation of two adjacent doors by applying the A* path planning algorithm, and rotate the door with 180 deg if necessary.
     * Since both doors in different sections are defined as heading toward the same direction, so only one door should be rotated with 180 deg.
     *
     * @param mArrSection
     */
    private int getCorrectedDoorOrientation(List<Section> mArrSection) {
        int[] Start, Target;
        Pose2D subStartPosInner = new Pose2D();

        for (int i = 0; i < mArrSection.size(); i++) {
            // maybe check points here
            if (i == 0) {   // Starting point A
                Start = new int[]{mMotionUtil.FloatDiv(mArrSection.get(i).start.x, gridWidth, FactorM2CM), mMotionUtil.FloatDiv(mArrSection.get(i).start.y, gridWidth, FactorM2CM), Math.round(mArrSection.get(i).start.theta * 1000)};
            } else {
                subStartPosInner.shiftDoor(mArrSection.get(i).start, -AwayDoorDistance, 1);
                Start = new int[]{mMotionUtil.FloatDiv(subStartPosInner.x, gridWidth, FactorM2CM), mMotionUtil.FloatDiv(subStartPosInner.y, gridWidth, FactorM2CM), Math.round(subStartPosInner.theta * 1000)};     // int Start[] = {(int) xA, (int) yA, (int) thetaA}; //
            }
            Target = new int[]{mMotionUtil.FloatDiv(mArrSection.get(i).target.x, gridWidth, FactorM2CM), mMotionUtil.FloatDiv(mArrSection.get(i).target.y, gridWidth, FactorM2CM), Math.round(mArrSection.get(i).target.theta * 1000)};     // int Target[] = {(int) xB, (int) yB, (int) thetaB};
            Log.i(TAG, String.format("mArrSection(%d): StartPose(%d, %d, %d) and TargetPose(%d, %d, %d)", i, Start[0], Start[1], Start[2], Target[0], Target[1], Target[2]));
            // Check if the TargetPose of the door in this section is correct or not based on the direction of the planned path in this section.
//            int result = NativeGetCorrectedDoorOrientation(Start, Target, MapList.get(MapIDToListIndex(mArrSection.get(i).session, mArrSection.get(i).submap)));  // 1, 0, -1; if result equals zero that means no route in path-planning
            if (indexTable[mArrSection.get(i).session.ID].length <= mArrSection.get(i).submap.ID || indexTable[mArrSection.get(i).session.ID][mArrSection.get(i).submap.ID] == -1)
                return e_rtn.NoSLAMMap;
            int result = NativeGetCorrectedDoorOrientation(Start, Target, MapList.get(indexTable[mArrSection.get(i).session.ID][mArrSection.get(i).submap.ID]));  // 1, 0, -1; if result equals zero that means no route in path-planning
            Log.i(TAG, String.format("getCorrectedDoorOrientation result: %d", result));

            if (result == 1) {
                if (i < mArrSection.size() - 1) {
                    mArrSection.get(i + 1).start.theta = (float) mMotionUtil.normAngle(mArrSection.get(i + 1).start.theta + Math.PI, (-Math.PI));// Normalize the angle in (-pi, pi]
                    Log.i(TAG, String.format("Submap_%d_%d: StartPose.theta is wrong! It should be %3.3f", mArrSection.get(i + 1).session.ID, mArrSection.get(i + 1).submap.ID, mArrSection.get(i + 1).start.theta));
                }
            } else if (result == -1) {  // Reverse the current target door orientation
                if (i < mArrSection.size() - 1) {
                    mArrSection.get(i).target.theta = (float) mMotionUtil.normAngle(mArrSection.get(i).target.theta + Math.PI, (-Math.PI));// Normalize the angle in (-pi, pi]
                    Log.i(TAG, String.format("Submap_%d_%d: TargetPose.theta is wrong! It should be %3.3f", mArrSection.get(i).session.ID, mArrSection.get(i).submap.ID, mArrSection.get(i).target.theta));
                }
            } else {    // result == 0, No route is found.
                Log.i(TAG, String.format("Submap_%d_%d: No route is found while calculating getCorrectDoorOrientation()", mArrSection.get(i).session.ID, mArrSection.get(i).submap.ID));
                // For simply determining if the via point is blocked at the first section or not, this else-if case is added. (Requested by Eric.)
                // If yes, return NoRouteA. if not, return NoRouteB.
                if (i < mArrSection.size() - 1) return e_rtn.NoRouteA;
                else return e_rtn.NoRouteB;
            }
        }

        return e_rtn.Pass;
    }


    /**
     * Plan the shortest route, in case the start and target points are located in different sub-maps, that is, mSection.size()>=2
     *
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

        for (int index = 0; index < mSection.size(); index++) {   // Since the first and last section are designed for start and target points respectively

            // The starting point/pose of each section
            if (index == 0) { // AlignedAngle = 0;
                BasePose.setPose2D(0, 0, 0);
                subStartPosInner.setPose2D(mSection.get(index).start.x, mSection.get(index).start.y, mSection.get(index).start.theta);            // Pose2D subStartPoseInner = mSection.
            } else {
                AlignedAngle = alignTwoDoors(mSection.get(index - 1).target.theta, mSection.get(index).start.theta);
                float temp = BasePose.theta;
                BasePose.setPose2D(RelSegPath.get(RelSegPath.size() - 1).x, RelSegPath.get(RelSegPath.size() - 1).y, (BasePose.theta + AlignedAngle));
                // Log.i(TAG, String.format("(%d) BasePose(%.3f, %.3f, %.3f) (BasePose.theta + AlignedAngle) = (%.3f + %.3f)", index, BasePose.x, BasePose.y, Math.toDegrees(BasePose.theta), Math.toDegrees(temp), Math.toDegrees(AlignedAngle)));
                subStartPosInner.shiftDoor(mSection.get(index).start, -AwayDoorDistance, -1);    //
            }

            // The target point/pose of each section
            if (index != mSection.size() - 1) {
                subTargetPosInner.shiftDoor(mSection.get(index).target, -AwayDoorDistance, 1);
                subTargetPosOuter.shiftDoor(mSection.get(index).target, AwayDoorDistance, 1);
                result = executeAstarAlgorithm(subStartPosInner, subTargetPosInner, mSection.get(index).submap, mSection.get(index).session);

                // check if there is a route. If yes, continue; if not, terminate the for-loop process.
                if (result > e_rtn.Initial) {  // Check if the shortest paths are found
                    Pose2D relPose = Pose2D.sub(subTargetPosOuter, subStartPosInner);
                    LocalSegPath.add(new Path2D(relPose.x, relPose.y, relPose.theta, e_AvoidMode.Door, mSection.get(index).session.ID, mSection.get(index).submap.ID));    // Pass through the door only if ( index != mSection.size()-1 )
                } else {    // Any error will terminate the following process.
//                    if (index == 0 && result == e_rtn.NoRoute)  // For simply determining if the via point is blocked at the first section or not, this else-if case is added. (Requested by Eric.)
//                        result = e_rtn.NoRouteA;                // If yes, return NoRouteA. if not, return NoRoute.
                    break;                                      // Terminate the following process.
                }
            } else {    // ( index == mSection.size()-1 ) , the last/target point, in which    subTargetPosInner = mSection.get(index).target
                subTargetPosInner.setPose2D(mSection.get(index).target.x, mSection.get(index).target.y, mSection.get(index).target.theta);
                result = executeAstarAlgorithm(subStartPosInner, subTargetPosInner, mSection.get(index).submap, mSection.get(index).session);

                // For simply determining if the via point is blocked at the last section or not, this else-if case is added. (Requested by Eric.)
//                if (result <= e_rtn.Initial) { // Any error will terminate the following process.
//                    if (result == e_rtn.NoRoute) result = e_rtn.NoRouteB;
//                    break; // Terminate the following process.
//                }
            }

            // Transform the relative paths to with respect to the "base pose in this section".
            // Log.i(TAG, String.format("subStartPoseInner (%.3f, %.3f, %.3f)", subStartPosInner.x, subStartPosInner.y, Math.toDegrees(subStartPosInner.theta)));
            // Log.i(TAG, String.format("subTargetPoseInner (%.3f, %.3f, %.3f)", subTargetPosInner.x, subTargetPosInner.y, Math.toDegrees(subTargetPosInner.theta)));
            // Log.i(TAG, String.format("subTargetPoseOuter (%.3f, %.3f, %.3f)", subTargetPosOuter.x, subTargetPosOuter.y, Math.toDegrees(subTargetPosOuter.theta)));
            for (int i = 0; i < LocalSegPath.size(); i++) {
                Path2D tempPath2D = transformCoordToBase(LocalSegPath.get(i), BasePose);

                Log.i(TAG, String.format("LocalSegPath SubmapID: %d, %d, %.3f, %.3f, %.3f, %d",
                        LocalSegPath.get(i).sessionID, LocalSegPath.get(i).submapID, LocalSegPath.get(i).x, LocalSegPath.get(i).y, LocalSegPath.get(i).theta, LocalSegPath.get(i).Mode));
                RelSegPath.add(tempPath2D);
            }
        }

        // Transform all relative paths in each section to with respect to the "starting pose A".
        for (int i = 0; i < RelSegPath.size(); i++) {
            RelSegPath.set(i, rotateAxes(RelSegPath.get(i), new Pose2D(0, 0, mSection.get(0).start.theta)));
        }

        return result;
    }


    /**
     * Rotate a vector (OldPath.x, OldPath.y) from one coordinate with orientation OldPath.theta to another coordinate with orientation BasePath.theta
     *
     * @param OldPath
     * @param BasePose
     * @return
     */
    private Path2D rotateAxes(Path2D OldPath, Pose2D BasePose) {        // Rotational matrix = [cos(theta) sin(theta); -sin(theta) cos(theta)]
        return new Path2D((float) (Math.cos(BasePose.theta) * OldPath.x + Math.sin(BasePose.theta) * OldPath.y),
                (float) (-Math.sin(BasePose.theta) * OldPath.x + Math.cos(BasePose.theta) * OldPath.y),
                OldPath.theta - BasePose.theta, OldPath.Mode, OldPath.sessionID, OldPath.submapID);
    }


    /**
     * Transform the pose including translation and rotation with respect to the base pose, BasePose
     */
    private Path2D transformCoordToBase(Path2D OldPath, Pose2D BasePose) {        // Rotational matrix = [cos(theta) -sin(theta); sin(theta) cos(theta)]
        return new Path2D((float) (Math.cos(BasePose.theta) * OldPath.x - Math.sin(BasePose.theta) * OldPath.y + BasePose.x),
                (float) (Math.sin(BasePose.theta) * OldPath.x + Math.cos(BasePose.theta) * OldPath.y + BasePose.y),
                OldPath.theta - BasePose.theta, OldPath.Mode, OldPath.sessionID, OldPath.submapID);
    }


    /**
     * Align two maps by rotating the direction of door 2 to match the heading direction of door 1, in which the heading direction is defined as towards outside of the door
     *
     * @param AngleOfDoor1 the heading direction of the door is defined as outside
     * @param AngleOfDoor2
     * @return AlignedAngle
     */
    private float alignTwoDoors(float AngleOfDoor1, float AngleOfDoor2) {
        return (float) (AngleOfDoor1 - (AngleOfDoor2 - Math.PI)); //
    }

    /**
     * execute A* path planning
     *
     * @param mStart
     * @param mTarget
     * @param mSubmap
     * @param mSession
     * @return
     */
    private int executeAstarAlgorithm(Pose2D mStart, Pose2D mTarget, SubmapID mSubmap, SessionID mSession) {
        // For the A* path-finding, the basic unit used in algorithm is (grid, grid) instead of (mm, mm)
        int result = e_rtn.Initial;
        LocalSegPath.clear();
        int StartXPixel = mMotionUtil.FloatDiv(mStart.x, gridWidth, FactorM2CM), StartYPixel = mMotionUtil.FloatDiv(mStart.y, gridWidth, FactorM2CM);
        int TargetXPixel = mMotionUtil.FloatDiv(mTarget.x, gridWidth, FactorM2CM), TargetYPixel = mMotionUtil.FloatDiv(mTarget.y, gridWidth, FactorM2CM);
        int[] Start = new int[]{StartXPixel, StartYPixel, 0};     // int Start[] = {(int) xA, (int) yA, (int) thetaA}; //
        int[] Target = new int[]{TargetXPixel, TargetYPixel, 0};     // int Target[] = {(int) xB, (int) yB, (int) thetaB};

        Log.i(TAG, String.format("getAstarPath From (%d, %d, %.3f deg) to (%d, %d, %.3f deg)", Start[0], Start[1], Math.toDegrees(mStart.theta), Target[0], Target[1], Math.toDegrees(mTarget.theta)));

        // Check if the sub-map.bmp is existed or not. If not, load the bitmap and save it as the sub-map.bmp
//        int[] gridPath = NativeGoFromAToB3(Start, Target, BitmapToArray(UriToBitmap(UriList, mSession, mSubmap)));
//        int[] gridPath = NativeGoFromAToB3(Start, Target, MapList.get(MapIDToListIndex(mSession, mSubmap)));
        int[] gridPath = NativeGoFromAToB3(Start, Target, MapList.get(indexTable[mSession.ID][mSubmap.ID]));
        // Check the points if not in the map or in the obstacle
        if (gridPath == null) {
            Log.i(TAG, String.format("No route found in (Session, Submap) = (%d, %d) from (%d, %d, %3.3f) to (%d, %d, %3.3f)!", mSession.ID, mSubmap.ID, Start[0], Start[1], mStart.theta, Target[0], Target[1], mTarget.theta));
            result = e_rtn.NoRoute;
        } else {
            for (int index = 0; index < (gridPath.length / 3); index++) {
                LocalSegPath.add(index, new Path2D(gridWidth * gridPath[index * 3], gridWidth * gridPath[index * 3 + 1], mTarget.theta, gridPath[index * 3 + 2], mSession.ID, mSubmap.ID));   // gridPath*0.05m))
                Log.i(TAG, String.format("X = %.3f(m), Y = %.3f(m), Theta = %.3f(rad), AvoidMode = %d, Session: %d, Submap: %d", LocalSegPath.get(index).x, LocalSegPath.get(index).y, LocalSegPath.get(index).theta, (int) LocalSegPath.get(index).Mode, LocalSegPath.get(index).sessionID, LocalSegPath.get(index).submapID));
            }
            result = e_rtn.Pass;
        }

        return result;
    }

    /**
     * create the potential map and fill into array
     * the potential will inverse proportion to distance from obstacle
     *
     * @param mBitmap
     * @return 2D array
     */
    private int[][] BitmapToArray(Bitmap mBitmap) {
        Log.i(TAG, String.format("BitmapToArray start!"));
        int width = mBitmap.getWidth();
        int height = mBitmap.getHeight();
        int color = Color.WHITE;
        int[][] table = new int[width][height];
        final int dir = 8;
        int[] dx = new int[]{1, 1, 0, -1, -1, -1, 0, 1};
        int[] dy = new int[]{0, 1, 1, 1, 0, -1, -1, -1};
        int gridFromObstacle = 0;
        boolean execute;
        // fill bitmap raw data into array
        for (int row = height - 1; row >= 0; row--) {
            for (int col = 0; col < width; col++) {
                color = mBitmap.getPixel(col, height - 1 - row);
                if (color != Color.WHITE) {
                    // grey or black
                    table[col][row] = 255;
                } else {
                    // create the potential map
                    execute = true;
                    gridFromObstacle = 0;
                    while (gridFromObstacle < 9 && execute) {
                        gridFromObstacle++;
                        for (int i = 0; i < dir; i++) {
                            color = mBitmap.getPixel(col + gridFromObstacle * dx[i], height - 1 - (row + gridFromObstacle * dy[i]));
                            if (color != Color.WHITE) {
                                execute = false;
                                break;
                            }
                        }
                    }
                    table[col][row] = (int) (255 - Math.pow(gridFromObstacle, 2));
//                    Log.i(TAG, String.format("table[%d][%d]: %d", col, row, table[col][row]));
                }
            }
        }
        Log.i(TAG, String.format("BitmapToArray end!"));

        return table;
    }

    /**
     * check start and target point is reachable and reasonable in sub-map
     *
     * @param mBitmapA map which start point in
     * @param start    start point
     * @param mBitmapB map which target point in
     * @param target   target point
     * @return
     */

    private int checkStartAndTargetPoint(Bitmap mBitmapA, Pose2D start, Bitmap mBitmapB, Pose2D target) {
        int result = e_rtn.Pass;
        int StartXPixel = mMotionUtil.FloatDiv(start.x, gridWidth, FactorM2CM), StartYPixel = (mBitmapA.getHeight() - 1 - mMotionUtil.FloatDiv(start.y, gridWidth, FactorM2CM));
        int TargetXPixel = mMotionUtil.FloatDiv(target.x, gridWidth, FactorM2CM), TargetYPixel = (mBitmapB.getHeight() - 1 - mMotionUtil.FloatDiv(target.y, gridWidth, FactorM2CM));
        int colorA = 0, colorB = 0;
        Log.i(TAG, String.format("BitmapA height: %d, BitmapB height: %d", mBitmapA.getHeight(), mBitmapB.getHeight()));
        Log.i(TAG, String.format("start point: (%3.3f, %3.3f) in meter to (%d, %d) in pixel", start.x, start.y, StartXPixel, StartYPixel));
        Log.i(TAG, String.format("target point: (%3.3f, %3.3f) in meter to (%d, %d) in pixel", target.x, target.y, TargetXPixel, TargetYPixel));
        if (StartXPixel < 0 || StartYPixel < 0 || StartXPixel >= mBitmapA.getWidth() || StartYPixel >= mBitmapA.getHeight()) {
            result = e_rtn.StartPointOutOfMap;
        } else if (TargetXPixel < 0 || TargetYPixel < 0 || TargetXPixel >= mBitmapB.getWidth() || TargetYPixel >= mBitmapB.getHeight()) {
            result = e_rtn.EndPointOutOfMap;
        } else {
            //Bitmap.getPixel range 0 ~ width-1, 0 ~ height-1
            colorA = mBitmapA.getPixel(StartXPixel, StartYPixel);
            colorB = mBitmapB.getPixel(TargetXPixel, TargetYPixel);
            if (colorA != Color.WHITE) result = e_rtn.ResetStartPoint;
            if (colorB != Color.WHITE) result = e_rtn.ResetEndPoint;
        }

        return result;
    }

    private Bitmap UriToBitmap(Uri uri) {
        Log.i(TAG, String.format("UriToBitmap start!"));
        try {
            ParcelFileDescriptor mFileDescriptor = null;
            mFileDescriptor = context.getContentResolver().openFileDescriptor(uri, "r");
            FileDescriptor fd = mFileDescriptor.getFileDescriptor();
            FileInputStream mFileInputStream = new FileInputStream(fd);
            Bitmap mBitmap = BitmapFactory.decodeStream(mFileInputStream);
            mFileInputStream.close();
            Log.i(TAG, String.format("UriToBitmap end!"));
            return mBitmap;
        } catch (IOException e) {
            e.printStackTrace();
            Log.i(TAG, String.format("UriToBitmap fail!"));
            return null;
        }
    }

    /**
     * @param mSessionID map sessionID
     * @param mSubmapID  map submapID
     * @return the index of List
     */
    private int MapIDToListIndex(SessionID mSessionID, SubmapID mSubmapID) {
        RobotMap mRobotMap = new RobotMap.Builder().build(getContext());
        mRobotMap.loadMapCreatedBySLAMService();
        // calculate the start map index in specific sessionID
        int index = 0;
        if (mSessionID.ID > 0) {
            for (int i = 0; i < mSessionID.ID; i++) {
                index += mRobotMap.getAllSubmapIds(i).size();
            }
        } else {
            index = mSubmapID.ID;
        }
        mRobotMap.release();

        return index;
    }

    /**
     * Parses session ID of map
     *
     * @param uri
     * @return
     */
    private int parseSessionID(Uri uri) {
        String strUri = uri.toString();
        int iFileType = strUri.indexOf(".bmp");
        int sessionID = Character.getNumericValue(strUri.charAt(iFileType - 3));
        Log.i(TAG, String.format("parseSessionID: %s, bmp: %d, sessionID: %d", strUri, iFileType, sessionID));

        return sessionID;
    }

    /**
     * Parses submap ID of map
     *
     * @param uri
     * @return
     */
    private int parseSubmapID(Uri uri) {
        String strUri = uri.toString();
        int iFileType = strUri.indexOf(".bmp");
        int submapID = Character.getNumericValue(strUri.charAt(iFileType - 1));
        Log.i(TAG, String.format("parseSubmapID: %s, bmp: %d, submapID: %d", strUri, iFileType, submapID));

        return submapID;
    }

    /**
     * release uri and map list
     */
    public void release() {
        UriList.clear();
        MapList.clear();
        Log.i(TAG, String.format("Clean the map info!"));
    }
}
