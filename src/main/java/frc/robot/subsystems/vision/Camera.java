package frc.robot.subsystems.vision;

import java.lang.reflect.Field;
import java.util.List;
import java.util.function.Supplier;

import org.photonvision.PhotonCamera;
import org.photonvision.PhotonUtils;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Superstructure;
import frc.robot.Superstructure.DockColumns;
import redrocklib.logging.SmartDashboardBoolean;
import redrocklib.logging.SmartDashboardNumber;


public class Camera extends SubsystemBase{
    private final Superstructure superstructure = Superstructure.getInstance();
    private PhotonCamera cam;
    private PhotonPipelineResult result;
    private PhotonTrackedTarget target;
    private Pose2d visionPos;
    private Pose2d robotPos;
    private Field2d fieldPosC = new Field2d();   
    private int[] validTags = {4, 8};
    private Transform3d robotToCamera;


    private double[] tagToTargetOffsets = {0, 0, 0, 0};
    private Pose3d[] tagPose3ds = { 
        new Pose3d(new Translation3d(9.3340855482, 5.0668855482, 0.6096), new Rotation3d(0, 0, Math.toRadians(45))), //red (roll: 90 deg, yaw: 135 deg)
        new Pose3d(new Translation3d(7.1251144518, 2.8579144518, 0.6096), new Rotation3d(0, 0, Math.toRadians(225)))  //blue (roll: 90 deg, yaw: 135 deg)  
    };

    Rotation2d blueDockAngle = Rotation2d.fromDegrees(225);
    private Pose2d[] blueDockTargets = { //TODO use field cad
        new Pose2d(6.558322799,  3.3726817484, blueDockAngle), //furthest to the left facing dock
        new Pose2d(6.923765807, 3.0103228592, blueDockAngle),
        new Pose2d(7.2767015756, 2.6513847404, blueDockAngle),
        new Pose2d(7.6421862904, 2.2953930978, blueDockAngle)
    };

    Rotation2d redDockAngle =  Rotation2d.fromDegrees(45);
    private Pose2d[] redDockTargets = {
        new Pose2d(9.8613397134, 4.5168199732, redDockAngle), //furthest to the left looking at the doc
        new Pose2d(9.5021361392, 4.8759766844,redDockAngle),
        new Pose2d(9.1429333778, 5.2351532838, redDockAngle),
        new Pose2d(8.7837315308, 5.5943176404, redDockAngle)
    };


    private Double distToTag = null;
    private Double phi = null;
    private double cameraHeight; //meters
    private double cameraPitch; //radians



    //timetamp stuff for target
    private double latestResultTimeStamp = 0;
    private SmartDashboardNumber oldThreshold = new SmartDashboardNumber("Camera/target-too-old-threshold", 0.25);

    private Supplier<Rotation2d> gyroAngle;

    private SmartDashboardNumber maxAmbiguity = new SmartDashboardNumber("Camera/max-ambiguity", 0.2);
    private SmartDashboardNumber maxDistFromTagTakingMeas = new SmartDashboardNumber("Camera/max-distance-from-tag", 5); //in meters
   
    private SmartDashboardBoolean isRedAlliance = new SmartDashboardBoolean("Camera/is-red-alliance", true);

    private String cameraName;

    public Camera(String camName, Supplier<Rotation2d> gyroAngle, double x, double y, double z, double roll, double pitch, double yaw){
        super("Camera: " + camName);

        this.gyroAngle = gyroAngle;
        this.cameraName = camName;

        cam = new PhotonCamera(camName);
        List<PhotonPipelineResult> unreadResults = cam.getAllUnreadResults();
        if(!unreadResults.isEmpty()){
            result = unreadResults.get(unreadResults.size() -1);
            target = result.getBestTarget();
        }
        else{
            target = null;
            result = null;
        }


        this.robotToCamera = new Transform3d(
            new Translation3d(x, y, z),
            new Rotation3d(roll, pitch, yaw)
        );
    }


    public boolean getIsRedAlliance(){
        return isRedAlliance.getValue();
    }
   
    public Transform3d getValidTagMeasurements(){
        if(target == null || distToTag == null) return null;
        if((target.getFiducialId() == validTags[0] || target.getFiducialId() == validTags[1])){
            if(target.getPoseAmbiguity() < this.maxAmbiguity.getNumber() && distToTag <= this.maxDistFromTagTakingMeas.getNumber()){
                return target.getBestCameraToTarget();
            }
        }
        return null;
    }


    //0-3, 0 left, 1 left-middle, 2 right-middle, 3 right
    public Double getDistToTarget(int targetCol){ //returns distance in meters
        if(robotPos == null) return null;
        return isRedAlliance.getValue()
            ? PhotonUtils.getDistanceToPose(robotPos, redDockTargets[targetCol])
            : PhotonUtils.getDistanceToPose(robotPos, blueDockTargets[targetCol]);
    }
   
    public Rotation2d getYawToTarget(int target){ //returns yaw in degrees
        if(robotPos == null) return null;
        return isRedAlliance.getValue()
            ? PhotonUtils.getYawToPose(robotPos, redDockTargets[target])
            : PhotonUtils.getYawToPose(robotPos, blueDockTargets[target]);
    }

    //law of cosines sqrt(a^2 + b^2 - 2abcos(theta))
    public Double getDistToPosNotFieldRelative(){
        if(target == null) return null;
        double a = tagToTargetOffsets[superstructure.getIntDockCol(superstructure.getDockColumn())];
        return Math.sqrt(a*a + distToTag*distToTag - 2*a*distToTag*Math.cos(Units.degreesToRadians(phi)));
    }

    public Double getYawToPosNotFieldRelative(){
        if(target == null) return null;
        double a = tagToTargetOffsets[superstructure.getIntDockCol(superstructure.getDockColumn())];
        return Math.asin((a*Math.sin(phi))/getDistToPosNotFieldRelative());
    }
    //gives in error, so when at target will be 0
    public Pose2d getRelativePosToTarget(int target){
        if(robotPos == null) return null;
        Pose2d tarPose2d = isRedAlliance.getValue()
            ? redDockTargets[target]
            : blueDockTargets[target];
        return tarPose2d.relativeTo(robotPos);
    }

    public Pose2d getRobotPose2d(){
        return this.robotPos;
    }
   
    public PhotonCamera getPhotonCamera(){
        return cam;
    }

    public Transform3d getRobotToCamera(){
        return this.robotToCamera;
    }

    public double getLatestTimeStamp(){
        return this.latestResultTimeStamp;
    }

    @Override
    public void periodic(){
        List<PhotonPipelineResult> unreadResults = cam.getAllUnreadResults();
        if(!unreadResults.isEmpty()){
            result = unreadResults.get(unreadResults.size() -1);
            latestResultTimeStamp = result.getTimestampSeconds();

            target = result.hasTargets()? result.getBestTarget(): null;
            if(target != null){

                SmartDashboard.putNumber("Camera/targetTag/-pitch", target.getPitch());
                SmartDashboard.putNumber("Camera/targetTag/-area", target.getArea());
                SmartDashboard.putNumber("Camera/targetTag/-ambiguity", target.getPoseAmbiguity());
                SmartDashboard.putNumber("Camera/targetTag/-yaw", target.getYaw());
                SmartDashboard.putNumber("Camera/targetTag/-skew", target.getSkew());
                SmartDashboard.putNumber("Camera/targetTag/-fiducial-id", target.getFiducialId());
            }
        }
       
        //checks if target tag measurement is too old
        boolean tooOld = Timer.getFPGATimestamp() - latestResultTimeStamp > oldThreshold.getNumber();
        if(tooOld) target = null;
       
        SmartDashboard.putBoolean("Camera/camera-latest-result", target != null);

        distToTag  = target == null? null: target.getBestCameraToTarget().getTranslation().getNorm();
        phi = target == null
            ? null
            : superstructure.getIntDockCol(superstructure.getDockColumn()) == -1
                ? null
                : superstructure.getIntDockCol(superstructure.getDockColumn()) < 2 
                    ? Math.PI/2 + target.getBestCameraToTarget().getRotation().getZ()
                    : Math.PI/2 - target.getBestCameraToTarget().getRotation().getZ();
        
        Transform3d validTagMeasures = this.getValidTagMeasurements();
        if(validTagMeasures != null){
            int idx = target.getFiducialId() == validTags[0]? 0: 1;
            visionPos = PhotonUtils.estimateFieldToRobotAprilTag(
                validTagMeasures, 
                tagPose3ds[idx], 
                robotToCamera.inverse()
            ).toPose2d();
        }
        else{
            visionPos = null;
        }
        
        robotPos = visionPos != null? new Pose2d(visionPos.getTranslation(), gyroAngle.get()): null;
        if(robotPos != null){
            fieldPosC.setRobotPose(robotPos);
            SmartDashboard.putData("Camera/" + cameraName + "/camera-field-pos", fieldPosC);
        }
    }   
}
