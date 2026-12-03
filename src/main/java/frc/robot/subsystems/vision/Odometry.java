package frc.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Vector;
import java.util.function.Supplier;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.math.numbers.N1; 
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Superstructure.DockColumns;
import frc.robot.subsystems.drivetrain.CommandSwerveDrivetrain;
import frc.robot.subsystems.drivetrain.Telemetry;


public class Odometry extends SubsystemBase{
    private static Odometry instance = null;

    private CommandSwerveDrivetrain csd = CommandSwerveDrivetrain.getInstance();

    private static ArrayList<Camera> cameras = new ArrayList<>();
   
    private static final Matrix<N3, N1> visionStdDevs  = VecBuilder.fill(0.05, 0.05, 99999999);

    private Field2d fieldPosAutos = new Field2d();

    public Odometry(){
        super("Odometry");

        Supplier<Rotation2d> gyrRotation = () -> csd.getState().Pose.getRotation();
        //x and y could be flipped along with sign, pitch could be -70 or -20, and yaw could switch signs
        cameras.add(new Camera("LeftCam", gyrRotation, -0.315, 0.287, 0.19, Units.degreesToRadians(0), -Units.degreesToRadians(20), Units.degreesToRadians(20))); //TODO name and add vals to cams
        cameras.add(new Camera("RightCam", gyrRotation, -Units.inchesToMeters(10.5089), -Units.inchesToMeters(11.295), Units.degreesToRadians(7.06149), Units.degreesToRadians(0), -Units.degreesToRadians(38.7), Units.degreesToRadians(-15)));
        cameras.add(new Camera("RightFrontFace", gyrRotation,  -Units.inchesToMeters(13.2626), -Units.inchesToMeters(11.125), Units.degreesToRadians(6.81626),Units.degreesToRadians(0), -Units.degreesToRadians(33.2), Units.degreesToRadians(30) ));
    
    }

    public Double get2dDistToTargetAllCams(int targetCol){
        for(Camera cam: cameras){
            if(cam.getValidTagMeasurements() != null)
                return cam.getDistToTarget(targetCol);
        }
        return null;
    }

    public Rotation2d get2dYawToTargetAllCams(int target){
        for(Camera cam: cameras){
            if(cam.getValidTagMeasurements() != null)
                return cam.getYawToTarget(target);
        }
        return null;
    }
    
    public Pose2d getRelativePosToTargetAllCams(int target){
        for(Camera cam: cameras){
            if(cam.getValidTagMeasurements() != null)
                return cam.getRelativePosToTarget(target);
        }
        return null;
    }

    public Translation2d getRobotToTargetPosAllCams(int target){
        for(Camera cam: cameras){
            if(cam.getValidTagMeasurements() != null)
                return cam.getRobotToTargetPos(target);
        }
        return null;
    }
    @Override
    public void periodic(){
        //For autos adds vision measurement when close to game element to hopefully reduce shifting pos
        // for(Camera camera: cameras){
        //     Pose2d pos = camera.getRobotPose2d();
        //     if(pos != null)
        //        csd.addVisionMeasurement(pos, camera.getLatestTimeStamp(), visionStdDevs);
        // }
        fieldPosAutos.setRobotPose(csd.getState().Pose);
        SmartDashboard.putData("CommandSwerveDrivetrain/fieldPosCsd", fieldPosAutos);
    }   
    public static Odometry getInstance(){
        if(instance == null) instance = new Odometry();
        return instance;
    }

}