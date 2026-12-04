package frc.robot.subsystems;

import java.util.function.BooleanSupplier;


import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.subsystems.vision.Odometry;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.PIDCommand;
import edu.wpi.first.wpilibj2.command.ProfiledPIDCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotContainer;
import frc.robot.Superstructure;
import frc.robot.subsystems.drivetrain.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.Camera;
import redrocklib.logging.SmartDashboardNumber;

public class AutoAlign extends SubsystemBase{
    private static AutoAlign instance = null;
    CommandSwerveDrivetrain csd = CommandSwerveDrivetrain.getInstance();
    
    private Field2d field2d = new Field2d();
    
    SmartDashboardNumber offset = new SmartDashboardNumber("AutoAlign/alignOffset", 0.1);
    //PID and movement
    private SmartDashboardNumber maxTranslationSpeed = new SmartDashboardNumber("AutoAlign/maxTranslationSpeed", .5);
    private SmartDashboardNumber maxRotationSpeed = new SmartDashboardNumber("AutoAlign/maxRotationSpeed", 3);

    private SmartDashboardNumber thetaP = new SmartDashboardNumber("AutoAlign/Theta/thetaP", 6);
    private SmartDashboardNumber thetaD = new SmartDashboardNumber("AutoAlign/Theta/thetaD", 0.3);
    private PIDController pidTheta = new PIDController(thetaP.getNumber(), 0, thetaD.getNumber());
    private SmartDashboardNumber kS = new SmartDashboardNumber("AutoAlign/Theta/kS", 0);
    
    private SmartDashboardNumber xP = new SmartDashboardNumber("AutoAlign/X/xP", 1);
    private SmartDashboardNumber xD = new SmartDashboardNumber("AutoAlign/X/xD", 0);
    private PIDController pidX = new PIDController(xP.getNumber(), 0, xD.getNumber());

    private SmartDashboardNumber yP = new SmartDashboardNumber("AutoAlign/Y/yP", 1);
    private SmartDashboardNumber yD = new SmartDashboardNumber("AutoAlign/Y/yD", 0);
    private PIDController pidY = new PIDController(yP.getNumber(), 0, yD.getNumber());

    //Alignment Thresholds
    private SmartDashboardNumber translationThreshold = new SmartDashboardNumber("AutoAlign/translationThreshold", 0.5);
    private SmartDashboardNumber rotationThreshold = new SmartDashboardNumber("AutoAlign/rotationThreshold", 0.5);
    
    //Interfacing with CSD, this is a robot centric pose because this uses 2d tracking
    private final SwerveRequest.RobotCentric swerveRequest = new SwerveRequest.RobotCentric();

    //Odometry variables
    private final Odometry odometry = Odometry.getInstance();
    private Pose2d relativePose2d = new Pose2d();

    //Sim stuff
    private SmartDashboardNumber simX = new SmartDashboardNumber("AutoAlign/Sim/x", 0);
    private SmartDashboardNumber simY = new SmartDashboardNumber("AutoAlign/Sim/y", 0);
    private SmartDashboardNumber simTheta = new SmartDashboardNumber("AutoAlign/Sim/theta", 20);

    //stupid 
    int isRed = 1;
    int isAuto = 0;

    //The target exists to be used in the methods here; it gets set in the autoAlignToTarget method and gets interfaced by the odometry logic in periodic.
    private int target = -1;

    private AutoAlign(){
        super("AutoAlign");
        //Theta can loop around like a circle
        pidTheta.enableContinuousInput(-Math.PI, Math.PI);
        SmartDashboard.putData("AutoAlign/AngleOnlySim", autoAlignToTarget(true));
    }

    //Request builders, use PID and clamp to max translation and rotation speeds.
    private double getYPID(double distY){
        return MathUtil.clamp(pidY.calculate(0,distY), -this.maxTranslationSpeed.getNumber(),this.maxTranslationSpeed.getNumber());
    }
    
    private double getXPID(double distX){
        return MathUtil.clamp(pidX.calculate(0,distX), -this.maxTranslationSpeed.getNumber(),this.maxTranslationSpeed.getNumber());
    }
    
    private double getAnglePID(double distTheta){
        return MathUtil.clamp(pidTheta.calculate(0,distTheta+isRed*isAuto*(Math.PI/2 + offset.getNumber())), -this.maxRotationSpeed.getNumber(),this.maxRotationSpeed.getNumber());
    }


    //sets the target for odometry, resets the PID to clear stored values when aligning to something new, activates PID until aligned or interrupted(if interrupted sets velocities to 0) 
    public Command autoAlignToTarget(boolean angleOnly){
        LED.autoAligning = true;
        return angleOnly 
            ? alignAngle()
            : Commands.sequence(alignAngle(), 
                Commands.sequence(Commands.runOnce(() -> {}),
                    Commands.runOnce(() -> this.resetPID()),
                    Commands.run(() -> this.alignX(), csd)
                    .until(() -> this.alignedToTargetAngleOnly())).
                    finallyDo(() -> stopAutoAlign())
            );
    }

    public Command alignAngle(){
        return
        Commands.sequence(Commands.runOnce(() -> {}),
                Commands.runOnce(() -> this.resetPID()),
                Commands.run(() -> this.alignAngleOnly(), csd)
                .until(() -> this.alignedToTargetAngleOnly())).
                finallyDo(() -> stopAutoAlign());
    }

    

    public void stopAutoAlign(){
        LED.autoAligning = false;
        csd.setControl(swerveRequest.withVelocityX(0).withVelocityY(0).withRotationalRate(0));
    }

    
    public void alignAngleOnly(){
        if(this.relativePose2d == null){
            stopAutoAlign(); 
            return;
        }
        
        double thetaRadians = this.relativePose2d.getRotation().getRadians();
        double anglePID = getAnglePID(thetaRadians);
        double kS = this.kS.getNumber() * anglePID>0?1:-1; 
        csd.setControl(swerveRequest.
                        withVelocityX(0).
                        withVelocityY(0).
                        withRotationalRate(anglePID + kS));
    }

    //each tick this method runs while auto aligning. It takes in the dimensions boolean[], which has whether a certain component is aligning(true means aligning), and applies a request to the swerve if the cams have a valid robot pose.
    private void align(){
        if(this.relativePose2d == null) return;
        
        csd.setControl(swerveRequest.
                        withVelocityX(getXPID(this.relativePose2d.getX())).
                        withVelocityY(getYPID(this.relativePose2d.getY())).
                        withRotationalRate(getAnglePID(this.relativePose2d.getRotation().getRadians())));
        SmartDashboard.putNumber("AutoAlign/commandedOmega", getAnglePID(this.relativePose2d.getRotation().getRadians()));
        SmartDashboard.putNumber("AutoAlign/measuredOmega", csd.getState().Speeds.omegaRadiansPerSecond);
    }

    private void alignX(){
        if(this.relativePose2d == null) return;
        csd.setControl(swerveRequest.
                        withVelocityX(getXPID(this.relativePose2d.getX())).
                        withVelocityY(0).
                        withRotationalRate(0));
        
    }


    public boolean alignedToTargetAngleOnly() {
        if(this.relativePose2d == null) return false;
        return (Math.abs(this.relativePose2d.getRotation().getRadians()-isRed*isAuto*(Math.PI/2 + offset.getNumber())) < Units.degreesToRadians(this.rotationThreshold.getNumber())); 
    }

    public boolean alignedToTarget() {
        if(this.relativePose2d == null) return false;
        return (Math.abs(this.relativePose2d.getX()) < this.translationThreshold.getNumber()) &&
               (Math.abs(this.relativePose2d.getY()) < this.translationThreshold.getNumber()) &&
               (Math.abs(this.relativePose2d.getRotation().getRadians()) < this.rotationThreshold.getNumber()); 
    }


    //PID Methods
    private void resetPID(){
        this.pidTheta.reset();
        this.pidY.reset();
        this.pidX.reset();
    }

    private void updatePID(){
        if(thetaP.hasChanged() || thetaD.hasChanged()){
            pidTheta.setP(this.thetaP.getNumber());
            pidTheta.setD(this.thetaD.getNumber());
        }
        if(yP.hasChanged() || yD.hasChanged()){
            pidY.setP(this.yP.getNumber());
            pidY.setD(this.yD.getNumber());
        }
        if(xP.hasChanged() || xD.hasChanged()){
            pidX.setP(this.xP.getNumber());
            pidX.setD(this.xD.getNumber());
        }
    }

    @Override
    public void periodic(){
        updatePID();
        this.target = (int) SmartDashboard.getNumber("Superstructure/dockTargetInt", -1);
        isRed = SmartDashboard.getBoolean("Camera/is-red-alliance", false)?1:-1;
        isAuto = SmartDashboard.getBoolean("Autos/isAuto", false)? 0:1;
        // Update odometry values
        Double distFromTarget = null;
        Double angleFromTarget = null;
        Rotation2d yaw = target!=-1 ? odometry.get2dYawToTargetAllCams(target):null;
        SmartDashboard.putNumber("AutoAlign/Theoretical-target", target);

        if(yaw != null){
            distFromTarget = odometry.get2dDistToTargetAllCams(this.target);
            angleFromTarget = yaw.getRadians();
        }

        if(distFromTarget == null || angleFromTarget == null){
            this.relativePose2d = null;
        }
        else{
            Translation2d translationFromTarget = odometry.getRobotToTargetPosAllCams(target);
            translationFromTarget = translationFromTarget.minus(new Translation2d(0.6, 0));
            this.relativePose2d = new Pose2d(translationFromTarget, yaw);
        }

        // this.relativePose2d = target != -1 ? odometry.getRelativePosToTargetAllCams(target): null;

        if(this.relativePose2d != null){
            field2d.setRobotPose(relativePose2d);
            SmartDashboard.putData("AutoAlign/relative-field-pos", field2d);
            SmartDashboard.putNumber("AutoAlign/Relative-X-from-Target", this.relativePose2d.getX());
            SmartDashboard.putNumber("AutoAlign/Relative-Y-from-Target", this.relativePose2d.getY());
            SmartDashboard.putNumber("AutoAlign/Relative-Theta-from-Target", this.relativePose2d.getRotation().getDegrees());
            SmartDashboard.putNumber("AutoAlign/Relative-Theta-from-Target-Radians", this.relativePose2d.getRotation().getRadians());
            for(int i = 0; i<4; i++)
            SmartDashboard.putNumber("AutoAlign/TargetAngles/Relative-Angle-From-Target-" + i, odometry.get2dYawToTargetAllCams(i).getDegrees());
        }
        else LED.autoAligning = false;
        SmartDashboard.putBoolean("AutoAlign/alignedToTargetTheta", this.alignedToTargetAngleOnly());

    }

    @Override
    public void simulationPeriodic(){
        double error = simTheta.getNumber() - csd.getState().Pose.getRotation().getDegrees();
        this.relativePose2d = new Pose2d(simX.getNumber(), simY.getNumber(), Rotation2d.fromDegrees(error));
        SmartDashboard.putNumber("AutoAlign/sim/errorYaw", error);
        SmartDashboard.putNumber("AutoAlign/sim/currentYaw", csd.getState().Pose.getRotation().getDegrees());
    }

    public static AutoAlign getInstance(){
        if(instance == null) instance = new AutoAlign();
        return instance;
    }
}
