package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.util.datalog.IntegerArrayLogEntry;
import edu.wpi.first.wpilibj.smartdashboard.*;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import redrocklib.logging.SmartDashboardNumber;
import redrocklib.wrappers.RedRockTalon;
import frc.robot.Superstructure;

public class EndEffector extends SubsystemBase{
    private static EndEffector instance = null;

    public static enum IntakeState{
        NOTHING,
        INTAKE_SHELL,
    }

    private IntakeState intakeState = IntakeState.NOTHING;

    public static boolean getHasShell(){
        return getInstance().intakeState == IntakeState.INTAKE_SHELL;
    }

    // private final Superstructure superstructure = Superstructure.getInstance();
    private final Arm arm = Arm.getInstance();
    private final Intake intake = Intake.getInstance();

    private final RedRockTalon endEffectMotor = new RedRockTalon(31, "EndEffector/endEffectMotor"); //TODO

    //Thresholds and Limits
    private SmartDashboardNumber velocityThreshold = new SmartDashboardNumber("EndEffector/velocityThreshold", 70);
    private SmartDashboardNumber intakeVelocity = new SmartDashboardNumber("EndEffector/intaking-velocity", -200);
    private SmartDashboardNumber outakeVelocity = new SmartDashboardNumber("EndEffector/outaking-velocity", 500);
    private SmartDashboardNumber keepPieceInSpeed = new SmartDashboardNumber("EndEffector/keep-pieces-in-end-effector-velocity", 10);
    private SmartDashboardNumber currentLimit = new SmartDashboardNumber("EndEffector/current-limit", 150);
    private SmartDashboardNumber testSpeed = new SmartDashboardNumber("EndEffector/test-speed", 1000);
    private SmartDashboardNumber testIntakeSpeed = new SmartDashboardNumber("EndEffector/test-intake-speed", -220);

    private static SmartDashboardNumber lerpOffset = new SmartDashboardNumber("LERPTables/lerpOffset", 0);
    private static SmartDashboardNumber lerpL1Offset = new SmartDashboardNumber("LERPTables/lerpL1Offset", 0);
    private static SmartDashboardNumber lerpL2Offset = new SmartDashboardNumber("LERPTables/lerpL2Offset", 0);
    private static SmartDashboardNumber lerpL3Offset = new SmartDashboardNumber("LERPTables/lerpL3Offset", -50);

    private boolean accessedSpeed = false;

    public EndEffector(){
        this.endEffectMotor
        .withFeedbackConfigs(
            new FeedbackConfigs()
            .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
            .withSensorToMechanismRatio(1)
        )
        .withMotorOutputConfigs(
            new MotorOutputConfigs()
            .withInverted(InvertedValue.CounterClockwise_Positive)
            .withPeakForwardDutyCycle(1d)
            .withPeakReverseDutyCycle(-1d)
            .withNeutralMode(NeutralModeValue.Coast)
        )
        .withSlot0Configs(
            new Slot0Configs()
            .withKA(0) 
            .withKS(0.4) 
            .withKV(0.37)
            .withKP(0.6)
            .withKI(0) 
            .withKD(0) 
        )
        .withMotionMagicConfigs(
            new MotionMagicConfigs()
            .withMotionMagicAcceleration(850)
            .withMotionMagicCruiseVelocity(150)
            .withMotionMagicJerk(10000000)
        )
        .withSpikeThreshold(17)
        .withCurrentLimitConfigs(
            new CurrentLimitsConfigs()
            .withSupplyCurrentLimit(150)
            .withSupplyCurrentLimitEnable(true)
            .withStatorCurrentLimit(150)
            .withStatorCurrentLimitEnable(true)
        ).withTuningEnabled(true);
    }


    //Movement methods
    public void setSpeed(double rpm){
        endEffectMotor.motor.setControl(new VelocityVoltage(rpm/60).withSlot(0).withOverrideBrakeDurNeutral(true));
    }

    private void stop(){
        endEffectMotor.motor.setControl(new CoastOut());
    }

    public static double getLerpOffset(){
        return lerpOffset.getNumber();
    }
    public static double getLerpL1Offset(){
        return lerpL1Offset.getNumber();
    }
    public static double getLerpL2Offset(){
        return lerpL2Offset.getNumber();
    }
    public static double getLerpL3Offset(){
        return lerpL3Offset.getNumber();
    }
    //Other Methods
    public boolean atWantedVelocity(double velocity){
        return Math.abs(
            this.endEffectMotor.motor.getVelocity().getValueAsDouble()*60 - 
            velocity
        ) <= this.velocityThreshold.getNumber();
    }

    public IntakeState getIntakeState(){
        return intakeState;
    }

    public void setIntakeState(IntakeState intakeState){
        this.intakeState = intakeState;
    }

    //Commands

    public Command shootTestCommand(){
        return Commands.sequence(
            Commands.runOnce(() -> this.setSpeed(this.testSpeed.getNumber()), this),
            Commands.runOnce(() -> accessedSpeed = true),
            Commands.runOnce(() -> intakeState = IntakeState.NOTHING)
        );
    }
    public Command shootTestCommand2(double velocity){
        return Commands.sequence(
            Commands.runOnce(() -> this.setSpeed(velocity), this),
            Commands.runOnce(() -> intakeState = IntakeState.NOTHING)
        );
    }
    public Command runIntakeTestCommand(){
        return Commands.runOnce(() -> this.setSpeed(this.testIntakeSpeed.getNumber()), this);
    }
    public Command runIntakeTestCommandDutyCycle(){
        return Commands.runOnce(() -> endEffectMotor.motor.set(0.1), this);
    }
    public Command stopIntakeTestCommandDutyCycle(){
        return Commands.runOnce(() -> endEffectMotor.motor.set(0), this);
    }


    public Command shootCommand(double velocity){
        return Commands.sequence(
            Commands.runOnce(() -> this.setSpeed(velocity), this),
            Commands.runOnce(() -> intakeState = IntakeState.NOTHING)
        );
    }
    
    public Command stopEndEffectorCommand(){
        return Commands.runOnce(
            () -> this.stop(), 
            this
        );
    }

    public Command keepGamePiecesInConstantCommand(){
        return Commands.runOnce(
            () -> this.setSpeed(this.keepPieceInSpeed.getNumber()), 
            this
        );
    }

    public Command keepGamePiecesInCommand(){
        return Commands.runOnce(
            () -> this.setSpeed(arm.getPivotVelocity()*(3.0/64.0)), 
            this
        );
    }

    public Command outakeCommand(){
        return Commands.runOnce(
            () -> this.setSpeed(this.outakeVelocity.getNumber()), this
        );
    }
    

    public Command intakeCommand(){
        return new FunctionalCommand(
            () -> {
                this.setSpeed(intakeVelocity.getNumber());
                intake.startIntake();
            },
            () -> {}, 
            (interrupted) -> {
                this.stop();
                intake.stopIntake();
                if(!interrupted)
                    intakeState = IntakeState.INTAKE_SHELL;
            },
            () -> {
                return this.endEffectMotor.motor.getSupplyCurrent().getValueAsDouble() > this.currentLimit.getNumber();
            }, 
            this
        );
    }


    
    @Override
    public void periodic(){
        this.endEffectMotor.update();

        
        SmartDashboard.putBoolean("EndEffector/at-wanted-velocity", this.atWantedVelocity(0)); //TODO add distance from peg board when have odometry
    
        SmartDashboard.putNumber("EndEffector/supply-current", this.endEffectMotor.motor.getSupplyCurrent().getValueAsDouble());
        SmartDashboard.putNumber("EndEffector/velocity", this.endEffectMotor.motor.getVelocity().getValueAsDouble());
        SmartDashboard.putNumber("EndEffector/acceleration", this.endEffectMotor.motor.getAcceleration().getValueAsDouble());
    
        SmartDashboard.putBoolean("Superstructure/accessed-endeffector-speed", accessedSpeed);
        SmartDashboard.putString("Superstructure", intakeState.toString());
    }

    public static EndEffector getInstance(){
        if(instance == null) instance = new EndEffector();
        return instance;
    }
}