package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.util.Arrays;
import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.PoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.Drive;
import frc.robot.subsystems.GyroIO;
import frc.robot.subsystems.LimelightHelpers;
import frc.robot.subsystems.Constants.VisionDriveConstants;

public class VisionMove extends Command {

    Drive driver;
    frc.robot.subsystems.Module[] modules;
    private LinearVelocity velocityY;
    private LinearVelocity velocityX;
    private double velocityD;
    private AngularVelocity angleVelocity;
    private Rotation2d currentAngle;
    private GyroIO gyro;

    private double errorX;
    private double errorZ;
    private double errorTheta;
    private double theta;
    private double tagX;
    private double tagZ;
    private double errorD;

    private TrapezoidProfile profile;
    private TrapezoidProfile.State targetState;
    private TrapezoidProfile.State setPoint;
    private TrapezoidProfile.State currentState;
    private TrapezoidProfile.Constraints constraints;
    private Timer timer;

    private PIDController pidControllerTheta;
    private PIDController pidControllerTranslation;

    private double robotTheta;
    private Pose3d botPoseFSpace;
    private Pose3d targetPosFSpace;
    private Pose2d posDifferenceTSpace;
    private Pose2d differenceUV;
    private double xDifference;
    private double yDifference;
    private double differenceVectorLength;

    private DoubleSupplier joyX;
    private DoubleSupplier joyY;
    private DoubleSupplier joyTheta;

    private int targetTag;

    private int counter;

    @SuppressWarnings("rawtypes")
    PoseEstimator poseEstimator;

    public VisionMove(
            Drive driver, 
            GyroIO gyro, 
            frc.robot.subsystems.Module[] modules, 
            Transform3d targetPosTSpace,
            int targetTag,
            DoubleSupplier joyX,
            DoubleSupplier joyY,
            DoubleSupplier joyTheta) {

        this.driver = driver;
        this.modules = modules;
        this.gyro = gyro;   
        this.targetTag = targetTag;
        this.joyX = joyX;
        this.joyY = joyY;
        this.joyTheta = joyTheta;

        timer = new Timer();

        AprilTagFieldLayout fieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark);

        Pose3d tagPose = fieldLayout.getTagPose(targetTag).get();

        targetPosFSpace = tagPose.transformBy(targetPosTSpace);

        profile = new TrapezoidProfile(new TrapezoidProfile.Constraints(
                VisionDriveConstants.maxVelocity,
                VisionDriveConstants.maxAcceleration));

        setPoint = new TrapezoidProfile.State(0,0);
        constraints = new TrapezoidProfile.Constraints(VisionDriveConstants.maxVelocity, VisionDriveConstants.maxAcceleration);
    }

    @Override
    public void initialize() {
        currentState = new TrapezoidProfile.State(0.0,0.0);

        counter = 0;
        currentAngle = new Rotation2d(Degrees.of(0));

        pidControllerTranslation = new PIDController(
            VisionDriveConstants.translationKP, 
            VisionDriveConstants.translationKI, 
            VisionDriveConstants.translationKD);
        pidControllerTranslation.setSetpoint(0);

        pidControllerTheta = new PIDController(
            VisionDriveConstants.rotationKP, 
            VisionDriveConstants.rotationKI,
            VisionDriveConstants.rotationKD);
        pidControllerTheta.setTolerance(Radians.convertFrom(2, Degrees));
        pidControllerTheta.enableContinuousInput(-Math.PI, Math.PI);
        pidControllerTheta.setSetpoint(0);
    }

    @Override
    public void execute() {
        counter++;

        LimelightHelpers.SetRobotOrientation("limelight-one", gyro.getYawPosition(driver.gyroInputs).getDegrees(), 0, 0, 0, 0, 0);

        Pose3d camPoseTSpace = LimelightHelpers.toPose3D(LimelightHelpers.getCameraPose_TargetSpace("limelight-one"));
    
        robotTheta = camPoseTSpace.getRotation().getY()*-1;
        tagX = camPoseTSpace.getX();
        tagZ = camPoseTSpace.getZ()*-1;
        theta = Math.atan2(tagX, tagZ);

        LimelightHelpers.RawFiducial[] fiducials = LimelightHelpers.getRawFiducials("limelight-one");

        if (Arrays.stream(fiducials).anyMatch(fiducial -> fiducial.id == targetTag)) {
            timer.start();

            Pose2d poseEstimatPose2d = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight-one").pose;

            botPoseFSpace = new Pose3d(poseEstimatPose2d);

            xDifference = targetPosFSpace.getX() - botPoseFSpace.getX();
            yDifference = targetPosFSpace.getY() -  botPoseFSpace.getY();
            posDifferenceTSpace = new Pose2d(xDifference, yDifference, new Rotation2d(0));

            differenceVectorLength = Math.sqrt(xDifference * xDifference + yDifference * yDifference);
            differenceUV = new Pose2d(xDifference/differenceVectorLength, yDifference/differenceVectorLength, new Rotation2d(0));

            errorD = differenceVectorLength;
            errorX = -differenceUV.getX();
            errorZ = differenceUV.getY();
            errorTheta = theta - robotTheta;
            
            targetState = new TrapezoidProfile.State(0.0, 0);
            currentState = new TrapezoidProfile.State(errorD, 0.0);
            
            velocityD = pidControllerTranslation.calculate(profile.calculate(timer.get(), targetState, setPoint).velocity);
            velocityY = MetersPerSecond.of(velocityD * differenceUV.getY());
            velocityX = MetersPerSecond.of(velocityD * differenceUV.getX());
            angleVelocity = RadiansPerSecond.of(pidControllerTheta.calculate(errorTheta)).unaryMinus();
            currentAngle = gyro.getYawPosition(driver.gyroInputs);
        }

        Logger.recordOutput("limelightcamera", camPoseTSpace);
        Logger.recordOutput("errorX", errorX);
        Logger.recordOutput("errorZ", errorZ);
        Logger.recordOutput("errorD", errorD);
        Logger.recordOutput("theta error", errorTheta);
        Logger.recordOutput("robot theta", robotTheta);
        Logger.recordOutput("velocity D", velocityD);
        Logger.recordOutput("theta", theta);
        Logger.recordOutput("bot pose t space", LimelightHelpers.getBotPose_TargetSpace("limelight-one"));
        Logger.recordOutput("poseFSpace", botPoseFSpace);
        Logger.recordOutput("targetPoseFSpace", targetPosFSpace);
        Logger.recordOutput("pos Differance TSpace", posDifferenceTSpace);
        Logger.recordOutput("difference UV", differenceUV);
        Logger.recordOutput("time since last tag", counter);

        if (Arrays.stream(fiducials).anyMatch(fiducial -> fiducial.id == targetTag)) {
            Logger.recordOutput("z value", camPoseTSpace.getZ());
            counter = 0;
        }

        if (counter >= 25) {
            driver.setSwerveValues(
                MetersPerSecond.of(joyX.getAsDouble()), 
                MetersPerSecond.of(joyY.getAsDouble()), 
                RadiansPerSecond.of(joyTheta.getAsDouble()), 
                currentAngle);
            timer.stop();
            timer.reset();
            return;
        }

        if (Math.abs(errorX) < 0.05) {
            velocityX = MetersPerSecond.of(0);
        }

        if (Math.abs(errorZ) < 0.05) {
            velocityY = MetersPerSecond.of(0);
        }

        if (Math.abs(errorTheta) < Radians.convertFrom(1, Degrees)) {
            angleVelocity = RotationsPerSecond.of(0);
        }

        
        //driver.setSwerveValues(MetersPerSecond.of(0), MetersPerSecond.of(0), RadiansPerSecond.of(0), currentAngle);


        driver.setSwerveValues(velocityX, velocityY, angleVelocity, currentAngle);
    }

    @Override
    public void end(boolean interrupted) {
        
        modules[0].setSpeedDrive(RotationsPerSecond.of(0));
        modules[0].setTurnPosition(Degrees.of(0));

        modules[1].setSpeedDrive(RotationsPerSecond.of(0));
        modules[1].setTurnPosition(Degrees.of(0));

        modules[2].setSpeedDrive(RotationsPerSecond.of(0));
        modules[2].setTurnPosition(Degrees.of(0));

        modules[3].setSpeedDrive(RotationsPerSecond.of(0));
        modules[3].setTurnPosition(Degrees.of(0));
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}                    