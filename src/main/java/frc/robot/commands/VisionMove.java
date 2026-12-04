package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.util.Arrays;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.PoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Drive;
import frc.robot.subsystems.GyroIO;
import frc.robot.subsystems.LimelightHelpers;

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
    private double kp;
    private double anglekp;
    private double errorZ;
    private double errorTheta;
    private double theta;
    private double tagX;
    private double tagZ;
    private double errorD;

    private PIDController pidControllerTheta;

    private double robotTheta;
    private Pose3d botPoseFSpace;
    private Pose3d targetPosFSpace;
    private Pose2d posDifferenceTSpace;
    private Pose2d differenceUV;
    private double xDifference;
    private double yDifference;
    private double differenceVectorLength;

    private int targetTag;

    private int counter;

    @SuppressWarnings("rawtypes")
    PoseEstimator poseEstimator;

    public VisionMove(
            Drive driver, 
            GyroIO gyro, 
            frc.robot.subsystems.Module[] modules, 
            Joystick rightJoystick,
            Joystick leftJoystick,
            Transform3d targetPosTSpace,
            int targetTag) {
        this.driver = driver;
        this.modules = modules;
        this.gyro = gyro;   
        this.targetTag = targetTag;

        AprilTagFieldLayout fieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark);

        Pose3d tagPose = fieldLayout.getTagPose(targetTag).get();

        targetPosFSpace = tagPose.transformBy(targetPosTSpace);

    }

    @Override
    public void initialize() {
        kp = 1.5;
        anglekp = 0.25;
        counter = 0;
        currentAngle = new Rotation2d(Degrees.of(0));
        pidControllerTheta = new PIDController(anglekp, 0, 0);
        pidControllerTheta.setTolerance(Radians.convertFrom(2, Degrees));
        pidControllerTheta.enableContinuousInput(-Math.PI, Math.PI);
        pidControllerTheta.setSetpoint(0);
    }

    @Override
    public void execute() {
        counter++;


        Pose3d camPoseTSpace = LimelightHelpers.toPose3D(LimelightHelpers.getCameraPose_TargetSpace("limelight-one"));
    
        robotTheta = camPoseTSpace.getRotation().getY()*-1;
        tagX = camPoseTSpace.getX();
        tagZ = camPoseTSpace.getZ()*-1;
        theta = Math.atan2(tagX, tagZ);

        LimelightHelpers.RawFiducial[] fiducials = LimelightHelpers.getRawFiducials("limelight-one");

        if (Arrays.stream(fiducials).anyMatch(fiducial -> fiducial.id == targetTag)) {

            botPoseFSpace = LimelightHelpers.getBotPose3d_wpiBlue("limelight-one");

            xDifference = targetPosFSpace.getX() - botPoseFSpace.getX();
            yDifference = targetPosFSpace.getY() -  botPoseFSpace.getY();
            posDifferenceTSpace = new Pose2d(xDifference, yDifference, new Rotation2d(0));

            differenceVectorLength = Math.sqrt(xDifference * xDifference + yDifference * yDifference);
            differenceUV = new Pose2d(xDifference/differenceVectorLength, yDifference/differenceVectorLength, new Rotation2d(0));

            errorD = differenceVectorLength;
            errorX = -differenceUV.getX();
            errorZ = differenceUV.getY();
            errorTheta = theta - robotTheta;
            
            velocityD = differenceVectorLength * kp;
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
            driver.setSwerveValues(MetersPerSecond.of(0), MetersPerSecond.of(0), RadiansPerSecond.of(0), currentAngle);
            return;
        }

        if (Math.abs(errorX) < 0.05) {
            velocityY = MetersPerSecond.of(0);
        }

        if (Math.abs(errorZ) < 0.05) {
            velocityX = MetersPerSecond.of(0);
        }

        if (Math.abs(errorTheta) < Radians.convertFrom(5, Degrees)) {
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