package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meter;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.lang.reflect.Array;
import java.util.ArrayList;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.PoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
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
    // private double joystickIntensity;
    // private double joystickIntensity2;
    // private double joystickAngle;
    // private Angle joystickAngle2;
    private Joystick rightJoystick;
    private Joystick leftJoystick;
    private LinearVelocity velocityY;
    private LinearVelocity velocityX;
    private double velocityD;
    private AngularVelocity angleVelocity;
    private Rotation2d currentAngle;
    private double deadband = 0.1;
    private double VelocityXDeadband;
    private double VelocityZDeadband;
    private double Angle;
    private double X;
    private GyroIO gyro;

    private double errorX;
    private double setpoint;
    private double kp;
    private double anglekp;
    private double errorZ;
    private double errorTheta;
    private double theta;
    private double tagX;
    private double tagZ;
    private double errorD;

    private PIDController pidControllerTheta;

    private ArrayList<Double> rollingAverageArrayZ;
    private ArrayList<Double> rollingAverageArrayX;
    private ArrayList<Double> rollingAverageArrayTheta;
    private double rollingAverageZ;
    private double rollingAverageX;
    private double rollingAverageTheta;
    private int rollingAverageCap;

    private Pose3d botPoseFSpace;
    private Pose3d targetPosFSpace;
    private Pose2d posDifferenceTSpace;
    private Pose2d differenceUV;
    private double xDifference;
    private double yDifference;
    private double differenceVectorLength;

    private Transform3d targetToField;

    private int counter;

    @SuppressWarnings("rawtypes")
    PoseEstimator poseEstimator;

    public VisionMove(
            Drive driver, 
            GyroIO gyro, 
            frc.robot.subsystems.Module[] modules, 
            Joystick rightJoystick,
            Joystick leftJoystick,
            Pose3d targetPosTSpace) {
        this.driver = driver;
        this.modules = modules;
        this.rightJoystick = rightJoystick;
        this.leftJoystick = leftJoystick;
        this.gyro = gyro;   
        rollingAverageArrayZ = new ArrayList<Double>();
        rollingAverageArrayX = new ArrayList<Double>();
        rollingAverageArrayTheta = new ArrayList<Double>();

        AprilTagFieldLayout fieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark);

        Pose3d tagPose = fieldLayout.getTagPose(13).get();

        targetToField = new Transform3d(tagPose, new Pose3d());

        targetPosFSpace = targetPosTSpace.transformBy(targetToField);
    }

    @Override
    public void initialize() {
        setpoint = 1.0;
        kp = 0.5;
        anglekp = 0.01;
        rollingAverageCap = 1;
        counter = 0;
        pidControllerTheta = new PIDController(anglekp, 0, 0);
        pidControllerTheta.setTolerance(Radians.convertFrom(2, Degrees));
        pidControllerTheta.enableContinuousInput(-Math.PI, Math.PI);
        pidControllerTheta.setSetpoint(0);
    }

    @Override
    public void execute() {
        counter++;

        Pose3d camPoseTSpace = LimelightHelpers.toPose3D(LimelightHelpers.getCameraPose_TargetSpace("limelight-one"));
    
        tagX = camPoseTSpace.getX();
        tagZ = camPoseTSpace.getZ();
        theta = Math.atan2(tagX, tagZ);

        if (LimelightHelpers.getRawFiducials("limelight-one").length != 0) {

            botPoseFSpace = new Pose3d(LimelightHelpers.getBotPose3d);

            rollingAverageArrayZ.add(tagZ);
            if (rollingAverageArrayZ.size() > rollingAverageCap) {
                rollingAverageArrayZ.remove(0);
            }
            rollingAverageZ = 0;
            for (int i = 0; i < rollingAverageArrayZ.size(); i++) {
                rollingAverageZ = rollingAverageZ + rollingAverageArrayZ.get(i);
            }
            rollingAverageZ = rollingAverageZ / rollingAverageArrayZ.size();


            rollingAverageArrayX.add(tagX);
            if (rollingAverageArrayX.size() > rollingAverageCap) {
                rollingAverageArrayX.remove(0);
            }
            rollingAverageX = 0;
            for (int i = 0; i < rollingAverageArrayX.size(); i++) {
                rollingAverageX = rollingAverageX + rollingAverageArrayX.get(i);
            }
            rollingAverageX = rollingAverageX / rollingAverageArrayX.size();


            rollingAverageArrayTheta.add(theta);
            if (rollingAverageArrayTheta.size() > rollingAverageCap) {
                rollingAverageArrayTheta.remove(0);
            }
            rollingAverageTheta = 0;
            for (int i = 0; i < rollingAverageArrayTheta.size(); i++) {
                rollingAverageTheta = rollingAverageTheta + rollingAverageArrayTheta.get(i);
            }
            rollingAverageTheta = rollingAverageTheta / rollingAverageArrayTheta.size();

            xDifference = targetPosFSpace.getX() - botPoseFSpace.getX();
            yDifference = targetPosFSpace.getY() - botPoseFSpace.getY();
            posDifferenceTSpace = new Pose2d(xDifference, yDifference, new Rotation2d(0));

            differenceVectorLength = Math.sqrt(xDifference * xDifference + yDifference * yDifference);
            differenceUV = new Pose2d(xDifference/differenceVectorLength, yDifference/differenceVectorLength, new Rotation2d(0));

            errorD = differenceVectorLength;
            errorX = -rollingAverageX;
            errorZ = setpoint + rollingAverageZ;
            errorTheta = pidControllerTheta.calculate(theta);
            
            velocityD = differenceVectorLength * kp;
            velocityY = MetersPerSecond.of(velocityD * differenceUV.getY());
            velocityX = MetersPerSecond.of(velocityD * differenceUV.getX());
            angleVelocity = RadiansPerSecond.of(errorTheta * anglekp);
            currentAngle = (gyro.getYawPosition(driver.gyroInputs));
        }

        Logger.recordOutput("limelightcamera", camPoseTSpace);
        Logger.recordOutput("errorX", errorX);
        Logger.recordOutput("errorZ", errorZ);
        Logger.recordOutput("theta error", errorTheta);
        Logger.recordOutput("camera angle", camPoseTSpace.getRotation().getAngle());
        Logger.recordOutput("rolling average z", rollingAverageZ);
        Logger.recordOutput("rolling average theta", rollingAverageTheta);
        Logger.recordOutput("rolling average X", rollingAverageX);
        Logger.recordOutput("theta", theta);
        Logger.recordOutput("robo pose t space", LimelightHelpers.getBotPose_TargetSpace("limelight-one"));
        Logger.recordOutput("poseTSpace", botPoseFSpace);
        Logger.recordOutput("pos Differance TSpace", posDifferenceTSpace);

        if (LimelightHelpers.getRawFiducials("limelight-one").length != 0) {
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

        if (Math.abs(errorTheta) < Radians.convertFrom(15, Degrees)) {
            angleVelocity = RotationsPerSecond.of(0);
        }

        
        driver.setSwerveValues(MetersPerSecond.of(0), MetersPerSecond.of(0), RadiansPerSecond.of(0), currentAngle);

        //driver.setSwerveValues(velocityZ, velocityX, angleVelocity, currentAngle);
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