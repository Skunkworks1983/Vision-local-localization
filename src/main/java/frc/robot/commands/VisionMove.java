package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meter;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.util.ArrayList;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.estimator.PoseEstimator;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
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
    private LinearVelocity velocityX;
    private LinearVelocity velocityZ;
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

    private ArrayList<Double> rollingAverageArrayZ;
    private ArrayList<Double> rollingAverageArrayX;
    private ArrayList<Double> rollingAverageArrayTheta;
    private double rollingAverageZ;
    private double rollingAverageX;
    private double rollingAverageTheta;
    private int rollingAverageCap;

    private int counter;

    @SuppressWarnings("rawtypes")
    PoseEstimator poseEstimator;

    public VisionMove(
            Drive driver, 
            GyroIO gyro, 
            frc.robot.subsystems.Module[] modules, 
            Joystick rightJoystick,
            Joystick leftJoystick) {
        this.driver = driver;
        this.modules = modules;
        this.rightJoystick = rightJoystick;
        this.leftJoystick = leftJoystick;
        this.gyro = gyro;   
        rollingAverageArrayZ = new ArrayList<Double>();
        rollingAverageArrayX = new ArrayList<Double>();
        rollingAverageArrayTheta = new ArrayList<Double>();
    }

    @Override
    public void initialize() {
        setpoint = 1.0;
        kp = 0.5;
        anglekp = 0.005;
        rollingAverageCap = 1;
        counter = 0;
    }

    @Override
    public void execute() {
        counter++;

        Pose3d lemon = LimelightHelpers.toPose3D(LimelightHelpers.getCameraPose_TargetSpace("limelight-one"));
    
        tagX = lemon.getX();
        tagZ = lemon.getZ();
        theta = Math.atan2(tagX, tagZ);

        if (LimelightHelpers.getRawFiducials("limelight-one").length != 0) {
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
        }

        errorX = -rollingAverageX;
        errorZ = setpoint + rollingAverageZ;
        errorTheta = rollingAverageTheta;

        velocityX = MetersPerSecond.of(errorX * kp);
        velocityZ = MetersPerSecond.of(errorZ * kp);
        angleVelocity = RadiansPerSecond.of(errorTheta * anglekp);
        currentAngle = (gyro.getYawPosition(driver.gyroInputs));

        Logger.recordOutput("limelightcamera", lemon);
        Logger.recordOutput("errorX", errorX);
        Logger.recordOutput("errorZ", errorZ);
        Logger.recordOutput("theta error", errorTheta);
        Logger.recordOutput("camera angle", lemon.getRotation().getAngle());
        Logger.recordOutput("rolling average z", rollingAverageZ);
        Logger.recordOutput("rolling average theta", rollingAverageTheta);
        Logger.recordOutput("rolling average X", rollingAverageX);
        Logger.recordOutput("theta", theta);

        if (LimelightHelpers.getRawFiducials("limelight-one").length != 0) {
            Logger.recordOutput("z value", lemon.getZ());
            counter = 0;
        }

        if (counter >= 25) {
             driver.setSwerveValues(MetersPerSecond.of(0), MetersPerSecond.of(0), RadiansPerSecond.of(0), currentAngle);
             return;
        }

        if (Math.abs(errorX) < 0.05) {
            velocityX = MetersPerSecond.of(0);
        }

        if (Math.abs(errorZ) < 0.05) {
            velocityZ = MetersPerSecond.of(0);
        }

        if (Math.abs(errorTheta) < Radians.convertFrom(15, Degrees)) {
            angleVelocity = RotationsPerSecond.of(0);
        }

        driver.setSwerveValues(velocityZ, velocityX, angleVelocity, currentAngle);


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