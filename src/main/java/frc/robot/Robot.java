// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.Utils;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.util.LimelightHelpers;
import frc.robot.util.ToBlue;


public class Robot extends TimedRobot {
    private Command m_autonomousCommand;
    private boolean m_hasSeeded = false;

    private final RobotContainer m_robotContainer;
    private final Field2d m_fieldAllianceSide = new Field2d();
    private final Field2d m_fieldTrue = new Field2d();
    private final ToBlue m_toBlue = new ToBlue();
    private  Pose2d redPose = new Pose2d();
    private Pose2d bluePose = new Pose2d();
    private double timestamp = 0;

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    private final boolean kUseLimelight = true;

    public Robot() {
        m_robotContainer = new RobotContainer();
        SmartDashboard.putData("Field", m_fieldAllianceSide);
        SmartDashboard.putData("Field True", m_fieldTrue);
    }

    @Override
    public void robotPeriodic() {
        if(!DriverStation.isDisabled()){
            LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName, 3);
        }
        LimelightHelpers.PoseEstimate blueLL1 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(Constants.LimelightConstants.llName);
        LimelightHelpers.PoseEstimate redLL1  = LimelightHelpers.getBotPoseEstimate_wpiRed_MegaTag2(Constants.LimelightConstants.llName);
        LimelightHelpers.PoseEstimate blueLL2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(Constants.LimelightConstants.llName2);
        LimelightHelpers.PoseEstimate redLL2  = LimelightHelpers.getBotPoseEstimate_wpiRed_MegaTag2(Constants.LimelightConstants.llName2);

        
        if(blueLL1.tagCount>0&&blueLL2.tagCount>0){
            bluePose = new Pose2d(
            (blueLL1.pose.getX() + blueLL2.pose.getX()) / 2.0,
            (blueLL1.pose.getY() + blueLL2.pose.getY()) / 2.0,
            blueLL1.pose.getRotation().interpolate(blueLL2.pose.getRotation(), 0.5)
            );

        
            redPose = new Pose2d(
                (redLL1.pose.getX() + redLL2.pose.getX()) / 2.0,
                (redLL1.pose.getY() + redLL2.pose.getY()) / 2.0,
                redLL1.pose.getRotation().interpolate(redLL2.pose.getRotation(), 0.5)
                );
        }else{
            if(LimelightHelpers.getTV(Constants.LimelightConstants.llName)){
                bluePose = new Pose2d(blueLL1.pose.getX(),blueLL1.pose.getY(),blueLL1.pose.getRotation());
                redPose = new Pose2d(redLL1.pose.getX(),redLL1.pose.getY(),redLL1.pose.getRotation());
            }
            if(LimelightHelpers.getTV(Constants.LimelightConstants.llName2)){
                bluePose = new Pose2d(blueLL2.pose.getX(),blueLL2.pose.getY(),blueLL2.pose.getRotation());
                redPose = new Pose2d(redLL2.pose.getX(),redLL2.pose.getY(),redLL2.pose.getRotation());
            }
            
        }
        
        
        
        
        
        
        
        var alliance = DriverStation.getAlliance();
        if(alliance.isPresent()){
            
                if((redLL1!=null)&&alliance.get() == DriverStation.Alliance.Red&&redLL2!=null){
                    timestamp=(redLL1.timestampSeconds+redLL2.timestampSeconds)/2;
                }
                if(((redLL1!=null)&&redLL2!=null)||redLL1!=null){
                    timestamp=redLL1.timestampSeconds;
                }
                if(((redLL1!=null)&&redLL2!=null)||redLL2!=null){
                    timestamp=redLL2.timestampSeconds;
                }
                
                if(alliance.get() == DriverStation.Alliance.Red){
                    
                    m_robotContainer.drivetrain.addVisionMeasurement(
                    redPose,
                    timestamp,
                    VecBuilder.fill(0.7, 0.7, 9999999));
                }
                if(alliance.get() == DriverStation.Alliance.Blue){
                    m_robotContainer.drivetrain.addVisionMeasurement(
                    bluePose,
                    timestamp,
                    VecBuilder.fill(0.7, 0.7, 9999999));
                }
            }

            
            
            
        
        
        m_fieldAllianceSide.setRobotPose(m_robotContainer.drivetrain.getState().Pose);
        
        if(alliance.isPresent()){
            if (!(alliance.get() == DriverStation.Alliance.Red)) {
                m_fieldTrue.setRobotPose(m_robotContainer.drivetrain.getState().Pose);
            } else {
                m_fieldTrue.setRobotPose(m_toBlue.convert(m_robotContainer.drivetrain.getState().Pose));
            }
        }
        
        SmartDashboard.putNumber("Alliance Pose X (m)", m_robotContainer.drivetrain.getState().Pose.getX());
        SmartDashboard.putNumber("Alliance Pose Y (m)", m_robotContainer.drivetrain.getState().Pose.getY());
        SmartDashboard.putNumber("Alliance Pose Orientation (deg)", m_robotContainer.drivetrain.getState().Pose.getRotation().getDegrees());

        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run();
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {
        if(!m_hasSeeded){
        LimelightHelpers.SetRobotOrientation(Constants.LimelightConstants.llName, 0.0, 0, 0, 0, 0, 0);
        
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName, 1); 
        }
    }

    @Override
    public void disabledExit() {
        m_hasSeeded = true;
    }

    @Override
    public void autonomousInit() {
        
        m_autonomousCommand = m_robotContainer.getAutonomousCommand();
        var alliance = DriverStation.getAlliance();
        if(alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red){
            m_robotContainer.drivetrain.GyroReset(false);
        }
        else{
            m_robotContainer.drivetrain.GyroReset(true);
        }
        

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }
        
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }
    }

    @Override
    public void teleopPeriodic() {
        
    }

    @Override
    public void teleopExit() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void testExit() {}

    @Override
    public void simulationPeriodic() {}
}