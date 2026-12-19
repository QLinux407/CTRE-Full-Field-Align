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
        SmartDashboard.putNumber("Selection", 0);
    }

    @Override
    public void robotPeriodic() {
        //Sets the LL4 to use internal imu with corrections form megatag1
        if(!DriverStation.isDisabled()){
            LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName, 3);
        }
        //gets field centric postion form the blue and red orginins as well as from both LL4
        LimelightHelpers.PoseEstimate blueLL1 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(Constants.LimelightConstants.llName);
        LimelightHelpers.PoseEstimate redLL1  = LimelightHelpers.getBotPoseEstimate_wpiRed_MegaTag2(Constants.LimelightConstants.llName);
        LimelightHelpers.PoseEstimate blueLL2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(Constants.LimelightConstants.llName2);
        LimelightHelpers.PoseEstimate redLL2  = LimelightHelpers.getBotPoseEstimate_wpiRed_MegaTag2(Constants.LimelightConstants.llName2);
        //makes null if no tags are being seen and checks if null before trying to grab info
        if (blueLL1 != null && blueLL1.tagCount == 0) {
            blueLL1 = null;
            redLL1 = null;
        }
        if (blueLL2 != null && blueLL2.tagCount == 0) {
            blueLL2 = null;
            redLL2 = null;
        }
        
        //checks for if both LLs are seeing tags and therefore have valid field centric data
        if(blueLL1!=null&&blueLL2!=null){
            //averages the blue positons together
            bluePose = new Pose2d(
                (blueLL1.pose.getX() + blueLL2.pose.getX()) / 2.0,
                (blueLL1.pose.getY() + blueLL2.pose.getY()) / 2.0,
                blueLL1.pose.getRotation().interpolate(blueLL2.pose.getRotation(), 0.5)
            );

            //averages the red positons together
            redPose = new Pose2d(
                (redLL1.pose.getX() + redLL2.pose.getX()) / 2.0,
                (redLL1.pose.getY() + redLL2.pose.getY()) / 2.0,
                redLL1.pose.getRotation().interpolate(redLL2.pose.getRotation(), 0.5)
            );
        }else if(blueLL1!=null||blueLL2!=null){//if only one tag is seen it pulls that tag alone
            if(redLL1!=null){
                //sets poses if the first LL4 is seeing tag
                bluePose = new Pose2d(blueLL1.pose.getX(),blueLL1.pose.getY(),blueLL1.pose.getRotation());
                redPose = new Pose2d(redLL1.pose.getX(),redLL1.pose.getY(),redLL1.pose.getRotation());
            }
            if(redLL2!=null){
                //sets poses if the second LL4 is seeing tag
                bluePose = new Pose2d(blueLL2.pose.getX(),blueLL2.pose.getY(),blueLL2.pose.getRotation());
                redPose = new Pose2d(redLL2.pose.getX(),redLL2.pose.getY(),redLL2.pose.getRotation());
            }
            
        }
        //alliance varibale for pose resetting
        var alliance = DriverStation.getAlliance();
        //checks if is connected to DS and an alliance can be pulled stops crashing of robot code
        if(alliance.isPresent()){
            //updates timestamp for ctre swerve vison updates
            if((redLL1!=null)&&redLL2!=null){
                //if both are seeing tag then timestamp gets averaged between the two just in case they are different
                timestamp=(redLL1.timestampSeconds+redLL2.timestampSeconds)/2;
            
            }else if(((redLL1!=null)&&redLL2!=null)||redLL1!=null){
                //if the first LL4 is seeing the tag then sets the timestamp to when the tag info was taken 
                timestamp=redLL1.timestampSeconds;
            
            }else if(((redLL1!=null)&&redLL2!=null)||redLL2!=null){
                //if the second LL4 is seeing the tag then sets the timestamp to when the tag info was taken
                timestamp=redLL2.timestampSeconds;
            }
            //checks to make sure acutal info was read from LL4s
            if(redLL1!=null||blueLL2!=null){
                //if you are on Red Alliance
                if(alliance.get() == DriverStation.Alliance.Red){
                    //this is cool ctre tracks odometry so you can undo the wrong orometry with new update
                    m_robotContainer.drivetrain.addVisionMeasurement(
                    redPose,//red origin postion
                    timestamp,//moment data was captured so odometry can recalcualte from that time
                    VecBuilder.fill(0.7, 0.7, 9999999));//0.7 means 70% weight and that high 999-> means rotation does not get reset
                }
                if(alliance.get() == DriverStation.Alliance.Blue){
                    m_robotContainer.drivetrain.addVisionMeasurement(
                    bluePose,//blue origin postion
                    timestamp,//moment data was captured so odometry can recalcualte from that time
                    VecBuilder.fill(0.7, 0.7, 9999999));//0.7 means 70% weight and that high 999-> means rotation does not get reset
                }
            }
        }
/* 
        sets Alliance centric field to the odometry positon will always show up on blue side because
        of elastic settings but will be red origin if on red */
        m_fieldAllianceSide.setRobotPose(m_robotContainer.drivetrain.getState().Pose);
        //this is true field will show on red alliance side if starting on red 
        if(alliance.isPresent()){
            if (!(alliance.get() == DriverStation.Alliance.Red)) {
                //checks alliance color if blue sends straight to dashbaord
                m_fieldTrue.setRobotPose(m_robotContainer.drivetrain.getState().Pose);
            } else {
                //if on red alliance then uses function to blue check util folder to get blue centric odometry cordiantes
                m_fieldTrue.setRobotPose(m_toBlue.convert(m_robotContainer.drivetrain.getState().Pose));
            }
        }
        //puts alliance postion to the smart Dashboard to be accessed from everywhere
        SmartDashboard.putNumber("X", m_robotContainer.drivetrain.getState().Pose.getX());
        SmartDashboard.putNumber("Y", m_robotContainer.drivetrain.getState().Pose.getY());
        SmartDashboard.putNumber("Heading", m_robotContainer.drivetrain.getState().Pose.getRotation().getDegrees());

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