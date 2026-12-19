package frc.robot.subsystems;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;

public class AutoAlign {
    PIDController xPidController = new PIDController(Constants.AutoAlignConstants.kPX, Constants.AutoAlignConstants.kIX, Constants.AutoAlignConstants.kDX);
    PIDController yPidController = new PIDController(Constants.AutoAlignConstants.kPY, Constants.AutoAlignConstants.kIY, Constants.AutoAlignConstants.kDY);
    PIDController rotationPidController = new PIDController(Constants.AutoAlignConstants.kPRotation, Constants.AutoAlignConstants.kIRotation, Constants.AutoAlignConstants.kDX);
    double x = SmartDashboard.getNumber("X", 0);
    double y = SmartDashboard.getNumber("Y", 0);
    double rotation = SmartDashboard.getNumber("Heading", 0);
    double MaxSpeed=Constants.AutoAlignConstants.MaxSpeed;
    
    

    public AutoAlign() {
        x = SmartDashboard.getNumber("X", 0);
        y = SmartDashboard.getNumber("Y", 0);
        rotation = SmartDashboard.getNumber("Heading", 0);
        
    }
    public void Align(CommandSwerveDrivetrain drivetrain,SwerveRequest.FieldCentric drive){
        x = SmartDashboard.getNumber("X", 0);//gets the x cordinate as published in robot.jav
        y = SmartDashboard.getNumber("Y", 0);//gets the y cordinate as published in robot.jav
        rotation = SmartDashboard.getNumber("Heading", 0);//gets the rotation as published in robot.java

        SmartDashboard.putNumber("X Speed Error", x);//debugging tools
        SmartDashboard.putNumber("Y Speed Error", y);//debugging tools
        SmartDashboard.putNumber("Rotation Speed Error", rotation);//debugging tools

        x = xPidController.calculate(x, Constants.AutoAlignConstants.targetX[(int) SmartDashboard.getNumber("Selection", 0)]);//feeds to x pid loop using target as selected from the SmartDashBoard referencing a list in Constants file
        y = yPidController.calculate(y, Constants.AutoAlignConstants.targetY[(int) SmartDashboard.getNumber("Selection", 0)]);//feeds to y pid loop using target as selected from the SmartDashBoard referencing a list in Constants file
        rotation = rotationPidController.calculate(rotation, Constants.AutoAlignConstants.targetRotation[(int) SmartDashboard.getNumber("Selection", 0)]);//feeds rotation into pid loop using target as selected from the SmartDashBoard referencing a list in Constants file
        
        SmartDashboard.putNumber("X Speed Raw", x);//debugging tools
        SmartDashboard.putNumber("Y Speed Raw", y);//debugging tools
        SmartDashboard.putNumber("Rotation Speed Raw", rotation);//debugging tools

        if(Math.hypot(x, y)> MaxSpeed){//uses Math.hypot to see if MaxSpeed as defined in the Constants file is being exceeded
            MaxSpeed/=Math.hypot(x, y);//changes MaxSpeed to be the ratio or percentage that x an y need to be multiplied to be below the MaxSpeed
            x*=MaxSpeed;//applies ratio before mentioned
            y*=MaxSpeed;//applies ratio before mentioned
        }

        rotation=MathUtil.clamp(rotation, Constants.AutoAlignConstants.MaxAngularSpeed, -Constants.AutoAlignConstants.MaxAngularSpeed);//unlike X and Y they do not need to be proportional so simple .clamp works fine with MaxRotation being defined in Constants
        drivetrain.setControl(drive.withVelocityX(x).withVelocityY(y).withRotationalRate(rotation));//drives to target

        SmartDashboard.putNumber("X Speed", x);//debugging tools
        SmartDashboard.putNumber("Y Speed", y);//debugging tools
        SmartDashboard.putNumber("Rotation Speed", rotation);//debugging tools


    }
    
}
