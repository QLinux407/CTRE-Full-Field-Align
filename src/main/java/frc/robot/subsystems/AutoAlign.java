package frc.robot.subsystems;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;

public class AutoAlign {
    PIDController xPidController = new PIDController(Constants.AutoAlignConstants.kPX, 0.0, 0.0);
    PIDController yPidController = new PIDController(Constants.AutoAlignConstants.kPY, 0.0, 0.0);
    PIDController rotationPidController = new PIDController(Constants.AutoAlignConstants.kPRotation, 0.0, 0.0);
    double x = SmartDashboard.getNumber("Alliance Pose X (m)", 0);
    double y = SmartDashboard.getNumber("Alliance Pose Y (m)", 0);
    double rotation = SmartDashboard.getNumber("Alliance Pose Orientation (deg)", 0);
    double MaxSpeed=Constants.AutoAlignConstants.MaxSpeed;
    
    

    public AutoAlign() {
        x = SmartDashboard.getNumber("Alliance Pose X (m)", 0);
        y = SmartDashboard.getNumber("Alliance Pose Y (m)", 0);
        rotation = SmartDashboard.getNumber("Alliance Pose Orientation (deg)", 0);
        
    }
    public void Align(CommandSwerveDrivetrain drivetrain,SwerveRequest.FieldCentric drive){
        x = SmartDashboard.getNumber("Alliance Pose X (m)", 0);
        y = SmartDashboard.getNumber("Alliance Pose Y (m)", 0);
        rotation = SmartDashboard.getNumber("Alliance Pose Orientation (deg)", 0);
        x = xPidController.calculate(x, Constants.AutoAlignConstants.targetX[0]);
        y = yPidController.calculate(y, Constants.AutoAlignConstants.targetY[0]);
        rotation = rotationPidController.calculate(rotation, Constants.AutoAlignConstants.targetRotation[0]);
        if(Math.hypot(x, y)> MaxSpeed){
            MaxSpeed/=Math.hypot(x, y);
            x*=MaxSpeed;
            y*=MaxSpeed;
        }
        MathUtil.clamp(rotation, Constants.AutoAlignConstants.MaxAngularSpeed, -Constants.AutoAlignConstants.MaxAngularSpeed);
        drivetrain.setControl(drive.withVelocityX(x).withVelocityY(y).withRotationalRate(rotation));
        


    }
    
}
