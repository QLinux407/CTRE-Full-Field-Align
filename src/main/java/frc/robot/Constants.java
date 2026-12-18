package frc.robot;

import frc.robot.util.LimelightHelpers;

public final class Constants {

  //generic constants relating to the robot
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
    public static final int AutoAlign=1;
  }
  public static class LimelightConstants {
    public static final String llName = "limelight";
    public static final String llName2 = "Limelight";
  }
  public static class AutoAlignConstants {
    public static final double kPX = 0.1;
    public static final double kPY = 0.1;
    public static final double kPRotation = 0.1;
    public static final double MaxSpeed =3;
    public static final double MaxAngularSpeed = Math.PI*1.5;
    public static final double[] targetX = {0.0, 0.0, 0.0};
    public static final double[] targetY = {0.0, 0.0, 0.0};
    public static final double[] targetRotation = {0.0, 0.0, 0.0};
  }
  
}