package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;

public class ToBlue {
    public ToBlue() {
    }
    public Pose2d convert(Pose2d pose) {
        double x = pose.getX();
        double y = pose.getY();
        double rotation = pose.getRotation().getDegrees();

        
        double blueX = 16.54 - x; // Assuming the field length is 16.54 meters
        double blueY = 8.02 - y;  // Assuming the field width is 8.02 meters
        double blueRotation = (rotation + 180) % 360; // Rotate by 180 degrees

        return new Pose2d(blueX, blueY, pose.getRotation().fromDegrees(blueRotation));
    }
}
