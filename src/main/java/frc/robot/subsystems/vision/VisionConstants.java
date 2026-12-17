package frc.robot.subsystems.vision;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.math.Matrix;

public final class VisionConstants {
  public static final String kCamera0Name = "FrontCamera";
  public static final String kCamera1Name = "RightCamera";
  public static final String kCamera2Name = "RearCamera";

  public static final Transform3d kRobotToCam0 = new Transform3d(
      Units.inchesToMeters(4.5 - (28.0 / 2.0)), // Robot is off by half the length of the robot
      Units.inchesToMeters(17.75 - (32.0 / 2.0)), // Robot is off by half the width of the robot
      Units.inchesToMeters(4.0),
      new Rotation3d(0.0, 0.0, 0.0));

  public static final Transform3d kRobotToCam1 = new Transform3d(
      Units.inchesToMeters(6.5 - (28.0 / 2.0)),
      Units.inchesToMeters(17.75 - (32.0 / 2.0)),
      Units.inchesToMeters(0.0),
      new Rotation3d(0.0, 0.0, Units.degreesToRadians(270.0)));

  public static final Transform3d kRobotToCam2 = new Transform3d(
      Units.inchesToMeters(4.5 - (28.0 / 2.0)),
      Units.inchesToMeters(17.75 - (32.0 / 2.0)),
      Units.inchesToMeters(7.0),
      new Rotation3d(0.0, 0.0, Units.degreesToRadians(180)));

  public static final Matrix<N3, N1> kSingleTagStdDevs = VecBuilder.fill(4, 4, 8);
  public static final Matrix<N3, N1> kMultiTagStdDevs = VecBuilder.fill(0.5, 0.5, 1);

}