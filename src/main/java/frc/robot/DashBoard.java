package frc.robot;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.math.util.Units;

import static edu.wpi.first.units.Units.Inches;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import frc.robot.RobotContainer;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class DashBoard extends SubsystemBase {
  private final Field2d field = new Field2d();
  private final CommandSwerveDrivetrain drivetrain;

  public DashBoard(CommandSwerveDrivetrain drivetrain) {
    this.drivetrain = drivetrain;
    SmartDashboard.putData("Field", field);
    System.out.println("DashBoard2");
  }

  @Override
  public void periodic() {
    Pose2d robotPose = drivetrain.getState().Pose;
    double x = robotPose.getX(); // - Units.inchesToMeters(34.0 / 2.0);
    double y = robotPose.getY(); // - Units.inchesToMeters(38.0 / 2.0);
    Pose2d adjustedPose = new Pose2d(x, y, robotPose.getRotation());
    field.setRobotPose(adjustedPose);
  }
}