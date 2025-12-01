// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.DriveSubsystem;

public class RobotContainer {
    private final DriveSubsystem drive = new DriveSubsystem();
    private final Joystick driveController = new Joystick(0);

    Command driveFieldOrientedDirectAngle = drive.driveCommand(
            () -> driveController.getRawAxis(0),
            () -> driveController.getRawAxis(1),
            () -> driveController.getRawAxis(3),
            () -> driveController.getRawAxis(2));

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {}

    public Command getAutonomousCommand() {
        return Commands.print("No autonomous command configured");
    }
}
