// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Filesystem;


public class Robot extends LoggedRobot {
  private Command m_autonomousCommand;
  private final RobotContainer m_robotContainer;
  private Joystick controller = new Joystick(0);

  TalonFX mymotor = new TalonFX(1);
  TalonFX primarymotor = new TalonFX(2);
  TalonFX followermotor = new TalonFX(3);
  TalonFX followermotor2 = new TalonFX(4);
  TalonFX leftmotor = new TalonFX(5);
  TalonFX rightmotor = new TalonFX(6);

  private int robotIncrementor = 0;
  private int teleopIncrementor = 0;

  public Robot() {
    m_robotContainer = new RobotContainer();

    mymotor.getConfigurator().apply(new TalonFXConfiguration());
    primarymotor.getConfigurator().apply(new TalonFXConfiguration());
    followermotor.getConfigurator().apply(new TalonFXConfiguration());
    followermotor2.getConfigurator().apply(new TalonFXConfiguration());
    leftmotor.getConfigurator().apply(new TalonFXConfiguration());
    rightmotor.getConfigurator().apply(new TalonFXConfiguration());

    var currentConfiguration = new CurrentLimitsConfigs();
    currentConfiguration.StatorCurrentLimit = 80;
    currentConfiguration.StatorCurrentLimitEnable = true;

    mymotor.getConfigurator().apply(currentConfiguration);
    primarymotor.getConfigurator().apply(currentConfiguration);
    followermotor.getConfigurator().apply(currentConfiguration);
    followermotor2.getConfigurator().apply(currentConfiguration);
    leftmotor.getConfigurator().apply(currentConfiguration);
    rightmotor.getConfigurator().apply(currentConfiguration);

    // Dynamic ID linking is safer than hardcoding the raw integer 2
    followermotor.setControl(new Follower(2, MotorAlignmentValue.Aligned));
    followermotor2.setControl(new Follower(2, MotorAlignmentValue.Aligned));

    SmartDashboard.putData("Command Scheduler", CommandScheduler.getInstance());

  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();

    // SmartDashboard.putNumber("Robot Incrementor", robotIncrementor++);
    // SmartDashboard.putNumber("Teleop Incrementor", teleopIncrementor++);
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {}

  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();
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
      m_autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopPeriodic() {
    if (controller.getRawButton(1)==true) {
      primarymotor.set(0.5);
    } else {
      primarymotor.set(0);
    }
    mymotor.set(0.5);
    // primarymotor.set(0.5);
    leftmotor.set(0.5);
    rightmotor.set(-0.5);
  }

  @Override
  public void teleopExit() {

  }

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}
}
