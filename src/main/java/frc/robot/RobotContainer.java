// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.io.File;

import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.subsystems.ExampleSubsystem;
import frc.robot.subsystems.Indexer;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.util.Constants;
import frc.robot.util.Constants.AutoConstants;
import frc.robot.util.Constants.OdometryConstants;
import frc.robot.util.Constants.SwerveConstants;
import frc.robot.util.FieldPointDisplay;
import frc.robot.util.SwerveCommandManager;
import frc.robot.util.stateStuff.StateBase;
import frc.robot.util.stateStuff.StatefulSubsystem;
import frc.vision.LimelightOdometrySource;
import frc.vision.OdometrySource;
import frc.vision.PhotonObjectSource;

public class RobotContainer extends StatefulSubsystem {
  // Sent to NetworkTables to allow the drive team to select multiple auto
  // options.
  private final SendableChooser<Command> autoChooser;

  public static enum GameState {
    AUTONOMOUS,
    TELEOPERATED,
    ENDGAME,
  }

  GameState currentGameState = GameState.AUTONOMOUS;

  // Change directory to change the swerve config
  public final SwerveSubsystem swerve = new SwerveSubsystem(
      new File(Filesystem.getDeployDirectory(), "swerveDirectory"));
  // Reference the command manager when actually commanding the swerve
  public final SwerveCommandManager swerveCommander = new SwerveCommandManager(swerve);
  public final ExampleSubsystem exampleSubsystem = new ExampleSubsystem();
  public final Indexer indexerSubsystem = new Indexer();
  public final Intake intakeSubsystem = new Intake();

  public final OdometrySource limelight = new LimelightOdometrySource("limelight-april", OdometryConstants.REGULAR,
      swerve,
      OdometryConstants.ll1forwardOffset, OdometryConstants.ll1sideOffset, OdometryConstants.ll1upOffset,
      OdometryConstants.ll1rollOffset, OdometryConstants.ll1pitchOffset,
      OdometryConstants.ll1yawOffset);

  public final PhotonObjectSource photonCam = new PhotonObjectSource("Obj Detector", swerve,
      OdometryConstants.pv1Offset);

  public RobotContainer() {
    super("Robot");

    swerve.addOdometrySource(limelight);

    swerve.resetPoseFromVision();

    autoChooser = new SendableChooser<>();

    autoChooser.addOption("scoreOvenAutoCommandNoIntermediate", new InstantCommand(
        () -> this.swerve.driveToPose8726(AutoConstants.ovenScoringPos, SwerveConstants.maxSpeed))
        .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
        .andThen(new InstantCommand(() -> this.indexerSubsystem.shooter()))
        .andThen(new WaitUntilCommand(() -> this.indexerSubsystem.getCurrentCommandName().equals("None")))
        .finallyDo((interrupted) -> {
          this.swerve.cancelCurrentCommand();
          this.indexerSubsystem.stopIndexer();
          this.runNextCommand(new State.IdleOutake(this), false);
        }));
    autoChooser.addOption("crossKitchenLineOCB", new InstantCommand(
        () -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineOCB, SwerveConstants.maxSpeed))
        .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
        .andThen(new InstantCommand(
            () -> this.swerve.driveToPose8726(AutoConstants.ovenScoringPos, SwerveConstants.maxSpeed)))
        .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
        .andThen(new InstantCommand(() -> this.indexerSubsystem.shooter()))
        .andThen(new WaitUntilCommand(() -> this.indexerSubsystem.getCurrentCommandName().equals("None")))
        .finallyDo((interrupted) -> {
          this.swerve.cancelCurrentCommand();
          this.indexerSubsystem.stopIndexer();
          this.runNextCommand(new State.IdleOutake(this), false);
        }));
    autoChooser.addOption("crossKitchenLineOCR", new InstantCommand(
        () -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineOCR, SwerveConstants.maxSpeed))
        .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
        .andThen(new InstantCommand(
            () -> this.swerve.driveToPose8726(AutoConstants.ovenScoringPos, SwerveConstants.maxSpeed)))
        .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
        .andThen(new InstantCommand(() -> this.indexerSubsystem.shooter()))
        .andThen(new WaitUntilCommand(() -> this.indexerSubsystem.getCurrentCommandName().equals("None")))
        .finallyDo((interrupted) -> {
          this.swerve.cancelCurrentCommand();
          this.indexerSubsystem.stopIndexer();
          this.runNextCommand(new State.IdleOutake(this), false);
        }));
    autoChooser.addOption("crossKitchenLineNTOFB", new InstantCommand(
        () -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineNTOFB, SwerveConstants.maxSpeed))
        .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
        .finallyDo((interrupted) -> {
          this.swerve.cancelCurrentCommand();
          this.indexerSubsystem.stopIndexer();
          this.runNextCommand(new State.IdleOutake(this), false);
        }));
    autoChooser.addOption("crossKitchenLineNTOFR", new InstantCommand(
        () -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineNTOFR, SwerveConstants.maxSpeed))
        .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
        .finallyDo((interrupted) -> {
          this.swerve.cancelCurrentCommand();
          this.indexerSubsystem.stopIndexer();
          this.runNextCommand(new State.IdleOutake(this), false);
        }));
    autoChooser.addOption("crossKitchenLineNTOBB", new InstantCommand(
        () -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineNTOBB, SwerveConstants.maxSpeed))
        .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
        .finallyDo((interrupted) -> {
          this.swerve.cancelCurrentCommand();
          this.indexerSubsystem.stopIndexer();
          this.runNextCommand(new State.IdleOutake(this), false);
        }));
    autoChooser.addOption("crossKitchenLineNTOBR", new InstantCommand(
<<<<<<< HEAD
        () -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineNTOBR, SwerveConstants.maxSpeed))
        .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
        .finallyDo((interrupted) -> {
          this.swerve.cancelCurrentCommand();
          this.indexerSubsystem.stopIndexer();
          this.runNextCommand(new State.IdleOutake(this), false);
        }));
    autoChooser.addOption("crossAndScoreOvenNTOBlue", new InstantCommand(
        () -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineNTOBB, SwerveConstants.maxSpeed))
        .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
        .finallyDo((interrupted) -> {
          this.swerve.cancelCurrentCommand();
          this.indexerSubsystem.stopIndexer();
          this.runNextCommand(new State.IdleOutake(this), false);
        }));
=======
                () -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineNTOBR, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
                .finallyDo((interrupted) -> {
                    this.swerve.cancelCurrentCommand();
                    this.indexerSubsystem.stopIndexer();
                    this.runNextCommand(new State.IdleOutake(this), false);
                }));
    autoChooser.addOption("ovenAndCrossKitchenLineOCB", new InstantCommand(
                () -> this.swerve.driveToPose8726(AutoConstants.ovenScoringPos, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> this.indexerSubsystem.shooter()))
                .andThen(new WaitUntilCommand(() -> this.indexerSubsystem.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineNTOFB, SwerveConstants.maxSpeed)))
                .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
                .finallyDo((interrupted) -> {
                    this.swerve.cancelCurrentCommand();
                    this.indexerSubsystem.stopIndexer();
                    this.runNextCommand(new State.IdleOutake(this), false);
                }));
    autoChooser.addOption("ovenAndCrossKitchenLineOCR", new InstantCommand(
                () -> this.swerve.driveToPose8726(AutoConstants.ovenScoringPos, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> this.indexerSubsystem.shooter()))
                .andThen(new WaitUntilCommand(() -> this.indexerSubsystem.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineNTOFR, SwerveConstants.maxSpeed)))
                .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
                .finallyDo((interrupted) -> {
                    this.swerve.cancelCurrentCommand();
                    this.indexerSubsystem.stopIndexer();
                    this.runNextCommand(new State.IdleOutake(this), false);
                }));
    autoChooser.addOption("ovenAndCrossKitchenLineNTOFB", new InstantCommand(
                () -> this.swerve.driveToPose8726(AutoConstants.ovenScoringPos, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> this.indexerSubsystem.shooter()))
                .andThen(new WaitUntilCommand(() -> this.indexerSubsystem.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineNTOFB, SwerveConstants.maxSpeed)))
                .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
                .finallyDo((interrupted) -> {
                    this.swerve.cancelCurrentCommand();
                    this.indexerSubsystem.stopIndexer();
                    this.runNextCommand(new State.IdleOutake(this), false);
                }));
    autoChooser.addOption("ovenAndCrossKitchenLineNTOFR", new InstantCommand(
                () -> this.swerve.driveToPose8726(AutoConstants.ovenScoringPos, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> this.indexerSubsystem.shooter()))
                .andThen(new WaitUntilCommand(() -> this.indexerSubsystem.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineNTOFR, SwerveConstants.maxSpeed)))
                .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
                .finallyDo((interrupted) -> {
                    this.swerve.cancelCurrentCommand();
                    this.indexerSubsystem.stopIndexer();
                    this.runNextCommand(new State.IdleOutake(this), false);
                }));
    autoChooser.addOption("ovenAndCrossKitchenLineNTOBB", new InstantCommand(
                () -> this.swerve.driveToPose8726(AutoConstants.ovenScoringPos, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> this.indexerSubsystem.shooter()))
                .andThen(new WaitUntilCommand(() -> this.indexerSubsystem.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineNTOBB, SwerveConstants.maxSpeed)))
                .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
                .finallyDo((interrupted) -> {
                    this.swerve.cancelCurrentCommand();
                    this.indexerSubsystem.stopIndexer();
                    this.runNextCommand(new State.IdleOutake(this), false);
                }));
    autoChooser.addOption("ovenAndCrossKitchenLineNTOBR", new InstantCommand(
                () -> this.swerve.driveToPose8726(AutoConstants.ovenScoringPos, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> this.indexerSubsystem.shooter()))
                .andThen(new WaitUntilCommand(() -> this.indexerSubsystem.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> this.swerve.driveToPose8726(AutoConstants.crossKitchenLineNTOBR, SwerveConstants.maxSpeed)))
                .andThen(new WaitUntilCommand(() -> this.swerve.getCurrentCommandName().equals("None")))
                .finallyDo((interrupted) -> {
                    this.swerve.cancelCurrentCommand();
                    this.indexerSubsystem.stopIndexer();
                    this.runNextCommand(new State.IdleOutake(this), false);
                }));
>>>>>>> bddcf00098b9015d8479939a55949bc33d2c1f45

    NamedCommands.registerCommand(
        "Intake",
        new InstantCommand(exampleSubsystem::startExampleCommand)
            .andThen(new WaitCommand(3))
            .andThen(new InstantCommand(exampleSubsystem::startExampleCommand)));
    autoChooser.addOption("johnAuto", new InstantCommand(() -> {
    }));

    SmartDashboard.putData("Auto Chooser", autoChooser);
    SmartDashboard.putData("FieldPointDisplay", new FieldPointDisplay());

    runNextCommand(new State.IdleOutake(this), true);
    putOnDashboard();
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    if (!Constants.demoMode) {
      return autoChooser.getSelected();
    } else {
      return null;
    }
  }

  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);

    // Game time (seconds)
    builder.addDoubleProperty("gameTime", () -> Timer.getMatchTime(), null);

    // Carrot Count
    builder.addDoubleProperty("carrotCount", () -> indexerSubsystem.getLocalCounter(),
        (newCarrotAmt) -> indexerSubsystem.setLocalCounter(newCarrotAmt));

    // X, Y, Rotation (meters, meters, radians)
    builder
        .addDoubleArrayProperty("robotPosition",
            () -> new double[] { swerve.getPose().getMeasureX().baseUnitMagnitude(),
                swerve.getPose().getMeasureY().baseUnitMagnitude(), swerve.getPose().getRotation().getRadians() },
            null);
    builder.addBooleanProperty("zeroGyroTrigger", () -> false, (v) -> {
      // Reset the gyro if this value is set to true.
      if (v) {
        swerve.zeroGyroWithAlliance();
      }
    });

    builder.addStringProperty("gameState", () -> currentGameState.name(), null);
  }

  GameState determineGameState() {
    if (DriverStation.isAutonomous()) {
      return GameState.AUTONOMOUS;
    }

    double time = DriverStation.getMatchTime();
    // Final 20s of Teleop are Endgame (time >= 0 prevents false triggers when
    // testing without FMS)
    if (DriverStation.isTeleop() && time >= 0 && time <= 20) {
      return GameState.ENDGAME;
    }

    return GameState.TELEOPERATED;
  }

  /**
   * Get the current game state - auto, teleop, endgame.
   * You can add more if it feels needed (example: phase shifts in the 2026 game
   * rebuilt)
   * 
   * @return The current game state.
   */
  public GameState getCurrentGameState() {
    return currentGameState;
  }

  @Override
  public void periodic() {
    currentGameState = determineGameState();
    photonCam.update();
    super.periodic();

    // For the "pressed" methods to work you need to have them be polled every
    // frame, this is stupid but we can't really do anything about it
    // If you don't do this then subsystems that don't check i.e. the A button
    // will carry over their inputs to a state that does
    // I.e. if you push a in state1 which has no a binding then switch to state2
    // which has an a binding then that a binding will trigger the moment you switch
    // unless you do this
    StateBase.controller.stateManagerPeriodic();
    StateBase.controller.getAButtonPressed();
    StateBase.controller.getBButtonPressed();
    StateBase.controller.getXButtonPressed();
    StateBase.controller.getYButtonPressed();
    StateBase.controller.getLeftTriggerPressed();
    StateBase.controller.getRightTriggerPressed();
    StateBase.controller.getLeftBumperButtonPressed();
    StateBase.controller.getRightBumperButtonPressed();
    StateBase.controller.getStartButtonPressed();
    StateBase.controller.getBackButtonPressed();
  }
}
