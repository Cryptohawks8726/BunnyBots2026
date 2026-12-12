package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelRaceGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.util.Constants.OdometryConstants;
import frc.robot.util.Constants.SwerveConstants;
import frc.robot.util.stateStuff.StateBase;
import frc.vision.PhotonObjectSource;

//Provide static classes representing robot-wide states here
public class State {

    public static Command johnIntakeAutoCommand(RobotContainer robot) {
        final double PROBE_ORBIT_DEG = 15.0;
        final double PROBE_RADIUS_METERS = 0.9;
        final double REFERENCE_OFFSET_METERS = 0.6;
        final double PARALLEL_TOLERANCE_RAD = Math.toRadians(10.0);

        final PhotonObjectSource.CarrotSample[] sample1 = new PhotonObjectSource.CarrotSample[1];
        final Pose2d[] finalRefPose = new Pose2d[1];
        final Pose2d[] finalCarrotPose = new Pose2d[1];

        Command autoSequence = Commands.defer(() -> {
            var opt1 = robot.photonCam.getCarrotSample();
            if (opt1.isEmpty()) {
                return Commands.none(); 
            }
            sample1[0] = opt1.get();
            // no angle (NaN) means we dont know the carrot's orientation, so skip the orbit and
            // just drive up to the carrot slowly
            if (Double.isNaN(sample1[0].estimatedAngleRad)) {
                Pose2d carrotPose = new Pose2d(sample1[0].carrotFieldPos, sample1[0].lineOfSightAngle);

                return new InstantCommand(() -> {
                            robot.intakeSubsystem.IntakeArmDown();
                            robot.indexerSubsystem.indexerOn();
                        })
                        .andThen(new InstantCommand(() -> robot.swerve.driveToPose8726(
                                carrotPose, SwerveConstants.maxSpeed * SwerveConstants.slowTranslationCoefficient)))
                        .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")));
            }

            if (sample1[0].estimatedAngleRad <= PARALLEL_TOLERANCE_RAD) {
                Pose2d refPose = PhotonObjectSource.buildOffsetPose(
                        sample1[0].carrotFieldPos, sample1[0].lineOfSightAngle, REFERENCE_OFFSET_METERS);
                Pose2d carrotPose = new Pose2d(sample1[0].carrotFieldPos, sample1[0].lineOfSightAngle);

                return new InstantCommand(() -> robot.swerve.driveToPose8726(refPose, SwerveConstants.maxSpeed))
                        .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                        .andThen(new InstantCommand(() -> {
                            robot.intakeSubsystem.IntakeArmDown();
                            robot.indexerSubsystem.indexerOn();
                        }))
                        .andThen(new InstantCommand(() -> robot.swerve.driveToPose8726(
                                carrotPose, SwerveConstants.maxSpeed * SwerveConstants.slowTranslationCoefficient)))
                        .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")));
            }

            Rotation2d probeAngle = sample1[0].lineOfSightAngle.plus(Rotation2d.fromDegrees(PROBE_ORBIT_DEG));
            Pose2d probePose = PhotonObjectSource.buildOffsetPose(
                    sample1[0].carrotFieldPos, probeAngle, PROBE_RADIUS_METERS);

            return new InstantCommand(() -> robot.swerve.driveToPose8726(probePose, SwerveConstants.maxSpeed))
                    .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                    .andThen(new WaitCommand(0.1))
                    .andThen(new InstantCommand(() -> {
                        var opt2 = robot.photonCam.getCarrotSample();
                        if (opt2.isPresent()) {
                            var s2 = opt2.get();
                            double sign = (s2.apparentWidthMeters > sample1[0].apparentWidthMeters) ? 1.0 : -1.0;
                            Rotation2d finalAngle = s2.lineOfSightAngle.plus( new Rotation2d(sign * s2.estimatedAngleRad));

                            finalCarrotPose[0] = new Pose2d(s2.carrotFieldPos, finalAngle);
                            finalRefPose[0] = PhotonObjectSource.buildOffsetPose(
                                    s2.carrotFieldPos, finalAngle, REFERENCE_OFFSET_METERS);
                        } else {
                            finalCarrotPose[0] = new Pose2d(sample1[0].carrotFieldPos, probeAngle);
                            finalRefPose[0] = PhotonObjectSource.buildOffsetPose(
                                    sample1[0].carrotFieldPos, probeAngle, REFERENCE_OFFSET_METERS);
                        }
                    }))
                    .andThen(new InstantCommand(
                            () -> robot.swerve.driveToPose8726(finalRefPose[0], SwerveConstants.maxSpeed)))
                    .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                    .andThen(new InstantCommand(() -> {
                        robot.intakeSubsystem.IntakeArmDown();
                        robot.indexerSubsystem.indexerOn();
                    }))
                    .andThen(new InstantCommand(() -> robot.swerve.driveToPose8726(
                            finalCarrotPose[0],
                            SwerveConstants.maxSpeed * SwerveConstants.slowTranslationCoefficient)))
                    .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")));
        }, java.util.Set.of());

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.runNextCommand(new State.Intake(robot), false);
                }))
                .withName("Auto Align Carrot");
    }

    public static Command johnOutakeAutoCommand(RobotContainer robot, Pose2d oven) {
        Command autoSequence = new InstantCommand(
                () -> robot.swerve.driveToPose8726(oven, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> robot.indexerSubsystem.shooter()))
                .andThen(new WaitUntilCommand(() -> robot.indexerSubsystem.getCurrentCommandName().equals("None")));

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.indexerSubsystem.stopIndexer();
                    robot.runNextCommand(new State.IdleOutake(robot), false);
                }))
                .withName("Auto Align Oven");
    }

    // This is for autos that go straight to the oven without any intermediate points
    /*
    public static Command scoreOvenAutoCommandNoIntermediate(RobotContainer robot, Pose2d ovenScoringPos) {
        Command autoSequence = new InstantCommand(
                () -> robot.swerve.driveToPose8726(ovenScoringPos, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getPose().getRotation() == ovenScoringPos.getRotation()))
                .andThen(new InstantCommand(() -> robot.indexerSubsystem.shooter()))
                .andThen(new WaitUntilCommand(() -> robot.indexerSubsystem.getCurrentCommandName().equals("None")));

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.indexerSubsystem.stopIndexer();
                    robot.runNextCommand(new State.IdleOutake(robot), false);
                }))
                .withName("Score Into Oven Finished");
    }
    public static Command crossAndScoreOvenNTOBlue(RobotContainer robot, Pose2d crossKitchenLineNTOBB) {
        Command autoSequence = new InstantCommand(
                () -> robot.swerve.driveToPose8726(crossKitchenLineNTOBB, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> robot.swerve.driveToPose8726(AutoConstants.ovenScoringPos, SwerveConstants.maxSpeed)))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getPose().getRotation() == AutoConstants.ovenScoringPos.getRotation()))
                .andThen(new InstantCommand(() -> robot.indexerSubsystem.shooter()))
                .andThen(new WaitUntilCommand(() -> robot.indexerSubsystem.getCurrentCommandName().equals("None")));

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.indexerSubsystem.stopIndexer();
                    robot.runNextCommand(new State.IdleOutake(robot), false);
                }))
                .withName("Cross Kitchen Line and Score Into Oven Finished");
    }
    public static Command crossAndScoreOvenOCBlue(RobotContainer robot, Pose2d crossKitchenLineOCB) {
        Command autoSequence = new InstantCommand(
                () -> robot.swerve.driveToPose8726(crossKitchenLineOCB, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> robot.swerve.driveToPose8726(AutoConstants.ovenScoringPos, SwerveConstants.maxSpeed)))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getPose().getRotation() == AutoConstants.ovenScoringPos.getRotation()))
                .andThen(new InstantCommand(() -> robot.indexerSubsystem.shooter()))
                .andThen(new WaitUntilCommand(() -> robot.indexerSubsystem.getCurrentCommandName().equals("None")));

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.indexerSubsystem.stopIndexer();
                    robot.runNextCommand(new State.IdleOutake(robot), false);
                }))
                .withName("Cross Kitchen Line and Score Into Oven Finished");
    }
    public static Command crossAndScoreOvenOCRed(RobotContainer robot, Pose2d crossKitchenLineOCR) {
        Command autoSequence = new InstantCommand(
                () -> robot.swerve.driveToPose8726(crossKitchenLineOCR, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> robot.swerve.driveToPose8726(AutoConstants.ovenScoringPos, SwerveConstants.maxSpeed)))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getPose().getRotation() == AutoConstants.ovenScoringPos.getRotation()))
                .andThen(new InstantCommand(() -> robot.indexerSubsystem.shooter()))
                .andThen(new WaitUntilCommand(() -> robot.indexerSubsystem.getCurrentCommandName().equals("None")));

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.indexerSubsystem.stopIndexer();
                    robot.runNextCommand(new State.IdleOutake(robot), false);
                }))
                .withName("Cross Kitchen Line and Score Into Oven Finished");
    }
    public static Command crossAndScoreOvenNTORed(RobotContainer robot, Pose2d crossKitchenLineNTOBR) {
        Command autoSequence = new InstantCommand(
                () -> robot.swerve.driveToPose8726(crossKitchenLineNTOBR, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                .andThen(new InstantCommand(() -> robot.swerve.driveToPose8726(AutoConstants.ovenScoringPos, SwerveConstants.maxSpeed)))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getPose().getRotation() == AutoConstants.ovenScoringPos.getRotation()))
                .andThen(new InstantCommand(() -> robot.indexerSubsystem.shooter()))
                .andThen(new WaitUntilCommand(() -> robot.indexerSubsystem.getCurrentCommandName().equals("None")));

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.indexerSubsystem.stopIndexer();
                    robot.runNextCommand(new State.IdleOutake(robot), false);
                }))
                .withName("Cross Kitchen Line and Score Into Oven Finished");
    }
    public static Command crossKitchenLineOCB(RobotContainer robot, Pose2d crossKitchenLinePosOCB) {
        Command autoSequence = new InstantCommand(
                () -> robot.swerve.driveToPose8726(crossKitchenLinePosOCB, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")));

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.indexerSubsystem.stopIndexer();
                    robot.runNextCommand(new State.IdleOutake(robot), false);
                }))
                .withName("Cross Kitchen Line Finished");
    }
    public static Command crossKitchenLineOCR(RobotContainer robot, Pose2d crossKitchenLinePosOCR) {
        Command autoSequence = new InstantCommand(
                () -> robot.swerve.driveToPose8726(crossKitchenLinePosOCR, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")));

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.indexerSubsystem.stopIndexer();
                    robot.runNextCommand(new State.IdleOutake(robot), false);
                }))
                .withName("Cross Kitchen Line Finished");
    }
    public static Command crossKitchenLineNTOFB(RobotContainer robot, Pose2d crossKitchenLinePosNTOFB) {
        Command autoSequence = new InstantCommand(
                () -> robot.swerve.driveToPose8726(crossKitchenLinePosNTOFB, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")));

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.indexerSubsystem.stopIndexer();
                    robot.runNextCommand(new State.IdleOutake(robot), false);
                }))
                .withName("Cross Kitchen Line Finished");
    }
    public static Command crossKitchenLineNTOFR(RobotContainer robot, Pose2d crossKitchenLinePosNTOFR) {
        Command autoSequence = new InstantCommand(
                () -> robot.swerve.driveToPose8726(crossKitchenLinePosNTOFR, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")));

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.indexerSubsystem.stopIndexer();
                    robot.runNextCommand(new State.IdleOutake(robot), false);
                }))
                .withName("Cross Kitchen Line Finished");
    }
    public static Command crossKitchenLineNTOBB(RobotContainer robot, Pose2d crossKitchenLinePosNTOBB) {
        Command autoSequence = new InstantCommand(
                () -> robot.swerve.driveToPose8726(crossKitchenLinePosNTOBB, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")));

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.indexerSubsystem.stopIndexer();
                    robot.runNextCommand(new State.IdleOutake(robot), false);
                }))
                .withName("Cross Kitchen Line Finished");
    }
    public static Command crossKitchenLineNTOBR(RobotContainer robot, Pose2d crossKitchenLinePosNTOBR) {
        Command autoSequence = new InstantCommand(
                () -> robot.swerve.driveToPose8726(crossKitchenLinePosNTOBR, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")));

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.indexerSubsystem.stopIndexer();
                    robot.runNextCommand(new State.IdleOutake(robot), false);
                }))
                .withName("Cross Kitchen Line Finished");
    }
    /*
    public static Command crossAndKnockCarrotB(RobotContainer robot, Pose2d ___________) {
        Command autoSequence = new InstantCommand(
                () -> robot.swerve.driveToPose8726(crossKitchenLinePosNTOBR, SwerveConstants.maxSpeed))
                .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")));

        Command cancelOnB = new WaitUntilCommand(() -> StateBase.controller.getBButtonPressed());

        return new ParallelRaceGroup(autoSequence, cancelOnB)
                .andThen(new InstantCommand(() -> {
                    robot.swerve.cancelCurrentCommand();
                    robot.indexerSubsystem.stopIndexer();
                    robot.runNextCommand(new State.IdleOutake(robot), false);
                }))
                .withName("Cross Kitchen Line Finished");
    }
    */

    public class StateVariables {
        // Put random variables here and make the codebase look crazy again
    }

    public static class Intake extends StateBase {
        public RobotContainer robot;

        public Intake(RobotContainer newRobot) {
            robot = newRobot;

            setName("Intake");
        }

        @Override
        public void onStateEnter() {
            // john johnson
            robot.swerve.setDefaultCommand(robot.swerveCommander.slowDriveFieldOriented);
            robot.intakeSubsystem.IntakeArmDown();
            robot.indexerSubsystem.indexerOn();
        }

        @Override
        public void periodic() {
            if (controller.getRightBumperButtonPressed()) {
                robot.runNextCommand(new State.IdleOutake(robot), false);
                return;
            }

            if (controller.getLeftBumperButtonPressed()) {
                robot.runNextCommand(johnIntakeAutoCommand(robot), false);
                return;
            }

            if (controller.getRightTriggerPressed()) {
                robot.intakeSubsystem.toggleRollers();
            }

            if (controller.getLeftTriggerPressed()) {
                robot.intakeSubsystem.IntakeReverseRollers();
            }

            if (controller.getBButtonPressed()) {
                robot.swerve.cancelCurrentCommand();
                robot.swerve.setDefaultCommand(robot.swerveCommander.slowDriveFieldOriented);
            }
        }

        @Override
        public void onStateExit() {
            robot.swerve.cancelCurrentCommand();
            robot.intakeSubsystem.IntakeArmUp();
            robot.indexerSubsystem.stopIndexer();
        }
    }

    public static class IdleOutake extends StateBase {
        public RobotContainer robot;
        public IdleOutake(RobotContainer container) {
            robot = container;

            setName("IdleOutake");
        }

        @Override
        public void onStateEnter() {
            robot.swerve.setDefaultCommand(robot.swerveCommander.driveFieldOriented);
        }

        @Override
        public void periodic() {
            if (controller.getRightBumperButtonPressed()) {
                robot.runNextCommand(new State.Intake(robot), false);
                return;
            }

            if (controller.getLeftBumperButtonPressed()) {
                robot.runNextCommand(johnOutakeAutoCommand(robot, OdometryConstants.ovenScoringPos), false);
                return;
            }

            if (controller.getRightTriggerPressed()) {
                if(robot.indexerSubsystem.getCurrentCommandName().equals("None"))
                {
                    
                robot.indexerSubsystem.shooter();
                }
                else{
                    robot.indexerSubsystem.cancelCurrentCommand();
                }
            }

            if (controller.getBButtonPressed()) {
                robot.swerve.cancelCurrentCommand();
                robot.swerve.setDefaultCommand(robot.swerveCommander.driveFieldOriented);
            }
        }

        @Override
        public void onStateExit() {
            robot.swerve.cancelCurrentCommand();
        }
    }
}
