package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelRaceGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.util.Constants.AutoConstants;
import frc.robot.util.Constants.OdometryConstants;
import frc.robot.util.Constants.SwerveConstants;
import frc.robot.util.stateStuff.StateBase;
import frc.vision.PhotonObjectSource;

// all the robot-wide states live here
public class State {

    public static Command johnIntakeAutoCommand(RobotContainer robot) {
        final double PROBE_ORBIT_DEG = 15.0;
        final double PROBE_RADIUS_METERS = 0.6; // any farther and the camera loses the carrot
        final double REFERENCE_OFFSET_METERS = 0.6;
        final double PARALLEL_TOLERANCE_RAD = Math.toRadians(45);
        final double FOLLOW_THROUGH_METERS = 0.4;

        final PhotonObjectSource.CarrotSample[] sample1 = new PhotonObjectSource.CarrotSample[1];
        final Pose2d[] finalRefPose = new Pose2d[1];
        final Pose2d[] finalCarrotPose = new Pose2d[1];

        Command autoSequence = Commands.defer(() -> {
            var opt1 = robot.photonCam.getCarrotSample();
            if (opt1.isEmpty()) {
                SmartDashboard.putString("Carrot/Auto", "button pressed, but no carrot saved");
                return Commands.none();
            }
            sample1[0] = opt1.get();
            SmartDashboard.putString("Carrot/Auto", "going to carrot at " + sample1[0].carrotFieldPos);
            // can't tell which way the carrot is facing, so don't get fancy,
            // just drive up to it slowly
            if (Double.isNaN(sample1[0].estimatedAngleRad)) {
                Pose2d carrotPose = new Pose2d(sample1[0].carrotFieldPos, sample1[0].lineOfSightAngle);
                Pose2d followThroughPose = carrotPose.transformBy(
                        new Transform2d(FOLLOW_THROUGH_METERS, 0.0, new Rotation2d()));

                // IntakeArmDown already starts the rollers
                return new InstantCommand(() -> robot.intakeSubsystem.IntakeArmDown())
                        .andThen(new InstantCommand(() -> robot.swerve.driveToPose8726(
                                carrotPose, SwerveConstants.maxSpeed * SwerveConstants.slowTranslationCoefficient)))
                        .andThen(new WaitUntilCommand(() -> robot.swerve.getCurrentCommandName().equals("None")))
                        .andThen(new InstantCommand(() -> robot.indexerSubsystem.indexerOn()))
                        .andThen(new InstantCommand(() -> robot.swerve.driveToPose8726(
                                followThroughPose, SwerveConstants.maxSpeed * SwerveConstants.slowTranslationCoefficient)))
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
                            // we swung 15 deg left. if the carrot looks wider now, it's tilted to the right
                            double sign = (s2.apparentWidthMeters > sample1[0].apparentWidthMeters) ? -1.0 : 1.0;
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

    public class StateVariables {
        // random variables go here (try not to make a mess)
    }

    public static class Intake extends StateBase {
        public RobotContainer robot;

        public Intake(RobotContainer newRobot) {
            robot = newRobot;

            setName("Intake");
        }

        @Override
        public void onStateEnter() {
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
        boolean holding = false;
        public IdleOutake(RobotContainer container) {
            robot = container;

            setName("IdleOutake");
        }

        @Override
        public void onStateEnter() {
            robot.swerve.setDefaultCommand(robot.swerveCommander.driveFieldOriented);
            holding = false;
        }

        @Override
        public void periodic() {
            if (controller.getRightBumperButtonPressed()) {
                robot.runNextCommand(new State.Intake(robot), false);
                return;
            }

            if (controller.getLeftBumperButtonPressed()) {
                robot.runNextCommand(johnOutakeAutoCommand(robot, AutoConstants.ovenScoringPos), false);
                return;
            }

            // if (controller.getRightTriggerPressed()) {
            //     if(robot.indexerSubsystem.getCurrentCommandName().equals("None"))
            //     {
                    
                // robot.indexerSubsystem.shooter();
            //     }
            //     else{
            //         robot.indexerSubsystem.cancelCurrentCommand();
            //     }
            // }

            if(controller.getRightTriggerHeld() && holding == false)
            {
                robot.indexerSubsystem.shooterHeld();
                holding = true;
            }

            if(!controller.getRightTriggerHeld() && holding == true)
            {
                robot.indexerSubsystem.cancelCurrentCommand();
                holding = false;
            }

            if (controller.getBButtonPressed()) {
                robot.swerve.cancelCurrentCommand();
                robot.swerve.setDefaultCommand(robot.swerveCommander.driveFieldOriented);
            }
        }

        @Override
        public void onStateExit() {
            robot.swerve.cancelCurrentCommand();
            robot.indexerSubsystem.cancelCurrentCommand();
        }
    }
}