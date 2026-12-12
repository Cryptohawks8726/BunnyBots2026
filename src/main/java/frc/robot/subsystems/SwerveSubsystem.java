// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degree;
import static edu.wpi.first.units.Units.Meter;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Config;
import frc.robot.util.Constants;
import frc.robot.util.Constants.SwerveConstants;
import frc.robot.util.stateStuff.StatefulSubsystem;
import frc.vision.OdometrySource;
import frc.vision.OdometrySource.VisionException;

import java.io.File;
import java.util.ArrayList;
import java.util.NavigableMap;
import java.util.Optional;
import java.util.function.Supplier;
import swervelib.SwerveController;
import swervelib.SwerveDrive;
import swervelib.SwerveDriveTest;
import swervelib.math.SwerveMath;
import swervelib.parser.SwerveDriveConfiguration;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

public class SwerveSubsystem extends StatefulSubsystem {

  private final ArrayList<OdometrySource> odometrySources = new ArrayList<>();

  /**
   * Swerve drive object.
   */
  private SwerveDrive swerveDrive;


  /**
   * Used in driveToPose8726
   */
  private final PIDController swerveXPositionPID = new PIDController(
      Constants.SwerveConstants.positionkP,
      Constants.SwerveConstants.positionkI,
      Constants.SwerveConstants.positionkD);

  /**
   * Used in driveToPose8726
   */
  private final PIDController swerveYPositionPID = new PIDController(
      Constants.SwerveConstants.positionkP,
      Constants.SwerveConstants.positionkI,
      Constants.SwerveConstants.positionkD);

  /**
   * Used in driveToPose8726
   */
  private final PIDController swerveThetaPositionPID = new PIDController(
      Constants.SwerveConstants.rotationkP,
      Constants.SwerveConstants.rotationkI,
      Constants.SwerveConstants.rotationkD);

  /**
   * Initialize {@link SwerveDrive} with the directory provided.
   *
   * @param directory Directory of swerve drive config files.
   */
  public SwerveSubsystem(File directory) {
    super("Swerve");
    SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;
    SmartDashboard.putData("Subsystems/" + getName(), this);

    Pose2d startingPose = Constants.currentAlliance == Alliance.Blue ? new Pose2d(new Translation2d(Meter.of(1),
        Meter.of(4)),
        Rotation2d.fromDegrees(0))
        : new Pose2d(new Translation2d(Meter.of(16),
            Meter.of(4)),
            Rotation2d.fromDegrees(180));

    for (OdometrySource s : odometrySources) {
      try {
        startingPose = s.getCurrentPoseEstimate();
      } catch (VisionException v) {
      }
    }

    // Configure the Telemetry before creating the SwerveDrive to avoid unnecessary
    // objects being created.
    SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;
    try {
      swerveDrive = new SwerveParser(directory).createSwerveDrive(SwerveConstants.maxSpeed, startingPose);
      // Alternative method if you don't want to supply the conversion factor via JSON
      // files.
      // swerveDrive = new SwerveParser(directory).createSwerveDrive(maximumSpeed,
      // angleConversionFactor, driveConversionFactor);
    } catch (Exception e) {
      throw new RuntimeException(e);
    }
    swerveDrive.setHeadingCorrection(false); // Heading correction should only be used while controlling the robot via
                                             // angle.
    swerveDrive.setCosineCompensator(false);// !SwerveDriveTelemetry.isSimulation); // Disables cosine compensation for
                                            // simulations since it causes discrepancies not seen in real life.
    swerveDrive.setAngularVelocityCompensation(true,
        true,
        0.1); // Correct for skew that gets worse as angular velocity increases. Start with a
              // coefficient of 0.1.
    swerveDrive.setModuleEncoderAutoSynchronize(false,
        1); // Enable if you want to resynchronize your absolute encoders and motor encoders
            // periodically when they are not moving.
    // swerveDrive.pushOffsetsToEncoders(); // Set the absolute encoder to be used
    // over the internal encoder and push the offsets onto it. Throws warning if not
    // possible

    setupPathPlanner(); // TODO: UNCOMMENT WHEN HANDLING AUTOS

    // Set alliance-relative rotation.
    swerveDrive.setGyro(
        new Rotation3d(0, 0, DriverStation.getAlliance().orElseGet(() -> Constants.currentAlliance) == Alliance.Blue ? Units.degreesToRadians(0) : Units.degreesToRadians(180)));
  }

  /**
   * Resets the odometry after seeing that sources are added using swerveDrive.resetOdometry()
   */
  public void resetPoseFromVision() {
    for (OdometrySource s : odometrySources) {
        try {
            swerveDrive.resetOdometry(s.getCurrentPoseEstimate());
            break;
        } catch (VisionException v) {
        }
    }
  }

  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);
  }

   @Override
  public void periodic() {
    // Read from odometry sources
    for (OdometrySource s : odometrySources) {
      try {
        Pose2d pose = s.getCurrentPoseEstimate();
        swerveDrive.addVisionMeasurement(pose, Timer.getFPGATimestamp(), s.getMeasurementStdDevs());
      } catch (VisionException v) {
      }
    }

    super.periodic();
    poseHistory.addSample(Timer.getFPGATimestamp(), getPose());
  }

  @Override
  public void simulationPeriodic() {
  }

  /**
   * Setup AutoBuilder for PathPlanner.
   */
  public void setupPathPlanner() {
    // Load the RobotConfig from the GUI settings. You should probably
    // store this in your Constants file
    RobotConfig config;
    try {
      config = RobotConfig.fromGUISettings();

      final boolean enableFeedforward = true;
      // Configure AutoBuilder last
      AutoBuilder.configure(
          this::getPose,
          // Robot pose supplier
          this::resetOdometry,
          // Method to reset odometry (will be called if your auto has a starting pose)
          this::getRobotVelocity,
          // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
          (speedsRobotRelative, moduleFeedForwards) -> {
            if (enableFeedforward) {
              swerveDrive.drive(
                  speedsRobotRelative,
                  swerveDrive.kinematics.toSwerveModuleStates(speedsRobotRelative),
                  moduleFeedForwards.linearForces());
            } else {
              swerveDrive.setChassisSpeeds(speedsRobotRelative);
            }
          },
          // Method that will drive the robot given ROBOT RELATIVE ChassisSpeeds. Also
          // optionally outputs individual module feedforwards
          new PPHolonomicDriveController(
              // PPHolonomicController is the built in path following controller for holonomic
              // drive trains
              new PIDConstants(5.0, 0.0, 0.0),
              // Translation PID constants
              new PIDConstants(5.0, 0.0, 0.0)
          // Rotation PID constants
          ),
          config,
          // The robot configuration
          () -> {
            // Boolean supplier that controls when the path will be mirrored for the red
            // alliance
            // This will flip the path being followed to the red side of the field.
            // THE ORIGIN WILL REMAIN ON THE BLUE SIDE

            var alliance = Constants.currentAlliance;
              return alliance == DriverStation.Alliance.Red;
            
          },
          this
      // Reference to this subsystem to set requirements
      );

    } catch (Exception e) {
      // Handle exception as needed
      e.printStackTrace();
    }

    // Preload PathPlanner Path finding
    // IF USING CUSTOM PATHFINDER ADD BEFORE THIS LINE
    PathfindingCommand.warmupCommand().schedule();
  }

  /**
   * Adds a new source of odometry measurements that will be used to estimate the
   * robot's current position.
   * 
   * @param source The source to add.
   */
  public void addOdometrySource(OdometrySource source) {
    odometrySources.add(source);
  }

  /**
   * Get the path follower with events.
   *
   * @param pathName PathPlanner path name.
   * @return {@link AutoBuilder#followPath(PathPlannerPath)} path command.
   */
  public Command getAutonomousCommand(String pathName) {
    // Create a path following command using AutoBuilder. This will also trigger
    // event markers.
    return new PathPlannerAuto(pathName);
  }

  /**
   * Use PathPlanner Path finding to go to a point on the field.
   *
   * @param pose Target {@link Pose2d} to go to.
   * @return PathFinding command
   */
  public Command driveToPosePathPlanner(Pose2d pose) {
    // Create the constraints to use while pathfinding
    PathConstraints constraints = new PathConstraints(
        swerveDrive.getMaximumChassisVelocity(), 4.0,
        swerveDrive.getMaximumChassisAngularVelocity(), Units.degreesToRadians(720));

    // Since AutoBuilder is configured, we can use it to build pathfinding commands
    return AutoBuilder.pathfindToPose(
        pose,
        constraints,
        edu.wpi.first.units.Units.MetersPerSecond.of(0) // Goal end velocity in meters/sec
    );
  }

  /**
   * Command to characterize the robot drive motors using SysId
   *
   * @return SysId Drive Command
   */
  public Command sysIdDriveMotorCommand() {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setDriveSysIdRoutine(
            new Config(),
            this, swerveDrive, 12, true),
        3.0, 5.0, 3.0);
  }

  /**
   * Command to characterize the robot angle motors using SysId
   *
   * @return SysId Angle Command
   */
  public Command sysIdAngleMotorCommand() {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setAngleSysIdRoutine(
            new Config(),
            this, swerveDrive),
        3.0, 5.0, 3.0);
  }

  /**
   * The primary method for controlling the drivebase. Takes a
   * {@link Translation2d} and a rotation rate, and
   * calculates and commands module states accordingly. Can use either open-loop
   * or closed-loop velocity control for
   * the wheel velocities. Also has field- and robot-relative modes, which affect
   * how the translation vector is used.
   *
   * @param translation   {@link Translation2d} that is the commanded linear
   *                      velocity of the robot, in meters per
   *                      second. In robot-relative mode, positive x is torwards
   *                      the bow (front) and positive y is
   *                      torwards port (left). In field-relative mode, positive x
   *                      is away from the alliance wall
   *                      (field North) and positive y is torwards the left wall
   *                      when looking through the driver station
   *                      glass (field West).
   * @param rotation      Robot angular rate, in radians per second. CCW positive.
   *                      Unaffected by field/robot
   *                      relativity.
   * @param fieldRelative Drive mode. True for field-relative, false for
   *                      robot-relative.
   */
  public void drive(Translation2d translation, double rotation, boolean fieldRelative) {
    swerveDrive.drive(translation,
        rotation,
        fieldRelative,
        false); // Open loop is disabled since it shouldn't be used most of the time.
  }

  /**
   * Drive the robot given a chassis field oriented velocity.
   *
   * @param velocity Velocity according to the field.
   */
  public void driveFieldOriented(ChassisSpeeds velocity) {
    if (activeCommand == null) {
    swerveDrive.driveFieldOriented(velocity);
    }
  }

  /**
   * Drive the robot given a chassis field oriented velocity.
   *
   * @param velocity Velocity according to the field.
   */
  public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity) {
  return run(() -> {
    if (activeCommand == null) {
      swerveDrive.driveFieldOriented(velocity.get());
    }
  });
}

  /**
   * Drive according to the chassis robot oriented velocity.
   *
   * @param velocity Robot oriented {@link ChassisSpeeds}
   */
  public Command drive(Supplier<ChassisSpeeds> velocity) {
    return run(() -> swerveDrive.drive(velocity.get()));
  }

  /**
   * Drive according to the chassis robot oriented velocity.
   *
   * @param velocity Robot oriented {@link ChassisSpeeds}
   */
  public void drive(ChassisSpeeds velocity) {
    swerveDrive.drive(velocity);
  }

  /**
   * Get the swerve drive kinematics object.
   *
   * @return {@link SwerveDriveKinematics} of the swerve drive.
   */
  public SwerveDriveKinematics getKinematics() {
    return swerveDrive.kinematics;
  }

  /**
   * Resets odometry to the given pose. Gyro angle and module positions do not
   * need to be reset when calling this
   * method. However, if either gyro angle or module position is reset, this must
   * be called in order for odometry to
   * keep working.
   *
   * @param initialHolonomicPose The pose to set the odometry to
   */
  public void resetOdometry(Pose2d initialHolonomicPose) {
    swerveDrive.resetOdometry(initialHolonomicPose);
  }

  /**
   * Gets the current pose (position and rotation) of the robot, as reported by
   * odometry.
   *
   * @return The robot's pose
   */
  public Pose2d getPose() {
    if (RobotBase.isReal()) {
      return swerveDrive.getPose();
    } else {
      return swerveDrive.getSimulationDriveTrainPose().orElseGet(() -> swerveDrive.getPose());
    }
  }

    // pose history for latency comp on the object detector
  private final TimeInterpolatableBuffer<Pose2d> poseHistory =
      TimeInterpolatableBuffer.createBuffer(Constants.OdometryConstants.poseHistorySeconds);

  /**
   * Robot pose at a past FPGA timestamp, or empty if that time isnt in our history.
   * We keep our own buffer because PoseEstimator.sampleAt() clamps to the oldest/newest
   * sample instead of failing, so a bad timestamp would quietly give the wrong pose.
   */
  public Optional<Pose2d> getPoseAt(double timestampSeconds) {
    if (!Double.isFinite(timestampSeconds)) {
      return Optional.empty();
    }

    NavigableMap<Double, Pose2d> history = poseHistory.getInternalBuffer();
    if (history.isEmpty()) {
      return Optional.empty();
    }

    double oldest = history.firstKey();
    double newest = history.lastKey();
    double now = Timer.getFPGATimestamp();

    // older than anything we saved
    if (timestampSeconds < oldest) {
      return Optional.empty();
    }

    // newer than our last sample (we only sample once a loop), current pose is the best guess.
    // too far in the future means the clocks are off so dont trust it
    if (timestampSeconds > newest) {
      if (timestampSeconds <= now + Constants.OdometryConstants.futureTimestampToleranceSeconds) {
        return Optional.of(getPose());
      }
      return Optional.empty();
    }

    return poseHistory.getSample(timestampSeconds);
  }
  /**
   * Set chassis speeds with closed-loop velocity control.
   *
   * @param chassisSpeeds Chassis Speeds to set.
   */
  public void setChassisSpeeds(ChassisSpeeds chassisSpeeds) {
    swerveDrive.setChassisSpeeds(chassisSpeeds);
  }

  /**
   * Resets the gyro angle to zero and resets odometry to the same position, but
   * facing toward 0.
   */
  private void zeroGyro() {
    swerveDrive.zeroGyro();
  }

  /**
   * This will zero (calibrate) the robot to assume the current position is facing
   * forward
   * <p>
   * If red alliance rotate the robot 180 after the drviebase zero command
   */
  public void zeroGyroWithAlliance() {
    if (Constants.currentAlliance == Alliance.Red) {
      zeroGyro();
      // Set the pose 180 degrees
      resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.fromDegrees(180)));
    } else {
      zeroGyro();
    }
  }

  /**
   * Sets the drive motors to brake/coast mode.
   *
   * @param brake True to set motors to brake mode, false for coast.
   */
  public void setMotorBrake(boolean brake) {
    swerveDrive.setMotorIdleMode(brake);
  }

  /**
   * Gets the current yaw angle of the robot, as reported by the swerve pose
   * estimator in the underlying drivebase.
   * Note, this is not the raw gyro reading, this may be corrected from calls to
   * resetOdometry().
   *
   * @return The yaw angle
   */
  public Rotation2d getHeading() {
    return getPose().getRotation();
  }

  /**
   * Get the chassis speeds based on controller input of 2 joysticks. One for
   * speeds in which direction. The other for
   * the angle of the robot.
   *
   * @param xInput   X joystick input for the robot to move in the X direction.
   * @param yInput   Y joystick input for the robot to move in the Y direction.
   * @param headingX X joystick which controls the angle of the robot.
   * @param headingY Y joystick which controls the angle of the robot.
   * @return {@link ChassisSpeeds} which can be sent to the Swerve Drive.
   */
  public ChassisSpeeds getTargetSpeeds(double xInput, double yInput, double headingX, double headingY) {
    Translation2d scaledInputs = SwerveMath.cubeTranslation(new Translation2d(xInput, yInput));
    return swerveDrive.swerveController.getTargetSpeeds(scaledInputs.getX(),
        scaledInputs.getY(),
        headingX,
        headingY,
        getHeading().getRadians(),
        Constants.SwerveConstants.maxSpeed);
  }

  /**
   * Get the chassis speeds based on controller input of 1 joystick and one angle.
   * Control the robot at an offset of
   * 90deg.
   *
   * @param xInput X joystick input for the robot to move in the X direction.
   * @param yInput Y joystick input for the robot to move in the Y direction.
   * @param angle  The angle in as a {@link Rotation2d}.
   * @return {@link ChassisSpeeds} which can be sent to the Swerve Drive.
   */
  public ChassisSpeeds getTargetSpeeds(double xInput, double yInput, Rotation2d angle) {
    Translation2d scaledInputs = SwerveMath.cubeTranslation(new Translation2d(xInput, yInput));

    return swerveDrive.swerveController.getTargetSpeeds(scaledInputs.getX(),
        scaledInputs.getY(),
        angle.getRadians(),
        getHeading().getRadians(),
        Constants.SwerveConstants.maxSpeed);
  }

  /**
   * Gets the current field-relative velocity (x, y and omega) of the robot
   *
   * @return A ChassisSpeeds object of the current field-relative velocity
   */
  public ChassisSpeeds getFieldVelocity() {
    return swerveDrive.getFieldVelocity();
  }

  /**
   * Gets the current velocity (x, y and omega) of the robot
   *
   * @return A {@link ChassisSpeeds} object of the current velocity
   */
  public ChassisSpeeds getRobotVelocity() {
    return swerveDrive.getRobotVelocity();
  }

  /**
   * Get the {@link SwerveController} in the swerve drive.
   *
   * @return {@link SwerveController} from the {@link SwerveDrive}.
   */
  public SwerveController getSwerveController() {
    return swerveDrive.swerveController;
  }

  /**
   * Get the {@link SwerveDriveConfiguration} object.
   *
   * @return The {@link SwerveDriveConfiguration} fpr the current drive.
   */
  public SwerveDriveConfiguration getSwerveDriveConfiguration() {
    return swerveDrive.swerveDriveConfiguration;
  }

  /**
   * Lock the swerve drive to prevent it from moving.
   */
  public void lock() {
    swerveDrive.lockPose();
  }

  /**
   * Gets the current pitch angle of the robot, as reported by the imu.
   *
   * @return The heading as a {@link Rotation2d} angle
   */
  public Rotation2d getPitch() {
    return swerveDrive.getPitch();
  }

  /**
   * Gets the swerve drive object.
   *
   * @return {@link SwerveDrive}
   */
  public SwerveDrive getSwerveDrive() {
    return swerveDrive;
  }

  /**
   * Field-relative driveToPose command by 8726 (not to be confused with other
   * driveToPose commands)
   * 
   * @param desiredPose           The goal field-relative pose
   * @param maxTranslationalSpeed The max speed the swerve drive is allowed to
   *                              drive at. Doesn't limit rotational speed,
   *                              however
   */
  public void driveToPose8726(Pose2d desiredPose, double maxTranslationalSpeed) {
    runNextCommand(new FunctionalCommand(
        () -> {
          swerveXPositionPID.reset();
          swerveYPositionPID.reset();
          swerveThetaPositionPID.reset();
          swerveXPositionPID.setSetpoint(desiredPose.getX());
          swerveYPositionPID.setSetpoint(desiredPose.getY());
          swerveThetaPositionPID.setSetpoint(desiredPose.getRotation().getRadians());
        },
        () -> {
          Pose2d currentPose = swerveDrive.getPose();

          double xPIDSpeed = -swerveXPositionPID.calculate(currentPose.getX());
          double yPIDSpeed = -swerveYPositionPID.calculate(currentPose.getY());
          double thetaPIDSpeed = swerveThetaPositionPID.getP() * calculateAbsoluteRotationError();

          SmartDashboard.putNumber("X Autodrive Speed", xPIDSpeed);
          SmartDashboard.putNumber("Y Autodrive Speed", yPIDSpeed);
          SmartDashboard.putNumber("Theta Autodrive Speed", thetaPIDSpeed);

          swerveDrive.driveFieldOriented(new ChassisSpeeds(
              Math.abs(xPIDSpeed) > maxTranslationalSpeed ? Math.copySign(maxTranslationalSpeed, xPIDSpeed) : xPIDSpeed,
              Math.abs(yPIDSpeed) > maxTranslationalSpeed ? Math.copySign(maxTranslationalSpeed, yPIDSpeed) : yPIDSpeed,
              thetaPIDSpeed));
        }, (booleanConsumer) -> {
          swerveDrive.drive(new ChassisSpeeds(0, 0, 0));
        },
        () -> {
          double xError = Math.abs(desiredPose.getX() - swerveDrive.getPose().getX());
          double yError = Math.abs(desiredPose.getY() - swerveDrive.getPose().getY());
          double thetaError = Math.abs(calculateAbsoluteRotationError());

          return xError < SwerveConstants.translationalErrorRange
            && yError < SwerveConstants.translationalErrorRange
            && thetaError < SwerveConstants.rotationalErrorRange;
        }, this), false);
  }

  /**
   * Gets the absolute error of the swerve drive's rotation
   * 
   * @return a double representing the error of the swerve drive from its setpoint
   *         (in radians)
   */
  public double calculateAbsoluteRotationError() {
    Pose2d currentPose = swerveDrive.getPose();

    double rotationState = currentPose.getRotation().getRadians();

    double rotationSetpoint = swerveThetaPositionPID.getSetpoint();

    // Converts the -PI to PI scale of rotation to 0 to 2PI
    if (rotationState < 0)
      rotationState = Math.PI + (Math.PI + rotationState);
    if (rotationSetpoint < 0)
      rotationSetpoint = Math.PI + (Math.PI + rotationSetpoint);

    // The two rotational errors between the state and the setpoint
    double error1 = rotationSetpoint - rotationState;
    double error2 = error1 - 2 * Math.PI;
    double error3 = error1 + 2 * Math.PI;

    if(Math.abs(error3)<Math.abs(error2) && Math.abs(error3)<Math.abs(error1))
    {
      return error3;
    }
    // The smaller of the two errors is desirable for PID control.
    return Math.abs(error1) > Math.abs(error2) ? error2 : error1;
    
  }

  public Rotation2d getRawGyroPosition() {
    return swerveDrive.getYaw();
  }

  public static Pose2d getTagRelativePose(Pose2d desiredPose, int tagID) {
    if (!Constants.aprilTagLayout.getTagPose(tagID).isPresent())
      return new Pose2d(0, 0, new Rotation2d());

    // Uses the most recent tag for creating setpoints
    Pose2d tagPose = Constants.aprilTagLayout.getTagPose(tagID).get().toPose2d();

    // Creates a desired pose for the robot by converting the desired distance from
    // the tag in tag-relative space to the desired bot pose in field space.
    return tagPose.transformBy(
        new Transform2d(desiredPose.getX(), desiredPose.getY(), desiredPose.getRotation()));
  }
}