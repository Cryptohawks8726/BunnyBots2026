// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.util;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Nat;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean
 * constants. This class should not be used for any other purpose. All constants
 * should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {

        public static final boolean demoMode = false;
        // CHANGE BEFORE MATCHES!!!!!
        public static final Alliance currentAlliance = Alliance.Blue;
        public static final int preloadCount = 2;

        public static final AprilTagFieldLayout aprilTagLayout = AprilTagMapLoader.getTagFieldLayout();

        public static final class SwerveConstants {
                public static final double maxSpeed = (demoMode ? 2.0 : 4.8); // m/s
                public static final double maxAngularSpeed = (demoMode ? 1.5 : 3); // rad/s

                public static final double defaultTranslationCoefficient = 1;
                public static final double defaultRotationCoefficient = 1;
                public static final double slowTranslationCoefficient = 0.3;
                public static final double slowRotationCoefficient = 0.3;

                public static final double positionkP = 0.5;
                public static final double positionkI = 0.0;
                public static final double positionkD = 0.0;

                public static final double rotationkP = 0.5;
                public static final double rotationkI = 0.0;
                public static final double rotationkD = 0.0;

                public static final double translationalErrorRange = 0.02;
                public static final double rotationalErrorRange = 0.1; // Radians

                public static final double joystickDeadband = 0.1; // TODO: UPDATE this if drivers want
        }

        public static final class AutoConstants {

                /*
                 * all of the points under this comment are specific starting points for autos
                 * - OutboundCorner (Blue) = (3.1369, 7.112) -> AB: OCB
                 * - OutboundCorner (Red) = (13.335438, 7.143750) -> AB: OCR
                 * - NextToOvenForward (Blue) = (1.912487, 2.680494) -> AB: NTOFB
                 * - NextToOvenForward (Red) = (14.585252, 2.655094) -> AB: NTOFR
                 * - NextToOvenBackward (Blue) = (0, 2.677319) -> AB: NTOBB
                 * - NextToOvenBackward (Red) = (16.502952, 2.677319) -> AB: NTOBR
                 */

                public static final Pose2d ovenScoringPos = currentAlliance == Alliance.Blue
                                ? new Pose2d(0, 0, new Rotation2d(-90.0)) // BLUE_X, BLUE_Y
                                : new Pose2d(0, 0, new Rotation2d(-90.0)); // RED_X, and RED_Y
                // replace 0's with actual coordinates

                // every crossKitchenLine auto moves the robot forward pass the kitchen line
                public static final Pose2d crossKitchenLineOCB = new Pose2d(4.1369, 7.112, new Rotation2d(0)); // OCB
                                                                                                               // and
                                                                                                               // OCR
                                                                                                               // autos
                                                                                                               // move
                                                                                                               // forward
                                                                                                               // one
                                                                                                               // meter
                public static final Pose2d crossKitchenLineOCR = new Pose2d(12.335438, 7.143750, new Rotation2d(0));
                public static final Pose2d crossKitchenLineNTOFB = new Pose2d(2.912487, 2.680494, new Rotation2d(0)); // NTOFB
                                                                                                                      // and
                                                                                                                      // NTOFR
                                                                                                                      // autos
                                                                                                                      // move
                                                                                                                      // forward
                                                                                                                      // one
                                                                                                                      // meter
                public static final Pose2d crossKitchenLineNTOFR = new Pose2d(13.585252, 2.655094, new Rotation2d(0));
                public static final Pose2d crossKitchenLineNTOBB = new Pose2d(3.0, 2.677319, new Rotation2d(0)); // NTOBB
                                                                                                                 // and
                                                                                                                 // NTOBR
                                                                                                                 // autos
                                                                                                                 // move
                                                                                                                 // forward
                                                                                                                 // three
                                                                                                                 // meters
                public static final Pose2d crossKitchenLineNTOBR = new Pose2d(13.502952, 2.677319, new Rotation2d(0));

                // intermediate points for getting to the oven

                /*
                 * The next points are the coordinates of the different carrots on the field at
                 * the start
                 * - Blue Carrot 1 = NEED TO FIND
                 * - Blue Carrot 2 = NEED TO FIND
                 * - Blue Carrot 3 = NEED TO FIND
                 * - Blue Carrot 4 = NEED TO FIND
                 * - Blue Carrot 5 = NEED TO FIND
                 * 
                 * - Red Carrot 1 = NEED TO FIND
                 * - Red Carrot 2 = NEED TO FIND
                 * - Red Carrot 3 = NEED TO FIND
                 * - Red Carrot 4 = NEED TO FIND
                 * - Red Carrot 5 = NEED TO FIND
                 * 
                 * Carrot number 1 starts from the bottom and goes up
                 * Carrot 1 and 5 are the ones that stand up on both sides
                 */

                /*
                 * public static final Pose2d blueCarrot1Pos = currentAlliance == Alliance.Blue
                 * ? new Pose2d()
                 * : new Pose2d();
                 * public static final Pose2d blueCarrot2Pos = currentAlliance == Alliance.Blue
                 * ? new Pose2d()
                 * : new Pose2d();
                 * public static final Pose2d blueCarrot3Pos = currentAlliance == Alliance.Blue
                 * ? new Pose2d()
                 * : new Pose2d();
                 * public static final Pose2d blueCarrot4Pos = currentAlliance == Alliance.Blue
                 * ? new Pose2d()
                 * : new Pose2d();
                 * public static final Pose2d blueCarrot5Pos = currentAlliance == Alliance.Blue
                 * ? new Pose2d()
                 * : new Pose2d();
                 * public static final Pose2d redCarrot1Pos = currentAlliance == Alliance.Blue ?
                 * new Pose2d()
                 * : new Pose2d();
                 * public static final Pose2d redCarrot2Pos = currentAlliance == Alliance.Blue ?
                 * new Pose2d()
                 * : new Pose2d();
                 * public static final Pose2d redCarrot3Pos = currentAlliance == Alliance.Blue ?
                 * new Pose2d()
                 * : new Pose2d();
                 * public static final Pose2d redCarrot4Pos = currentAlliance == Alliance.Blue ?
                 * new Pose2d()
                 * : new Pose2d();
                 * public static final Pose2d redCarrot5Pos = currentAlliance == Alliance.Blue ?
                 * new Pose2d()
                 * : new Pose2d();
                 */
        }

        public static final class OdometryConstants {
                // rad/s
                public static final double ODO_TRUST_ROTATIONAL_SPEED_LIMIT = 2 * Math.PI;

                public static final Matrix<N3, N1> REGULAR = new Matrix<N3, N1>(Nat.N3(), Nat.N1(), new double[] {
                                0.1, 0.1, 0.1
                });

                public static final Matrix<N3, N1> SLIGHTLY_UNTRUSTED = new Matrix<N3, N1>(Nat.N3(), Nat.N1(),
                                new double[] {
                                                0.2, 0.2, 0.2
                                });

                public static final Matrix<N3, N1> SOMETHING_ELSE_IS_100 = new Matrix<N3, N1>(Nat.N3(), Nat.N1(),
                                new double[] {
                                                0.30, 0.30, 0.30
                                });

                public static final Matrix<N3, N1> FULLY_TRUSTED = new Matrix<N3, N1>(Nat.N3(), Nat.N1(),
                                new double[] { 0.01, 0.01, 0.01 });
                // FOR LIMELIGHTs and PhotonVision Cams
                // x axis is forward bot distance from tag
                // y axis is offset right (positive) or left
                // rotation is measured in radians
                // distance is measured in meters
                // TODO: UPDATE DURING BOT FABRICATION
                // Camera position relative to robot center
                // LL Cam
                // LL Cam (import edu.wpi.first.math.util.Units;)
                public static final double ll1forwardOffset = Units.inchesToMeters(-9.449); // Back 9.449 in
                public static final double ll1sideOffset = Units.inchesToMeters(8.690); // Right 8.690 in
                public static final double ll1upOffset = Units.inchesToMeters(28.310); // Up 28.310 in
                public static final double ll1rollOffset = 0; // Level (degrees)
                public static final double ll1pitchOffset = 0; // Level (degrees)
                public static final double ll1yawOffset = 90; // Facing left (degrees)
                // PV Cam
                public static final Transform3d pv1Offset = new Transform3d(
                                Units.inchesToMeters(-7.962), // 7.962 in (forward offset but its back so negative)
                                Units.inchesToMeters(-8.487), // 8.487 in (left offset but its right so negative)
                                Units.inchesToMeters(34.098), // 34.098 in (up offset)
                                new Rotation3d(
                                                0, // roll (most likely never used)
                                                Units.degreesToRadians(58.757), // pitch (down offset) (down positive
                                                                                // for some reason)
                                                0 // yaw (left or right)
                                ));

                // Other object detection stuff
                public static final int pipelineIndex = 0;

                public static final double minConfidence = 0.5;
                public static final int targetClassId = -1;
                public static final double minBoxAreaPixels = 0.0;

                public static final double futureTimestampToleranceSeconds = 0.05;
                public static final double staleTimeoutSeconds = 0.5;

                // Height of the center of the object above the floor, in meters.
                public static final double targetHeightMeters = 0.0762;

                // Camera calibration, from the camera's stream resolution and field of view.
                // TODO: calibrate these. Until they are set, locating game pieces returns
                // empty.
                public static final double imageWidthPixels = 0.0;
                public static final double imageHeightPixels = 0.0;
                public static final double horizontalFovDegrees = 0.0;
                public static final double verticalFovDegrees = 0.0;

                // POSES:
                public static final Pose2d ovenScoringPos = currentAlliance == Alliance.Blue ? new Pose2d()
                                : new Pose2d();

                /*
                 * all of the points under this comment are specific starting points for autos
                 * - OutboundCorner (Blue) = (3.1369, 7.112)
                 * - OutboundCorner (Red) = (13.335438, 7.143750)
                 * - NextToOvenForward (Blue) = (1.912487, 2.680494)
                 * - NextToOvenForward (Red) = (14.585252, 2.655094)
                 * - NextToOvenBackward (Blue) = (0, 2.677319)
                 * - NextToOvenBackward (Red) = (16.502952, 2.677319)
                 * )
                 */
                public static final Pose2d outboundCornerBlueFinalPos = currentAlliance == Alliance.Blue ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d outboundCornerRedFinalPos = currentAlliance == Alliance.Blue ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d nextToOvenForwardBlueFinalPos = currentAlliance == Alliance.Blue
                                ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d nextToOvenForwardRedFinalPos = currentAlliance == Alliance.Blue
                                ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d nextToOvenBackwardBlueFinalPos = currentAlliance == Alliance.Blue
                                ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d nextToOvenBackwardRedFinalPos = currentAlliance == Alliance.Blue
                                ? new Pose2d()
                                : new Pose2d();

                /*
                 * The next points are the coordinates of the different carrots on the field at
                 * the start
                 * - Blue Carrot 1 = NEED TO FIND
                 * - Blue Carrot 2 = NEED TO FIND
                 * - Blue Carrot 3 = NEED TO FIND
                 * - Blue Carrot 4 = NEED TO FIND
                 * - Blue Carrot 5 = NEED TO FIND
                 * 
                 * - Red Carrot 1 = NEED TO FIND
                 * - Red Carrot 2 = NEED TO FIND
                 * - Red Carrot 3 = NEED TO FIND
                 * - Red Carrot 4 = NEED TO FIND
                 * - Red Carrot 5 = NEED TO FIND
                 */

                public static final Pose2d blueCarrot1Pos = currentAlliance == Alliance.Blue ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d blueCarrot2Pos = currentAlliance == Alliance.Blue ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d blueCarrot3Pos = currentAlliance == Alliance.Blue ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d blueCarrot4Pos = currentAlliance == Alliance.Blue ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d blueCarrot5Pos = currentAlliance == Alliance.Blue ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d redCarrot1Pos = currentAlliance == Alliance.Blue ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d redCarrot2Pos = currentAlliance == Alliance.Blue ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d redCarrot3Pos = currentAlliance == Alliance.Blue ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d redCarrot4Pos = currentAlliance == Alliance.Blue ? new Pose2d()
                                : new Pose2d();
                public static final Pose2d redCarrot5Pos = currentAlliance == Alliance.Blue ? new Pose2d()
                                : new Pose2d();

        }

        public static final class IndexerConstants { // TODO: CHANGE ALL IDS

                // sparkmax roller motor ids
                public static final int shooterMotorID = 50;
                public static final int indexerMotorThreeID = 51;
                public static final int indexerMotorTwoID = 52;
                public static final int indexerMotorOneID = 53;

                // lidar ids
                public static final int lidarOneID = 56;
                public static final int lidarTwoID = 57;

                public static final double rollerTargetRPM = 1500.0;
                public static final double rollerVoltage = 5;

                public static final double lidarDetection = 100;
        }

        // CHANGE THESE DURING TESING!
        public static final class IntakeConstants {
                // Motors
                public static final int armMotorID = 54;
                public static final int rollerMotorID = 55;

                // PID
                public static final double arm_kP = 1.0;
                public static final double arm_kI = 0.0;
                public static final double arm_kD = 0.0;

                // Arm
                public static final double armRaisedPosition = 2.414418674;
                public static final double armPartialRaisedPosition = 0.0;
                public static final double armLoweredPosition = -0.698132;

                public static final double armConversionFactor = 2 * Math.PI / 1; // replace 1 with gear ratio
                public static final double armTolerance = 0.0;
                public static final double arm_kG = 0.0;
                public static final double arm_kS = 0.0;

                // Roller
                public static final double desiredRollerRPM = 2000.0;
                public static final double acceptedRollerError = 0.0;
                public static final double rollerVelocityConversionFactor = 1.0 / 1; // replace bottom 1 with gear ratio
                public static final double rollerVoltage = 6;

        }

}
