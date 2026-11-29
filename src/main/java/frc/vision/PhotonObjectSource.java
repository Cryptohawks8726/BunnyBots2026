package frc.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.photonvision.PhotonCamera;
import org.photonvision.PhotonUtils;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.util.Constants.OdometryConstants;
import frc.robot.util.FieldPointDisplay;

public class PhotonObjectSource {

    public static class CarrotSample {
        public final Translation2d carrotFieldPos;
        public final double apparentWidthMeters;
        public final double estimatedAngleRad; 
        public final Rotation2d lineOfSightAngle;

        public CarrotSample(Translation2d carrotFieldPos, double apparentWidthMeters,
                double estimatedAngleRad, Rotation2d lineOfSightAngle) {
            this.carrotFieldPos = carrotFieldPos;
            this.apparentWidthMeters = apparentWidthMeters;
            this.estimatedAngleRad = estimatedAngleRad;
            this.lineOfSightAngle = lineOfSightAngle;
        }
    }

    private static final double CARROT_LENGTH_METERS = Units.inchesToMeters(18.0);
    private static final double CARROT_DIAMETER_METERS = Units.inchesToMeters(6.0);

    private final PhotonCamera camera;
    private final SwerveSubsystem swerve;
    private final Transform3d robotToCamera;

    private Optional<CarrotSample> latestSample = Optional.empty();
    private ArrayList<Pose2d> latestCarrotPoses = new ArrayList<>();
    private double lastSeenTimestamp = 0.0;

    public PhotonObjectSource(String name, SwerveSubsystem swerve, Transform3d robotToCamera) {
        this.camera = new PhotonCamera(name);
        this.swerve = swerve;
        this.robotToCamera = robotToCamera;
        this.camera.setPipelineIndex(OdometryConstants.pipelineIndex);
    }

    public ArrayList<Pose2d> update() {
        var results = camera.getAllUnreadResults();
        double now = Timer.getFPGATimestamp();

        if (!results.isEmpty()) {
            var latestResult = results.get(results.size() - 1);

            if (latestResult.hasTargets()) {
                ArrayList<Pose2d> detectedPoses = new ArrayList<>();

                for (PhotonTrackedTarget target : latestResult.getTargets()) {
                    if (target.getDetectedObjectConfidence() >= OdometryConstants.minConfidence) {
                        parseTarget(target).ifPresent(sample ->
                                detectedPoses.add(new Pose2d(sample.carrotFieldPos, new Rotation2d())));
                    }
                }

                PhotonTrackedTarget bestTarget = latestResult.getBestTarget();
                if (bestTarget.getDetectedObjectConfidence() >= OdometryConstants.minConfidence) {
                    latestSample = parseTarget(bestTarget);
                }

                if (!detectedPoses.isEmpty()) {
                    latestCarrotPoses = detectedPoses;
                    lastSeenTimestamp = now;
                }
            }
        }

        if (now - lastSeenTimestamp > OdometryConstants.staleTimeoutSeconds) {
            latestSample = Optional.empty();
            latestCarrotPoses = new ArrayList<>();
        }

        FieldPointDisplay.setDisplayPoints(latestCarrotPoses);
        return latestCarrotPoses;
    }

    public Optional<CarrotSample> getCarrotSample() {
        return latestSample;
    }

    private Optional<CarrotSample> parseTarget(PhotonTrackedTarget target) {
        double distanceMeters = PhotonUtils.calculateDistanceToTargetMeters(
                robotToCamera.getZ(),
                OdometryConstants.targetHeightMeters,
                -robotToCamera.getRotation().getY(),
                Units.degreesToRadians(target.getPitch()));

        if (distanceMeters <= 0.1 || distanceMeters > 6.0) {
            return Optional.empty();
        }

        double yawRad = -Units.degreesToRadians(target.getYaw());
        Translation2d robotToCarrot = new Translation2d(
                robotToCamera.getX() + distanceMeters * Math.cos(yawRad),
                robotToCamera.getY() + distanceMeters * Math.sin(yawRad));

        Pose2d robotPose = swerve.getPose();
        Translation2d carrotFieldPos = robotPose.getTranslation()
                .plus(robotToCarrot.rotateBy(robotPose.getRotation()));

        Rotation2d lineOfSightAngle = carrotFieldPos.minus(robotPose.getTranslation()).getAngle();

        double apparentWidthMeters = CARROT_LENGTH_METERS;
        double estimatedAngleRad = 0.0;

        List<TargetCorner> corners = target.getDetectedCorners();
        if (corners != null && corners.size() == 4 && OdometryConstants.imageWidthPixels > 0) {
            double minX = Double.MAX_VALUE;
            double maxX = -Double.MAX_VALUE;
            for (TargetCorner c : corners) {
                minX = Math.min(minX, c.x);
                maxX = Math.max(maxX, c.x);
            }
            double boxWidthPx = maxX - minX;
            double angularWidthRad = (boxWidthPx / OdometryConstants.imageWidthPixels)
                    * Units.degreesToRadians(OdometryConstants.horizontalFovDegrees);

            apparentWidthMeters = distanceMeters * angularWidthRad;

            double normalized = MathUtil.clamp(
                    (apparentWidthMeters - CARROT_DIAMETER_METERS)
                            / (CARROT_LENGTH_METERS - CARROT_DIAMETER_METERS),
                    0.0, 1.0);
            estimatedAngleRad = Math.acos(normalized);
        }

        return Optional.of(new CarrotSample(
                carrotFieldPos, apparentWidthMeters, estimatedAngleRad, lineOfSightAngle));
    }

    public static Pose2d buildOffsetPose(Translation2d carrotPos, Rotation2d approachAngle, double offsetMeters) {
        Pose2d carrotPose = new Pose2d(carrotPos, approachAngle);
        return carrotPose.transformBy(new Transform2d(-offsetMeters, 0.0, new Rotation2d()));
    }
}