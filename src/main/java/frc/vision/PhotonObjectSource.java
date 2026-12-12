package frc.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.photonvision.PhotonCamera;
import org.photonvision.PhotonUtils;
import org.photonvision.targeting.PhotonPipelineResult;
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
        public final double apparentWidthMeters; // NaN if we couldnt measure it
        public final double estimatedAngleRad; // NaN if we dont know, check with Double.isNaN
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
    private double lastSeenTimestamp = 0.0; // frame capture time, not when we read it

    public PhotonObjectSource(String name, SwerveSubsystem swerve, Transform3d robotToCamera) {
        this.camera = new PhotonCamera(name);
        this.swerve = swerve;
        this.robotToCamera = robotToCamera;
        this.camera.setPipelineIndex(OdometryConstants.pipelineIndex);
    }

    public ArrayList<Pose2d> update() {
        // always read the queue so it doesnt back up
        List<PhotonPipelineResult> results = camera.getAllUnreadResults();
        double now = Timer.getFPGATimestamp();

        if (!camera.isConnected()) {
            latestSample = Optional.empty();
            latestCarrotPoses = new ArrayList<>();
        } else {
            // the constructor call can get lost if the RIO boots before the coprocessor
            if (camera.getPipelineIndex() != OdometryConstants.pipelineIndex) {
                camera.setPipelineIndex(OdometryConstants.pipelineIndex);
            }

            // oldest to newest, so the newest frame wins
            for (PhotonPipelineResult result : results) {
                processResult(result);
            }
        }

        if (now - lastSeenTimestamp > OdometryConstants.staleTimeoutSeconds) {
            latestSample = Optional.empty();
            latestCarrotPoses = new ArrayList<>();
        }

        // copy so nobody else edits our list
        FieldPointDisplay.setDisplayPoints(new ArrayList<>(latestCarrotPoses));
        return new ArrayList<>(latestCarrotPoses);
    }

    public Optional<CarrotSample> getCarrotSample() {
        return latestSample;
    }

    private void processResult(PhotonPipelineResult result) {
        double captureTime = result.getTimestampSeconds();
        if (!result.hasTargets() || captureTime <= lastSeenTimestamp) {
            return;
        }

        // where the robot was when the picture was taken, not where it is now
        Optional<Pose2d> poseAtCapture = swerve.getPoseAt(captureTime);
        if (poseAtCapture.isEmpty()) {
            return;
        }
        Pose2d robotPose = poseAtCapture.get();

        ArrayList<CarrotSample> samples = new ArrayList<>();
        ArrayList<Pose2d> detectedPoses = new ArrayList<>();

        for (PhotonTrackedTarget target : result.getTargets()) {
            if (target.getDetectedObjectClassID() != OdometryConstants.targetClassId) {
                continue;
            }
            if (target.getDetectedObjectConfidence() < OdometryConstants.minConfidence) {
                continue;
            }
            Optional<CarrotSample> sample = parseTarget(target, robotPose);
            if (sample.isPresent()) {
                samples.add(sample.get());
                detectedPoses.add(new Pose2d(sample.get().carrotFieldPos, new Rotation2d()));
            }
        }

        if (samples.isEmpty()) {
            return;
        }

        // PV's best target follows the sort mode, so just take the closest carrot to the robot
        CarrotSample best = samples.get(0);
        for (CarrotSample s : samples) {
            if (s.carrotFieldPos.getDistance(robotPose.getTranslation())
                    < best.carrotFieldPos.getDistance(robotPose.getTranslation())) {
                best = s;
            }
        }

        // all from the same frame
        latestSample = Optional.of(best);
        latestCarrotPoses = detectedPoses;
        lastSeenTimestamp = captureTime;
    }

    private Optional<CarrotSample> parseTarget(PhotonTrackedTarget target, Pose2d robotPose) {
        double distanceMeters = PhotonUtils.calculateDistanceToTargetMeters(
                robotToCamera.getZ(),
                OdometryConstants.targetHeightMeters,
                -robotToCamera.getRotation().getY(),
                Units.degreesToRadians(target.getPitch()));

        // NaN passes <= and > checks, so check finite first
        if (!Double.isFinite(distanceMeters)
                || distanceMeters <= OdometryConstants.minRangeMeters
                || distanceMeters > OdometryConstants.maxRangeMeters) {
            return Optional.empty();
        }

        double yawRad = -Units.degreesToRadians(target.getYaw());
        Translation2d robotToCarrot = new Translation2d(
                robotToCamera.getX() + distanceMeters * Math.cos(yawRad),
                robotToCamera.getY() + distanceMeters * Math.sin(yawRad));

        Translation2d carrotFieldPos = robotPose.getTranslation()
                .plus(robotToCarrot.rotateBy(robotPose.getRotation()));

        Rotation2d lineOfSightAngle = carrotFieldPos.minus(robotPose.getTranslation()).getAngle();

        double apparentWidthMeters = Double.NaN;
        double estimatedAngleRad = Double.NaN;

        // NN targets leave getDetectedCorners() empty, the min area rect is the bounding box.
        // Corner order isnt guaranteed so only use min/max. Needs verifying that these are in
        // the 1280x720 camera frame.
        List<TargetCorner> corners = target.getMinAreaRectCorners();
        if (corners != null && corners.size() >= 4) {
            double minX = Double.MAX_VALUE;
            double maxX = -Double.MAX_VALUE;
            double minY = Double.MAX_VALUE;
            double maxY = -Double.MAX_VALUE;
            for (TargetCorner c : corners) {
                minX = Math.min(minX, c.x);
                maxX = Math.max(maxX, c.x);
                minY = Math.min(minY, c.y);
                maxY = Math.max(maxY, c.y);
            }
            double boxWidthPx = maxX - minX;

            if ((maxX - minX) * (maxY - minY) < OdometryConstants.minBoxAreaPixels) {
                return Optional.empty();
            }

            double angularWidthRad = (boxWidthPx / OdometryConstants.imageWidthPixels)
                    * Units.degreesToRadians(OdometryConstants.horizontalFovDegrees);
            apparentWidthMeters = distanceMeters * angularWidthRad;

            // weak guess from an axis aligned box, off unless you turn it on
            if (OdometryConstants.enableOrientationEstimate) {
                double normalized = MathUtil.clamp(
                        (apparentWidthMeters - CARROT_DIAMETER_METERS)
                                / (CARROT_LENGTH_METERS - CARROT_DIAMETER_METERS),
                        0.0, 1.0);
                estimatedAngleRad = Math.acos(normalized);
            }
        }

        return Optional.of(new CarrotSample(
                carrotFieldPos, apparentWidthMeters, estimatedAngleRad, lineOfSightAngle));
    }

    public static Pose2d buildOffsetPose(Translation2d carrotPos, Rotation2d approachAngle, double offsetMeters) {
        Pose2d carrotPose = new Pose2d(carrotPos, approachAngle);
        return carrotPose.transformBy(new Transform2d(-offsetMeters, 0.0, new Rotation2d()));
    }
}