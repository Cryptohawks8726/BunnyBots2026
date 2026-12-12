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
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.util.Constants.OdometryConstants;
import frc.robot.util.FieldPointDisplay;

public class PhotonObjectSource {

    public static class CarrotSample {
        public final Translation2d carrotFieldPos;
        public final double apparentWidthMeters; // NaN if we couldn't measure it
        public final double estimatedAngleRad; // 0 = pointing away from us, 90 deg = sideways. NaN if unknown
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
    private double lastSeenTimestamp = 0.0; // when the picture was taken, not when we got it
    private double lastReceivedTime = 0.0; // when we last got a usable carrot

    // for debugging, look under SmartDashboard/Carrot/
    private String status = "no frames received yet";
    private String rejectReason = "";
    private boolean badTimestamp = false;

    public PhotonObjectSource(String name, SwerveSubsystem swerve, Transform3d robotToCamera) {
        this.camera = new PhotonCamera(name);
        this.swerve = swerve;
        this.robotToCamera = robotToCamera;
        this.camera.setPipelineIndex(OdometryConstants.pipelineIndex);
        SmartDashboard.putBoolean("Carrot/Test Point", false);
    }

    public ArrayList<Pose2d> update() {
        // empty the queue every loop or old frames pile up
        List<PhotonPipelineResult> results = camera.getAllUnreadResults();
        double now = Timer.getFPGATimestamp();

        if (!camera.isConnected()) {
            latestSample = Optional.empty();
            latestCarrotPoses = new ArrayList<>();
        } else {
            // if the RIO boots first the pipeline setting can get lost, so keep checking
            if (camera.getPipelineIndex() != OdometryConstants.pipelineIndex) {
                camera.setPipelineIndex(OdometryConstants.pipelineIndex);
            }

            // these come oldest first, so the newest one wins
            for (PhotonPipelineResult result : results) {
                processResult(result, now);
            }
        }

        // go by when it arrived, so a camera clock that's a bit behind doesn't wipe good carrots
        if (now - lastReceivedTime > OdometryConstants.staleTimeoutSeconds) {
            latestSample = Optional.empty();
            latestCarrotPoses = new ArrayList<>();
        }

        ArrayList<Pose2d> displayed = new ArrayList<>(latestCarrotPoses);
        // flip this on to see if the dashboard can draw anything at all
        if (SmartDashboard.getBoolean("Carrot/Test Point", false)) {
            displayed.add(new Pose2d(8.2296, 4.1148, new Rotation2d()));
        }

        SmartDashboard.putString("Carrot/Status",
                camera.isConnected() ? status : "camera not connected");
        SmartDashboard.putBoolean("Carrot/Bad Timestamp", badTimestamp);
        SmartDashboard.putNumber("Carrot/Points Sent", displayed.size());

        // hand over our own copy of the list
        FieldPointDisplay.setDisplayPoints(displayed);
        return new ArrayList<>(latestCarrotPoses);
    }

    public Optional<CarrotSample> getCarrotSample() {
        return latestSample;
    }

    private void processResult(PhotonPipelineResult result, double now) {
        if (!result.hasTargets()) {
            status = "frame has no targets";
            return;
        }
        double captureTime = result.getTimestampSeconds();

        // we need where the robot was when the picture was taken, not where it is now
        Optional<Pose2d> poseAtCapture = swerve.getPoseAt(captureTime);
        badTimestamp = poseAtCapture.isEmpty();
        Pose2d robotPose;
        if (badTimestamp) {
            // the camera's clock is probably off. using our current spot is a bit less
            // accurate, but better than throwing the frame away
            robotPose = swerve.getPose();
            captureTime = now;
        } else {
            if (captureTime <= lastSeenTimestamp) {
                return;
            }
            robotPose = poseAtCapture.get();
        }

        ArrayList<CarrotSample> samples = new ArrayList<>();
        ArrayList<Pose2d> detectedPoses = new ArrayList<>();

        for (PhotonTrackedTarget target : result.getTargets()) {
            if (target.getDetectedObjectClassID() != OdometryConstants.targetClassId) {
                rejectReason = "wrong class id " + target.getDetectedObjectClassID();
                continue;
            }
            if (target.getDetectedObjectConfidence() < OdometryConstants.minConfidence) {
                rejectReason = "low confidence " + target.getDetectedObjectConfidence();
                continue;
            }
            Optional<CarrotSample> sample = parseTarget(target, robotPose);
            if (sample.isPresent()) {
                samples.add(sample.get());
                detectedPoses.add(new Pose2d(sample.get().carrotFieldPos, new Rotation2d()));
            }
        }

        if (samples.isEmpty()) {
            status = "all targets rejected: " + rejectReason;
            return;
        }
        status = "OK, " + samples.size() + " carrot(s)";

        // PhotonVision's "best" target isn't always the nearest, so pick the closest one ourselves
        CarrotSample best = samples.get(0);
        for (CarrotSample s : samples) {
            if (s.carrotFieldPos.getDistance(robotPose.getTranslation())
                    < best.carrotFieldPos.getDistance(robotPose.getTranslation())) {
                best = s;
            }
        }

        // save it all together so it matches the same frame
        latestSample = Optional.of(best);
        latestCarrotPoses = detectedPoses;
        lastSeenTimestamp = captureTime;
        lastReceivedTime = now;
    }

    private Optional<CarrotSample> parseTarget(PhotonTrackedTarget target, Pose2d robotPose) {
        double distanceMeters = PhotonUtils.calculateDistanceToTargetMeters(
                robotToCamera.getZ(),
                OdometryConstants.targetHeightMeters,
                -robotToCamera.getRotation().getY(),
                Units.degreesToRadians(target.getPitch()));

        // NaN sneaks past < and > checks, so catch it first
        if (!Double.isFinite(distanceMeters)
                || distanceMeters <= OdometryConstants.minRangeMeters
                || distanceMeters > OdometryConstants.maxRangeMeters) {
            rejectReason = "bad distance " + distanceMeters;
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

        // object detection doesn't fill in getDetectedCorners(), so use the box corners.
        // they can come in any order, so just grab the min and max.
        // still need to check these are in 1280x720 pixels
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
                rejectReason = "box too small";
                return Optional.empty();
            }

            double angularWidthRad = (boxWidthPx / OdometryConstants.imageWidthPixels)
                    * Units.degreesToRadians(OdometryConstants.horizontalFovDegrees);
            // the camera sits up high, so use the straight line distance, not the floor distance
            double slantMeters = Math.hypot(distanceMeters,
                    robotToCamera.getZ() - OdometryConstants.targetHeightMeters);
            apparentWidthMeters = slantMeters * angularWidthRad;

            // rough guess from how wide the box looks. narrow means it's pointing
            // away from us, wide means it's sideways
            if (OdometryConstants.enableOrientationEstimate) {
                double normalized = MathUtil.clamp(
                        (apparentWidthMeters - CARROT_DIAMETER_METERS)
                                / (CARROT_LENGTH_METERS - CARROT_DIAMETER_METERS),
                        0.0, 1.0);
                estimatedAngleRad = Math.asin(normalized);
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