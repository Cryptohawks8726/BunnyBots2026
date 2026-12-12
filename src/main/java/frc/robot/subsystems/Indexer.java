package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import au.grapplerobotics.LaserCan;
import edu.wpi.first.math.controller.BangBangController;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.util.Constants;
import frc.robot.util.Constants.IndexerConstants;
import frc.robot.util.stateStuff.StatefulSubsystem;

public class Indexer extends StatefulSubsystem {
    // Motors (1=closest to intake, 3 = before shooter)
    private final SparkMax shooterMotor;
    private final SparkMax indexerMotorOne;
    private final SparkMax indexerMotorTwo;
    private final SparkMax indexerMotorThree;

    public double oldVoltage1 = 0;
    public double oldVoltage2 = 0;
    public double oldVoltage3 = 0;

    // Lidars (lidarTwo = outake, lidarOne = intake)
    private final LaserCan lidarOne;
    private final LaserCan lidarTwo;

    private final BangBangController bangbang = new BangBangController();

    private final RelativeEncoder shooterEncoder;
    private final RelativeEncoder indexerOneEncoder;
    private final RelativeEncoder indexerTwoEncoder;
    private final RelativeEncoder indexerThreeEncoder;

    public double counter = Constants.preloadCount;
    private boolean wasLidarOne = false;
    private boolean wasLidarTwo = false;
    private final double rollerVoltage = IndexerConstants.rollerVoltage;

    public Indexer() {
        super("Indexer");
        shooterMotor = new SparkMax(IndexerConstants.shooterMotorID, MotorType.kBrushless);
        indexerMotorOne = new SparkMax(IndexerConstants.indexerMotorOneID, MotorType.kBrushless);
        indexerMotorTwo = new SparkMax(IndexerConstants.indexerMotorTwoID, MotorType.kBrushless);
        indexerMotorThree = new SparkMax(IndexerConstants.indexerMotorThreeID, MotorType.kBrushless);

        SparkMaxConfig motorConfig = new SparkMaxConfig();
        motorConfig.inverted(false);
        motorConfig.smartCurrentLimit(40);
        motorConfig.idleMode(IdleMode.kBrake);

        shooterMotor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        indexerMotorOne.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        indexerMotorTwo.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        indexerMotorThree.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        bangbang.setSetpoint(0.0);
        bangbang.setTolerance(0);

        lidarOne = new LaserCan(IndexerConstants.lidarOneID);
        lidarTwo = new LaserCan(IndexerConstants.lidarTwoID);

        shooterEncoder = shooterMotor.getEncoder();
        indexerOneEncoder = indexerMotorOne.getEncoder();
        indexerTwoEncoder = indexerMotorTwo.getEncoder();
        indexerThreeEncoder = indexerMotorThree.getEncoder();

        putOnDashboard();
    }

    public void shooter() {
        runNextCommand(new FunctionalCommand(
                () -> {
                    wasLidarTwo = lidarTwoDetects();
                },
                () -> {
                    double voltageShooterOutput = bangbang.calculate(shooterEncoder.getVelocity(),
                            IndexerConstants.rollerTargetRPM);
                    double voltageOneOutput = bangbang.calculate(indexerOneEncoder.getVelocity(),
                            IndexerConstants.rollerTargetRPM);
                    double voltageTwoOutput = bangbang.calculate(indexerTwoEncoder.getVelocity(),
                            IndexerConstants.rollerTargetRPM);
                    double voltageThreeOutput = bangbang.calculate(indexerThreeEncoder.getVelocity(),
                            IndexerConstants.rollerTargetRPM);

                    shooterMotor.setVoltage(voltageShooterOutput * rollerVoltage);
                    indexerMotorOne.setVoltage(voltageOneOutput * rollerVoltage);
                    indexerMotorTwo.setVoltage(voltageTwoOutput * rollerVoltage);
                    indexerMotorThree.setVoltage(voltageThreeOutput * rollerVoltage);

                    boolean currentLidarTwo = lidarTwoDetects();
                    if (!currentLidarTwo && wasLidarTwo) {
                        counter = Math.max(0, counter - 1);
                    }
                    wasLidarTwo = currentLidarTwo;
                },
                interrupted -> {
                },
                () -> counter <= 0).andThen(new InstantCommand(() -> {
                    shooterMotor.setVoltage(rollerVoltage);
                    indexerMotorThree.setVoltage(rollerVoltage);
                }))
                .andThen(new WaitCommand(3))
                .finallyDo(this::stopAllMotors)
                .withName("Indexer Outtake"), false);
    }

    public void shooterHeld() {
        runNextCommand(new FunctionalCommand(
                () -> {
                    wasLidarTwo = lidarTwoDetects();
                },
                () -> {
                    double voltageShooterOutput = bangbang.calculate(shooterEncoder.getVelocity(),
                            IndexerConstants.rollerTargetRPM);
                    double voltageOneOutput = bangbang.calculate(indexerOneEncoder.getVelocity(),
                            IndexerConstants.rollerTargetRPM);
                    double voltageTwoOutput = bangbang.calculate(indexerTwoEncoder.getVelocity(),
                            IndexerConstants.rollerTargetRPM);
                    double voltageThreeOutput = bangbang.calculate(indexerThreeEncoder.getVelocity(),
                            IndexerConstants.rollerTargetRPM);

                    shooterMotor.setVoltage(voltageShooterOutput * rollerVoltage);
                    indexerMotorOne.setVoltage(voltageOneOutput * rollerVoltage);
                    indexerMotorTwo.setVoltage(voltageTwoOutput * rollerVoltage);
                    indexerMotorThree.setVoltage(voltageThreeOutput * rollerVoltage);

                    boolean currentLidarTwo = lidarTwoDetects();
                    if (!currentLidarTwo && wasLidarTwo) {
                        counter = Math.max(0, counter - 1);
                    }
                    wasLidarTwo = currentLidarTwo;
                },
                interrupted -> {},
                () -> false).andThen(new InstantCommand(() -> {
                    shooterMotor.setVoltage(rollerVoltage);
                    indexerMotorThree.setVoltage(rollerVoltage);
                }))
                .andThen(new WaitCommand(1))
                .finallyDo(this::stopAllMotors)
                .withName("Indexer Outtake"), false);
    }

    public void indexerOn() {
        runNextCommand(new FunctionalCommand(
                () -> {
                    wasLidarOne = lidarOneDetects();
                    oldVoltage1 = 0;
                    oldVoltage2 = 0;
                    oldVoltage3 = 0;
                },
                () -> {
                    double voltageOneOutput = bangbang.calculate(indexerOneEncoder.getVelocity(),
                            IndexerConstants.rollerTargetRPM);
                    double voltageTwoOutput = bangbang.calculate(indexerTwoEncoder.getVelocity(),
                            IndexerConstants.rollerTargetRPM);
                    double voltageThreeOutput = bangbang.calculate(indexerThreeEncoder.getVelocity(),
                            IndexerConstants.rollerTargetRPM) * 12 / 20;

                    boolean currentLidarOne = lidarOneDetects();
                    boolean currentLidarTwo = lidarTwoDetects();

                    if(!currentLidarTwo && counter > 0)
                    {
                        counter = 0;
                    }

                    if (counter == 0 && currentLidarTwo) {
                        counter = 1;
                    } else if (counter == 1 && wasLidarOne && !currentLidarOne) {
                        counter = 2;
                    } else if (counter == 2 && currentLidarOne) {
                        counter = 3;
                    }
                    wasLidarOne = currentLidarOne;

                    // Motor logic
                    // if (oldVoltage1 == voltageOneOutput && oldVoltage2 == voltageTwoOutput
                    //         && oldVoltage3 == voltageThreeOutput) {

                    // } else {

                        if (counter == 0) {
                            indexerMotorOne.setVoltage(voltageOneOutput * rollerVoltage);
                            indexerMotorTwo.setVoltage(voltageTwoOutput * rollerVoltage);
                            indexerMotorThree.setVoltage(voltageThreeOutput * rollerVoltage);
                            shooterMotor.setVoltage(-6);
                        } else if (counter == 1) {
                            indexerMotorOne.setVoltage(voltageOneOutput * rollerVoltage);
                            indexerMotorTwo.setVoltage(voltageTwoOutput * rollerVoltage);
                            indexerMotorThree.setVoltage(0);
                            shooterMotor.setVoltage(0);
                        } else if (counter == 2) {
                            indexerMotorOne.setVoltage(voltageOneOutput * rollerVoltage);
                            indexerMotorTwo.setVoltage(0);
                            indexerMotorThree.setVoltage(0);
                            shooterMotor.setVoltage(0);
                        } else {
                            stopAllMotors();
                        }
                    // }
                    oldVoltage1 = voltageOneOutput;
                    oldVoltage2 = voltageTwoOutput;
                    oldVoltage3 = voltageThreeOutput;
                },
                interrupted -> stopAllMotors(),
                () -> counter >= 3).withName("Indexer Indexing"), false);
    }

    public void stopIndexer() {
        runNextCommand(new InstantCommand(this::stopAllMotors).withName("Indexer Stop"), false);
    }

    private void stopAllMotors() {
        shooterMotor.setVoltage(0);
        indexerMotorOne.setVoltage(0);
        indexerMotorTwo.setVoltage(0);
        indexerMotorThree.setVoltage(0);
    }

    public boolean lidarOneDetects() {
        LaserCan.Measurement m = lidarOne.getMeasurement();
        return m != null
                && m.status == LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT
                && m.distance_mm <= IndexerConstants.lidarDetection;
    }

    public boolean lidarTwoDetects() {
        LaserCan.Measurement m = lidarTwo.getMeasurement();
        return m != null
                && m.status == LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT
                && m.distance_mm <= IndexerConstants.lidarDetection;
    }

    public double lidarOneDistance() {
        LaserCan.Measurement m = lidarOne.getMeasurement();
        return (m != null && m.status == LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT) ? m.distance_mm : -1;
    }

    public double lidarTwoDistance() {
        LaserCan.Measurement m = lidarTwo.getMeasurement();
        return (m != null && m.status == LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT) ? m.distance_mm : -1;
    }

    public double getLocalCounter() {
        return counter;
    }

    public void setLocalCounter(double newCounter) {
        counter = (double) newCounter;
        if(counter > 3)
        {
            counter = 3;
        }
        if(counter < 0)
        {
            counter = 0;
        }
    }

    @Override
    public void periodic() {
        super.periodic();
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        super.initSendable(builder);

        SmartDashboard.putData("Subsystems/" + getName() + "/MutableValues/RollerBangBang", bangbang);

        builder.addBooleanProperty("Lidar 1 Detects", this::lidarOneDetects, null);
        builder.addBooleanProperty("Lidar 2 Detects", this::lidarTwoDetects, null);
        builder.addDoubleProperty("Lidar 1 Distance", this::lidarOneDistance, null);
        builder.addDoubleProperty("Lidar 2 Distance", this::lidarTwoDistance, null);
        builder.addDoubleProperty("Local Counter", this::getLocalCounter, this::setLocalCounter);
    }
}