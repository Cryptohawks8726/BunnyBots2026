package frc.robot.subsystems;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.EncoderConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.controller.BangBangController;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.util.Constants.IntakeConstants;
import frc.robot.util.stateStuff.StatefulSubsystem;

public class Intake extends StatefulSubsystem {
    // Motors
    private final SparkMax armMotor;
    private final SparkMax rollerMotor;

    double armOutput;

    // Encoder
    private final AbsoluteEncoder armEncoder;

    public double g = IntakeConstants.arm_kG;

    // PID
    private final PIDController armController;
    private final BangBangController rollerController;

    public Intake() {
        super("Intake Subsystem");
        // PID
        armController = new PIDController(IntakeConstants.arm_kP, IntakeConstants.arm_kI,
                IntakeConstants.arm_kD);
        armController.reset();
        armController.setSetpoint(IntakeConstants.armRaisedPosition);

        // Motors
        armMotor = new SparkMax(IntakeConstants.armMotorID, MotorType.kBrushless);
        rollerMotor = new SparkMax(IntakeConstants.rollerMotorID, MotorType.kBrushless);

        // Arm encoder
        armEncoder = armMotor.getAbsoluteEncoder();

        // Configures
        AbsoluteEncoderConfig armEncoderConfig = new SparkMaxConfig().absoluteEncoder
                .positionConversionFactor(IntakeConstants.armConversionFactor);
        armEncoderConfig.inverted(true);
        armEncoderConfig.positionConversionFactor(IntakeConstants.armConversionFactor);
        armEncoderConfig.zeroOffset(0.3560699);

        SparkMaxConfig armConfig = new SparkMaxConfig();
        armConfig.softLimit.forwardSoftLimitEnabled(false)
                .reverseSoftLimitEnabled(false);
        armConfig.inverted(false);
        armConfig.apply(armEncoderConfig);
        armConfig.idleMode(IdleMode.kCoast);
        armMotor.configure(armConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

        armController.setTolerance(IntakeConstants.armTolerance);

        EncoderConfig rollerEncoderConfig = new SparkMaxConfig().encoder
                .velocityConversionFactor(IntakeConstants.rollerVelocityConversionFactor);
        SparkMaxConfig rollerConfig = new SparkMaxConfig();

        rollerConfig.idleMode(IdleMode.kCoast)
                .apply(rollerEncoderConfig)
                .inverted(false);
        rollerMotor.configure(rollerConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

        armController.setTolerance(IntakeConstants.armTolerance);

        rollerController = new BangBangController(IntakeConstants.acceptedRollerError);
        rollerController.setSetpoint(0);

        putOnDashboard();
    }

    @Override
    public void periodic() {
        double armPosition = getArmPosition();
        double armSetpoint = armController.getSetpoint();

        // Roller
        armOutput = (g * Math.cos(armPosition)) + armController
                .calculate(armPosition, armSetpoint);

        armOutput += (IntakeConstants.arm_kS * Math.signum(armOutput));
        armOutput = Math.min(7, armOutput);
        armOutput = Math.max(-7, armOutput);
        armMotor.setVoltage(armOutput);
        if (rollerController.getSetpoint() > 0) {
            double rollerOutput = rollerController.calculate(rollerMotor.getEncoder().getVelocity(),
                    rollerController.getSetpoint());
            rollerMotor.setVoltage(rollerOutput * IntakeConstants.rollerVoltage);
        } else if (rollerController.getSetpoint() < 0) {
            rollerMotor.setVoltage(-IntakeConstants.rollerVoltage);
        } else {
            rollerMotor.setVoltage(0);
        }
        super.periodic();
    }

    public double getArmPosition() {
        if (armEncoder.getPosition() >= Math.PI) {
            return armEncoder.getPosition() - 2 * Math.PI;
        }
        return armEncoder.getPosition();
    }

    // SETTING FUNCTIONS
    public void setIntakeState(double position, double rollerSetpoint) {
        rollerController.setSetpoint(rollerSetpoint);

        armController.reset();
        armController.setSetpoint(position);
    }

    public void stopArm() {
        armController.setSetpoint(armController.getSetpoint());
        armMotor.setVoltage(0);
    }

    public void stopRollers() {
        rollerController.setSetpoint(0);
        rollerMotor.setVoltage(0);
    }

    public void toggleRollers() {
        if ((int) rollerController.getSetpoint() < 0.5) {
            rollerController.setSetpoint(IntakeConstants.desiredRollerRPM);
        } else {
            rollerController.setSetpoint(0);
        }
    }

    // BOOLEANS
    public boolean armAtSetpoint() {
        return armController.atSetpoint();
    }

    public boolean rollersAtSetpoint() {
        return rollerController.atSetpoint();
    }

    // RUN NEXT COMMAND FUNCS
    public void IntakeArmUp() {
        runNextCommand(new InstantCommand(() -> {
            setIntakeState(IntakeConstants.armRaisedPosition, 0);
        }).withName("Intake Up"), false);
    }

    public void IntakeArmDown() {
        runNextCommand(new InstantCommand(() -> {
            setIntakeState(IntakeConstants.armLoweredPosition, IntakeConstants.desiredRollerRPM);
        }).withName("Intake Down"), false);
    }

    public void IntakeReverseRollers() {
        runNextCommand(new InstantCommand(() -> {
            setIntakeState(IntakeConstants.armPartialRaisedPosition, -IntakeConstants.desiredRollerRPM);
        }).withName("Intake Reverse"), false);
    }

    public double getArmOutput() {
        return armOutput;
    }

    public double getG() {
        return g;
    }

    public void setG(double x) {
        g = x;
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        super.initSendable(builder);

        SmartDashboard.putData("Subsystems/" + getName() +
                "/MutableValues/IntakeArmPID", armController);
        SmartDashboard.putData("Subsystems/" + getName() +
                "/MutableValues/IntakeRollersBBC", rollerController);

        builder.addDoubleProperty("Arm Output", this::getArmOutput, null);
        builder.addDoubleProperty("Arm Position", this::getArmPosition, null);

        builder.addDoubleProperty("MutableValues/kG", this::getG, (d) -> {
            setG(d);
        });
    }

}