package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Superstructure extends SubsystemBase {
    TalonFX intakeShooterMotor = new TalonFX(20);
    TalonFX intakeShooterFollower = new TalonFX(0);
    TalonFXConfiguration intakeConfiguration = new TalonFXConfiguration();
    TalonFX indexerMotor = new TalonFX(57);
    TalonFXConfiguration indexerConfiguration = new TalonFXConfiguration();
    TalonFXConfiguration climbConfiguration = new TalonFXConfiguration();

    double targetVelocity = 80;

    {
        // Intake/Shooter motor config
        intakeConfiguration.CurrentLimits.SupplyCurrentLimit = 40;
        intakeConfiguration.CurrentLimits.SupplyCurrentLimitEnable = true;
        intakeConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        intakeConfiguration.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        intakeConfiguration.Slot0.kP = 0.5;
        intakeConfiguration.Slot0.kV = 0.11;
        intakeConfiguration.Slot0.kS = 0.2;

        intakeShooterMotor.getConfigurator().apply(intakeConfiguration);
        intakeShooterFollower.getConfigurator().apply(intakeConfiguration);

        Follower follow = new Follower(intakeShooterMotor.getDeviceID(), MotorAlignmentValue.Opposed);

        intakeShooterFollower.setControl(follow);

        // Indexer motor config
        indexerConfiguration.CurrentLimits.SupplyCurrentLimit = 40;
        indexerConfiguration.CurrentLimits.SupplyCurrentLimitEnable = true;
        indexerConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        indexerConfiguration.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        indexerMotor.getConfigurator().apply(indexerConfiguration);

        // Climb motor config
        climbConfiguration.CurrentLimits.SupplyCurrentLimit = 40;
        climbConfiguration.CurrentLimits.SupplyCurrentLimitEnable = true;
        climbConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        climbConfiguration.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    }
    
    public void intake() {
        intakeShooterMotor.setVoltage(3);
        indexerMotor.setVoltage(2);
    }

    public void shoot() {
        intakeShooterMotor.setControl(new VelocityVoltage(targetVelocity).withSlot(0));
    }

    public void indexToShoot() {
        indexerMotor.setVoltage(-2);
    }

    public void emptyHopper() {
        intakeShooterMotor.setVoltage(-3);
        indexerMotor.setVoltage(-2);
    }

    public void stop() {
        intakeShooterMotor.stopMotor();
        indexerMotor.stopMotor();
    }

    public void stopMain() {
        intakeShooterMotor.stopMotor();
        indexerMotor.stopMotor();
    }

    public Command shootCommand() {
        return run(() -> {
            shoot();
            // Check if shooter is at goal velocity (within tolerance)
            double currentVelocity = intakeShooterMotor.getVelocity().getValueAsDouble();
            double tolerance = 2; // adjust as needed
            if (Math.abs(currentVelocity - targetVelocity) < tolerance) {
            indexToShoot();
            } else {
            indexerMotor.stopMotor();
            }
        }).finallyDo(interrupted -> stopMain());
    }

    public Command intakeCommand() {
        return startEnd(this::intake, this::stopMain);
    }

    /**
     * Like {@link #shootCommand()} but does not call stopMain when the command ends.
     * Use this when you want the shooter to keep running after the command finishes.
     */
    public Command shootCommandNoStop() {
        // Use an instant command so PathPlanner/autonomous sequences can schedule this
        // without blocking — it will start the shooter and then finish, leaving the
        // shooter running until another command stops it.
        return new InstantCommand(() -> {
            shoot();
        }, this);
    }

    public Command indexCommandNoStop() {
        return new InstantCommand(this::indexToShoot, this);
    }

    /**
     * Like {@link #intakeCommand()} but does not call stopMain when the command ends.
     */
    public Command intakeCommandNoStop() {
        // Start intake immediately and return so PathPlanner can continue.
        return new InstantCommand(this::intake, this);
    }

    /**
     * A command that stops the main motors immediately (instant) and then finishes.
     */
    public Command stopMainCommand() {
        return new InstantCommand(this::stopMain, this);
    }

    public Command emptyHopperCommand() {
        return startEnd(this::emptyHopper, this::stopMain);
    }
}
