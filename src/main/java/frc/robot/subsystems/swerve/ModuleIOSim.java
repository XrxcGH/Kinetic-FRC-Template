// Based on AdvantageKit's template projects: Copyright (c) 2021-2026 Littleton Robotics.
// http://github.com/Mechanical-Advantage
// BSD license, in the NOTICE file at the root of this project. Changed for this template.

package frc.robot.subsystems.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

import frc.robot.Constants;
import frc.robot.hardware.Resolved;

/**
 * Physics simulation of a swerve module (motor-agnostic - used in SIM regardless
 * of {@link frc.robot.Constants.Hardware#DRIVE_MOTOR}). Runs the closed loops with WPILib
 * controllers so the module behaves like the real firmware. Gains here are
 * sim-only.
 *
 * <p>LIVE TUNING IS DELIBERATELY IGNORED HERE. The {@code setDriveGains} /
 * {@code setTurnGains} / current-limit methods keep {@link ModuleIO}'s no-op
 * defaults, because the numbers below are not the robot's gains and never were:
 * this plant is a rough guess at a module's inertia, so a gain that behaves well
 * against it says nothing about the real drivetrain. Feeding real gains into a
 * fake plant would produce a number a team then trusts on a robot that has never
 * run it. Tune the drivetrain on the drivetrain; a simulated current limit
 * protects nothing.
 */
public class ModuleIOSim implements ModuleIO {

    // Sim-only control gains (not the real robot's). The kV is the physics
    // value for the resolved drive motor and ratio (V per wheel rad/s, the unit
    // this plant reports), so the simulated feedforward matches the simulated
    // motor, whichever motor Constants.Hardware selects.
    private static final double SIM_DRIVE_kP = 0.05;
    private static final double SIM_DRIVE_kS = 0.0;
    private static final double SIM_DRIVE_kV = Resolved.Swerve.derivedDriveKv();
    private static final double SIM_TURN_kP = 8.0;

    private final DCMotorSim driveSim;
    private final DCMotorSim turnSim;
    private final PIDController driveController = new PIDController(SIM_DRIVE_kP, 0, 0);
    private final PIDController turnController = new PIDController(SIM_TURN_kP, 0, 0);
    private final SimpleMotorFeedforward driveFF = new SimpleMotorFeedforward(SIM_DRIVE_kS, SIM_DRIVE_kV);

    private boolean driveClosedLoop = false;
    private boolean turnClosedLoop = false;
    private double driveVelSetpointRadPerSec = 0.0;
    private double driveFeedforwardVolts = 0.0;
    private double driveAppliedVolts = 0.0;
    private double turnAppliedVolts = 0.0;

    public ModuleIOSim() {
        DCMotor driveMotor = Resolved.Swerve.driveDcMotor(1);
        DCMotor turnMotor = Resolved.Swerve.steerDcMotor(1);
        driveSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(driveMotor, 0.025, Resolved.Swerve.driveGearRatio()), driveMotor);
        turnSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(turnMotor, 0.004, Resolved.Swerve.turnGearRatio()), turnMotor);
        turnController.enableContinuousInput(-Math.PI, Math.PI);
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        if (driveClosedLoop) {
            driveAppliedVolts = driveFF.calculate(driveVelSetpointRadPerSec)
                + driveFeedforwardVolts
                + driveController.calculate(driveSim.getAngularVelocityRadPerSec(), driveVelSetpointRadPerSec);
        }
        if (turnClosedLoop) {
            turnAppliedVolts = turnController.calculate(turnSim.getAngularPositionRad());
        }
        driveAppliedVolts = MathUtil.clamp(driveAppliedVolts, -12.0, 12.0);
        turnAppliedVolts = MathUtil.clamp(turnAppliedVolts, -12.0, 12.0);

        driveSim.setInputVoltage(driveAppliedVolts);
        turnSim.setInputVoltage(turnAppliedVolts);
        driveSim.update(Constants.LOOP_PERIOD_SECS);
        turnSim.update(Constants.LOOP_PERIOD_SECS);

        inputs.driveConnected = true;
        inputs.drivePositionRad = driveSim.getAngularPositionRad();
        inputs.driveVelocityRadPerSec = driveSim.getAngularVelocityRadPerSec();
        inputs.driveAppliedVolts = driveAppliedVolts;
        inputs.driveCurrentAmps = Math.abs(driveSim.getCurrentDrawAmps());

        inputs.turnConnected = true;
        inputs.turnEncoderConnected = true;
        inputs.turnMotorPositionRad = turnSim.getAngularPositionRad();
        inputs.turnPosition = Rotation2d.fromRadians(inputs.turnMotorPositionRad);
        inputs.turnAbsolutePosition = inputs.turnPosition;
        inputs.turnVelocityRadPerSec = turnSim.getAngularVelocityRadPerSec();
        inputs.turnAppliedVolts = turnAppliedVolts;
        inputs.turnCurrentAmps = Math.abs(turnSim.getCurrentDrawAmps());

        // One odometry sample per loop in sim.
        inputs.odometryTimestamps = new double[] {Timer.getFPGATimestamp()};
        inputs.odometryDrivePositionsRad = new double[] {inputs.drivePositionRad};
        inputs.odometryTurnPositions = new Rotation2d[] {inputs.turnPosition};
    }

    @Override
    public void setDriveVelocity(double velocityRadPerSec, double feedforwardVolts) {
        driveClosedLoop = true;
        driveVelSetpointRadPerSec = velocityRadPerSec;
        driveFeedforwardVolts = feedforwardVolts;
    }

    @Override
    public void setDriveOpenLoop(double volts) {
        driveClosedLoop = false;
        driveAppliedVolts = volts;
    }

    @Override
    public void setTurnPosition(Rotation2d rotation) {
        turnClosedLoop = true;
        turnController.setSetpoint(rotation.getRadians());
    }

    @Override
    public void setTurnOpenLoop(double volts) {
        turnClosedLoop = false;
        turnAppliedVolts = volts;
    }
}
