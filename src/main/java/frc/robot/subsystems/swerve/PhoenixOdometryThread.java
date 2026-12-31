// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD license
// that can be found in the NOTICE file
// at the root directory of this project.
//
// Changed for the Kinetic FRC Template.

package frc.robot.subsystems.swerve;

import java.util.ArrayList;
import java.util.List;
import java.util.Queue;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.Predicate;
import java.util.function.ToDoubleFunction;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;

import edu.wpi.first.wpilibj.RobotController;

import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Resolved;

/**
 * Samples Phoenix 6 status signals on a dedicated thread so the drivetrain's
 * odometry can update faster than the 20 ms main loop (see
 * {@link SwerveConstants#ODOMETRY_FREQUENCY_HZ}). This is the standard
 * high-frequency-odometry pattern (Team 6328): each Kraken module + the Pigeon
 * register their position signals here; the thread {@code waitForAll}s on them
 * together, and pushes each sample (with a latency-compensated timestamp) into a
 * queue the subsystem drains each loop.
 *
 * Only used by {@link ModuleIOTalonFX} / {@link GyroIOPigeon2}; if nothing
 * registers a timestamp queue (sim, or NEO modules without a Pigeon 2), {@link #start()}
 * is a no-op and the drivetrain simply updates once per loop. Reads/writes of the sample queues are
 * guarded by {@link #odometryLock}, which {@link Swerve} holds while it drains.
 */
public class PhoenixOdometryThread extends Thread {

    /** Held by {@link Swerve} while draining, and by this thread while enqueuing. */
    public static final Lock odometryLock = new ReentrantLock();

    // waitForAll can only BLOCK on multiple signals on a CAN FD (CANivore) bus;
    // on the roboRIO bus it returns MultiSignalNotSupported. Poll there instead.
    private final boolean isCANFD = SwerveConstants.CAN_BUS_HANDLE.isNetworkFD();

    private final Lock signalsLock = new ReentrantLock();
    private BaseStatusSignal[] signals = new BaseStatusSignal[0];
    private final List<Queue<Double>> queues = new ArrayList<>();
    private final List<Queue<Double>> timestampQueues = new ArrayList<>();

    private static PhoenixOdometryThread instance = null;

    public static PhoenixOdometryThread getInstance() {
        if (instance == null) {
            instance = new PhoenixOdometryThread();
        }
        return instance;
    }

    private PhoenixOdometryThread() {
        setName("PhoenixOdometryThread");
        setDaemon(true);
    }

    @Override
    public void start() {
        // Only run if a hardware IO registered something (Kraken modules / Pigeon).
        if (!timestampQueues.isEmpty()) {
            super.start();
        }
    }

    /** Registers a signal to be sampled; returns the queue its samples land in. */
    public Queue<Double> registerSignal(StatusSignal<?> signal) {
        Queue<Double> queue = new ArrayBlockingQueue<>(20);
        signalsLock.lock();
        odometryLock.lock();
        try {
            BaseStatusSignal[] newSignals = new BaseStatusSignal[signals.length + 1];
            System.arraycopy(signals, 0, newSignals, 0, signals.length);
            newSignals[signals.length] = signal;
            signals = newSignals;
            queues.add(queue);
        } finally {
            signalsLock.unlock();
            odometryLock.unlock();
        }
        return queue;
    }

    /** A queue that receives the (latency-compensated) timestamp of each sample. */
    public Queue<Double> makeTimestampQueue() {
        Queue<Double> queue = new ArrayBlockingQueue<>(20);
        odometryLock.lock();
        try {
            timestampQueues.add(queue);
        } finally {
            odometryLock.unlock();
        }
        return queue;
    }

    /**
     * The average latency of the signals that answer, or 0 when none does. A silent device's
     * latency grows without end, and would date every sample further and further back.
     */
    static <T> double averageLatency(T[] signals, Predicate<T> answers, ToDoubleFunction<T> latency) {
        double total = 0.0;
        int good = 0;
        for (T signal : signals) {
            if (answers.test(signal)) {
                total += latency.applyAsDouble(signal);
                good++;
            }
        }
        return good == 0 ? 0.0 : total / good;
    }

    /** False for a device that is silent or was never there. */
    static boolean answers(BaseStatusSignal signal) { return signal.getStatus().isOK(); }

    @Override
    public void run() {
        while (true) {
            signalsLock.lock();
            try {
                if (isCANFD && signals.length > 0) {
                    // CANivore (CAN FD): signals are timesynced - block until all arrive.
                    BaseStatusSignal.waitForAll(2.0 / Resolved.Swerve.odometryFrequencyHz(), signals);
                } else {
                    // roboRIO bus (or nothing registered): waitForAll cannot block on
                    // multiple signals here, so poll at the odometry rate and fetch
                    // the freshest values.
                    Thread.sleep((long) (1000.0 / Resolved.Swerve.odometryFrequencyHz()));
                    if (signals.length > 0) {
                        BaseStatusSignal.refreshAll(signals);
                    }
                }
            } catch (InterruptedException e) {
                return;
            } finally {
                signalsLock.unlock();
            }

            odometryLock.lock();
            try {
                double timestamp = RobotController.getFPGATime() / 1e6;
                timestamp -= averageLatency(
                    signals, PhoenixOdometryThread::answers, signal -> signal.getTimestamp().getLatency());
                for (int i = 0; i < signals.length; i++) {
                    queues.get(i).offer(signals[i].getValueAsDouble());
                }
                for (Queue<Double> timestampQueue : timestampQueues) {
                    timestampQueue.offer(timestamp);
                }
            } finally {
                odometryLock.unlock();
            }
        }
    }
}
