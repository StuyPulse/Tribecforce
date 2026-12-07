/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.util.robotsimulation;

import static org.wpilib.units.Units.Amps;

import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.units.measure.Current;

/**
 * Central accumulator for simulated robot current draw.
 *
 * <p>Simulation wrappers, such as {@link com.stuypulse.robot.util.talonfx.sim.SystemSim}, or IOSim
 * implementations should report their current draw every periodic loop using {@link
 * #addCurrentDraw(Current)} or {@link #addCurrentDraw(double)}.
 *
 * <p>At the end of every simulation cycle, {@link #updateBatterySim()} should be called to
 * calculate the battery's loaded voltage based on the accumulated total draw to simulate battery
 * "sag", and then apply that voltage to the simulation.
 *
 * <p>To access the battery voltage, use {@link
 * org.wpilib.system.RobotController#getBatteryVoltage()}.
 */
public final class BatterySimulation {
    private static double totalCurrentAmps = 0.0;

    private BatterySimulation() {
        throw new UnsupportedOperationException(
                "This is a utility class and cannot be instantiated");
    }

    /**
     * Adds a mechanism's current draw to the accumulator for the current simulation loop.
     *
     * @param amps The current draw in amps
     */
    public static void addCurrentDraw(double amps) {
        totalCurrentAmps += amps;
    }

    /**
     * Adds a mechanism's current draw to the accumulator for the current simulation loop.
     *
     * @param current The current draw
     */
    public static void addCurrentDraw(Current current) {
        addCurrentDraw(current.in(Amps));
    }

    /**
     * Calculates the loaded battery voltage from the accumulated current draw, updatess the
     * simulated input voltage, and resets the accumulator for the next loop.
     *
     * <p>This should be called every periodic loop after all mechanisms have been updated and
     * reported their current draw.
     *
     * <p>Note that the {@link RoboRioSim} class is used to set the input voltage. Despite it using
     * a legacy name, it still seems to update the underlying JNI in simulation for the battery
     * voltage.
     */
    public static void updateBatterySim() {
        double loadedVolts = BatterySim.calculateDefaultBatteryLoadedVoltage(totalCurrentAmps);
        RoboRioSim.setVInVoltage(loadedVolts);

        totalCurrentAmps = 0.0;
    }
}
