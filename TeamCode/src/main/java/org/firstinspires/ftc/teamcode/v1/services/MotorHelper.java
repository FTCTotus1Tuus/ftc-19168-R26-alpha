
package org.firstinspires.ftc.teamcode.v1.services;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class MotorHelper {

    private double pduty, power, iduty, clampedsetpoint, ticksPerRotation;
    private final Telemetry telemetry;

    public MotorHelper(Telemetry telemetry, double ticksPerRotation) {
        this.pduty = 0;
        this.power = 0;
        this.iduty = 0;
        this.clampedsetpoint = 0;
        this.telemetry = telemetry;
        this.ticksPerRotation = ticksPerRotation;
    }

    /*
     * Stateful PI controller for flywheels.
     * Integral accumulation is scaled by elapsed time.
     * Includes anti-windup to prevent excessive integral buildup.
     */
    public static class PiController {

        private double integral = 0;
        private long lastUpdateNanos = 0;

        public double update(
                DcMotorEx motor,
                double targetRPM,
                double pGain,
                double iGain,
                double minPower,
                double maxPower,
                double minRPM,
                double maxRPM
        ) {

            long now = System.nanoTime();

            double deltaTime;

            if (lastUpdateNanos == 0) {
                deltaTime = 0.02;
            } else {
                deltaTime = (now - lastUpdateNanos) / 1_000_000_000.0;
            }

            lastUpdateNanos = now;

            // Protect against unusually large or small loop intervals.
            deltaTime = clamp(deltaTime, 0.001, 0.1);

            // Clamp requested RPM.
            double target = clamp(targetRPM, minRPM, maxRPM);

            // Read actual motor RPM.
            double ticksPerRotation =
                    motor.getMotorType().getTicksPerRev();

            double ticksPerSecond =
                    Math.abs(motor.getVelocity());

            double actualRPM =
                    getRpmFromTicksPerSecond(
                            ticksPerSecond,
                            ticksPerRotation
                    );

            // Calculate speed error.
            double error = target - actualRPM;

            // Proportional output.
            double pOutput = pGain * error;

            // Calculate possible new integral.
            double proposedIntegral =
                    integral + (iGain * error * deltaTime);

            double proposedOutput =
                    pOutput + proposedIntegral;

            // Anti-windup:
            // Do not accumulate more integral when the output
            // is saturated and the error would push it further.
            boolean pushingAboveMaximum =
                    proposedOutput > maxPower && error > 0;

            boolean pushingBelowMinimum =
                    proposedOutput < minPower && error < 0;

            if (!pushingAboveMaximum && !pushingBelowMinimum) {
                integral = proposedIntegral;
            }

            // Final motor power.
            double output = pOutput + integral;

            return clamp(output, minPower, maxPower);
        }

        public void reset() {
            integral = 0;
            lastUpdateNanos = 0;
        }

        public double getIntegral() {
            return integral;
        }
    }

    /*
     * Original positional PI controller.
     */
    public double[] pidPositional(
            DcMotor motor,
            double pgain,
            double pgain2,
            double igain,
            double setpoint,
            double pdutyMin,
            double pdutyMax,
            double idutyMin,
            double idutyMax,
            double iduty,
            double powerMin,
            double powerMax,
            double gain,
            double bottomStop,
            double topStop,
            float control,
            boolean isTelemetryShown
    ) {

        this.clampedsetpoint =
                clamp(setpoint + control * gain, bottomStop, topStop);

        double usedPgain = control > 0 ? pgain2 : pgain;

        this.pduty = clamp(
                usedPgain * (this.clampedsetpoint - motor.getCurrentPosition()),
                pdutyMin,
                pdutyMax
        );

        this.iduty = clamp(
                igain * (this.clampedsetpoint - motor.getCurrentPosition())
                        + iduty,
                idutyMin,
                idutyMax
        );

        this.power = clamp(
                this.pduty + this.iduty,
                powerMin,
                powerMax
        );

        if (setpoint <= bottomStop + 10
                && motor.getCurrentPosition() <= bottomStop + 10) {
            motor.setPower(0);
        }

        if (isTelemetryShown && telemetry != null) {
            telemetry.addData("Pduty", pduty);
            telemetry.addData("Iduty", iduty);
            telemetry.addData(
                    "Motor Encoder " + motor.getDeviceName(),
                    motor.getCurrentPosition()
            );
            telemetry.addData("Set point", setpoint);
            telemetry.addData("Clamped Set Point", clampedsetpoint);
        }

        return new double[]{
                this.power,
                this.iduty,
                this.clampedsetpoint
        };
    }

    /*
     * Legacy encoder PI method.
     * New flywheel code should use PiController instead,
     * because this method does not track elapsed time.
     */
    public static double[] pidRunWithEncoder(
            DcMotorEx motor,
            double pgain,
            double pgain2,
            double igain,
            double setpoint,
            double pdutyMin,
            double pdutyMax,
            double idutyMin,
            double idutyMax,
            double iduty,
            double powerMin,
            double powerMax,
            double gain,
            double minRPM,
            double maxRPM,
            float control,
            boolean isPollen
    ) {

        double clampedSetpoint = clamp(
                setpoint + control * gain,
                minRPM,
                maxRPM
        );

        double ticksPerRotation =
                motor.getMotorType().getTicksPerRev();

        double currentRPM = getRpmFromTicksPerSecond(
                Math.abs(motor.getVelocity()),
                ticksPerRotation
        );

        double usedPgain = control > 0 ? pgain2 : pgain;

        double error = clampedSetpoint - currentRPM;

        double pdutyOut = clamp(
                usedPgain * error,
                pdutyMin,
                pdutyMax
        );

        double idutyOut = clamp(
                iduty + (igain * error),
                idutyMin,
                idutyMax
        );

        double powerOut = clamp(
                pdutyOut + idutyOut,
                powerMin,
                powerMax
        );

        return new double[]{
                powerOut,
                idutyOut,
                clampedSetpoint,
                pdutyOut
        };
    }

    public static double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }

    private static double getRpmFromTicksPerSecond(
            double ticksPerSecond,
            double ticksPerRotation
    ) {
        if (ticksPerRotation <= 0) {
            return ticksPerSecond;
        }

        return (ticksPerSecond * 60.0) / ticksPerRotation;
    }

    public double getRpmFromTicksPerSecond(double ticksPerSecond) {
        return getRpmFromTicksPerSecond(
                ticksPerSecond,
                ticksPerRotation
        );
    }
}
