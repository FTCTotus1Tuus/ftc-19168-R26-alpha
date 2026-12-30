package org.firstinspires.ftc.teamcode.v1.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.v1.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.v1.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.v1.services.MotorHelper;

public class IntakeSubsystem {
    private final RobotHardware hardware;

    public IntakeSubsystem(HardwareMap hardwareMap, RobotHardware hardware) {
        this.hardware = hardware;
    };
    public void initialize(){


    };

    public void speed(double targetRPM) {
        DcMotorEx frontIntakeMotor = hardware.getFrontIntakeMotor();
        //DcMotorEx rearIntakeMotor = hardware.getRearIntakeMotor();

        if (frontIntakeMotor != null) {
            if (frontIntakeMotor.getPower() >= 0) {
                IntakeConfig.intakePidOutput = new double[]{0, 0, 0, 0};
            }

            IntakeConfig.intakePidOutput = MotorHelper.pidRunWithEncoder(
                    frontIntakeMotor,
                    IntakeConfig.INTAKE_PGAIN,
                    IntakeConfig.INTAKE_PGAIN2,
                    IntakeConfig.INTAKE_IGAIN,
                    targetRPM, //AI wanted it called targetRPM instead of power
                    IntakeConfig.INTAKE_PDUTY_MIN,
                    IntakeConfig.INTAKE_PDUTY_MAX,
                    IntakeConfig.INTAKE_IDUTY_MIN,
                    IntakeConfig.INTAKE_IDUTY_MAX,
                    IntakeConfig.intakePidOutput[1],
                    IntakeConfig.INTAKE_POWER_MIN,
                    IntakeConfig.INTAKE_POWER_MAX,
                    IntakeConfig.INTAKE_GAIN,
                    IntakeConfig.INTAKE_MIN_RPM,
                    IntakeConfig.INTAKE_MAX_RPM,
                    0,
                    false
            );
            double intakePower = -IntakeConfig.intakePidOutput[0];
            frontIntakeMotor.setPower(intakePower);
            /*
            if (rearIntakeMotor != null) {
                rearIntakeMotor.setPower(intakePower);
            }
            */
        }
    };

    public void reverse() {
        DcMotorEx frontIntakeMotor = hardware.getFrontIntakeMotor();
        //DcMotorEx rearIntakeMotor = hardware.getRearIntakeMotor();

        if (frontIntakeMotor != null) {
            IntakeConfig.intakePidOutput = new double[]{0, 0, 0, 0};
            double reversePower = Math.abs(IntakeConfig.INTAKE_POWER);
            frontIntakeMotor.setPower(reversePower);
            /*
            if (rearIntakeMotor != null) {
                rearIntakeMotor.setPower(reversePower);
            }
            */
        }
    };

    public void stop(){
        DcMotorEx intakeMotor = hardware.getFrontIntakeMotor();
        //DcMotorEx rearIntakeMotor = hardware.getRearIntakeMotor();

        if (intakeMotor != null) {
            intakeMotor.setPower(0);
        }
        /*
        if (rearIntakeMotor != null) {
            rearIntakeMotor.setPower(0);
        }
        */
    };

    public void start(){
        speed(IntakeConfig.TARGET_INTAKE_RPM_NORMAL);
    };

    public void scoopServoPos(double targetPos) {
        if (hardware.getFlowerIntakeServo() != null) {
            hardware.getFlowerIntakeServo().setPosition(targetPos);
        }
    }

    public double getIntakeRpm() {
        DcMotorEx intakeMotor = hardware.getFrontIntakeMotor();
        if (intakeMotor == null) {
            return 0.0;
        }

        double ticksPerSecond = intakeMotor.getVelocity();
        double ticksPerRev = intakeMotor.getMotorType().getTicksPerRev();
        if (ticksPerRev <= 0.0) {
            return 0.0;
        }

        return ticksPerSecond * 60.0 / ticksPerRev;
    }
}
