package org.firstinspires.ftc.teamcode.subs;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.Iterator;

public class ShooterSubsystem extends SubsystemBase {

    public static final String FLYWHEEL_NAME = "flywheel";
    public static final double TICKS_PER_REV = FlywheelPIDF.TICKS_PER_REV;

    private final DcMotor feeder;
    private final DcMotorEx flywheel;
    private final VoltageSensor battery;
    private final FlywheelPIDF pidf = new FlywheelPIDF();

    private boolean feederOn = false;
    private boolean flywheelOn = false;
    private boolean externalFlywheelControl = false;
    private double targetRpm = 3800.0; // <-- Viteza implicită (ca în TeleOp)

    private double lastFlywheelPower = Double.NaN;
    private double lastFeederPower = Double.NaN;
    private double lastBatteryVoltage = FlywheelPIDF.NOMINAL_VOLTAGE;
    private long lastVoltageNs = 0;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        feeder = hardwareMap.get(DcMotor.class, "feeder");
        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);

        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        battery = sensors.hasNext() ? sensors.next() : null;
        if (battery != null) {
            lastBatteryVoltage = battery.getVoltage();
            lastVoltageNs = System.nanoTime();
        }
    }

    /**
     * When true, periodic() leaves the flywheel motor untouched (used by FlywheelTuner,
     * which drives the motor with its own standalone PIDF loop).
     */
    public void setExternalFlywheelControl(boolean external) {
        this.externalFlywheelControl = external;
    }

    public void resetPidf() {
        pidf.reset();
    }

    public void setTargetRpm(double rpm) {
        this.targetRpm = rpm;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public void toggleFeeder() {
        setFeeder(!feederOn);
    }

    public boolean isFeederOn() {
        return feederOn;
    }

    public void toggleflywheel() {
        setFlywheel(!flywheelOn);
    }

    public void setFlywheel(boolean on) {
        if (on && !this.flywheelOn) {
            pidf.reset();
        }
        this.flywheelOn = on;
        if (!on && !externalFlywheelControl) {
            setFlywheelPowerCached(0.0);
        }
    }

    public boolean isFlywheelOn() {
        return flywheelOn;
    }

    public void setFeeder(boolean on) {
        feederOn = on;
        setFeederPowerCached(on ? 1.0 : 0.0);
    }

    public void setFeederPower(double power) {
        feederOn = power != 0.0;
        setFeederPowerCached(power);
    }

    public double getActualRpm() {
        return FlywheelPIDF.ticksPerSecToRpm(flywheel.getVelocity());
    }

    public double getFlywheelPower() {
        return Double.isNaN(lastFlywheelPower) ? 0.0 : lastFlywheelPower;
    }

    public double getBatteryVoltage() {
        return lastBatteryVoltage;
    }

    public void updateFlywheelRpm(double targetRpm) {
        this.targetRpm = targetRpm;
        if (externalFlywheelControl) return;

        long now = System.nanoTime();
        if (battery != null && now - lastVoltageNs > 250_000_000L) {
            lastBatteryVoltage = battery.getVoltage();
            lastVoltageNs = now;
        }

        double power = pidf.update(flywheelOn, targetRpm, getActualRpm(), lastBatteryVoltage);
        setFlywheelPowerCached(power);
    }

    public void stopAll() {
        setFeeder(false);
        setFlywheel(false);
    }

    private void setFlywheelPowerCached(double power) {
        if (power != lastFlywheelPower) {
            flywheel.setPower(power);
            lastFlywheelPower = power;
        }
    }

    private void setFeederPowerCached(double power) {
        if (power != lastFeederPower) {
            feeder.setPower(power);
            lastFeederPower = power;
        }
    }

    @Override
    public void periodic() {
        if (externalFlywheelControl) return;
        updateFlywheelRpm(targetRpm);
    }
}