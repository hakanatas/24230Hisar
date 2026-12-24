package org.firstinspires.ftc.teamcode.wrappers;

import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Velocity-focused actuator group wrapper.
 * PID + Feedforward (kS + kV*v + kA*a), volt cinsinden hesaplanır ve
 * batarya voltajına bölünerek güce çevrilir (tek seferlik kompanzasyon).
 *
 * Döngü sırası: read() -> periodic() -> write()
 */
public class WVelocityGroup {

    public enum FeedforwardMode {
        NONE,
        SIMPLE,     // kS + kV*v + kA*a
        CONSTANT    // sabit feedforward (volt)
    }

    private final Map<String, HardwareDevice> devices = new LinkedHashMap<>();
    private PIDController controller;
    private DoubleSupplier voltageSupplier = () -> 12.0;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private Supplier<Object> topic; // opsiyonel harici hız kaynağı

    // state
    private double velocity = 0.0;
    private double velocityScaled = 0.0;
    private double targetVelocity = 0.0;
    private double power = 0.0;
    private double lastPower = 0.0;
    private boolean enabled = true;
    private boolean floating = false;

    // feedforward
    private FeedforwardMode ffMode = FeedforwardMode.NONE;
    private double kS = 0.0;
    private double kV = 0.0;
    private double kA = 0.0;
    private double constantFF = 0.0;

    // scaling: ticks/s -> MOTOR RPM (28 CPR). Kayış/dişli oranı setVelocityScaling ile verilir (Flywheel.ORAN)
    private double velocityScaling = (1.0 / 28.0) * 60.0;

    // accel
    private double prevVelScaled = 0.0;
    private double acceleration = 0.0;
    private double lastTime = Double.NaN;

    // smoothing / clamping
    private double maxPowerChangePerSec = Double.POSITIVE_INFINITY;
    private double maxPower = 1.0;
    // bang-bang takviye: > 0 ise hız hedefin bu kadar altındayken tam güç verilir
    private double boostBelow = 0.0;
    private boolean boosting = false;
    // 16 Ara: takviye sırasında verilecek güç (1.0 = tam güç). Düşük değer = daha az hedef aşımı
    private double boostPower = 1.0;

    // voltage: != 0 ise sabit değer, 0 ise voltageSupplier kullanılır
    private double voltage = 12.0;
    private double cachedBatteryVoltage = 12.0;
    private double voltageReadIntervalSec = 0.25;

    public WVelocityGroup(HardwareDevice... devices) {
        this(null, devices);
    }

    public WVelocityGroup(Supplier<Object> topic, HardwareDevice... devices) {
        this.topic = topic;
        int i = 0;
        for (HardwareDevice device : devices) {
            this.devices.put(device.getDeviceName() + " " + i++, device);
        }
        timer.reset();
        voltageTimer.reset();
    }

    // --------------------
    // READ (loop başında bir kez)
    // --------------------
    public void read() {
        readVelocity();
        updateBatteryVoltage(false);
    }

    private void readVelocity() {
        if (topic != null) {
            Object v = topic.get();
            if (v instanceof Double) velocity = (Double) v;
            else if (v instanceof Integer) velocity = ((Integer) v).doubleValue();
            velocityScaled = velocity * velocityScaling;
            return;
        }

        for (HardwareDevice device : devices.values()) {
            if (device instanceof WEncoder) {
                velocity = ((WEncoder) device).getRawVelocity();
                velocityScaled = velocity * velocityScaling;
                return;
            }
        }

        velocity = 0.0;
        velocityScaled = 0.0;
    }

    private void updateBatteryVoltage(boolean force) {
        if (voltage != 0) {
            cachedBatteryVoltage = voltage;
            return;
        }
        if (force || voltageTimer.seconds() >= voltageReadIntervalSec) {
            double v = voltageSupplier.getAsDouble();
            if (v > 1.0) cachedBatteryVoltage = v; // saçma okumaları yok say
            voltageTimer.reset();
        }
    }

    // --------------------
    // PERIODIC (read() sonrası)
    // --------------------
    public void periodic() {
        double now = timer.seconds();
        if (Double.isNaN(lastTime)) lastTime = now;
        double dt = Math.max(1e-6, now - lastTime);

        acceleration = (velocityScaled - prevVelScaled) / dt;

        double desiredPower;

        if (targetVelocity == 0.0 || !enabled) {
            // Hedef 0: aktif frenleme yok, kS uygulanmaz, PID durumu temizlenir
            desiredPower = 0.0;
            if (controller != null) controller.reset();
        } else {
            double pidOutput = (controller != null)
                    ? controller.calculate(velocityScaled, targetVelocity)
                    : 0.0;

            double ff;
            switch (ffMode) {
                case SIMPLE:
                    ff = kS * Math.signum(targetVelocity)
                            + kV * targetVelocity
                            + kA * acceleration;
                    break;
                case CONSTANT:
                    ff = constantFF;
                    break;
                default:
                    ff = 0.0;
            }

            double volts = ff + pidOutput;
            desiredPower = volts / Math.max(0.0001, cachedBatteryVoltage);
        }

        // Toparlanma takviyesi (bang-bang): hız hedefin boostBelow kadar altındaysa tam güç
        boosting = boostBelow > 0 && enabled && targetVelocity > 0.0
                && (targetVelocity - velocityScaled) > boostBelow;
        if (boosting) desiredPower = Math.max(desiredPower, boostPower);

        desiredPower = Math.max(-1.0, Math.min(1.0, desiredPower));

        // Rate limit
        if (!Double.isInfinite(maxPowerChangePerSec)) {
            double maxDelta = maxPowerChangePerSec * dt;
            double delta = desiredPower - lastPower;
            if (Math.abs(delta) > maxDelta) {
                desiredPower = lastPower + Math.signum(delta) * maxDelta;
            }
        }

        this.power = desiredPower;
        this.lastPower = desiredPower;

        prevVelScaled = velocityScaled;
        lastTime = now;
    }

    // --------------------
    // WRITE (voltaj kompanzasyonu periodic'te yapıldı, burada tekrar yok)
    // --------------------
    public void write() {
        double out = (!floating && enabled) ? power * maxPower : 0.0;
        for (HardwareDevice device : devices.values()) {
            if (device instanceof DcMotor) {
                ((DcMotor) device).setPower(out);
            }
        }
    }

    // --------------------
    // CONFIGURATION API
    // --------------------
    public WVelocityGroup setPID(double p, double i, double d) {
        if (controller == null) controller = new PIDController(p, i, d);
        else controller.setPID(p, i, d);
        return this;
    }

    public WVelocityGroup setPIDController(PIDController controller) {
        this.controller = controller;
        return this;
    }

    public WVelocityGroup setFeedforwardSimple(double kS, double kV, double kA) {
        this.ffMode = FeedforwardMode.SIMPLE;
        this.kS = kS;
        this.kV = kV;
        this.kA = kA;
        return this;
    }

    public WVelocityGroup setFeedforwardConstant(double constantVolts) {
        this.ffMode = FeedforwardMode.CONSTANT;
        this.constantFF = constantVolts;
        return this;
    }

    public WVelocityGroup setFeedforwardNone() {
        this.ffMode = FeedforwardMode.NONE;
        return this;
    }

    public WVelocityGroup setVelocityScaling(double scaling) {
        this.velocityScaling = scaling;
        return this;
    }

    public WVelocityGroup setTargetVelocity(double targetVelocity) {
        this.targetVelocity = targetVelocity;
        return this;
    }

    public WVelocityGroup setVoltageSupplier(DoubleSupplier supplier) {
        this.voltageSupplier = supplier;
        updateBatteryVoltage(true);
        return this;
    }

    /** != 0: sabit voltaj kullan. 0: voltageSupplier'dan gerçek voltajı oku. */
    public WVelocityGroup setVoltage(double voltage) {
        this.voltage = voltage;
        updateBatteryVoltage(true);
        return this;
    }

    public WVelocityGroup setVoltageReadInterval(double seconds) {
        this.voltageReadIntervalSec = seconds;
        return this;
    }

    public WVelocityGroup setEnabled(boolean enabled) {
        this.enabled = enabled;
        return this;
    }

    public WVelocityGroup setFloat(boolean f) {
        this.floating = f;
        return this;
    }

    /** > 0: hız hedefin bu kadar altına düşünce tam güç (bang-bang takviye). 0: kapalı. */
    public WVelocityGroup setBoostBelow(double velocity) {
        this.boostBelow = velocity;
        return this;
    }

    /** Takviye sırasındaki güç (0..1). 1.0 = tam güç. */
    public WVelocityGroup setBoostPower(double p) {
        this.boostPower = p;
        return this;
    }

    public boolean isBoosting() { return boosting; }

    public WVelocityGroup setMaxPower(double max) {
        this.maxPower = max;
        return this;
    }

    public WVelocityGroup setMaxPowerChangePerSec(double maxChange) {
        this.maxPowerChangePerSec = maxChange;
        return this;
    }

    // --------------------
    // GETTERS
    // --------------------
    public double getVelocity() { return velocityScaled; }
    public double getRawVelocity() { return velocity; }
    public double getTargetVelocity() { return targetVelocity; }
    public double getPower() { return power; }
    public double getAcceleration() { return acceleration; }
    public double getBatteryVoltage() { return cachedBatteryVoltage; }
    public List<HardwareDevice> getDevices() { return new ArrayList<>(devices.values()); }
    public HardwareDevice getDevice(String name) { return devices.get(name); }
}