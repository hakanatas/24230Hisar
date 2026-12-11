package org.firstinspires.ftc.teamcode.subsystems.gate;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.wrappers.WSubsystem;

public class Gate extends WSubsystem {
    public static double CLOSED_POS = 0.5175; // 1535 µs
    public static double OPEN_POS   = 0.3000; // 1100 µs
    public static double CLOSED_DEG   = 185.0;
    public static double OPEN_DEG     = 110.0;
    public static double TOLERANS_DEG      = 8.0;
    private ServoImplEx gateServo;
    private AnalogInput gateEncoder;
    private double targetPos = CLOSED_POS;
    private double lastPos = Double.NaN;
    private double encoderDeg = 0.0;

    @Override
    public void init(HardwareMap hardwareMap) {
        gateServo = hardwareMap.get(ServoImplEx.class, "gateServo");
        gateServo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        gateEncoder = hardwareMap.get(AnalogInput.class, "gateEncoder");
    }

    @Override
    public void read() {
        encoderDeg = gateEncoder.getVoltage() / 3.3 * 360.0;
    }

    public double getEncoderDeg() { return encoderDeg; }

    private static double angleDiff(double a, double b) {
        double d = a - b;
        while (d > 180)  d -= 360;
        while (d < -180) d += 360;
        return d;
    }

    public boolean isOpen()   { return Math.abs(angleDiff(encoderDeg, OPEN_DEG))   <= TOLERANS_DEG; }

    public void open()  { targetPos = OPEN_POS; }

    public void close() { targetPos = CLOSED_POS; }

    @Override public void periodic() { }

    @Override
    public void write() {
        if (targetPos != lastPos) {
            gateServo.setPosition(targetPos);
            lastPos = targetPos;
        }
    }

    @Override
    public void reset() {
        targetPos = CLOSED_POS;
        lastPos = Double.NaN;
    }
}