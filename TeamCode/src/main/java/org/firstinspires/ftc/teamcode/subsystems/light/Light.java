package org.firstinspires.ftc.teamcode.subsystems.light;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.wrappers.WSubsystem;

public class Light extends WSubsystem {

    /** goBILDA chart değerleri (SDK varsayılan 600–2400 µs aralığına göre). */
    public enum Color {
        OFF(0.0),
        RED(0.277),
        ORANGE(0.333),
        YELLOW(0.388),
        SAGE(0.444),
        GREEN(0.500),
        AZURE(0.555),
        BLUE(0.611),
        INDIGO(0.666),
        VIOLET(0.722),
        WHITE(1.0);

        public final double pos;
        Color(double pos) { this.pos = pos; }
    }

    private Servo light;
    private final ElapsedTime blinkTimer = new ElapsedTime();

    private Color color = Color.OFF;
    private double blinkHz = 0.0;          // 0 = sabit yanar
    private double lastPos = Double.NaN;

    @Override
    public void init(HardwareMap hardwareMap) {
        light = hardwareMap.get(Servo.class, "indicatorLight");
    }

    /** Sabit renk. */
    public void setColor(Color c) {
        color = c;
        blinkHz = 0.0;
    }

    /** Yanıp sönen renk (ör. 2 Hz). */
    public void blink(Color c, double hz) {
        if (c != color || hz != blinkHz) blinkTimer.reset();
        color = c;
        blinkHz = hz;
    }

    public void off() { setColor(Color.OFF); }

    public Color getColor() { return color; }

    @Override public void read() { }
    @Override public void periodic() { }

    @Override
    public void write() {
        double pos = color.pos;
        if (blinkHz > 0) {
            double period = 1.0 / blinkHz;
            boolean on = (blinkTimer.seconds() % period) < period / 2.0;
            pos = on ? color.pos : Color.OFF.pos;
        }
        if (pos != lastPos) {
            light.setPosition(pos);
            lastPos = pos;
        }
    }

    @Override
    public void reset() {
        off();
        lastPos = Double.NaN;
    }
}