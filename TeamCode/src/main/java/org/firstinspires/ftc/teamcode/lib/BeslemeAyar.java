package org.firstinspires.ftc.teamcode.lib;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.Superstructure;

/**
 * Seri atış sırasındaki feeder / intake gücünü 2. oyuncu kolunun D-pad'i ile ayarlar.
 *
 *   D-pad YUKARI / AŞAĞI : feeder gücü  +/- ADIM  (Superstructure.FEED_FEEDER_POWER)
 *   D-pad SAĞ / SOL      : intake gücü  +/- ADIM  (Superstructure.FEED_INTAKE_POWER)
 *
 * Her basış bir adım değiştirir (basılı tutmak tekrar etmez). Değerler 0..1 arasında kalır.
 * Robot / OpMode yeniden başlayınca koddaki değere döner: iyi kombinasyonu bulunca koda yaz.
 */
public class BeslemeAyar {
    public static double ADIM = 0.05;

    private static boolean sonYukari, sonAsagi, sonSag, sonSol;

    public static void update(Gamepad g) {
        if (g.dpad_up && !sonYukari)   Superstructure.FEED_FEEDER_POWER = sinirla(Superstructure.FEED_FEEDER_POWER + ADIM);
        if (g.dpad_down && !sonAsagi)  Superstructure.FEED_FEEDER_POWER = sinirla(Superstructure.FEED_FEEDER_POWER - ADIM);
        if (g.dpad_right && !sonSag)   Superstructure.FEED_INTAKE_POWER = sinirla(Superstructure.FEED_INTAKE_POWER + ADIM);
        if (g.dpad_left && !sonSol)    Superstructure.FEED_INTAKE_POWER = sinirla(Superstructure.FEED_INTAKE_POWER - ADIM);

        sonYukari = g.dpad_up;
        sonAsagi = g.dpad_down;
        sonSag = g.dpad_right;
        sonSol = g.dpad_left;
    }

    /** Ekranda göstermek için: "feeder 0.80 / intake 0.40" */
    public static String ozet() {
        return String.format("feeder %.2f / intake %.2f",
                Superstructure.FEED_FEEDER_POWER, Superstructure.FEED_INTAKE_POWER);
    }

    private static double sinirla(double v) {
        // 0.05 adımlara yuvarla (kayan nokta birikmesin), 0..1 arasında tut
        v = Math.round(v * 100.0) / 100.0;
        return Math.max(0.0, Math.min(1.0, v));
    }
}
