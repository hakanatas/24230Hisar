package org.firstinspires.ftc.teamcode.lib;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.Superstructure;

/**
 * TeleOp'ta 2. oyuncu kolu ile atış ayarları:
 *
 *   D-pad YUKARI / AŞAĞI : fırlatıcı RPM'i  +/- RPM_ADIM  (Superstructure.RPM_OFFSET, tablodaki hıza eklenir)
 *   R1 / L1              : feeder gücü     +/- ADIM      (Superstructure.FEED_FEEDER_POWER)
 *   D-pad SAĞ / SOL      : atışta intake gücü +/- ADIM (Superstructure.FEED_INTAKE_POWER; sağ = artır)
 *
 * Her basış bir adım değiştirir (basılı tutmak tekrar etmez).
 * Robot / OpMode yeniden başlayınca koddaki değere döner: iyi değeri bulunca koda yaz.
 */
public class BeslemeAyar {
    public static double ADIM = 0.05;
    /** D-pad'e her basışta RPM ne kadar değişsin. */
    public static double RPM_ADIM = 20.0;
    /** RPM farkı bu sınırı geçmesin (+/-). */
    public static double RPM_OFFSET_SINIR = 300.0;

    private static boolean sonYukari, sonAsagi, sonSag, sonSol, sonR1, sonL1;

    public static void update(Gamepad g) {
        if (g.dpad_up && !sonYukari)   Superstructure.RPM_OFFSET = rpmSinirla(Superstructure.RPM_OFFSET + RPM_ADIM);
        if (g.dpad_down && !sonAsagi)  Superstructure.RPM_OFFSET = rpmSinirla(Superstructure.RPM_OFFSET - RPM_ADIM);
        if (g.right_bumper && !sonR1)  Superstructure.FEED_FEEDER_POWER = sinirla(Superstructure.FEED_FEEDER_POWER + ADIM);
        if (g.left_bumper && !sonL1)   Superstructure.FEED_FEEDER_POWER = sinirla(Superstructure.FEED_FEEDER_POWER - ADIM);
        if (g.dpad_right && !sonSag)   Superstructure.FEED_INTAKE_POWER = sinirla(Superstructure.FEED_INTAKE_POWER + ADIM);
        if (g.dpad_left && !sonSol)    Superstructure.FEED_INTAKE_POWER = sinirla(Superstructure.FEED_INTAKE_POWER - ADIM);

        sonYukari = g.dpad_up;
        sonAsagi = g.dpad_down;
        sonSag = g.dpad_right;
        sonSol = g.dpad_left;
        sonR1 = g.right_bumper;
        sonL1 = g.left_bumper;
    }

    /** Ekranda göstermek için: "RPM +40 / feeder 0.50 / intake 1.00" */
    public static String ozet() {
        return String.format("RPM %+.0f / feeder %.2f / intake %.2f",
                Superstructure.RPM_OFFSET, Superstructure.FEED_FEEDER_POWER, Superstructure.feedIntakePower());
    }

    private static double sinirla(double v) {
        // 0.05 adımlara yuvarla (kayan nokta birikmesin), 0..1 arasında tut
        v = Math.round(v * 100.0) / 100.0;
        return Math.max(0.0, Math.min(1.0, v));
    }

    private static double rpmSinirla(double v) {
        return Math.max(-RPM_OFFSET_SINIR, Math.min(RPM_OFFSET_SINIR, v));
    }
}
