package org.firstinspires.ftc.teamcode.subsystems.flywheel;

import org.firstinspires.ftc.teamcode.lib.math.InterpolatingDouble;
import org.firstinspires.ftc.teamcode.lib.math.InterpolatingTreeMap;

public class Constant   {
    public static class ShootingParams {
        // 10 Aralık: flywheel kV düzeltmesi sonrası, eski atışlarla AYNI gerçek hız için yükseltildi
        // (eski 1680 -> 1740, eski 1780 -> 1845). Yakın atış sonra +30 -> 1770. Eski değerlerde flywheel hedefin ~60 RPM üstünde dönüyordu.
        public static double[][] kRPMValues = {
                {7.6, 1780},   // 17 Ara: -20 (TeleOp). 16 Ara: -40 (toplar hâlâ uzağa gidiyordu). Önce 1820
                {3.5, 1900},
                {0.0, 1780},  // 17 Ara: -20 (1780 idi)
                {-3.5, 1900},  // 17 Ara: -20 (1880 idi). 16 Ara: -40 (1920 idi). ~175 cm
                {-8.5, 1950}   // 17 Ara: -20 (1977 idi). 16 Ara: -40 (2017 idi). 175 cm sonrası aynı eğim (~27.8 RPM/derece). ~190 cm
        };

        public static InterpolatingTreeMap<InterpolatingDouble, InterpolatingDouble> kRPMMap = new InterpolatingTreeMap<>();

        static {
            for (double[] pair : kRPMValues) {
                kRPMMap.put(new InterpolatingDouble(pair[0]), new InterpolatingDouble(pair[1]));
            }
         }
    }
}
