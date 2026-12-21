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

        /*
         * MESAFE -> RPM (vision odometry). {robot merkezinden sepete mesafe (inç), RPM}
         * Limelight ty'si ışıktan dolayı oynayınca bile mesafe Pinpoint + vision odometry konumundan gelir, kararlı kalır.
         * Doldurmak için: TeleOp'ta manualMode (X'e 2 sn bas), Panels'ten Superstructure.RPM'i ayarla,
         * her mesafede isabet eden RPM'i Panels'teki "Mesafe->RPM satırı"ndan buraya kopyala.
         * En az 2 satır olmalı; boşken ty tablosu kullanılır.
         */
        public static double[][] kRPMByDistanceValues = {
                // {40.0, 1700},
                // {80.0, 1800},
        };

        public static InterpolatingTreeMap<InterpolatingDouble, InterpolatingDouble> kRPMByDistanceMap = new InterpolatingTreeMap<>();

        static {
            for (double[] pair : kRPMByDistanceValues) {
                kRPMByDistanceMap.put(new InterpolatingDouble(pair[0]), new InterpolatingDouble(pair[1]));
            }
        }

        public static boolean mesafeTablosuVar() {
            return kRPMByDistanceValues.length >= 2;
        }
    }
}
