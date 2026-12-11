package org.firstinspires.ftc.teamcode.subsystems.flywheel;

import org.firstinspires.ftc.teamcode.lib.math.InterpolatingDouble;
import org.firstinspires.ftc.teamcode.lib.math.InterpolatingTreeMap;

public class Constant   {
    public static class ShootingParams {
        // 10 Aralık: flywheel kV düzeltmesi sonrası, eski atışlarla AYNI gerçek hız için yükseltildi
        // (eski 1680 -> 1740, eski 1780 -> 1845). Yakın atış sonra +30 -> 1770. Eski değerlerde flywheel hedefin ~60 RPM üstünde dönüyordu.
        public static double[][] kRPMValues = {
                {7.6, 1770},
                {-0.9, 1770},
                {-4.5, 1845}
        };

        public static InterpolatingTreeMap<InterpolatingDouble, InterpolatingDouble> kRPMMap = new InterpolatingTreeMap<>();

        static {
            for (double[] pair : kRPMValues) {
                kRPMMap.put(new InterpolatingDouble(pair[0]), new InterpolatingDouble(pair[1]));
            }
         }
    }
}
