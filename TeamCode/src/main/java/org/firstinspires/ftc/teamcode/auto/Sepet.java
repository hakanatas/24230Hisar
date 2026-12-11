package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;

/*
 * SEPETİN SAHADAKİ NOKTASI (Pedro koordinatları, inç)
 *
 * Otonomda robot Limelight'a bakmaz; bulunduğu (x, y)'den bu noktaya olan açıyı hesaplayıp oraya döner:
 *     açı = atan2(sepetY - y, sepetX - x)
 *
 * Değerler SepetKalibrasyon TeleOp'u ile bulunur (ekranda hazır satır çıkar), buraya yazılır.
 * Kalibre edilmemişse (NaN) sepeteDon robotu döndürmez, ekrana uyarı yazar.
 */
@Configurable
public final class Sepet {

    public static double RED_X = Double.NaN;
    public static double RED_Y = Double.NaN;

    public static double BLUE_X = Double.NaN;
    public static double BLUE_Y = Double.NaN;

    /** Toplar hep sağa gidiyorsa +, sola gidiyorsa - (derece). Kalibrasyondan sonra ince ayar için. */
    public static double AIM_OFFSET_DEG = 0.0;

    private Sepet() {}

    public static boolean kalibreMi(boolean kirmizi) {
        return kirmizi ? !Double.isNaN(RED_X) && !Double.isNaN(RED_Y)
                       : !Double.isNaN(BLUE_X) && !Double.isNaN(BLUE_Y);
    }

    /** Robot (x, y)'deyken sepete bakmak için gereken Pedro açısı (radyan). Kalibre değilse NaN. */
    public static double aciRad(double x, double y, boolean kirmizi) {
        if (!kalibreMi(kirmizi)) return Double.NaN;
        double gx = kirmizi ? RED_X : BLUE_X;
        double gy = kirmizi ? RED_Y : BLUE_Y;
        return Math.atan2(gy - y, gx - x) - Math.toRadians(AIM_OFFSET_DEG);
    }

    /**
     * Path'in bitiş açısı için (derece): robot atış noktasına sepete bakarak varsın.
     * Kalibre değilse yedekDeg döner.
     */
    public static double aciDeg(double x, double y, boolean kirmizi, double yedekDeg) {
        double a = aciRad(x, y, kirmizi);
        return Double.isNaN(a) ? yedekDeg : Math.toDegrees(a);
    }
}
