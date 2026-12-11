package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/*
 * LIMELIGHT NİŞAN KAYDI
 *
 * Otonomda limelightNisanAl(...) her çalıştığında robotun Limelight ile hangi açıya döndüğünü buraya yazar:
 *   - Driver Station ekranında (otonom bitince de görünür kalır)
 *   - Dosyaya: /sdcard/FIRST/limelight_nisan_log.csv  (her otonom alt alta eklenir)
 *   - Logcat'e: "NISAN" etiketiyle
 *
 * Her satırda hazır kod da var:  headingeDon(follower, 37.4),  // Atis 1
 * Bunu limelightNisanAl(...) satırının yerine yapıştırınca otonom artık Limelight'a hiç bakmaz.
 */
public final class NisanLog {

    public static final String FILE_NAME = "limelight_nisan_log.csv";

    private static final ElapsedTime autoTimer = new ElapsedTime();
    private static final List<String> lines = new ArrayList<>();

    private NisanLog() {}

    /** waitForStart()'tan hemen sonra çağır: zamanlar otonom başından itibaren sayılır. */
    public static void start(String opModeName) {
        autoTimer.reset();
        lines.clear();
        String date = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date());
        append("# " + date + "  " + opModeName);
        append("ad,zaman_s,x,y,donmeden_once_deg,donulen_aci_deg,donus_deg,tx_deg,taglar,sonuc,hazir_kod");
    }

    public static double seconds() {
        return autoTimer.seconds();
    }

    static void record(String ad, double x, double y, double beforeDeg, double afterDeg,
                       double txDeg, String tags, String sonuc) {
        double turned = normalizeDeg(afterDeg - beforeDeg);
        String code = String.format(Locale.US, "headingeDon(follower, %.1f),  // %s", afterDeg, ad);
        String line = String.format(Locale.US, "%s,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%s,%s,\"%s\"",
                ad, seconds(), x, y, beforeDeg, afterDeg, turned, txDeg,
                tags.replace(',', ' '), sonuc, code);
        lines.add(String.format(Locale.US, "%s  t=%.1fs  %.1f° -> %.1f° (%+.1f°)  %s",
                ad, seconds(), beforeDeg, afterDeg, turned, sonuc));
        lines.add("   " + code);
        append(line);
    }

    /** Ekrana ve dosyaya serbest bir satır yaz. */
    public static void note(String text) {
        String t = String.format(Locale.US, "t=%.1fs  %s", seconds(), text);
        lines.add(t);
        append("# " + t);
    }

    /** Sadece dosyaya + logcat'e yaz (ekrana değil). */
    public static void fileOnly(String text) {
        append(text);
    }

    /** Döngüde her telemetry.update()'ten önce çağır. */
    public static void show(Telemetry telemetry) {
        if (lines.isEmpty()) return;
        telemetry.addLine("--- Limelight nişan kaydı ---");
        for (String l : lines) telemetry.addLine(l);
    }

    private static void append(String line) {
        RobotLog.ii("NISAN", line);
        File file = new File(AppUtil.FIRST_FOLDER, FILE_NAME);
        try (FileWriter w = new FileWriter(file, true)) {
            w.write(line);
            w.write("\n");
        } catch (IOException e) {
            RobotLog.ee("NISAN", "Dosyaya yazılamadı: " + e.getMessage());
        }
    }

    static double normalizeDeg(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }
}
