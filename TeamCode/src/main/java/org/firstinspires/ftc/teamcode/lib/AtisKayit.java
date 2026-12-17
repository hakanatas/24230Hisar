package org.firstinspires.ftc.teamcode.lib;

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
 * 16 Ara: LİMELİGHT'LI ATIŞ KAYDI (OtonomTemel için)
 *
 * Limelight'lı otonomda (atisYap) her atış başladığı anda robotun gerçek konumu, açısı ve
 * RPM tablosundan seçilen hız kaydedilir. Bu değerler Limelight'sız otonoma (konumaGit + topFirlat)
 * aktarılır; böylece ters ışıkta da robot aynı yerden, aynı açıyla, aynı hızla atar.
 *
 * Kayıt nereye gider:
 *   - Driver Station ekranına (otonom boyunca)
 *   - Dosyaya: /sdcard/FIRST/atis_kayit.txt  (her çalıştırma alt alta eklenir)
 *   - Logcat'e: "ATIS_KAYIT" etiketiyle
 * Sonradan görmek için: TeleOp listesinde "Atis Kayit Goster".
 *
 * Her satırda hazır kod var:  konumaGit(40.1, 18.3, 57.4); topFirlat(1795, 1.5);
 */
public final class AtisKayit {

    public static final String DOSYA_ADI = "atis_kayit.txt";
    /** Her çalıştırmanın ilk satırı bununla başlar (Atis Kayit Goster bunu arar). */
    public static final String BASLIK = "=== ";

    private static final List<String> ekran = new ArrayList<>();
    private static String otonomAdi = "";
    private static boolean baslikYazildi = false;

    private AtisKayit() {}

    /** Otonom başlarken çağrılır: önceki çalıştırmanın ekran satırlarını siler. */
    static void basla(String ad) {
        otonomAdi = ad;
        ekran.clear();
        baslikYazildi = false;
    }

    /**
     * Bir Limelight'lı atışı kaydet.
     * @param kilitli false ise Limelight kilitlenemedi, yedek (sabit) hızla atıldı: bu kayıt kullanılmamalı.
     */
    static void kaydet(double x, double y, double aciDeg, double rpm, boolean kilitli,
                       double tx, double ty, double mesafeCm, double atisSuresiSn) {
        if (!baslikYazildi) {
            String tarih = new SimpleDateFormat("dd.MM HH:mm:ss", Locale.US).format(new Date());
            dosyayaYaz(BASLIK + otonomAdi + "  " + tarih);
            baslikYazildi = true;
        }
        int no = ekran.size() + 1;
        String kod = String.format(Locale.US, "konumaGit(%.1f, %.1f, %.1f); topFirlat(%.0f, %.1f);",
                x, y, aciDeg, rpm, atisSuresiSn);
        // 17 Ara: Limelight |tx| < AIM_STOP_TOL_DEG (2.5°) olunca dönmeyi bırakıyor; robot merkezden 2.5°'ye kadar
        // sapık atabiliyor. tx'i de yaz: tam merkez açısı ≈ açı - tx (tx > 0: hedef sağda -> saat yönünde dön).
        String not = kilitli
                ? String.format(Locale.US, "tx=%+.1f (tam merkez ≈ %.1f°) ty=%.2f mesafe=%.0f cm",
                        tx, aci0_360(aciDeg - tx), ty, mesafeCm)
                : "KİLİTSİZ (Limelight görmedi) - KULLANMA";
        String satir = String.format(Locale.US, "%d. atış: %s  // %s", no, kod, not);
        ekran.add(satir);
        dosyayaYaz(satir);
    }

    /** Döngüde telemetry.update()'ten önce çağrılır. */
    static void goster(Telemetry telemetry) {
        if (ekran.isEmpty()) return;
        telemetry.addLine("--- Atış kaydı (Limelight'sız otonoma aktar) ---");
        for (String s : ekran) telemetry.addLine(s);
    }

    public static File dosya() {
        return new File(AppUtil.FIRST_FOLDER, DOSYA_ADI);
    }

    private static void dosyayaYaz(String satir) {
        RobotLog.ii("ATIS_KAYIT", satir);
        try (FileWriter w = new FileWriter(dosya(), true)) {
            w.write(satir);
            w.write("\n");
        } catch (IOException e) {
            RobotLog.ee("ATIS_KAYIT", "Dosyaya yazılamadı: " + e.getMessage());
        }
    }

    /** Açıyı 0..360 aralığına getirir (otonomlarda açılar böyle yazılıyor). */
    static double aci0_360(double derece) {
        double a = derece % 360.0;
        return a < 0 ? a + 360.0 : a;
    }
}
