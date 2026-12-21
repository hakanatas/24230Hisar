package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.flywheel.Flywheel;

/*
 * FLYWHEEL PIDF AYARI (flywheel ağırlığı / dişlisi değişince). Robot SÜRÜLMEZ.
 *
 * SIRAYLA YAP:
 *
 *  1) X (çarpı)  : İLERİ BESLEME ÖLÇÜMÜ (~20 sn). Motora sırayla 3..10.5 V verilir, her voltajda oturan hız ölçülür.
 *                  Sonunda ekranda "Önerilen KS / KV" çıkar. KARE ile bu değerleri hemen uygula.
 *                  (Toplar takılı OLMASIN: kapı kapalı, feeder durur.)
 *
 *  2) O (daire)  : BASAMAK TESTİ. Hedef her ADIM_SN'de RÖLANTİ_RPM <-> ATIS_RPM arasında gidip gelir.
 *                  Ekranda: yerleşme süresi, aşma (overshoot), oturma hatası.
 *                  - Oturma hatası büyükse (|hata| > 15): KV'yi düzelt (D-pad sağ/sol).
 *                  - Yerleşme yavaşsa: KP'yi artır (D-pad yukarı). Salınım / aşma varsa KP'yi azalt (D-pad aşağı).
 *
 *  3) Üçgen      : TOPLA TOPARLANMA TESTİ. Flywheel ATIS_RPM'de sabit döner.
 *                  L1 basılı: top al.   R1 basılı: kapı açılır, toplar atılır (FEED_* güçleriyle).
 *                  Her topta: düşüş (RPM) ve toparlanma süresi (sn) ölçülür. Hedef: toparlanma < 0.3 sn.
 *
 *  KARE          : her şeyi durdur (ölçüm bittiyse önerilen KS/KV'yi uygular).
 *  D-pad ↑/↓     : KP +/- KP_ADIM          D-pad →/←  : KV +/- KV_ADIM
 *  SHARE/BACK    : toparlanma takviyesini (bang-bang) aç/kapa. PID ayarlarken KAPALI tut, en son aç.
 *
 *  Grafik: Panels > Graph > "RPM" ve "Hedef RPM".
 *  Değerler OpMode kapanınca kodda yazana döner: iyi KS/KV/KP'yi Flywheel.java'ya YAZ.
 */
@Configurable
@TeleOp(name = "Flywheel PIDF Ayar", group = "Test")
public class FlywheelPIDFAyar extends LinearOpMode {

    public static double ATIS_RPM = 1880;
    public static double ROLANTI_RPM = 1650;
    public static double ADIM_SN = 3.0;
    /** "Hedefe oturdu" sayılan aralık (RPM). Kapı açma toleransıyla aynı. */
    public static double YERLESME_TOL = 25;
    public static double KP_ADIM = 0.005;
    public static double KV_ADIM = 0.00005;
    /** İleri besleme ölçümünde verilecek voltajlar. */
    public static double[] OLCUM_VOLTLARI = {3.0, 4.5, 6.0, 7.5, 9.0, 10.5};
    public static double OLCUM_OTURMA_SN = 2.0;
    public static double OLCUM_ORTALAMA_SN = 1.0;

    private enum Mod { BOS, OLCUM, BASAMAK, TOPARLANMA }

    @Override
    public void runOpMode() {
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        Superstructure.init(hardwareMap);
        Superstructure.reset();
        Superstructure.flywheelIdleMode = false; // hızı bu test belirler
        boolean eskiTakviye = Flywheel.BOOST_ENABLED;
        Flywheel.BOOST_ENABLED = false;          // PID'i takviyesiz ayarla

        telemetry.addLine("Flywheel PIDF ayarı hazır. Robot sürülmez.");
        telemetry.addLine("X: ileri besleme ölçümü | O: basamak | Üçgen: topla test | Kare: dur");
        telemetry.update();
        waitForStart();

        Mod mod = Mod.BOS;
        ElapsedTime modSaati = new ElapsedTime();
        boolean once[] = new boolean[8];

        // Ölçüm
        int olcumAdim = 0;
        double toplamRpm = 0; int ornek = 0;
        double[] olculenRpm = new double[OLCUM_VOLTLARI.length];
        double onerilenKS = Double.NaN, onerilenKV = Double.NaN, r2 = Double.NaN;

        // Basamak
        boolean yuksekte = false;
        double basamakHedef = ROLANTI_RPM, basamakBaslangic = ROLANTI_RPM;
        double yerlesmeSn = Double.NaN, asma = 0, otHataTop = 0; int otOrnek = 0;
        boolean yerlesti = false;
        double sonYerlesme = Double.NaN, sonAsma = Double.NaN, sonOturmaHatasi = Double.NaN;
        double sonInisYerlesme = Double.NaN;

        // Toparlanma
        boolean dusuyor = false;
        double enDusuk = 0, sonDusus = Double.NaN, sonToparlanma = Double.NaN, enKotuToparlanma = 0;
        int topSayisi = 0;
        ElapsedTime dususSaati = new ElapsedTime();

        while (opModeIsActive()) {
            Superstructure.read();
            double rpm = Superstructure.flywheel.getShooterRPM();
            double t = modSaati.seconds();

            // ---------------- tuşlar ----------------
            boolean[] tus = {gamepad1.cross, gamepad1.circle, gamepad1.triangle, gamepad1.square,
                    gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_right, gamepad1.dpad_left};
            boolean[] bas = new boolean[8];
            for (int i = 0; i < 8; i++) { bas[i] = tus[i] && !once[i]; once[i] = tus[i]; }
            boolean shareBas = (gamepad1.share || gamepad1.back) && !once7b; once7b = gamepad1.share || gamepad1.back;

            if (bas[0]) { // X: ölçüm
                mod = Mod.OLCUM; modSaati.reset(); t = 0;
                olcumAdim = 0; toplamRpm = 0; ornek = 0;
                java.util.Arrays.fill(olculenRpm, 0.0);
                onerilenKS = onerilenKV = r2 = Double.NaN;
            }
            if (bas[1]) { // O: basamak
                Superstructure.flywheel.clearOpenLoop();
                mod = Mod.BASAMAK; modSaati.reset(); t = 0;
                yuksekte = true; basamakBaslangic = rpm; basamakHedef = ATIS_RPM;
                yerlesti = false; yerlesmeSn = Double.NaN; asma = 0; otHataTop = 0; otOrnek = 0;
            }
            if (bas[2]) { // Üçgen: toparlanma
                Superstructure.flywheel.clearOpenLoop();
                mod = Mod.TOPARLANMA; modSaati.reset(); t = 0;
                dusuyor = false; topSayisi = 0; enKotuToparlanma = 0;
                sonDusus = sonToparlanma = Double.NaN;
            }
            if (bas[3]) { // Kare: dur (+ öneriyi uygula)
                if (!Double.isNaN(onerilenKV)) {
                    Flywheel.KS = yuvarla(onerilenKS, 4);
                    Flywheel.KV = yuvarla(onerilenKV, 6);
                    onerilenKS = onerilenKV = Double.NaN;
                }
                mod = Mod.BOS;
                Superstructure.flywheel.clearOpenLoop();
            }
            if (bas[4]) Flywheel.KP = yuvarla(Flywheel.KP + KP_ADIM, 4);
            if (bas[5]) Flywheel.KP = Math.max(0, yuvarla(Flywheel.KP - KP_ADIM, 4));
            if (bas[6]) Flywheel.KV = yuvarla(Flywheel.KV + KV_ADIM, 6);
            if (bas[7]) Flywheel.KV = Math.max(0, yuvarla(Flywheel.KV - KV_ADIM, 6));
            if (shareBas) Flywheel.BOOST_ENABLED = !Flywheel.BOOST_ENABLED;

            double feeder = 0, intake = 0;
            boolean kapiAcik = false;

            // ---------------- modlar ----------------
            switch (mod) {
                case BOS:
                    Superstructure.flywheel.setSetpointRPM(0.0);
                    break;

                case OLCUM: {
                    double adimSuresi = OLCUM_OTURMA_SN + OLCUM_ORTALAMA_SN;
                    if (olcumAdim < OLCUM_VOLTLARI.length) {
                        Superstructure.flywheel.setOpenLoopVolts(OLCUM_VOLTLARI[olcumAdim]);
                        double adimT = t - olcumAdim * adimSuresi;
                        if (adimT >= OLCUM_OTURMA_SN) { toplamRpm += rpm; ornek++; }
                        if (adimT >= adimSuresi) {
                            olculenRpm[olcumAdim] = ornek > 0 ? toplamRpm / ornek : 0;
                            toplamRpm = 0; ornek = 0;
                            olcumAdim++;
                        }
                    } else {
                        Superstructure.flywheel.clearOpenLoop();
                        // V = KS + KV * rpm  (en küçük kareler)
                        double[] sonuc = dogruUydur(olculenRpm, OLCUM_VOLTLARI);
                        onerilenKS = sonuc[0]; onerilenKV = sonuc[1]; r2 = sonuc[2];
                        mod = Mod.BOS;
                    }
                    break;
                }

                case BASAMAK: {
                    if (t >= ADIM_SN) {
                        // önceki basamağın sonuçlarını kaydet
                        if (yuksekte) {
                            sonYerlesme = yerlesmeSn;
                            sonAsma = asma;
                            sonOturmaHatasi = otOrnek > 0 ? otHataTop / otOrnek : Double.NaN;
                        } else {
                            sonInisYerlesme = yerlesmeSn;
                        }
                        yuksekte = !yuksekte;
                        basamakBaslangic = rpm;
                        basamakHedef = yuksekte ? ATIS_RPM : ROLANTI_RPM;
                        yerlesti = false; yerlesmeSn = Double.NaN; asma = 0; otHataTop = 0; otOrnek = 0;
                        modSaati.reset(); t = 0;
                    }
                    Superstructure.flywheel.setSetpointRPM(basamakHedef);
                    double hata = rpm - basamakHedef;
                    if (!yerlesti && Math.abs(hata) <= YERLESME_TOL) { yerlesti = true; yerlesmeSn = t; }
                    if (yuksekte) asma = Math.max(asma, hata);
                    if (t >= ADIM_SN - 1.0) { otHataTop += hata; otOrnek++; }
                    break;
                }

                case TOPARLANMA: {
                    Superstructure.flywheel.setSetpointRPM(ATIS_RPM);
                    if (gamepad1.left_bumper) {
                        feeder = 0.9; intake = 0.9; // top al, kapı kapalı
                    } else if (gamepad1.right_bumper) {
                        kapiAcik = true;
                        feeder = Superstructure.FEED_FEEDER_POWER;
                        intake = Superstructure.feedIntakePower();
                    }
                    double hata = rpm - ATIS_RPM;
                    if (t > 1.0) { // ilk hızlanmayı sayma
                        if (!dusuyor && hata < -YERLESME_TOL) {
                            dusuyor = true; enDusuk = rpm; dususSaati.reset();
                        } else if (dusuyor) {
                            enDusuk = Math.min(enDusuk, rpm);
                            if (hata >= -YERLESME_TOL) {
                                dusuyor = false;
                                topSayisi++;
                                sonDusus = ATIS_RPM - enDusuk;
                                sonToparlanma = dususSaati.seconds();
                                enKotuToparlanma = Math.max(enKotuToparlanma, sonToparlanma);
                            }
                        }
                    }
                    break;
                }
            }

            if (kapiAcik) Superstructure.gate.open(); else Superstructure.gate.close();
            Superstructure.feeder.setFeederMotor(feeder);
            Superstructure.intake.setIntakeMotor(intake);

            Superstructure.periodic();
            Superstructure.write();

            // ---------------- ekran ----------------
            telemetry.addData("Mod", mod);
            telemetry.addData("Hedef / gerçek RPM", "%.0f / %.0f", Superstructure.flywheel.getTarget(), rpm);
            telemetry.addData("Motor gücü / batarya", "%.2f / %.2f V%s", Superstructure.flywheel.getPower(),
                    Superstructure.flywheel.getBatteryVoltage(), Superstructure.flywheel.isBoosting() ? "  (TAKVİYE)" : "");
            telemetry.addData("KS / KV / KP", "%.4f / %.6f / %.4f", Flywheel.KS, Flywheel.KV, Flywheel.KP);
            telemetry.addData("Takviye (Share)", Flywheel.BOOST_ENABLED ? "AÇIK" : "kapalı");
            telemetry.addLine();

            if (mod == Mod.OLCUM) {
                telemetry.addData("Ölçüm", "adım %d/%d  (%.1f V)", Math.min(olcumAdim + 1, OLCUM_VOLTLARI.length),
                        OLCUM_VOLTLARI.length, OLCUM_VOLTLARI[Math.min(olcumAdim, OLCUM_VOLTLARI.length - 1)]);
            }
            for (int i = 0; i < OLCUM_VOLTLARI.length; i++) {
                if (olculenRpm[i] > 0) telemetry.addData(String.format("  %.1f V", OLCUM_VOLTLARI[i]), "%.0f RPM", olculenRpm[i]);
            }
            if (!Double.isNaN(onerilenKV)) {
                telemetry.addData(">> Önerilen KS / KV", "%.4f / %.6f  (uyum R²=%.3f)", onerilenKS, onerilenKV, r2);
                telemetry.addData(">> ATIS_RPM için gereken", "%.2f V", onerilenKS + onerilenKV * ATIS_RPM);
                telemetry.addLine(">> KARE: uygula, sonra O ile basamak testi yap");
            }

            telemetry.addData("Basamak: yerleşme (yukarı)", sn(sonYerlesme));
            telemetry.addData("Basamak: yerleşme (aşağı)", sn(sonInisYerlesme));
            telemetry.addData("Basamak: aşma", Double.isNaN(sonAsma) ? "-" : String.format("%.0f RPM", sonAsma));
            telemetry.addData("Basamak: oturma hatası", Double.isNaN(sonOturmaHatasi) ? "-" :
                    String.format("%+.0f RPM %s", sonOturmaHatasi,
                            sonOturmaHatasi > 15 ? "(fazla hızlı: KV azalt)" :
                            sonOturmaHatasi < -15 ? "(yavaş: KV artır)" : "(iyi)"));

            telemetry.addData("Top: sayı", topSayisi);
            telemetry.addData("Top: son düşüş", Double.isNaN(sonDusus) ? "-" : String.format("%.0f RPM", sonDusus));
            telemetry.addData("Top: son / en kötü toparlanma", "%s / %s", sn(sonToparlanma), sn(topSayisi > 0 ? enKotuToparlanma : Double.NaN));
            telemetry.addLine();
            telemetry.addLine("X ölçüm | O basamak | Üçgen topla | Kare dur/uygula");
            telemetry.addLine("D-pad ↑↓ KP | →← KV | Share takviye");
            telemetry.update();

            panels.addData("RPM", rpm);
            panels.addData("Hedef RPM", Superstructure.flywheel.getTarget());
            panels.addData("Motor gucu", Superstructure.flywheel.getPower());
            panels.addData("Takviye", Superstructure.flywheel.isBoosting() ? 1 : 0);
            panels.update();
        }
        Superstructure.flywheel.clearOpenLoop();
        Flywheel.BOOST_ENABLED = eskiTakviye; // TeleOp takviyesiz kalmasın
    }

    private boolean once7b = false;

    private static String sn(double v) { return Double.isNaN(v) ? "-" : String.format("%.2f sn", v); }

    private static double yuvarla(double v, int basamak) {
        double k = Math.pow(10, basamak);
        return Math.round(v * k) / k;
    }

    /** y = a + b*x en küçük kareler. Dönüş: {a, b, R²}. x=0 olan noktalar atlanır. */
    private static double[] dogruUydur(double[] x, double[] y) {
        int n = 0; double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int i = 0; i < x.length; i++) {
            if (x[i] <= 0) continue; // motor dönmediyse (kS'nin altında) atla
            n++; sx += x[i]; sy += y[i]; sxx += x[i] * x[i]; sxy += x[i] * y[i];
        }
        if (n < 2) return new double[]{Double.NaN, Double.NaN, Double.NaN};
        double b = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        double a = (sy - b * sx) / n;
        double ort = sy / n, ssTop = 0, ssHata = 0;
        for (int i = 0; i < x.length; i++) {
            if (x[i] <= 0) continue;
            double tahmin = a + b * x[i];
            ssTop += (y[i] - ort) * (y[i] - ort);
            ssHata += (y[i] - tahmin) * (y[i] - tahmin);
        }
        return new double[]{a, b, ssTop > 0 ? 1 - ssHata / ssTop : 1};
    }
}
