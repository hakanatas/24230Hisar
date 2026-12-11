package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.AutoPath;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.drive.TargetLock;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * SEPET NOKTASI KALİBRASYONU (ışığın düzgün olduğu sahada, bir kez)
 *
 * 1) Robotu OTONOMUN BAŞLANGIÇ YERİNE, otonomdaki gibi koy (koordinatlar otonomla aynı olsun).
 *    Init'te: X = mavi, B = kırmızı sepet.
 * 2) Start. Sol çubuk sür, sağ çubuk dön (robot ekseni, yavaş).
 * 3) Bir yere git, R1 basılı tut: robot Limelight ile sepete kilitlenir.
 *    Hizalanınca (ekranda HİZALI: EVET) A'ya bas -> o noktadan sepete bir "ışın" kaydedilir.
 * 4) En az 3 FARKLI yerden (sol, orta, sağ; yakın ve uzak) tekrarla.
 *    Robot ışınların kesiştiği noktayı = sepeti hesaplar. Y = son kaydı sil.
 * 5) Ekrandaki satırı Sepet.java'ya yaz:  RED_X = 130.2; RED_Y = 134.8;
 *    (aynı satır /sdcard/FIRST/limelight_nisan_log.csv'ye de yazılır)
 */
@TeleOp(name = "Sepet Kalibrasyonu", group = "Kalibrasyon")
public class SepetKalibrasyon extends LinearOpMode {

    public static double DRIVE_SCALE = 0.5;
    public static double TURN_SCALE = 0.4;

    private static class Isin {
        final double x, y, aci;
        Isin(double x, double y, double aci) { this.x = x; this.y = y; this.aci = aci; }
    }

    private final List<Isin> isinlar = new ArrayList<>();
    private double sepetX = Double.NaN, sepetY = Double.NaN, hataRms = Double.NaN, yayilmaDeg = 0;
    private String uyari = "";

    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(AutoPath.START_POSE);
        follower.update();

        Superstructure.init(hardwareMap);
        Superstructure.reset();
        Superstructure.vision.setPipeline(0);
        TargetLock lock = new TargetLock(Superstructure.vision);

        boolean kirmizi = true;
        while (opModeInInit()) {
            if (gamepad1.b) kirmizi = true;
            if (gamepad1.x) kirmizi = false;
            telemetry.addLine("Robotu OTONOM BAŞLANGIÇ yerine koy.");
            telemetry.addData("Başlangıç pozu", "(%.1f, %.1f, %.0f°)", AutoPath.START_POSE.x(),
                    AutoPath.START_POSE.y(), Math.toDegrees(AutoPath.START_POSE.heading()));
            telemetry.addData("Sepet (X=mavi, B=kırmızı)", kirmizi ? "KIRMIZI" : "MAVİ");
            telemetry.update();
        }
        Superstructure.vision.setTargetGroups(kirmizi ? Vision.RED_TAG_GROUPS : Vision.BLUE_TAG_GROUPS);
        NisanLog.fileOnly("# Sepet kalibrasyonu " + (kirmizi ? "KIRMIZI" : "MAVI"));

        boolean aOnce = false, yOnce = false;

        while (opModeIsActive()) {
            Superstructure.read();
            Pose p = follower.pose();
            double omega = follower.velocity().omega;
            double driveSpeed = Math.hypot(follower.velocity().vx, follower.velocity().vy);

            double turn;
            boolean aligned = false;
            if (gamepad1.right_bumper) {
                turn = lock.update(p.heading(), omega, driveSpeed);
                aligned = lock.isAligned(omega);
            } else {
                lock.reset();
                turn = -gamepad1.right_stick_x * TURN_SCALE;
            }
            follower.manual(-gamepad1.left_stick_y * DRIVE_SCALE, -gamepad1.left_stick_x * DRIVE_SCALE, turn);
            follower.update();

            Vision v = Superstructure.vision;
            if (gamepad1.a && !aOnce) {
                if (v.tv && aligned) {
                    // Sepete giden ışın: robot merkezi + (robot açısı - tx)
                    double aci = p.heading() - Math.toRadians(v.tx);
                    isinlar.add(new Isin(p.x(), p.y(), aci));
                    NisanLog.fileOnly(String.format(Locale.US, "isin,%.1f,%.1f,%.2f", p.x(), p.y(),
                            Math.toDegrees(aci)));
                    hesapla(kirmizi);
                } else {
                    uyari = "Kaydedilmedi: önce R1 ile kilitlen (HİZALI: EVET olmalı)";
                }
            }
            if (gamepad1.y && !yOnce && !isinlar.isEmpty()) {
                isinlar.remove(isinlar.size() - 1);
                hesapla(kirmizi);
            }
            aOnce = gamepad1.a;
            yOnce = gamepad1.y;

            telemetry.addData("Sepet", kirmizi ? "KIRMIZI" : "MAVİ");
            telemetry.addData("Robot", "(%.1f, %.1f, %.1f°)", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Tag", v.tv ? v.tagIds + String.format(Locale.US, "  tx=%.1f°", v.tx) : "görünmüyor");
            telemetry.addData("HİZALI", aligned ? "EVET (A'ya bas)" : "hayır");
            telemetry.addData("Kayıt sayısı", isinlar.size());
            if (!uyari.isEmpty()) telemetry.addLine(uyari);
            if (!Double.isNaN(sepetX)) {
                telemetry.addLine("");
                telemetry.addData("SEPET", "(%.1f, %.1f)", sepetX, sepetY);
                telemetry.addData("Tutarlılık (inç, küçük iyi)", "%.1f", hataRms);
                telemetry.addData("Açı yayılması", "%.0f° (30°+ iyi)", yayilmaDeg);
                telemetry.addLine("Sepet.java'ya yaz:");
                telemetry.addLine(satir(kirmizi));
            }
            telemetry.update();
        }
    }

    private String satir(boolean kirmizi) {
        String k = kirmizi ? "RED" : "BLUE";
        return String.format(Locale.US, "%s_X = %.1f;  %s_Y = %.1f;", k, sepetX, k, sepetY);
    }

    /**
     * Işınların kesiştiği nokta (en küçük kareler): her ışına dik uzaklıkların kareleri toplamı en küçük.
     * Işın normali n = (-sin a, cos a);  Σ n nᵀ · g = Σ n (n · p)
     */
    private void hesapla(boolean kirmizi) {
        sepetX = sepetY = hataRms = Double.NaN;
        uyari = "";
        if (isinlar.size() < 2) {
            uyari = "En az 2 (tercihen 3+) farklı yerden kayıt gerekli.";
            return;
        }
        double a11 = 0, a12 = 0, a22 = 0, b1 = 0, b2 = 0;
        double minA = Double.MAX_VALUE, maxA = -Double.MAX_VALUE;
        double ref = isinlar.get(0).aci;
        for (Isin r : isinlar) {
            double nx = -Math.sin(r.aci), ny = Math.cos(r.aci);
            double d = nx * r.x + ny * r.y;
            a11 += nx * nx; a12 += nx * ny; a22 += ny * ny;
            b1 += nx * d; b2 += ny * d;
            double rel = NisanLog.normalizeDeg(Math.toDegrees(r.aci - ref));
            minA = Math.min(minA, rel);
            maxA = Math.max(maxA, rel);
        }
        yayilmaDeg = maxA - minA;
        double det = a11 * a22 - a12 * a12;
        if (Math.abs(det) < 1e-3 || yayilmaDeg < 5) {
            uyari = "Işınlar neredeyse paralel: sahanın FARKLI yanlarından kaydet.";
            return;
        }
        double gx = (a22 * b1 - a12 * b2) / det;
        double gy = (a11 * b2 - a12 * b1) / det;

        double sum = 0;
        for (Isin r : isinlar) {
            double nx = -Math.sin(r.aci), ny = Math.cos(r.aci);
            double perp = nx * (gx - r.x) + ny * (gy - r.y);
            sum += perp * perp;
            // Nokta ışının arkasında kalıyorsa yanlış kayıt var
            if (Math.cos(r.aci) * (gx - r.x) + Math.sin(r.aci) * (gy - r.y) < 0) {
                uyari = "Bir kayıt ters yönde görünüyor: Y ile sil ve tekrar dene.";
            }
        }
        sepetX = gx;
        sepetY = gy;
        hataRms = Math.sqrt(sum / isinlar.size());
        NisanLog.fileOnly(String.format(Locale.US, "# %d kayit, tutarlilik %.1f in, yayilma %.0f deg -> %s",
                isinlar.size(), hataRms, yayilmaDeg, satir(kirmizi)));
    }
}
