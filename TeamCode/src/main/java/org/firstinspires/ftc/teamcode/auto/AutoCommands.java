package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.drive.TargetLock;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

/*
 * Otonom komutları (Ivy). autoRoutine() içindeki sequential(...) listesine eklenir:
 *
 *     sequential(
 *         follow(follower, path1()),
 *         AutoCommands.topFirlat(1900, 3.0),     // 1900 RPM, 3 saniye at
 *         follow(follower, path2())
 *     )
 *
 * topFirlat Limelight'a / AprilTag'e BAKMAZ: robot nereye bakıyorsa oraya atar.
 *
 * Limelight'sız maç otonomu (ÖNERİLEN):
 *   follow(...), sepeteDon(follower, true, "Atis 1"), topFirlat(1900, 3.0)
 *   Robot bulunduğu yerden sepet noktasına (Sepet.java) açıyı hesaplar ve döner.
 *   Sepet noktası SepetKalibrasyon TeleOp'u ile bir kez bulunur.
 *
 * Alternatif (her atış noktası için ayrı açı kaydı):
 *   1) KAYIT: follow(...), limelightNisanAl(follower, "Atis 1"), topFirlat(1900, 3.0)
 *      Otonomu iyi ışıkta çalıştır; dönülen açılar ekrana ve /sdcard/FIRST/limelight_nisan_log.csv'ye yazılır.
 *   2) MAÇ:   follow(...), headingeDon(follower, 37.4), topFirlat(1900, 3.0)
 *      (37.4 = log'daki açı). Robot artık Limelight'a hiç bakmaz, sadece odometriyle döner.
 */
public final class AutoCommands {

    /** Flywheel bu kadar sürede hıza çıkmazsa yine de atış süresini saymaya başla (otonom takılmasın). */
    public static double MAX_SPINUP_SEC = 3.0;

    /** limelightNisanAl: tag görülmezse ya da hizalanamazsa bu süre sonunda vazgeç (otonom takılmasın). */
    public static double NISAN_TIMEOUT_SEC = 2.0;
    /** limelightNisanAl: bu kadar süre üst üste hizalı kalınca açı kesinleşmiş sayılır. */
    public static double NISAN_STABLE_SEC = 0.25;

    /** headingeDon: hedef açıya bu kadar yaklaşınca ve robot durunca bitir. */
    public static double DONUS_TOLERANS_DEG = 1.5;
    public static double DONUS_DURDU_DEG_S = 10.0;
    public static double DONUS_TIMEOUT_SEC = 1.5;

    private AutoCommands() {}

    /**
     * KAYIT OTONOMU İÇİN: Robot olduğu yerde durur, Limelight ile tag grubunun ortasına döner,
     * ulaştığı açıyı NisanLog'a yazar (ekran + /sdcard/FIRST/limelight_nisan_log.csv).
     * Bittiğinde robot o pozda (x, y, açı) kilitli kalır; ardından topFirlat(...) gelir.
     *
     * Tag hiç görülmezse NISAN_TIMEOUT_SEC sonunda dönmeden bitirir ve kayda "TAG_YOK" yazar.
     *
     * @param ad kayıtta görünecek isim, ör. "Atis 1"
     */
    public static Command limelightNisanAl(Follower follower, String ad) {
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime stableTimer = new ElapsedTime();
        boolean[] stable = {false};
        double[] before = {0};
        TargetLock[] lock = {null};

        return Command.build()
                .setStart(() -> {
                    if (lock[0] == null) lock[0] = new TargetLock(Superstructure.vision);
                    lock[0].reset();
                    timer.reset();
                    stable[0] = false;
                    before[0] = Math.toDegrees(follower.pose().heading());
                })
                .setExecute(() -> {
                    double heading = follower.pose().heading();
                    double omega = follower.velocity().omega;
                    double driveSpeed = Math.hypot(follower.velocity().vx, follower.velocity().vy);
                    double turn = lock[0].update(heading, omega, driveSpeed);
                    // Tag yoksa TargetLock tarama yapar; otonomda taramak yerine yerinde bekle
                    if (lock[0].state() == TargetLock.State.SWEEPING) turn = 0.0;
                    follower.manual(0.0, 0.0, turn);

                    boolean aligned = lock[0].isAligned(omega);
                    if (aligned && !stable[0]) {
                        stable[0] = true;
                        stableTimer.reset();
                    } else if (!aligned) {
                        stable[0] = false;
                    }
                })
                .setDone(() -> (stable[0] && stableTimer.seconds() >= NISAN_STABLE_SEC)
                        || timer.seconds() >= NISAN_TIMEOUT_SEC)
                .setEnd(endCondition -> {
                    Pose p = follower.pose();
                    follower.hold(p); // atış boyunca bu açıda dursun
                    Vision v = Superstructure.vision;
                    String sonuc;
                    if (stable[0] && stableTimer.seconds() >= NISAN_STABLE_SEC) sonuc = "KILITLENDI";
                    else if (lock[0].state() == TargetLock.State.SWEEPING) sonuc = "TAG_YOK";
                    else sonuc = "ZAMAN_ASIMI";
                    NisanLog.record(ad, p.x(), p.y(), NisanLog.normalizeDeg(before[0]),
                            NisanLog.normalizeDeg(Math.toDegrees(p.heading())),
                            v.tv ? v.tx : Double.NaN, v.tv ? v.tagIds : "-", sonuc);
                    lock[0].reset();
                });
    }

    /**
     * MAÇ OTONOMU İÇİN: Limelight'a HİÇ bakmadan, olduğu yerde (x, y sabit) SEPETE döner.
     * Açıyı robotun o anki konumundan ve Sepet'teki sepet noktasından hesaplar (atan2).
     * Sepet kalibre edilmemişse dönmez, ekrana uyarı yazar.
     *
     * @param kirmizi true = kırmızı sepet, false = mavi sepet
     * @param ad      ekranda/log'da görünecek isim, ör. "Atis 1"
     */
    public static Command sepeteDon(Follower follower, boolean kirmizi, String ad) {
        return donus(follower, () -> {
            Pose p = follower.pose();
            double target = Sepet.aciRad(p.x(), p.y(), kirmizi);
            if (Double.isNaN(target)) {
                NisanLog.note(ad + ": SEPET KALIBRE DEGIL, donulmedi! (SepetKalibrasyon'u calistir)");
            } else {
                NisanLog.note(String.format(java.util.Locale.US, "%s: (%.1f, %.1f) %.1f° -> sepete %.1f°",
                        ad, p.x(), p.y(), NisanLog.normalizeDeg(Math.toDegrees(p.heading())),
                        NisanLog.normalizeDeg(Math.toDegrees(target))));
            }
            return target;
        });
    }

    /**
     * Limelight'a HİÇ bakmadan, olduğu yerde (x, y sabit) verilen sabit açıya döner.
     *
     * @param aciDeg Pedro açısı, derece (+ = sola / saat yönünün tersi)
     */
    public static Command headingeDon(Follower follower, double aciDeg) {
        return donus(follower, () -> Math.toRadians(aciDeg));
    }

    /** Ortak dönüş: başlarken hedef açıyı (radyan, NaN = dönme) hesaplar, pozu o açıyla tutar. */
    private static Command donus(Follower follower, java.util.function.Supplier<Double> hedefRad) {
        ElapsedTime timer = new ElapsedTime();
        double[] target = {Double.NaN};

        return Command.build()
                .setStart(() -> {
                    target[0] = hedefRad.get();
                    timer.reset();
                    if (!Double.isNaN(target[0])) {
                        Pose p = follower.pose();
                        follower.hold(new Pose(p.x(), p.y(), target[0]));
                    }
                })
                .setDone(() -> {
                    if (Double.isNaN(target[0])) return true;
                    double err = NisanLog.normalizeDeg(Math.toDegrees(follower.pose().heading() - target[0]));
                    double omegaDeg = Math.toDegrees(follower.velocity().omega);
                    return (Math.abs(err) <= DONUS_TOLERANS_DEG && Math.abs(omegaDeg) <= DONUS_DURDU_DEG_S)
                            || timer.seconds() >= DONUS_TIMEOUT_SEC;
                });
    }

    /**
     * TOP FIRLAT: Limelight'a / AprilTag'e HİÇ bakmaz. Robot nereye bakıyorsa oraya, verilen hızla atar.
     *
     *  1) Kapı kapalı, flywheel hiz'a çıkar, feeder topları kapıya bastırır.
     *  2) Flywheel hıza gelince kapı açılır, toplar seri atılır.
     *  3) Süre BESLEME BAŞLAYINCA saymaya başlar (hızlanma süresi atış süresinden yemez).
     *  4) Bitince besleme durur, kapı kapanır, flywheel rölantiye (1600) döner.
     *
     * Flywheel MAX_SPINUP_SEC içinde hıza çıkamazsa otonom takılmasın diye süre yine de saymaya başlar.
     *
     * @param hiz    flywheel hızı, RPM (ör. 1900)
     * @param saniye toplar kaç saniye atılsın
     */
    public static Command topFirlat(double hiz, double saniye) {
        ElapsedTime spinUpTimer = new ElapsedTime();
        ElapsedTime shootTimer = new ElapsedTime();
        boolean[] feeding = {false};

        return Command.build()
                .setStart(() -> {
                    spinUpTimer.reset();
                    feeding[0] = false;
                })
                .setExecute(() -> {
                    Superstructure.setShootSystem(hiz, true);
                    if (!feeding[0] && (Superstructure.isFeeding()
                            || spinUpTimer.seconds() >= MAX_SPINUP_SEC)) {
                        feeding[0] = true;
                        shootTimer.reset();
                    }
                })
                .setDone(() -> feeding[0] && shootTimer.seconds() >= saniye)
                .setEnd(endCondition -> Superstructure.stopSystem());
    }
}
