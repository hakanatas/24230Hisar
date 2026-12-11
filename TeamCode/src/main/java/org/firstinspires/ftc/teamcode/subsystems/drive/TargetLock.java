package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

/*
 * LIMELIGHT İLE APRILTAG'E KİLİTLENME (BioBuzz kilit sisteminin Hisar sürümü)
 *
 * Hedef: Vision'daki tag grubunun ORTASI (kırmızı 30-33 / 34-37, mavi 42-45 / 38-41).
 *
 * 1) Limelight'tan her yeni kare geldiğinde, karenin ÇEKİLDİĞİ ANDAKİ robot açısını kayıttan buluruz:
 *        hedefAçı = o andaki robotAçısı - tx
 *    Böylece Limelight gecikmesi robot dönerken bile hata yaratmaz.
 * 2) Robot sürülürken hedef robota göre kayar. Ardışık ölçümlerden kayma hızını tahmin ederiz
 *    (alpha-beta filtresi) ve robotu baştan o hızla döndürürüz.
 * 3) Robotu bu hedef açıya Pinpoint heading'i ile PD + hız ileri beslemesiyle çeviririz.
 * 4) Tag hiç görülmediyse ±SWEEP_AMPLITUDE_DEG radar taraması yapar.
 * 5) Atış başlayınca freeze(): açı dondurulur, atış titreşimi tx'i oynatsa da robot yeniden dönmez.
 *    Atış sırasında sürücü robotu sürerse unfreeze(): robot hedefi takip etmeye devam eder (defans).
 *
 * Açılar radyan, Pedro yönü: + = saat yönünün tersi (sola). tx > 0 => hedef sağda.
 * Sabitler Panels'ten canlı ayarlanabilir: 192.168.43.1:8001 > Configurables > TargetLock
 */
@Configurable
public class TargetLock {

    // güç = KV * hedefHızı + KP * hata + KD * (hedefHızı - robotHızı)
    public static double HEADING_KP = 3.0;   // salınıyorsa azalt, hedefe yavaş gidiyorsa artır
    public static double HEADING_KD = 0.2;   // salınıyorsa artır
    public static double HEADING_KV = 0.15;  // hareket halinde hedefin gerisinde kalıyorsa artır
    public static double HEADING_KS = 0.04;  // sürtünmeyi yenmek için min güç (sadece robot dururken)
    public static double MAX_TURN_POWER = 0.6;

    public static double HOLD_DEADBAND_DEG = 1.0;  // bu kadar yakında ve duruyorsa motoru kes
    public static double HOLD_RESTART_DEG = 1.5;   // durduktan sonra bunu geçmeden kıpırdama (titreme önleyici)

    public static double ALIGNMENT_TOLERANCE_DEG = 2.0;     // |tx| bunun altındaysa hizalı
    public static double ALIGNED_MAX_TURN_SPEED_DEG = 15.0; // robot ile hedef dönüş hızı farkı (derece/s)

    public static double STOPPED_TURN_SPEED_DEG = 10.0; // bundan yavaş dönen "duruyor" sayılır
    public static double STOPPED_DRIVE_SPEED = 4.0;     // inç/s; bundan yavaş sürülüyorsa hedef kaymaz

    /** Sabit nişan kaydırma (derece). Robot hep SAĞA bakıyorsa +, SOLA bakıyorsa - yaz. */
    public static double AIM_TRIM_DEG = 0.0;

    public static double TARGET_FILTER_ALPHA = 0.4;
    public static double TARGET_FILTER_BETA = 0.1;
    public static double RATE_UPDATE_MAX_TURN_SPEED_DEG = 60.0;
    public static double MAX_TARGET_RATE_DEG = 90.0;
    public static double TARGET_TIMEOUT = 0.3; // s; tag bu kadar kaybolursa son açıda dur

    public static double SWEEP_AMPLITUDE_DEG = 30.0;
    public static double SWEEP_POWER = 0.15;

    public enum State { OFF, SWEEPING, TRACKING, HOLDING, FROZEN }

    private final Vision vision;

    private boolean active = false;
    private boolean sweeping = false;
    private double sweepCenter = 0.0;
    private int sweepDirection = 1;

    private boolean hasTarget = false;
    private double targetHeading = 0.0;
    private double targetRate = 0.0;
    private long targetTimeMs = 0;
    private boolean holding = false;
    private boolean frozen = false;

    // Son ~0.5-1 s'nin robot açıları: karenin çekildiği andaki açıyı bulmak için
    private static final int HISTORY_SIZE = 50;
    private final long[] historyTimes = new long[HISTORY_SIZE];
    private final double[] historyHeadings = new double[HISTORY_SIZE];
    private int historyCount = 0;
    private int historyNext = 0;

    public TargetLock(Vision vision) {
        this.vision = vision;
    }

    /**
     * Her döngüde (kilit tuşu basılıyken) çağır.
     * @param heading       robot açısı (rad), follower.pose().heading()
     * @param omega         robot dönüş hızı (rad/s), follower.velocity().omega
     * @param driveSpeed    robot sürülme hızı (inç/s)
     * @return dönüş gücü (Pedro: + = saat yönünün tersi)
     */
    public double update(double heading, double omega, double driveSpeed) {
        active = true;
        long now = System.currentTimeMillis();
        recordHeading(now, heading);

        if (frozen) {
            return turnToTarget(now, heading, omega);
        }

        if (vision.tv) {
            sweeping = false;
            if (vision.newFrame) {
                updateTargetEstimate(vision.captureTimeMs, heading, omega, driveSpeed);
                // Bu basış boyunca hep aynı tag grubunun ortasını takip et (diğer gruba atlamasın)
                vision.lockGroup();
            }
        }

        if (hasTarget) {
            return turnToTarget(now, heading, omega);
        }

        // Tag hiç görülmedi: ±SWEEP_AMPLITUDE_DEG tara
        if (!sweeping) {
            sweepCenter = heading;
            sweeping = true;
            sweepDirection = 1;
        }
        double offset = normalize(heading - sweepCenter);
        if (offset >= Math.toRadians(SWEEP_AMPLITUDE_DEG)) sweepDirection = -1;
        else if (offset <= -Math.toRadians(SWEEP_AMPLITUDE_DEG)) sweepDirection = 1;
        return SWEEP_POWER * sweepDirection;
    }

    /** Tuş bırakıldığında ya da heading sıfırlandığında çağır: sonraki basış sıfırdan başlasın. */
    public void reset() {
        active = false;
        sweeping = false;
        hasTarget = false;
        targetRate = 0.0;
        holding = false;
        frozen = false;
        historyCount = 0;
        vision.unlockGroup();
    }

    /** Atış başlarken çağır: robot bu açıda kalsın, Limelight'a göre yeniden hizalanmasın. */
    public void freeze(double currentHeading) {
        if (frozen) return;
        frozen = true;
        hasTarget = true;
        targetHeading = currentHeading;
        targetRate = 0.0;
        targetTimeMs = System.currentTimeMillis();
        holding = true;
    }

    /**
     * Atış sırasında robot sürülüyorsa (ör. defans yerken) çağır: açı kilidini aç, robot yine Limelight ile
     * hedefi takip etsin. Hedef açı ve tag grubu korunur, sıfırdan aramaya başlamaz.
     */
    public void unfreeze() {
        if (!frozen) return;
        frozen = false;
        holding = false;
    }

    /** Tag görünüyor, |tx| tolerans içinde ve robot hedefle aynı hızda dönüyor. */
    public boolean isAligned(double omega) {
        return vision.tv
                && Math.abs(aimTx()) <= ALIGNMENT_TOLERANCE_DEG
                && Math.abs(omega - currentTargetRate(System.currentTimeMillis()))
                    <= Math.toRadians(ALIGNED_MAX_TURN_SPEED_DEG);
    }

    public State state() {
        if (!active) return State.OFF;
        if (frozen) return State.FROZEN;
        if (!hasTarget) return State.SWEEPING;
        return holding ? State.HOLDING : State.TRACKING;
    }

    public boolean isFrozen() { return frozen; }

    /** Hedef açı (derece), telemetry için. */
    public double targetHeadingDeg() { return Math.toDegrees(targetHeading); }

    // ------------------------------------------------------------------

    private double aimTx() {
        return vision.tx - AIM_TRIM_DEG;
    }

    private void updateTargetEstimate(long captureTimeMs, double heading, double omega, double driveSpeed) {
        double measured = normalize(headingAt(captureTimeMs, heading) - Math.toRadians(aimTx()));

        double dt = (captureTimeMs - targetTimeMs) / 1000.0;
        if (!hasTarget || dt > TARGET_TIMEOUT) {
            targetHeading = measured;
            targetRate = 0.0;
            targetTimeMs = captureTimeMs;
            hasTarget = true;
            return;
        }
        if (dt <= 0) return;

        double predicted = targetHeading + targetRate * dt;
        double residual = normalize(measured - predicted);
        targetHeading = normalize(predicted + TARGET_FILTER_ALPHA * residual);

        if (Math.abs(driveSpeed) < STOPPED_DRIVE_SPEED) {
            targetRate = 0.0; // robot sürülmüyor: hedef kayamaz (gürültü hayali hıza dönüşmesin)
        } else if (Math.abs(omega) < Math.toRadians(RATE_UPDATE_MAX_TURN_SPEED_DEG)) {
            targetRate += TARGET_FILTER_BETA * residual / Math.max(dt, 0.03);
            double max = Math.toRadians(MAX_TARGET_RATE_DEG);
            targetRate = Math.max(-max, Math.min(max, targetRate));
        }
        targetTimeMs = captureTimeMs;
    }

    private double turnToTarget(long now, double heading, double omega) {
        double age = Math.max(0.0, (now - targetTimeMs) / 1000.0);
        double rate = currentTargetRate(now);
        double target = normalize(targetHeading + targetRate * Math.min(age, TARGET_TIMEOUT));

        double error = normalize(target - heading);
        double stopped = Math.toRadians(STOPPED_TURN_SPEED_DEG);
        boolean robotStopped = Math.abs(omega) < stopped;
        boolean targetStopped = Math.abs(rate) < stopped;

        if (holding) {
            if (Math.abs(error) <= Math.toRadians(HOLD_RESTART_DEG) && targetStopped) return 0.0;
            holding = false;
        }
        if (Math.abs(error) <= Math.toRadians(HOLD_DEADBAND_DEG) && robotStopped && targetStopped) {
            holding = true;
            return 0.0;
        }

        double power = HEADING_KV * rate + HEADING_KP * error + HEADING_KD * (rate - omega);
        if (robotStopped) power += Math.signum(error) * HEADING_KS;
        return Math.max(-MAX_TURN_POWER, Math.min(MAX_TURN_POWER, power));
    }

    private double currentTargetRate(long now) {
        if (!hasTarget || (now - targetTimeMs) / 1000.0 > TARGET_TIMEOUT) return 0.0;
        return targetRate;
    }

    private void recordHeading(long timeMs, double heading) {
        historyTimes[historyNext] = timeMs;
        historyHeadings[historyNext] = heading;
        historyNext = (historyNext + 1) % HISTORY_SIZE;
        historyCount = Math.min(historyCount + 1, HISTORY_SIZE);
    }

    /** Kayıttan robotun timeMs anındaki açısı (iki kayıt arasında doğrusal ara değer). */
    private double headingAt(long timeMs, double currentHeading) {
        if (historyCount == 0) return currentHeading;
        int newest = (historyNext - 1 + HISTORY_SIZE) % HISTORY_SIZE;
        if (timeMs >= historyTimes[newest]) return historyHeadings[newest];
        for (int i = 1; i < historyCount; i++) {
            int later = (newest - i + 1 + HISTORY_SIZE) % HISTORY_SIZE;
            int earlier = (newest - i + HISTORY_SIZE) % HISTORY_SIZE;
            if (timeMs >= historyTimes[earlier]) {
                long span = historyTimes[later] - historyTimes[earlier];
                double t = span > 0 ? (double) (timeMs - historyTimes[earlier]) / span : 1.0;
                return historyHeadings[earlier]
                        + normalize(historyHeadings[later] - historyHeadings[earlier]) * t;
            }
        }
        return historyHeadings[(newest - historyCount + 1 + HISTORY_SIZE) % HISTORY_SIZE];
    }

    private static double normalize(double rad) {
        while (rad > Math.PI) rad -= 2 * Math.PI;
        while (rad < -Math.PI) rad += 2 * Math.PI;
        return rad;
    }
}
