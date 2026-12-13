package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.controller.PIDController;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.Sepet;
import org.firstinspires.ftc.teamcode.lib.Debouncer;
import org.firstinspires.ftc.teamcode.lib.Util;
import org.firstinspires.ftc.teamcode.lib.math.InterpolatingDouble;
import org.firstinspires.ftc.teamcode.subsystems.feeder.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.flywheel.Constant;
import org.firstinspires.ftc.teamcode.subsystems.flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.light.Light;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionLocalizer;

/*
 * Yarışma projesinin (Robot-Code-2027-FTC24230-Hisar, 5 Aralık) Superstructure'ı temel alındı.
 * Üzerine bu projenin parçaları için ek giriş noktaları eklendi:
 *   setShootSystem()                  -> yarışma TeleOp'ları ve OtonomTemel.atisYap (Limelight P-nişan + RPM tablosu)
 *   setShootSystem(allowFeed)         -> FieldCentric TeleOp (nişanı TargetLock yapar)
 *   setShootSystem(rpm, allowFeed)    -> topFirlat (Limelight'a bakmaz, verilen RPM)
 * Üçü de aynı atış sırasını kullanır (aşağıda).
 */
@Configurable
public class Superstructure {
    public static final Flywheel flywheel = new Flywheel();
    public static final Gate gate = new Gate();
    public static final Feeder feeder = new Feeder();
    public static final Intake intake = new Intake();
    public static final Light light = new Light();
    public static final Vision vision = new Vision();
    /** Vision odometry: Pinpoint + HIVE AprilTag ölçümü. updateLocalization(follower) ile güncellenir. */
    public static final VisionLocalizer localizer = new VisionLocalizer();

    // ---------------- VISION ODOMETRY ile nişan / devir ----------------
    /** Kırmızı ittifak mı (sepet noktası seçimi). TeleOp / otonom init'te ayarlanır. */
    public static boolean kirmizi = true;
    /** true: tag görünmüyorsa robot konumundan, ittifakın yukarıdaki CELL'ine döner. */
    public static boolean KONUMLA_NISAN = false;
    /** true: tag görünmese de konuma göre hizalıysa atışa izin verilir. */
    public static boolean KONUMLA_ATIS_IZNI = true;
    /** true: RPM, konumdan hesaplanan sepete mesafeye göre (Constant.kRPMByDistanceMap). */
    public static boolean MESAFEYLE_RPM = false;
    private static Pose robotPoz = null;
    /** Telemetri: nişan hangi kaynaktan ("tag", "konum", "-"). */
    public static String nisanKaynagi = "-";

    /** manualMode'da (veya RPM tablosu kullanılmadığında) atış hızı. */
    public static double RPM = 1760.0; // kV düzeltmesi: eski 1700 ile aynı gerçek hız
    public static boolean flywheelIdleMode = true;
    public static double flywheelIdleRPM = 1600.0;

    // Limelight basit P-nişan (yarışma TeleOp'ları ve OtonomTemel)
    public static double aimTurn = 0.0;
    public static boolean aiming = false;
    public static double AIM_KP = 0.02;
    public static double AIM_KS = 0.05;
    public static double AIM_MAX_TURN = 0.5;
    public static double AIM_STOP_TOL_DEG = 2.5;
    public static Debouncer readyDebouncer = new Debouncer(0.2);
    /** true: RPM tablosu ve kilit beklenmez, sabit RPM ile atılır. */
    public static boolean manualMode = false;
    public static PIDController visionpid = new PIDController(AIM_KP, 0, 0);

    // Atış sırası (R1):
    //  1) Feeder PRE_REVERSE_SEC kadar geri döner (top flywheel'den ayrılır), kapı kapalı.
    //  2) Kapı KAPALI; flywheel hızlanırken feeder + intake topları kapıya dayar.
    //  3) Flywheel hıza ulaşıp hedefe kilitlenince (ve en az PRESS_SEC bastırıldıysa) kapı açılır;
    //     flywheel hazır oldukça feeder + intake seri besler.
    public static double PRE_REVERSE_SEC = 0.0;     // 0 = geri çekme kapalı (açmak için örn. 0.2)
    public static double PRE_REVERSE_POWER = -0.4;
    /** Kapı açılmadan önce topların kapıya en az bu kadar bastırılması (hızlanma süresi de sayılır). */
    public static double PRESS_SEC = 0.3;
    public static double PRESS_FEEDER_POWER = 0.7;
    public static double PRESS_INTAKE_POWER = 0.55;
    public static double FEED_FEEDER_POWER = 0.65; // 11 Ara: 2. kol D-pad testinde en iyi
    public static double FEED_INTAKE_POWER = 0.5;  // 11 Ara: 2. kol D-pad testinde en iyi

    // KAPILI DARBE BESLEME (10 Aralık testi: isabeti belirgin artırdı). true iken yukarıdaki 2-3 yerine:
    //  a) Kapı KAPALI, feeder+intake topları kapıya dayar (PULSE_PRESS_SEC). Flywheel bu arada toparlanır.
    //  b) Flywheel hızda (ve hedefe kilitli) ise kapı PULSE_OPEN_SEC açılır, feeder durur:
    //     flywheel sadece kapıya dayalı en öndeki topu çeker, diğerleri sırada kalır.
    //  c) Kapı kapanır, a)'ya dönülür. Böylece toplar tek tek ve hep aynı hızda atılır.
    public static boolean PULSE_MODE = false; // 10 Aralık: yavaş bulundu, kapalı. Besleme hızı FEED_* ile ayarlanıyor.
    /** Kapı kapalı bekleme EN AZ bu kadar (kapı kapansın, top kapıya otursun). */
    public static double PULSE_MIN_PRESS_SEC = 0.2;
    /** Kapı kapalı bekleme EN FAZLA bu kadar; hız tam toparlanmasa da (HIZ_TOLERANS_RPM içindeyse) açılır. */
    public static double PULSE_PRESS_SEC = 0.4;
    /** Hız hedefe bu kadar (RPM) yaklaşınca PULSE_PRESS_SEC'i beklemeden açılır. 0 = hep PULSE_PRESS_SEC bekle. */
    public static double PULSE_RPM_TOL = 30.0;
    public static double PULSE_OPEN_SEC = 0.2;
    public static double PULSE_PRESS_FEEDER_POWER = 0.9;
    public static double PULSE_PRESS_INTAKE_POWER = 0.9;

    private static boolean isShooting = false;
    private static boolean isIntaking = false;
    private static boolean isReversing = false;
    private static final ElapsedTime shootTimer = new ElapsedTime();
    private static final ElapsedTime pressTimer = new ElapsedTime();
    private static boolean pressStarted = false;
    private static boolean gateReleased = false;
    private static boolean pulseOpen = false;
    /** Son topta kapı kaç saniye kapalı bekledi (telemetri: hızlanma kazancını görmek için). */
    private static double sonBeklemeSn = 0.0;
    public static double getSonBeklemeSn() { return sonBeklemeSn; }
    private static final ElapsedTime pulseTimer = new ElapsedTime();

    public static void init(HardwareMap hardwareMap) {
        flywheel.init(hardwareMap);
        gate.init(hardwareMap);
        feeder.init(hardwareMap);
        intake.init(hardwareMap);
        light.init(hardwareMap);
        vision.init(hardwareMap);
    }

    public static void periodic() {
        if (flywheelIdleMode && !isShooting) {
            flywheel.setSetpointRPM(flywheelIdleRPM);
        }

        flywheel.periodic();
        gate.periodic();
        feeder.periodic();
        intake.periodic();
        light.periodic();
        vision.periodic();
    }

    public static void read() {
        flywheel.read();
        gate.read();
        feeder.read();
        intake.read();
        light.read();
        vision.read();
    }

    public static void write() {
        flywheel.write();
        gate.write();
        feeder.write();
        intake.write();
        light.write();
        vision.write();
    }

    public static void reset() {
        flywheel.reset();
        gate.reset();
        feeder.reset();
        intake.reset();
        light.reset();
        vision.reset();
        flywheelIdleMode = true;
        isShooting = false;
        isReversing = false;
        isIntaking = false;
        aiming = false;
        aimTurn = 0.0;
        pressStarted = false;
        gateReleased = false;
        pulseOpen = false;
        readyDebouncer.reset();
    }

    // =====================================================================
    //                              ATIŞ
    // =====================================================================

    /**
     * Atış hızı: manualMode'da RPM. MESAFEYLE_RPM açık, konum güvenilir ve mesafe tablosu doluysa sepete
     * mesafeye göre; değilse Limelight ty'sine göre RPM tablosu (Constant.kRPMMap).
     */
    public static double targetRPM() {
        if (manualMode) return RPM;
        double mesafe = hedefMesafesiIn();
        if (MESAFEYLE_RPM && !Double.isNaN(mesafe) && Constant.ShootingParams.mesafeTablosuVar()) {
            return Constant.ShootingParams.kRPMByDistanceMap.getInterpolated(new InterpolatingDouble(mesafe)).value;
        }
        return Constant.ShootingParams.kRPMMap.getInterpolated(new InterpolatingDouble(vision.ty)).value;
    }

    /** Her döngüde follower.update()'ten SONRA çağır: vision odometry + nişan için robot konumu. */
    public static void updateLocalization(Follower follower) {
        localizer.update(follower, vision);
        robotPoz = follower.pose();
    }

    /**
     * Atış hedefi (x, y): ittifakın şu an YUKARIDAKİ CELL'inin tag satırı ortası (vision odometry
     * tag yüksekliğinden anlar). Bilinmiyorsa Sepet.java noktası (kalibre ise), o da yoksa null.
     */
    public static double[] hedefNokta() {
        double[] h = localizer.hedefNokta(kirmizi);
        if (h != null) return h;
        if (!Sepet.kalibreMi(kirmizi)) return null;
        return new double[] {kirmizi ? Sepet.RED_X : Sepet.BLUE_X, kirmizi ? Sepet.RED_Y : Sepet.BLUE_Y};
    }

    /** Konum güvenilir ve hedef biliniyorsa robot merkezinden hedefe yatay mesafe (inç), değilse NaN. */
    public static double hedefMesafesiIn() {
        if (robotPoz == null || !localizer.konumGuvenilir()) return Double.NaN;
        double[] h = hedefNokta();
        if (h == null) return Double.NaN;
        return Math.hypot(h[0] - robotPoz.x(), h[1] - robotPoz.y());
    }

    /**
     * Konuma göre hedefin "tx" karşılığı (derece, + = hedef sağda). Kullanılamıyorsa NaN.
     * Limelight tx ile aynı işarette, böylece aynı P-nişan kullanılır.
     */
    public static double konumTx() {
        if (robotPoz == null || !localizer.konumGuvenilir()) return Double.NaN;
        double[] h = hedefNokta();
        if (h == null) return Double.NaN;
        double hedefAci = Math.atan2(h[1] - robotPoz.y(), h[0] - robotPoz.x())
                - Math.toRadians(Sepet.AIM_OFFSET_DEG);
        double hata = hedefAci - robotPoz.heading();
        while (hata > Math.PI) hata -= 2 * Math.PI;
        while (hata < -Math.PI) hata += 2 * Math.PI;
        return -Math.toDegrees(hata);
    }

    /** Nişan hatası: tag görünüyorsa Limelight tx, görünmüyorsa (KONUMLA_NISAN) konumdan. Yoksa NaN. */
    private static double nisanTx() {
        if (vision.tv) {
            nisanKaynagi = "tag";
            return vision.tx;
        }
        if (KONUMLA_NISAN) {
            double t = konumTx();
            if (!Double.isNaN(t)) {
                nisanKaynagi = "konum";
                return t;
            }
        }
        nisanKaynagi = "-";
        return Double.NaN;
    }

    /** Yarışma TeleOp'ları ve OtonomTemel.atisYap: Limelight / konum ile nişan (aimTurn) + kilitlenince at. */
    public static void setShootSystem() {
        aiming = !Double.isNaN(nisanTx());
        aimTurn = getAimTurn();
        shoot(targetRPM(), manualMode || isLocked());
    }

    /** FieldCentric TeleOp: nişanı TargetLock yapar, allowFeed = hedefe kilitli. */
    public static void setShootSystem(boolean allowFeed) {
        shoot(targetRPM(), allowFeed);
    }

    /** topFirlat: Limelight'a bakmaz, verilen RPM ile atar. */
    public static void setShootSystem(double rpm, boolean allowFeed) {
        shoot(rpm, allowFeed);
    }

    private static void shoot(double rpm, boolean lockOk) {
        if (!isShooting) {
            shootTimer.reset(); // tuşa ilk basıldığı an: geri çekme başlar
            pressStarted = false;
            gateReleased = false;
            pulseOpen = false;
            pulseTimer.reset();
        }
        isShooting = true;
        flywheel.setSetpointRPM(rpm);

        boolean ready = flywheel.IsAtSetpoint() && lockOk;

        if (PULSE_MODE && shootTimer.seconds() >= PRE_REVERSE_SEC) {
            pulse(ready);
        } else if (shootTimer.seconds() < PRE_REVERSE_SEC) {
            // 1) Kısa geri çekme, kapı kapalı
            gate.close();
            feeder.setFeederMotor(PRE_REVERSE_POWER);
            intake.setIntakeMotor(0.0);
        } else if (!gateReleased) {
            // 2) Kapı kapalı: flywheel hızlanırken feeder + intake topları kapıya dayar
            gate.close();
            if (!pressStarted) {
                pressStarted = true;
                pressTimer.reset();
            }
            feeder.setFeederMotor(PRESS_FEEDER_POWER);
            intake.setIntakeMotor(PRESS_INTAKE_POWER);
            // Hız geldi + kilitli + toplar yeterince bastırıldı: kapıyı aç
            if (ready && pressTimer.seconds() >= PRESS_SEC) {
                gateReleased = true;
            }
        }

        if (!PULSE_MODE && gateReleased) {
            // 3) Kapı açık; flywheel hazır oldukça besle
            gate.open();
            if (ready) {
                feeder.setFeederMotor(FEED_FEEDER_POWER);
                intake.setIntakeMotor(FEED_INTAKE_POWER);
            } else {
                feeder.setFeederMotor(0.0);
                intake.setIntakeMotor(0.0);
            }
        }

        isIntaking = false;
        isReversing = false;
    }

    /** Kapılı darbe besleme: kapı kapalı + bastır, hazırsa kısa aç (tek top), tekrar kapat. */
    private static void pulse(boolean ready) {
        if (!pulseOpen) {
            gate.close();
            feeder.setFeederMotor(PULSE_PRESS_FEEDER_POWER);
            intake.setIntakeMotor(PULSE_PRESS_INTAKE_POWER);
            // Flywheel erken toparlandıysa beklemeden aç, toparlanmadıysa en fazla PULSE_PRESS_SEC bekle
            double hata = Math.abs(flywheel.getShooterRPM() - flywheel.getTarget());
            boolean toparlandi = PULSE_RPM_TOL > 0 && hata <= PULSE_RPM_TOL;
            double t = pulseTimer.seconds();
            if (ready && t >= PULSE_MIN_PRESS_SEC && (toparlandi || t >= PULSE_PRESS_SEC)) {
                sonBeklemeSn = t;
                pulseOpen = true;
                gateReleased = true; // ilk top atıldı: atış süresi saymaya başlar
                pulseTimer.reset();
            }
        } else {
            gate.open();
            feeder.setFeederMotor(0.0);
            intake.setIntakeMotor(0.0);
            if (pulseTimer.seconds() >= PULSE_OPEN_SEC) {
                pulseOpen = false;
                pulseTimer.reset();
            }
        }
    }

    /** Flywheel hızda. */
    public static boolean isReadyToShoot() {
        return flywheel.IsAtSetpoint();
    }

    /** Atış başladı mı (ilk top atıldı / kapı açıldı). Otonom atış süresi bununla saymaya başlar. */
    public static boolean isFeeding() {
        if (PULSE_MODE) return gateReleased;
        return gateReleased && gate.isOpen() && flywheel.IsAtSetpoint();
    }

    public static double getAimTurn() {
        double tx = nisanTx();
        if (Double.isNaN(tx)) {
            visionpid.reset();
            return 0.0;
        }
        if (Util.epsilonEquals(tx, 0.0, AIM_STOP_TOL_DEG)) {
            return 0.0;
        }
        visionpid.setPID(AIM_KP, 0, 0);
        double turn = visionpid.calculate(tx, 0.0);   // = -kP * tx
        turn += -AIM_KS * Math.signum(tx);
        return Math.max(-AIM_MAX_TURN, Math.min(AIM_MAX_TURN, turn));
    }

    public static boolean isLocked() {
        double tx = nisanTx();
        boolean kaynakTamam = vision.tv || KONUMLA_ATIS_IZNI;
        return readyDebouncer.calculate(!Double.isNaN(tx) && kaynakTamam
                && Util.epsilonEquals(tx, 0.0, AIM_STOP_TOL_DEG));
    }

    // =====================================================================
    //                          INTAKE / DURDUR
    // =====================================================================

    public static void startIntake() {
        isIntaking = true;
        isReversing = false;
        endShot();
        intake.setIntakeMotor(0.9);
        feeder.setFeederMotor(0.9);
    }

    public static void reverseIntake() {
        isReversing = true;
        isIntaking = false;
        endShot();
        intake.setIntakeMotor(-0.9);
        feeder.setFeederMotor(-0.9);
    }

    public static void stopSystem() {
        endShot();
        isReversing = false;
        isIntaking = false;
        feeder.setFeederMotor(0.0);
        intake.setIntakeMotor(0.0);
    }

    /** R1'den direkt L1'e geçilirse kapı açık kalıp alınan toplar atılmasın, flywheel rölantiye dönsün. */
    private static void endShot() {
        gate.close();
        isShooting = false;
        pressStarted = false;
        gateReleased = false;
        pulseOpen = false;
        aiming = false;
        aimTurn = 0.0;
    }

    // =====================================================================
    //                              IŞIK
    // =====================================================================

    public static void updateLight() {
        boolean locked = isLocked();

        if (isReversing) {
            light.setColor(Light.Color.ORANGE);
        } else if (isShooting && locked && flywheel.IsAtSetpoint() && gate.isOpen()) {
            light.setColor(Light.Color.GREEN);       // her şey hazır
        } else if (isShooting && locked) {
            light.blink(Light.Color.GREEN, 4);       // hedefe kilitlendi
        } else if (isShooting) {
            light.setColor(Light.Color.BLUE);        // hedef arıyor
        } else if (isIntaking) {
            light.setColor(Light.Color.VIOLET);      // intake
        } else {
            light.setColor(Light.Color.YELLOW);      // genel mod
        }
    }

    /** Init aşamasında (Start'tan önce) ittifak rengini gösterir. */
    public static void initLight(Light.Color allianceColor) {
        light.setColor(allianceColor);
        light.write();
    }

    public static void initLight() {
        initLight(Light.Color.RED);
    }
}
