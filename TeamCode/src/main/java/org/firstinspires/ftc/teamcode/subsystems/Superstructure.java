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
    public static double RPM = 1780.0; // 17 Ara: -20 (tabloyla birlikte). 16 Ara: -40 (1840 idi), manualMode atış hızı
    public static boolean flywheelIdleMode = true;
    /** TeleOp'ta 2. kolun D-pad yukarı/aşağısı ile eklenen RPM farkı (RPM tablosuna ve manuel RPM'e eklenir). Her OpMode başında 0'lanır. */
    public static double RPM_OFFSET = 0.0;
    /** TeleOp'ta atış yokken flywheel'in döndüğü hız. Otonomun rölantisi ayrı: OtonomTemel.OTONOM_ROLANTI_RPM. */
    public static double ROLANTI_RPM = 1650.0; // 15 Ara: +100 (1550 idi)
    /** Şu an geçerli rölanti. Her OpMode başında (reset) ROLANTI_RPM olur, otonom kendi değerini yazar. */
    public static double flywheelIdleRPM = ROLANTI_RPM;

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
    // KAPI AÇMA KURALI (14 Ara): kapı, hız hedefe gerçekten oturunca açılır (hızlanırken değil).
    /** Kapının açılması için hız hedefin bu kadar (RPM) yakınında olmalı. Seri atışta besleme toleransı ayrı (Flywheel.HIZ_TOLERANS_RPM). */
    public static double KAPI_ACMA_TOL_RPM = 40.0; // 24 Ara: 25 idi. Oran 1/1'de hız 42.9 RPM'lik basamaklarla okunuyor, 25 içinde duramıyordu
    /** Hız bu süre boyunca (sn) KAPI_ACMA_TOL_RPM içinde kalmalı. */
    public static double KAPI_ACMA_STABIL_SN = 0.15;
    /** Güvenlik: bastırma başladıktan bu kadar (sn) sonra hâlâ açılmadıysa, normal tolerans (75) içindeyse yine aç. */
    public static double KAPI_ACMA_MAX_BEKLEME_SN = 1.0;
    /** 15 Ara: Limelight hedefe KİLİTLENEMEZSE (tag görünmüyor / ters ışık / tx > AIM_STOP_TOL_DEG) R1 basılı tutulurken
     *  bu kadar (sn) sonra kapı yine açılır (hız normal tolerans içindeyse). Eskiden kilit yoksa kapı hiç açılmıyordu. 0 = kapalı. */
    public static double KILITSIZ_KAPI_ACMA_SN = 1.0;
    /** Seri atışta hız hedefin bu kadar (RPM) ÜSTÜNDEYSE besleme bekler: fazla hızlı top çıkmasın (14 Ara). 0 = kapalı. */
    public static double BESLEME_UST_SINIR_RPM = 10.0; // 16 Ara: 40 ve 0 (aralıksız) denendi, sabaha geri alındı
    /** Seri atışta hız hedefin bu kadar (RPM) ALTINDAYSA besleme bekler (kapı açma güvenlik toleransı ayrı: Flywheel.HIZ_TOLERANS_RPM). */
    public static double BESLEME_ALT_SINIR_RPM = 25.0; // 15 Ara: 50 idi, 3-4. toplar yavaş kalıyordu (16 Ara: 40 ve 0 denendi, geri alındı)
    /** 16 Ara: true = kapı açılınca feeder/intake hıza bakmadan ARALIKSIZ çalışır (TeleOp). Otonom atışta false yapılır, BESLEME_*_SINIR kullanılır. */
    public static boolean ARALIKSIZ_BESLEME = true;
    /** 16 Ara: aralıksız beslemede bile hız hedefin bu kadar (RPM) ALTINA düşerse feeder flywheel toparlanana kadar bekler.
     *  Küçük oynamalarda (1-2 ölçüm basamağı, ~28-56) durmaz, sadece derin düşüşten sonra sıradaki topu bekletir. 0 = hiç bekleme. */
    public static double ARALIKSIZ_ALT_SINIR_RPM = 50.0;
    /** 16 Ara: aralıksız beslemede hız hedefin bu kadar (RPM) ÜSTÜNE çıkarsa da feeder bekler (toparlanma sonrası sıçramada top fırlamasın). 0 = kapalı. */
    public static double ARALIKSIZ_UST_SINIR_RPM = 50.0;
    /** 17 Ara TEST (TeleOp): true = kapı kapalıyken feeder + intake ÇALIŞMAZ (topları kapalı kapıya bastırmaz).
     *  Hız oturunca önce kapı açılır, KAPI_ONCE_GECIKME_SN sonra feeder + intake başlar.
     *  false = eski davranış (kapı kapalıyken toplar kapıya bastırılır, kapı açılınca hemen beslenir).
     *  Otonom atışları bundan etkilenmez: OtonomTemel atış sırasında false yapar. */
    public static boolean KAPI_ONCE_AC = true;
    /** Kapı açıldıktan kaç sn sonra feeder + intake başlasın (KAPI_ONCE_AC true iken). */
    public static double KAPI_ONCE_GECIKME_SN = 0.2;
    public static double FEED_FEEDER_POWER = 0.7; // 17 Ara: 0.7 -> 0.6 -> 0.55 (TeleOp atış). 16 Ara: aralıksız beslemeyle sahada iyi çalışan değer 0.7 (önce 0.9)
    /** 16 Ara: atışta intake gücü, feeder'dan bağımsız (önce feeder - 0.1 farkıydı). 2. kol D-pad sağ/sol değiştirir. */
    public static double FEED_INTAKE_POWER = 0.6; // 17 Ara: 0.65 -> 0.5 -> 0.45 (TeleOp atış). 16 Ara: sahada iyi çalışan değer 0.65
    /** L1 (top alma) sırasında intake ve feeder gücü. */
    public static double ALIS_INTAKE_POWER = 0.95;
    public static double ALIS_FEEDER_POWER = 0.9;

    /** Atış (seri besleme) sırasındaki intake gücü. */
    public static double feedIntakePower() {
        return Math.max(0.0, Math.min(1.0, FEED_INTAKE_POWER));
    }

    // KAPILI DARBE BESLEME (10 Aralık testi: isabeti belirgin artırdı). true iken yukarıdaki 2-3 yerine:
    //  a) Kapı KAPALI, feeder+intake topları kapıya dayar (PULSE_PRESS_SEC). Flywheel bu arada toparlanır.
    //  b) Flywheel hızda (ve hedefe kilitli) ise kapı PULSE_OPEN_SEC açılır, feeder durur:
    //     flywheel sadece kapıya dayalı en öndeki topu çeker, diğerleri sırada kalır.
    //  c) Kapı kapanır, a)'ya dönülür. Böylece toplar tek tek ve hep aynı hızda atılır.
    public static boolean PULSE_MODE = false; // 10 Aralık: yavaş bulundu, kapalı. Besleme hızı FEED_* ile ayarlanıyor.
    /** Kapı kapalı bekleme EN AZ bu kadar (kapı kapansın, top kapıya otursun). */
    public static double PULSE_MIN_PRESS_SEC = 0.2;
    /** Kapı kapalı bekleme EN FAZLA bu kadar; hız tam toparlanmasa da (HIZ_TOLERANS_RPM içindeyse) açılır. */
    public static double PULSE_PRESS_SEC = 1.0; // 16 Ara: 0.4 -> 1.0, kapılı otonomlarda kapı gerçekten hıza (±PULSE_RPM_TOL) gelince açılsın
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
    private static final ElapsedTime oturmaTimer = new ElapsedTime();
    private static boolean oturdu = false;
    private static boolean pressStarted = false;
    private static boolean gateReleased = false;
    private static boolean pulseOpen = false;
    /** Son topta kapı kaç saniye kapalı bekledi (telemetri: hızlanma kazancını görmek için). */
    private static double sonBeklemeSn = 0.0;
    public static double getSonBeklemeSn() { return sonBeklemeSn; }
    private static boolean sonKilitsizAcma = false;
    /** Son atışta kapı kilit olmadan (KILITSIZ_KAPI_ACMA_SN ile) mı açıldı? */
    public static boolean isSonKilitsizAcma() { return sonKilitsizAcma; }
    /** Kapı bu atışta açıldı mı (besleme başladı mı)? */
    public static boolean isGateReleased() { return gateReleased; }
    private static final ElapsedTime pulseTimer = new ElapsedTime();
    /** 17 Ara: kapının açıldığı andan beri geçen süre (KAPI_ONCE_AC için). */
    private static final ElapsedTime kapiAcikTimer = new ElapsedTime();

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
        flywheelIdleRPM = ROLANTI_RPM; // otonomun yüksek rölantisi TeleOp'a taşınmasın
        PULSE_MODE = false; // kapılı atış sadece otonomda (OtonomTemel atış sırasında açar); TeleOp hep seri besler
        RPM_OFFSET = 0.0; // TeleOp'ta D-pad ile yapılan RPM ayarı bir sonraki OpMode'a taşınmasın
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
        if (manualMode) return RPM + RPM_OFFSET;
        double mesafe = hedefMesafesiIn();
        if (MESAFEYLE_RPM && !Double.isNaN(mesafe) && Constant.ShootingParams.mesafeTablosuVar()) {
            return Constant.ShootingParams.kRPMByDistanceMap.getInterpolated(new InterpolatingDouble(mesafe)).value;
        }
        return Constant.ShootingParams.kRPMMap.getInterpolated(new InterpolatingDouble(vision.ty)).value + RPM_OFFSET;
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

    /** Kapı açıldığı andaki hız: seri atış boyunca sabit kalır (tag kaybolunca ty=0 olup RPM değişmesin). */
    private static double atisRPM = 0.0;

    /** Yarışma TeleOp'ları ve OtonomTemel.atisYap: Limelight / konum ile nişan (aimTurn) + kilitlenince at. */
    public static void setShootSystem() {
        aiming = !Double.isNaN(nisanTx());
        aimTurn = getAimTurn();
        // 14 Ara: kilit sadece kapı açılmadan önce aranır. Kapı açıldıktan sonra tag kaybolsa da
        // (ters ışık) besleme devam eder ve hız kapının açıldığı andaki değerde kalır.
        if (!isShooting || !gateReleased) atisRPM = targetRPM();
        boolean lockOk = manualMode || gateReleased || isLocked();
        shoot(atisRPM, lockOk);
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
            oturdu = false;
            pulseOpen = false;
            sonKilitsizAcma = false;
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
            if (KAPI_ONCE_AC) {
                // 17 Ara TEST: kapı kapalıyken toplar kapıya bastırılmaz, feeder + intake bekler
                feeder.setFeederMotor(0.0);
                intake.setIntakeMotor(0.0);
            } else {
                // 14 Ara: kapı kapalıyken de seri beslemeyle aynı güç (FEED_*), D-pad ayarı ikisini birden değiştirir
                feeder.setFeederMotor(FEED_FEEDER_POWER);
                intake.setIntakeMotor(feedIntakePower());
            }
            // Hız hedefe oturdu mu? (sıkı tolerans içinde KAPI_ACMA_STABIL_SN boyunca kalmalı)
            boolean sikiTolerans = Math.abs(flywheel.getShooterRPM() - flywheel.getTarget()) <= KAPI_ACMA_TOL_RPM;
            if (sikiTolerans && lockOk) {
                if (!oturdu) { oturdu = true; oturmaTimer.reset(); }
            } else {
                oturdu = false;
            }
            boolean hizOturdu = oturdu && oturmaTimer.seconds() >= KAPI_ACMA_STABIL_SN;
            boolean bekledi = pressTimer.seconds() >= KAPI_ACMA_MAX_BEKLEME_SN && ready; // güvenlik: hiç oturmazsa
            // 15 Ara: kilit hiç gelmezse (tag yok / nişan oturmuyor) sürücü R1'i tuttuğu sürece bir süre sonra yine at
            boolean kilitsiz = KILITSIZ_KAPI_ACMA_SN > 0 && pressTimer.seconds() >= KILITSIZ_KAPI_ACMA_SN
                    && flywheel.IsAtSetpoint();
            if (kilitsiz && !hizOturdu && !bekledi) sonKilitsizAcma = true;
            bekledi = bekledi || kilitsiz;
            // Hız oturdu + kilitli + toplar yeterince bastırıldı: kapıyı aç
            if ((hizOturdu || bekledi) && pressTimer.seconds() >= PRESS_SEC) {
                gateReleased = true;
                sonBeklemeSn = pressTimer.seconds();
                kapiAcikTimer.reset(); // 17 Ara: kapı şimdi açılıyor
            }
        }

        if (!PULSE_MODE && gateReleased) {
            // 3) Kapı açık; flywheel hazır oldukça besle (hız hedefin fazla üstündeyse bekle)
            gate.open();
            double hizFarki = flywheel.getShooterRPM() - flywheel.getTarget();
            boolean fazlaHizli = BESLEME_UST_SINIR_RPM > 0 && hizFarki > BESLEME_UST_SINIR_RPM;
            boolean fazlaYavas = BESLEME_ALT_SINIR_RPM > 0 && hizFarki < -BESLEME_ALT_SINIR_RPM; // 0 = kapalı
            boolean derinDusus = ARALIKSIZ_ALT_SINIR_RPM > 0 && hizFarki < -ARALIKSIZ_ALT_SINIR_RPM;
            boolean sicrama = ARALIKSIZ_UST_SINIR_RPM > 0 && hizFarki > ARALIKSIZ_UST_SINIR_RPM;
            boolean besle = ARALIKSIZ_BESLEME ? (!derinDusus && !sicrama) : (!fazlaYavas && !fazlaHizli);
            // 17 Ara TEST: kapı yeni açıldıysa önce tam açılsın, KAPI_ONCE_GECIKME_SN sonra beslemeye başla
            boolean kapiAciliyor = KAPI_ONCE_AC && kapiAcikTimer.seconds() < KAPI_ONCE_GECIKME_SN;
            if (!kapiAciliyor && lockOk && besle) {
                feeder.setFeederMotor(FEED_FEEDER_POWER);
                intake.setIntakeMotor(feedIntakePower());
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
        intake.setIntakeMotor(ALIS_INTAKE_POWER);
        feeder.setFeederMotor(ALIS_FEEDER_POWER);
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
