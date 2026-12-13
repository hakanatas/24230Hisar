package org.firstinspires.ftc.teamcode.lib;

import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.light.Light;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public abstract class OtonomTemel extends LinearOpMode {

    // ---------------- Varsayılan zaman aşımları (süre verilmezse) ----------------
    /** Zaman aşımı yok: adım bitene (hedefe varana) kadar beklenir. */
    public static final double ZAMAN_ASIMI_YOK = Double.POSITIVE_INFINITY;
    public static double SURUS_ZAMAN_ASIMI_SN = ZAMAN_ASIMI_YOK;
    public static double DONUS_ZAMAN_ASIMI_SN = ZAMAN_ASIMI_YOK;
    public static double ATIS_ZAMAN_ASIMI_SN = 5.0;

    // ---------------- Diğer ayarlar (robotta test ederek değiştirin) ----------------
    /** Dönüşte bu kadar dereceye yaklaşınca "tamam" sayılır. */
    public static double DONUS_TOLERANS_DERECE = 3.0;
    /** Besleme başladıktan sonra kaç saniye top atılsın. */
    public static double ATIS_SURESI_SN = 1.4;
    /** Limelight hedefe kilitlenemezse bu kadar saniye sonra kilitsiz atış yapılır. */
    public static double KILITSIZ_ATIS_SN = 3.0;
    /** Intake kolunun inip kalkması için beklenen süre. */
    public static double KOL_HAREKET_SURESI_SN = 0.4;

    /** Otonomda robotun son konumu (TeleOp başlangıcında kullanılır). */
    public static Pose sonPoz = new Pose(0, 0, 0);
    /** Bir otonom sonPoz'u yazdı ve henüz bir TeleOp kullanmadı. */
    private static boolean otonomKonumuTaze = false;

    /**
     * TeleOp init'te çağrılır: sonPoz bir otonomdan mı geliyor (vision odometry için konum güvenilir mi).
     * Bir kez true döner, sonra false: ikinci TeleOp açılışında eski otonom konumuna güvenilmez.
     */
    public static boolean otonomKonumuVar() {
        boolean taze = otonomKonumuTaze;
        otonomKonumuTaze = false;
        return taze;
    }

    protected Follower follower;

    // ---------------- Öğrencilerin dolduracağı kısımlar ----------------

    /** Robotun sahadaki başlangıç konumu. Örnek: poz(56, 7, 90) */
    protected abstract Pose baslangicPozu();

    /** Kırmızı ittifak ise true, mavi ise false. */
    protected abstract boolean kirmiziIttifak();

    /** Otonom adımları buraya sırayla yazılır. */
    protected abstract void otonom();

    // =====================================================================
    //                    ADIM ve .timeout()
    // =====================================================================

    /** Bir adımın yaptığı iş. Verilen sürede bitirirse true, zaman aşımında false döner. */
    private interface AdimIsi {
        boolean calistir(double timeoutSn);
    }

    /**
     * Fonksiyonların döndürdüğü adım. Arkasına .timeout(saniye) yazılabilir.
     * Adım, bir sonraki fonksiyon çağrıldığında (veya otonom bitince) çalışır.
     */
    public static final class Adim {
        private final AdimIsi is;
        private double timeoutSn;

        private Adim(AdimIsi is, double varsayilanTimeoutSn) {
            this.is = is;
            this.timeoutSn = varsayilanTimeoutSn;
        }

        /** Adım en fazla bu kadar saniye sürer; bitmezse bırakılır ve sonraki adıma geçilir. */
        public Adim timeout(double saniye) {
            this.timeoutSn = saniye;
            return this;
        }
    }

    private Adim bekleyenAdim = null;
    private boolean sonAdimUlasti = true;

    /** Yeni adımı sıraya koyar (önce bekleyen adımı çalıştırır). */
    private Adim adimEkle(double varsayilanTimeoutSn, AdimIsi is) {
        bekleyeniCalistir();
        bekleyenAdim = new Adim(is, varsayilanTimeoutSn);
        return bekleyenAdim;
    }

    /** Sırada bekleyen adım varsa şimdi çalıştırır. */
    private void bekleyeniCalistir() {
        if (bekleyenAdim == null) return;
        Adim adim = bekleyenAdim;
        bekleyenAdim = null;
        sonAdimUlasti = adim.is.calistir(adim.timeoutSn);
    }

    public boolean ulastiMi() {
        bekleyeniCalistir();
        return sonAdimUlasti;
    }

    // ---------------- Çalıştırma (dokunmaya gerek yok) ----------------

    @Override
    public final void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(baslangicPozu());
        follower.update();
        sonPoz = baslangicPozu(); // önceki maçtan kalan konumu sil
        otonomKonumuTaze = true;

        Superstructure.init(hardwareMap);
        Superstructure.vision.setPipeline(kirmiziIttifak() ? 0 : 1);
        Superstructure.reset();
        Superstructure.manualMode = false;
        Superstructure.kirmizi = kirmiziIttifak();
        // Vision odometry: başlangıç konumu biliniyor; otonomda sadece robot dururken düzeltilir
        Superstructure.localizer.baslat(true, true);
        Light.Color ittifakRengi = kirmiziIttifak() ? Light.Color.RED : Light.Color.BLUE;
        Superstructure.initLight(ittifakRengi);

        while (opModeInInit()) {
            Superstructure.initLight(ittifakRengi);
            telemetry.addLine("Hazır. Başlat'a bas.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        otonom();
        bekleyeniCalistir(); // son adım

        // Otonom bitti: her şeyi durdur, süre bitene kadar yerinde dur, konumu kaydet.
        Superstructure.stopSystem();
        Superstructure.flywheelIdleMode = false;
        Superstructure.flywheel.setSetpointRPM(0.0);
        while (opModeIsActive()) {
            donguBasi();
            donguSonu();
        }
        sonPoz = follower.pose();
        Superstructure.vision.stop();
    }

    // =====================================================================
    //                    SÜRÜŞ FONKSİYONLARI
    // =====================================================================

    /** Robotun baktığı yöne doğru verilen inç kadar ileri gider. */
    public Adim ileriGit(final double inc) {
        return adimEkle(SURUS_ZAMAN_ASIMI_SN, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                Pose p = follower.pose();
                double h = p.heading();
                return gitIc(new Pose(p.x() + inc * Math.cos(h), p.y() + inc * Math.sin(h), h), timeoutSn);
            }
        });
    }

    /** Verilen inç kadar geri gider (robotun yönü değişmez). */
    public Adim geriGit(double inc) {
        return ileriGit(-inc);
    }

    /** Robotun sağına doğru yengeç gibi kayar (mecanum). */
    public Adim sagaKay(final double inc) {
        return adimEkle(SURUS_ZAMAN_ASIMI_SN, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                Pose p = follower.pose();
                double h = p.heading();
                return gitIc(new Pose(p.x() + inc * Math.sin(h), p.y() - inc * Math.cos(h), h), timeoutSn);
            }
        });
    }

    /** Robotun soluna doğru yengeç gibi kayar (mecanum). */
    public Adim solaKay(double inc) {
        return sagaKay(-inc);
    }

    /** Sahada verilen noktaya gider ve verilen açıya döner. */
    public Adim konumaGit(final double x, final double y, final double derece) {
        return adimEkle(SURUS_ZAMAN_ASIMI_SN, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                return gitIc(new Pose(x, y, Math.toRadians(derece)), timeoutSn);
            }
        });
    }

    /** Olduğu yerde sola (saat yönünün tersine) döner. */
    public Adim solaDon(final double derece) {
        return adimEkle(DONUS_ZAMAN_ASIMI_SN, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                return donIc(Math.toDegrees(follower.pose().heading()) + derece, timeoutSn);
            }
        });
    }

    /** Olduğu yerde sağa (saat yönünde) döner. */
    public Adim sagaDon(double derece) {
        return solaDon(-derece);
    }

    /** Olduğu yerde sahaya göre verilen açıya döner (0 = sağ, 90 = ileri). */
    public Adim aciyaDon(final double derece) {
        return adimEkle(DONUS_ZAMAN_ASIMI_SN, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                return donIc(derece, timeoutSn);
            }
        });
    }

    // ---------------- Zaman aşımı süresi verilen sürümler (isteğe bağlı) ----------------
    // Son parametre saniye cinsinden zaman aşımıdır. Örnek: ileriGit(24, 2)

    public Adim ileriGit(double inc, double timeoutSn)  { return ileriGit(inc).timeout(timeoutSn); }
    public Adim geriGit(double inc, double timeoutSn)   { return geriGit(inc).timeout(timeoutSn); }
    public Adim sagaKay(double inc, double timeoutSn)   { return sagaKay(inc).timeout(timeoutSn); }
    public Adim solaKay(double inc, double timeoutSn)   { return solaKay(inc).timeout(timeoutSn); }
    public Adim konumaGit(double x, double y, double derece, double timeoutSn) {
        return konumaGit(x, y, derece).timeout(timeoutSn);
    }
    public Adim solaDon(double derece, double timeoutSn)  { return solaDon(derece).timeout(timeoutSn); }
    public Adim sagaDon(double derece, double timeoutSn)  { return sagaDon(derece).timeout(timeoutSn); }
    public Adim aciyaDon(double derece, double timeoutSn) { return aciyaDon(derece).timeout(timeoutSn); }

    // =====================================================================
    //                    ATIŞ FONKSİYONLARI
    // =====================================================================

    /** Limelight ile hedefe döner, flywheel hazır olunca topları atar. */
    public Adim atisYap() {
        return atisYap(ATIS_SURESI_SN);
    }

    /** atisYap() ile aynı, ama kaç saniye top atılacağını sen seçersin. */
    public Adim atisYap(final double atisSuresiSn) {
        return adimEkle(ATIS_ZAMAN_ASIMI_SN, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                return atisIc(atisSuresiSn, timeoutSn);
            }
        });
    }

    /**
     * Limelight'a / AprilTag'e HİÇ bakmadan, robot nereye bakıyorsa oraya verilen hızla atar.
     * Ters ışıkta tag görünmese bile çalışır. Robotu doğru açıya önce konumaGit/aciyaDon ile çevir.
     *
     * Örnek:  konumaGit(40, 120, 300);
     *         topFirlat(1750, 1.4);      // 1750 RPM, besleme başladıktan sonra 1.4 sn at
     *
     * @param hiz    flywheel hızı (RPM)
     * @param saniye besleme başladıktan sonra kaç saniye top atılsın
     */
    public Adim topFirlat(final double hiz, final double saniye) {
        return adimEkle(ATIS_ZAMAN_ASIMI_SN, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                return topFirlatIc(hiz, saniye, timeoutSn);
            }
        });
    }

    /** topFirlat(hiz, saniye) ile aynı, son parametre zaman aşımı (saniye). */
    public Adim topFirlat(double hiz, double saniye, double timeoutSn) {
        return topFirlat(hiz, saniye).timeout(timeoutSn);
    }

    // =====================================================================
    //                    INTAKE ve KOL FONKSİYONLARI
    // =====================================================================

    /** Intake kolunu aşağı indirir (top toplama pozisyonu). */
    public Adim kolIndir() {
        return adimEkle(KOL_HAREKET_SURESI_SN, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                Superstructure.intake.armDown();
                bekleIc(Math.min(KOL_HAREKET_SURESI_SN, timeoutSn));
                return true;
            }
        });
    }

    /** Intake kolunu yukarı kaldırır. */
    public Adim kolKaldir() {
        return adimEkle(KOL_HAREKET_SURESI_SN, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                Superstructure.intake.armUp();
                bekleIc(Math.min(KOL_HAREKET_SURESI_SN, timeoutSn));
                return true;
            }
        });
    }

    /** Intake'i çalıştırır; intakeDurdur() çağrılana kadar çalışmaya devam eder. */
    public void intakeBaslat() {
        bekleyeniCalistir();
        Superstructure.startIntake();
    }

    /** Intake'i ve feeder'ı durdurur. */
    public void intakeDurdur() {
        bekleyeniCalistir();
        Superstructure.stopSystem();
    }

    /** Takılan topu çıkarmak için intake'i ters çevirir, verilen süre sonra durdurur. */
    public Adim intakeTersCevir(final double saniye) {
        return adimEkle(saniye, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                Superstructure.reverseIntake();
                bekleIc(Math.min(saniye, timeoutSn));
                Superstructure.stopSystem();
                return true;
            }
        });
    }

    /** Intake çalışırken ileri gider, sonra intake'i durdurur. timeout sürüş kısmına uygulanır. */
    public Adim toplayarakIleriGit(final double inc) {
        return adimEkle(SURUS_ZAMAN_ASIMI_SN, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                Superstructure.startIntake();
                Pose p = follower.pose();
                double h = p.heading();
                boolean ulasti = gitIc(new Pose(p.x() + inc * Math.cos(h), p.y() + inc * Math.sin(h), h), timeoutSn);
                bekleIc(0.3); // son topun içeri girmesi için
                Superstructure.stopSystem();
                return ulasti;
            }
        });
    }

    /** toplayarakIleriGit() ile aynı, son parametre zaman aşımı (saniye). */
    public Adim toplayarakIleriGit(double inc, double timeoutSn) {
        return toplayarakIleriGit(inc).timeout(timeoutSn);
    }

    // =====================================================================
    //                    YARDIMCI FONKSİYONLAR
    // =====================================================================

    /** Robot hiçbir şey yapmadan verilen saniye kadar bekler. */
    public Adim bekle(final double saniye) {
        return adimEkle(saniye, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                bekleIc(Math.min(saniye, timeoutSn));
                return true;
            }
        });
    }

    /** Derece cinsinden kolayca konum yazmak için: poz(56, 7, 90) */
    public static Pose poz(double x, double y, double derece) {
        return new Pose(x, y, Math.toRadians(derece));
    }

    // =====================================================================
    //          İç işler (öğrencilerin değiştirmesine gerek yok)
    // =====================================================================

    /** Robotu verilen konuma düz bir çizgiyle götürür. Varırsa true, zaman aşımında false. */
    private boolean gitIc(Pose hedef, double timeoutSn) {
        Pose baslangic = follower.pose();
        if (baslangic.distance(hedef) < 0.5) {
            return donIc(Math.toDegrees(hedef.heading()), timeoutSn);
        }
        Path yol = Paths.line(baslangic, hedef).linear(baslangic, hedef);
        follower.follow(yol);

        ElapsedTime sure = new ElapsedTime();
        // Yol bitene kadar bekle (bitince Pedro hedef noktada robotu tutar).
        while (opModeIsActive() && follower.following() && sure.seconds() < timeoutSn) {
            donguBasi();
            donguSonu();
        }
        if (follower.following()) {
            // Zaman aşımı: yolu bırak, olduğu yerde dur, sonraki adıma geç.
            follower.hold(follower.pose());
            return false;
        }
        // Robotun hedefte tam durması için kısa bir süre daha bekle.
        ElapsedTime oturma = new ElapsedTime();
        while (opModeIsActive() && follower.isBusy() && oturma.seconds() < 0.5
                && sure.seconds() < timeoutSn) {
            donguBasi();
            donguSonu();
        }
        return true;
    }

    /** Olduğu yerde verilen saha açısına döner. Dönerse true, zaman aşımında false. */
    private boolean donIc(double derece, double timeoutSn) {
        double hedef = Math.toRadians(derece);
        Pose p = follower.pose();
        follower.hold(new Pose(p.x(), p.y(), hedef));
        ElapsedTime sure = new ElapsedTime();
        while (opModeIsActive() && sure.seconds() < timeoutSn) {
            donguBasi();
            double hata = Math.toDegrees(aciFarki(hedef, follower.pose().heading()));
            if (Math.abs(hata) < DONUS_TOLERANS_DERECE) return true;
            donguSonu();
        }
        // Zaman aşımı: olduğu yerde dur.
        follower.hold(follower.pose());
        return false;
    }

    /** Atış döngüsü. Atış süresi tamamlanırsa true, zaman aşımında false. */
    private boolean atisIc(double atisSuresiSn, double timeoutSn) {
        ElapsedTime toplam = new ElapsedTime();
        ElapsedTime besleme = new ElapsedTime();
        boolean beslemeBasladi = false;
        boolean tamamlandi = false;
        boolean eskiManualMode = Superstructure.manualMode;
        // Kısa timeout verilirse yedek plan daha erken devreye girsin.
        double kilitsizAtisSn = Math.min(KILITSIZ_ATIS_SN, timeoutSn * 0.5);

        while (opModeIsActive() && toplam.seconds() < timeoutSn) {
            donguBasi();

            // Yedek plan: hedef bulunamazsa sabit RPM ile, kilit beklemeden at.
            if (!Superstructure.manualMode && toplam.seconds() > kilitsizAtisSn
                    && !Superstructure.isLocked()) {
                Superstructure.manualMode = true;
            }

            Superstructure.setShootSystem();

            // Limelight hedef görüyorsa şasiyi hedefe çevir.
            double donus = Superstructure.aiming ? Superstructure.aimTurn : 0.0;
            ManualDrive.driveOrHold(follower, new DrivePowers(0.0, 0.0, donus));

            // Atış başladı mı (kapılı darbe beslemede: kapı ilk kez açıldı)
            boolean besliyor = Superstructure.isFeeding();
            if (besliyor && !beslemeBasladi) {
                beslemeBasladi = true;
                besleme.reset();
            }
            if (beslemeBasladi && besleme.seconds() > atisSuresiSn) {
                tamamlandi = true;
                break;
            }

            donguSonu();
        }

        Superstructure.stopSystem();
        Superstructure.manualMode = eskiManualMode;
        ManualDrive.driveOrHold(follower, DrivePowers.zero());
        return tamamlandi;
    }

    /** topFirlat döngüsü: Limelight yok, sabit RPM. Atış süresi tamamlanırsa true, zaman aşımında false. */
    private boolean topFirlatIc(double hiz, double atisSuresiSn, double timeoutSn) {
        ElapsedTime toplam = new ElapsedTime();
        ElapsedTime besleme = new ElapsedTime();
        boolean beslemeBasladi = false;
        boolean tamamlandi = false;
        follower.hold(follower.pose()); // atış boyunca olduğu yerde ve açıda dursun

        while (opModeIsActive() && toplam.seconds() < timeoutSn) {
            donguBasi();
            Superstructure.setShootSystem(hiz, true);
            if (Superstructure.isFeeding() && !beslemeBasladi) {
                beslemeBasladi = true;
                besleme.reset();
            }
            if (beslemeBasladi && besleme.seconds() > atisSuresiSn) {
                tamamlandi = true;
                break;
            }
            donguSonu();
        }

        Superstructure.stopSystem();
        return tamamlandi;
    }

    private void bekleIc(double saniye) {
        ElapsedTime sure = new ElapsedTime();
        while (opModeIsActive() && sure.seconds() < saniye) {
            donguBasi();
            donguSonu();
        }
    }

    /** Her döngünün başında: sensörleri oku. */
    private void donguBasi() {
        Superstructure.read();
    }

    /** Her döngünün sonunda: sürüşü ve mekanizmaları güncelle, telemetri gönder. */
    private void donguSonu() {
        follower.update();
        Superstructure.updateLocalization(follower); // vision odometry (dururken düzeltir)
        sonPoz = follower.pose(); // TeleOp için konumu sürekli kaydet
        Superstructure.updateLight();
        Superstructure.periodic();
        Superstructure.write();

        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("açı", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("hedef görülüyor", Superstructure.vision.tv);
        telemetry.addData("VO", Superstructure.localizer.durum());
        telemetry.addData("VO ölçüm", Superstructure.localizer.olcumOzet());
        telemetry.addData("kilitli", Superstructure.isLocked());
        telemetry.addData("RPM", Superstructure.flywheel.getShooterRPM());
        telemetry.update();
    }

    private static double aciFarki(double a, double b) {
        double d = a - b;
        while (d > Math.PI) d -= 2 * Math.PI;
        while (d < -Math.PI) d += 2 * Math.PI;
        return d;
    }
}