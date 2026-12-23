package org.firstinspires.ftc.teamcode.lib;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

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
    public static double ATIS_SURESI_SN = 1.5; // 15 Ara: 1.4 -> 1.5 (seri besleme)
    /** Limelight hedefe kilitlenemezse bu kadar saniye sonra kilitsiz atış yapılır. */
    public static double KILITSIZ_ATIS_SN = 3.0; // 16 Ara: kayıt otonomu için Limelight'a kilitlenme süresi bol kalsın
    /**
     * Sürüşte varsayılan hız (0..1). 1 = Pedro'nun izin verdiği en yüksek hız.
     * Bir adıma özel hız için:  konumaGit(40, 120, 300).hiz(0.5);
     */
    public static double VARSAYILAN_HIZ = 0.8;
    /** Sürüşte izin verilen en yüksek hız (0..1). .hiz(1.0) yazılsa bile bunu geçmez. */
    public static double EN_YUKSEK_HIZ = 0.8;
    /** Intake kolunun inip kalkması için beklenen süre. */
    public static double KOL_HAREKET_SURESI_SN = 0.4;
    /**
     * true: otonomdaki atışlar (topFirlat, atisYap) KAPILI DARBE besleme ile yapılır. Kapı her topta
     * kapanır, flywheel toparlanınca kısa açılır; toplar tek tek ve aynı hızda gider. Daha isabetli ama
     * daha yavaş: atış süresini (topFirlat'ın 2. parametresi) 4 top için ~2.5 sn yap.
     * TeleOp'u etkilemez: atış bitince eski ayara döner. Ayarlar: Superstructure.PULSE_*.
     */
    public static boolean OTONOM_KAPILI_ATIS = false; // 15 Ara: kapatıldı, otonom da TeleOp gibi seri besler

    /** 15 Ara: otonom atışta feeder gücü TeleOp'takinden (Superstructure.FEED_FEEDER_POWER) bu kadar düşük.
     *  Feeder ve intake ikisi de bu kadar düşer: teleop 0.9/0.8 -> otonom 0.7/0.6. Atış bitince eski güce döner. */
    /** 17 Ara: otonom atışta seri besleme, hız hedefin bu kadar (RPM) üstüne çıkınca durur (teleop'ta
     *  Superstructure.ARALIKSIZ_UST_SINIR_RPM = 50). redTipFlower 2. atışta 2 top uzun gitti: 1780 hedefte ölçüm
     *  1828.6 (+48.6) iken de besliyordu. 25 ile 1800'de (+20) besler, 1828.6'da bekler. Atış bitince eski değere döner. */
    public static double OTONOM_ARALIKSIZ_UST_SINIR_RPM = 25.0;

    /** 17 Ara: otonomda top alırken (intakeBaslat) intake gücü (0..1). TeleOp L1 gücü ayrı: Superstructure.ALIS_INTAKE_POWER (0.9). */
    public static double OTONOM_INTAKE_GUCU = 1.0;
    public static double OTONOM_FEEDER_EKSIK = 0.0; // 16 Ara: teleop 0.7/0.65 oldu, otonom da aynı (önceki otonom 0.7/0.6 ile neredeyse aynı)
    /** 18 Ara: otonom atışta (teleopGibiTopFirlat / topFirlat) kapı açıkken feeder ve intake gücü.
     *  TeleOp'un FEED_FEEDER_POWER / FEED_INTAKE_POWER (0.55 / 0.45) değerlerinden bağımsız; atış bitince TeleOp değerleri geri gelir.
     *  kapiliTopFirlat bunları kullanmaz (o Superstructure.PULSE_PRESS_* ile bastırır). */
    public static double OTONOM_ATIS_FEEDER_GUCU = 0.7;
    public static double OTONOM_ATIS_INTAKE_GUCU = 0.6;
    /** 23 Ara: otonomda atışlar arasında flywheel'in döndüğü hız (TeleOp: Superstructure.ROLANTI_RPM = 1650).
     *  Atış 2900 RPM olunca 1650'den hızlanmak ~1.1 sn sürüyordu, 2600'den ~0.4 sn (hesap, 12 V). */
    public static double OTONOM_ROLANTI_RPM = 2600.0;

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
        private double hiz = Double.NaN; // NaN = VARSAYILAN_HIZ

        private Adim(AdimIsi is, double varsayilanTimeoutSn) {
            this.is = is;
            this.timeoutSn = varsayilanTimeoutSn;
        }

        /** Adım en fazla bu kadar saniye sürer; bitmezse bırakılır ve sonraki adıma geçilir. */
        public Adim timeout(double saniye) {
            this.timeoutSn = saniye;
            return this;
        }

        /**
         * Sürüş adımının hızı (0..1). Verilmezse VARSAYILAN_HIZ kullanılır, EN_YUKSEK_HIZ'ı geçmez.
         * Örnek:  konumaGit(40, 120, 300).hiz(0.5);      // yarı hızla git
         *         konumaGit(40, 120, 300, 3).hiz(0.4);   // 3 sn zaman aşımı + 0.4 hız
         * Dönme / atış / bekleme adımlarında etkisi yoktur.
         */
        public Adim hiz(double hiz) {
            this.hiz = hiz;
            return this;
        }
    }

    /** 17 Ara: son tagBekle sonucu, otonom boyunca ekranda kalır (tag kontrolü neden tutmadı görmek için). */
    private String sonTagKontrolu = "-";
    private String sonGorulenTaglar = "-";
    /** 17 Ara: ekrandaTut() ile yazılan satırlar; otonom boyunca ve bittikten sonra da ekranda kalır. */
    private final Map<String, String> kaliciSatirlar = new LinkedHashMap<>();

    private Adim bekleyenAdim = null;
    private boolean sonAdimUlasti = true;
    /** Şu an çalışan adımın hızı (gitIc kullanır). */
    private double aktifHiz = 1.0;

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
        aktifHiz = Double.isNaN(adim.hiz) ? VARSAYILAN_HIZ : adim.hiz;
        sonAdimUlasti = adim.is.calistir(adim.timeoutSn);
    }

    private final ElapsedTime otonomSaati = new ElapsedTime();

    /**
     * Başlat'a basıldığından beri geçen süre (saniye).
     * Önce bekleyen adımı çalıştırır, yani değer o adım bittiği anın süresidir.
     * Örnek: if (gecenSure() < 20) { ... zaman var, bir tur daha ... }
     */
    public double gecenSure() {
        bekleyeniCalistir();
        return otonomSaati.seconds();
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
        // TeleOp'un grup ayarı (vision ortak nesne) otonoma taşınmasın: otonom eskisi gibi ham tx/ty
        Superstructure.vision.setTargetGroups("");
        Superstructure.reset();
        Superstructure.flywheelIdleRPM = OTONOM_ROLANTI_RPM; // reset'ten SONRA olmalı (reset TeleOp değerini yazar)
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

        otonomSaati.reset(); // Başlat'a basıldı: süre 0'dan başlar
        AtisKayit.basla(getClass().getSimpleName()); // 16 Ara: Limelight'lı atış kaydı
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
     * 16 Ara: Limelight ile nişan + RPM tablosu; tag KİLİTLENEMEZSE (ters ışık) KILITSIZ_ATIS_SN sonra
     * robot o an nereye bakıyorsa oraya yedekRpm ile atar (topFirlat gibi). Her atış AtisKayit'a yazılır.
     * Örnek: konumaGit(60, 14, 90); atisYap(1.5, 1770);
     */
    public Adim atisYap(final double atisSuresiSn, final double yedekRpm) {
        return adimEkle(ATIS_ZAMAN_ASIMI_SN, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                double eskiRpm = Superstructure.RPM;
                Superstructure.RPM = yedekRpm; // yedek planda (manualMode) kullanılan hız
                try {
                    return atisIc(atisSuresiSn, timeoutSn);
                } finally {
                    Superstructure.RPM = eskiRpm;
                }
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
                return topFirlatIc(hiz, saniye, timeoutSn, OTONOM_KAPILI_ATIS, false);
            }
        });
    }

    /** topFirlat(hiz, saniye) ile aynı, son parametre zaman aşımı (saniye). */
    public Adim topFirlat(double hiz, double saniye, double timeoutSn) {
        return topFirlat(hiz, saniye).timeout(timeoutSn);
    }

    /**
     * 16 Ara: KAPILI topFirlat (Limelight yok). Kapı kapalıyken toplar kapıya dayanır; flywheel istenen hıza
     * (Superstructure.PULSE_RPM_TOL içine) gelince kapı kısa açılır, feeder durur, sadece öndeki top gider.
     * Kapı kapanır, hız yine oturunca sıradaki top. Toplar TEK TEK ve hep aynı hızda gider: daha yavaş ama daha stabil.
     * Ayarlar: Superstructure.PULSE_* (sadece kapılı atışta kullanılır, TeleOp'u etkilemez).
     *
     * Örnek:  konumaGit(40, 18, 60);
     *         kapiliTopFirlat(1770, 2.5);   // 1770 RPM, ilk top atıldıktan sonra 2.5 sn tek tek at
     */
    public Adim kapiliTopFirlat(final double hiz, final double saniye) {
        return adimEkle(ATIS_ZAMAN_ASIMI_SN, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                return topFirlatIc(hiz, saniye, timeoutSn, true, false);
            }
        });
    }

    /**
     * 17 Ara TEST: TeleOp'taki GÜNCEL atış şekli (Limelight yok, sabit RPM):
     * kapı kapalıyken feeder + intake durur (toplar kapıya bastırılmaz), hız oturunca kapı açılır,
     * Superstructure.KAPI_ONCE_GECIKME_SN (0.2 sn) sonra feeder + intake başlar ve toplar ARALIKSIZ beslenir.
     * Saniye, kapı açıldığı andan sayılır (0.2 sn bekleme de içinde).
     * İyi olmazsa geri almak için: teleopGibiTopFirlat -> kapiliTopFirlat
     *
     * Örnek:  konumaGit(40, 18, 64.3);
     *         teleopGibiTopFirlat(1770, 2);
     */
    public Adim teleopGibiTopFirlat(final double hiz, final double saniye) {
        return adimEkle(ATIS_ZAMAN_ASIMI_SN, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                return topFirlatIc(hiz, saniye, timeoutSn, false, true);
            }
        });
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
        Superstructure.intake.setIntakeMotor(OTONOM_INTAKE_GUCU); // 17 Ara: otonomda 1.0 (TeleOp 0.9 kalır)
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

    /**
     * Verilen AprilTag'lerden birini görene kadar olduğu yerde bekler.
     * Varsayılan: sınırsız bekler. Süre sınırı için: tagBekle(34,35,36,37).timeout(3);
     * Gördüyse ulastiMi() true, süre dolduysa false döner:
     *     tagBekle(34,35,36,37).timeout(3);
     *     if (ulastiMi()) { ... gördü ... } else { ... görmedi ... }
     * ID yazmazsan HERHANGİ bir tag'i bekler:  tagBekle().timeout(1);
     */
    public Adim tagBekle(final int... idler) {
        return adimEkle(ZAMAN_ASIMI_YOK, new AdimIsi() {
            public boolean calistir(double timeoutSn) {
                ElapsedTime sure = new ElapsedTime();
                sonGorulenTaglar = "-";
                while (opModeIsActive() && sure.seconds() < timeoutSn) {
                    donguBasi();
                    boolean gordu = idler.length == 0
                            ? Superstructure.vision.seesAnyTag()
                            : Superstructure.vision.seesTag(idler);
                    if (gordu) {
                        sonTagKontrolu = String.format(Locale.US, "GÖRDÜ %.1f sn (görülen: %s)",
                                sure.seconds(), Superstructure.vision.allTagIds);
                        donguSonu();
                        return true;
                    }
                    if (!"-".equals(Superstructure.vision.allTagIds)) {
                        sonGorulenTaglar = Superstructure.vision.allTagIds;
                    }
                    telemetry.addData("tag bekleniyor", "%.1f sn", sure.seconds());
                    donguSonu();
                }
                // 17 Ara: aranan tag gelmedi; o sürede BAŞKA tag görüldüyse ekranda kalsın (hangi ID'yi eklemeli?)
                sonTagKontrolu = "GÖRMEDİ (bu sürede görülen başka tag'ler: " + sonGorulenTaglar + ")";
                return false;
            }
        });
    }

    /**
     * 17 Ara: ekrana, otonom boyunca (ve otonom bittikten sonra da) kalan bir satır yazar.
     * Önce sıradaki adımı çalıştırır, yani satır o adım bittiği anda yazılır.
     * Aynı başlıkla tekrar çağırılırsa satır güncellenir. Örnek:
     *     ekrandaTut("parka varış", "12.3 sn");
     */
    public void ekrandaTut(String baslik, String deger) {
        bekleyeniCalistir();
        kaliciSatirlar.put(baslik, deger);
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
        double hiz = Math.max(0.05, Math.min(Math.min(1.0, EN_YUKSEK_HIZ), aktifHiz));
        if (hiz < 1.0) {
            // Hız sınırı (inç/sn): en yüksek ileri hızın 'hiz' katı. Sadece bu yol için geçerli.
            double sinirInSn = hiz * Constants.foresightConfig.maxAchievableForwardVelocity.get();
            yol = yol.with(
                    Constants.foresightConfig.maxPathSpeed.at(sinirInSn),
                    Constants.foresightConfig.maxVelocityConstraint.at(sinirInSn));
        }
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
        boolean eskiPulse = Superstructure.PULSE_MODE;
        Superstructure.PULSE_MODE = OTONOM_KAPILI_ATIS;
        double eskiFeeder = Superstructure.FEED_FEEDER_POWER;
        Superstructure.FEED_FEEDER_POWER = Math.max(0.0, eskiFeeder - OTONOM_FEEDER_EKSIK);
        boolean eskiAraliksiz = Superstructure.ARALIKSIZ_BESLEME;
        double eskiUstSinir = Superstructure.ARALIKSIZ_UST_SINIR_RPM;
        Superstructure.ARALIKSIZ_UST_SINIR_RPM = OTONOM_ARALIKSIZ_UST_SINIR_RPM;
        boolean eskiKapiOnce = Superstructure.KAPI_ONCE_AC;
        Superstructure.KAPI_ONCE_AC = false; // 17 Ara: kapı-önce-aç testi sadece TeleOp'ta; otonom eski davranışla atar
        // 16 Ara: otonom da teleop gibi aralıksız (±ARALIKSIZ_*_SINIR bandında) besler
        double eskiIntake = Superstructure.FEED_INTAKE_POWER;
        Superstructure.FEED_INTAKE_POWER = Math.max(0.0, eskiIntake - OTONOM_FEEDER_EKSIK);

        try {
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
                // 16 Ara: Limelight robotu hedefe çevirdi, atış başlıyor: konum/açı/RPM'i kaydet
                Pose p = follower.pose();
                AtisKayit.kaydet(p.x(), p.y(), AtisKayit.aci0_360(Math.toDegrees(p.heading())),
                        Superstructure.flywheel.getTarget(), !Superstructure.manualMode,
                        Superstructure.vision.tx, Superstructure.vision.ty, Superstructure.vision.tyMesafeCm(),
                        atisSuresiSn);
            }
            if (beslemeBasladi && besleme.seconds() > atisSuresiSn) {
                tamamlandi = true;
                break;
            }

            donguSonu();
        }
        } finally {
            Superstructure.PULSE_MODE = eskiPulse;
            Superstructure.FEED_FEEDER_POWER = eskiFeeder;
            Superstructure.FEED_INTAKE_POWER = eskiIntake;
            Superstructure.ARALIKSIZ_BESLEME = eskiAraliksiz;
            Superstructure.ARALIKSIZ_UST_SINIR_RPM = eskiUstSinir;
            Superstructure.KAPI_ONCE_AC = eskiKapiOnce;
        }

        Superstructure.stopSystem();
        Superstructure.manualMode = eskiManualMode;
        ManualDrive.driveOrHold(follower, DrivePowers.zero());
        return tamamlandi;
    }

    /** topFirlat döngüsü: Limelight yok, sabit RPM. Atış süresi tamamlanırsa true, zaman aşımında false. */
    private boolean topFirlatIc(double hiz, double atisSuresiSn, double timeoutSn, boolean kapili, boolean kapiOnce) {
        ElapsedTime toplam = new ElapsedTime();
        ElapsedTime besleme = new ElapsedTime();
        boolean beslemeBasladi = false;
        boolean tamamlandi = false;
        // 17 Ara: eskiden burada follower.hold(follower.pose()) vardı: robot konumaGit/aciyaDon'un hedef açısına
        // tam oturmadan atış başlarsa O ANKİ açıyı (örn. 292.4) kilitliyordu. Artık döngüde driveOrHold çağrılıyor:
        // Pedro zaten hedefi tutuyorsa (konumaGit/aciyaDon sonrası) hedef açıyı tutmaya devam eder, tutmuyorsa olduğu yerde durur.
        // (Limelight'lı atisYap da böyle çalışıyor; kayıttaki açılar bu yüzden tam hedef açı çıkıyordu.)
        boolean eskiPulse = Superstructure.PULSE_MODE;
        Superstructure.PULSE_MODE = kapili; // true ise kapı kapatarak tek tek atar
        double eskiFeeder = Superstructure.FEED_FEEDER_POWER;
        Superstructure.FEED_FEEDER_POWER = OTONOM_ATIS_FEEDER_GUCU; // 18 Ara: otonoma özel (TeleOp 0.55 kalır)
        boolean eskiAraliksiz = Superstructure.ARALIKSIZ_BESLEME;
        double eskiUstSinir = Superstructure.ARALIKSIZ_UST_SINIR_RPM;
        Superstructure.ARALIKSIZ_UST_SINIR_RPM = OTONOM_ARALIKSIZ_UST_SINIR_RPM;
        boolean eskiKapiOnce = Superstructure.KAPI_ONCE_AC;
        Superstructure.KAPI_ONCE_AC = kapiOnce; // 17 Ara: sadece teleopGibiTopFirlat'ta true (kapı önce açılır, 0.2 sn sonra besler)
        // 16 Ara: otonom da teleop gibi aralıksız (±ARALIKSIZ_*_SINIR bandında) besler
        double eskiIntake = Superstructure.FEED_INTAKE_POWER;
        Superstructure.FEED_INTAKE_POWER = OTONOM_ATIS_INTAKE_GUCU; // 18 Ara: otonoma özel (TeleOp 0.45 kalır)

        try {
            while (opModeIsActive() && toplam.seconds() < timeoutSn) {
                donguBasi();
                ManualDrive.driveOrHold(follower, DrivePowers.zero()); // atış boyunca hedef konum/açıda dursun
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
        } finally {
            Superstructure.PULSE_MODE = eskiPulse; // TeleOp eski ayarla devam etsin
            Superstructure.FEED_FEEDER_POWER = eskiFeeder;
            Superstructure.FEED_INTAKE_POWER = eskiIntake;
            Superstructure.ARALIKSIZ_BESLEME = eskiAraliksiz;
            Superstructure.ARALIKSIZ_UST_SINIR_RPM = eskiUstSinir;
            Superstructure.KAPI_ONCE_AC = eskiKapiOnce;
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

        telemetry.addData("süre", "%.1f sn", otonomSaati.seconds());
        for (Map.Entry<String, String> satir : kaliciSatirlar.entrySet()) {   // 17 Ara: ekrandaTut()
            telemetry.addData(satir.getKey(), satir.getValue());
        }
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("açı", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("hedef görülüyor", Superstructure.vision.tv);
        telemetry.addData("görülen tag'ler", Superstructure.vision.allTagIds); // 17 Ara
        telemetry.addData("son tag kontrolü", sonTagKontrolu);
        telemetry.addData("VO", Superstructure.localizer.durum());
        telemetry.addData("VO ölçüm", Superstructure.localizer.olcumOzet());
        telemetry.addData("kilitli", Superstructure.isLocked());
        telemetry.addData("RPM", Superstructure.flywheel.getShooterRPM());
        AtisKayit.goster(telemetry); // 16 Ara: Limelight'lı atış kaydı
        telemetry.update();

        // Panels Graph için (sadece "isim: sayı" satırlarını çizer)
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        panels.addData("RPM", Superstructure.flywheel.getShooterRPM());
        panels.addData("Hedef RPM", Superstructure.flywheel.getTarget());
        panels.addData("Motor gucu", Superstructure.flywheel.getPower());
        panels.addData("Batarya V", Superstructure.flywheel.getBatteryVoltage());
        panels.addData("Takviye", Superstructure.flywheel.isBoosting() ? 1 : 0);
        panels.addData("sure", otonomSaati.seconds());
        panels.update();
    }

    private static double aciFarki(double a, double b) {
        double d = a - b;
        while (d > Math.PI) d -= 2 * Math.PI;
        while (d < -Math.PI) d += 2 * Math.PI;
        return d;
    }
}