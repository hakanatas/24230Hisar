package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.lib.FlywheelOtoAyar;
import org.firstinspires.ftc.teamcode.lib.TopSayaci;
import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.flywheel.Flywheel;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/*
 * FLYWHEEL PIDF AYARI (flywheel ağırlığı / dişlisi / motor sayısı değişince). Robot SÜRÜLMEZ.
 *
 *  1) X (çarpı)  : OTOMATİK AYAR (~100 sn). Robotta top OLMASIN. KS, KV ve KP'yi kendisi bulur ve uygular.
 *                  Bitince ekranda "KODA YAZILACAK" satırı çıkar. Nasıl çalıştığı: lib/FlywheelOtoAyar.
 *                  ATIS_RPM için ayar yapar: önce R2 / L2 ile atış hızını seç. Yarıda kesilirse eski değerler döner.
 *
 *  2) O (daire)  : KONTROL. Hedef her ADIM_SN'de ROLANTI_RPM <-> ATIS_RPM arasında gidip gelir.
 *                  Ekranda: hıza çıkma süresi, aşma, titreme, oturma hatası. İstersen D-pad ile elle düzelt.
 *
 *  3) Üçgen      : TOPLA TEST. Flywheel ATIS_RPM'de sabit döner.
 *                  L1 basılı: top al.   R1 basılı: kapı açılır, toplar atılır (FEED_* güçleriyle).
 *                  Her R1 basışı ayrı bir "atış"tır: top sayısı, her topun düşüşü (RPM), toplar arası süre ve
 *                  toparlanma süresi (sn) ölçülür (TopSayaci). Hedef: toparlanma < 0.3 sn.
 *
 *  KARE          : her şeyi durdur.
 *  D-pad ↑/↓     : KP +/- KP_ADIM          D-pad →/←  : KV +/- KV_ADIM
 *  R2 / L2       : ATIS_RPM +/- RPM_ADIM (otomatik ayar sırasında kilitli)
 *  Sağ çubuk ↑/↓ : atışta feeder gücü +/- GUC_ADIM      Sol çubuk ↑/↓ : atışta intake gücü +/- GUC_ADIM
 *                  (sadece bu test için; test kapanınca TeleOp değerlerine döner)
 *  SHARE/BACK    : toparlanma takviyesini (bang-bang) aç/kapa. PID ayarlarken KAPALI tut.
 *
 *  Kayıtlar      : /sdcard/FIRST/flywheel_oto_ayar.csv (X) ve /sdcard/FIRST/flywheel_top_log.csv (Üçgen)
 *  Bulunan değerler robot yeniden başlayınca koddakine döner: iyi KS/KV/KP'yi Flywheel.java'ya YAZ.
 */
@Configurable
@TeleOp(name = "Flywheel PIDF Ayar", group = "Test")
public class FlywheelPIDFAyar extends LinearOpMode {

    public static double ATIS_RPM = 2950; // 24 Ara: toplu testte 2900 kısa kaldı, 2950 daha iyi (22 Ara: 1880 -> 2500, yeni flywheel'de toplar yavaş çıkıyordu)
    /** R2 / L2'ye her basışta ATIS_RPM ne kadar değişsin ve sınırları. */
    public static double RPM_ADIM = 50;
    public static double RPM_EN_AZ = 1000, RPM_EN_COK = 3300; // 23 Ara: 3000 idi, uzak atış denenebilsin
    /** Çubuklarla feeder / intake gücü adımı. */
    public static double GUC_ADIM = 0.05;
    public static double ROLANTI_RPM = 1650;
    public static double ADIM_SN = 3.0;
    /** Ekrandaki ortalama RPM kaç saniyenin ortalaması (sadece gösterim, kontrolü etkilemez). */
    public static double ORTALAMA_SN = 0.5;
    public static double KP_ADIM = 0.005;
    public static double KV_ADIM = 0.00005;
    /** 200 RPM'lik düşüşten toparlanma: bunun altı iyi, ikincisinin üstü yavaş (sn). */
    public static double TOPARLANMA_IYI = 0.30, TOPARLANMA_YAVAS = 0.45;

    private enum Mod { BOS, OTOMATIK, BASAMAK, TOPARLANMA }

    @Override
    public void runOpMode() {
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        Superstructure.init(hardwareMap);
        Superstructure.reset();
        Superstructure.flywheelIdleMode = false; // hızı bu test belirler
        boolean eskiTakviye = Flywheel.BOOST_ENABLED;
        Flywheel.BOOST_ENABLED = false;          // PID'i takviyesiz ayarla
        double eskiFeeder = Superstructure.FEED_FEEDER_POWER, eskiIntake = Superstructure.FEED_INTAKE_POWER;
        boolean[] ayarOnce = new boolean[6];

        telemetry.addLine("Flywheel PIDF ayarı hazır. Robot sürülmez.");
        telemetry.addData("Motor", "%s, oran %.2f", Flywheel.TEK_MOTOR ? "TEK (master)" : "İKİ (master + slave)", Flywheel.ORAN);
        telemetry.addLine("X: OTOMATİK AYAR (top olmasın) | O: kontrol | Üçgen: topla test | Kare: dur");
        telemetry.update();
        waitForStart();

        Mod mod = Mod.BOS;
        ElapsedTime modSaati = new ElapsedTime();
        boolean once[] = new boolean[8];

        // Kontrol (rölanti <-> atış)
        boolean yuksekte = false;
        List<double[]> basamakKaydi = new ArrayList<>();
        FlywheelOtoAyar.Olcum basamak = null;
        double donguMs = 0;
        ElapsedTime donguSaati = new ElapsedTime();

        // Toparlanma
        boolean sonAtiyor = false;
        double atisBirakma = 0; // R1'in bırakıldığı an (atış saatiyle)

        // Ekrandaki anlık hız 42.9 RPM'lik basamaklarla okunuyor, sabit hızda bile ~100 RPM zıplar. Gerçek hız: bu ortalama
        ArrayDeque<double[]> sonHizlar = new ArrayDeque<>(); // {t, rpm}
        ElapsedTime ortSaati = new ElapsedTime();

        while (opModeIsActive()) {
            Superstructure.read();
            double rpm = Superstructure.flywheel.getShooterRPM();
            sonHizlar.addLast(new double[]{ortSaati.seconds(), rpm});
            while (ortSaati.seconds() - sonHizlar.peekFirst()[0] > ORTALAMA_SN && sonHizlar.size() > 1) sonHizlar.removeFirst();
            double ortRpm = 0;
            for (double[] h : sonHizlar) ortRpm += h[1] / sonHizlar.size();
            double t = modSaati.seconds();
            donguMs += 0.05 * (donguSaati.milliseconds() - donguMs);
            donguSaati.reset();

            // ---------------- tuşlar ----------------
            boolean[] tus = {gamepad1.cross, gamepad1.circle, gamepad1.triangle, gamepad1.square,
                    gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_right, gamepad1.dpad_left};
            boolean[] bas = new boolean[8];
            for (int i = 0; i < 8; i++) { bas[i] = tus[i] && !once[i]; once[i] = tus[i]; }
            boolean shareBas = (gamepad1.share || gamepad1.back) && !once7b; once7b = gamepad1.share || gamepad1.back;

            if (bas[0] || bas[1] || bas[2] || bas[3]) { // mod değişiyor: süren otomatik ayarı iptal et
                otoIptal();
                Superstructure.flywheel.clearOpenLoop();
                modSaati.reset(); t = 0;
            }
            if (bas[0]) { // X: otomatik ayar
                mod = Mod.OTOMATIK;
                oto = new FlywheelOtoAyar(ATIS_RPM);
                otoLog.setLength(0);
                eskiKS = Flywheel.KS; eskiKV = Flywheel.KV; eskiKP = Flywheel.KP;
                Flywheel.BOOST_ENABLED = false;
            }
            if (bas[1]) { // O: kontrol
                mod = Mod.BASAMAK;
                yuksekte = false; basamak = null; basamakKaydi.clear();
            }
            if (bas[2]) { // Üçgen: topla test
                mod = Mod.TOPARLANMA;
                atisBitir();
                sayac.sifirla(); toplamTop = 0; atisNo = 0;
            }
            if (bas[3]) mod = Mod.BOS; // Kare: dur

            boolean otoCalisiyor = mod == Mod.OTOMATIK;
            if (!otoCalisiyor) {
                if (bas[4]) Flywheel.KP = yuvarla(Flywheel.KP + KP_ADIM, 4);
                if (bas[5]) Flywheel.KP = Math.max(0, yuvarla(Flywheel.KP - KP_ADIM, 4));
                if (bas[6]) Flywheel.KV = yuvarla(Flywheel.KV + KV_ADIM, 6);
                if (bas[7]) Flywheel.KV = Math.max(0, yuvarla(Flywheel.KV - KV_ADIM, 6));
                if (shareBas) Flywheel.BOOST_ENABLED = !Flywheel.BOOST_ENABLED;
            }

            // RPM / feeder / intake ayarı: her basış (ya da çubuk itişi) bir adım
            boolean[] ayar = {gamepad1.right_trigger > 0.5, gamepad1.left_trigger > 0.5,
                    gamepad1.right_stick_y < -0.6, gamepad1.right_stick_y > 0.6,
                    gamepad1.left_stick_y < -0.6, gamepad1.left_stick_y > 0.6};
            boolean[] ayarBas = new boolean[6];
            for (int i = 0; i < 6; i++) { ayarBas[i] = ayar[i] && !ayarOnce[i]; ayarOnce[i] = ayar[i]; }
            if (!otoCalisiyor && (ayarBas[0] || ayarBas[1])) {
                ATIS_RPM = Math.max(RPM_EN_AZ, Math.min(RPM_EN_COK, ATIS_RPM + (ayarBas[0] ? RPM_ADIM : -RPM_ADIM)));
            }
            if (ayarBas[2]) Superstructure.FEED_FEEDER_POWER = guc(Superstructure.FEED_FEEDER_POWER + GUC_ADIM);
            if (ayarBas[3]) Superstructure.FEED_FEEDER_POWER = guc(Superstructure.FEED_FEEDER_POWER - GUC_ADIM);
            if (ayarBas[4]) Superstructure.FEED_INTAKE_POWER = guc(Superstructure.FEED_INTAKE_POWER + GUC_ADIM);
            if (ayarBas[5]) Superstructure.FEED_INTAKE_POWER = guc(Superstructure.FEED_INTAKE_POWER - GUC_ADIM);

            double feeder = 0, intake = 0;
            boolean kapiAcik = false;

            // ---------------- modlar ----------------
            switch (mod) {
                case BOS:
                    Superstructure.flywheel.setSetpointRPM(0.0);
                    break;

                case OTOMATIK: {
                    oto.guncelle(t, rpm, Superstructure.flywheel.getBatteryVoltage());
                    otoLog.append(String.format(Locale.US, "%.3f,%s,%.2f,%.0f,%.0f,%.4f,%.3f,%.2f\n", t, oto.asama, oto.volt,
                            oto.hedefRpm, rpm, oto.kp, Superstructure.flywheel.getPower(), Superstructure.flywheel.getBatteryVoltage()));
                    if (!oto.calisiyor()) {
                        otoBitir();
                        mod = Mod.BOS;
                    } else if (!Double.isNaN(oto.volt)) {
                        Superstructure.flywheel.setOpenLoopVolts(oto.volt);
                    } else {
                        Superstructure.flywheel.clearOpenLoop();
                        Flywheel.KS = oto.ks; Flywheel.KV = oto.kv; Flywheel.KP = oto.kp;
                        Superstructure.flywheel.setSetpointRPM(oto.hedefRpm);
                    }
                    break;
                }

                case BASAMAK: {
                    if (yuksekte) basamakKaydi.add(new double[]{t, rpm});
                    if (t >= ADIM_SN) {
                        if (yuksekte) basamak = FlywheelOtoAyar.olc(basamakKaydi, Flywheel.KP, ATIS_RPM);
                        yuksekte = !yuksekte;
                        basamakKaydi.clear();
                        modSaati.reset();
                    }
                    Superstructure.flywheel.setSetpointRPM(yuksekte ? ATIS_RPM : ROLANTI_RPM);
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
                    // Sadece kapı açıkken (ve bırakınca SAYIM_KUYRUK_SN daha) say
                    if (kapiAcik && !sonAtiyor) atisBaslat();
                    if (kapiAcik) atisBirakma = atisSaati.seconds();
                    if (atisAcik) {
                        double at = atisSaati.seconds();
                        sayac.guncelle(at, rpm, ATIS_RPM);
                        atisLog.append(String.format(Locale.US, "%d,%.3f,%.0f,%.0f,%.3f,%.2f,%d,%d\n", atisNo, at, ATIS_RPM, rpm,
                                Superstructure.flywheel.getPower(), Superstructure.flywheel.getBatteryVoltage(),
                                kapiAcik ? 1 : 0, sayac.sayi()));
                        if (at - atisBirakma > SAYIM_KUYRUK_SN) atisBitir();
                    }
                    break;
                }
            }

            sonAtiyor = kapiAcik;
            if (mod != Mod.TOPARLANMA) atisBitir();

            if (kapiAcik) Superstructure.gate.open(); else Superstructure.gate.close();
            Superstructure.feeder.setFeederMotor(feeder);
            Superstructure.intake.setIntakeMotor(intake);

            Superstructure.periodic();
            Superstructure.write();

            // ---------------- ekran ----------------
            telemetry.addData("Mod", mod);
            telemetry.addData("Hedef / ORTALAMA RPM", "%.0f / %.0f   (anlık %.0f)", Superstructure.flywheel.getTarget(), ortRpm, rpm);

            if (mod == Mod.OTOMATIK) {
                telemetry.addData("OTOMATİK AYAR", oto.ilerleme());
                telemetry.addData("Geçen süre", "%.0f / ~100 sn  (Kare: iptal)", t);
                for (FlywheelOtoAyar.Olcum o : oto.denemeler) telemetry.addLine("  " + o.ozet());
            } else {
                // X sonucu sadece dururken görünsün: O / Üçgen'de kendi satırlarını ekranın altına itiyordu (Kare: geri gelir)
                if (oto != null && mod == Mod.BOS) otoSonucuYaz();
                telemetry.addData("ATIŞ RPM (R2/L2)", "%.0f", ATIS_RPM);
                telemetry.addData("KS / KV / KP", "%.4f / %.6f / %.4f", Flywheel.KS, Flywheel.KV, Flywheel.KP);
                telemetry.addData("Feeder / intake (sağ/sol çubuk)", "%.2f / %.2f",
                        Superstructure.FEED_FEEDER_POWER, Superstructure.feedIntakePower());
            }
            telemetry.addData("Motor", "%s, oran %.2f, güç %.2f, %.2f V%s", Flywheel.TEK_MOTOR ? "TEK" : "İKİ", Flywheel.ORAN, Superstructure.flywheel.getPower(),
                    Superstructure.flywheel.getBatteryVoltage(), Superstructure.flywheel.isBoosting() ? "  (TAKVİYE)" : "");
            telemetry.addData("Döngü / takviye", "%.0f ms / %s", donguMs, Flywheel.BOOST_ENABLED ? "AÇIK" : "kapalı");

            if (mod == Mod.BASAMAK) {
                telemetry.addLine();
                if (basamak == null) {
                    telemetry.addLine("Kontrol: ilk sonuç için bekle (~6 sn)");
                } else {
                    telemetry.addData("Kontrol: hıza çıkma", "%.2f sn (%.0f -> %.0f)", basamak.toparlanma, ROLANTI_RPM, ATIS_RPM);
                    telemetry.addData("Kontrol: aşma / titreme", "%.0f / %.0f RPM%s", basamak.asma, basamak.titreme,
                            basamak.asma > FlywheelOtoAyar.ASMA_SINIR || basamak.titreme > FlywheelOtoAyar.TITREME_SINIR
                                    ? "  (fazla: KP azalt)" : "  (iyi)");
                    telemetry.addData("Kontrol: oturma hatası", "%+.0f RPM%s", basamak.oturmaHatasi,
                            basamak.oturmaHatasi > 15 ? "  (fazla hızlı: KV azalt)" :
                                    basamak.oturmaHatasi < -15 ? "  (yavaş: KV artır)" : "  (iyi)");
                }
            }
            if (mod == Mod.TOPARLANMA) {
                telemetry.addLine();
                telemetry.addData("Top: bu atış / toplam", "%d / %d", sayac.sayi(), toplamTop + (atisAcik ? sayac.sayi() : 0));
                telemetry.addData("Top: düşüşler (RPM)", sayac.dususOzeti());
                telemetry.addData("Top: toplar arası (sn)", sayac.araOzeti());
                telemetry.addData("Top: son / en kötü toparlanma", "%s / %s", sn(sayac.sonToparlanma), sn(sayac.enKotuToparlanma));
                telemetry.addData("Top: hız toparlanmadan gelen", sayac.erkenTop);
            }
            if (kayitDurumu != null) telemetry.addData("Kayıt", kayitDurumu);
            telemetry.addLine();
            telemetry.addLine("X OTOMATİK AYAR | O kontrol | Üçgen topla | Kare dur");
            telemetry.addLine("R2/L2 RPM | sağ çubuk feeder | sol çubuk intake");
            telemetry.addLine("D-pad ↑↓ KP | →← KV | Share takviye");
            telemetry.update();

            panels.addData("RPM", rpm);
            panels.addData("Hedef RPM", Superstructure.flywheel.getTarget());
            panels.addData("Motor gucu", Superstructure.flywheel.getPower());
            panels.addData("Takviye", Superstructure.flywheel.isBoosting() ? 1 : 0);
            panels.update();
        }
        atisBitir();
        otoIptal(); // yarım kalan otomatik ayarın değerleri TeleOp'a taşınmasın
        Superstructure.flywheel.clearOpenLoop();
        Flywheel.BOOST_ENABLED = eskiTakviye; // TeleOp takviyesiz kalmasın
        Superstructure.FEED_FEEDER_POWER = eskiFeeder; // testteki feeder / intake ayarı TeleOp'a taşınmasın
        Superstructure.FEED_INTAKE_POWER = eskiIntake;
    }

    private boolean once7b = false;

    // ---------------- otomatik ayar ----------------
    private FlywheelOtoAyar oto = null;
    private final StringBuilder otoLog = new StringBuilder();
    private double eskiKS, eskiKV, eskiKP;

    /** Otomatik ayar bitti: iyi ise uygula, hata varsa eski değerlere dön. Kaydı dosyaya yaz. */
    private void otoBitir() {
        Superstructure.flywheel.clearOpenLoop();
        boolean iyi = oto.asama == FlywheelOtoAyar.Asama.BITTI;
        Flywheel.KS = iyi ? yuvarla(oto.ks, 4) : eskiKS;
        Flywheel.KV = iyi ? yuvarla(oto.kv, 6) : eskiKV;
        Flywheel.KP = iyi ? yuvarla(oto.kp, 4) : eskiKP;
        String ozet = String.format(Locale.US, "# oto ayar %s motor, RPM %.0f, %s, KS %.4f KV %.6f KP %.4f, R2 %.4f tau %.2f\n",
                Flywheel.TEK_MOTOR ? "tek" : "iki", oto.atisRpm(), oto.ilerleme(), Flywheel.KS, Flywheel.KV, Flywheel.KP, oto.r2, oto.tau);
        dosyayaEkle("flywheel_oto_ayar.csv", ozet + "t,asama,volt,hedef,rpm,kp,guc,batarya\n" + otoLog, "otomatik ayar");
    }

    /** Otomatik ayar yarıda kesildiyse eski değerlere dön. */
    private void otoIptal() {
        if (oto == null || !oto.calisiyor()) return;
        Flywheel.KS = eskiKS; Flywheel.KV = eskiKV; Flywheel.KP = eskiKP;
        oto = null;
    }

    private void otoSonucuYaz() {
        if (oto.hata != null) {
            telemetry.addData("OTOMATİK AYAR OLMADI", oto.hata);
            telemetry.addLine("Eski değerler geri yüklendi.");
            return;
        }
        FlywheelOtoAyar.Olcum o = oto.sonuc;
        telemetry.addLine("==== KODA YAZILACAK (fotoğrafını çek) ====");
        telemetry.addLine(String.format(Locale.US, "KS %.4f   KV %.6f   KP %.4f", oto.ks, oto.kv, oto.kp));
        telemetry.addData("Toparlanma (200 RPM düşüş)", "%.2f sn %s", o.toparlanma,
                o.toparlanma <= TOPARLANMA_IYI ? "(İYİ)" : o.toparlanma <= TOPARLANMA_YAVAS ? "(SINIRDA)" : "(YAVAŞ)");
        telemetry.addData("Motorun sınırı", "%.2f sn", oto.motorSiniriSn);
        telemetry.addData("Aşma / titreme / hata", "%.0f / %.0f / %+.0f RPM%s", o.asma, o.titreme, o.oturmaHatasi,
                o.kabul ? "" : "  (FAZLA: KP'yi bir adım azalt)");
        telemetry.addData("Gereken volt / R² / tau", "%.2f V / %.3f / %.2f sn", oto.ks + oto.kv * oto.atisRpm(), oto.r2, oto.tau);
        telemetry.addLine("==========================");
    }

    private void dosyayaEkle(String ad, String metin, String ne) {
        try (FileWriter w = new FileWriter(new File(AppUtil.FIRST_FOLDER, ad), true)) {
            w.write(metin);
            kayitDurumu = ne + " yazıldı";
        } catch (IOException e) {
            kayitDurumu = "YAZILAMADI: " + e.getMessage();
        }
    }

    // ---------------- top sayımı ve kayıt ----------------
    /** R1 bırakıldıktan sonra bu kadar daha say (son topun düşüşü kaçmasın). */
    public static double SAYIM_KUYRUK_SN = 0.5;
    private final TopSayaci sayac = new TopSayaci();
    private final ElapsedTime atisSaati = new ElapsedTime();
    private final StringBuilder atisLog = new StringBuilder();
    private boolean atisAcik = false;
    private int atisNo = 0, toplamTop = 0;
    private String kayitDurumu = null;

    private void atisBaslat() {
        atisBitir(); // önceki atışın kuyruğu sürüyorsa kapat
        sayac.sifirla();
        atisSaati.reset();
        atisLog.setLength(0);
        atisNo++;
        atisAcik = true;
    }

    /** Atışı kapatır, toplam sayıya ekler ve hız kaydını dosyaya yazar. */
    private void atisBitir() {
        if (!atisAcik) return;
        atisAcik = false;
        toplamTop += sayac.sayi();
        dosyayaEkle("flywheel_top_log.csv", String.format(Locale.US,
                "# %s atis %d: sayilan top %d, RPM %.0f, KS %.4f KV %.6f KP %.4f, feeder %.2f intake %.2f\n",
                new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date()), atisNo, sayac.sayi(), ATIS_RPM,
                Flywheel.KS, Flywheel.KV, Flywheel.KP, Superstructure.FEED_FEEDER_POWER, Superstructure.FEED_INTAKE_POWER)
                + "atis,t,hedef,rpm,guc,batarya,kapi,top\n" + atisLog, "atış " + atisNo);
    }

    private static String sn(double v) { return Double.isNaN(v) ? "-" : String.format("%.2f sn", v); }

    /** 0..1 arasında, 0.01'e yuvarlanmış güç. */
    private static double guc(double v) { return Math.max(0.0, Math.min(1.0, yuvarla(v, 2))); }

    private static double yuvarla(double v, int basamak) {
        double k = Math.pow(10, basamak);
        return Math.round(v * k) / k;
    }
}
