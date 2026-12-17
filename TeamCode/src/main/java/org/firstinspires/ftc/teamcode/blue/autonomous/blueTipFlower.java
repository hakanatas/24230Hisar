package org.firstinspires.ftc.teamcode.blue.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.OtonomTemel;

/**
 * Flower otonomu (KAPILI atış). Atışlar kapiliTopFirlat ile:
 * kapı kapalıyken flywheel istenen hıza gelir, kapı kısa açılır, toplar TEK TEK aynı hızla gider.
 * Amaç: daha yavaş ama daha stabil, garanti atış. Kapı ayarları: Superstructure.PULSE_*.
 * Açılar 17 Ara Limelight kaydından (tam merkez = robot açısı - tx). 17 Ara: sahada güzel çalıştı.
 */
// 17 Ara: redTipFlower otonomunun MAVİ kopyası. Sadece isim, kirmiziIttifak() = false ve tag ID'leri değişti.
// Koordinat ve açılar kırmızıyla AYNI (OtonomTemel aynalamaz). Mavi sepet tag'leri: 38-41 ve 42-45.
@Autonomous(name = "blueTipFlower", group = "Autonomous")
public class blueTipFlower extends OtonomTemel {

    /** Atış hızı. 17 Ara LL kaydı: 3 atışta da tablo 1780 seçti (139-148 cm). Kısa düşerse artır, uzun giderse azalt. */
    private static final double YAKIN_RPM = 1780;
    /** Kapılı atışta ilk top atıldıktan sonra kaç sn atılsın. Son top kalıyorsa artır, robot boş bekliyorsa azalt. */
    private static final double KAPILI_ATIS_SN = 2.5;

    @Override
    protected Pose baslangicPozu() {
        return poz(40, 7, 90);   // x, y (inç), açı (derece)
    }

    @Override
    protected boolean kirmiziIttifak() {
        return false;
    }

    @Override
    protected void otonom() {
        // 1. atış: (40,18)'den. 17 Ara LL kaydı: tam merkez 64.3° (robot 64.4°, tx +0.1)
        konumaGit(40,10,67.3);
        kapiliTopFirlat(YAKIN_RPM, KAPILI_ATIS_SN);

        // Flower'dan top al
        konumaGit(25,48,180);
        aciyaDon(180);
        topAl(10);
        intakeDurdur();
        kolKaldir();

        // Güvence: 0°'ye dön, mavi sepetin tag'lerini ara (iki yüzü de: 38-41 ve 42-45). Görmezse süre kadar kaybeder.
        aciyaDon(0);
        sagaKay(10);
        tagBekle(38,39,40,41, 42,43,44,45).timeout(0.5);

        if (ulastiMi()) {
            // Tag gördü: (40,18)'den bir atış daha, sonra (35,118)'de top al
            konumaGit(40,18,64.3);
            kapiliTopFirlat(YAKIN_RPM, KAPILI_ATIS_SN);
            konumaGit(35,48,90);
            konumaGit(35,118,90);
        } else {
            // Tag görmedi: (40,124)'ten at, sonra (48,118)'de top al
            aciyaDon(293);
            konumaGit(35,122,293).hiz(0.8);
            konumaGit(40,124,294.8);   // 17 Ara LL kaydı: tam merkez 294.8° (robot 295.6°, tx +0.7)
            kapiliTopFirlat(YAKIN_RPM, KAPILI_ATIS_SN);
            aciyaDon(90);

        }

        // İki yolda da aynı: top al, (40,124)'ten at, park et
        konumaGit(48,118,90).hiz(0.8);
        topAl(9);
        kolKaldir();
        konumaGit(40,124,295.4);   // 17 Ara LL kaydı: tam merkez 295.4° (robot 296.6°, tx +1.2)
        bekle(0.25);
        intakeDurdur();            // intake atış noktasına kadar çalışsın, toplar iyice otursun
        kapiliTopFirlat(YAKIN_RPM, KAPILI_ATIS_SN);
        parket();
    }

    /** Kolu indir, intake'i çalıştır, inç kadar ileri gidip geri gel. Intake çalışmaya devam eder. */
    private void topAl(double inc) {
        kolIndir();
        intakeBaslat();
        ileriGit(inc, 1.5);
        bekle(0.5);
        geriGit(inc);
    }

    /** Park yerine git. */
    private void parket() {
        konumaGit(32,125,90).hiz(0.8);
        aciyaDon(90);
        konumaGit(32,63,90).hiz(0.85);
        solaKay(15);
        konumaGit(14,93,90).hiz(0.55);
    }
}
