package org.firstinspires.ftc.teamcode.blue.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.OtonomTemel;
import org.firstinspires.ftc.teamcode.subsystems.Superstructure;

import java.util.Locale;

// 17 Ara: redTipGarden otonomunun MAVİ kopyası. Sadece isim, kirmiziIttifak() = false ve tag ID'leri değişti.
// Koordinat ve açılar kırmızıyla AYNI (OtonomTemel aynalamaz). Mavi sepet tag'leri: 38-41 ve 42-45.
@Autonomous(name = "blueTipGarden", group = "Autonomous")
public class blueTipGarden extends OtonomTemel {

    // topFirlat hızları (RPM). Başlangıç değerleri yarışmadaki RPM tablosundan (Constant.kRPMMap):
    // uzak atış 1845, yakın atış 1740 (10 Ara kV düzeltmesi: eski 1780 / 1680 ile aynı gerçek hız). Toplar kısa düşerse artır, uzun giderse azalt.
    private static final double UZAK_RPM  = 1830;  // 16 Ara: -100 (redTipFlower ile aynı düşüş). 15 Ara: 1930
    private static final double YAKIN_RPM = 1770;  // 16 Ara: redTipFlower hızı (1880 idi)
    private static final double ORTA_RPM  = (YAKIN_RPM+ UZAK_RPM) / 2;  // başlangıçtan (56, 10) atış


    @Override
    protected Pose baslangicPozu() {
        return poz(7, 16, 0);   // x, y (inç), açı (derece)
    }

    @Override
    protected boolean kirmiziIttifak() {
        return false;
    }

    @Override
    protected void otonom() {
      //  bekle(8);
        konumaGit(40,11,67);
        tagBekle(38,39,40,41, 42,43,44,45).timeout(15);
        double ilkAtisBasi = -1;   // 17 Ara: ilk atışın başladığı an (otonomun kaçıncı saniyesi); -1 = atış yok
        if (ulastiMi()) {
            // Tag gördü: (40,18)'den at, (6,18)'de top al, (40,18)'den tekrar at
            ilkAtisBasi = gecenSure();   // 17 Ara: ilk atış şimdi başlıyor
            bekle(0.5);

            kapiliTopFirlat(YAKIN_RPM,2);   // kapı kapalı, hıza gelince tek tek atar (17 Ara: teleop gibi atış denendi, geri alındı)
            aciyaDon(270);
            konumaGit(8,18,270,1).hiz(1);
            intakeBaslat();

            konumaGit(4,10,270,1).hiz(1);
            konumaGit(4,20,270,0.5).hiz(1);
            konumaGit(4,10,270,0.5).hiz(1);
            konumaGit(40,18,64.3).hiz(1);

            kapiliTopFirlat(YAKIN_RPM,2);   // kapı kapalı, hıza gelince tek tek atar (17 Ara: teleop gibi atış denendi, geri alındı)
            intakeDurdur();;
        }
            konumaGit(10,93,0).hiz(1);

        // 17 Ara: ilk atıştan parka varışa kadar geçen süre. Ekranda otonom bitince de kalır.
        double parkaVaris = gecenSure();
        boolean parkaUlasti = ulastiMi();
        if (ilkAtisBasi >= 0) {
            ekrandaTut("ilk atıştan parka", String.format(Locale.US, "%.1f sn", parkaVaris - ilkAtisBasi));
        } else {
            ekrandaTut("ilk atıştan parka", "atış yapılmadı (tag görülmedi)");
        }
        ekrandaTut("parka varış", String.format(Locale.US, "otonomun %.1f. saniyesi%s",
                parkaVaris, parkaUlasti ? "" : " (ulaşamadı, zaman aşımı)"));

        }
    }
