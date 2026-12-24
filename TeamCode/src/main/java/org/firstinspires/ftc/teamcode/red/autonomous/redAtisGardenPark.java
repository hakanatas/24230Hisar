package org.firstinspires.ftc.teamcode.red.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.OtonomTemel;
import org.firstinspires.ftc.teamcode.subsystems.Superstructure;

import java.util.Locale;

@Autonomous(name = "\uD83D\uDD34AtisGardenPark", group = "Autonomous")
public class redAtisGardenPark extends OtonomTemel {   // 17 Ara: redTipGarden'ın kopyası

    // topFirlat hızları (RPM). Başlangıç değerleri yarışmadaki RPM tablosundan (Constant.kRPMMap):
    // uzak atış 1845, yakın atış 1740 (10 Ara kV düzeltmesi: eski 1780 / 1680 ile aynı gerçek hız). Toplar kısa düşerse artır, uzun giderse azalt.
    private static final double UZAK_RPM  = 1830;  // 16 Ara: -100 (redTipFlower ile aynı düşüş). 15 Ara: 1930
    private static final double YAKIN_RPM = 2950; // 24 Ara: top testi, 2900 kısa kaldı (eski flywheel: 1820). 16 Ara: redTipFlower hızı (1880 idi)
    private static final double ORTA_RPM  = (YAKIN_RPM+ UZAK_RPM) / 2;  // başlangıçtan (56, 10) atış


    @Override
    protected Pose baslangicPozu() {
        return poz(7, 15.35, 0);   // x, y (inç), açı (derece)
    }

    @Override
    protected boolean kirmiziIttifak() {
        return true;
    }

    @Override
    protected void otonom() {
        bekle(10);
        konumaGit(40,12,67);
        // Kırmızı sepetin İKİ yüzü var: 30-33 ve 34-37 (Vision.RED_TAG_GROUPS). (40,18)'den 64°'ye bakınca
        // görünen yüz büyük ihtimalle 34-37. 17 Ara: sadece 30-33 aranınca tag görünse de atış yapmıyordu.
        tagBekle( 34,35,36,37).timeout(15);
        double ilkAtisBasi = -1;   // 17 Ara: ilk atışın başladığı an (otonomun kaçıncı saniyesi); -1 = atış yok
        if (ulastiMi()) {
            if (gecenSure() <20) {
                // Tag gördü: (40,18)'den at, (6,18)'de top al, (40,18)'den tekrar at
                ilkAtisBasi = gecenSure();   // 17 Ara: ilk atış şimdi başlıyor
                bekle(0.5);
                teleopGibiTopFirlat(2950,2);   // kapılı atış (18 Ara: TeleOp gibi atış denendi, geri alındı)
                konumaGit(40,18,67);
                aciyaDon(270);
                konumaGit(8,18,270,1).hiz(1);
                intakeBaslat();
                konumaGit(4,10,270,1).hiz(1);
                konumaGit(4,20,270,0.5).hiz(1);
                //atış için konuma gidiyor
                konumaGit(40,11,67,2).hiz(1);
                intakeDurdur();
                teleopGibiTopFirlat(2950,2);   // kapılı atış (18 Ara: TeleOp gibi atış denendi, geri alındı)
                konumaGit(10,93,0).hiz(1);

            } else {

            }

        }
        else {
            intakeDurdur();
            konumaGit(10,93,0).hiz(1);

        }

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
