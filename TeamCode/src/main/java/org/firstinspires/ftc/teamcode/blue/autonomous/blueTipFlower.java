package org.firstinspires.ftc.teamcode.blue.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.OtonomTemel;
import org.firstinspires.ftc.teamcode.subsystems.Superstructure;

@Autonomous(name = "blueTipFlower", group = "Autonomous")
public class blueTipFlower extends OtonomTemel {

    // topFirlat hızları (RPM). Başlangıç değerleri yarışmadaki RPM tablosundan (Constant.kRPMMap):
    // uzak atış 1845, yakın atış 1740 (10 Ara kV düzeltmesi: eski 1780 / 1680 ile aynı gerçek hız). Toplar kısa düşerse artır, uzun giderse azalt.
    private static final double UZAK_RPM  = 1845;  // başlangıçtan (56, 10) atış
    private static final double YAKIN_RPM = 1770;  // (40, 120-122) noktasından atış

    @Override
    protected Pose baslangicPozu() {
        return poz(56, 7, 90);   // x, y (inç), açı (derece)
    }

    @Override
    protected boolean kirmiziIttifak() {
        return false;
    }

    @Override
    protected void otonom() {
        ileriGit(3);
        topFirlat(UZAK_RPM, ATIS_SURESI_SN);   // Limelight yok: robot 90°'ye bakarak atar
        konumaGit(25,48,180);
        kolIndir();
        intakeBaslat();
        ileriGit(10,2.5);
        bekle(1.1);
        geriGit(10); // Flowerdan topu aldı
        intakeDurdur();
        kolKaldir();
        //    konumaGit(32,24,45); // Apriltag kontrolü için
        //    bekle(0.2);   // kamera tag'i birkaç kare görsün
        //    ulastiMi();   // önceki adımlar bitsin, sonra tag'e bak
        //    if (Superstructure.vision.seesTag(34,35,36,37)) {
        //        atisYap();
        //    }
        //    else {
        aciyaDon(270);
        konumaGit(40,120,270);
        aciyaDon(300);
        topFirlat(YAKIN_RPM, ATIS_SURESI_SN);
        // }
        aciyaDon(90);
        konumaGit(48,118,90);
        kolIndir();
        intakeBaslat();
        ileriGit(9,2);
        bekle(1.2);
        geriGit(9);
        intakeDurdur();
        kolKaldir();
        konumaGit(40,122,300);
        bekle(0.25);
        topFirlat(YAKIN_RPM, ATIS_SURESI_SN);
        konumaGit(32,125,90);
        aciyaDon(90);
        konumaGit(20,73,90);
        konumaGit(14,92,90);
    }
}