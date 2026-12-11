package org.firstinspires.ftc.teamcode.blue.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.OtonomTemel;
import org.firstinspires.ftc.teamcode.subsystems.Superstructure;

@Autonomous(name = "blueIttifakBekle", group = "Autonomous")
public class blueIttifakBekle extends OtonomTemel {

    @Override
    protected Pose baslangicPozu() {
        return poz(60, 137, 270);   // x, y (inç), açı (derece)
    }

    @Override
    protected boolean kirmiziIttifak() {
        return false;
    }

    @Override
    protected void otonom() {
        //     baslangicPozu(64,8);

        bekle(8);
        ulastiMi();   // önce 8 sn beklemesi bitsin, sonra tag'e bak
        if (Superstructure.vision.seesTag(38,39,40,41)) {
            ileriGit(3);
            atisYap(); // İlk haznedekileri attı

            konumaGit(48,120,90); // Flowerdan almak için pozisyon al
            kolIndir();
            intakeBaslat();
            ileriGit(8,2.5);
            bekle(1.5);
            geriGit(7); // Flowerdan topu aldı
            intakeDurdur();
            kolKaldir();
            konumaGit(36,120,300); // Apriltag kontrolü için
            bekle(0.2);   // kamera tag'i birkaç kare görsün
            ulastiMi();   // önceki adımlar bitsin, sonra tag'e bak
            atisYap();
            konumaGit(14,120,0); //Park et
        }
        else {
            konumaGit(60,14,270);
            sagaDon(180);
            atisYap();
            konumaGit(25,48,180);
            kolIndir();
            intakeBaslat();
            ileriGit(8.5);
            bekle(1.5);
            geriGit(8.5); // Flowerdan topu aldı
            bekle(0.5);
            intakeDurdur();
            kolKaldir();
            konumaGit(32,24,45); // Apriltag kontrolü için
            bekle(0.2);   // kamera tag'i birkaç kare görsün
            ulastiMi();   // önceki adımlar bitsin, sonra tag'e bak
            atisYap();
            konumaGit(14,123,180);
        }
    }
}
