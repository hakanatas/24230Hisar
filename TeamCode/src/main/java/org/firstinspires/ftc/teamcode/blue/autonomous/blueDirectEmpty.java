package org.firstinspires.ftc.teamcode.blue.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.OtonomTemel;
import org.firstinspires.ftc.teamcode.subsystems.Superstructure;

@Autonomous(name = "blueDirectempty", group = "Autonomous")
public class blueDirectEmpty extends OtonomTemel {

    @Override
    protected Pose baslangicPozu() {
        return poz(33, 134, 270);   // x, y (inç), açı (derece)
    }

    @Override
    protected boolean kirmiziIttifak() {
        return false;
    }

    @Override
    protected void otonom() {
        //     baslangicPozu(64,8);

        bekle(8);
        ulastiMi();
        if (Superstructure.vision.seesTag(38,39,40,41)) {
            ileriGit(5);
            aciyaDon(300);
            atisYap(); // İlk haznedekileri attı

            konumaGit(14,123,180); // Flowerdan almak için pozisyon al

        }
    }
}
