package org.firstinspires.ftc.teamcode.red.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.OtonomTemel;
import org.firstinspires.ftc.teamcode.subsystems.Superstructure;

@Autonomous(name = "redDirectempty", group = "Autonomous")
public class redDirectEmpty extends OtonomTemel {

    @Override
    protected Pose baslangicPozu() {
        return poz(33, 134, 270);   // x, y (inç), açı (derece)
    }

    @Override
    protected boolean kirmiziIttifak() {
        return true;
    }

    @Override
    protected void otonom() {
        //     baslangicPozu(64,8);

        bekle(8);
        ulastiMi();
        if (Superstructure.vision.seesTag(30,31,32,33)) {
            ileriGit(5);
            atisYap(); // İlk haznedekileri attı

            konumaGit(14,123,180); // Flowerdan almak için pozisyon al

        }
    }
}
