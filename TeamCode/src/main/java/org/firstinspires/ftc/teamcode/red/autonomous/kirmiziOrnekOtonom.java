package org.firstinspires.ftc.teamcode.red.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.OtonomTemel;

@Disabled // 11 Ara: maçta kullanılmıyor, listeden gizlendi. Geri açmak için bu satırı sil.
@Autonomous(name = "kirmiziOrnekOtonom", group = "Autonomous")
public class kirmiziOrnekOtonom extends OtonomTemel {

    @Override
    protected Pose baslangicPozu() {
        return poz(56, 7, 90);   // x, y (inç), açı (derece)
    }

    @Override
    protected boolean kirmiziIttifak() {
        return true;
    }

    @Override
    protected void otonom() {
        ileriGit(3);
        atisYap();
        konumaGit(25,48,180);
        kolIndir();
        intakeBaslat();
        ileriGit(8.5);
        bekle(1.5);
        geriGit(8.5);
        intakeDurdur();
        kolKaldir();
        konumaGit(40,125,300);
        atisYap();
        konumaGit(48,116,90);
        kolIndir();
        intakeBaslat();
        ileriGit(10);
        bekle(1.5);
        geriGit(10);
        intakeDurdur();
        kolKaldir();
        konumaGit(48,125,300);
        bekle(1);
        atisYap();
        konumaGit(11,122,0);
    }
}
