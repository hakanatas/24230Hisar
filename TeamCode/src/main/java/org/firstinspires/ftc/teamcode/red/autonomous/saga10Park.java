package org.firstinspires.ftc.teamcode.red.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.OtonomTemel;

 // 11 Ara: maçta kullanılmıyor, listeden gizlendi. Geri açmak için bu satırı sil.
@Autonomous(name = "saga10Park", group = "Autonomous")
public class saga10Park extends OtonomTemel {

    @Override
    protected Pose baslangicPozu() {
        return poz(8, 132, 180);   // x, y (inç), açı (derece)
    }

    @Override
    protected boolean kirmiziIttifak() {
        return true;
    }

    @Override
    protected void otonom() {
      sagaKay(10);
      // solaKay(10);
    }
}
