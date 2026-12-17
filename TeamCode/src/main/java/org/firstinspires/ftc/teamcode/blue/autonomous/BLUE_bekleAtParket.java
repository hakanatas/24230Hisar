package org.firstinspires.ftc.teamcode.blue.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.OtonomTemel;

 // 11 Ara: maçta kullanılmıyor, listeden gizlendi. Geri açmak için bu satırı sil.
// 17 Ara: RED_bekleAtParket otonomunun MAVİ kopyası. Sadece isim, kirmiziIttifak() = false ve tag ID'leri değişti.
// Koordinat ve açılar kırmızıyla AYNI (OtonomTemel aynalamaz). Mavi sepet tag'leri: 38-41 ve 42-45.
@Autonomous(name = "BLUE_bekleAtParket", group = "Autonomous")
public class BLUE_bekleAtParket extends OtonomTemel {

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
        tagBekle(38,39,40,41, 42,43,44,45).timeout(10);   // 10 saniyeye kadar bekle)
        if (ulastiMi()) {
            ileriGit(7);
            bekle(1);// ulastiMi() true = tag görüldü
            kapiliTopFirlat(1770, 2.5); // 17 Ara: kapılı atış (toplar tek tek, redTipFlower gibi). Tek tek gittiği için süre 1.5 -> 2.5

        }
        konumaGit(10,120,0);
    }
}
