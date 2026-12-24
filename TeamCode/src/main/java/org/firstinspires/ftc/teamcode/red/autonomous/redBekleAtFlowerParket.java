package org.firstinspires.ftc.teamcode.red.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.OtonomTemel;

// 11 Ara: maçta kullanılmıyor, listeden gizlendi. Geri açmak için bu satırı sil.
@Autonomous(name = "\uD83D\uDD34BekleAtFlowerParket", group = "Autonomous")
public class redBekleAtFlowerParket extends OtonomTemel {

   @Override
   protected Pose baslangicPozu() {
       return poz(32, 137, 270);   // x, y (inç), açı (derece)
   }

   @Override
   protected boolean kirmiziIttifak() {
       return true;
   }

   @Override
   protected void otonom() {
       tagBekle(30, 31, 32, 33).timeout(20);   // 10 saniyeye kadar bekle)
       if (ulastiMi()) {
           bekle(0.5);
           konumaGit(34,133,299);
           bekle(1);// ulastiMi() true = tag görüldü
        //   kapiliTopFirlat(2950, 2.5); // 17 Ara: kapılı atış (toplar tek tek, redTipFlower gibi). Tek tek gittiği için süre 1.5 -> 2.5
          teleopGibiTopFirlat(2950,2);
           // FLOWER ÖNÜNE GİDİP TOPLARI ALIYORUZ
           konumaGit(48,123,299);
           konumaGit(48,118,90);
           konumaGit(48,118,90,1);
           kolIndir();
           intakeBaslat();
           ileriGit(10, 1.5);
           bekle(0.5);
           geriGit(11);
            // TOPLARI ALDIK ATIŞA GİDİP ATIŞ YAPIYORUZ
           konumaGit(34,133,299);   // 17 Ara LL kaydı: tam merkez 295.4° (robot 296.6°, tx +1.2)
           bekle(0.25);
           intakeDurdur();            // intake atış noktasına kadar çalışsın, toplar iyice otursun
           kolKaldir();
           teleopGibiTopFirlat(2950,2);
           konumaGit(10,120,0);
       }
       else {
           ileriGit(12,2);
           konumaGit(10,120,0);
       }
   }
}
