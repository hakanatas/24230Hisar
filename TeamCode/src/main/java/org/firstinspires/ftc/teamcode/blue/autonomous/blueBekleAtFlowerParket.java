package org.firstinspires.ftc.teamcode.blue.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.OtonomTemel;

// 11 Ara: maçta kullanılmıyor, listeden gizlendi. Geri açmak için bu satırı sil.
// 18 Ara: redBekleAtFlowerParket otonomunun MAVİ kopyası. Değişenler: isim, kirmiziIttifak() = false ve tag ID'leri
// (mavi sepet: 38-41 ve 42-45). Koordinat ve açılar kırmızıyla AYNI (OtonomTemel aynalamaz).
@Autonomous(name = "\uD83D\uDD35BekleAtFlowerParket", group = "Autonomous")
public class blueBekleAtFlowerParket extends OtonomTemel {

   @Override
   protected Pose baslangicPozu() {
       return poz(32, 137, 270);   // x, y (inç), açı (derece)
   }

   @Override
   protected boolean kirmiziIttifak() {
       return false;
   }

   @Override
   protected void otonom() {
       tagBekle( 42,43,44,45).timeout(20);   // 10 saniyeye kadar bekle)
       if (ulastiMi()) {
           bekle(0.5);
           konumaGit(34,133,299);
           bekle(1);// ulastiMi() true = tag görüldü
        //   kapiliTopFirlat(1820, 2.5); // 17 Ara: kapılı atış (toplar tek tek, redTipFlower gibi). Tek tek gittiği için süre 1.5 -> 2.5
          teleopGibiTopFirlat(1820,2);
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
           teleopGibiTopFirlat(1820,2);
           konumaGit(10,120,0);
       }
       else {
           ileriGit(12,2);
           konumaGit(10,120,0);
       }
   }
}
