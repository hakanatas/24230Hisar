package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lib.AtisKayit;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/*
 * 16 Ara: ATIŞ KAYDINI GÖSTER
 * Limelight'lı otonomun kaydettiği atış konumlarını/açılarını/RPM'lerini Driver Station'da gösterir.
 * Sadece Init'e basmak yeterli, robot hareket etmez. En yeni çalıştırma en üstte.
 * Dosya: /sdcard/FIRST/atis_kayit.txt
 */
@TeleOp(name = "Atis Kayit Goster", group = "Test")
public class AtisKayitGoster extends LinearOpMode {

    /** Ekranda kaç çalıştırma gösterilsin (aynı otonomu birkaç kez çalıştırıp karşılaştırmak için). */
    public static int GOSTERILECEK_CALISTIRMA = 3;

    @Override
    public void runOpMode() {
        List<List<String>> calistirmalar = oku(AtisKayit.dosya());

        while (opModeInInit() || opModeIsActive()) {
            if (calistirmalar.isEmpty()) {
                telemetry.addLine("Kayıt yok. Önce Limelight'lı otonomu (atisYap) çalıştır.");
            } else {
                telemetry.addLine("Toplam " + calistirmalar.size() + " çalıştırma. En yenisi üstte:");
                int son = calistirmalar.size() - 1;
                for (int i = son; i >= 0 && i > son - GOSTERILECEK_CALISTIRMA; i--) {
                    telemetry.addLine("");
                    for (String satir : calistirmalar.get(i)) telemetry.addLine(satir);
                }
            }
            telemetry.update();
            sleep(500);
        }
    }

    /** Dosyayı okur, "=== " ile başlayan satırlardan çalıştırmalara böler. */
    private static List<List<String>> oku(File dosya) {
        List<List<String>> sonuc = new ArrayList<>();
        if (!dosya.exists()) return sonuc;
        try (BufferedReader r = new BufferedReader(new FileReader(dosya))) {
            String satir;
            List<String> simdiki = null;
            while ((satir = r.readLine()) != null) {
                if (satir.startsWith(AtisKayit.BASLIK) || simdiki == null) {
                    simdiki = new ArrayList<>();
                    sonuc.add(simdiki);
                }
                simdiki.add(satir);
            }
        } catch (IOException e) {
            List<String> hata = new ArrayList<>();
            hata.add("Dosya okunamadı: " + e.getMessage());
            sonuc.add(hata);
        }
        return sonuc;
    }
}
