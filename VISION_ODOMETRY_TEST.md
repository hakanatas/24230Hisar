# Vision Odometry Test Rehberi (24230 Hisar, BIOBUZZ)

Pinpoint + HIVE AprilTag'leri. Kod: `subsystems/vision/VisionLocalizer.java`.
Varsayılan ayarlarla robotun davranışı **değişmez**, yalnızca ölçüm yapılır. Her özellik Panels'ten tek tek açılır
(192.168.43.1:8001 > Configurables).

## Neden saha haritası (.fmap) yok?
BIOBUZZ'da tag'ler HIVE CELL'lerinin **altında, aşağıya bakıyor** ve HIVE devrildikçe yer değiştiriyor
(kılavuz §9.6, §9.9). Limelight'ın tek bir sabit haritası bu durumu gösteremez. SDK 12.0 notları da
BIOBUZZ tag'lerinin hareket ettiği için mutlak konum için uygun olmadığını söylüyor.
İnternette hazır bir BIOBUZZ .fmap da yok: Limelight indirme sayfasında yalnızca DECODE ve Into The Deep haritaları var.

Bu yüzden kod her tag'i tek tek kullanıyor:
1. Limelight, tag'in kameraya göre 3D konumunu veriyor.
2. Tag'in yerden yüksekliğinden CELL'in yukarıda (~49.8 in) mı aşağıda (~35.5 in) mı olduğu anlaşılıyor.
3. Kılavuzdaki ve resmi CAD'deki ölçülerle tag'in sahadaki yeri, buradan da robotun yeri hesaplanıyor.

**Saha ölçümü gerekmez.** Sadece kameranın robot üzerindeki yerini girmeniz yeterli.

## 0. Hazırlık (bir kez)
1. **Limelight arayüzü**, pipeline 0 ve 1 için:
   - Full 3D açık.
   - Marker boyutu **82.55 mm** (3.25 in). Yanlış girilirse bütün mesafeler orantılı olarak hatalı çıkar.
2. **Kamera montajı**: Panels > Configurables > VisionLocalizer. Değerler robot merkezinden kamera merceğine, inç cinsinden:
   - `KAMERA_ILERI_IN`: ileri artı, arkadaysa eksi
   - `KAMERA_SOL_IN`: sol artı, sağdaysa eksi
   - `KAMERA_YUKSEKLIK_IN`: mercek ile yer arası
   - `KAMERA_PITCH_DEG`: yukarı eğimi (iletkiyle ölçün; yukarı bakıyorsa artı)
   - `KAMERA_YAW_DEG`: ileri bakıyorsa 0
3. **Işık**: Black Level 0, Gain yaklaşık 15 ile başlayın. Exposure'ı tag okuma bozulana kadar düşürün.

## 1. TeleOp: sadece ölçüm (DUZELTME_ACIK = false)
1. Robotu otonom başlangıç yerine koyun. Önce otonomu (Init + Start), sonra TeleOp'u açın.
2. Robotu HIVE'a doğru çevirin. Panels'te:
   - **`VO tag'ler`**: görülen her tag ve ölçülen yüksekliği yazar, örneğin `35:50in↑  36:49in↑`.
     - ↑ yukarıdaki CELL, ↓ aşağıdaki CELL demek.
     - `?` çıkıyorsa yükseklik ne 49.8'e ne 35.5'e uyuyor demektir. `KAMERA_PITCH_DEG` ve `KAMERA_YUKSEKLIK_IN`'i
       düzeltin: yukarıdaki CELL'in tag'leri 49–51 in, aşağıdakiler 34–37 in civarında görünmeli.
       Uzaklaştıkça yükseklik artıyor ya da azalıyorsa pitch hatalıdır.
   - **`VO HIVE`**: hangi CELL'in yukarıda olduğu. Sahadaki durumla aynı olmalı.
   - **`VO ölçüm`**: tag'lerden hesaplanan konum. `VO Pinpoint` ile karşılaştırın, `fark` 1–3 inç olmalı.
     - Konum sabit bir miktar kaymışsa (örneğin hep x+2): `KAMERA_ILERI_IN` / `KAMERA_SOL_IN`'i kontrol edin.
       Sahanız 144 in kabul ediliyorsa `SAHA_MERKEZ_IN = 72` deneyin.
3. Sahada farklı yerlerden bakın. Robot dururken `fark` 1–3 inç içinde kalıyorsa ölçüm iyi demektir.

## 2. TeleOp: düzeltme açık
1. `VisionLocalizer.DUZELTME_ACIK = true`.
2. Robotu itin ya da duvara çarptırın: `VO sayaç` artmalı, Pinpoint konumu birkaç karede düzelmeli.
3. Otonom çalıştırmadan TeleOp açın: robot dururken aynı CELL'den 2 veya daha fazla tag görünce `VO durum`
   "konum bulundu" yazmalı. Bu adımda açı da bulunur.

## 3. TeleOp: konuma göre nişan ve mesafeye göre devir
1. `Superstructure.KONUMLA_NISAN = true`: tag görünmüyorken R1'e basınca robot ittifakın **yukarıdaki** CELL'ine dönmeli
   (`Nişan kaynağı` = konum). Tag görününce kaynak "tag" olur. Toplar hep bir yana gidiyorsa `Sepet.AIM_OFFSET_DEG`.
2. Devir tablosu: X'e 2 saniye basın (manualMode), Panels'ten `Superstructure.RPM`'i ayarlayın. Her mesafede isabet edince
   `Mesafe->RPM satırı`nı `Constant.kRPMByDistanceValues`'a kopyalayın (en az 3–4 mesafe).
3. `Superstructure.MESAFEYLE_RPM = true`. Işık kötüyken de devir sabit kalmalı.

## 4. Otonom
Otonomda düzeltme yalnızca robot dururken (< 3 inç/s), yani atış ve bekleme anlarında yapılır.
`DUZELTME_ACIK = true` ile otonomları koşturun, atış noktalarındaki `VO ölçüm` farkına bakın.

Panels'te çalışan değerleri **koda da yazın**: Panels değişiklikleri uygulama yeniden başlayınca kaybolur.

## Kaynaklar
- FTC BIOBUZZ Competition Manual TU13, §9.6 (HIVE), §9.9 (AprilTags)
- HIVE satır noktaları: FTC 19429 Mona Shores açık kaynak kodu (`HiveFieldPoints.java`), resmi saha CAD'i ve
  12303 / 16751 takımlarının değerleriyle karşılaştırılmış.
