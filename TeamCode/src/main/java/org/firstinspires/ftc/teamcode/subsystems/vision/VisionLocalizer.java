package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/*
 * VISION ODOMETRY (BIOBUZZ): Pinpoint + HIVE AprilTag'leri
 *
 * BIOBUZZ'da tag'ler (30..45) HIVE CELL'lerinin ALTINDA, aşağı bakar ve HIVE devrildikçe yer değiştirir.
 * Bu yüzden Limelight'ın sabit saha haritası (.fmap / MegaTag) KULLANILAMAZ: bir tag'in yeri,
 * CELL'in o an yukarıda mı aşağıda mı olduğuna bağlıdır. (SDK 12.0 notu da bunu söyler.)
 *
 * Bunun yerine her tag tek tek kullanılır:
 *   1) Limelight her tag'in KAMERAYA göre 3D yerini verir (Full 3D, tag boyutu 3.25 in = 82.55 mm).
 *   2) Kamera montajı (KAMERA_*) ile tag'in ROBOTA göre yeri ve YERDEN YÜKSEKLİĞİ bulunur.
 *   3) Yükseklikten CELL'in durumu anlaşılır: yukarıdaki CELL'in tag'leri ~49.8 in, aşağıdakinin ~35.5 in.
 *      (Durumlar arası ~14 in fark: karışmaz.)
 *   4) O durumdaki tag'in sahadaki yeri (kılavuz + resmi CAD ölçüleri) ve Pinpoint açısıyla robotun
 *      (x, y)'si hesaplanır. TEK tag bile yeter: ışıktan dolayı tag'lerin bir kısmı okunmasa da çalışır.
 *   5) Pinpoint konumu bu ölçüme doğru yumuşakça kaydırılır (açı Pinpoint'te kalır).
 *
 * Yan ürün: hangi CELL'in yukarıda olduğu da bilinir -> Superstructure konuma göre nişanı oraya alır.
 *
 * Saha eksenleri: Pedro, otonomlarınızla aynı. Kırmızı duvar x = 0, seyirci duvarı y = 0, kırmızı HIVE
 * düşük-x tarafında. (redTipFlower'daki atış açıları bu eksenlerle tutarlı.)
 *
 * Geometri kaynağı: FTC BIOBUZZ Competition Manual §9.6, §9.9 (pivot 43.95 in, CELL eğimi 30°, HIVE'lar
 * arası 25.5 in, tag 3.25 in) ve resmi saha CAD'inden FTC 19429 / 12303'ün okuduğu satır noktaları.
 *
 * İLK TEST: DUZELTME_ACIK = false (sadece ölçer). Panels'te "VO" satırları; VISION_ODOMETRY_TEST.md.
 * Panels: 192.168.43.1:8001 > Configurables > VisionLocalizer
 */
@Configurable
public class VisionLocalizer {

    /** false: sadece ölç ve telemetride göster. true: Pinpoint konumunu düzelt. */
    public static boolean DUZELTME_ACIK = false;

    // ---------------- Kamera montajı (robot merkezine göre) ----------------
    /** Kamera merceği robot merkezinin ne kadar önünde (inç). Arkadaysa -. */
    public static double KAMERA_ILERI_IN = 0.0;
    /** Kamera merceği robot merkezinin ne kadar solunda (inç). Sağdaysa -. */
    public static double KAMERA_SOL_IN = 0.0;
    /** Kamera merceğinin yerden yüksekliği (inç). */
    public static double KAMERA_YUKSEKLIK_IN = 10.0;
    /** Kameranın yukarı eğimi (derece): tam ileri bakıyorsa 0, yukarı bakıyorsa +. */
    public static double KAMERA_PITCH_DEG = 20.0;
    /** Kameranın yatay yönü (derece): tam ileri 0, sola dönükse +, geriye bakıyorsa 180. */
    public static double KAMERA_YAW_DEG = 0.0;

    // ---------------- Saha / HIVE geometrisi (inç) ----------------
    /** Saha ortası (iki eksende). Duvar içten duvara 141.5 in ise 70.75; sahanız 144 kabul ediyorsa 72. */
    public static double SAHA_MERKEZ_IN = 70.75;
    /** Kırmızı ve mavi HIVE merkezleri arası (kılavuz Şekil 9-10). */
    public static double HIVE_ARASI_IN = 25.5;
    /** Yukarıdaki CELL'in tag satırı: aksdan yatay uzaklık ve yerden yükseklik (CAD). */
    public static double UST_SATIR_YATAY_IN = 13.10;
    public static double UST_SATIR_YUKSEKLIK_IN = 49.76;
    /** Aşağıdaki CELL'in tag satırı (CAD). */
    public static double ALT_SATIR_YATAY_IN = 11.58;
    public static double ALT_SATIR_YUKSEKLIK_IN = 35.51;
    /** Ölçülen tag yüksekliği beklenene bu kadar yakın değilse tag atılır (kamera açısı / yansıma). */
    public static double YUKSEKLIK_TOLERANS_IN = 5.0;

    // ---------------- Filtreler ----------------
    /** Her kabul edilen karede hatanın ne kadarı düzeltilsin (0..1). */
    public static double KAZANC_COK_TAG = 0.25;
    public static double KAZANC_TEK_TAG = 0.10;
    /** Tag robottan bundan uzaksa (yatay, inç) atılır. */
    public static double MAX_TAG_MESAFE_IN = 110.0;
    /** Bir tag'in verdiği konum diğerlerinin ortancasından bu kadar uzaksa atılır. */
    public static double AYKIRI_IN = 4.0;
    /** Robot bundan hızlı dönüyorsa (derece/s) kare atılır. */
    public static double MAX_DONUS_HIZI_DEG = 120.0;
    /** Robot bundan hızlı gidiyorsa (inç/s) kare atılır. */
    public static double MAX_HIZ_IN_S = 60.0;
    /** Otonomda sadece robot (neredeyse) dururken düzelt: path takibi bozulmasın. */
    public static double OTONOM_DURMA_HIZI_IN_S = 3.0;
    /** Pinpoint'ten bu kadar (inç) uzak ölçüm "sıçrama" sayılır. */
    public static double MAX_SICRAMA_IN = 12.0;
    /** Sıçrama / ilk konum bu kadar kare üst üste tutarlı gelirse kabul edilir. */
    public static int SICRAMA_KARE = 6;
    public static double SICRAMA_TUTARLILIK_IN = 3.0;
    /** Sıçrama / ilk konum sadece robot bundan yavaşken (inç/s). */
    public static double SICRAMA_MAX_HIZ_IN_S = 10.0;
    /** İlk konum (açı dahil) için görünen tag'lerin en az bu kadar yayılmış olması gerekir (inç). */
    public static double ILK_KONUM_MIN_YAYILMA_IN = 5.0;
    /** CELL durumu bu kadar saniye görülmezse "bilinmiyor" sayılır. */
    public static double HIVE_DURUM_ESKIME_SN = 30.0;

    // ---------------- Tag'ler (SDK BIOBUZZ kütüphanesi, kılavuz §9.9) ----------------
    /** Bir kümedeki 4 tag'in satır boyunca küme merkezine uzaklığı (artan ID sırası). */
    private static final double[] TAG_SATIR_OFFSET_IN = {-6.5, -2.75, 2.75, 6.5};

    /** CELL sırası: 0 = kırmızı skor (30-33), 1 = kırmızı seyirci (34-37), 2 = mavi seyirci (38-41), 3 = mavi skor (42-45). */
    private static final String[] CELL_ADI = {"K-skor", "K-seyirci", "M-seyirci", "M-skor"};
    /** Küme satırının (ID artarken) saha x'ine göre yönü. */
    private static final double[] SATIR_X_YONU = {-1, +1, +1, -1};

    public static final int UST = 0, ALT = 1, BILINMIYOR = -1;

    // ------------------------------------------------------------------

    private boolean sadeceDururken = false;
    private boolean guvenilir = false;

    private double lastFrameTimestamp = -1;
    private int sicramaSayisi = 0;
    private double sicramaX = 0, sicramaY = 0;
    private double bekleyenAciDuzeltmesi = 0;

    // CELL durumları: son görülen durum ve zamanı
    private final int[] cellDurum = {BILINMIYOR, BILINMIYOR, BILINMIYOR, BILINMIYOR};
    private final long[] cellZaman = new long[4];

    // Telemetri
    private String durum = "başlamadı";
    private double olcumX = Double.NaN, olcumY = Double.NaN, sonFark = Double.NaN;
    private int tagSayisi = 0;
    private int kabul = 0, red = 0;
    private double toplamDuzeltme = 0;
    private String tagOzet = "-";

    // Son ~1 sn'nin Pinpoint konumu ve açısı (gecikme telafisi)
    private static final int GECMIS = 64;
    private final long[] gTime = new long[GECMIS];
    private final double[] gX = new double[GECMIS];
    private final double[] gY = new double[GECMIS];
    private final double[] gH = new double[GECMIS];
    private int gCount = 0, gNext = 0;

    // Kare başına geçici diziler (bellek ayırmadan)
    private static final int MAX_TAG = 16;
    private final double[] rIleri = new double[MAX_TAG], rSol = new double[MAX_TAG];
    private final double[] sX = new double[MAX_TAG], sY = new double[MAX_TAG];
    private final double[] adayX = new double[MAX_TAG], adayY = new double[MAX_TAG];
    private final double[] sirali = new double[MAX_TAG];

    /**
     * Opmode başında çağır.
     * @param konumGuvenilir  true: başlangıç konumu (ve açısı) biliniyor
     * @param otonom          true: sadece robot dururken düzelt
     */
    public void baslat(boolean konumGuvenilir, boolean otonom) {
        guvenilir = konumGuvenilir;
        sadeceDururken = otonom;
        lastFrameTimestamp = -1;
        sicramaSayisi = 0;
        bekleyenAciDuzeltmesi = 0;
        gCount = 0;
        gNext = 0;
        kabul = 0;
        red = 0;
        toplamDuzeltme = 0;
        olcumX = olcumY = sonFark = Double.NaN;
        tagSayisi = 0;
        tagOzet = "-";
        Arrays.fill(cellDurum, BILINMIYOR);
        durum = guvenilir ? "hazır" : "konum aranıyor";
    }

    /** Konum güvenilir mi (konuma göre nişan / mesafe bunun için gerekli). */
    public boolean konumGuvenilir() { return guvenilir; }

    /** Vision açıyı da düzelttiyse (ilk konum) kaç radyan değişti; alındıktan sonra sıfırlanır. */
    public double aciDuzeltmesiAl() {
        double d = bekleyenAciDuzeltmesi;
        bekleyenAciDuzeltmesi = 0;
        return d;
    }

    /** Her döngüde follower.update()'ten SONRA çağır. */
    public void update(Follower follower, Vision vision) {
        long now = System.currentTimeMillis();
        Pose p = follower.pose();
        Velocity v = follower.velocity();
        double hiz = Math.hypot(v.vx, v.vy);
        double donusDeg = Math.abs(Math.toDegrees(v.omega));
        kaydet(now, p.x(), p.y(), p.heading());

        LLResult r = vision.sonSonuc;
        if (r == null) { durum = "tag yok"; tagSayisi = 0; tagOzet = "-"; return; }
        if (r.getTimestamp() == lastFrameTimestamp) return; // aynı kare
        lastFrameTimestamp = r.getTimestamp();
        long cekim = r.getControlHubTimeStamp()
                - Math.round(r.getCaptureLatency() + r.getTargetingLatency());

        // 1-3) Tag'leri robota göre konumla, yükseklikten CELL durumunu bul
        int n = tagleriOku(r.getFiducialResults(), now);
        tagSayisi = n;
        if (n == 0) { durum = "kullanılabilir tag yok"; return; }
        if (donusDeg > MAX_DONUS_HIZI_DEG) { reddet("hızlı dönüyor"); return; }
        if (hiz > MAX_HIZ_IN_S) { reddet("hızlı gidiyor"); return; }
        if (sadeceDururken && hiz > OTONOM_DURMA_HIZI_IN_S) { reddet("hareket (otonom)"); return; }

        if (!guvenilir) {
            ilkKonum(follower, p, n, hiz);
            return;
        }

        // 4) Her tag'den robot konumu adayı (karenin çekildiği andaki Pinpoint açısıyla)
        double[] o = konumAt(cekim, p.x(), p.y(), p.heading());
        double c = Math.cos(o[2]), s = Math.sin(o[2]);
        for (int i = 0; i < n; i++) {
            adayX[i] = sX[i] - (rIleri[i] * c - rSol[i] * s);
            adayY[i] = sY[i] - (rIleri[i] * s + rSol[i] * c);
        }
        int kullanilan = aykirilariAtVeOrtala(n);
        if (kullanilan == 0) { reddet("tag'ler tutarsız"); return; }

        double dx = olcumX - o[0];
        double dy = olcumY - o[1];
        sonFark = Math.hypot(dx, dy);

        double kazanc;
        if (sonFark > MAX_SICRAMA_IN) {
            boolean tutarli = sicramaSayisi > 0
                    && Math.hypot(dx - sicramaX, dy - sicramaY) < SICRAMA_TUTARLILIK_IN;
            sicramaSayisi = tutarli ? sicramaSayisi + 1 : 1;
            sicramaX = dx;
            sicramaY = dy;
            if (sicramaSayisi < SICRAMA_KARE || hiz > SICRAMA_MAX_HIZ_IN_S) {
                reddet("sıçrama " + sicramaSayisi + "/" + SICRAMA_KARE);
                return;
            }
            kazanc = 1.0; // gerçekten itildik: bir kerede düzelt
            sicramaSayisi = 0;
        } else {
            sicramaSayisi = 0;
            kazanc = kullanilan >= 2 ? KAZANC_COK_TAG : KAZANC_TEK_TAG;
        }

        // 5) Uygula
        uygula(follower, p, dx * kazanc, dy * kazanc, 0.0);
    }

    /**
     * Karedeki HIVE tag'lerini robota göre konumlar (rIleri/rSol), yüksekliğe göre CELL durumunu bulur ve
     * tag'in o durumdaki saha yerini (sX/sY) yazar. Kullanılabilir tag sayısını döner.
     */
    private int tagleriOku(List<LLResultTypes.FiducialResult> fiducials, long now) {
        int n = 0;
        StringBuilder ozet = new StringBuilder();
        double cp = Math.cos(Math.toRadians(KAMERA_PITCH_DEG)), sp = Math.sin(Math.toRadians(KAMERA_PITCH_DEG));
        double cy = Math.cos(Math.toRadians(KAMERA_YAW_DEG)), sy = Math.sin(Math.toRadians(KAMERA_YAW_DEG));
        for (LLResultTypes.FiducialResult f : fiducials) {
            int id = f.getFiducialId();
            int cell = cellIndex(id);
            if (cell < 0 || n >= MAX_TAG) continue;
            Pose3D tp = f.getTargetPoseCameraSpace();
            if (tp == null) continue;
            Position kam = tp.getPosition().toUnit(DistanceUnit.INCH);
            if (kam.x == 0 && kam.y == 0 && kam.z == 0) continue; // Full 3D kapalı

            // Limelight kamera ekseni: x sağ, y aşağı, z ileri -> ileri / sol / yukarı
            double ileri = kam.z, sol = -kam.x, yukari = -kam.y;
            // Kamera eğimi (pitch) ve yönü (yaw)
            double ileri2 = ileri * cp - yukari * sp;
            double yukari2 = ileri * sp + yukari * cp;
            double rf = ileri2 * cy - sol * sy + KAMERA_ILERI_IN;
            double rl = ileri2 * sy + sol * cy + KAMERA_SOL_IN;
            double yukseklik = yukari2 + KAMERA_YUKSEKLIK_IN;

            if (ozet.length() > 0) ozet.append("  ");
            ozet.append(String.format(Locale.US, "%d:%.0fin", id, yukseklik));

            if (Math.hypot(rf, rl) > MAX_TAG_MESAFE_IN) { ozet.append("(uzak)"); continue; }
            double ustFark = Math.abs(yukseklik - UST_SATIR_YUKSEKLIK_IN);
            double altFark = Math.abs(yukseklik - ALT_SATIR_YUKSEKLIK_IN);
            int st;
            if (ustFark <= YUKSEKLIK_TOLERANS_IN && ustFark < altFark) st = UST;
            else if (altFark <= YUKSEKLIK_TOLERANS_IN) st = ALT;
            else { ozet.append("(?)"); continue; }
            ozet.append(st == UST ? "↑" : "↓");

            cellDurum[cell] = st;
            cellZaman[cell] = now;

            double[] saha = tagSahaYeri(id, st);
            rIleri[n] = rf;
            rSol[n] = rl;
            sX[n] = saha[0];
            sY[n] = saha[1];
            n++;
        }
        tagOzet = ozet.length() > 0 ? ozet.toString() : "-";
        return n;
    }

    /** Ortancadan AYKIRI_IN'den uzak adayları atar, kalanların ortalamasını olcumX/Y'ye yazar. */
    private int aykirilariAtVeOrtala(int n) {
        double mx = ortanca(adayX, n), my = ortanca(adayY, n);
        double tx = 0, ty = 0;
        int k = 0;
        for (int i = 0; i < n; i++) {
            if (Math.hypot(adayX[i] - mx, adayY[i] - my) > AYKIRI_IN) continue;
            tx += adayX[i];
            ty += adayY[i];
            k++;
        }
        if (k == 0) return 0;
        olcumX = tx / k;
        olcumY = ty / k;
        return k;
    }

    /**
     * Konum güvenilir değilken: robot dururken, en az 2 yayılmış tag'den x, y VE açıyı bul
     * (2B en küçük kareler). SICRAMA_KARE kare tutarlı gelince uygulanır.
     */
    private void ilkKonum(Follower follower, Pose p, int n, double hiz) {
        if (n < 2) { reddet("ilk konum: 2+ tag lazım"); return; }
        if (hiz > SICRAMA_MAX_HIZ_IN_S) { reddet("ilk konum: dur"); return; }

        double rcx = 0, rcy = 0, scx = 0, scy = 0;
        for (int i = 0; i < n; i++) { rcx += rIleri[i]; rcy += rSol[i]; scx += sX[i]; scy += sY[i]; }
        rcx /= n; rcy /= n; scx /= n; scy /= n;
        double yayilma = 0, pay = 0, payda = 0;
        for (int i = 0; i < n; i++) {
            double ax = rIleri[i] - rcx, ay = rSol[i] - rcy;
            double bx = sX[i] - scx, by = sY[i] - scy;
            yayilma = Math.max(yayilma, Math.hypot(bx, by) * 2);
            pay += ax * by - ay * bx;
            payda += ax * bx + ay * by;
        }
        if (yayilma < ILK_KONUM_MIN_YAYILMA_IN) { reddet("ilk konum: tag'ler çok yakın"); return; }
        double aci = Math.atan2(pay, payda);
        double c = Math.cos(aci), s = Math.sin(aci);
        olcumX = scx - (rcx * c - rcy * s);
        olcumY = scy - (rcx * s + rcy * c);

        boolean tutarli = sicramaSayisi > 0
                && Math.hypot(olcumX - sicramaX, olcumY - sicramaY) < SICRAMA_TUTARLILIK_IN;
        sicramaSayisi = tutarli ? sicramaSayisi + 1 : 1;
        sicramaX = olcumX;
        sicramaY = olcumY;
        if (sicramaSayisi < SICRAMA_KARE) {
            durum = "ilk konum " + sicramaSayisi + "/" + SICRAMA_KARE;
            return;
        }
        sicramaSayisi = 0;
        sonFark = Math.hypot(olcumX - p.x(), olcumY - p.y());
        if (uygula(follower, p, olcumX - p.x(), olcumY - p.y(), normalizeRad(aci - p.heading()))) {
            guvenilir = true;
            durum = "konum bulundu";
        }
    }

    /** Düzeltmeyi uygula (DUZELTME_ACIK ise). Uygulandıysa true. */
    private boolean uygula(Follower follower, Pose p, double cx, double cy, double cAci) {
        if (!DUZELTME_ACIK) {
            durum = "ölçüm modu (düzeltme kapalı)";
            return false;
        }
        follower.setPose(new Pose(p.x() + cx, p.y() + cy, normalizeRad(p.heading() + cAci)));
        // Geçmişi de kaydır: sonraki kareler aynı hatayı ikinci kez düzeltmesin
        for (int i = 0; i < gCount; i++) {
            int k = (gNext - 1 - i + GECMIS) % GECMIS;
            gX[k] += cx;
            gY[k] += cy;
            gH[k] = normalizeRad(gH[k] + cAci);
        }
        bekleyenAciDuzeltmesi += cAci;
        toplamDuzeltme += Math.hypot(cx, cy);
        kabul++;
        durum = "düzeltiyor";
        return true;
    }

    private void reddet(String neden) {
        red++;
        durum = "red: " + neden;
    }

    // ---------------- Saha geometrisi ----------------

    /** Tag ID -> CELL sırası (0..3), HIVE tag'i değilse -1. */
    private static int cellIndex(int id) {
        if (id < 30 || id > 45) return -1;
        return (id - 30) / 4;
    }

    private static boolean kirmiziCell(int cell) { return cell <= 1; }
    private static boolean seyirciCell(int cell) { return cell == 1 || cell == 2; }

    /** CELL'in tag satırının ortası (x, y), verilen durumda. */
    public static double[] satirOrtasi(int cell, int st) {
        double x = SAHA_MERKEZ_IN + (kirmiziCell(cell) ? -1 : 1) * HIVE_ARASI_IN / 2.0;
        double yatay = st == UST ? UST_SATIR_YATAY_IN : ALT_SATIR_YATAY_IN;
        double y = SAHA_MERKEZ_IN + (seyirciCell(cell) ? -1 : 1) * yatay;
        return new double[] {x, y};
    }

    /** Tag'in sahadaki yeri (x, y), CELL verilen durumdayken. */
    private static double[] tagSahaYeri(int id, int st) {
        int cell = cellIndex(id);
        double[] row = satirOrtasi(cell, st);
        row[0] += SATIR_X_YONU[cell] * TAG_SATIR_OFFSET_IN[(id - 30) % 4];
        return row;
    }

    /** Verilen CELL'in durumu (UST / ALT / BILINMIYOR); eskimiş bilgi BILINMIYOR. */
    private int cellDurumu(int cell, long now) {
        if (cellDurum[cell] == BILINMIYOR) return BILINMIYOR;
        if ((now - cellZaman[cell]) / 1000.0 > HIVE_DURUM_ESKIME_SN) return BILINMIYOR;
        return cellDurum[cell];
    }

    /**
     * İttifakın şu an YUKARIDAKİ (atış yapılan) CELL'i: 0..3, bilinmiyorsa -1.
     * Bir HIVE'ın iki CELL'inden biri hep yukarıda: biri aşağıda görüldüyse diğeri yukarıdadır.
     */
    public int yukaridakiCell(boolean kirmizi) {
        long now = System.currentTimeMillis();
        int a = kirmizi ? 0 : 2, b = kirmizi ? 1 : 3;
        int da = cellDurumu(a, now), db = cellDurumu(b, now);
        int oneriA = da == UST ? a : da == ALT ? b : -1;
        int oneriB = db == UST ? b : db == ALT ? a : -1;
        if (oneriA < 0) return oneriB;
        if (oneriB < 0 || oneriA == oneriB) return oneriA;
        return cellZaman[a] >= cellZaman[b] ? oneriA : oneriB; // çelişki: en yeni gözlem
    }

    /** İttifakın yukarıdaki CELL'inin tag satırı ortası (x, y), bilinmiyorsa null. */
    public double[] hedefNokta(boolean kirmizi) {
        int cell = yukaridakiCell(kirmizi);
        return cell < 0 ? null : satirOrtasi(cell, UST);
    }

    // ---------------- Geçmiş ----------------

    private void kaydet(long t, double x, double y, double h) {
        gTime[gNext] = t;
        gX[gNext] = x;
        gY[gNext] = y;
        gH[gNext] = h;
        gNext = (gNext + 1) % GECMIS;
        gCount = Math.min(gCount + 1, GECMIS);
    }

    /** Kayıttan robotun t anındaki (x, y, açı)'sı (doğrusal ara değer). */
    private double[] konumAt(long t, double curX, double curY, double curH) {
        if (gCount == 0) return new double[] {curX, curY, curH};
        int newest = (gNext - 1 + GECMIS) % GECMIS;
        if (t >= gTime[newest]) return new double[] {gX[newest], gY[newest], gH[newest]};
        for (int i = 1; i < gCount; i++) {
            int later = (newest - i + 1 + GECMIS) % GECMIS;
            int earlier = (newest - i + GECMIS) % GECMIS;
            if (t >= gTime[earlier]) {
                long span = gTime[later] - gTime[earlier];
                double f = span > 0 ? (double) (t - gTime[earlier]) / span : 1.0;
                return new double[] {
                        gX[earlier] + (gX[later] - gX[earlier]) * f,
                        gY[earlier] + (gY[later] - gY[earlier]) * f,
                        normalizeRad(gH[earlier] + normalizeRad(gH[later] - gH[earlier]) * f)
                };
            }
        }
        int oldest = (newest - gCount + 1 + GECMIS) % GECMIS;
        return new double[] {gX[oldest], gY[oldest], gH[oldest]};
    }

    // ---------------- Telemetri ----------------

    public String durum() { return durum; }

    public String olcumOzet() {
        return String.format(Locale.US, "ölçüm (%.1f, %.1f)  fark %.1f in  tag %d",
                olcumX, olcumY, sonFark, tagSayisi);
    }

    public String sayacOzet() {
        return String.format(Locale.US, "kabul %d  red %d  toplam düzeltme %.1f in  güvenilir %s",
                kabul, red, toplamDuzeltme, guvenilir ? "EVET" : "hayır");
    }

    /** Görülen tag'ler ve ölçülen yükseklikleri: "34:50in↑" (↑ yukarıdaki CELL, ↓ aşağıdaki, ? uymadı). */
    public String tagOzet() { return tagOzet; }

    public String hiveOzet() {
        int k = yukaridakiCell(true), m = yukaridakiCell(false);
        return "yukarıda: kırmızı " + (k < 0 ? "?" : CELL_ADI[k]) + ", mavi " + (m < 0 ? "?" : CELL_ADI[m]);
    }

    // ---------------- Yardımcılar ----------------

    private double ortanca(double[] a, int n) {
        System.arraycopy(a, 0, sirali, 0, n);
        Arrays.sort(sirali, 0, n);
        return n % 2 == 1 ? sirali[n / 2] : (sirali[n / 2 - 1] + sirali[n / 2]) / 2.0;
    }

    private static double normalizeRad(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
