package org.firstinspires.ftc.teamcode.lib;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Flywheel PIDF değerlerini (KS, KV, KP) kendi başına bulur. Robot koduna bağlı değildir: her döngüde guncelle()
 * çağrılır, sınıf motora ne verilmesi gerektiğini volt / hedefRpm / ks / kv / kp alanlarına yazar.
 *
 *  1) İLERİ BESLEME : birkaç sabit voltaj verilir, oturan hızlardan  V = KS + KV * rpm  doğrusu bulunur.
 *                     Aynı anda flywheel'in ne kadar "ağır" davrandığı (tau: hızlanma süresi) ölçülür.
 *  2) KP ARAMA      : flywheel atış hızının DUSUS_RPM altından atış hızına çıkarılır. Bu, top geçtikten hemen sonraki
 *                     durumun aynısıdır. KP küçükten büyüğe denenir; titreme / aşma başlayınca durulur.
 *                     En hızlı toparlananlar arasından EN KÜÇÜK KP seçilir (güvenli taraf).
 *  3) İNCE AYAR     : seçilen KP ile kalan hız hatası ölçülür, KS bununla düzeltilir ve sonuç tekrar ölçülür.
 *
 * Hız 42.9 RPM'lik basamaklarla (oran 1/1) okunduğu için bütün ölçümler ortalama alınarak yapılır.
 */
public class FlywheelOtoAyar {

    /** İleri besleme ölçümünde verilen voltajlar. Bataryanın veremeyeceği voltaj atlanır. */
    public static double[] VOLTLAR = {4.0, 5.5, 7.0, 8.5}; // 24 Ara: 10 V çıkarıldı, 1/1 oranda ~3900 RPM'e çıkarıyordu (8.5 V: ~3200)
    /** İlk voltajda bekleme (sn). Sonrakilerde ölçülen tau'ya göre (4.5 x tau) beklenir. */
    public static double ILK_OTURMA_SN = 7.5; // 24 Ara: 5.0 idi, 1/1 oranda flywheel motora daha ağır geliyor (tau ~1.5 sn)
    public static double OLCUM_SN = 1.0;
    /** Top düşüşünü taklit eden hız farkı (RPM). */
    public static double DUSUS_RPM = 200;
    /** Denenecek toparlanma sertlikleri (1/sn). KP = sertlik * KV * tau, yani her flywheel'e göre kendini ayarlar. */
    public static double[] SERTLIKLER = {3, 5, 8, 12, 18};
    public static double KP_EN_COK = 0.08;
    public static double ALT_SN = 1.3, UST_SN = 1.8;
    public static int TEKRAR = 3;
    /** Oturduğu hızın bu kadar yakınına gelip orada kalınca "toparlandı" (RPM). */
    public static double YERLESME_TOL = 45; // 24 Ara: 30 idi (hız basamağı 28.6 -> 42.9 RPM)
    /** Bu kadar aşan ya da oturduktan sonra bu kadar titreyen (standart sapma) KP reddedilir (RPM). */
    public static double ASMA_SINIR = 60, TITREME_SINIR = 33; // 24 Ara: 45 / 24 idi (hız basamağı büyüdü, iyi KP'yi reddediyordu)

    public enum Asama { ILERI_BESLEME, KP_ARAMA, INCE_AYAR, DOGRULAMA, BITTI, HATA }

    /** Bir hız basamağının ölçümü. */
    public static class Olcum {
        public double kp, toparlanma, asma, titreme, oturmaHatasi;
        public boolean kabul;

        public String ozet() {
            return String.format(Locale.US, "KP %.4f: %.2f sn, aşma %.0f, titreme %.0f%s",
                    kp, toparlanma, asma, titreme, kabul ? "" : "  (RED)");
        }
    }

    // ---- motora verilecekler ----
    /** NaN değilse motora sabit bu voltaj verilir; NaN ise hedefRpm'e ks/kv/kp ile gidilir. */
    public double volt = Double.NaN;
    public double hedefRpm = 0;
    public double ks, kv, kp;

    // ---- sonuçlar ----
    public Asama asama = Asama.ILERI_BESLEME;
    public String hata = null;
    public double r2 = Double.NaN, tau = Double.NaN;
    public final List<double[]> noktalar = new ArrayList<>(); // {volt, rpm}
    public final List<Olcum> denemeler = new ArrayList<>();
    public Olcum sonuc = null;
    /** Motor tam güçteyken bu düşüşü en iyi kaç saniyede toparlayabilir (KP ne olursa olsun). */
    public double motorSiniriSn = Double.NaN;

    private final double atisRpm;
    private double t0 = Double.NaN;
    private int adim = 0, tekrar = 0;
    private boolean ustte = false;
    private double oncekiRpm = 0, sonT = 0, enDusukBatarya = 99;
    private double alan = 0, toplam = 0;
    private int ornek = 0;
    private final List<Double> taular = new ArrayList<>();
    private final List<double[]> kayit = new ArrayList<>(); // {t, rpm}
    private final List<Olcum> tekrarlar = new ArrayList<>();

    public FlywheelOtoAyar(double atisRpm) { this.atisRpm = atisRpm; }

    public double atisRpm() { return atisRpm; }

    public boolean calisiyor() { return asama != Asama.BITTI && asama != Asama.HATA; }

    /** Her döngüde çağır. t: saniye (hep artan), rpm: okunan hız, batarya: volt. */
    public void guncelle(double t, double rpm, double batarya) {
        if (!calisiyor()) return;
        if (Double.isNaN(t0)) { t0 = t; sonT = t; oncekiRpm = rpm; } // flywheel hâlâ dönüyor olabilir
        double dt = t - sonT;
        sonT = t;
        if (asama == Asama.ILERI_BESLEME) ileriBesleme(t, dt, rpm, batarya);
        else basamak(t, rpm, batarya);
    }

    // ---------------- 1) ileri besleme ----------------
    private void ileriBesleme(double t, double dt, double rpm, double batarya) {
        if (adim >= VOLTLAR.length || VOLTLAR[adim] > batarya - 0.3 && noktalar.size() >= 3) { ileriBeslemeBitir(batarya); return; }
        volt = VOLTLAR[adim];
        double s = t - t0;
        double oturma = taular.isEmpty() ? ILK_OTURMA_SN : Math.max(1.5, Math.min(ILK_OTURMA_SN, 4.5 * medyan(taular)));

        if (adim == 0 && s > 2.0 && rpm < 100) {
            bitir(Asama.HATA, rpm < -100 ? "Hız EKSİ okunuyor: encoder ters" :
                    "Hız okunmuyor: encoder kablosu master portunda mı, flywheel sıkışık mı?");
            return;
        }
        if (s < oturma) {
            alan += rpm * dt;
        } else if (s < oturma + OLCUM_SN) {
            toplam += rpm; ornek++;
        } else {
            double son = toplam / Math.max(1, ornek);
            // Alan yöntemi: (son - rpm)'in zamana göre toplamı / basamak = tau. Titremeden etkilenmez.
            if (Math.abs(son - oncekiRpm) > 100) taular.add((son * oturma - alan) / (son - oncekiRpm));
            noktalar.add(new double[]{volt, son});
            oncekiRpm = son;
            adim++;
            t0 = t; alan = 0; toplam = 0; ornek = 0;
        }
    }

    private void ileriBeslemeBitir(double batarya) {
        int n = noktalar.size();
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (double[] p : noktalar) { sx += p[1]; sy += p[0]; sxx += p[1] * p[1]; sxy += p[1] * p[0]; }
        kv = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        ks = (sy - kv * sx) / n;
        double ort = sy / n, ssTop = 0, ssHata = 0;
        for (double[] p : noktalar) {
            ssTop += (p[0] - ort) * (p[0] - ort);
            ssHata += Math.pow(p[0] - ks - kv * p[1], 2);
        }
        r2 = 1 - ssHata / ssTop;
        tau = medyan(taular);
        volt = Double.NaN;
        if (!(kv > 0) || r2 < 0.98) { bitir(Asama.HATA, String.format(Locale.US, "Ölçüm tutarsız (R² %.3f): sürtünme ya da kayma var mı?", r2)); return; }
        if (ks + kv * atisRpm > batarya - 1.0) {
            bitir(Asama.HATA, String.format(Locale.US, "%.0f RPM için %.1f V gerekiyor, batarya yetmiyor", atisRpm, ks + kv * atisRpm));
            return;
        }
        asama = Asama.KP_ARAMA;
        adim = 0;
        basamakBaslat(kpAday(0));
    }

    private double kpAday(int i) { return Math.min(KP_EN_COK, SERTLIKLER[i] * kv * tau); }

    // ---------------- 2) ve 3) hız basamakları ----------------
    private void basamakBaslat(double yeniKp) {
        kp = yeniKp;
        tekrar = 0;
        tekrarlar.clear();
        altaIn();
    }

    private void altaIn() {
        ustte = false;
        hedefRpm = atisRpm - DUSUS_RPM;
        t0 = sonT;
    }

    private void basamak(double t, double rpm, double batarya) {
        double s = t - t0;
        enDusukBatarya = Math.min(enDusukBatarya, batarya);
        if (!ustte) {
            // İlk inişte (10 V'tan) hızın gelmesini de bekle
            boolean geldi = Math.abs(rpm - hedefRpm) < 80;
            if (s > 6.0 && !geldi) { bitir(Asama.HATA, "Hız hedefe oturmuyor"); return; }
            if (s >= ALT_SN && geldi) {
                ustte = true;
                hedefRpm = atisRpm;
                t0 = t;
                kayit.clear();
            }
            return;
        }
        kayit.add(new double[]{s, rpm});
        if (s < UST_SN) return;

        tekrarlar.add(olc(kayit, kp, atisRpm));
        if (++tekrar < TEKRAR) { altaIn(); return; }
        Olcum o = birlestir(tekrarlar);

        switch (asama) {
            case KP_ARAMA:
                o.kabul = o.asma <= ASMA_SINIR && o.titreme <= TITREME_SINIR;
                denemeler.add(o);
                adim++;
                boolean tavan = kp >= KP_EN_COK;
                if (o.kabul && !tavan && adim < SERTLIKLER.length) { basamakBaslat(kpAday(adim)); return; }
                asama = Asama.INCE_AYAR;
                basamakBaslat(kpSec());
                break;
            case INCE_AYAR:
                ks = Math.max(0, ks - o.oturmaHatasi * (kv + kp));
                asama = Asama.DOGRULAMA;
                basamakBaslat(kp);
                break;
            default: // DOGRULAMA
                o.kabul = o.asma <= ASMA_SINIR && o.titreme <= TITREME_SINIR;
                sonuc = o;
                double enYuksek = (enDusukBatarya - ks) / kv;
                motorSiniriSn = enYuksek > atisRpm
                        ? tau * Math.log((enYuksek - atisRpm + DUSUS_RPM) / (enYuksek - atisRpm + YERLESME_TOL)) : Double.NaN;
                bitir(Asama.BITTI, null);
        }
    }

    /** Kabul edilenler arasında en hızlıya yakın (%12 / 0.03 sn) en küçük KP. Hiçbiri kabul edilmediyse ilk deneme. */
    private double kpSec() {
        double enIyi = Double.MAX_VALUE;
        for (Olcum o : denemeler) if (o.kabul) enIyi = Math.min(enIyi, o.toparlanma);
        for (Olcum o : denemeler) if (o.kabul && o.toparlanma <= enIyi + Math.max(0.03, 0.12 * enIyi)) return o.kp;
        return denemeler.get(0).kp;
    }

    private void bitir(Asama a, String neden) {
        asama = a;
        hata = neden;
        volt = Double.NaN;
        hedefRpm = 0;
    }

    /** Bir yükselişi ölçer. kayit: {t, rpm}, t=0 hedefin değiştiği an. */
    public static Olcum olc(List<double[]> kayit, double kp, double hedef) {
        Olcum o = new Olcum();
        o.kp = kp;
        double son = kayit.get(kayit.size() - 1)[0];
        double top = 0; int n = 0;
        for (double[] k : kayit) if (k[0] > son - 0.8) { top += k[1]; n++; }
        double ort = top / n, kare = 0;
        for (double[] k : kayit) if (k[0] > son - 0.8) kare += (k[1] - ort) * (k[1] - ort);
        o.titreme = Math.sqrt(kare / n);
        o.oturmaHatasi = ort - hedef;

        // En yüksek nokta (60 ms ortalama) ve toparlanma: hız sınırın üstüne çıktı VE sonraki 0.25 sn'nin
        // ortalaması da üstte kaldı. Böylece tek bir titreme süreyi uzatmaz.
        o.toparlanma = Double.NaN;
        double enYuksek = -1e9;
        for (int i = 0, bas = 0; i < kayit.size(); i++) {
            while (kayit.get(i)[0] - kayit.get(bas)[0] > 0.06) bas++;
            double y = 0;
            for (int j = bas; j <= i; j++) y += kayit.get(j)[1];
            y /= (i - bas + 1);
            if (Double.isNaN(o.toparlanma) && y >= ort - YERLESME_TOL) {
                double ileri = 0; int m = 0;
                for (int j = i; j < kayit.size() && kayit.get(j)[0] - kayit.get(i)[0] <= 0.25; j++) { ileri += kayit.get(j)[1]; m++; }
                if (ileri / m >= ort - YERLESME_TOL) o.toparlanma = kayit.get(i)[0];
            }
            enYuksek = Math.max(enYuksek, y);
        }
        if (Double.isNaN(o.toparlanma)) o.toparlanma = son;
        o.asma = Math.max(0, enYuksek - ort);
        return o;
    }

    private static Olcum birlestir(List<Olcum> l) {
        Olcum o = new Olcum();
        o.kp = l.get(0).kp;
        for (Olcum x : l) {
            o.toparlanma += x.toparlanma / l.size();
            o.asma += x.asma / l.size();
            o.titreme += x.titreme / l.size();
            o.oturmaHatasi += x.oturmaHatasi / l.size();
        }
        return o;
    }

    private static double medyan(List<Double> l) {
        List<Double> s = new ArrayList<>(l);
        java.util.Collections.sort(s);
        return s.isEmpty() ? 1.0 : s.get(s.size() / 2);
    }

    /** Ekranda göstermek için. */
    public String ilerleme() {
        switch (asama) {
            case ILERI_BESLEME: return String.format(Locale.US, "1/4 ileri besleme: %d/%d (%.1f V)",
                    Math.min(adim + 1, VOLTLAR.length), VOLTLAR.length, Double.isNaN(volt) ? 0 : volt);
            case KP_ARAMA: return String.format(Locale.US, "2/4 KP arama: %d. deneme (KP %.4f)", adim + 1, kp);
            case INCE_AYAR: return "3/4 ince ayar";
            case DOGRULAMA: return "4/4 doğrulama";
            case BITTI: return "BİTTİ";
            default: return "HATA: " + hata;
        }
    }
}
