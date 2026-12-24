package org.firstinspires.ftc.teamcode.lib;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Locale;

/**
 * Flywheel hızındaki düşüşlerden atılan topları sayar (robotta top sensörü yok).
 *
 * Her top hızı aniden düşürür. Hız, son TEPE_SN içindeki tepesinden DUSUS_ESIK kadar inince 1 top sayılır; yeni top
 * sayılabilmesi için hızın önce dipten YUKSELIS_ESIK kadar çıkması gerekir. Hedefe tam dönmesi gerekmez, böylece
 * art arda gelen toplar da ayrı sayılır.
 *
 * Hız 42.9 RPM'lik basamaklarla okunuyor (20 tick/sn, oran 1/1), 1-2 basamak titreme normal. Bu yüzden önce ORTALAMA_SN'lik
 * ortalama alınır ve sadece HIZLI düşüşe bakılır (yavaş dalgalanma top değildir).
 */
public class TopSayaci {
    /** Ortalama hız tepeden bu kadar düşerse top. Fazla sayıyorsa artır, eksik sayıyorsa azalt. */
    public static double DUSUS_ESIK = 50;
    /** Titremeyi yumuşatan ortalama süresi (sn). */
    public static double ORTALAMA_SN = 0.06;
    /** Tepe bu kadar geriye bakılarak bulunur (sn). */
    public static double TEPE_SN = 0.20;
    /** Yeni top sayılabilmesi için dipten bu kadar yükselmeli. */
    public static double YUKSELIS_ESIK = 40;
    /** Hız hedefin en az bu kadar altında olmalı (hedef aşımından geri inişi top sanma). */
    public static double HEDEF_ALTI = 40;
    /** Hız hedefin bu kadar altına kadar dönünce "toparlandı". */
    public static double TOPARLANMA_TOL = 25;

    /** Her topun hızı ne kadar düşürdüğü (RPM) ve geldiği an (sn). */
    public final List<Double> dususler = new ArrayList<>();
    public final List<Double> zamanlar = new ArrayList<>();
    /** Son topta hedefe dönme süresi (sn). NaN: henüz yok. */
    public double sonToparlanma = Double.NaN;
    public double enKotuToparlanma = Double.NaN;
    /** Hız hedefe dönmeden gelen top sayısı. */
    public int erkenTop = 0;

    /** {t, ham rpm} ve {t, ortalama rpm} */
    private final Deque<double[]> ham = new ArrayDeque<>();
    private final Deque<double[]> yumusak = new ArrayDeque<>();
    private double tepe, dip;
    private boolean dipte = false, toparlaniyor = false;

    /** Yeni atış başlıyor. */
    public void sifirla() {
        ham.clear();
        yumusak.clear();
        dususler.clear();
        zamanlar.clear();
        sonToparlanma = enKotuToparlanma = Double.NaN;
        erkenTop = 0;
        dipte = toparlaniyor = false;
    }

    /** Kapı açıkken her döngüde çağır. t: saniye. */
    public void guncelle(double t, double hamRpm, double hedef) {
        ekle(ham, t, hamRpm, ORTALAMA_SN);
        double toplam = 0;
        for (double[] o : ham) toplam += o[1];
        double rpm = toplam / ham.size();

        if (!dipte) {
            ekle(yumusak, t, rpm, TEPE_SN);
            tepe = rpm;
            for (double[] o : yumusak) tepe = Math.max(tepe, o[1]);
            if (tepe - rpm >= DUSUS_ESIK && rpm <= hedef - HEDEF_ALTI) {
                if (toparlaniyor) erkenTop++;
                dususler.add(tepe - rpm);
                zamanlar.add(t);
                dip = rpm;
                dipte = toparlaniyor = true;
            }
        } else {
            dip = Math.min(dip, rpm);
            dususler.set(dususler.size() - 1, tepe - dip);
            if (rpm - dip >= YUKSELIS_ESIK) {
                dipte = false;
                yumusak.clear(); // yeni tepe buradan başlar
            }
        }
        if (toparlaniyor && rpm >= hedef - TOPARLANMA_TOL) {
            toparlaniyor = false;
            sonToparlanma = t - zamanlar.get(zamanlar.size() - 1);
            enKotuToparlanma = Double.isNaN(enKotuToparlanma) ? sonToparlanma : Math.max(enKotuToparlanma, sonToparlanma);
        }
    }

    private static void ekle(Deque<double[]> d, double t, double v, double sureSn) {
        d.addLast(new double[]{t, v});
        while (t - d.peekFirst()[0] > sureSn) d.removeFirst();
    }

    public int sayi() { return dususler.size(); }

    /** "186, 214, 243" */
    public String dususOzeti() {
        StringBuilder s = new StringBuilder();
        for (double d : dususler) s.append(s.length() > 0 ? ", " : "").append(String.format(Locale.US, "%.0f", d));
        return s.length() > 0 ? s.toString() : "-";
    }

    /** Toplar arası süreler: "0.32, 0.30" */
    public String araOzeti() {
        StringBuilder s = new StringBuilder();
        for (int i = 1; i < zamanlar.size(); i++) {
            s.append(s.length() > 0 ? ", " : "").append(String.format(Locale.US, "%.2f", zamanlar.get(i) - zamanlar.get(i - 1)));
        }
        return s.length() > 0 ? s.toString() : "-";
    }
}
