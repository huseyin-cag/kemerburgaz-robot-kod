package org.firstinspires.ftc.teamcode;

/**
 * Mesafeye göre shooter hızı: atış fiziğinden (balistik) hesaplanan RPM çarpanı.
 *
 * Mesafe (RPM için kodun her yerinde kullanılan) = robot merkezinden hücre girişine
 * (Saha.hucreGirisi: hive x, ±Saha.HUCRE_GIRIS_Y) uzaklık, mm. Robotun döndüğü nişan noktası
 * artık ağızda (HucreNisan) ama RPM ölçüsü bu kaldı: tablo ve 1145 mm referansı değişmesin.
 * Hedef RPM = PC sayfasındaki hedef RPM x çarpan. REFERANS_MM'de çarpan 1: sayfadaki RPM'ler
 * aynen (bu mesafede iyi attığı görüldü). Sayfadan RPM değişince bütün mesafeler birlikte kayar.
 *
 * Model: top CIKIS_ACISI ile çıkar, sürtünmesiz eğik atış. Hücre ağzının ortasından geçmek için
 * gereken hız  v^2 = g d^2 / (2 cos^2(a) (d tan(a) - dh)),  RPM ~ v (teker verimi sabit sayılır).
 *   d  = topun çıktığı noktadan hücre ağzının ortasına yatay uzaklık
 *   dh = hücre ağzı ortası yüksekliği - topun çıktığı yükseklik
 * Sonuç (65 derece, dh ~1,1 m): 1100-1650 mm arası gereken hız neredeyse sabit (±%5); robot
 * yaklaştıkça top dik tırmanmak zorunda, hız hızla artar (~980 mm'de +%15, ~850 mm'de yetişmez).
 * Bu yüzden düz bir doğru (lineer) değil eğri kullanılır.
 *
 * Saha ölçüleri resmi BIOBUZZ Competition Manual TU12, Şekil 9-10: yukarı bakan hücre ağzının
 * alt kenarı yerden 53,5 in (135,9 cm), üst kenarı 65,6 in (166,6 cm). Ağzın ortasının hive
 * milinden yatay uzaklığı şekilden ölçüldü (~41,5 cm; kodun nişan noktası 30,5 cm'de).
 *
 * DİKKAT: CIKIS_YUKSEKLIK_MM ve CIKIS_ONDE_MM TAHMİN (2026-12-05). Robotta ölç ve yaz: en çok
 * yakın atışları etkiler. Çıkış açısı kullanıcıdan: 65 derece.
 */
public class AtisTablosu {

    // ---------------- ROBOTA GÖRE ÖLÇ ----------------
    /** Topun yerle yaptığı çıkış açısı (derece). */
    public static final double CIKIS_ACISI_DERECE = 65;
    /** Topun atıcıdan çıktığı noktanın yerden yüksekliği (mm). TAHMİN, ölç. */
    public static final double CIKIS_YUKSEKLIK_MM = 380;
    /** Topun çıktığı nokta robot merkezinin ne kadar önünde (atış yönünde, mm). TAHMİN, ölç. */
    public static final double CIKIS_ONDE_MM = 180;
    // --------------------------------------------------

    /** Yukarı bakan hücre ağzının ortasının yerden yüksekliği (mm): (1359 + 1666) / 2. */
    public static final double AGIZ_YUKSEKLIK_MM = 1512;
    /** Hücre ağzı ortasının hive milinden (sahada y = 0) yatay uzaklığı (mm). */
    public static final double AGIZ_MILDEN_MM = 415;

    /** Bu mesafede (mm) sayfadaki hedef RPM'ler doğru kabul edilir (otonomun ilk atışı). */
    public static final double REFERANS_MM = 1145;

    /** Çarpan RPM'i bundan yukarı çıkaramaz (akü ~11 V'ta shooter'ların gerçekte ulaşabildiği). */
    public static final double EN_FAZLA_RPM = 3300;
    /** Çarpan RPM'i bundan aşağı indiremez. */
    public static final double EN_AZ_RPM = 1500;

    /**
     * Bu mesafeden hücre ağzının ortasına girmek için gereken çıkış hızı (m/sn);
     * top hiç yetişemiyorsa (çok yakın) sonsuz.
     */
    public static double gerekenHiz(double mesafeMm) {
        double d = (mesafeMm - (AGIZ_MILDEN_MM - Saha.HUCRE_GIRIS_Y) - CIKIS_ONDE_MM) / 1000.0;
        double dh = (AGIZ_YUKSEKLIK_MM - CIKIS_YUKSEKLIK_MM) / 1000.0;
        double a = Math.toRadians(CIKIS_ACISI_DERECE);
        double k = d * Math.tan(a) - dh;
        if (d <= 0 || k <= 0) {
            return Double.POSITIVE_INFINITY;
        }
        return Math.sqrt(9.81 * d * d / (2 * Math.cos(a) * Math.cos(a) * k));
    }

    /** Mesafeye göre RPM çarpanı (REFERANS_MM'de 1); top yetişemiyorsa sonsuz. */
    public static double carpan(double mesafeMm) {
        double v0 = gerekenHiz(REFERANS_MM);
        if (Double.isInfinite(v0)) {
            return 1.0;   // ölçüler tutarsız (referans bile yetişmiyor): ölçekleme yapma
        }
        return gerekenHiz(mesafeMm) / v0;
    }

    /**
     * Bu mesafe için hedef RPM. referansRpm: sayfadaki hedef (REFERANS_MM'de doğru olan).
     * Sınırlar referansın kendisini değiştirmez: sayfada 3300'ün üstü yazılıysa o kalır.
     */
    public static double rpm(double referansRpm, double mesafeMm) {
        if (referansRpm <= 0) return referansRpm;
        double r = referansRpm * carpan(mesafeMm);
        if (r > referansRpm) r = Math.min(r, Math.max(EN_FAZLA_RPM, referansRpm));
        if (r < referansRpm) r = Math.max(r, Math.min(EN_AZ_RPM, referansRpm));
        return r;
    }

    /** Bu mesafe için gereken RPM sınırı aşıyor mu (robot hücreye fazla yakın)? */
    public static boolean cokYakin(double referansRpm, double mesafeMm) {
        return referansRpm > 0 && referansRpm * carpan(mesafeMm) > Math.max(EN_FAZLA_RPM, referansRpm);
    }
}