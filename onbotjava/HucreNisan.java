package org.firstinspires.ftc.teamcode;

/**
 * Hücre ağzında EN GÜVENLİ NİŞAN NOKTASI: robot hive'ın tam karşısında değilken de topun
 * en rahat gireceği yere döner.
 *
 * Eskiden nişan hep (hive x, ±304.8) idi (Saha.hucreGirisi). O nokta gerçek ağzın ~11 cm
 * gerisinde (mil tarafında): karşıdan atınca yön aynı, ama çaprazdan atınca nişan çizgisi
 * ağzı robot tarafındaki kenara yakın kesiyordu (4-7 derece sapma).
 *
 * Ağız (resmi kılavuz TU12, Şekil 9-10 / 9-11):
 *   - "Ev" biçimli beşgen: 50.8 cm geniş (hive mili yönünde = saha x), tabandan 19.35 cm düz
 *     kenar, sonra çatı gibi daralıp 35.55 cm'de sivri uç.
 *   - Yukarı bakan hücrenin ağzı robota (dışarı) dönük ve 60 derece eğik (normali yataydan
 *     30 derece yukarı): taban kenarı dışta ve alçakta (yerden 135.9 cm), sivri uç içte ve
 *     yüksekte (166.6 cm). Ağzın ortası milden ~41.5 cm, yerden ~151 cm.
 *
 * Hesap: top robottan atış eğrisiyle (AtisTablosu'nun açı / yükseklik değerleri) gelir. Topun
 * gördüğü "pencere" = ağız beşgeninin topun geliş yönüne dik düzleme izdüşümü (yandan bakınca
 * daralır, eğilir). Pencere top yarıçapı kadar içeriden daraltılır. Atış hataları bir kutu:
 *   - yanal: nişan hata payı (PcKontrol.nisanTolerans) x uzaklık + YANAL_EK_MM
 *   - boyuna: RPM / top farkı (HIZ_HATA_ORANI) -> top ağızda daha yukarı / aşağı geçer
 * Bu kutunun en büyük kopyasının sığdığı nokta seçilir (doğrusal programlama), eşitlikte
 * o bölgenin ortası. Robot karşıdayken bu nokta ağzın ortasına (x = hive x) düşer.
 *
 * ÖNEMLİ: RPM için kullanılan mesafe DEĞİŞMEDİ (robottan Saha.hucreGirisi'ne uzaklık): RPM
 * tablosu, 1145 mm referansı ve test noktalarının mesafeleri aynı. Bu sınıf yalnız robotun
 * DÖNDÜĞÜ YÖNÜ belirler.
 */
public class HucreNisan {

    // ---------------- Ağız ölçüleri (kılavuz) ----------------
    /** Ağzın yarı genişliği (mm): 20 in / 2. */
    public static final double AGIZ_YARI_GENISLIK_MM = 254;
    /** Tabandan düz kenarların bittiği yer (mm): 7.61 in. */
    public static final double AGIZ_DUZ_MM = 193.5;
    /** Tabandan sivri uca (mm): 14 in. */
    public static final double AGIZ_BOY_MM = 355.5;
    /** Ağız yüzeyinin yatayla açısı (derece); hive kolu 30 derece eğik, ağız ona dik. */
    public static final double AGIZ_EGIM_DERECE = 60;
    /** Taban kenarının yerden yüksekliği (mm): 53.5 in. */
    public static final double TABAN_YUKSEKLIK_MM = 1359;
    /** Taban kenarının hive milinden yatay uzaklığı (mm): ağız ortası AtisTablosu.AGIZ_MILDEN_MM'de. */
    public static final double TABAN_MILDEN_MM =
            AtisTablosu.AGIZ_MILDEN_MM + AGIZ_BOY_MM / 2 * Math.cos(Math.toRadians(AGIZ_EGIM_DERECE));
    /** Top (polen) yarıçapı (mm): 7.1 cm çap. */
    public static final double TOP_YARICAP_MM = 35.5;

    // ---------------- Atış hatası varsayımları ----------------
    /** Yanal hataya eklenen sabit pay (mm): top / teker farkı. */
    public static final double YANAL_EK_MM = 20;
    /** Top hızındaki göreli hata (RPM toleransı + top farkı). */
    public static final double HIZ_HATA_ORANI = 0.025;
    /** Robot bundan az kıpırdarsa nokta yeniden hesaplanmaz (mm): dönerken hedef titremesin. */
    public static final double TEKRAR_HESAP_MM = 20;

    // Saha testi için başlangıç değeri. Geometrik aralığın kenarlarında ek pay bırak.
    static final double ARALIK_ORANI = 0.70;

    /** Hesap sonucu. Saha koordinatı (mm). */
    public static final class Nokta {
        /** Nişan noktası (sahada, ağız yüzeyinde). */
        public double x, y, z;
        /** Ağız içindeki yeri: ortadan yana (mm, +: saha +x) ve tabandan yukarı (mm, 0..355). */
        public double agizX, agizV;
        /** Topun kenarı ile ağız kenarı arasındaki en küçük boşluk (mm, hatasız atışta). <0: sığmıyor. */
        public double payMm;
        /** Hata kutusunun kaç katı sığıyor: >= 1 ise tolerans içindeki her atış girer. */
        public double guven;
        /** false: top bu konumdan ağza giremiyor (çok yakın / arkada); nişan ağzın ortasında. */
        public boolean girebilir;

        // İşaret DonusPid ile aynı: hedef yönü eksi gerçek yön, sola pozitif.
        public double minHata = Double.NaN, maxHata = Double.NaN;

        // Hareket hesabı için son izdüşüm. Her satır {yanal normal, dik normal, kalan mm}.
        double[][] kenarlar;
        double ucusSn, inisSin, uzaklik;

        public boolean aralikVar() {
            return girebilir && Double.isFinite(minHata) && Double.isFinite(maxHata)
                    && minHata <= 0 && maxHata >= 0 && minHata < maxHata;
        }

        public boolean sigar(double hata) {
            return aralikVar() && hata >= minHata && hata <= maxHata;
        }

        Nokta kopya() {
            Nokta n = new Nokta();
            n.x = x; n.y = y; n.z = z;
            n.agizX = agizX; n.agizV = agizV;
            n.kenarlar = kenarlar; // Hesap bittikten sonra değişmez.
            n.ucusSn = ucusSn; n.inisSin = inisSin; n.uzaklik = uzaklik;
            n.minHata = minHata; n.maxHata = maxHata;
            n.payMm = payMm; n.guven = guven; n.girebilir = girebilir;
            return n;
        }
    }

    // ---------------- Önbellek (her kullanan kendi örneğini tutar) ----------------
    private Nokta son;
    private double sonRx = Double.NaN, sonRy, sonHx, sonHy;
    private boolean sonUst;
    private double sonTolerans;

    /**
     * Robot (rx, ry)'deyken hive (hx, hy)'nin üst / alt hücresinde nişan noktası. Robot
     * TEKRAR_HESAP_MM'den az kıpırdadıysa önceki sonuç döner (dönerken hedef sabit kalır).
     */
    public Nokta nokta(double rx, double ry, double hx, double hy, boolean ust) {
        double tolerans = PcKontrol.nisanTolerans;
        if (sonTolerans != tolerans || son == null || Double.isNaN(sonRx) || ust != sonUst || hx != sonHx || hy != sonHy
                || Math.hypot(rx - sonRx, ry - sonRy) > TEKRAR_HESAP_MM) {
            son = hesapla(rx, ry, hx, hy, ust);
            sonTolerans = tolerans;
            sonRx = rx;
            sonRy = ry;
            sonHx = hx;
            sonHy = hy;
            sonUst = ust;
        }
        return son;
    }

    /** Ağzın ortası (eski hesaplarla karşılaştırma ve yedek için). */
    public static double[] agizOrtasi(double hx, double hy, boolean ust) {
        double[] p = agizNoktasi(0, AGIZ_BOY_MM / 2);
        return new double[]{hx + p[0], ust ? hy + p[1] : hy - p[1], p[2]};
    }

    /** Ağız beşgeninin köşeleri (sahada {x, y} listesi; çizim için), tabandan başlayarak. */
    public static double[][] agizKoseleri(double hx, double hy, boolean ust) {
        double[][] k = besgen();
        double[][] s = new double[k.length][];
        for (int i = 0; i < k.length; i++) {
            double[] p = agizNoktasi(k[i][0], k[i][1]);
            s[i] = new double[]{hx + p[0], ust ? hy + p[1] : hy - p[1]};
        }
        return s;
    }

    /** Önbelleksiz hesap. */
    public static Nokta hesapla(double rx, double ry, double hx, double hy, boolean ust) {
        // Alt hücre üst hücrenin hive merkezine göre aynası: hesap üst hücre için yapılır.
        double ux = rx - hx;
        double uy = ust ? ry - hy : hy - ry;
        Nokta n;
        try {
            n = ustHucre(ux, uy);
        } catch (RuntimeException e) {
            n = null;
        }
        if (n == null) {
            n = yedek();
        }
        if (!ust) {
            double min = n.minHata;
            n.minHata = -n.maxHata;
            n.maxHata = -min;
            if (n.kenarlar != null) {
                for (double[] kenar : n.kenarlar) kenar[0] = -kenar[0];
            }
        }
        n.x += hx;
        n.y = ust ? hy + n.y : hy - n.y;
        return n;
    }

    // ======================================================================
    // Hesabın içi: hive merkezi (0, 0), üst hücre (ağız +y'ye bakıyor)
    // ======================================================================

    private static double[][] besgen() {
        double w = AGIZ_YARI_GENISLIK_MM;
        return new double[][]{{-w, 0}, {w, 0}, {w, AGIZ_DUZ_MM}, {0, AGIZ_BOY_MM}, {-w, AGIZ_DUZ_MM}};
    }

    /** Ağız koordinatı (yana a, tabandan yukarı v) -> {x, y, z}. */
    private static double[] agizNoktasi(double a, double v) {
        double e = Math.toRadians(AGIZ_EGIM_DERECE);
        return new double[]{a, TABAN_MILDEN_MM - v * Math.cos(e), TABAN_YUKSEKLIK_MM + v * Math.sin(e)};
    }

    private static Nokta yedek() {
        double[] p = agizNoktasi(0, AGIZ_BOY_MM / 2);
        Nokta n = new Nokta();
        n.x = p[0];
        n.y = p[1];
        n.z = p[2];
        n.agizX = 0;
        n.agizV = AGIZ_BOY_MM / 2;
        n.payMm = Double.NaN;
        n.guven = Double.NaN;
        n.girebilir = false;
        return n;
    }

    private static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    /** Robot (rx, ry), hive merkezi orijinde, üst hücre. null: hesaplanamadı. */
    private static Nokta ustHucre(double rx, double ry) {
        double e = Math.toRadians(AGIZ_EGIM_DERECE);
        // Ağız yüzeyinin dışa-yukarı normali (yüzeye dik): (0, sin e, cos e)
        double[] normal = {0, Math.sin(e), Math.cos(e)};
        double[] taban = agizNoktasi(0, 0);
        double[][] kose = besgen();
        double alfa = Math.toRadians(AtisTablosu.CIKIS_ACISI_DERECE);
        double tol = Math.toRadians(Math.max(0.5, PcKontrol.nisanTolerans));

        double a = 0, v = AGIZ_BOY_MM / 2;   // ağzın ortasından başla
        Nokta n = null;
        for (int tur = 0; tur < 5; tur++) {
            double[] T = agizNoktasi(a, v);
            double dx = T[0] - rx, dy = T[1] - ry;
            double L = Math.hypot(dx, dy);
            if (L < 1) return null;
            double cx = dx / L, cy = dy / L;
            // Atış eğrisi: top robot merkezinin CIKIS_ONDE_MM önünden, CIKIS_YUKSEKLIK_MM'den çıkar.
            double s = (L - AtisTablosu.CIKIS_ONDE_MM) / 1000.0;
            double dz = (T[2] - AtisTablosu.CIKIS_YUKSEKLIK_MM) / 1000.0;
            double k = s * Math.tan(alfa) - dz;
            if (s <= 0 || k <= 0) return null;   // top yetişemez
            double v0kare = 9.81 * s * s / (2 * Math.cos(alfa) * Math.cos(alfa) * k);
            double vh = Math.sqrt(v0kare) * Math.cos(alfa);
            double vz = Math.sqrt(v0kare) * Math.sin(alfa) - 9.81 * s / vh;
            double g = Math.atan2(-vz, vh);   // iniş açısı (+: iniyor, -: hâlâ çıkıyor)
            double[] V = {Math.cos(g) * cx, Math.cos(g) * cy, -Math.sin(g)};
            if (dot(normal, V) > -0.05) {
                return null;   // top ağzı içeriden / yalayarak geçer: giremez
            }
            // Pencere düzlemi (topun yönüne dik): p yatay-yanal, q "yukarı"
            double[] p = {-cy, cx, 0};
            double[] q = {Math.sin(g) * cx, Math.sin(g) * cy, Math.cos(g)};
            double[][] W = new double[kose.length][];
            for (int i = 0; i < kose.length; i++) {
                double[] P = agizNoktasi(kose[i][0], kose[i][1]);
                W[i] = new double[]{dot(P, p), dot(P, q)};
            }
            // Hata kutusu yarı boyları
            double A = L * Math.tan(tol) + YANAL_EK_MM;
            double B = 2 * HIZ_HATA_ORANI * k * 1000.0 * Math.cos(g);
            n = new Nokta();
            n.ucusSn = s / vh;
            n.inisSin = Math.sin(g);
            n.uzaklik = L;
            double[] c = enGuvenli(W, A, Math.max(1, Math.abs(B)), n);
            if (c == null) return null;
            // Pencere noktasını topun yönünde ağız yüzeyine taşı
            double[] Q = {c[0] * p[0] + c[1] * q[0], c[0] * p[1] + c[1] * q[1], c[0] * p[2] + c[1] * q[2]};
            double t = -(normal[0] * (Q[0] - taban[0]) + normal[1] * (Q[1] - taban[1])
                    + normal[2] * (Q[2] - taban[2])) / dot(normal, V);
            double X = Q[0] + t * V[0], Z = Q[2] + t * V[2];
            double yeniA = X, yeniV = (Z - TABAN_YUKSEKLIK_MM) / Math.sin(e);
            n.agizX = yeniA;
            n.agizV = yeniV;
            double[] S = agizNoktasi(yeniA, yeniV);
            n.x = S[0];
            n.y = S[1];
            n.z = S[2];
            n.guven = c[2];
            n.payMm = c[3];
            n.girebilir = c[3] > 0;
            // +p gerçek atışın sola kaymasıdır, hedef eksi gerçek açı bunun tersidir.
            n.minHata = -ARALIK_ORANI * Math.toDegrees(Math.atan2(c[5], L));
            n.maxHata = -ARALIK_ORANI * Math.toDegrees(Math.atan2(c[4], L));
            boolean bitti = Math.abs(yeniA - a) < 1 && Math.abs(yeniV - v) < 1;
            a = yeniA;
            v = yeniV;
            if (bitti) break;
        }
        return n;
    }

    /**
     * Pencere çokgeni W (konveks), hata kutusu [-A, A] x [-B, B]. Kutunun en büyük kopyasının
     * (k katı) top yarıçapı kadar daraltılmış pencereye sığdığı nokta; eşitlikte bölgenin ortası.
     * @return {x, y, k, pay (mm), en az ve en çok yanal kayma (mm)} ya da null
     */
    private static double[] enGuvenli(double[][] W, double A, double B, Nokta sonuc) {
        int n = W.length;
        double alan = 0;
        for (int i = 0; i < n; i++) {
            double[] u = W[i], w = W[(i + 1) % n];
            alan += u[0] * w[1] - w[0] * u[1];
        }
        if (Math.abs(alan) < 1) return null;   // pencere çizgiye inmiş
        double yon = alan > 0 ? 1 : -1;
        // Kenarlar: m . x <= g  (m birim dış normal, g top yarıçapı kadar içeride), h = kutu genişliği
        double[][] m = new double[n][];
        double[] gg = new double[n], h = new double[n];
        for (int i = 0; i < n; i++) {
            double[] u = W[i], w = W[(i + 1) % n];
            double ex = w[0] - u[0], ey = w[1] - u[1], l = Math.hypot(ex, ey);
            if (l < 1e-6) return null;
            m[i] = new double[]{yon * ey / l, -yon * ex / l};
            gg[i] = m[i][0] * u[0] + m[i][1] * u[1] - TOP_YARICAP_MM;
            h[i] = Math.abs(m[i][0]) * A + Math.abs(m[i][1]) * B;
        }
        // En büyük k: 3 kısıtın kesiştiği köşeler (doğrusal programlama, 5 kenarda 10 üçlü)
        double enK = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < n; i++) {
            for (int j = i + 1; j < n; j++) {
                for (int l = j + 1; l < n; l++) {
                    double[] r = coz3(m[i], h[i], gg[i], m[j], h[j], gg[j], m[l], h[l], gg[l]);
                    if (r == null) continue;
                    boolean olur = true;
                    for (int t = 0; t < n && olur; t++) {
                        if (m[t][0] * r[0] + m[t][1] * r[1] + r[2] * h[t] > gg[t] + 1e-6) olur = false;
                    }
                    if (olur && r[2] > enK) enK = r[2];
                }
            }
        }
        if (Double.isInfinite(enK)) return null;
        // Eşitlik / titreme olmasın: k biraz gevşetilince kalan bölgenin ağırlık merkezi
        double kk = enK - Math.max(0.05, 0.1 * Math.abs(enK));
        double[] c = bolgeMerkezi(m, gg, h, kk, W);
        if (c == null) return null;
        sonuc.kenarlar = new double[n][3];
        double alt = Double.NEGATIVE_INFINITY, ust = Double.POSITIVE_INFINITY;
        double pay = Double.POSITIVE_INFINITY, kNokta = Double.POSITIVE_INFINITY;
        for (int t = 0; t < n; t++) {
            double bos = gg[t] - (m[t][0] * c[0] + m[t][1] * c[1]);
            // Her kenarda mx * yanalKayma <= kalan. Yarıçap gg'de zaten çıkarıldı.
            // Açısal hata burada ölçülen değişken, A içindeki açıyı ikinci kez düşme.
            double mx = m[t][0];
            double kalan = bos - Math.abs(mx) * YANAL_EK_MM - Math.abs(m[t][1]) * B;
            sonuc.kenarlar[t][0] = mx;
            sonuc.kenarlar[t][1] = m[t][1];
            sonuc.kenarlar[t][2] = kalan;
            if (mx > 1e-9) ust = Math.min(ust, kalan / mx);
            else if (mx < -1e-9) alt = Math.max(alt, kalan / mx);
            else if (kalan < 0) alt = ust = Double.NaN;
            pay = Math.min(pay, bos);
            kNokta = Math.min(kNokta, bos / Math.max(1e-9, h[t]));
        }
        return new double[]{c[0], c[1], kNokta, pay, alt, ust};
    }

    /** m1.c + k h1 = g1 (3 denklem), {cx, cy, k} ya da null. */
    private static double[] coz3(double[] m1, double h1, double g1, double[] m2, double h2, double g2,
                                 double[] m3, double h3, double g3) {
        double det = m1[0] * (m2[1] * h3 - h2 * m3[1]) - m1[1] * (m2[0] * h3 - h2 * m3[0])
                + h1 * (m2[0] * m3[1] - m2[1] * m3[0]);
        if (Math.abs(det) < 1e-9) return null;
        double dx = g1 * (m2[1] * h3 - h2 * m3[1]) - m1[1] * (g2 * h3 - h2 * g3) + h1 * (g2 * m3[1] - m2[1] * g3);
        double dy = m1[0] * (g2 * h3 - h2 * g3) - g1 * (m2[0] * h3 - h2 * m3[0]) + h1 * (m2[0] * g3 - g2 * m3[0]);
        double dk = m1[0] * (m2[1] * g3 - g2 * m3[1]) - m1[1] * (m2[0] * g3 - g2 * m3[0]) + g1 * (m2[0] * m3[1] - m2[1] * m3[0]);
        return new double[]{dx / det, dy / det, dk / det};
    }

    /** {m_i . c <= g_i - kk h_i} bölgesinin ağırlık merkezi (pencereyi kapsayan kareden kırparak). */
    private static double[] bolgeMerkezi(double[][] m, double[] gg, double[] h, double kk, double[][] W) {
        double minX = Double.POSITIVE_INFINITY, maxX = Double.NEGATIVE_INFINITY;
        double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;
        for (double[] w : W) {
            minX = Math.min(minX, w[0]);
            maxX = Math.max(maxX, w[0]);
            minY = Math.min(minY, w[1]);
            maxY = Math.max(maxY, w[1]);
        }
        double pay = 1000;   // k < 0 iken bölge pencerenin dışına taşabilir
        java.util.List<double[]> poly = new java.util.ArrayList<double[]>();
        poly.add(new double[]{minX - pay, minY - pay});
        poly.add(new double[]{maxX + pay, minY - pay});
        poly.add(new double[]{maxX + pay, maxY + pay});
        poly.add(new double[]{minX - pay, maxY + pay});
        for (int i = 0; i < m.length; i++) {
            double sinir = gg[i] - kk * h[i];
            java.util.List<double[]> yeni = new java.util.ArrayList<double[]>();
            for (int j = 0; j < poly.size(); j++) {
                double[] u = poly.get(j), w = poly.get((j + 1) % poly.size());
                double fu = m[i][0] * u[0] + m[i][1] * u[1] - sinir;
                double fw = m[i][0] * w[0] + m[i][1] * w[1] - sinir;
                if (fu <= 0) yeni.add(u);
                if ((fu < 0 && fw > 0) || (fu > 0 && fw < 0)) {
                    double t = fu / (fu - fw);
                    yeni.add(new double[]{u[0] + t * (w[0] - u[0]), u[1] + t * (w[1] - u[1])});
                }
            }
            poly = yeni;
            if (poly.size() < 3) break;
        }
        if (poly.size() < 3) return null;
        double ax = 0, ay = 0, a2 = 0;
        for (int j = 0; j < poly.size(); j++) {
            double[] u = poly.get(j), w = poly.get((j + 1) % poly.size());
            double cr = u[0] * w[1] - w[0] * u[1];
            a2 += cr;
            ax += (u[0] + w[0]) * cr;
            ay += (u[1] + w[1]) * cr;
        }
        if (Math.abs(a2) < 1e-9) {
            double sx = 0, sy = 0;
            for (double[] u : poly) {
                sx += u[0];
                sy += u[1];
            }
            return new double[]{sx / poly.size(), sy / poly.size()};
        }
        return new double[]{ax / (3 * a2), ay / (3 * a2)};
    }

    /** Durum ekranı için kısa satır. */
    public static String ozet(Nokta n) {
        if (n == null) return "-";
        if (!n.girebilir && Double.isNaN(n.payMm)) {
            return "agzin ortasina (tahmin: buradan top zor girer, cok yakin / yandan)";
        }
        return String.format(java.util.Locale.US, "agizda %+.0f yana, tabandan %.0f mm; pay %.0f mm%s",
                n.agizX, n.agizV, n.payMm, n.payMm <= 0 ? " (tahmin: top sigmiyor)"
                        : n.guven < 1 ? " (nisan / RPM hatasinda kenara degebilir)" : "");
    }
}
