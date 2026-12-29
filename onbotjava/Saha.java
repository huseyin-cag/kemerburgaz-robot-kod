package org.firstinspires.ftc.teamcode;

/**
 * Saha koordinatları (BIOBUZZ sahası, üstten bakış, seyirci altta).
 *
 *   Merkez (0, 0) sahanın ortası. Birim mm.
 *   +X: sağa (kırmızı duvardan maviye doğru)     +Y: yukarı (seyirciden uzağa)
 *   Açı: +X yönüne bakarken 0, sola dönüş (saat yönünün tersi) artı.
 *   Bu, Pinpoint'in kendi sistemiyle aynı (X ileri, Y sola, açı sola dönüş +).
 *
 *   Dikey çizgiler (karo birleşimleri) soldan sağa:   V  W  X  Y  Z   -> x = -2, -1, 0, +1, +2 karo
 *   Yatay çizgiler aşağıdan yukarıya:                1  2  3  4  5   -> y = -2, -1, 0, +1, +2 karo
 *
 * Başlangıç konumları:
 *   RED : sol alt, arkası sol duvara yaslı, robot sağa (+X) bakıyor, sağ kenarı 1 numaralı çizgide
 *   BLUE: sağ üst, arkası sağ duvara yaslı, robot sola (-X) bakıyor, sağ kenarı 5 numaralı çizgide
 */
public class Saha {

    public static final double KARO_MM = 609.6;            // 24 inç
    public static final double YARI_MM = 3 * KARO_MM;      // 72 inç, merkezden duvara

    // ---------------- ROBOTA GÖRE AYARLA ----------------
    /** Robotun ön-arka boyu (mm, ölçüldü). */
    public static final double ROBOT_BOY_MM = 457;
    /** Robotun sağ-sol eni (mm). */
    public static final double ROBOT_EN_MM = 445;
    // ----------------------------------------------------

    /** Dikey çizgi: 'V'..'Z' -> x (mm). */
    public static double cizgiX(char harf) {
        return -YARI_MM + (harf - 'V' + 1) * KARO_MM;
    }

    /** Yatay çizgi: 1..5 -> y (mm). */
    public static double cizgiY(int no) {
        return -YARI_MM + no * KARO_MM;
    }

    // RED: arkası sol duvarda (x = -YARI), sağa bakıyor; sağ kenarı (güney) 1. çizgide
    public static final double RED_BASLANGIC_X = -YARI_MM + ROBOT_BOY_MM / 2;
    public static final double RED_BASLANGIC_Y = cizgiY(1) + ROBOT_EN_MM / 2;
    public static final double RED_BASLANGIC_ACI = 0;
    /** Kırmızı sürücü sol duvarda, sahaya sağa doğru bakıyor: "ileri" = +X. */
    public static final double RED_SURUCU_YONU = 0;

    // BLUE: arkası sağ duvarda (x = +YARI), sola bakıyor; sağ kenarı (kuzey) 5. çizgide
    public static final double BLUE_BASLANGIC_X = YARI_MM - ROBOT_BOY_MM / 2;
    public static final double BLUE_BASLANGIC_Y = cizgiY(5) - ROBOT_EN_MM / 2;
    public static final double BLUE_BASLANGIC_ACI = 180;
    /** Mavi sürücü sağ duvarda, sahaya sola doğru bakıyor: "ileri" = -X. */
    public static final double BLUE_SURUCU_YONU = 180;

    // ORTA başlangıç (Otonom 5 / Park / "TeleOp Orta"): arkası duvarda, sahaya bakıyor,
    // sağ kenarı 3. çizgiye (y = 0) değiyor. RED (-1600.3, 222.5, 0); BLUE aynalı.
    public static final double RED_ORTA_BASLANGIC_X = RED_BASLANGIC_X;
    public static final double RED_ORTA_BASLANGIC_Y = cizgiY(3) + ROBOT_EN_MM / 2;
    public static final double BLUE_ORTA_BASLANGIC_X = BLUE_BASLANGIC_X;
    public static final double BLUE_ORTA_BASLANGIC_Y = cizgiY(3) - ROBOT_EN_MM / 2;

    /**
     * Otonom başlangıç konumunu düzeltir: robot en yakın duvara yaslanır, diğer eksende de
     * kenarı en yakın karo çizgisine (ya da duvara) oturur. otonom-planlayici.html ile aynı kural.
     * @return {x, y} (mm); açı değişmez.
     */
    public static double[] baslangicYasla(double x, double y, double aciDerece) {
        double r = Math.toRadians(aciDerece);
        double c = Math.abs(Math.cos(r)), s = Math.abs(Math.sin(r));
        double hx = c * ROBOT_BOY_MM / 2 + s * ROBOT_EN_MM / 2;   // eksenlere göre yarı genişlik
        double hy = s * ROBOT_BOY_MM / 2 + c * ROBOT_EN_MM / 2;
        x = Math.max(-YARI_MM + hx, Math.min(YARI_MM - hx, x));
        y = Math.max(-YARI_MM + hy, Math.min(YARI_MM - hy, y));
        double sol = x - (-YARI_MM + hx), sag = YARI_MM - hx - x;
        double alt = y - (-YARI_MM + hy), ust = YARI_MM - hy - y;
        double enYakin = Math.min(Math.min(sol, sag), Math.min(alt, ust));
        if (enYakin == sol || enYakin == sag) {
            x = enYakin == sol ? -YARI_MM + hx : YARI_MM - hx;
            y = cizgiyeYasla(y, hy);
        } else {
            y = enYakin == alt ? -YARI_MM + hy : YARI_MM - hy;
            x = cizgiyeYasla(x, hx);
        }
        return new double[]{x, y};
    }

    /** Merkez v, yarı genişlik h: kenarlardan biri en yakın karo çizgisine / duvara otursun. */
    private static double cizgiyeYasla(double v, double h) {
        double en = v;
        boolean bulundu = false;
        for (int k = -3; k <= 3; k++) {
            double[] adaylar = {k * KARO_MM + h, k * KARO_MM - h};
            for (double aday : adaylar) {
                if (aday < -YARI_MM + h - 0.01 || aday > YARI_MM - h + 0.01) continue;
                if (!bulundu || Math.abs(aday - v) < Math.abs(en - v)) {
                    en = aday;
                    bulundu = true;
                }
            }
        }
        return en;
    }

    // Atışta dönülecek hive merkezleri
    /** RED: 3 numaralı çizgi ile W-X ortasının kesişimi. */
    public static final double RED_HEDEF_X = (cizgiX('W') + cizgiX('X')) / 2;   // -304.8
    public static final double RED_HEDEF_Y = cizgiY(3);                          // 0
    /** BLUE: mavi hive sahada simetrik; 3 numaralı çizgi ile X-Y ortasının kesişimi. */
    public static final double BLUE_HEDEF_X = (cizgiX('X') + cizgiX('Y')) / 2;  // +304.8
    public static final double BLUE_HEDEF_Y = cizgiY(3);                         // 0

    // ---------------- Hive hücre girişleri ----------------
    // Her hive'ın iki hücresi var: biri sahanın üst yarısında (+Y), biri alt yarısında (-Y).
    // Robot hangi yarıdaysa o yarıdaki hücreye atar.
    // Giriş = x hive merkeziyle aynı, y = merkez ± HUCRE_GIRIS_Y (2-3 ve 3-4 çizgilerinin ortası).
    // Bu nokta artık yalnız RPM MESAFESİ için (AtisTablosu, RPM tablosu); gerçek ağız ~11 cm
    // dışarıda. Robotun döndüğü nişan noktası ağızda, konuma göre: HucreNisan.
    /** Hücre girişinin hive merkezinden yukarı / aşağı uzaklığı (mm). */
    public static final double HUCRE_GIRIS_Y = KARO_MM / 2;   // 304.8
    /**
     * Orta çizginin (y = 0) iki yanındaki bu bantta robotun yarımı değişmiş sayılmaz;
     * robot tam ortadayken hedef iki hücre arasında gidip gelmesin.
     */
    public static final double YARIM_HISTEREZIS_MM = 50;

    /** Robot sahanın üst yarısında mı (+Y)? Orta banttaysa önceki karar korunur. */
    public static boolean ustYarida(double robotY, boolean onceki) {
        if (robotY > YARIM_HISTEREZIS_MM) return true;
        if (robotY < -YARIM_HISTEREZIS_MM) return false;
        return onceki;
    }

    /** Hive merkezine (hiveX, hiveY) göre üst ya da alt hücrenin giriş noktası {x, y}. */
    public static double[] hucreGirisi(double hiveX, double hiveY, boolean ust) {
        return new double[]{hiveX, hiveY + (ust ? HUCRE_GIRIS_Y : -HUCRE_GIRIS_Y)};
    }

    // ---------------- Sabit atış noktaları (TeleOp: ateşe basınca gidilir) ----------------
    /**
     * Atış noktasında robot merkezinin nişan alınan hücre girişine uzaklığı (mm).
     * Otonom 1/2/3'teki ilk atış noktasıyla aynı (G,-305,-1500: hive'ın tam karşısı, girişe
     * 1195 mm; 2026-12-06'dan beri TeleOp ateşi de yalnız bu noktaya gider). Eskiden nokta duvara göre seçiliyordu (arka kenar duvardan 5 cm) ve flower
     * kapalıyken girişe ~1245 mm uzakta kalıyordu: aynı RPM'le toplar zorlanıyordu.
     */
    public static final double ATIS_MESAFESI_MM = 1195.2;
    /** Atış noktasında robotun (flower açıksa flower'ın) arka ucu ile duvar arasındaki en az boşluk (mm). */
    public static final double ATIS_DUVAR_BOSLUGU_MM = 20;
    /** Flower mek açıkken robotun arkasından taşan uzunluk (mm; planlayıcıdaki FLOWER_UZUNLUK). */
    public static final double FLOWER_UZUNLUK_MM = 105;
    private static final double FLOWER_GENISLIK_MM = 300;
    private static final double FLOWER_YARICAP_MM = 85;
    private static final double FLOWER_DUVAR_OFSET_MM = 70;
    private static final double GARDEN_DERINLIK_MM = 60;
    private static final double FLOWER_KAPATMA_PAYI_MM = 25;

    /** Flower'a doğru robotun arka ekseni boyunca düz geri giriş. */
    static boolean flowerGirisHatti(double x, double y, double nx, double ny, double aci) {
        double rad = Math.toRadians(aci);
        double ileri = (nx - x) * Math.cos(rad) + (ny - y) * Math.sin(rad);
        double yan = (ny - y) * Math.cos(rad) - (nx - x) * Math.sin(rad);
        boolean solSag = Math.abs(Math.abs(ny) - KARO_MM) <= 15 && nx * ny > 0
                && Math.abs(nx + 1410 * Math.cos(rad)) <= 35;
        boolean altUst = Math.abs(Math.abs(nx) - KARO_MM) <= 15 && nx * ny < 0
                && Math.abs(ny + 1430 * Math.sin(rad)) <= 35;
        return ileri < -100 && ileri >= -200 && Math.abs(yan) < 1 && (solSag || altUst);
    }

    static boolean flowerHizali(double x, double y, double aci, double hx, double hy, double hedefAci) {
        return Math.hypot(x - hx, y - hy) <= 20
                && Math.abs(Math.IEEEremainder(aci - hedefAci, 360)) <= 2;
    }

    /** Açık mekanizmanın arkadaki alanı Flower veya Garden bölgesine değiyor mu? */
    static boolean flowerKapatmaEngeli(double x, double y, double aciDerece) {
        if (!(Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(aciDerece))) return true;
        double c = Math.cos(Math.toRadians(aciDerece));
        double s = Math.sin(Math.toRadians(aciDerece));
        double geri = (ROBOT_BOY_MM + FLOWER_UZUNLUK_MM) / 2;
        double merkezX = x - geri * c, merkezY = y - geri * s;
        double boy = FLOWER_UZUNLUK_MM / 2 + FLOWER_KAPATMA_PAYI_MM;
        double en = Math.min(FLOWER_GENISLIK_MM, ROBOT_EN_MM) / 2 + FLOWER_KAPATMA_PAYI_MM;
        double absC = Math.abs(c), absS = Math.abs(s);
        double gardenEn = KARO_MM / 2, gardenBoy = GARDEN_DERINLIK_MM / 2;
        // Red ve Blue geometrileri saha merkezine göre 180 derece çevrilir.
        for (int yon : new int[]{1, -1}) {
            if (flowerAlaninaDegiyor(yon * (-YARI_MM + FLOWER_DUVAR_OFSET_MM), yon * -KARO_MM,
                    merkezX, merkezY, c, s, boy, en)
                    || flowerAlaninaDegiyor(yon * -KARO_MM, yon * (YARI_MM - FLOWER_DUVAR_OFSET_MM),
                    merkezX, merkezY, c, s, boy, en)) return true;
            // Garden dikdörtgeniyle kesişmeyi saha ve mekanizma eksenlerinde kontrol et.
            double dx = yon * (-YARI_MM + gardenEn) - merkezX;
            double dy = yon * (-YARI_MM + gardenBoy) - merkezY;
            if (Math.abs(dx) <= gardenEn + boy * absC + en * absS
                    && Math.abs(dy) <= gardenBoy + boy * absS + en * absC
                    && Math.abs(dx * c + dy * s) <= boy + gardenEn * absC + gardenBoy * absS
                    && Math.abs(-dx * s + dy * c) <= en + gardenEn * absS + gardenBoy * absC) return true;
        }
        return false;
    }

    private static boolean flowerAlaninaDegiyor(double x, double y, double merkezX, double merkezY,
                                                 double c, double s, double boy, double en) {
        double dx = x - merkezX, dy = y - merkezY;
        double ileri = Math.max(0, Math.abs(dx * c + dy * s) - boy);
        double yan = Math.max(0, Math.abs(-dx * s + dy * c) - en);
        return Math.hypot(ileri, yan) <= FLOWER_YARICAP_MM;
    }

    // ---------------- Atış bölgesi (2026-12-05 ölçümleri) ----------------
    // Atış Noktası Testi'nde toplar hücre girişine 1145-1550 mm uzaktan, tam karşıdan (0) ittifak
    // duvarına doğru çapraza (45 derece) kadar girdi. Bölge W-X ortasına (hive / giriş x'i)
    // göre aynalandı: tam karşının iki yanında 45'er derece. Uzaklık RPM tablosunun ölçüsü.
    public static final double ATIS_BOLGE_R_MIN = 1145, ATIS_BOLGE_R_MAX = 1550, ATIS_BOLGE_ACI = 45;
    /** Gidilen hedef bölgenin kenarından biraz içeride (tam köşeden / kenardan atılmasın). */
    public static final double ATIS_HEDEF_R_MIN = 1195, ATIS_HEDEF_R_MAX = 1500, ATIS_HEDEF_ACI = 40;

    /**
     * Robot merkezi ölçülen atış bölgesinin (ATIS_BOLGE_*: girişe 1145-1550 mm, tam karşının
     * iki yanında 45 derece) içinde mi. TeleOp'ta itilirken atışa devam edilip edilmeyeceği.
     */
    public static boolean atisBolgesinde(double rx, double ry, double hiveX, double hiveY, boolean ust) {
        double[] g = hucreGirisi(hiveX, hiveY, ust);
        double dx = rx - g[0];
        double dis = ust ? ry - g[1] : g[1] - ry;
        double r = Math.hypot(dx, dis);
        double phi = Math.toDegrees(Math.atan2(dx, dis));
        return dis > 0 && r >= ATIS_BOLGE_R_MIN && r <= ATIS_BOLGE_R_MAX && Math.abs(phi) <= ATIS_BOLGE_ACI;
    }

    /**
     * TeleOp ateşi: robotun bulunduğu yarıdaki hücre için hedef bölgede robota EN YAKIN nokta
     * {x, y, aciDerece}. Robot zaten bölgedeyse kendi konumu döner (gitmez, yerinden nişan alır).
     * Bölge tam karşının iki yanına da açık; robot hangi taraftaysa o tarafa gider. Robot (flower
     * açıksa flower'ın ucu) duvara ATIS_DUVAR_BOSLUGU_MM'den çok yaklaşmaz.
     */
    public static double[] bolgedekiAtisNoktasi(double rx, double ry, double hiveX, double hiveY,
                                                boolean ust, boolean flowerAcik) {
        double[] g = hucreGirisi(hiveX, hiveY, ust);
        double dx = rx - g[0];
        double dis = ust ? ry - g[1] : g[1] - ry;          // girişten hive'ın dışına doğru (+)
        double r = Math.hypot(dx, dis);
        double phi = Math.atan2(dx, dis);                    // 0 = tam karşı, +/- = yanlar
        double lim = Math.toRadians(ATIS_HEDEF_ACI);
        phi = Math.max(-lim, Math.min(lim, phi));
        r = Math.max(ATIS_HEDEF_R_MIN, Math.min(ATIS_HEDEF_R_MAX, r));
        double x = g[0] + r * Math.sin(phi);
        double d = r * Math.cos(phi);
        double y = ust ? g[1] + d : g[1] - d;
        double sinir = YARI_MM - ATIS_DUVAR_BOSLUGU_MM - ROBOT_BOY_MM / 2 - (flowerAcik ? FLOWER_UZUNLUK_MM : 0);
        x = Math.max(-sinir, Math.min(sinir, x));
        y = Math.max(-sinir, Math.min(sinir, y));
        double aci = Math.toDegrees(Math.atan2(g[1] - y, g[0] - x)) + RobotCekirdek.ATIS_YONU_DERECE;
        return new double[]{x, y, aci};
    }

    // Hücreye döndüğünde gövde ve açık flower duvar payı içinde kalmalı.
    static boolean yerindenAtis(double x, double y, double hx, double hy, boolean ust,
                                boolean flower, HucreNisan.Nokta n) {
        if (!n.aralikVar() || !atisBolgesinde(x, y, hx, hy, ust)) return false;
        double yon = Math.atan2(n.y - y, n.x - x) + Math.toRadians(RobotCekirdek.ATIS_YONU_DERECE);
        double c = Math.abs(Math.cos(yon)), s = Math.abs(Math.sin(yon));
        double arka = ROBOT_BOY_MM / 2 + (flower ? FLOWER_UZUNLUK_MM : 0);
        double sinir = YARI_MM - ATIS_DUVAR_BOSLUGU_MM;
        return Math.abs(x) + arka * c + ROBOT_EN_MM / 2 * s <= sinir
                && Math.abs(y) + arka * s + ROBOT_EN_MM / 2 * c <= sinir;
    }

    /** Yakın/çapraz konumdan en fazla 350 mm'lik tek düzeltme. Aynı hücrede kalır.
     * Yarıçapı biraz büyütüp yaklaşma açısını azaltarak kenarlardan uzaklaşır. */
    static double[] icAtisNoktasi(double rx, double ry, double hx, double hy, boolean ust, boolean flower) {
        return icAtisNoktasi(rx, ry, hx, hy, ust, flower, false);
    }

    static double[] icAtisNoktasi(double rx, double ry, double hx, double hy, boolean ust, boolean flower,
                                  boolean yeniBakis) {
        double[] g = hucreGirisi(hx, hy, ust);
        double dx = rx - g[0], dis = (ry - g[1]) * (ust ? 1 : -1);
        if (!(dis > 0) || !Double.isFinite(dx)) return null;
        double aci = Math.atan2(dx, dis);
        double r = Math.hypot(dx, dis);
        for (int i = 0; i < 4; i++) {
            double a = Math.copySign(Math.min(Math.abs(aci), Math.toRadians(38 - 4 * i)), aci);
            double uzaklik = Math.max(1240 + 20 * i, Math.min(1400, r));
            double x = g[0] + uzaklik * Math.sin(a);
            double y = g[1] + (ust ? 1 : -1) * uzaklik * Math.cos(a);
            if (yeniBakis && Math.hypot(x - rx, y - ry) < 80) {
                // Yeni görüş için aynı mesafede yana kay. Eski noktaya tekrar komut verme.
                a += Math.copySign(Math.toRadians(6), a == 0 ? -hx : -a);
                x = g[0] + uzaklik * Math.sin(a);
                y = g[1] + (ust ? 1 : -1) * uzaklik * Math.cos(a);
                if (Math.hypot(x - rx, y - ry) < 80) continue;
            }
            if (Math.hypot(x - rx, y - ry) > 350 || !atisBolgesinde(x, y, hx, hy, ust)) continue;
            HucreNisan.Nokta n = HucreNisan.hesapla(x, y, hx, hy, ust);
            if (!n.sigar(-1.5) || !n.sigar(1.5)) continue;
            double yon = Math.atan2(n.y - y, n.x - x) + Math.toRadians(RobotCekirdek.ATIS_YONU_DERECE);
            if (!yerindenAtis(x, y, hx, hy, ust, flower, n)) continue;
            return new double[]{x, y, Math.toDegrees(yon)};
        }
        return null;
    }

    /**
     * Robotun bulunduğu yarıdaki sabit atış noktası {x, y, aciDerece}: hive'ın tam karşısında
     * (x = hive x), o yarının hücre girişinden ATIS_MESAFESI_MM uzakta, arkası o yarının
     * duvarına dönük, yüzü hive'a dönük. Flower açık ya da kapalı aynı nokta; arka uç
     * (flower açıksa flower'ın ucu) duvara ATIS_DUVAR_BOSLUGU_MM'den çok yaklaşacaksa içeri çekilir.
     */
    public static double[] atisNoktasi(double hiveX, double hiveY, boolean ust, boolean flowerAcik) {
        double arka = ROBOT_BOY_MM / 2 + (flowerAcik ? FLOWER_UZUNLUK_MM : 0);
        double[] giris = hucreGirisi(hiveX, hiveY, ust);
        double enFazla = YARI_MM - ATIS_DUVAR_BOSLUGU_MM - arka;   // duvara çarpmadan en uzak |y|
        double y = Math.min(Math.abs(giris[1]) + ATIS_MESAFESI_MM, enFazla);
        if (!ust) y = -y;
        double aci = Math.toDegrees(Math.atan2(giris[1] - y, giris[0] - hiveX)) + RobotCekirdek.ATIS_YONU_DERECE;
        return new double[]{hiveX, y, aci};
    }
}
