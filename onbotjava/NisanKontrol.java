package org.firstinspires.ftc.teamcode;

/** TeleOp ve otonom için ortak nişan izni ve sola pozitif dönüş komutu. */
final class NisanKontrol {
    static final double HIZ_MM_SN = 80;
    static final double DONUS_DERECE_SN = 10;
    // İlk saha testi için sınırlar. Feeder ile top çıkışı arasındaki süre ölçülmeli.
    static final double CIKIS_GECIKMESI_SN = 0.080;
    static final double KILIT_HIZ_MM_SN = 300;
    private static final double IVME_MM_SN2 = 2000;
    private double sonVx = Double.NaN, sonVy;
    boolean hareketli;
    private final DonusPid pid = new DonusPid();
    private boolean kamera;
    boolean hazir;
    String durum = "KAPALI";
    double hata, min, max, hiz;

    void sifirla() {
        pid.sifirla();
        hazir = false;
        durum = "KAPALI";
        sonVx = Double.NaN;
        hareketli = false;
        hata = min = max = hiz = Double.NaN;
    }

    void cikisBolgesi(double x, double y, double vx, double vy, double hx, double hy, boolean ust) {
        if (hazir && (!Saha.atisBolgesinde(x, y, hx, hy, ust)
                || !Saha.atisBolgesinde(x + vx * CIKIS_GECIKMESI_SN, y + vy * CIKIS_GECIKMESI_SN, hx, hy, ust))) {
            hazir = false;
            durum = "CIKIS BOLGE DISINDA";
        }
    }

    // Hedef doğrultusunda ileri ve sola hız bileşenleri. Yanal sürüklenme açıyı
    // kaydırır. İleri hızın dik izdüşümü beş kenarın her birinde kalan payı değiştirir.
    private boolean hareketAraligi(HucreNisan.Nokta n, double yon, double vx, double vy, double vh) {
        double c = Math.cos(yon), s = Math.sin(yon);
        double sure = n.ucusSn + CIKIS_GECIKMESI_SN;
        double ileri = (vx * c + vy * s) * sure;
        double yan = (vy * c - vx * s) * sure
                + Math.toRadians(vh) * AtisTablosu.CIKIS_ONDE_MM * n.ucusSn;
        double dik = ileri * n.inisSin;
        // Hız tahminindeki sapma için ek pay. Aralık robotun anlık açı hatası cinsinden.
        double pay = 0.15 * Math.hypot(yan, ileri);
        double alt = Double.NEGATIVE_INFINITY, ust = Double.POSITIVE_INFINITY;
        for (double[] k : n.kenarlar) {
            double kalan = HucreNisan.ARALIK_ORANI * k[2] - k[1] * dik - pay;
            if (k[0] > 1e-9) ust = Math.min(ust, kalan / k[0]);
            else if (k[0] < -1e-9) alt = Math.max(alt, kalan / k[0]);
            else if (kalan < 0) return false;
        }
        if (!(alt < ust)) return false;
        min = Math.toDegrees(Math.atan2(yan - ust, n.uzaklik)) + vh * CIKIS_GECIKMESI_SN;
        max = Math.toDegrees(Math.atan2(yan - alt, n.uzaklik)) + vh * CIKIS_GECIKMESI_SN;
        return Double.isFinite(min) && Double.isFinite(max);
    }

    double guncelle(HucreNisan.Nokta n, double odo, double ll, boolean llHazir,
                    double yon, double vx, double vy, boolean kilit, double vh, double dt, double maxGuc) {
        hazir = false;
        hiz = Math.hypot(vx, vy);
        boolean onceHareketli = hareketli;
        boolean sakin = dt > 0 && dt <= 0.10 && Math.hypot(vx - sonVx, vy - sonVy) <= IVME_MM_SN2 * dt;
        sonVx = kilit ? vx : Double.NaN;
        sonVy = vy;
        // Dönüşün son bölümünde 80 mm/sn çevresinde iki hesap arasında gidip gelme.
        hareketli = kilit && hiz >= (onceHareketli ? 40 : HIZ_MM_SN);
        boolean goruyor = Double.isFinite(ll);
        if (kamera != goruyor) pid.sifirla();
        kamera = goruyor;
        hata = odo;
        min = n.minHata;
        max = n.maxHata;
        if (!Double.isFinite(odo) || !Double.isFinite(vh) || !Double.isFinite(hiz)
                || !Double.isFinite(yon)) {
            pid.sifirla();
            durum = "POZ GECERSIZ";
            return 0;
        }
        if (!n.aralikVar()) {
            durum = "KONUM DEGISTIR";
            if (Math.abs(odo) > PcKontrol.nisanTolerans)
                return pid.hesapla(odo, vh, dt, PcKontrol.nisanTolerans, maxGuc);
            pid.sifirla();
            return 0;
        }
        boolean hizUygun = !hareketli && hiz < HIZ_MM_SN && (!kilit || !onceHareketli || sakin);
        if (hareketli && hiz <= KILIT_HIZ_MM_SN && Math.abs(vh) < DONUS_DERECE_SN) {
            hizUygun = hareketAraligi(n, yon, vx, vy, vh) && sakin;
        }

        // Odo ağızdaki ideal noktaya, LL görülen işaret merkezine göre ölçülür.
        // İki ölçümün de kabul ettiği dönüşleri kesiştir. Zıt hatalar birbirini gizlemesin.
        double alt = odo - max, ust = odo - min;
        double komut = odo;
        if (kamera) {
            double tol = PcKontrol.nisanTolerans;
            alt = Math.max(alt, ll - tol);
            ust = Math.min(ust, ll + tol);
            if (alt > ust) {
                pid.sifirla();
                durum = "ODO/LL UYUSMUYOR";
                // Hız telafisi kameranın görüş onayıyla bağdaşmıyorsa yine de
                // statik hedefe yönel, fakat bu çevrimde top verme.
                if (hareketli && !n.sigar(odo) && Math.signum(odo) == Math.signum(ll))
                    return pid.hesapla(0.35 * odo + 0.65 * ll, vh, dt, 0, maxGuc);
                return 0;
            }
            komut = 0.35 * odo + 0.65 * ll;
        }
        if (alt > 0 || ust < 0) {
            durum = "DONUYOR";
            if (komut <= alt || komut >= ust) komut = (alt + ust) / 2;
            return pid.hesapla(komut, vh, dt, 0, maxGuc);
        }

        // Pencereye girince I kalıntısı veya kS ile merkeze sürükleme. Hızlıysa D ile frenle.
        pid.sifirla();
        if (Math.abs(vh) >= DONUS_DERECE_SN) {
            durum = "DONUS FRENI";
            return Math.max(-maxGuc, Math.min(maxGuc, -PcKontrol.aciKd * vh));
        }
        if (!hizUygun) durum = "HAREKET";
        else if (kamera && !llHazir) durum = "KAMERA";
        else {
            durum = hareketli ? "HAREKETLI HAZIR" : "HAZIR";
            hazir = true;
        }
        return 0;
    }
}
