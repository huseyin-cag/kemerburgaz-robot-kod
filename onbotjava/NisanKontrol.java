package org.firstinspires.ftc.teamcode;

/** TeleOp ve otonom için ortak nişan izni ve sola pozitif dönüş komutu. */
final class NisanKontrol {
    static final double HIZ_MM_SN = 80;
    static final double DONUS_DERECE_SN = 10;
    private final DonusPid pid = new DonusPid();
    private boolean kamera;
    boolean hazir;
    String durum = "KAPALI";
    double hata, min, max;

    void sifirla() {
        pid.sifirla();
        hazir = false;
        durum = "KAPALI";
        hata = min = max = Double.NaN;
    }

    double guncelle(HucreNisan.Nokta n, double odo, double ll, boolean llHazir,
                    double hiz, double vh, double dt, double maxGuc) {
        hazir = false;
        boolean goruyor = Double.isFinite(ll);
        if (kamera != goruyor) pid.sifirla();
        kamera = goruyor;
        hata = odo;
        min = n.minHata;
        max = n.maxHata;
        if (!n.aralikVar() || !Double.isFinite(odo) || !Double.isFinite(vh) || !Double.isFinite(hiz)) {
            pid.sifirla();
            durum = "KONUM DEGISTIR";
            return 0;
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
        if (hiz >= HIZ_MM_SN) durum = "HAREKET";
        else if (kamera && !llHazir) durum = "KAMERA";
        else {
            durum = "HAZIR";
            hazir = true;
        }
        return 0;
    }
}
