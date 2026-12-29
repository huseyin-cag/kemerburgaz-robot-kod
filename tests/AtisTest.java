package org.firstinspires.ftc.teamcode;

/** Masaüstü testi. FTC ve Android derleme sınıf yoluyla java -ea kullanılır. */
public final class AtisTest {
    private static HucreNisan.Nokta nokta(double mesafe, double aci, boolean ust) {
        double a = Math.toRadians(aci);
        return HucreNisan.hesapla(mesafe * Math.sin(a),
                (ust ? 1 : -1) * (Saha.HUCRE_GIRIS_Y + mesafe * Math.cos(a)), 0, 0, ust);
    }

    private static void geometri() {
        HucreNisan.Nokta orta = nokta(1350, 0, true);
        assert orta.sigar(4) && orta.sigar(-4) && !orta.sigar(6);
        assert !nokta(1145, 40, true).aralikVar();
        assert !HucreNisan.hesapla(0, 0, 0, 0, true).sigar(0);
        HucreNisan.Nokta capraz = nokta(1350, 40, true);
        assert capraz.sigar(3.2) && !capraz.sigar(-3.2);
        assert capraz.kopya().sigar(3.2);
        int sayi = 0;
        for (int m = 1145; m <= 1550; m += 5) {
            for (int a = -45; a <= 45; a++) {
                HucreNisan.Nokta u = nokta(m, a, true), v = nokta(m, a, false);
                assert u.aralikVar() == v.aralikVar();
                assert u.sigar(0) == u.aralikVar();
                if (u.aralikVar()) {
                    assert u.minHata == -v.maxHata && u.maxHata == -v.minHata;
                    assert u.sigar(u.minHata) && u.sigar(u.maxHata);
                    assert !u.sigar(u.minHata - 0.001) && !u.sigar(u.maxHata + 0.001);
                }
                sayi++;
            }
        }
        HucreNisan h = new HucreNisan();
        HucreNisan.Nokta n = h.nokta(0, 1600, 0, 0, true);
        assert h.nokta(10, 1600, 0, 0, true) == n;
        assert h.nokta(21, 1600, 0, 0, true) != n;
        HucreNisan.Nokta b = h.nokta(21, 1600, 1, 0, true);
        double eski = PcKontrol.nisanTolerans;
        PcKontrol.nisanTolerans = eski + 1;
        assert h.nokta(21, 1600, 1, 0, true) != b;
        PcKontrol.nisanTolerans = eski;
        System.out.println("Geometri ve ayna testi: " + sayi + " konum cifti");
    }

    private static void nisan() {
        HucreNisan.Nokta n = nokta(1350, 0, true);
        NisanKontrol k = new NisanKontrol();
        double yok = Double.NaN;
        assert k.guncelle(n, 9, yok, false, 0, 0, .02, 1) > 0 && !k.hazir;
        assert k.guncelle(n, -9, yok, false, 0, 0, .02, 1) < 0 && !k.hazir;
        assert k.guncelle(n, 4, yok, false, 0, 0, .02, 1) == 0 && k.hazir;
        assert k.guncelle(n, 4, 2, false, 0, 0, .02, 1) == 0 && !k.hazir;
        assert k.guncelle(n, 4, 2, true, 0, 0, .02, 1) == 0 && k.hazir;
        assert k.guncelle(n, 0, 4, false, 0, 0, .02, 1) > 0 && !k.hazir;
        assert k.guncelle(n, 7, -2, true, 0, 0, .02, 1) == 0 && !k.hazir;
        assert k.guncelle(n, 0, yok, false, 80, 0, .02, 1) == 0 && !k.hazir;
        assert k.guncelle(n, 0, yok, false, 0, 12, .02, 1) <= 0 && !k.hazir;
        assert k.guncelle(n, yok, yok, false, 0, 0, .02, 1) == 0 && !k.hazir;
        assert k.guncelle(nokta(1145, 45, true), 0, yok, false, 0, 0, .02, 1) == 0 && !k.hazir;
    }

    private static void seri() {
        assert !Atici.beslemeIzni(false, false, true, false);
        boolean besle = Atici.beslemeIzni(false, true, true, false);
        assert besle;
        Atici.RpmCukuru sayac = new Atici.RpmCukuru();
        int sayi = 0;
        for (int top = 0; top < 4; top++) {
            for (int rpm : new int[]{2900, 2830, 2840, 2864, 2865}) {
                besle = Atici.beslemeIzni(besle, rpm >= 2850, true, false);
                assert besle;
                boolean sayildi = sayac.guncelle(rpm, 2900);
                assert sayildi == (rpm == 2865);
                if (sayildi) sayi++;
            }
        }
        assert sayi == 4;
        assert !Atici.beslemeIzni(besle, true, true, true);
        assert !Atici.beslemeIzni(besle, true, false, false);
    }

    public static void main(String[] args) {
        if (!AtisTest.class.desiredAssertionStatus()) throw new IllegalStateException("java -ea");
        geometri();
        nisan();
        seri();
        System.out.println("Nisan, kamera, hareket ve kesintisiz dort top: OK");
    }
}
