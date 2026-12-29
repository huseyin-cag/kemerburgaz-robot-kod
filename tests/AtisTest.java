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
        int sayi = 0, kurtarilan = 0;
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
                if (!u.aralikVar()) {
                    for (boolean ust : new boolean[]{false, true}) {
                        for (boolean flower : new boolean[]{false, true}) {
                            double hx = ust ? Saha.BLUE_HEDEF_X : Saha.RED_HEDEF_X;
                            double x = hx + m * Math.sin(Math.toRadians(a));
                            double y = (ust ? 1 : -1) * (Saha.HUCRE_GIRIS_Y + m * Math.cos(Math.toRadians(a)));
                            double[] ic = Saha.icAtisNoktasi(x, y, hx, 0, ust, flower);
                            assert ic != null : m + " / " + a + " flower " + flower;
                            assert Math.hypot(x - ic[0], y - ic[1]) <= 350;
                            assert Saha.atisBolgesinde(ic[0], ic[1], hx, 0, ust);
                            HucreNisan.Nokta hedef = HucreNisan.hesapla(ic[0], ic[1], hx, 0, ust);
                            assert hedef.sigar(1.5) && hedef.sigar(-1.5);
                            // Gevşek varış sınırının içindeki örnekler de geçerli kalmalı.
                            for (int q = 0; q < 8; q++) {
                                double ax = ic[0] + 50 * Math.cos(q * Math.PI / 4);
                                double ay = ic[1] + 50 * Math.sin(q * Math.PI / 4);
                                assert Saha.atisBolgesinde(ax, ay, hx, 0, ust);
                                assert HucreNisan.hesapla(ax, ay, hx, 0, ust).aralikVar();
                            }
                            kurtarilan++;
                        }
                    }
                }
                sayi++;
            }
        }
        assert Saha.icAtisNoktasi(0, 0, 0, 0, true, false) == null;
        assert Saha.icAtisNoktasi(0, 400, 0, 0, true, false) == null;
        assert kurtarilan > 0;
        System.out.println("Ic nokta secimi: " + kurtarilan);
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
        assert k.guncelle(n, 9, yok, false, 0, 0, 0, false, 0, .02, 1) > 0 && !k.hazir;
        assert k.guncelle(n, -9, yok, false, 0, 0, 0, false, 0, .02, 1) < 0 && !k.hazir;
        assert k.guncelle(n, 4, yok, false, 0, 0, 0, false, 0, .02, 1) == 0 && k.hazir;
        assert k.guncelle(n, 4, 2, false, 0, 0, 0, false, 0, .02, 1) == 0 && !k.hazir;
        assert k.guncelle(n, 4, 2, true, 0, 0, 0, false, 0, .02, 1) == 0 && k.hazir;
        assert k.guncelle(n, 0, 4, false, 0, 0, 0, false, 0, .02, 1) > 0 && !k.hazir;
        assert k.guncelle(n, 7, -2, true, 0, 0, 0, false, 0, .02, 1) == 0 && !k.hazir;
        assert k.guncelle(n, 0, yok, false, 0, 80, 0, false, 0, .02, 1) == 0 && !k.hazir;
        assert k.guncelle(n, 0, yok, false, 0, 0, 0, false, 12, .02, 1) <= 0 && !k.hazir;
        assert k.guncelle(n, yok, yok, false, 0, 0, 0, false, 0, .02, 1) == 0 && !k.hazir;
        assert k.guncelle(nokta(1145, 45, true), 0, yok, false, 0, 0, 0, false, 0, .02, 1) == 0 && !k.hazir;
    }

    private static void hareket() {
        HucreNisan.Nokta n = nokta(1350, 0, true);
        NisanKontrol k = new NisanKontrol();
        double yok = Double.NaN, yon = -Math.PI / 2;
        // Önceki örnek olmadan hareketli beslemeye izin verme.
        k.guncelle(n, 0, yok, false, yon, 200, 0, true, 0, .02, 1);
        assert !k.hazir;
        // +X bu açıdan sola sürükler. Biraz sağa dönülmeli.
        double w = k.guncelle(n, 0, yok, false, yon, 200, 0, true, 0, .02, 1);
        assert w < 0 && !k.hazir;
        double merkez = (k.min + k.max) / 2;
        assert merkez > 0;
        k.guncelle(n, merkez, yok, false, yon, 200, 0, true, 0, .02, 1);
        assert k.hazir && k.hareketli;
        k.cikisBolgesi(0, Saha.HUCRE_GIRIS_Y + 1350, 200, 0, 0, 0, true);
        assert k.hazir;
        k.cikisBolgesi(0, Saha.HUCRE_GIRIS_Y + 1545, 0, 200, 0, 0, true);
        assert !k.hazir;
        k.guncelle(n, merkez, 0, false, yon, 200, 0, true, 0, .02, 1);
        assert !k.hazir;
        k.guncelle(n, merkez, yok, false, yon, 200, 0, false, 0, .02, 1);
        assert !k.hazir;
        for (int i = 0; i < 2; i++) {
            k.guncelle(n, 0, yok, false, yon, 0, 301, true, 0, .02, 1);
            assert !k.hazir;
        }
        k.guncelle(n, 0, yok, false, yon, 0, -100, true, 0, .02, 1);
        assert !k.hazir;
        k.guncelle(n, 0, yok, false, yon, 0, -100, true, 0, .02, 1);
        assert k.hazir;
        k.guncelle(n, 0, yok, false, yon, 0, -100, true, 11, .02, 1);
        assert !k.hazir;
        assert Atici.hareketRpmUygun(2830, 2900) && !Atici.hareketRpmUygun(2800, 2900);
        assert !Atici.hareketRpmUygun(0, 0);
        HucreNisan.Nokta alt = nokta(1350, 0, false);
        k.sifirla();
        for (int i = 0; i < 2; i++)
            k.guncelle(alt, -merkez, yok, false, -yon, 200, 0, true, 0, .02, 1);
        assert k.hazir && k.max < 0;
    }

    private static void kesintisizVeMotor() {
        for (int i = 0; i < 200; i++) assert Atici.beslemeIzni(true, false, true, false);
        assert OtoAyarShooter.DUSUS_RPM == 70;
        Atici.Volan v = new Atici.Volan("test", "test", null, false);
        assert v.pidf(2900, .02, 12, PcKontrol.kF) == 1;
        assert v.pidf(2900, .02, 11, PcKontrol.kF) == 1;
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

    private static void kontrol() {
        double x = 0, y = Saha.HUCRE_GIRIS_Y + 1145;
        HucreNisan.Nokta n = HucreNisan.hesapla(x, y, 0, 0, true);
        assert Saha.yerindenAtis(x, y, 0, 0, true, false, n);
        assert !Saha.yerindenAtis(x, y - 5, 0, 0, true, false, n);
        assert !Saha.yerindenAtis(x, y + 80, 0, 0, true, true, n);
        double[] yeni = Saha.icAtisNoktasi(x, y, 0, 0, true, false, true);
        assert yeni != null && Math.hypot(yeni[0]-x, yeni[1]-y) >= 80;
        NisanKontrol k = new NisanKontrol();
        RobotCekirdek.Girdi g = new RobotCekirdek.Girdi();
        g.llHazir = true;
        g.llHata = 1;
        for (int i=0; i<27; i++) {
            k.izle(n, 10, g, x, y, Math.toRadians(-100), -Math.PI/2, 0, 0, true, 0, .02, 1);
            assert !k.hazir;
        }
        assert k.yenidenDene();
        g.llPoz = new double[]{x, y, -91};
        for (int i=0; i<3; i++) {
            k.izle(n, 10, g, x, y, Math.toRadians(-100), -Math.PI/2, 0, 0, true, 0, .02, 1);
            assert k.hazir == (i == 2);
        }
        g.llHata = Double.NaN;
        g.llPoz = null;
        k.izle(n, 10, g, x, y, Math.toRadians(-100), -Math.PI/2, 0, 0, true, 0, .02, 1);
        assert !k.hazir;
        double eski = PcKontrol.odoFren;
        HedefSurucu tele = new HedefSurucu(), oto = new HedefSurucu(true);
        for (double fren : new double[]{300, 900}) {
            PcKontrol.odoFren = fren;
            double beklenen = Math.sqrt(2 * fren * 300) / HedefSurucu.GUC_BASINA_HIZ_MM_SN;
            assert tele.yavaslamaSiniri(1, 310, 20) == beklenen;
            assert oto.yavaslamaSiniri(1, 310, 20) == beklenen;
        }
        PcKontrol.odoFren = eski;
    }

    private static int rampaMs(double akim, int hareketMs) {
        double[] guc = new double[4], hedef = {1, 1, 1, 1};
        int ms = 0;
        while (guc[0] < .999999 && ms < 2000) {
            boolean akici = Sase.akiciSurus(guc, hedef, akim, ms >= hareketMs ? 300 : 0);
            Sase.tekerGucunuSinirla(guc, hedef, .02, 2.5, akici);
            ms += 20;
        }
        return ms;
    }

    private static void rampa() {
        double[] g = {.5,.5,.5,.5}, h = {1,1,1,1};
        assert !Sase.akiciSurus(g, h, 9, 0);
        assert !Sase.akiciSurus(g, h, 0, 400);
        assert !Sase.akiciSurus(g, h, 14, 400);
        assert !Sase.akiciSurus(g, h, Double.NaN, 400);
        assert Sase.akiciSurus(g, h, 9, 400);
        h[0] = -1;
        assert !Sase.akiciSurus(g, h, 9, 400);
        Sase.tekerGucunuSinirla(g, h, .02, 2.5, false);
        assert g[0] < 0 && g[0] >= -.05;
        assert !Sase.akiciSurus(new double[]{.149, .15, .15, .15}, new double[]{1,1,1,1}, 9, 400);
        assert Sase.akiciSurus(new double[]{.15, .15, .15, .15}, new double[]{1,1,1,1}, 9, 400);
        assert rampaMs(17, 100) == 680 && rampaMs(Double.NaN, 100) == 680;
        assert rampaMs(9, 200) == 480;
        assert rampaMs(9, 100) == 440;
    }

    public static void main(String[] args) {
        if (!AtisTest.class.desiredAssertionStatus()) throw new IllegalStateException("java -ea");
        rampa();
        kontrol();
        geometri();
        nisan();
        seri();
        hareket();
        kesintisizVeMotor();
        System.out.println("Nisan, kamera, hareket ve kesintisiz dort top: OK");
    }
}
