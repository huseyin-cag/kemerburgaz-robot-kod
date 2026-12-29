package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.io.FileWriter;

/**
 * ŞASE PID'İNİ OTOMATİK AYARLA (robot kendi dener; internet / bilgisayar gerekmez).
 *
 * Robot yerinde döner ve ileri-geri gider; HedefSurucu'yu (otonomun kullandığı) aday katsayılarla
 * çalıştırıp süreyi, aşmayı ve son hatayı ölçer. OtoArama en düşük maliyeti veren katsayıları arar.
 *   DÖNÜŞ  (aciKp, aciKd, aciKi): her denemede +90, -90, +20, -20 derece
 *   MESAFE (odoKp, odoKd, odoFren): her denemede 100 cm ileri + 100 cm geri (başlangıca döner),
 *                                   sonra 20 cm ileri + 20 cm geri. Robot başlangıcın gerisine gitmez.
 * INIT'te gamepad1 ile seç: X = dönüş aç/kapa, Y = mesafe aç/kapa (ikisi de açık başlar).
 *
 * ALAN: robotun ÖNÜNDE en az 1.5 m, ARKASINDA 50 cm, yanlarında 30 cm boşluk olmalı. Robot her
 * denemeden önce başladığı yere döner. İzin verilen alanın dışına çıkarsa (ileri 1.3 m, geri 35 cm,
 * yana 30 cm) ya da STOP'a basılırsa durur ve eski ayarlar geri yüklenir.
 * Sonunda eski ve yeni ayarlar sırayla 2'şer kez daha denenir; yeni belirgin iyiyse PcKontrol'e
 * yazılır ve kaydedilir (PC sayfasında görünür). Süre: ikisi birlikte ~6-8 dakika.
 * Ayrıntılı günlük: /sdcard/FIRST/oto_ayar_sase.txt
 */
@TeleOp(name = "Oto Ayar - Sase PID", group = "Ayar")
public class OtoAyarSase extends LinearOpMode {

    private static final int DENEME_HAKKI = 14;
    /** Güvenli alan, başlangıç yönüne göre (mm): ileri en çok, geri en çok, yana en çok. */
    private static final double GUVENLI_ILERI_MM = 1300, GUVENLI_GERI_MM = 350, GUVENLI_YAN_MM = 300;
    /** Bir hareket bu süreyi aşarsa (HedefSurucu'nun kendi 8 sn sınırı da var) ceza alır. */
    private static final double HAREKET_SINIRI_SN = 8.5;

    private Sase sase;
    private final HedefSurucu surucu = new HedefSurucu();
    private final ElapsedTime dongu = new ElapsedTime();
    private final ElapsedTime ekranSayac = new ElapsedTime();
    private double evX, evY, evAci;
    private String asama = "";
    private String sonHareket = "";
    private OtoArama arama;
    private final StringBuilder rapor = new StringBuilder();
    private boolean guvenlikDurdu;
    /** Başlangıçtaki (sağlam bilinen) ayarlar: eve dönüşte bunlar kullanılır. */
    private double[] guvenliAyar;

    @Override
    public void runOpMode() {
        sase = new Sase(hardwareMap);
        sase.sifirlaVeKalibreEt();
        boolean donusSecili = true, mesafeSecili = true, oncekiX = false, oncekiY = false;
        while (opModeInInit()) {
            sase.guncelle();
            if (gamepad1.x && !oncekiX) donusSecili = !donusSecili;
            if (gamepad1.y && !oncekiY) mesafeSecili = !mesafeSecili;
            oncekiX = gamepad1.x;
            oncekiY = gamepad1.y;
            ekran(String.format("INIT: Robotun ONUNDE 1.5 m, ARKASINDA 50 cm, yanlarinda 30 cm bos alan olmali.\n"
                    + "  X: DONUS ayari  [%s]   (aciKp %.4f  aciKd %.4f  aciKi %.4f)\n"
                    + "  Y: MESAFE ayari [%s]   (odoKp %.5f  odoKd %.5f  odoFren %.0f)\n"
                    + "START: robot kendi kendine donup gidecek. STOP: eski ayarlar kalir.",
                    donusSecili ? "ACIK" : "kapali", PcKontrol.aciKp, PcKontrol.aciKd, PcKontrol.aciKi,
                    mesafeSecili ? "ACIK" : "kapali", PcKontrol.odoKp, PcKontrol.odoKd, PcKontrol.odoFren), true);
            sleep(50);
        }
        if (isStopRequested()) return;
        sase.guncelle();
        if (!pozGecerli()) {
            sase.dur();
            ekran("Pinpoint hazir degil. Ayar baslatilmadi.", true);
            return;
        }
        evX = sase.getX();
        evY = sase.getY();
        evAci = sase.aciDerece();

        // Eski değerler: durdurulursa / iyileşme yoksa bunlar geri yüklenir.
        final double eKp = PcKontrol.aciKp, eKd = PcKontrol.aciKd, eKi = PcKontrol.aciKi;
        final double mKp = PcKontrol.odoKp, mKd = PcKontrol.odoKd, mFren = PcKontrol.odoFren;
        guvenliAyar = new double[]{eKp, eKd, eKi, mKp, mKd, mFren};
        boolean bitti = false;
        try {
            if (donusSecili) {
                if (!donusAyarla(eKp, eKd, eKi)) return;
            }
            if (mesafeSecili) {
                if (!mesafeAyarla(mKp, mKd, mFren)) return;
            }
            if (!opModeIsActive() || !guvenli()) return;
            PcKontrol.ayarlariKaydet();
            bitti = true;
            gunlukYaz();
            asama = "BITTI";
            surucu.iptal(sase, "bitti");
            sase.dur();
            while (opModeIsActive()) {
                sase.guncelle();
                ekran("", false);
                sleep(100);
            }
        } finally {
            if (!bitti) {
                // Yarıda kaldı: hiçbir ayar değişmesin.
                PcKontrol.aciKp = eKp;
                PcKontrol.aciKd = eKd;
                PcKontrol.aciKi = eKi;
                PcKontrol.odoKp = mKp;
                PcKontrol.odoKd = mKd;
                PcKontrol.odoFren = mFren;
                if (guvenlikDurdu) gunlukYaz();
            }
            surucu.iptal(sase, "durdu");
            sase.dur();
        }
    }

    // ---------------- Dönüş ----------------

    private boolean donusAyarla(double kp, double kd, double ki) {
        asama = "DONUS ayari (aciKp, aciKd, aciKi)";
        OtoArama.Deneme d = new OtoArama.Deneme() {
            @Override
            public double maliyet(double[] k) {
                PcKontrol.aciKp = k[0];
                PcKontrol.aciKd = k[1];
                PcKontrol.aciKi = k[2];
                double[] acilar = {90, -90, 20, -20};
                double m = 0;
                for (double a : acilar) {
                    double h = donusDene(a);
                    if (Double.isNaN(h)) return Double.NaN;
                    m += h;
                }
                return m / acilar.length;
            }
        };
        arama = new OtoArama(new String[]{"aciKp", "aciKd", "aciKi"},
                new double[]{kp, Math.max(kd, 0.0002), Math.max(ki, 0.0005)},
                new double[]{0.001, 0.0002, 0.0005}, new double[]{0.03, 0.01, 0.03},
                new double[]{1.6, 1.8, 2.0}, DENEME_HAKKI);
        arama.calistir(d);
        if (arama.durduruldu) return false;
        double[] eski = {kp, kd, ki};
        asama = "DONUS: son karsilastirma (eski / yeni)";
        double[] s = OtoArama.karsilastir(d, eski, arama.enIyi, 2);
        if (Double.isNaN(s[0])) return false;
        boolean kabul = s[1] < s[0] * OtoArama.KAZANMA_PAYI;
        double[] secilen = kabul ? arama.enIyi : new double[]{kp, kd, ki};
        PcKontrol.aciKp = secilen[0];
        PcKontrol.aciKd = secilen[1];
        PcKontrol.aciKi = secilen[2];
        rapor.append(String.format("DONUS: eski %.3f, yeni %.3f -> %s\n  eski aciKp %.4f aciKd %.4f aciKi %.4f\n  yeni %s\n",
                s[0], s[1], kabul ? "YENI KAYDEDILDI" : "ESKI KALDI", kp, kd, ki, arama.metin(arama.enIyi)));
        rapor.append(arama.gunluk());
        return true;
    }

    /**
     * Yerinde derece kadar dön. Maliyet = süre (sn) + 0.15 x aşma (derece) + 0.5 x son hata (derece).
     */
    private double donusDene(double derece) {
        if (!eveDon()) return Double.NaN;
        sase.guncelle();
        double bas = sase.aciDerece();
        double isaret = Math.signum(derece);
        surucu.don(sase, derece);
        double asma = 0;
        ElapsedTime t = new ElapsedTime();
        dongu.reset();
        while (opModeIsActive() && surucu.aktif() && t.seconds() < HAREKET_SINIRI_SN) {
            double dt = dt();
            sase.guncelle();
            if (!guvenli()) return Double.NaN;
            surucu.guncelle(sase, dt);
            double donulen = aciFarki(sase.aciDerece(), bas);
            asma = Math.max(asma, (donulen - derece) * isaret);
            sonHareket = String.format("%+.0f derece donus: %.1f sn, donulen %+.1f", derece, t.seconds(), donulen);
            ekran("", false);
        }
        if (!opModeIsActive()) return Double.NaN;
        double sure = t.seconds();
        boolean zamanAsimi = surucu.aktif() || surucu.zamanAsimi() || sure >= HAREKET_SINIRI_SN;
        surucu.iptal(sase, "deneme bitti");
        sase.guncelle();
        double sonHata = Math.abs(aciFarki(sase.aciDerece(), bas) - derece);
        return sure + (zamanAsimi ? 3 : 0) + 0.15 * Math.max(0, asma) + 0.5 * sonHata;
    }

    // ---------------- Mesafe ----------------

    private boolean mesafeAyarla(double kp, double kd, double fren) {
        asama = "MESAFE ayari (odoKp, odoKd, odoFren)";
        OtoArama.Deneme d = new OtoArama.Deneme() {
            @Override
            public double maliyet(double[] k) {
                PcKontrol.odoKp = k[0];
                PcKontrol.odoKd = k[1];
                PcKontrol.odoFren = k[2];
                // Geri hareketler ileri gidilen yerden başlar (eve dönülmez): robot başlangıcın
                // gerisine geçmez, arkada 50 cm yeter.
                double[][] hareket = {{100, 1}, {100, -1}, {20, 1}, {20, -1}};
                double m = 0;
                for (double[] h : hareket) {
                    double c = mesafeDene(h[0], h[1] > 0, h[1] > 0);
                    if (Double.isNaN(c)) return Double.NaN;
                    m += c;
                }
                return m / hareket.length;
            }
        };
        double[] bas = {kp, Math.max(kd, 0.0001), Math.max(fren, 50)};
        arama = new OtoArama(new String[]{"odoKp", "odoKd", "odoFren"}, bas,
                new double[]{0.0002, 0.0001, 50}, new double[]{0.006, 0.004, 3000},
                new double[]{1.6, 1.8, 1.8}, DENEME_HAKKI);
        arama.calistir(d);
        if (arama.durduruldu) return false;
        asama = "MESAFE: son karsilastirma (eski / yeni)";
        double[] s = OtoArama.karsilastir(d, new double[]{kp, kd, fren}, arama.enIyi, 2);
        if (Double.isNaN(s[0])) return false;
        boolean kabul = s[1] < s[0] * OtoArama.KAZANMA_PAYI;
        double[] secilen = kabul ? arama.enIyi : new double[]{kp, kd, fren};
        PcKontrol.odoKp = secilen[0];
        PcKontrol.odoKd = secilen[1];
        PcKontrol.odoFren = secilen[2];
        rapor.append(String.format("MESAFE: eski %.3f, yeni %.3f -> %s\n  eski odoKp %.5f odoKd %.5f odoFren %.0f\n  yeni %s\n",
                s[0], s[1], kabul ? "YENI KAYDEDILDI" : "ESKI KALDI", kp, kd, fren, arama.metin(arama.enIyi)));
        rapor.append(arama.gunluk());
        return true;
    }

    /**
     * cm kadar ileri / geri git. Maliyet = süre (sn) + 0.01 x aşma (mm) + 0.02 x son hata (mm)
     *                                     + 0.003 x en büyük yana sapma (mm).
     */
    private double mesafeDene(double cm, boolean ileri, boolean onceEveDon) {
        if (onceEveDon && !eveDon()) return Double.NaN;
        sase.guncelle();
        double bx = sase.getX(), by = sase.getY(), h = sase.aciRad();
        double yon = ileri ? 1 : -1;
        double tx = Math.cos(h) * yon, ty = Math.sin(h) * yon;   // gidiş yönü
        double mm = cm * 10;
        surucu.git(sase, cm, ileri ? "ileri" : "geri");
        double asma = 0, sapma = 0;
        ElapsedTime t = new ElapsedTime();
        dongu.reset();
        while (opModeIsActive() && surucu.aktif() && t.seconds() < HAREKET_SINIRI_SN) {
            double dt = dt();
            sase.guncelle();
            if (!guvenli()) return Double.NaN;
            surucu.guncelle(sase, dt);
            double dx = sase.getX() - bx, dy = sase.getY() - by;
            double ilerleme = dx * tx + dy * ty;
            asma = Math.max(asma, ilerleme - mm);
            sapma = Math.max(sapma, Math.abs(-dx * ty + dy * tx));
            sonHareket = String.format("%.0f cm %s: %.1f sn, gidilen %.0f mm", cm, ileri ? "ileri" : "geri", t.seconds(), ilerleme);
            ekran("", false);
        }
        if (!opModeIsActive()) return Double.NaN;
        double sure = t.seconds();
        boolean zamanAsimi = surucu.aktif() || surucu.zamanAsimi() || sure >= HAREKET_SINIRI_SN;
        surucu.iptal(sase, "deneme bitti");
        sase.guncelle();
        double dx = sase.getX() - bx, dy = sase.getY() - by;
        double sonHata = Math.abs(dx * tx + dy * ty - mm);
        return sure + (zamanAsimi ? 3 : 0) + 0.01 * Math.max(0, asma) + 0.02 * sonHata + 0.003 * sapma;
    }

    // ---------------- Ortak ----------------

    /**
     * Denemeden önce robot başlangıç yerine / açısına (40 mm, 3 derece içine) geri götürülür.
     * Bunu o anki aday değil, sağlam bilinen ayarlar yapar (aday kötüyse robot kaçmasın).
     */
    private boolean eveDon() {
        sase.guncelle();
        if (!opModeIsActive() || !guvenli()) return false;
        if (Math.hypot(sase.getX() - evX, sase.getY() - evY) < 40
                && Math.abs(aciFarki(sase.aciDerece(), evAci)) < 3) {
            return opModeIsActive();
        }
        double[] aday = {PcKontrol.aciKp, PcKontrol.aciKd, PcKontrol.aciKi,
                PcKontrol.odoKp, PcKontrol.odoKd, PcKontrol.odoFren};
        PcKontrol.aciKp = guvenliAyar[0];
        PcKontrol.aciKd = guvenliAyar[1];
        PcKontrol.aciKi = guvenliAyar[2];
        PcKontrol.odoKp = guvenliAyar[3];
        PcKontrol.odoKd = guvenliAyar[4];
        PcKontrol.odoFren = guvenliAyar[5];
        surucu.noktayaGit(sase, evX, evY, evAci);
        ElapsedTime t = new ElapsedTime();
        dongu.reset();
        while (opModeIsActive() && surucu.aktif() && t.seconds() < 8) {
            double dt = dt();
            sase.guncelle();
            if (!guvenli()) return false;
            surucu.guncelle(sase, dt);
            sonHareket = "Baslangic yerine donuluyor";
            ekran("", false);
        }
        if (surucu.aktif() || surucu.zamanAsimi()) {
            surucu.iptal(sase, "eve donus tamamlanamadi");
            return false;
        }
        PcKontrol.aciKp = aday[0];
        PcKontrol.aciKd = aday[1];
        PcKontrol.aciKi = aday[2];
        PcKontrol.odoKp = aday[3];
        PcKontrol.odoKd = aday[4];
        PcKontrol.odoFren = aday[5];
        // Hub hız kontrolü yerleşsin
        ElapsedTime bekle = new ElapsedTime();
        while (opModeIsActive() && bekle.seconds() < 0.25) {
            sase.guncelle();
            if (!guvenli()) return false;
        }
        return opModeIsActive() && Math.hypot(sase.getX() - evX, sase.getY() - evY) < 40
                && Math.abs(aciFarki(sase.aciDerece(), evAci)) < 3;
    }

    private boolean pozGecerli() {
        return sase.pinpointHazir() && Double.isFinite(sase.getX()) && Double.isFinite(sase.getY())
                && Double.isFinite(sase.aciDerece());
    }

    private boolean guvenli() {
        // Başlangıç yönüne göre ileri / yan konum
        double h = Math.toRadians(evAci);
        double dx = sase.getX() - evX, dy = sase.getY() - evY;
        double ileri = dx * Math.cos(h) + dy * Math.sin(h);
        double yan = -dx * Math.sin(h) + dy * Math.cos(h);
        String neden = null;
        if (!pozGecerli()) neden = "Pinpoint konumu gecersiz";
        else if (ileri > GUVENLI_ILERI_MM) neden = String.format("%.0f mm ileri gitti", ileri);
        else if (ileri < -GUVENLI_GERI_MM) neden = String.format("baslangicin %.0f mm gerisine gecti", -ileri);
        else if (Math.abs(yan) > GUVENLI_YAN_MM) neden = String.format("yana %.0f mm kaydi", Math.abs(yan));
        if (neden != null) {
            guvenlikDurdu = true;
            surucu.iptal(sase, "guvenlik");
            sase.dur();
            rapor.append("GUVENLIK: robot " + neden + ", ayar durduruldu; eski ayarlar geri yuklendi.\n");
            asama = "DURDU (guvenlik)";
            ekran("", true);
            requestOpModeStop();
            return false;
        }
        return true;
    }

    private double dt() {
        double dt = Math.max(0.001, Math.min(dongu.seconds(), 0.1));
        dongu.reset();
        return dt;
    }

    private static double aciFarki(double a, double b) {
        double d = a - b;
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }

    private void ekran(String ek, boolean hemen) {
        if (!hemen && ekranSayac.seconds() < 0.15) return;
        ekranSayac.reset();
        StringBuilder sb = new StringBuilder();
        sb.append("OTO AYAR - SASE   ").append(asama).append('\n');
        if (ek.length() > 0) sb.append(ek).append('\n');
        if (isStarted()) {
            sb.append(String.format("Konum: X %.0f  Y %.0f  aci %.1f   (baslangica %.0f mm)\n",
                    sase.getX(), sase.getY(), sase.aciDerece(), Math.hypot(sase.getX() - evX, sase.getY() - evY)));
            sb.append(sonHareket).append('\n');
        }
        if (arama != null) {
            sb.append(String.format("Deneme %d / %d   en iyi: %s  (maliyet %.3f)\n",
                    arama.denemeSayisi, arama.denemeHakki, arama.metin(arama.enIyi), arama.enIyiMaliyet));
            sb.append(arama.sonSatirlar(5));
        }
        if (rapor.length() > 0) {
            String[] satir = rapor.toString().split("\n");
            for (String s : satir) {
                if (s.startsWith("DONUS") || s.startsWith("MESAFE") || s.startsWith("  ") || s.startsWith("GUVENLIK")) {
                    sb.append(s).append('\n');
                }
            }
        }
        sb.append("STOP: yarim kalirsa eski ayarlar geri yuklenir.");
        String m = sb.toString();
        telemetry.addLine(m);
        telemetry.update();
        PcKontrol.durumYaz(m);
    }

    private void gunlukYaz() {
        try {
            FileWriter w = new FileWriter("/sdcard/FIRST/oto_ayar_sase.txt", true);
            w.write("==== " + new java.util.Date() + "\n");
            w.write(rapor.toString());
            w.write('\n');
            w.close();
        } catch (Exception e) {
            rapor.append("Gunluk yazilamadi: ").append(e.getMessage()).append('\n');
        }
    }
}
