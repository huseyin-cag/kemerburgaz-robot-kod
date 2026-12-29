package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;

/**
 * SHOOTER PIDF'İNİ OTOMATİK AYARLA (robot kendi dener; internet / bilgisayar gerekmez).
 *
 * Shooter'a top KOYMA. Feeder ve intake çalışmaz, şase hareket etmez. Süre ~2-3 dakika.
 *   1) kF ölçümü: shooter sabit güçlerde (hedef RPM'in %85 / %100 / %115'i civarı) döndürülür,
 *      oturduğu hız okunur, güç-hız doğrusu çizilip hedef RPM için kF hesaplanır.
 *   2) kP / kI araması: her denemede volan hedefte tutulur (dalgalanma ölçülür), sonra motor
 *      kısa süre frenlenip hız ~70 RPM düşürülür (top atışının etkisi gibi) ve hedefe dönüş süresi,
 *      aşma ölçülür. OtoArama en düşük maliyeti veren kP / kI'yı arar.
 *   3) Son karşılaştırma: eski ve yeni ayarlar sırayla 2'şer kez daha denenir. Yeni ayar belirgin
 *      şekilde iyiyse PcKontrol'e yazılır ve kaydedilir (PC sayfasında da görünür); değilse eski
 *      ayarlar kalır. STOP'a basılırsa hiçbir şey değişmez.
 * Ayrıntılı günlük: /sdcard/FIRST/oto_ayar_shooter.txt
 *
 * Kontrol yasası Atici.Volan.pidf ile aynıdır (12 V normalizasyon, I bölgesi, 0..1 güç).
 */
@TeleOp(name = "Oto Ayar - Shooter PID", group = "Ayar")
public class OtoAyarShooter extends LinearOpMode {

    /** Atış etkisi için fren öncesi ölçümden hedeflenen düşüş. */
    static final double DUSUS_RPM = 70;
    private static final double BASARISIZ = 1000;
    /** Toparlanma bandında kesintisiz kalınması gereken süre. */
    private static final double TOPARLANMA_SURESI_TUT = 0.2;
    private static final double TOPARLANMA_EN_FAZLA = 3.0;
    private static final int DENEME_HAKKI = 18;

    /** Bir shooter motoru: ölçüm + Atici ile aynı PIDF. */
    private class Volan {
        final String ad;
        final DcMotorEx motor;
        final boolean enkoderTers;
        double rpm, integral, oncekiRpm, kF;

        Volan(String ad, String cfg, boolean ters, com.qualcomm.robotcore.hardware.DcMotorSimple.Direction yon, double kF) {
            this.ad = ad;
            motor = hardwareMap.get(DcMotorEx.class, cfg);
            motor.setDirection(yon);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setPower(0);
            enkoderTers = ters;
            this.kF = kF;
        }

        void olc() {
            double ham = motor.getVelocity() / Atici.SHOOTER_TIK_PER_TUR * 60.0;
            if (enkoderTers) ham = -ham;
            rpm += (ham - rpm) * 0.5;
        }

        /** Atici.Volan.pidf ile aynı; kazançlar parametreden. */
        double pidf(double hedef, double dt, double kP, double kI, double kD) {
            double hata = hedef - rpm;
            if (Math.abs(hata) < Atici.I_BOLGE_RPM) integral += hata * dt;
            else integral = 0;
            if (kI > 0) {
                double sinir = 0.1 / kI;
                integral = Math.max(-sinir, Math.min(sinir, integral));
            }
            double turev = oncekiRpm == 0 ? 0 : -(rpm - oncekiRpm) / dt;
            oncekiRpm = rpm;
            double g = (kF * hedef + kP * hata + kI * integral + kD * turev) * Atici.NOMINAL_VOLT / volt;
            return Math.max(0, Math.min(1, g));
        }

        void sifirla() {
            integral = 0;
            oncekiRpm = 0;
        }
    }

    private final List<Volan> volanlar = new ArrayList<Volan>();
    private VoltageSensor aku;
    private double volt = 12;
    private final ElapsedTime voltSayac = new ElapsedTime();
    private final ElapsedTime dongu = new ElapsedTime();
    private final ElapsedTime ekranSayac = new ElapsedTime();
    private String asama = "";
    private OtoArama arama;
    private final StringBuilder darbeler = new StringBuilder();
    private final StringBuilder rapor = new StringBuilder();
    private double hedef;

    @Override
    public void runOpMode() {
        aku = hardwareMap.voltageSensor.iterator().next();
        volanlar.add(new Volan("1. shooter (port 1)", "shooter2", Atici.SHOOTER2_ENKODER_TERS, Atici.SHOOTER2_YON, PcKontrol.kF));
        if (!Atici.NEKTAR_SHOOTER_KAPALI) {
            volanlar.add(new Volan("2. shooter (port 0)", "shooter1", Atici.SHOOTER1_ENKODER_TERS, Atici.SHOOTER1_YON, PcKontrol.kF2));
        }
        hedef = Math.max(1500, Math.min(5000, PcKontrol.sabitNoktaRpm));

        while (opModeInInit()) {
            ekran("INIT: shooter'da TOP OLMASIN. START'a basinca ~2-3 dakika boyunca shooter "
                    + "kendi kendine hizlanip yavaslayacak (sase, feeder, intake calismaz).\n"
                    + String.format("Hedef RPM: %.0f (sabit atis noktasi RPM'i)\n", hedef)
                    + String.format("Simdiki ayar: kP %.5f  kI %.5f  kD %.5f  kF %.6f  kF2 %.6f",
                    PcKontrol.kP, PcKontrol.kI, PcKontrol.kD, PcKontrol.kF, PcKontrol.kF2), true);
            sleep(50);
        }
        if (isStopRequested()) return;

        final double eskiKP = PcKontrol.kP, eskiKI = PcKontrol.kI, eskiKD = PcKontrol.kD;
        final double[] eskiKF = new double[volanlar.size()];
        for (int i = 0; i < volanlar.size(); i++) eskiKF[i] = volanlar.get(i).kF;

        try {
            // ---------------- 1) kF ölçümü ----------------
            double[] yeniKF = new double[volanlar.size()];
            for (int i = 0; i < volanlar.size(); i++) {
                yeniKF[i] = kfOlc(volanlar.get(i), eskiKF[i]);
                if (Double.isNaN(yeniKF[i])) return;
            }
            for (int i = 0; i < volanlar.size(); i++) volanlar.get(i).kF = yeniKF[i];
            hepsiDur();
            bekleYavasla();

            // ---------------- 2) kP / kI araması ----------------
            OtoArama.Deneme deneme = new OtoArama.Deneme() {
                @Override
                public double maliyet(double[] k) {
                    return deneme(k[0], k[1], eskiKD);
                }
            };
            arama = new OtoArama(new String[]{"kP", "kI"},
                    new double[]{Math.max(eskiKP, 0.0005), Math.max(eskiKI, 0.0002)},
                    new double[]{0.0005, 0.0001}, new double[]{0.03, 0.03},
                    new double[]{2.0, 2.5}, DENEME_HAKKI);
            asama = "kP / kI aramasi";
            arama.calistir(deneme);
            if (arama.durduruldu) return;

            // ---------------- 3) Eski / yeni karşılaştırma ----------------
            asama = "Son karsilastirma (eski / yeni sirayla)";
            final double[] kfEski = eskiKF, kfYeni = yeniKF;
            OtoArama.Deneme tam = new OtoArama.Deneme() {
                @Override
                public double maliyet(double[] k) {
                    // k = {kP, kI, setNo}: setNo 0 = eski kF, 1 = yeni kF
                    double[] kf = k[2] < 0.5 ? kfEski : kfYeni;
                    for (int i = 0; i < volanlar.size(); i++) volanlar.get(i).kF = kf[i];
                    // Son karşılaştırmada eksik denemeyi ortalamaya katıp ayar kaydetme.
                    double puan = deneme(k[0], k[1], eskiKD);
                    return puan == BASARISIZ ? Double.NaN : puan;
                }
            };
            double[] sonuc = OtoArama.karsilastir(tam,
                    new double[]{eskiKP, eskiKI, 0}, new double[]{arama.enIyi[0], arama.enIyi[1], 1}, 2);
            hepsiDur();
            if (!opModeIsActive()) return;
            if (!Double.isFinite(sonuc[0]) || !Double.isFinite(sonuc[1])) {
                ekran("Karsilastirma tamamlanamadi, ayar kaydedilmedi.", true);
                return;
            }

            boolean kabul = sonuc[1] < sonuc[0] * OtoArama.KAZANMA_PAYI;
            rapor.append(String.format("Eski ayar ortalama maliyet %.3f, yeni %.3f -> %s\n",
                    sonuc[0], sonuc[1], kabul ? "YENI AYAR KAYDEDILDI" : "ESKI AYAR KALDI (yeni belirgin iyi degil)"));
            rapor.append(String.format("Eski: kP %.5f  kI %.5f  kF %s\n", eskiKP, eskiKI, kfMetni(eskiKF)));
            rapor.append(String.format("Yeni: kP %.5f  kI %.5f  kF %s\n", arama.enIyi[0], arama.enIyi[1], kfMetni(yeniKF)));
            if (kabul) {
                PcKontrol.kP = arama.enIyi[0];
                PcKontrol.kI = arama.enIyi[1];
                PcKontrol.kF = yeniKF[0];
                if (volanlar.size() > 1) PcKontrol.kF2 = yeniKF[1];
                PcKontrol.ayarlariKaydet();
            }
            gunlukYaz();
            asama = "BITTI";
            while (opModeIsActive()) {
                ekran("", false);
                sleep(100);
            }
        } finally {
            hepsiDur();
            for (Volan v : volanlar) v.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }

    private String kfMetni(double[] kf) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < kf.length; i++) sb.append(i == 0 ? "" : " / ").append(String.format("%.6f", kf[i]));
        return sb.toString();
    }

    // ---------------- kF ölçümü ----------------

    /** Açık çevrim (sabit, 12 V'a normalize güç) üç noktada oturan hızı ölçer; hedef için kF döndürür. */
    private double kfOlc(Volan v, double kfEski) {
        double[] u = new double[3], r = new double[3];
        double[] oran = {0.85, 1.0, 1.15};
        for (int k = 0; k < 3; k++) {
            u[k] = kfEski * hedef * oran[k];
            asama = String.format("kF olcumu (%s): sabit guc %.3f", v.ad, u[k]);
            double[] olcum = otur(v, u[k]);
            if (olcum == null) return Double.NaN;
            r[k] = olcum[0];
            u[k] = olcum[1];
            rapor.append(String.format("%s: guc %.3f -> %.0f RPM\n", v.ad, u[k], r[k]));
        }
        // u = a + b * rpm (en küçük kareler)
        double ou = (u[0] + u[1] + u[2]) / 3, or = (r[0] + r[1] + r[2]) / 3, sxy = 0, sxx = 0;
        for (int k = 0; k < 3; k++) {
            sxy += (r[k] - or) * (u[k] - ou);
            sxx += (r[k] - or) * (r[k] - or);
        }
        if (sxx < 1 || sxy <= 0 || r[1] < 300) {
            rapor.append(v.ad + ": hiz olculemedi (enkoder?), kF degismedi\n");
            return kfEski;
        }
        double b = sxy / sxx, a = ou - b * or;
        double kf = (a + b * hedef) / hedef;
        if (!(kf > kfEski * 0.6 && kf < kfEski * 1.6)) {
            rapor.append(String.format("%s: olculen kF %.6f supheli, eski %.6f kaldi\n", v.ad, kf, kfEski));
            return kfEski;
        }
        rapor.append(String.format("%s: kF %.6f -> %.6f\n", v.ad, kfEski, kf));
        return kf;
    }

    /** Sabit normalize güçte hız oturana kadar bekler (en az 1.5, en çok 6 sn); son 0.5 sn ortalaması. */
    private double[] otur(Volan v, double u) {
        ElapsedTime t = new ElapsedTime();
        List<double[]> gecmis = new ArrayList<double[]>();
        dongu.reset();
        while (opModeIsActive()) {
            olc();
            double guc = Math.max(0, Math.min(1, u * Atici.NOMINAL_VOLT / volt));
            v.motor.setPower(guc);
            double s = t.seconds();
            // 0..1 kırpmasından sonra motora gönderilen komutu 12 V'a çevir.
            gecmis.add(new double[]{s, v.rpm, guc * volt / Atici.NOMINAL_VOLT});
            if (s > 1.0 && v.rpm < 100 && u > 0.2) {
                rapor.append(v.ad + ": guc verildi ama donmuyor / enkoder okunmuyor. Durduruldu.\n");
                return null;
            }
            if (s > 1.5 && Math.abs(v.rpm - degerOnce(gecmis, s - 0.5)) < 10) {
                return new double[]{ortalama(gecmis, s - 0.5, 1), ortalama(gecmis, s - 0.5, 2)};
            }
            if (s >= 6) {
                ekran("kF olcumu kararsiz. Ayar kaydedilmedi.", true);
                return null;
            }
            ekran("", false);
        }
        return null;
    }

    private static double degerOnce(List<double[]> g, double zaman) {
        for (int i = g.size() - 1; i >= 0; i--) if (g.get(i)[0] <= zaman) return g.get(i)[1];
        return g.get(0)[1];
    }

    private static double ortalama(List<double[]> g, double baslangic, int sutun) {
        double t = 0;
        int n = 0;
        for (double[] p : g) if (p[0] >= baslangic) {
            t += p[sutun];
            n++;
        }
        return n == 0 ? Double.NaN : t / n;
    }

    // ---------------- Bir deneme ----------------

    /**
     * Verilen kazançlarla: hedefe otur, 1 sn tut (dalgalanma), 2 kez ~70 RPM düşür ve toparlan.
     * Maliyet (küçük = iyi) = ortalama toparlanma süresi (sn) + 0.004 x en büyük aşma (RPM)
     *                         + 0.01 x tutarken standart sapma (RPM) + 0.005 x ortalama hata (RPM).
     * Birden çok shooter varsa toplanır. Durdurulursa NaN.
     */
    private double deneme(double kP, double kI, double kD) {
        for (Volan v : volanlar) v.sifirla();
        // Hedefe otur (en çok 5 sn)
        ElapsedTime t = new ElapsedTime();
        ElapsedTime yakin = new ElapsedTime();
        boolean yakinda = false;
        dongu.reset();
        while (opModeIsActive() && t.seconds() < 5) {
            double dt = adim(kP, kI, kD, -1);
            boolean hepsiYakin = true;
            for (Volan v : volanlar) if (Math.abs(hedef - v.rpm) > 30) hepsiYakin = false;
            if (hepsiYakin && !yakinda) yakin.reset();
            yakinda = hepsiYakin;
            if (yakinda && yakin.seconds() > 0.3) break;
        }
        if (!opModeIsActive()) return Double.NaN;

        // Oturmayan aday, toparlanma testi yapılmadan yüksek maliyet alır.
        if (!yakinda || yakin.seconds() < 0.3) return BASARISIZ;

        double maliyet = 0;
        for (int vi = 0; vi < volanlar.size(); vi++) {
            Volan v = volanlar.get(vi);
            // 1 sn tut: dalgalanma ve ortalama hata
            double top = 0, top2 = 0;
            int n = 0;
            t.reset();
            while (opModeIsActive() && t.seconds() < 1.0) {
                adim(kP, kI, kD, -1);
                double e = v.rpm - hedef;
                top += e;
                top2 += e * e;
                n++;
            }
            if (!opModeIsActive()) return Double.NaN;
            double ort = n > 0 ? top / n : 0;
            double std = n > 1 ? Math.sqrt(Math.max(0, top2 / n - ort * ort)) : 0;

            // İki kez atış etkisi
            double toparlanma = 0, asma = 0;
            for (int k = 0; k < 2; k++) {
                // Fren öncesi ölçüme göre düşüş. Başlangıçta zaten yavaşsa deneme geçersiz.
                if (Math.abs(v.rpm - hedef) > 30) return BASARISIZ;
                double baslangicRpm = v.rpm;
                double dipHedefi = baslangicRpm - DUSUS_RPM;
                v.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                t.reset();
                while (opModeIsActive() && v.rpm > dipHedefi && t.seconds() < 0.4) {
                    adim(kP, kI, kD, vi);   // bu volan frenlenir, diğerleri PID'de
                }
                v.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                if (!opModeIsActive()) return Double.NaN;
                if (v.rpm > dipHedefi) return BASARISIZ;
                // 70 RPM düşüş 50 RPM hazır bandına çok yakın. En az yarısını geri kazan.
                double enDusuk = v.rpm;
                double bant = Math.min(PcKontrol.hazirTolerans, DUSUS_RPM / 2);
                t.reset();
                ElapsedTime icinde = new ElapsedTime();
                boolean ic = false;
                double sure = TOPARLANMA_EN_FAZLA + 1;   // olmazsa ceza
                while (opModeIsActive() && t.seconds() < TOPARLANMA_EN_FAZLA) {
                    adim(kP, kI, kD, -1);
                    asma = Math.max(asma, v.rpm - hedef);
                    enDusuk = Math.min(enDusuk, v.rpm);
                    boolean simdi = Math.abs(v.rpm - hedef) <= bant && v.rpm >= baslangicRpm - DUSUS_RPM / 2;
                    if (simdi && !ic) icinde.reset();
                    ic = simdi;
                    if (ic && icinde.seconds() >= TOPARLANMA_SURESI_TUT) {
                        sure = t.seconds() - TOPARLANMA_SURESI_TUT;
                        break;
                    }
                }
                if (!opModeIsActive()) return Double.NaN;
                // Aşmayı da görmek için 0.4 sn daha izle
                t.reset();
                while (opModeIsActive() && t.seconds() < 0.4) {
                    adim(kP, kI, kD, -1);
                    asma = Math.max(asma, v.rpm - hedef);
                }
                darbeler.append(String.format("%s kP %.5f kI %.5f dusus %.1f RPM toparlanma %s%n",
                        v.ad, kP, kI, baslangicRpm - enDusuk,
                        sure > TOPARLANMA_EN_FAZLA ? "zaman asimi" : String.format("%.3f sn", sure)));
                toparlanma += sure;
            }
            maliyet += toparlanma / 2 + 0.004 * Math.max(0, asma) + 0.01 * std + 0.005 * Math.abs(ort);
        }
        return opModeIsActive() ? maliyet : Double.NaN;
    }

    /** Bir kontrol adımı: ölç, her volana PIDF gücü ver (frenlenen volan = güç 0). dt döndürür. */
    private double adim(double kP, double kI, double kD, int frenlenen) {
        double dt = Math.max(0.001, Math.min(dongu.seconds(), 0.1));
        dongu.reset();
        olc();
        for (int i = 0; i < volanlar.size(); i++) {
            Volan v = volanlar.get(i);
            if (i == frenlenen) {
                v.motor.setPower(0);
                v.sifirla();
            } else {
                v.motor.setPower(v.pidf(hedef, dt, kP, kI, kD));
            }
        }
        ekran("", false);
        return dt;
    }

    private void olc() {
        if (voltSayac.seconds() > 0.25) {
            volt = Math.max(7, aku.getVoltage());
            voltSayac.reset();
        }
        for (Volan v : volanlar) v.olc();
    }

    private void hepsiDur() {
        for (Volan v : volanlar) {
            v.motor.setPower(0);
            v.sifirla();
        }
    }

    /** Volanlar serbestçe 600 RPM'in altına yavaşlayana kadar (en çok 8 sn) bekler. */
    private void bekleYavasla() {
        ElapsedTime t = new ElapsedTime();
        asama = "Volan yavasliyor";
        while (opModeIsActive() && t.seconds() < 8) {
            olc();
            boolean yavas = true;
            for (Volan v : volanlar) if (v.rpm > 600) yavas = false;
            if (yavas) break;
            ekran("", false);
        }
    }

    private void ekran(String ek, boolean hemen) {
        if (!hemen && ekranSayac.seconds() < 0.15) return;
        ekranSayac.reset();
        StringBuilder sb = new StringBuilder();
        sb.append("OTO AYAR - SHOOTER   ").append(asama).append('\n');
        if (ek.length() > 0) sb.append(ek).append('\n');
        sb.append(String.format("Hedef %.0f RPM   Aku %.2f V\n", hedef, volt));
        for (Volan v : volanlar) sb.append(String.format("  %s: %.0f RPM\n", v.ad, v.rpm));
        if (arama != null) {
            sb.append(String.format("Deneme %d / %d   en iyi: %s  (maliyet %.3f)\n",
                    arama.denemeSayisi, arama.denemeHakki, arama.metin(arama.enIyi), arama.enIyiMaliyet));
            sb.append(arama.sonSatirlar(5));
        }
        if (rapor.length() > 0) sb.append('\n').append(rapor);
        sb.append("\nSTOP: hicbir ayar degismez.");
        String m = sb.toString();
        telemetry.addLine(m);
        telemetry.update();
        PcKontrol.durumYaz(m);
    }

    private void gunlukYaz() {
        try {
            FileWriter w = new FileWriter("/sdcard/FIRST/oto_ayar_shooter.txt", true);
            w.write("==== " + new java.util.Date() + String.format("  hedef %.0f RPM\n", hedef));
            w.write(rapor.toString());
            w.write(darbeler.toString());
            if (arama != null) w.write(arama.gunluk());
            w.write('\n');
            w.close();
        } catch (Exception e) {
            rapor.append("Gunluk yazilamadi: ").append(e.getMessage()).append('\n');
        }
    }
}
