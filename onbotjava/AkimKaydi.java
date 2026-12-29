package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.FileWriter;
import java.io.OutputStreamWriter;
import java.io.PrintWriter;
import java.io.Writer;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.TimeUnit;

/**
 * Akım kaydı (sigorta incelemesi için). 2026-12-05: aküdeki 20 A ana sigorta 2 kez attı.
 *
 * Şase (Sase) kullanan her OpMode'da (Red/Blue TeleOp, PC TeleOp, bütün otonomlar, testler)
 * kendiliğinden çalışır: her döngüde birkaç ölçüm alır, ~0,1 sn'de bir CSV satırı yazar.
 *   Klasör : /sdcard/FIRST/akim_kayitlari/
 *   Dosya  : 0003_Red_TeleOp.csv  (sıra numarası + OpMode adı)
 *   Özet   : ozet.csv  (OpMode normal bitince bir satır)
 *
 * Satırdakiler: zaman, döngü süresi, akü gerilimi (son / satırdaki en düşük), toplam akım
 * (hub'ların kendi ölçtüğü akımların toplamı: son / satırdaki en yüksek), her hub'ın akımı,
 * her motorun akımı (A) ve hızı (enkoder tık/sn).
 *
 * SİGORTA ATINCA: robotun bütün gücü kesilir. Dosya bu yüzden 0,5 sn'de bir diske
 * zorla yazılır (fsync): son ~0,5 sn dışında her şey kalır. Özet satırı yazılmamış dosya =
 * OpMode normal bitmedi (sigorta / güç kesildi ya da robot yeniden başladı).
 *
 * Maliyet: her döngüde TEK donanım okuması (~1,5-2 ms). 2026-12-08: önceden 2 okuma
 * yapılıyordu; kayıtlarda okuma döngü başına ~4 ms tutuyordu. Döngüler sırayla bir hızlı kanal
 * (hub akımı / akü) ve bir motor okur: hub akımı ve akü ~6 döngüde, her motor ~(2 x motor
 * sayısı) döngüde bir okunur. Atici akü gerilimini ve hub akımlarını buradan alır (tazeVolt,
 * tazeHubAkimi), kendisi ayrıca okumaz. Kapatmak için ACIK = false.
 * Kayıtlar PC'ye "Robota Kod At" sayfasındaki "Kayitlari Indir" ile alınır
 * (PC Kontrol sunucusu: /akimlar, /akim?ad=...).
 */
public class AkimKaydi {

    public static final boolean ACIK = true;
    public static final File KLASOR = new File("/sdcard/FIRST/akim_kayitlari");
    public static final File OZET = new File(KLASOR, "ozet.csv");
    /** Aküdeki ana sigorta (A); özette bunun üstünde geçen süre yazılır. */
    public static final double SIGORTA_A = 20.0;
    private static final long DISKE_YAZMA_MS = 500;
    /** Bu kadar süre yeni satır gelmezse (OpMode bitti) dosya kapanır, özet yazılır. */
    private static final long BOSTA_KAPAT_MS = 2000;

    private static AkimKaydi sonKayit;

    // ---- Ölçülen kanallar ----
    private final List<LynxModule> hublar = new ArrayList<>();
    private final List<String> hubAdlari = new ArrayList<>();
    private final List<DcMotorEx> motorlar = new ArrayList<>();
    private final List<String> motorAdlari = new ArrayList<>();
    private final VoltageSensor aku;
    private final double[] hubAkim;
    private final double[] motorAkim;
    private final double[] motorTepe;
    private double volt = Double.NaN;
    private int hizliSira, yavasSira, okumaSira;
    /** Her hub Control Hub mı (isParent), ve son okunduğu zaman (ms). */
    private final boolean[] hubAna;
    private final long[] hubMs;
    private long voltMs;
    /** Atici'nin kullandığı değerler bundan eskiyse kendisi okur. */
    private static final long TAZE_MS = 1000;

    // ---- Satır istatistikleri ----
    private double satirToplamTepe, satirVoltMin = Double.NaN, satirOkumaMs;
    private int satirAdim;
    private long satirBasNs;

    // ---- Dosya istatistikleri (özet) ----
    private long basNs, sonAdimNs;
    private double sureSn, ustuSn, akimSaniye, tepeToplam, minVolt;
    private double tepeZamaniSn, tepeVolt = Double.NaN;
    private String tepeMotor = "";

    // ---- Yazma ----
    private final String opModeAdi;
    private File dosya;
    private LinkedBlockingQueue<String> kuyruk;
    private volatile boolean kapatIstegi;
    private volatile boolean yaziciCalisiyor;
    private boolean dosyaHatasi;
    private String hata = "";
    private volatile long sonSatirMs;
    private volatile String ozetSatiri;
    private String baslik;

    /** Şase oluşturulurken çağrılır (OpMode INIT). Önceki OpMode'un kaydını kapatır. */
    public static AkimKaydi baslat(HardwareMap hw, String opModeAdi) {
        if (sonKayit != null) {
            sonKayit.kapat();
        }
        AkimKaydi k = new AkimKaydi(hw, opModeAdi);
        sonKayit = k;
        return k;
    }

    private AkimKaydi(HardwareMap hw, String opModeAdi) {
        this.opModeAdi = temizAd(opModeAdi == null || opModeAdi.length() == 0 ? "OpMode" : opModeAdi);
        VoltageSensor v = null;
        if (ACIK) {
            try {
                // Control Hub önce.
                List<LynxModule> l = hw.getAll(LynxModule.class);
                for (int tur = 0; tur < 2; tur++) {
                    for (LynxModule h : l) {
                        if (h.isParent() == (tur == 0)) {
                            hublar.add(h);
                            hubAdlari.add(h.isParent() ? "ch" : (hubAdlari.contains("eh") ? "eh" + hublar.size() : "eh"));
                        }
                    }
                }
            } catch (Exception e) {
                RobotLog.ww("AkimKaydi", "hub listesi alinamadi: %s", e.toString());
            }
            try {
                List<String> adlar = new ArrayList<>();
                for (Map.Entry<String, DcMotor> e : hw.dcMotor.entrySet()) {
                    if (!"shooter1".equals(e.getKey()) && e.getValue() instanceof DcMotorEx && !adlar.contains(e.getKey())) {
                        adlar.add(e.getKey());
                    }
                }
                Collections.sort(adlar);
                for (String a : adlar) {
                    motorlar.add((DcMotorEx) hw.dcMotor.get(a));
                    motorAdlari.add(temizAd(a));
                }
            } catch (Exception e) {
                RobotLog.ww("AkimKaydi", "motor listesi alinamadi: %s", e.toString());
            }
            try {
                v = hw.voltageSensor.iterator().next();
            } catch (Exception e) {
                v = null;
            }
        }
        aku = v;
        hubAkim = new double[hublar.size()];
        motorAkim = new double[motorlar.size()];
        motorTepe = new double[motorlar.size()];
        java.util.Arrays.fill(hubAkim, Double.NaN);
        java.util.Arrays.fill(motorAkim, Double.NaN);
        hubAna = new boolean[hublar.size()];
        hubMs = new long[hublar.size()];
        for (int i = 0; i < hublar.size(); i++) {
            hubAna[i] = hublar.get(i).isParent();
        }

        StringBuilder b = new StringBuilder("t_sn,dongu_ms,okuma_ms,volt,volt_min,toplam_a,toplam_tepe_a");
        for (String h : hubAdlari) b.append(',').append(h).append("_a");
        for (String m : motorAdlari) b.append(',').append(m).append("_a");
        for (String m : motorAdlari) b.append(',').append(m).append("_tps");
        baslik = b.toString();
        basNs = System.nanoTime();
        satirBasNs = basNs;
    }

    /**
     * Son ölçülen toplam akım (A, hub'ların toplamı); ölçüm yoksa NaN.
     * TeleOp'taki sigorta koruması (RobotCekirdek) kullanır.
     */
    public double sonToplamAkim() {
        if (!ACIK || hublar.isEmpty()) return Double.NaN;
        for (double a : hubAkim) {
            if (Double.isNaN(a)) return Double.NaN;   // henüz her hub bir kez okunmadı
        }
        return toplamAkim();
    }

    /**
     * Son ölçülen toplam akım (A, hub'ların toplamı); ölçüm yoksa NaN.
     * Otonom şase akım koruması kullanır.
     */
    double tazeToplamAkim() {
        return tazeToplamAkim(TAZE_MS);
    }

    double tazeToplamAkim(long enEskiMs) {
        if (!ACIK || kapatIstegi || hublar.isEmpty()) return Double.NaN;
        long simdi = System.currentTimeMillis();
        for (int i = 0; i < hubAkim.length; i++) {
            if (!Double.isFinite(hubAkim[i]) || simdi < hubMs[i] || simdi - hubMs[i] > enEskiMs) return Double.NaN;
        }
        return toplamAkim();
    }

    /**
     * Bu OpMode'da en son ölçülen motor akımı (A), konfigürasyon adıyla ("feeder", "intake",
     * "shooter2"...). Ekrana yazmak için: fazladan donanım okuması yapmaz. Yoksa NaN.
     */
    public static double motorAkimi(String ad) {
        AkimKaydi k = sonKayit;
        if (k == null || k.kapatIstegi) return Double.NaN;
        int i = k.motorAdlari.indexOf(temizAd(ad));
        return i < 0 ? Double.NaN : k.motorAkim[i];
    }

    /**
     * Son TAZE_MS içinde ölçülmüş akü gerilimi (V); yoksa NaN. Atici voltaj telafisi için
     * kullanır: aynı değeri ikinci kez donanımdan okumamak için.
     */
    public static double tazeVolt() {
        AkimKaydi k = sonKayit;
        if (k == null || k.kapatIstegi || Double.isNaN(k.volt)
                || System.currentTimeMillis() - k.voltMs > TAZE_MS) return Double.NaN;
        return k.volt;
    }

    /** Son TAZE_MS içinde ölçülmüş hub akımı (A): controlHub true ise Control Hub; yoksa NaN. */
    public static double tazeHubAkimi(boolean controlHub) {
        AkimKaydi k = sonKayit;
        if (k == null || k.kapatIstegi) return Double.NaN;
        long simdi = System.currentTimeMillis();
        for (int i = 0; i < k.hubAkim.length; i++) {
            if (k.hubAna[i] == controlHub) {
                return simdi - k.hubMs[i] > TAZE_MS ? Double.NaN : k.hubAkim[i];
            }
        }
        return Double.NaN;
    }

    /** Bu kayıt dosyasında o motorun ölçülen en yüksek akımı (A); yoksa NaN. */
    public static double motorTepeAkimi(String ad) {
        AkimKaydi k = sonKayit;
        if (k == null || k.kapatIstegi) return Double.NaN;
        int i = k.motorAdlari.indexOf(temizAd(ad));
        return i < 0 ? Double.NaN : k.motorTepe[i];
    }

    /** Şase her döngünün başında çağırır. Hiçbir zaman hata fırlatmaz. */
    public void adim() {
        if (!ACIK || kapatIstegi) return;
        try {
            if (!yaziciCalisiyor && !dosyaHatasi) {
                dosyaAc();   // ilk adım ya da boşta kalıp kapandıktan sonra: yeni dosya
            }
            // Dosya açılamasa da ölçüm sürer (sigorta koruması ve ekran bunu kullanır).
            long simdi = System.nanoTime();
            double dt = sonAdimNs == 0 ? 0 : Math.min(0.5, (simdi - sonAdimNs) / 1e9);
            sonAdimNs = simdi;
            satirAdim++;

            long okBas = System.nanoTime();
            // Döngü başına TEK okuma: sırayla bir hızlı kanal (hub akımı / akü), bir motor.
            int hizliSayi = hublar.size() + (aku != null ? 1 : 0);
            boolean motorSirasi = !motorlar.isEmpty() && (hizliSayi == 0 || (okumaSira++ & 1) == 1);
            boolean satirBitti = false;
            if (!motorSirasi && hizliSayi > 0) {
                int k = hizliSira++ % hizliSayi;
                if (k < hublar.size()) {
                    hubAkim[k] = hubOku(hublar.get(k));
                    hubMs[k] = System.currentTimeMillis();
                } else {
                    volt = voltOku();
                    if (!Double.isNaN(volt)) {
                        voltMs = System.currentTimeMillis();
                        satirVoltMin = Double.isNaN(satirVoltMin) ? volt : Math.min(satirVoltMin, volt);
                        minVolt = minVolt == 0 ? volt : Math.min(minVolt, volt);
                    }
                }
                if (motorlar.isEmpty()) satirBitti = satirAdim >= 6;
            } else if (motorSirasi) {
                int m = yavasSira++ % motorlar.size();
                motorAkim[m] = motorOku(motorlar.get(m));
                if (!Double.isNaN(motorAkim[m])) motorTepe[m] = Math.max(motorTepe[m], motorAkim[m]);
                satirBitti = yavasSira % motorlar.size() == 0;
            }
            satirOkumaMs += (System.nanoTime() - okBas) / 1e6;

            double toplam = toplamAkim();
            satirToplamTepe = Math.max(satirToplamTepe, toplam);
            if (toplam > tepeToplam) {
                // En yüksek toplam akımın ne zaman olduğu ve o an en çok çeken motor (ekranda görünür).
                tepeToplam = toplam;
                tepeZamaniSn = (simdi - basNs) / 1e9;
                tepeVolt = volt;
                tepeMotor = "";
                double enCok = 0;
                for (int i = 0; i < motorAkim.length; i++) {
                    if (!Double.isNaN(motorAkim[i]) && motorAkim[i] > enCok) {
                        enCok = motorAkim[i];
                        tepeMotor = String.format(Locale.US, "%s %.1f A", motorAdlari.get(i), enCok);
                    }
                }
            }
            sureSn += dt;
            akimSaniye += toplam * dt;
            if (toplam > SIGORTA_A) ustuSn += dt;

            if (satirBitti) satirYaz(simdi, toplam);
        } catch (Exception e) {
            RobotLog.ww("AkimKaydi", "olcum hatasi: %s", e.toString());
        }
    }

    /** Kaydı kapatır (kuyruktakiler yazılır, özet eklenir). Birden fazla çağrılabilir. */
    public void kapat() {
        kapatIstegi = true;
    }

    /** Telemetri için tek satır. */
    public String durumSatiri() {
        if (!ACIK) return "Akim kaydi: KAPALI";
        if (dosyaHatasi) return "Akim kaydi: DOSYA YAZILAMIYOR (" + hata + "); olcum suruyor";
        if (dosya == null) return "Akim kaydi: baslamadi";
        return String.format(Locale.US, "Akim kaydi: %s\n  En yuksek toplam %.1f A: OpMode'un %.1f. saniyesinde"
                        + " (o an en cok %s, aku %.1f V)   |   %.0f A ustunde toplam %.1f sn",
                dosya.getName(), tepeToplam, tepeZamaniSn, tepeMotor.length() == 0 ? "-" : tepeMotor,
                tepeVolt, SIGORTA_A, ustuSn);
    }

    // ------------------------------------------------------------------

    private double hubOku(LynxModule h) {
        try {
            return h.getCurrent(CurrentUnit.AMPS);
        } catch (Exception e) {
            return Double.NaN;
        }
    }

    private double motorOku(DcMotorEx m) {
        try {
            return m.getCurrent(CurrentUnit.AMPS);
        } catch (Exception e) {
            return Double.NaN;
        }
    }

    private double voltOku() {
        try {
            return aku.getVoltage();
        } catch (Exception e) {
            return Double.NaN;
        }
    }

    private double toplamAkim() {
        double t = 0;
        for (double a : hubAkim) {
            if (!Double.isNaN(a)) t += a;
        }
        return t;
    }

    private void satirYaz(long simdi, double toplam) {
        if (yaziciCalisiyor && kuyruk != null) {
            kuyruk.offer(satirMetni(simdi, toplam));
            sonSatirMs = System.currentTimeMillis();
        }
        satirBasNs = simdi;
        satirAdim = 0;
        satirOkumaMs = 0;
        satirToplamTepe = 0;
        satirVoltMin = Double.NaN;
        if (dosya != null) ozetSatiri = ozetHesapla();
    }

    private String satirMetni(long simdi, double toplam) {
        StringBuilder sb = new StringBuilder(200);
        sayi(sb, (simdi - basNs) / 1e9, 2);
        sb.append(',');
        sayi(sb, satirAdim == 0 ? Double.NaN : (simdi - satirBasNs) / 1e6 / satirAdim, 1);
        sb.append(',');
        sayi(sb, satirAdim == 0 ? Double.NaN : satirOkumaMs / satirAdim, 1);
        sb.append(',');
        sayi(sb, volt, 2);
        sb.append(',');
        sayi(sb, satirVoltMin, 2);
        sb.append(',');
        sayi(sb, toplam, 2);
        sb.append(',');
        sayi(sb, satirToplamTepe, 2);
        for (double a : hubAkim) {
            sb.append(',');
            sayi(sb, a, 2);
        }
        for (double a : motorAkim) {
            sb.append(',');
            sayi(sb, a, 2);
        }
        for (DcMotorEx m : motorlar) {
            sb.append(',');
            double v;
            try {
                v = m.getVelocity();   // toplu okumadan (bulk cache), ek okuma yok
            } catch (Exception e) {
                v = Double.NaN;
            }
            sayi(sb, v, 0);
        }
        return sb.toString();
    }

    private String ozetHesapla() {
        int enCok = -1;
        for (int i = 0; i < motorTepe.length; i++) {
            if (enCok < 0 || motorTepe[i] > motorTepe[enCok]) enCok = i;
        }
        return String.format(Locale.US, "%s,%s,%.1f,%.1f,%.1f,%.1f,%.2f,%s,%.1f",
                dosya.getName(), opModeAdi, sureSn, tepeToplam, sureSn > 0 ? akimSaniye / sureSn : 0,
                ustuSn, minVolt, enCok < 0 ? "" : motorAdlari.get(enCok), enCok < 0 ? 0 : motorTepe[enCok]);
    }

    /**
     * Sayıyı 0-2 ondalıkla yazar. String.format kullanılmaz: satır başına ~25 sayı var ve
     * String.format Control Hub'da yavaş (her biri onlarca mikrosaniye + çöp nesne).
     */
    private static void sayi(StringBuilder sb, double v, int basamak) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return;
        long carpan = basamak <= 0 ? 1 : basamak == 1 ? 10 : 100;
        long r = Math.round(Math.abs(v) * carpan);
        if (v < 0 && r != 0) sb.append('-');
        sb.append(r / carpan);
        if (carpan > 1) {
            long k = r % carpan;
            sb.append('.');
            if (carpan == 100 && k < 10) sb.append('0');
            sb.append(k);
        }
    }

    /** Yeni dosya açar ve yazıcı iş parçacığını başlatır. */
    private void dosyaAc() {
        try {
            if (!KLASOR.exists() && !KLASOR.mkdirs()) {
                throw new Exception("klasor olusturulamadi: " + KLASOR);
            }
            dosya = new File(KLASOR, String.format(Locale.US, "%04d_%s.csv", siradakiNo(), opModeAdi));
            final FileOutputStream fos = new FileOutputStream(dosya);
            final LinkedBlockingQueue<String> q = new LinkedBlockingQueue<>();
            kuyruk = q;
            basNs = System.nanoTime();
            satirBasNs = basNs;
            sonAdimNs = 0;
            satirAdim = 0;
            satirOkumaMs = 0;
            satirToplamTepe = 0;
            sureSn = ustuSn = akimSaniye = tepeToplam = minVolt = 0;
            tepeZamaniSn = 0;
            tepeVolt = Double.NaN;
            tepeMotor = "";
            java.util.Arrays.fill(motorTepe, 0);
            ozetSatiri = null;
            sonSatirMs = System.currentTimeMillis();
            yaziciCalisiyor = true;
            final String b = baslik;
            final File f = dosya;
            Thread t = new Thread(new Runnable() {
                @Override
                public void run() {
                    yaz(fos, q, b, f);
                }
            }, "AkimKaydi");
            t.setDaemon(true);
            t.start();
        } catch (Exception e) {
            yaziciCalisiyor = false;
            dosyaHatasi = true;   // dosya açılamıyorsa bu OpMode'da bir daha denenmez (ölçüm sürer)
            hata = e.toString();
            RobotLog.ww("AkimKaydi", "kayit baslatilamadi: %s", e.toString());
        }
    }

    /** Yazıcı iş parçacığı: kuyruğu dosyaya yazar, 0,5 sn'de bir diske zorlar (fsync). */
    private void yaz(FileOutputStream fos, LinkedBlockingQueue<String> q, String b, File f) {
        Writer w = null;
        try {
            w = new BufferedWriter(new OutputStreamWriter(fos, "UTF-8"));
            w.write(b);
            w.write('\n');
            long sonDisk = 0;
            while (true) {
                String s = q.poll(200, TimeUnit.MILLISECONDS);
                while (s != null) {
                    w.write(s);
                    w.write('\n');
                    s = q.poll();
                }
                long simdi = System.currentTimeMillis();
                boolean bitir = kapatIstegi || simdi - sonSatirMs > BOSTA_KAPAT_MS;
                if (bitir || simdi - sonDisk >= DISKE_YAZMA_MS) {
                    w.flush();
                    try {
                        fos.getFD().sync();   // güç kesilse de diskte kalsın
                    } catch (Exception ignored) {
                        // bazı dosya sistemleri desteklemeyebilir; yazmaya devam
                    }
                    sonDisk = simdi;
                }
                if (bitir && q.isEmpty()) break;
            }
        } catch (Exception e) {
            RobotLog.ww("AkimKaydi", "yazma hatasi: %s", e.toString());
        } finally {
            try {
                if (w != null) w.close();
                else fos.close();
            } catch (Exception ignored) {
            }
            ozetEkle();
            yaziciCalisiyor = false;
        }
    }

    private void ozetEkle() {
        String o = ozetSatiri;
        if (o == null) return;
        try {
            boolean yeni = !OZET.exists();
            PrintWriter p = new PrintWriter(new FileWriter(OZET, true));
            if (yeni) {
                p.println("dosya,opmode,sure_sn,tepe_toplam_a,ort_toplam_a,sn_" + (int) SIGORTA_A
                        + "A_ustu,min_volt,en_cok_ceken_motor,o_motorun_tepe_a");
            }
            p.println(o);
            p.close();
        } catch (Exception e) {
            RobotLog.ww("AkimKaydi", "ozet yazilamadi: %s", e.toString());
        }
    }

    private static int siradakiNo() {
        int en = 0;
        String[] adlar = KLASOR.list();
        if (adlar != null) {
            for (String a : adlar) {
                if (a.length() > 5 && a.charAt(4) == '_') {
                    try {
                        en = Math.max(en, Integer.parseInt(a.substring(0, 4)));
                    } catch (NumberFormatException ignored) {
                    }
                }
            }
        }
        return en + 1;
    }

    private static String temizAd(String s) {
        StringBuilder sb = new StringBuilder();
        for (char c : s.toCharArray()) {
            if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-') {
                sb.append(c);
            } else if (c == ' ') {
                sb.append('_');
            }
        }
        return sb.length() == 0 ? "x" : sb.toString();
    }
}
