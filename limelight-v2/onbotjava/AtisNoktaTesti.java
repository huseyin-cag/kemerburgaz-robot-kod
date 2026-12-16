package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.RobotLog;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Atış noktası testi ve LİNEER RPM TABLOSU (PC sayfasındaki "Atis noktasi testi" kartı,
 * http://192.168.43.1:8091). Sayfa: AtisNoktaSayfa; robot tarafı: RobotCekirdek.
 *
 * Amaç: farklı mesafelerden hangi RPM'in topu hücreye soktuğunu robotta bulmak, sonra maçta
 * hedef RPM'i robotun hücre girişine uzaklığına göre bu ölçümlerden lineer hesaplamak.
 *
 * Akış (Red ya da Blue TeleOp çalışırken):
 *   1. Sayfada sahaya ya da numaralı noktaya tıkla (klavyede 1-9, 0 = 10): robot oraya gider ve hücre
 *      ağzındaki en güvenli noktaya döner (HucreNisan). TEST MODU açılır: ateşte atış noktasına gidilmez, robot yerinden nişan
 *      alıp atar; 1. shooter TEST RPM'inde döner (başta AtisTablosu'nun balistik tahmini ya da o
 *      noktada daha önce kaydedilen değer).
 *   2. Shooter'ı aç (R1), ateş (L2). Girmezse RPM'i sayfadan ya da Y / A (üçgen / çarpı) ile
 *      +-50 değiştir (test modunda bu tuşlar sayfadaki maç RPM'ine dokunmaz).
 *   3. Girince "Bu konumu tabloya kaydet": robotun O ANKİ uzaklığı + test RPM'i tabloya yazılır.
 *      (Robot oraya gitmeden de bir noktanın RPM'i elle yazılabilir.)
 *   4. Tabloda en az 2 nokta varken "Macta tabloyu kullan" açılırsa TeleOp ve otonomda hedef RPM
 *      mesafeye göre tablodan lineer hesaplanır (tablo dışında en yakın uçtaki değer kalır).
 *
 * Noktalar MAVİ ittifakın TeleOp başlangıç çeyreğinde (sağ üst: x > 0, y > 0) tanımlı;
 * KIRMIZI'da saha merkezine göre 180 derece döndürülür (sol alt çeyrek). Tablo mesafeye göre
 * tutulur (iki ittifakta aynı); x / y mavi tarafa çevrilip kaydedilir.
 */
public class AtisNoktaTesti {

    public static final File DOSYA = new File("/sdcard/FIRST/atis_rpm_tablosu.csv");

    /**
     * Test noktaları (mavi taraf, mm), mesafeye göre sıralı. Mesafe = robot merkezinden üst
     * hücre girişine (304.8, 304.8). Robotun tamamı sahada; hive'dan, sağ duvardaki çiçekten
     * (~1760, 610) ve sağ üstteki bahçeden (y > ~1770) uzak. Robot her noktada ağızdaki en güvenli noktaya
     * döner (HucreNisan); mesafe yine girişe (RPM ölçüsü değişmedi).
     */
    public static final double[][] NOKTALAR = {
            {304.8, 1254.8},    // 1:  950 mm, hücrenin tam karşısı (balistik: yetişmeyebilir)
            {1011.9, 1011.9},   // 2: 1000 mm, çapraz
            {1338.5, 681.0},    // 3: 1100 mm, sağdan (20 derece)
            {304.8, 1449.8},    // 4: 1145 mm, maçtaki atış noktası (sayfadaki RPM'in referansı)
            {732.3, 1479.4},    // 5: 1250 mm, üstten (70 derece)
            {1188.7, 1188.7},   // 6: 1250 mm, çapraz (5 ile aynı mesafe: açı fark ediyor mu?)
            {1294.7, 1294.7},   // 7: 1400 mm, çapraz
            {1400.8, 1400.8},   // 8: 1550 mm, çapraz, köşeye yakın
            // 2026-12-06: lineer tablo için ölçülen bölgenin (1145-1550 mm, +-45 derece) içinde
            // daha sık mesafe. Açı = tam karşıdan; + ittifak duvarına doğru, - hive ortasına doğru
            // (bölge W-X ortasına göre aynalandı: - taraf da doğru mu, burada görülür).
            {608.9, 1439.8},    // 9:  1175 mm, +15 derece
            {304.8, 1504.8},    // 10: 1200 mm, tam karşı (sabit nokta mesafesi)
            {-320.2, 1387.3},   // 11: 1250 mm, -30 derece (aynalı taraf)
            {954.8, 1430.6},    // 12: 1300 mm, +30 derece
            {1259.4, 1259.4},   // 13: 1350 mm, +45 derece (çapraz)
            {1236.8, 1415.6},   // 14: 1450 mm, +40 derece
            {-627.2, 1415.6},   // 15: 1450 mm, -40 derece (aynalı taraf)
            {1365.5, 1365.5},   // 16: 1500 mm, +45 derece (çapraz)
    };

    /** Robot merkezi hive'ın bu kadar yakınına (mm, hive dikdörtgeninin dışından) gidemez. */
    public static final double HIVE_PAYI_MM = 280;
    /** Hive (iki ittifakın sepetleri + ortadaki kiriş): |x| <= 579, |y| <= 561 (planlayıcıyla aynı). */
    public static final double HIVE_YARI_X = 579, HIVE_YARI_Y = 561;
    /** Test noktası hedefi duvarlardan en az bu kadar içeride olur (robot merkezi, mm). */
    public static final double DUVAR_PAYI_MM = 260;
    /** Kayıtta bu kadar yakın (mm) eski kayıt varsa üstüne yazılır. */
    private static final double AYNI_NOKTA_MM = 100;
    /** Öneride: bu mesafeye (mm) bu kadar yakın kayıt varsa onun RPM'i önerilir. */
    private static final double AYNI_MESAFE_MM = 30;
    private static final int EN_COK_KAYIT = 40;

    // ---------------- Robot döngüsünün yayınladığı durum ----------------
    private static volatile long sonYayinMs;
    private static volatile double rX, rY, rAci, rMesafe = Double.NaN, rRpm, rHedefRpm;
    private static volatile boolean rPinpoint, rHedefVar, rKirmizi, rOtoAktif;
    private static volatile String rOto = "";
    /** Robotun şu anki nişan noktası (HucreNisan; null: yok). */
    private static volatile HucreNisan.Nokta rNisan;

    // ---------------- Sayfanın istekleri ----------------
    private static volatile double[] gitIstegi;
    private static volatile boolean durIstegi;
    /** Test modu: ateşte atış noktasına gidilmez, 1. shooter testRpm'de döner. */
    public static volatile boolean testModu;
    public static volatile double testRpm;
    /** Maçta (TeleOp + otonom) hedef RPM tablodan mı (dosyada saklanır)? */
    public static volatile boolean tabloKullan;
    /** Son gidilen test noktası (saha mm); sayfada çizilir. */
    private static volatile double[] hedef;
    private static volatile String mesaj = "";
    private static volatile long mesajMs;

    // ---------------- Tablo: {mesafe, rpm, x, y}, x / y mavi tarafa çevrilmiş ----------------
    private static final List<double[]> tablo = new ArrayList<double[]>();
    private static boolean yuklendi;

    /** Her OpMode başında (RobotCekirdek kurulurken): test modu kapalı başlar, eski istekler silinir. */
    public static void oturumBasladi() {
        testModu = false;
        gitIstegi = null;
        durIstegi = false;
        hedef = null;
        yukleGerekirse();
    }

    /** RobotCekirdek her döngüde çağırır. mesafe: robottan bulunduğu yarıdaki hücre girişine (NaN: bilinmiyor). */
    public static void yayinla(double x, double y, double aciDerece, boolean pinpoint, boolean hedefVar,
                               boolean kirmizi, double mesafe, boolean otoAktif, String otoSatiri,
                               double rpm, double hedefRpm) {
        rX = x;
        rY = y;
        rAci = aciDerece;
        rPinpoint = pinpoint;
        rHedefVar = hedefVar;
        rKirmizi = kirmizi;
        rMesafe = mesafe;
        rOtoAktif = otoAktif;
        rOto = otoSatiri == null ? "" : otoSatiri;
        rRpm = rpm;
        rHedefRpm = hedefRpm;
        sonYayinMs = System.currentTimeMillis();
    }

    /** RobotCekirdek her döngüde: robotun döndüğü nişan noktası (ağızda), yoksa null. */
    public static void nisanYayinla(HucreNisan.Nokta n) {
        rNisan = n;
    }

    private static boolean canli() {
        return System.currentTimeMillis() - sonYayinMs < 1000;
    }

    /** Robot döngüsü: sayfadan gelen "şuraya git" isteği {x, y} (saha mm) ya da null. */
    public static double[] gitIstegiAl() {
        double[] g = gitIstegi;
        gitIstegi = null;
        return g;
    }

    public static boolean durIstegiAl() {
        boolean d = durIstegi;
        durIstegi = false;
        return d;
    }

    /** Robot bir test noktasına yola çıktı: test modu açılır, RPM o mesafe için önerilene ayarlanır. */
    public static void testeBasla(double x, double y, double mesafe) {
        testModu = true;
        hedef = new double[]{x, y};
        testRpm = oneri(mesafe);
        mesajYaz(String.format(Locale.US, "Noktaya gidiliyor: X %.0f Y %.0f, girise %.0f mm -> test RPM %.0f",
                x, y, mesafe, testRpm));
    }

    public static void mesajYaz(String m) {
        mesaj = m;
        mesajMs = System.currentTimeMillis();
    }

    public static void testRpmDegistir(double fark) {
        testRpm = Math.max(0, Math.min(6000, testRpm + fark));
    }

    /** Hedef (x, y) robota yasak mı? Yasaksa nedeni, değilse null. Yol da kontrol edilir. */
    public static String engel(double basX, double basY, double x, double y) {
        double sinir = Saha.YARI_MM - DUVAR_PAYI_MM;
        if (Math.abs(x) > sinir || Math.abs(y) > sinir) {
            return "duvara cok yakin";
        }
        if (hivede(x, y)) {
            return "hive'a cok yakin";
        }
        // Yol: robot hive bölgesinin dışına çıktıktan sonra yeniden girerse yasak (içerideyse dışarı çıkabilir).
        double uzunluk = Math.hypot(x - basX, y - basY);
        int adim = Math.max(1, (int) Math.ceil(uzunluk / 25));
        boolean disarida = false;
        for (int i = 0; i <= adim; i++) {
            double t = (double) i / adim;
            boolean iceride = hivede(basX + (x - basX) * t, basY + (y - basY) * t);
            if (!iceride) {
                disarida = true;
            } else if (disarida) {
                return "yol hive'in icinden geciyor (once robotu elle yana al)";
            }
        }
        return null;
    }

    private static boolean hivede(double x, double y) {
        return Math.abs(x) < HIVE_YARI_X + HIVE_PAYI_MM && Math.abs(y) < HIVE_YARI_Y + HIVE_PAYI_MM;
    }

    /** Mavi taraftaki bir noktanın (xm, ym) bulunduğu yarıdaki hücre girişine uzaklığı (mm). */
    public static double maviMesafe(double xm, double ym) {
        double[] g = Saha.hucreGirisi(Saha.BLUE_HEDEF_X, Saha.BLUE_HEDEF_Y, ym >= 0);
        return Math.hypot(g[0] - xm, g[1] - ym);
    }

    // ==================================================================
    // Tablo ve interpolasyon
    // ==================================================================

    /** Tablodan lineer RPM; tabloda 2'den az farklı mesafe varsa NaN. Tablo dışında uç değer. */
    public static synchronized double tabloRpm(double mesafe) {
        yukleGerekirse();
        if (Double.isNaN(mesafe) || tablo.size() < 2) {
            return Double.NaN;
        }
        List<double[]> s = sirali();
        double ilk = s.get(0)[0], son = s.get(s.size() - 1)[0];
        if (son - ilk < 1) {
            return Double.NaN;   // hepsi aynı mesafede: doğru çizilemez
        }
        if (mesafe <= ilk) return s.get(0)[1];
        if (mesafe >= son) return s.get(s.size() - 1)[1];
        for (int i = 1; i < s.size(); i++) {
            double[] a = s.get(i - 1), b = s.get(i);
            if (mesafe <= b[0]) {
                if (b[0] - a[0] < 1) return b[1];
                return a[1] + (b[1] - a[1]) * (mesafe - a[0]) / (b[0] - a[0]);
            }
        }
        return s.get(s.size() - 1)[1];
    }

    /** Maçta kullanılacak tablo RPM'i; tablo kapalı / yetersiz / mesafe bilinmiyorsa NaN. */
    public static double kullanilacakRpm(double mesafe) {
        if (!tabloKullan || Double.isNaN(mesafe) || mesafe < 0) {
            return Double.NaN;
        }
        return tabloRpm(mesafe);
    }

    /** Teste başlarken önerilen RPM: bu mesafede kayıt varsa o, yoksa balistik tahmin. */
    public static synchronized double oneri(double mesafe) {
        yukleGerekirse();
        double[] en = null;
        for (double[] k : tablo) {
            if (Math.abs(k[0] - mesafe) <= AYNI_MESAFE_MM && (en == null || Math.abs(k[0] - mesafe) < Math.abs(en[0] - mesafe))) {
                en = k;
            }
        }
        if (en != null) {
            return en[1];
        }
        return Math.round(AtisTablosu.rpm(PcKontrol.hedefRpm, mesafe) / 10.0) * 10.0;
    }

    private static List<double[]> sirali() {
        List<double[]> s = new ArrayList<double[]>(tablo);
        Collections.sort(s, new Comparator<double[]>() {
            @Override
            public int compare(double[] a, double[] b) {
                return Double.compare(a[0], b[0]);
            }
        });
        return s;
    }

    /** Kaydı ekler; aynı yerde (AYNI_NOKTA_MM) eski kayıt varsa üstüne yazar. x, y mavi tarafta. */
    private static synchronized String kayitEkle(double mesafe, double rpm, double xm, double ym) {
        yukleGerekirse();
        for (int i = 0; i < tablo.size(); i++) {
            double[] k = tablo.get(i);
            if (Math.hypot(k[2] - xm, k[3] - ym) <= AYNI_NOKTA_MM) {
                tablo.set(i, new double[]{mesafe, rpm, xm, ym});
                dosyayaYaz();
                return String.format(Locale.US, "Guncellendi: %.0f mm -> %.0f RPM (eski %.0f)", mesafe, rpm, k[1]);
            }
        }
        if (tablo.size() >= EN_COK_KAYIT) {
            return "Tablo dolu (" + EN_COK_KAYIT + " kayit); once birini sil";
        }
        tablo.add(new double[]{mesafe, rpm, xm, ym});
        dosyayaYaz();
        return String.format(Locale.US, "Kaydedildi: %.0f mm -> %.0f RPM (%d kayit)", mesafe, rpm, tablo.size());
    }

    private static synchronized void yukleGerekirse() {
        if (yuklendi) {
            return;
        }
        yuklendi = true;
        tablo.clear();
        if (!DOSYA.isFile()) {
            return;
        }
        try {
            BufferedReader in = new BufferedReader(new InputStreamReader(new FileInputStream(DOSYA), "UTF-8"));
            String satir;
            while ((satir = in.readLine()) != null) {
                satir = satir.trim();
                if (satir.length() == 0 || satir.startsWith("#") || satir.startsWith("mesafe")) continue;
                String[] p = satir.split(",");
                if (p[0].equals("kullan")) {
                    tabloKullan = p.length > 1 && p[1].trim().equals("1");
                    continue;
                }
                if (p.length < 4) continue;
                try {
                    tablo.add(new double[]{Double.parseDouble(p[0]), Double.parseDouble(p[1]),
                            Double.parseDouble(p[2]), Double.parseDouble(p[3])});
                } catch (NumberFormatException ignored) {
                }
            }
            in.close();
        } catch (Exception e) {
            RobotLog.ww("AtisNoktaTesti", "tablo okunamadi: %s", e.toString());
        }
    }

    private static synchronized void dosyayaYaz() {
        try {
            File gecici = new File(DOSYA.getPath() + ".tmp");
            FileOutputStream fo = new FileOutputStream(gecici);
            PrintWriter o = new PrintWriter(new OutputStreamWriter(fo, "UTF-8"));
            o.println("# Atis noktasi testi RPM tablosu (AtisNoktaTesti). kullan,1 ise macta RPM bu tablodan.");
            o.println("kullan," + (tabloKullan ? 1 : 0));
            o.println("mesafe_mm,rpm,x_mm,y_mm");
            for (double[] k : sirali()) {
                o.println(String.format(Locale.US, "%.1f,%.0f,%.1f,%.1f", k[0], k[1], k[2], k[3]));
            }
            o.flush();
            fo.getFD().sync();
            o.close();
            if (!gecici.renameTo(DOSYA)) {
                DOSYA.delete();
                gecici.renameTo(DOSYA);
            }
        } catch (Exception e) {
            RobotLog.ww("AtisNoktaTesti", "tablo yazilamadi: %s", e.toString());
        }
    }

    // ==================================================================
    // Sayfa komutları (PcKontrol: /atis?komut=...)
    // ==================================================================

    /**
     * git&x=&y= (saha mm) | dur | rpm&deger= ya da rpm&fark= | kaydet | ekle&no=1..8&rpm= ya da
     * ekle&mesafe=&rpm= | sil&i= | temizle | test&ac=0/1 | kullan&ac=0/1. Cevap: durum JSON.
     */
    public static String komut(Map<String, String> q) {
        String k = q.get("komut");
        if (k != null) {
            try {
                komutIsle(k, q);
            } catch (RuntimeException e) {
                // Eksik / bozuk parametre (ör. x yok ya da sayı değil): sayfaya söyle, bağlantıyı düşürme.
                mesajYaz("Komut okunamadi: " + e.getClass().getSimpleName());
            }
        }
        return json();
    }

    private static void komutIsle(String k, Map<String, String> q) {
        if (k.equals("git")) {
            double x = Double.parseDouble(q.get("x")), y = Double.parseDouble(q.get("y"));
            if (!canli() || !rHedefVar) {
                mesajYaz("Gidilemez: Red ya da Blue TeleOp calisiyor olmali (START'a basilmis)");
                return;
            }
            gitIstegi = new double[]{x, y};
        } else if (k.equals("dur")) {
            durIstegi = true;
            mesajYaz("Durduruldu");
        } else if (k.equals("rpm")) {
            if (q.containsKey("deger")) {
                testRpm = Math.max(0, Math.min(6000, Double.parseDouble(q.get("deger"))));
            } else if (q.containsKey("fark")) {
                testRpmDegistir(Double.parseDouble(q.get("fark")));
            }
            if (!testModu) {
                testModu = true;
                mesajYaz("Test modu acildi (1. shooter test RPM'inde doner)");
            }
        } else if (k.equals("kaydet")) {
            if (!canli() || !rHedefVar || !rPinpoint || Double.isNaN(rMesafe)) {
                mesajYaz("Kaydedilemedi: robotun konumu bilinmiyor (Red/Blue TeleOp, Pinpoint hazir olmali)");
            } else if (rOtoAktif) {
                mesajYaz("Kaydedilemedi: robot hala gidiyor; varmasini bekle");
            } else if (!testModu || testRpm <= 0) {
                mesajYaz("Kaydedilemedi: test RPM'i yok (once bir noktaya git ya da RPM yaz)");
            } else {
                double xm = rKirmizi ? -rX : rX, ym = rKirmizi ? -rY : rY;
                mesajYaz(kayitEkle(rMesafe, testRpm, xm, ym));
            }
        } else if (k.equals("ekle")) {
            double rpm = Double.parseDouble(q.get("rpm"));
            if (rpm < 500 || rpm > 6000) {
                mesajYaz("RPM 500-6000 arasi olmali");
                return;
            }
            if (q.containsKey("no")) {
                int no = (int) Double.parseDouble(q.get("no"));
                if (no < 1 || no > NOKTALAR.length) {
                    mesajYaz("Nokta numarasi yanlis");
                    return;
                }
                double[] n = NOKTALAR[no - 1];
                mesajYaz(no + ". nokta: " + kayitEkle(maviMesafe(n[0], n[1]), rpm, n[0], n[1]));
            } else {
                double m = Double.parseDouble(q.get("mesafe"));
                // Elle mesafe: üst hücrenin tam karşısında say (x = hive x).
                mesajYaz(kayitEkle(m, rpm, Saha.BLUE_HEDEF_X, Saha.HUCRE_GIRIS_Y + m));
            }
        } else if (k.equals("sil")) {
            int i = (int) Double.parseDouble(q.get("i"));
            synchronized (AtisNoktaTesti.class) {
                List<double[]> s = sirali();
                if (i >= 0 && i < s.size()) {
                    tablo.remove(s.get(i));
                    dosyayaYaz();
                    mesajYaz(String.format(Locale.US, "Silindi: %.0f mm", s.get(i)[0]));
                }
            }
        } else if (k.equals("temizle")) {
            synchronized (AtisNoktaTesti.class) {
                tablo.clear();
                dosyayaYaz();
            }
            mesajYaz("Tablo temizlendi");
        } else if (k.equals("test")) {
            testModu = "1".equals(q.get("ac"));
            if (testModu && testRpm <= 0) {
                testRpm = oneri(Double.isNaN(rMesafe) ? AtisTablosu.REFERANS_MM : rMesafe);
            }
            mesajYaz(testModu ? "Test modu ACIK" : "Test modu KAPALI: mac ayarlarina donuldu");
        } else if (k.equals("kullan")) {
            boolean ac = "1".equals(q.get("ac"));
            synchronized (AtisNoktaTesti.class) {
                yukleGerekirse();
                if (ac && tablo.size() < 2) {
                    mesajYaz("Tabloda en az 2 nokta olmali");
                    return;
                }
                tabloKullan = ac;
                dosyayaYaz();
            }
            mesajYaz(ac ? "Macta RPM artik tablodan (mesafeye gore lineer)" : "Macta RPM sayfadaki hedef RPM'den");
        }
    }

    // ==================================================================
    // Durum (sayfaya JSON, telemetriye satır)
    // ==================================================================

    public static synchronized String json() {
        yukleGerekirse();
        boolean c = canli();
        boolean kirmizi = c && rKirmizi;
        StringBuilder sb = new StringBuilder(2048);
        sb.append("{\"canli\":").append(c && rHedefVar)
                .append(",\"opmode\":").append(js(PcKontrol.aktifOpModeAdi()))
                .append(",\"ittifak\":").append(js(!c || !rHedefVar ? "" : kirmizi ? "RED" : "BLUE"))
                .append(",\"pinpoint\":").append(c && rPinpoint)
                .append(",\"x\":").append(sayi(rX)).append(",\"y\":").append(sayi(rY))
                .append(",\"aci\":").append(sayi(rAci))
                .append(",\"mesafe\":").append(sayi(c ? rMesafe : Double.NaN))
                .append(",\"oto\":").append(c && rOtoAktif)
                .append(",\"otoSatiri\":").append(js(c ? rOto : ""))
                .append(",\"rpm\":").append(sayi(c ? rRpm : Double.NaN))
                .append(",\"hedefRpm\":").append(sayi(c ? rHedefRpm : Double.NaN))
                .append(",\"sayfaRpm\":").append(sayi(PcKontrol.hedefRpm))
                .append(",\"test\":").append(testModu)
                .append(",\"testRpm\":").append(sayi(testRpm))
                .append(",\"kullan\":").append(tabloKullan);
        double[] h = hedef;
        sb.append(",\"hedef\":").append(h == null ? "null" : "[" + sayi(h[0]) + "," + sayi(h[1]) + "]");
        // Nişan: robotun döndüğü ağız noktası ve ittifak hive'ının iki hücre ağzı (çizim için)
        HucreNisan.Nokta nn = c ? rNisan : null;
        sb.append(",\"nisan\":").append(nn == null ? "null" : "[" + sayi(nn.x) + "," + sayi(nn.y) + "]")
                .append(",\"nisanOzet\":").append(js(nn == null ? "" : HucreNisan.ozet(nn)));
        double hx = kirmizi ? Saha.RED_HEDEF_X : Saha.BLUE_HEDEF_X;
        double hy = kirmizi ? Saha.RED_HEDEF_Y : Saha.BLUE_HEDEF_Y;
        sb.append(",\"agiz\":[");
        for (int u = 0; u < 2; u++) {
            double[][] k = HucreNisan.agizKoseleri(hx, hy, u == 0);
            sb.append(u > 0 ? ",[" : "[");
            for (int i = 0; i < k.length; i++) {
                sb.append(i > 0 ? "," : "").append('[').append(sayi(k[i][0])).append(',').append(sayi(k[i][1])).append(']');
            }
            sb.append(']');
        }
        sb.append(']');
        boolean taze = System.currentTimeMillis() - mesajMs < 6000;
        sb.append(",\"mesaj\":").append(js(taze ? mesaj : ""));
        // Noktalar (ittifakın kendi koordinatlarında)
        sb.append(",\"noktalar\":[");
        for (int i = 0; i < NOKTALAR.length; i++) {
            double[] n = NOKTALAR[i];
            double m = maviMesafe(n[0], n[1]);
            HucreNisan.Nokta pn = HucreNisan.hesapla(n[0], n[1], Saha.BLUE_HEDEF_X, Saha.BLUE_HEDEF_Y, n[1] >= 0);
            if (i > 0) sb.append(',');
            sb.append("{\"no\":").append(i + 1)
                    .append(",\"x\":").append(sayi(kirmizi ? -n[0] : n[0]))
                    .append(",\"y\":").append(sayi(kirmizi ? -n[1] : n[1]))
                    .append(",\"nx\":").append(sayi(kirmizi ? -pn.x : pn.x))
                    .append(",\"ny\":").append(sayi(kirmizi ? -pn.y : pn.y))
                    .append(",\"pay\":").append(sayi(pn.payMm))
                    .append(",\"m\":").append(sayi(m))
                    .append(",\"tahmin\":").append(sayi(Math.round(AtisTablosu.rpm(PcKontrol.hedefRpm, m))))
                    .append(",\"yakin\":").append(AtisTablosu.cokYakin(PcKontrol.hedefRpm, m))
                    .append(",\"tablo\":").append(sayi(tabloRpm(m)))
                    .append('}');
        }
        sb.append("],\"tablo\":[");
        List<double[]> s = sirali();
        for (int i = 0; i < s.size(); i++) {
            double[] k = s.get(i);
            if (i > 0) sb.append(',');
            sb.append("{\"m\":").append(sayi(k[0])).append(",\"r\":").append(sayi(k[1]))
                    .append(",\"x\":").append(sayi(kirmizi ? -k[2] : k[2]))
                    .append(",\"y\":").append(sayi(kirmizi ? -k[3] : k[3])).append('}');
        }
        // Balistik eğri (grafik için)
        sb.append("],\"egri\":[");
        for (int m = 900, i = 0; m <= 1700; m += 50, i++) {
            if (i > 0) sb.append(',');
            sb.append('[').append(m).append(',').append(sayi(Math.round(AtisTablosu.rpm(PcKontrol.hedefRpm, m)))).append(']');
        }
        sb.append("]}");
        return sb.toString();
    }

    /** RobotCekirdek telemetrisine bir satır. */
    public static String durumSatiri() {
        int n;
        synchronized (AtisNoktaTesti.class) {
            yukleGerekirse();
            n = tablo.size();
        }
        String tabloDurumu = n == 0 ? "tablo bos" : n + " kayit" + (tabloKullan ? ", MACTA KULLANILIYOR" : ", macta kullanilmiyor");
        if (testModu) {
            return String.format(Locale.US, "Atis testi: ACIK  test RPM %.0f (Y/A +-50)  ates yerinden  |  %s",
                    testRpm, tabloDurumu);
        }
        return "Atis testi: kapali  |  " + tabloDurumu;
    }

    private static String sayi(double v) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return "null";
        return String.format(Locale.US, "%.1f", v);
    }

    private static String js(String s) {
        if (s == null) return "\"\"";
        StringBuilder b = new StringBuilder("\"");
        for (char ch : s.toCharArray()) {
            if (ch == '"' || ch == '\\') b.append('\\').append(ch);
            else if (ch == '\n') b.append("\\n");
            else if (ch < 0x20) b.append(' ');
            else b.append(ch);
        }
        return b.append('"').toString();
    }
}