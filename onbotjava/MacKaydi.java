package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import java.io.File;
import java.io.FileOutputStream;
import java.io.FileWriter;
import java.io.OutputStreamWriter;
import java.io.PrintWriter;
import java.util.Locale;

/**
 * Maç kaydı: otonom ve TeleOp sırasında robotun konumunu, shooter hızlarını ve atışları
 * saniyede 10 kez robottaki bir CSV dosyasına yazar. Maç bitince özeti ozet.csv'ye ekler.
 *
 *   Klasör : /sdcard/FIRST/mac_kayitlari/
 *   Dosya  : 0007_RED_Otonom1.csv   (sıra numarası; robotun saati güvenilir değil)
 *   Özet   : ozet.csv  (her maç bir satır)
 *
 * Kayıtlar PC Kontrol sunucusundan indirilir (/kayitlar, /kayit?ad=...) ve bilgisayardaki
 * mac-analiz.html ile incelenir. Kayıt yazılamazsa robot yine çalışır, sadece kayıt olmaz.
 *
 * "Top" sayısı Atici'nin saydığı shooter hız düşüşlerinden gelir (her top volanı yavaşlatır).
 */
public class MacKaydi {

    public static final File KLASOR = new File("/sdcard/FIRST/mac_kayitlari");
    public static final File OZET = new File(KLASOR, "ozet.csv");
    private static final double ORNEK_ARALIGI_SN = 0.1;
    private static final double YAZMA_ARALIGI_SN = 1.0;

    private final String ad;
    private PrintWriter yazici;
    private File dosya;
    private String hata = "";
    private final ElapsedTime sure = new ElapsedTime();
    private double sonOrnek = -1, sonYazma = 0;
    private boolean bitti;

    // İstatistik
    private int satir;
    private double yol, sonX = Double.NaN, sonY = Double.NaN;
    private boolean oncekiBesliyor;
    private boolean tetik, yaklasma, nisanHazir;
    private NisanKontrol nisan;
    private double llHata = Double.NaN;
    private int salvo;
    private int sonTop;
    private double sonHazir = -1;
    private double hazirToplam;
    private int hazirSayisi;
    private double voltToplam;
    private int voltSayisi;
    private double ilkTopZamani = -1;

    private MacKaydi(String ad) {
        this.ad = ad;
    }

    /** Yeni kayıt başlatır. ad: dosya adına eklenir (ör. "RED_Otonom1"). Hiç null dönmez. */
    public static MacKaydi baslat(String ad) {
        MacKaydi k = new MacKaydi(temizAd(ad));
        try {
            if (!KLASOR.exists() && !KLASOR.mkdirs()) {
                throw new Exception("klasor olusturulamadi: " + KLASOR);
            }
            k.dosya = new File(KLASOR, String.format(Locale.US, "%04d_%s.csv", siradakiNo(), k.ad));
            k.yazici = new PrintWriter(new OutputStreamWriter(new FileOutputStream(k.dosya), "UTF-8"));
            k.yazici.println("t_sn,x_mm,y_mm,aci_derece,rpm1,hedef1,rpm2,hedef2,besliyor,top,volt,akim_ch,akim_eh,asama,olay,tetik,yaklasma,odo_hata,min_hata,max_hata,ll_hata,nisan,feeder,feeder_guc,nisan_hiz_mm_sn");
        } catch (Exception e) {
            k.yazici = null;
            k.hata = e.toString();
            RobotLog.ww("MacKaydi", "kayit baslatilamadi: %s", e.toString());
        }
        k.sure.reset();
        return k;
    }

    /** Her döngüde çağrılır; saniyede ORNEK_ARALIGI_SN'de bir satır yazar, olayları hemen yazar. */
    public void ornek(Sase sase, Atici atici, String asama) {
        ornek(sase, atici, asama, "");
    }

    // Geçişleri 100 ms örnek aralığını beklemeden yaz. Gerçek besleme ve nişan ayrı izlenir.
    public void teleOpOrnek(RobotCekirdek robot, RobotCekirdek.Girdi g) {
        nisan = robot.nisan;
        llHata = g.llHata;
        String olay = "";
        if (tetik != g.ates) olay = g.ates ? "LT_BASILDI" : "LT_BIRAKILDI";
        tetik = g.ates;
        boolean yolda = robot.atisaYaklasiyor();
        if (yaklasma && !yolda) olay = ekle(olay, "YAKLASMA_BITTI");
        yaklasma = yolda;
        if (!nisanHazir && nisan.hazir) olay = ekle(olay, "NISAN_ONAY");
        nisanHazir = nisan.hazir;
        ornek(robot.sase, robot.atici, g.shooter ? "shooter acik" : "", olay);
    }

    private void ornek(Sase sase, Atici atici, String asama, String olay) {
        if (bitti) return;
        double t = sure.seconds();
        double x = sase.getX(), y = sase.getY();
        if (!Double.isNaN(sonX)) {
            double d = Math.hypot(x - sonX, y - sonY);
            if (d < 200) yol += d;   // konum sıfırlamalarındaki sıçramaları sayma
        }
        sonX = x;
        sonY = y;

        if (atici != null) {
            boolean besliyor = atici.besliyor();
            if (besliyor && !oncekiBesliyor) {
                salvo++;
                olay = ekle(olay, "ATES_BASLADI");
            }
            if (!besliyor && oncekiBesliyor) olay = ekle(olay, "BESLEME_DURDU");
            oncekiBesliyor = besliyor;
            int top = atici.atisSayisi();
            if (top > sonTop) {
                if (ilkTopZamani < 0) ilkTopZamani = t;
                olay = ekle(olay, "TOP_" + top);
                sonTop = top;
            }
            double h = atici.hazirOlmaSuresi();
            if (h >= 0 && h != sonHazir) {
                hazirToplam += h;
                hazirSayisi++;
                olay = ekle(olay, String.format(Locale.US, "HAZIR_%.2fsn", h));
            }
            sonHazir = h;
            voltToplam += atici.volt();
            voltSayisi++;
        }

        if (olay.length() > 0 || sonOrnek < 0 || t - sonOrnek >= ORNEK_ARALIGI_SN) {
            sonOrnek = t;
            satirYaz(t, sase, atici, asama, olay);
        }
    }

    /** Elle olay ekler (ör. "FLOWER_ACIK"). */
    public void olay(Sase sase, Atici atici, String olay) {
        if (bitti) return;
        satirYaz(sure.seconds(), sase, atici, "", olay);
    }

    private void satirYaz(double t, Sase sase, Atici atici, String asama, String olay) {
        if (yazici == null) return;
        yazici.println(String.format(Locale.US, "%.2f,%.0f,%.0f,%.1f,%.0f,%.0f,%.0f,%.0f,%d,%d,%.2f,%.1f,%.1f,%s,%s,%d,%d,%.2f,%.2f,%.2f,%.2f,%s,%s,%.2f,%.1f",
                t, sase.getX(), sase.getY(), sase.aciDerece(),
                atici == null ? 0 : atici.rpm1(), atici == null ? PcKontrol.hedefRpm : atici.hedef1(),
                atici == null ? 0 : atici.rpm2(), atici == null ? PcKontrol.hedefRpm2 : atici.hedef2(),
                atici != null && atici.besliyor() ? 1 : 0,
                atici == null ? 0 : atici.atisSayisi(),
                atici == null ? 0 : atici.volt(),
                atici == null ? 0 : atici.akimCH(), atici == null ? 0 : atici.akimEH(),
                csv(asama), csv(olay), tetik ? 1 : 0, yaklasma ? 1 : 0,
                nisan == null ? Double.NaN : nisan.hata, nisan == null ? Double.NaN : nisan.min,
                nisan == null ? Double.NaN : nisan.max, llHata, nisan == null ? "" : nisan.durum,
                atici == null ? "" : csv(atici.beslemeDurumu()), atici == null ? 0 : atici.feederGucu(),
                nisan == null ? Double.NaN : nisan.hiz));
        satir++;
        if (t - sonYazma >= YAZMA_ARALIGI_SN) {
            yazici.flush();   // robot kapanırsa en fazla 1 sn kaybolsun
            sonYazma = t;
        }
    }

    /** Kaydı kapatır ve özeti ozet.csv'ye ekler. Birden fazla çağrılabilir. */
    public void bitir() {
        if (bitti) return;
        bitti = true;
        if (yazici != null) {
            yazici.flush();
            yazici.close();
        }
        if (dosya == null) return;
        try {
            boolean yeni = !OZET.exists();
            PrintWriter o = new PrintWriter(new FileWriter(OZET, true));
            if (yeni) {
                o.println("dosya,mac,sure_sn,top,ates_sayisi,ilk_top_sn,ort_hazir_olma_sn,yol_m,ort_volt");
            }
            o.println(String.format(Locale.US, "%s,%s,%.1f,%d,%d,%.1f,%.2f,%.2f,%.2f",
                    dosya.getName(), ad, sure.seconds(), sonTop, salvo, ilkTopZamani,
                    hazirSayisi == 0 ? -1 : hazirToplam / hazirSayisi, yol / 1000.0,
                    voltSayisi == 0 ? 0 : voltToplam / voltSayisi));
            o.close();
        } catch (Exception e) {
            RobotLog.ww("MacKaydi", "ozet yazilamadi: %s", e.toString());
        }
    }

    /** Telemetri için tek satır. */
    public String durumSatiri() {
        if (yazici == null) return "Kayit    : YAPILAMIYOR (" + hata + ")";
        return String.format(Locale.US, "Kayit    : %s  (%d satir, %d top, %d ates)",
                dosya.getName(), satir, sonTop, salvo);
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

    private static String ekle(String a, String b) {
        return a.length() == 0 ? b : a + " " + b;
    }

    private static String csv(String s) {
        if (s == null) return "";
        return s.replace(',', ';').replace('\n', ' ').replace('\r', ' ');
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
        return sb.length() == 0 ? "mac" : sb.toString();
    }

    /** Dosya adı güvenli mi (sadece kayıt klasöründeki bir dosya, yol yok). */
    public static boolean gecerliDosyaAdi(String ad) {
        if (ad == null || ad.length() == 0 || ad.length() > 80 || ad.startsWith(".")) return false;
        for (char c : ad.toCharArray()) {
            boolean ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')
                    || c == '_' || c == '-' || c == '.';
            if (!ok) return false;
        }
        return ad.endsWith(".csv");
    }
}
