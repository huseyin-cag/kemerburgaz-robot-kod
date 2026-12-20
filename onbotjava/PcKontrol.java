package org.firstinspires.ftc.teamcode;

import android.content.Context;

import com.qualcomm.ftccommon.CommandList;
import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.ftccommon.configuration.RobotConfigFile;
import com.qualcomm.ftccommon.configuration.RobotConfigFileManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.robocol.Command;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.URLDecoder;
import java.util.HashMap;
import java.util.Map;
import java.util.Properties;
import java.util.concurrent.ConcurrentLinkedQueue;

/**
 * Bilgisayardan (tarayıcıdan) robot kontrolü.
 *
 * Robot açılınca kendiliğinden bir web sunucusu başlatır:
 *     http://192.168.43.1:8091   (8091 doluysa 8092)
 * (8090'ı robottaki eski Android Studio kodu kullanıyor, o yüzden 8091.)
 * Sayfa klavyede basılı tuşları robota yollar, OpMode başlatır/durdurur, shooter
 * ayarlarını (hedef RPM, PIDF) değiştirir ve konfigürasyonu kurar.
 *
 * Ayarlar robotta /sdcard/FIRST/pc_ayarlar.properties dosyasına kaydedilir; robot
 * kapanıp açılsa da kalır.
 *
 * GÜVENLİK: Sayfa 300 ms komut göndermezse sürüş durur, 1 sn'den uzun koparsa
 * shooter/intake da kapanır.
 * YARIŞMA: Maçlarda Driver Station kullanılır; turnuvada SUNUCU_ACIK = false yap.
 */
public class PcKontrol {

    public static final boolean SUNUCU_ACIK = true;
    public static final int[] PORTLAR = {8091, 8092};
    public static final long KOMUT_ZAMAN_ASIMI_MS = 300;

    // ==================================================================
    // Konfigürasyon (sayfadaki "Konfigurasyonu kur" düğmesi bunu yazar)
    // ==================================================================

    public static final String KONFIG_ADI = "Kemerburgaz";
    /** Expansion Hub'ın adresi. Değiştirdiysen buraya yaz (varsayılan 2). */
    public static final int EXPANSION_HUB_ADRESI = 2;
    public static final String KONFIG_XML = ""
            + "<?xml version='1.0' encoding='UTF-8' standalone='yes' ?>\n"
            + "<Robot type=\"FirstInspires-FTC\">\n"
            + "    <LynxUsbDevice name=\"Control Hub Portal\" serialNumber=\"(embedded)\" parentModuleAddress=\"173\">\n"
            + "        <LynxModule name=\"Expansion Hub " + EXPANSION_HUB_ADRESI + "\" port=\"" + EXPANSION_HUB_ADRESI + "\">\n"
            + "            <goBILDA5202SeriesMotor name=\"shooter1\" port=\"0\" />\n"
            + "            <goBILDA5202SeriesMotor name=\"shooter2\" port=\"1\" />\n"
            + "            <RevRoboticsUltraplanetaryHDHexMotor name=\"feeder\" port=\"2\" />\n"
            + "            <RevRoboticsUltraplanetaryHDHexMotor name=\"intake\" port=\"3\" />\n"
            + "            <goBILDAPinpoint name=\"pinpoint\" port=\"0\" bus=\"0\" />\n"
            + "        </LynxModule>\n"
            + "        <LynxModule name=\"Control Hub\" port=\"173\">\n"
            + "            <RevRoboticsUltraplanetaryHDHexMotor name=\"leftFront\" port=\"0\" />\n"
            + "            <RevRoboticsUltraplanetaryHDHexMotor name=\"leftBack\" port=\"1\" />\n"
            + "            <RevRoboticsUltraplanetaryHDHexMotor name=\"rightFront\" port=\"2\" />\n"
            + "            <RevRoboticsUltraplanetaryHDHexMotor name=\"rightBack\" port=\"3\" />\n"
            + "            <Servo name=\"flowerMek\" port=\"0\" />\n"
            + "            <ControlHubImuBHI260AP name=\"imu\" port=\"0\" bus=\"0\" />\n"
            + "        </LynxModule>\n"
            + "    </LynxUsbDevice>\n"
            + "</Robot>\n";

    // ==================================================================
    // Shooter ayarları (sayfadan ve klavyeden değişir, dosyaya kaydedilir)
    // ==================================================================

    /** Hedef shooter hızı (RPM). Klavye: ↑ ↓ ±100, PageUp PageDown ±500. */
    public static volatile double hedefRpm = 2900;
    /** Port 0'daki ikinci shooter'ın hedef hızı (RPM). 0 olursa "hazır" hiç gelmez, feeder beslemez. */
    public static volatile double hedefRpm2 = 2900;
    /**
     * PIDF katsayıları. Çıkış motor gücüdür (0..1), hata RPM cinsindendir.
     * 2026-12-03 robotta ölçüldü: kF yalnız-ileri-besleme ile 2500-3300 RPM arasında
     * ±10 RPM tutuyor; kP 0.004 kararlı (0.012'ye kadar salınım yok, üstü yalnız gürültü),
     * kI sadece hedefe 150 RPM yakınken biriktirir (Atici.I_BOLGE_RPM).
     */
    public static volatile double kP = 0.004;
    public static volatile double kI = 0.002;
    public static volatile double kD = 0.0;
    /** İleri besleme: 1 RPM için gereken güç, 12 V'a normalize (Atici 12/akü ile çarpar). */
    public static volatile double kF = 0.000275;
    /** 2. shooter'ın (port 0) ileri beslemesi; bu motor aynı hız için daha fazla güç istiyor. */
    public static volatile double kF2 = 0.000294;
    /**
     * Shooter hızı hedefin bu kadar altına kadar inmişse "hazır" sayılır, feeder çalışır.
     * 2026-12-05: 150'den 50'ye. 150'de 2. top volan 2900'e dönmeden (~2780 RPM) atıldı ve
     * girmedi; 1. top 2913 RPM'de iyi girdi. 50 ile toplar arası ~0.25 sn uzar.
     */
    public static volatile double hazirTolerans = 50;
    /**
     * Sabit atış noktasının (hive'ın tam karşısı, -305,-1500; girişe 1195 mm) RPM'i. Robot
     * girişe bu mesafenin ±SABIT_NOKTA_PAYI_MM içindeyse otonomda bu ayar önceliklidir.
     * TeleOp'ta ölçüm tablosu değer üretmediğinde kullanılır. 2026-12-06: 2950 -> 2900 -> 3000.
     */
    public static volatile double sabitNoktaRpm = 3000;
    /** Varsayılan sabitNoktaRpm değişince artır: dosyadaki eski değer bir kez yok sayılır. */
    public static final int SABIT_RPM_SURUMU = 2;   // 1: 2900, 2: 3000
    public static final double SABIT_NOKTA_PAYI_MM = 40;
    /**
     * Hazır toleransı varsayılanı değişince artır: robottaki dosyada daha eski sürüm varsa
     * hazirTolerans bir kez koddan alınır (hedef RPM, intake / feeder gücü korunur).
     * 1: 50 RPM (2026-12-05).
     */
    public static final int TOLERANS_AYAR_SURUMU = 1;
    /**
     * Nişan (hizalama) hata payı, derece: robot hedef açıya bu kadar yaklaşıp neredeyse durunca
     * (RobotCekirdek.NISAN_DURMUS_DERECE_SN) nişan tamam sayılır, feeder başlar. TeleOp,
     * otonom ve Hedefleme Optimizasyon nişanı bunu kullanır; sayfadan ayarlanır.
     * 2026-12-05: 2'den 3'e (giriş ~1.15 m uzakta: 3 derece ~6 cm yana kayma).
     */
    public static volatile double nisanTolerans = 3.0;
    /**
     * Shooter hedef RPM / hazır toleransı varsayılanları değiştirildiğinde artır: robottaki
     * dosyada daha eski sürüm varsa hedef RPM'ler, tolerans, intake ve feeder gücü bir kez koddan
     * alınır (sonraki PC ayarları korunur).
     * 2: polen için 2900/2900 RPM, tolerans 150 (2026-12-03).
     * 3: shooter açıkken intake gücü 0.8 (2026-12-03).
     * 4: feeder gücü 0.8 (2026-12-05).
     */
    public static final int SHOOTER_AYAR_SURUMU = 4;
    /** Beslerken hız hedefin bu kadar altına düşerse "top çıktı" sayılır, feeder durur. */
    public static volatile double dususEsigi = 200;

    // Enkodersiz shooter için zamanlı besleme (saniye)
    /** Shooter açılınca (ya da hedef değişince) feeder çalışmadan önce beklenecek süre. */
    public static volatile double hizlanmaSuresi = 1.5;
    /** Feeder'ın her seferinde çalıştığı süre (yaklaşık bir top). */
    public static volatile double beslemeSuresi = 0.35;
    /** İki besleme arasında volanın hız toplaması için beklenecek süre. */
    public static volatile double toparlanmaSuresi = 0.6;
    /** Intake gücü (0..1): hem I ile açıldığında hem de beslerken bu güçle döner. */
    public static volatile double intakeGucu = 0.8;
    /** Feeder'ın beslerken çalıştığı güç (0..1). */
    public static volatile double feederGucu = 0.8;
    /**
     * Shooter başına akım sınırı (A), hızlanırken (yumuşak kalkış, Atici). 2026-12-05: hızlanmada
     * 20 A ana sigorta attı. 6 A: tepe akım ~9 A yerine 6 A, hızlanma ~0,15-0,35 sn uzar.
     * 0 = sınır yok.
     */
    public static volatile double shooterAkimSiniri = 6.0;

    // ==================================================================
    // Odometri / otonom sürüş PID ayarları (PC Odometri Testi)
    // ==================================================================

    // Mesafe PD: 2026-12-03'te robotta otomatik testle ayarlandı (+-30 / +-60 cm): aşma 0-6 mm,
    // 60 cm'de 1 cm içine ~2.8 sn. Eski 0.00031 / 0.00035 / ivme 1.2: 1-3 cm aşma, ~3.5 sn.
    // DİKKAT: kP 0.002+ ile kD 0.0003 robotu salınıma soktu (25-33 cm aşma); kP 0.0011 / kD 0.0006
    // ve kD 0.0005 de 60 cm'de 2 cm aşma verdi. Daha hızlı için kazanç değil, yavaşlama profili gerekir.
    /** Mesafe P: 1 mm hata için güç. 0.002 -> 250 mm kala 0.5 güç. */
    // Yavaşlama profili (odoFren 300) eklenince kP 0.0012'ye çıkarıldı: aşma 0-1.5 mm, 30 cm ~1.7 sn,
    // 60 cm ~2.5 sn'de 1 cm içine (profilsiz 0.0008: 2.1 / 2.8 sn). kP 0.0016 aşmayı 1 cm'ye çıkardı.
    public static volatile double odoKp = 0.0012;
    /** Mesafe D: 1 mm/sn hız için fren. Durmadan önce aşmayı (overshoot) azaltır. */
    public static volatile double odoKd = 0.0008;
    /** En düşük hareket gücü: tekerin sürtünmeyi yenip dönmeye başladığı güç. */
    public static volatile double odoKs = 0.05;
    /** Hedefe giderken ortak rampada bir tekerin komut artışı (komut/sn). */
    public static volatile double odoIvme = 2.0;

    // ---------- TeleOp sürüş (sürücü hissi; PC sayfasından ayarlanır) ----------
    /** İleri/yana sürüşte ortak rampada bir tekerin komut artışı (komut/sn). */
    public static volatile double teleIvme = 2.5;
    /**
     * Yalnız dönüşte ortak rampada bir tekerin komut artışı (komut/sn).
     * Öteleme ve dönüş birlikte istenirse iki ayar, komutların ağırlığına göre kullanılır.
     */
    public static volatile double teleDonusIvme = 1.2;
    /** Sağ çubuk tam itilince en yüksek dönüş gücü (0.1-1). Eskiden sabit 0.7. */
    public static volatile double teleDonusOrani = 0.6;
    /**
     * Dönüş çubuğu eğrisi üssü (1 = doğrusal, 2 = kare, 3 = küp). Büyüdükçe çubuğun başı daha
     * hassas (yarım itiş = 3'te %12,5 güç), uçta yine tam güç.
     */
    public static volatile double teleDonusEgri = 2;
    /** Kumanda merkezindeki sapmayı yok sayan eşik (0.10 = %10). */
    public static volatile double teleCubukOluBolgesi = 0.10;

    private static double cubukOluBolgesiniSinirla(double deger) {
        return Double.isFinite(deger) ? sinirla(deger, 0.05, 0.45) : teleCubukOluBolgesi;
    }

    // ---------- Atış kilidi (TeleOp: ateş basılıyken konumu sert tutar) ----------
    /** Konum hatası kazancı: güç / mm (0.012 = 25 mm'de 0.3, 50 mm'de 0.6). */
    public static volatile double kilitKp = 0.012;
    /** Hız sönümü: güç / (mm/sn). İtme başlar başlamaz (robot kaymadan) karşı koyar. */
    public static volatile double kilitKd = 0.003;
    /** Kilidin en yüksek gücü (0 = kilit kapalı). */
    public static volatile double kilitMaxGuc = 1.0;

    /**
     * Yavaşlama profili: robotun hedefe yaklaşırken fren yapabildiği ivme (mm/sn²). Hız,
     * kalan mesafede bu ivmeyle durulabilecek hızla sınırlanır (HedefSurucu). 0 = kapalı.
     */
    public static volatile double odoFren = 300;
    /** Yan düzeltme P: gidiş çizgisinden 1 mm sapma için güç (sağa/sola kaymayı düzeltir). */
    public static volatile double odoYanKp = 0.003;
    /** Otonomda en yüksek güç (0..1). */
    public static volatile double odoMaxHiz = 0.8;
    /** Açı P: 1 derece hata için dönüş gücü. */
    // Açı PID: 2026-12-03'te robotta otomatik testle ayarlandı (PC Odometri Testi, +-10/30/90 derece):
    // 90 derecede 2 derece içine ~1.5 sn'de oturur, aşma ~1 derece. Eski: kP 0.002, kD 0.0013, kI 0
    // (90 derecede ~2.7 sn, kP 0.009'da 11 derece aşma).
    public static volatile double aciKp = 0.006;
    /** Açı D: 1 derece/sn dönüş hızı için fren. */
    public static volatile double aciKd = 0.0018;
    /** Açı I: hedefe 10 dereceden yakınken kalan küçük hatayı kapatır (DonusPid). 0 = kapalı. */
    public static volatile double aciKi = 0.004;

    /** Sayfadan gelen odometri komutu ("git", "don", "dur", "sifirla"); OpMode bir kez okur. */
    private static volatile String odoKomut = null;
    public static volatile double odoMesafeCm = 100;
    public static volatile String odoYon = "ileri";
    public static volatile double odoAciDerece = 90;

    // ==================================================================
    // Otonom planları (Red/Blue Otonom 1..4). Her numara ayrı bir başlangıç konumu ve plan.
    // Bilgisayardaki otonom-planlayici.html ile çizilir, robota gönderilir ya da sayfanın
    // "Otonom planlari" kutularına yapıştırılır.
    //
    // Adımlar ';' ile ayrılır, değerler ',' ile (konumlar mm, RED tarafına göre):
    //   N,ad       otonomun adı (ekranda görünür)
    //   P,x,y,aci  başlangıç konumu (yoksa Saha'daki RED başlangıcı)
    //   G,x,y,aci  noktaya git. aci: derece, H = hive'a bak, - = açıyı koru
    //   V,x,y      geçiş noktası: DURMADAN geçer, giderken sıradaki Git'in açısına döner
    //   V,x,y,-    geçiş noktası, açıyı korur (dümdüz gider)
    //   aci Y      (G / V) yola bak: robotun önü gidiş yönüne döner
    //   ...,E,kx,ky  (G / V sonuna) eğri yol: (kx, ky) kontrol noktalı Bezier
    //   A,sn       ateş: hive'a dön, feeder başladıktan sonra sn kadar besle
    //   S,1 / S,0  shooter'ları hızlandır / kapat (yolda hızlansın diye)
    //   I,1 / I,0  intake aç / kapat
    //   F,1 / F,0  flower mek servosunu aç / kapat (flowerSure kadar beklenir)
    //   B,sn       bekle
    // BLUE otonom aynı planı saha merkezine göre 180 derece döndürür: (x, y) -> (-x, -y).
    // ==================================================================

    // Flower mek servosu (FlowerMek). Açılar derece, servonun 0 noktasından (500 µs ucu) ölçülür;
    // REV Smart Robot Servo 0..270 derece döner, açı arttıkça saat yönünde (çıkış dişlisine bakınca).
    // Kapalı açı + açılış açısı ayarlanır; açık açı HESAPLANIR (açık = kapalı + açılış).
    // Servo bir yere takılıp kayınca yalnız kapalı açıyı düzeltmek yeter (TeleOp D-pad sol / sağ):
    // açık açı da 15–115 derece aralığında yeniden hesaplanır.
    public static volatile double flowerKapali = FlowerMek.MIN_ACI;
    /** İstenen açılış açısı, kapalı konuma göre derece cinsinden. */
    public static volatile double flowerAcilis = FlowerMek.MAX_ACI - FlowerMek.MIN_ACI;
    /** Hareket aralığına sınırlanmış açık açı. */
    public static volatile double flowerAcik = FlowerMek.MAX_ACI;

    /** Kapalı ve açık komut açılarını mekanizmanın hareket aralığına sınırlar. */
    public static void flowerAcikHesapla() {
        flowerKapali = FlowerMek.sinirla(flowerKapali);
        flowerAcik = FlowerMek.sinirla(flowerKapali + flowerAcilis);
    }
    /**
     * Flower açı varsayılanları değişince artır: robottaki dosyada daha eski sürüm varsa açık /
     * kapalı açılar bir kez koddan alınır (sonra sayfadan yapılan ayarlar korunur).
     * 1: kapalı 10, açık 113 derece (2026-12-05).
     * 2: açılış 110 derece (2026-12-06); kayıtlı kapalı açı korunur.
     * 3: kapalı = servonun 0 noktası (2026-12-06).
     * 4: kapalı 15, açık 115 derece.
     */
    public static final int FLOWER_AYAR_SURUMU = 4;
    /** Otonomda aç/kapat komutundan sonra servonun yerine gitmesi için beklenen süre (sn). */
    public static volatile double flowerSure = 0.4;

    public static final int OTONOM_SAYISI = 7;
    private static final String VARSAYILAN_BASLANGIC = "P," + Saha.RED_BASLANGIC_X + ","
            + Saha.RED_BASLANGIC_Y + "," + Saha.RED_BASLANGIC_ACI;

    // İlk atış noktasından sonra iki rota aynı toplama, atış ve park adımlarını izler.
    private static final String UC_ATIS_DEVAMI =
            "A,3.3;I,1;F,1,P;G,-1260,-610,0;G,-1410,-610,0;B,0.5;G,-1260,-610,0;"
            + "G,-830,1420,H;I,0;A,3.3;I,1;G,-610,1280,-90;G,-610,1430,-90;B,0.5;"
            + "G,-610,1280,-90;F,0,P;G,-830,1420,H;I,0;A,3.3;S,0;G,-1460,1200,-";
    // Red: arka kenar 0 duvarında, sol kenar W çizgisinde.
    public static final String OTONOM1_PLAN =
            "N,Uc atis W;P,-387.1,-1600.3,90;S,1;V,-387,-1310,-;G,-1010,-1337,H;" + UC_ATIS_DEVAMI;
    public static final String OTONOM2_PLAN =
            "N,Uc atis;P,-1600.3,-996.7,0;S,1;V,-1260,-1190,-;G,-1010,-1337,H;" + UC_ATIS_DEVAMI;
    private static final String OTONOM1_16 =
            "N,Alt orta;P,-222.5,-1600.3,90;S,1;G,-305,-1500,-;A,2.5;S,0;G,-1220,-610,0;I,1;F,1;"
            + "G,-1430,-610,0;B,2;G,-1220,-610,0;I,0;F,0;S,1;G,-1010,1337,H;A,2.5;S,0;"
            + "G,-1480,1010,-";
    private static final String OTONOM2_16 =
            "N,Uc atis;P,-1600.3,-996.7,0;S,1;V,-1260,-1190,-;G,-1010,-1337,H;A,3.3;"
            + "I,1;F,1,P;G,-1260,-610,0;G,-1410,-610,0;B,0.5;G,-1260,-610,0;G,-830,1420,H;I,0;A,3.3;"
            + "I,1;G,-610,1280,-90;G,-610,1430,-90;B,0.5;G,-610,1280,-90;F,0,P;G,-830,1420,H;I,0;A,3.3;S,0";
    private static final String OTONOM2_15 =
            "N,Uc atis;P,-1600.3,-996.7,0;S,1;V,-1260,-1190,-;G,-1010,-1337,H;A,3.3;"
            + "I,1;F,1;G,-1260,-610,0;G,-1410,-610,0;B,0.5;V,-1090,-610,-;G,-830,1420,H;I,0;A,3.3;"
            + "I,1;G,-610,1280,-90;G,-610,1430,-90;B,0.5;G,-830,1420,H;I,0;F,0;A,3.3;S,0";
    private static final String OTONOM2_14 =
            "N,Uc atis;P,-1600.3,-996.7,0;S,1;V,-1260,-1190,-;G,-1010,-1337,H;A,3.3;"
            + "I,1;F,1;G,-1410,-620,0;B,0.7;V,-1090,-620,-;G,-830,1420,H;I,0;A,3.3;"
            + "I,1;G,-610,1430,-90;B,0.7;G,-830,1420,H;I,0;F,0;A,3.3;S,0";
    private static final String OTONOM2_13 =
            "N,Sol alt;P,-1600.3,-996.7,0;S,1;V,-1260,-1190,-;G,-1010,-1337,H;A,3.5;S,0;I,1;F,1;"
            + "G,-1410,-620,0,E,-1010,-620;B,2;G,-1220,-620,0;I,0;F,0;S,1;G,-1010,1337,H;A,3.5;S,0;"
            + "G,-1480,1010,-";
    // Garden: dönüşe köşeden çıktıktan sonra uzun yolda başla.
    public static final String OTONOM3_PLAN =
            "N,Garden;P,-222.5,-1600.3,90;S,1;G,-305,-1500,H;A,2.5;S,0;G,-1580,-1250,90;I,1;F,1;"
            + "G,-1580,-1466,90;G,-1580,-1250,90;I,0;F,0;S,1;V,-1190,-710,-;G,-1010,1337,H;A,2.5;"
            + "S,0;G,-1480,1010,-";
    // Sol Garden: ilk dönüşten önce duvardan ayrıl.
    public static final String OTONOM4_PLAN =
            "N,Sol garden;P,-1600.3,-996.7,0;S,1;V,-1260,-1190,-;G,-1010,-1337,H;A,2.5;S,0;"
            + "G,-1580,-1250,90;I,1;F,1;G,-1580,-1466,90;G,-1580,-1250,90;I,0;F,0;S,1;"
            + "V,-1190,-710,-;G,-1010,1337,H;A,2.5;S,0;G,-1480,1010,-";
    // Orta: duvardan ayrıl, üst hücreye at ve park et.
    public static final String OTONOM5_PLAN =
            "N,Orta;P,-1600.3,222.5,0;S,1;V,-1250,580,-;G,-1010,1337,H;A,2.5;S,0;"
            + "G,-1580,1096.7,0";
    // Park: dönüş yapmadan yükleme bölgesine kay.
    public static final String OTONOM6_PLAN =
            "N,Park;P,-1600.3,222.5,0;G,-1580,1096.7,0";
    // X atış: Hive köşesini dışarıdan geç.
    public static final String OTONOM7_PLAN =
            "N,X atis;P,-222.5,-1600.3,90;S,1;G,-305,-1500,H;A,2.5;S,0;V,-1250,-540;"
            + "G,-1580,1096.7,0";
    private static final String ESKI_OTONOM2_ADIMLARI =
            "S,1;G,-305,-1500,H;A,2.5;S,0;"
            + "G,-1030,-620,0;I,1;F,1;G,-1410,-620,0;B,2;G,-1220,-620,0;I,0;F,0;"
            + "V,-840,940;S,1;G,-540,1480,H;A,2.5;"
            + "G,-1510,920,0";
    // Yalnız varsayılan rotaları yükselt, sürücünün düzenlediği planları koru.
    private static final String[] PLANLAR_12 = {
        "N,Alt orta;P,-222.5,-1600.3,90;S,1;G,-305,-1500,-;A,2.5;S,0;G,-1220,-610,0;I,1;F,1;"
            + "G,-1430,-610,0;B,2;G,-1220,-610,0;I,0;F,0;V,-840,940;S,1;G,-540,1480,H;A,2.5;"
            + "G,-1530,900,0",
        "N,Sol alt;P,-1600.3,-996.7,0;S,1;G,-940,-1380,H;A,3.5;S,0;I,1;F,1;V,-1160,-620;"
            + "G,-1410,-620,0;B,2;G,-1220,-620,0;I,0;F,0;S,1;V,-1040,850;G,-940,1380,H;A,3.5;S,0;"
            + "G,-1510,920,0",
        "N,Garden;P,-222.5,-1600.3,90;S,1;G,-305,-1500,H;A,2.5;S,0;G,-1600,-1250,90;I,1;F,1;"
            + "G,-1600,-1466,90;G,-1600,-1250,90;I,0;F,0;S,1;V,-1252,760,-;G,-1137,1493,H;A,2.5;"
            + "G,-1530,900,0",
        "N,Sol garden;P,-1600.3,-996.7,0;S,1;G,-1150,-1450,H;A,2.5;S,0;G,-1600,-1250,90;I,1;"
            + "F,1;G,-1600,-1466,90;G,-1600,-1250,90;I,0;F,0;S,1;V,-1252,760,-;G,-1137,1493,H;"
            + "A,2.5;G,-1530,900,0",
        "N,Orta;P,-1600.3,222.5,0;S,1;G,-1137,1493,H;A,2.5;S,0;G,-1580,1096.7,0",
        "N,Park;P,-1600.3,222.5,0;G,-1580,1096.7,0",
        "N,X atis;P,-222.5,-1600.3,90;S,1;G,-305,-1500,H;A,2.5;S,0;V,-1250,-300;"
            + "G,-1580,1096.7,0"
    };
    public static final String VARSAYILAN_PLAN = OTONOM1_PLAN;
    /**
     * Koddaki varsayılan planların sürümü. Robottaki ayar dosyasındaki sürüm bundan küçükse
     * Otonom 1 ve 2 dosyadan değil koddan alınır (bir kez); sonra sayfadan yapılan değişiklikler
     * yine dosyada saklanır. Varsayılan planları değiştirince bu sayıyı 1 artır.
     */
    // 3: üst atış (-520,1260) -> (-520,1400), 979 mm çok yakındı
    // 4: ara noktalar azaltıldı (her duruş 0.7-2.5 sn oturma ekliyordu), flower hizalama açısı 0
    // 5: üst flower'dan toplama iptal (açık mek duvara çarpıyordu), (-840,940) geçiş noktası (V)
    // 6: atışlar ölçülen bölgenin biraz içine (alt -305,-1500; üst -540,1480)
    // 7: Otonom 3 yukarı çıkarken 4. çizgiye kadar açıyı korur (V,x,y,-)
    // 8: Otonom 1/2 flower mek'i flower'dan çıktıktan sonra (x -1220) kapatır
    // 9: Otonom 3/4 mek'i garden'dan çıktıktan sonra (y -1250) kapatır (içeride kapanınca çarpıyordu)
    // 10: Otonom 1 flower'a 3 cm daha yakın (x -1400 -> -1430)
    // 11: yalnız eski varsayılan Otonom 2'yi daha kısa rotaya geçir.
    // 12: Otonom 2'de her iki besleme süresi 3,5 sn.
    // 13: duvardan açılma, sürüş sırasında dönüş ve Flower yaklaşımı.
    // 14: Otonom 2'de iki Flower'dan topla ve üç seri at.
    // 15: Her Flower önünde hizalanıp son 150 mm boyunca düz geri git.
    public static final int PLAN_SURUMU = 17;
    /** otoPlanlar[0] = Otonom 1 ... */
    public static final String[] otoPlanlar = new String[OTONOM_SAYISI];
    static {
        otoPlanlar[0] = OTONOM1_PLAN;
        otoPlanlar[1] = OTONOM2_PLAN;
        otoPlanlar[2] = OTONOM3_PLAN;
        otoPlanlar[3] = OTONOM4_PLAN;
        otoPlanlar[4] = OTONOM5_PLAN;
        otoPlanlar[5] = OTONOM6_PLAN;
        otoPlanlar[6] = OTONOM7_PLAN;
        for (int i = 7; i < OTONOM_SAYISI; i++) {
            otoPlanlar[i] = "N,Otonom " + (i + 1) + ";" + VARSAYILAN_BASLANGIC;
        }
    }

    /** Otonom 3'ün ilk hali (garden'da yana süpürüyordu); kayıtlıysa yenisiyle değişir. */
    private static final String ESKI_GARDEN_PARCA = "G,-1600,-1466,90;G,-1300,-1466,90;B,0.5;G,-1300,-1250,90;F,0;";

    /** Otonom 3'ün ikinci hali (ikinci atış başlangıcın yanındaydı). */
    private static final String ESKI_GARDEN_ATIS = "F,0;S,1;G,-310,-1450,H;A,2.5;V,-1100,-500";

    private static String v0(java.util.Properties p, int i) {
        String v = p.getProperty("otoPlan" + (i + 1));
        return v == null ? "" : v.trim();
    }

    /** Planda ad (N) ve başlangıç (P) dışında hiç adım yoksa true. */
    static boolean bosPlan(String p) {
        for (String s : p.split(";")) {
            String t = s.trim();
            if (t.length() == 0) continue;
            char c = Character.toUpperCase(t.charAt(0));
            if (c != 'N' && c != 'P') return false;
        }
        return true;
    }

    /** Plan metninden izin verilmeyen karakterleri atar. */
    public static String planTemizle(String p) {
        if (p == null) return "";
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < p.length() && sb.length() < 4000; i++) {
            char c = p.charAt(i);
            if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z')
                    || c == '.' || c == ',' || c == ';' || c == '-' || c == '+' || c == ' ' || c == '_') {
                sb.append(c);
            } else if (c == '\n') {
                sb.append(';');
            }
        }
        return sb.toString();
    }

    /** Enkoderli bir test OpMode'u çalışırken sayfada PID kutularını göstermek için. */
    public static volatile boolean pidAyarlariniGoster = false;

    private static final File AYAR_DOSYASI = new File("/sdcard/FIRST/pc_ayarlar.properties");
    private static volatile boolean otoFIstegi = false;

    // ==================================================================
    // Klavye durumu
    // ==================================================================

    private static volatile String basiliTuslar = ",";
    private static final ConcurrentLinkedQueue<String> basilanTuslar = new ConcurrentLinkedQueue<String>();
    private static volatile long sonKomutZamani = 0;
    private static volatile String durumMetni = "";

    private static volatile OpModeManagerImpl opModeManager;
    private static volatile FtcEventLoop olayDongusu;
    private static volatile boolean calisiyor = false;
    private static volatile boolean ayarlarYuklendi = false;
    private static volatile int aktifPort = 0;

    // ==================================================================
    // Robot açılışı
    // ==================================================================

    @OnCreateEventLoop
    public static void baslat(Context context, FtcEventLoop eventLoop) {
        opModeManager = eventLoop.getOpModeManager();
        olayDongusu = eventLoop;
        // Ayarlar sunucu kapalıyken de (maçta) yüklensin.
        if (!ayarlarYuklendi) {
            ayarlarYuklendi = true;
            ayarlariYukle();
        }
        if (!SUNUCU_ACIK || calisiyor) {
            return;
        }
        calisiyor = true;

        // OnBot Java yeniden derlenince bu sınıf yeni bir kopya olarak yüklenir ama eski
        // kopyanın sunucusu çalışmaya devam eder ve portu tutar. Eski sunucuyu kapatmak
        // için ortak bir yer (System özellikleri) kullanıyoruz: her yeni kopya kendi
        // "nesil" numarasını yazar, eski döngü numaranın değiştiğini görünce durur.
        final Object nesil = new Object();
        System.getProperties().put(NESIL_ANAHTARI, nesil);
        Object eskiSoket = System.getProperties().get(SOKET_ANAHTARI);
        if (eskiSoket instanceof ServerSocket) {
            try {
                ((ServerSocket) eskiSoket).close();
            } catch (IOException ignored) {
            }
        }

        Thread t = new Thread(new Runnable() {
            @Override
            public void run() {
                sunucuDongusu(nesil);
            }
        }, "PcKontrol");
        t.setDaemon(true);
        t.start();
    }

    // ==================================================================
    // OpMode'ların kullandığı arayüz
    // ==================================================================

    /** Sayfadan son komut ne kadar önce geldi (ms). */
    public static long komutYasiMs() {
        return System.currentTimeMillis() - sonKomutZamani;
    }

    public static boolean komutTaze() {
        return komutYasiMs() < KOMUT_ZAMAN_ASIMI_MS;
    }

    /** Tuş şu an basılı mı? Örnek kodlar: "KeyW", "ArrowUp", "Shift". */
    public static boolean basili(String kod) {
        return komutTaze() && basiliTuslar.contains("," + kod + ",");
    }

    /** Yeni basılan tuşları sırayla verir (aç/kapa tuşları için); yoksa null. */
    public static String sonrakiBasilan() {
        return basilanTuslar.poll();
    }

    public static void basilanlariTemizle() {
        basilanTuslar.clear();
    }

    /** Sayfadaki "Otomatik F" düğmesine basıldı mı (bir kez okunur). */
    /** Sayfadan gelen odometri komutunu bir kez verir; yoksa null. */
    public static String odoKomutAl() {
        String k = odoKomut;
        odoKomut = null;
        return k;
    }

    public static boolean otoFIstegiAl() {
        boolean v = otoFIstegi;
        otoFIstegi = false;
        return v;
    }

    /** İki shooter'ın hedefini birlikte değiştirir. */
    public static void hedefRpmDegistir(double fark) {
        hedefRpm = Math.max(0, Math.min(7000, hedefRpm + fark));
        hedefRpm2 = Math.max(0, Math.min(7000, hedefRpm2 + fark));
        ayarlariKaydet();
    }

    /** Sadece 1. shooter'ın (port 1) hedefini değiştirir. */
    public static void hedefRpm1Degistir(double fark) {
        hedefRpm = Math.max(0, Math.min(7000, hedefRpm + fark));
        ayarlariKaydet();
    }

    /** Sadece 2. shooter'ın (port 0) hedefini değiştirir. */
    public static void hedefRpm2Degistir(double fark) {
        hedefRpm2 = Math.max(0, Math.min(7000, hedefRpm2 + fark));
        ayarlariKaydet();
    }

    public static void durumYaz(String metin) {
        durumMetni = metin;
    }

    // ==================================================================
    // Ayar dosyası
    // ==================================================================

    public static synchronized void ayarlariKaydet() {
        try {
            Properties p = new Properties();
            p.setProperty("hedefRpm", String.valueOf(hedefRpm));
            p.setProperty("hedefRpm2", String.valueOf(hedefRpm2));
            p.setProperty("kP", String.valueOf(kP));
            p.setProperty("kI", String.valueOf(kI));
            p.setProperty("kD", String.valueOf(kD));
            p.setProperty("kF", String.valueOf(kF));
            p.setProperty("kF2", String.valueOf(kF2));
            p.setProperty("hazirTolerans", String.valueOf(hazirTolerans));
            p.setProperty("sabitNoktaRpm", String.valueOf(sabitNoktaRpm));
            p.setProperty("sabitRpmSurumu", String.valueOf(SABIT_RPM_SURUMU));
            p.setProperty("toleransSurumu", String.valueOf(TOLERANS_AYAR_SURUMU));
            p.setProperty("nisanTolerans", String.valueOf(nisanTolerans));
            p.setProperty("dususEsigi", String.valueOf(dususEsigi));
            p.setProperty("hizlanmaSuresi", String.valueOf(hizlanmaSuresi));
            p.setProperty("beslemeSuresi", String.valueOf(beslemeSuresi));
            p.setProperty("toparlanmaSuresi", String.valueOf(toparlanmaSuresi));
            p.setProperty("intakeGucu", String.valueOf(intakeGucu));
            p.setProperty("feederGucu", String.valueOf(feederGucu));
            p.setProperty("shooterAkimSiniri", String.valueOf(shooterAkimSiniri));
            p.setProperty("odoKp", String.valueOf(odoKp));
            p.setProperty("odoKd", String.valueOf(odoKd));
            p.setProperty("odoKs", String.valueOf(odoKs));
            p.setProperty("odoIvme", String.valueOf(odoIvme));
            p.setProperty("teleIvme", String.valueOf(teleIvme));
            p.setProperty("teleDonusIvme", String.valueOf(teleDonusIvme));
            p.setProperty("teleDonusOrani", String.valueOf(teleDonusOrani));
            p.setProperty("teleDonusEgri", String.valueOf(teleDonusEgri));
            p.setProperty("teleCubukOluBolgesi", String.valueOf(teleCubukOluBolgesi));
            p.setProperty("kilitKp", String.valueOf(kilitKp));
            p.setProperty("kilitKd", String.valueOf(kilitKd));
            p.setProperty("kilitMaxGuc", String.valueOf(kilitMaxGuc));
            p.setProperty("odoYanKp", String.valueOf(odoYanKp));
            p.setProperty("odoMaxHiz", String.valueOf(odoMaxHiz));
            p.setProperty("aciKp", String.valueOf(aciKp));
            p.setProperty("aciKd", String.valueOf(aciKd));
            p.setProperty("aciKi", String.valueOf(aciKi));
            p.setProperty("odoFren", String.valueOf(odoFren));
            for (int i = 0; i < OTONOM_SAYISI; i++) {
                p.setProperty("otoPlan" + (i + 1), otoPlanlar[i]);
            }
            p.setProperty("planSurumu", String.valueOf(PLAN_SURUMU));
            p.setProperty("shooterSurumu", String.valueOf(SHOOTER_AYAR_SURUMU));
            p.setProperty("flowerAcikDerece", String.valueOf(flowerAcik));
            p.setProperty("flowerAcilisDerece", String.valueOf(flowerAcilis));
            p.setProperty("flowerKapaliDerece", String.valueOf(flowerKapali));
            p.setProperty("flowerSure", String.valueOf(flowerSure));
            p.setProperty("flowerSurumu", String.valueOf(FLOWER_AYAR_SURUMU));
            // Önce geçici dosyaya yaz, sonra adını değiştir: yazarken güç kesilirse eski
            // ayarlar (PID, otonom planları) bozulmadan kalır.
            File gecici = new File(AYAR_DOSYASI.getPath() + ".tmp");
            FileOutputStream out = new FileOutputStream(gecici);
            try {
                p.store(out, "PC Kontrol shooter ayarlari");
                out.flush();
                out.getFD().sync();
            } finally {
                out.close();
            }
            if (!gecici.renameTo(AYAR_DOSYASI)) {
                throw new IOException("gecici dosya yeniden adlandirilamadi: " + gecici);
            }
        } catch (Exception e) {
            RobotLog.ww("PcKontrol", "ayarlar kaydedilemedi: %s", e.toString());
        }
    }

    private static synchronized void ayarlariYukle() {
        if (!AYAR_DOSYASI.exists()) {
            return;
        }
        try {
            Properties p = new Properties();
            FileInputStream in = new FileInputStream(AYAR_DOSYASI);
            p.load(in);
            in.close();
            boolean eskiShooter = oku(p, "shooterSurumu", 0) < SHOOTER_AYAR_SURUMU;
            if (!eskiShooter) {
                hedefRpm = oku(p, "hedefRpm", hedefRpm);
                hedefRpm2 = oku(p, "hedefRpm2", hedefRpm2);
            }
            boolean eskiTolerans = oku(p, "toleransSurumu", 0) < TOLERANS_AYAR_SURUMU;
            if (!eskiShooter && !eskiTolerans) {
                hazirTolerans = oku(p, "hazirTolerans", hazirTolerans);
            }
            if (oku(p, "sabitRpmSurumu", 0) >= SABIT_RPM_SURUMU) {
                sabitNoktaRpm = oku(p, "sabitNoktaRpm", sabitNoktaRpm);
            }
            nisanTolerans = oku(p, "nisanTolerans", nisanTolerans);
            kP = oku(p, "kP", kP);
            kI = oku(p, "kI", kI);
            kD = oku(p, "kD", kD);
            kF = oku(p, "kF", kF);
            kF2 = oku(p, "kF2", kF2);
            dususEsigi = oku(p, "dususEsigi", dususEsigi);
            hizlanmaSuresi = oku(p, "hizlanmaSuresi", hizlanmaSuresi);
            beslemeSuresi = oku(p, "beslemeSuresi", beslemeSuresi);
            toparlanmaSuresi = oku(p, "toparlanmaSuresi", toparlanmaSuresi);
            // Eski sürümdeki "beslemeIntakeGucu" kaydı varsa onu başlangıç değeri al.
            if (!eskiShooter) {
                intakeGucu = oku(p, "intakeGucu", oku(p, "beslemeIntakeGucu", intakeGucu));
                feederGucu = oku(p, "feederGucu", feederGucu);
            }
            shooterAkimSiniri = oku(p, "shooterAkimSiniri", shooterAkimSiniri);
            odoKp = oku(p, "odoKp", odoKp);
            odoKd = oku(p, "odoKd", odoKd);
            odoKs = oku(p, "odoKs", odoKs);
            odoIvme = sinirla(sayi(p.getProperty("odoIvme"), odoIvme), 0.2, Sase.TEK_TEKER_ARTIS);
            teleIvme = sinirla(sayi(p.getProperty("teleIvme"), teleIvme), 0.3, Sase.TEK_TEKER_ARTIS);
            teleDonusIvme = sinirla(sayi(p.getProperty("teleDonusIvme"), teleDonusIvme), 0.3, Sase.TEK_TEKER_ARTIS);
            teleDonusOrani = oku(p, "teleDonusOrani", teleDonusOrani);
            teleDonusEgri = oku(p, "teleDonusEgri", teleDonusEgri);
            teleCubukOluBolgesi = cubukOluBolgesiniSinirla(oku(p, "teleCubukOluBolgesi", teleCubukOluBolgesi));
            kilitKp = oku(p, "kilitKp", kilitKp);
            kilitKd = oku(p, "kilitKd", kilitKd);
            kilitMaxGuc = oku(p, "kilitMaxGuc", kilitMaxGuc);
            odoYanKp = oku(p, "odoYanKp", odoYanKp);
            odoMaxHiz = oku(p, "odoMaxHiz", odoMaxHiz);
            aciKp = oku(p, "aciKp", aciKp);
            aciKd = oku(p, "aciKd", aciKd);
            aciKi = oku(p, "aciKi", aciKi);
            odoFren = oku(p, "odoFren", odoFren);
            // Dosyadaki planlar koddaki varsayılanlardan eskiyse Otonom 1 ve 2 koddan gelir.
            double planSurumu = oku(p, "planSurumu", 0);
            boolean eskiPlanlar = planSurumu < 10;
            for (int i = 0; i < OTONOM_SAYISI; i++) {
                if (eskiPlanlar && i < 2) continue;
                if (eskiPlanlar && i == 2 && v0(p, i).startsWith("N,Garden;")) continue;   // eski Garden planı
                if (eskiPlanlar && i == 3 && v0(p, i).startsWith("N,Sol garden;")) continue;   // eski Sol garden
                String v = p.getProperty("otoPlan" + (i + 1));
                if (i == 1 && planSurumu < 11 && otonom2Eslesiyor(v, ESKI_OTONOM2_ADIMLARI)) continue;
                if (i == 1 && planSurumu < 12
                        && PLANLAR_12[1].replace("A,3.5;", "A,2.5;").equals(standartPlan(v))) continue;
                if (planSurumu < 13 && PLANLAR_12[i].equals(standartPlan(v))) continue;
                if (i == 1 && planSurumu < 14 && OTONOM2_13.equals(standartPlan(v))) continue;
                if (planSurumu < 17 && ((i == 0 && OTONOM1_16.equals(standartPlan(v)))
                        || (i == 1 && OTONOM2_16.equals(standartPlan(v))))) continue;
                if (i == 1 && planSurumu < 16 && OTONOM2_15.equals(standartPlan(v))) continue;
                if (i == 1 && planSurumu < 15 && OTONOM2_14.equals(standartPlan(v))) continue;
                // Dosyadaki plan boşsa (adımı yok) koddaki varsayılan kalır (ör. yeni Otonom 3).
                // Otonom 3'ün ilk (yana süpüren) hali kayıtlıysa yenisi gelsin.
                if (v != null && !(i >= 2 && bosPlan(v))
                        && !(i == 2 && (v.contains(ESKI_GARDEN_PARCA) || v.contains(ESKI_GARDEN_ATIS)))) {
                    otoPlanlar[i] = planTemizle(v);
                }
            }
            double flowerSurum = oku(p, "flowerSurumu", 0);
            boolean eskiFlower = flowerSurum < FLOWER_AYAR_SURUMU;
            if (!eskiFlower) {
                flowerAcik = oku(p, "flowerAcikDerece", flowerAcik);
                flowerKapali = oku(p, "flowerKapaliDerece", flowerKapali);
                // Eski dosyada açılış yok: kayıtlı açık - kapalı farkı açılış olur.
                flowerAcilis = oku(p, "flowerAcilisDerece", flowerAcik - flowerKapali);
            } else {
                flowerKapali = FlowerMek.MIN_ACI;
                flowerAcilis = FlowerMek.MAX_ACI - FlowerMek.MIN_ACI;
            }
            flowerAcikHesapla();
            flowerSure = oku(p, "flowerSure", flowerSure);
            if (planSurumu < PLAN_SURUMU || eskiShooter || eskiFlower || eskiTolerans) {
                ayarlariKaydet();   // yeni planlar / shooter değerleri ve sürüm dosyaya yazılsın (bir kez)
            }
        } catch (Exception e) {
            RobotLog.ww("PcKontrol", "ayarlar okunamadi: %s", e.toString());
        }
    }

    private static String standartPlan(String plan) {
        if (plan == null) return "";
        return plan.replace(VARSAYILAN_BASLANGIC + ";", "P,-1600.3,-996.7,0;")
                .replace("G,-1580,1097,0", "G,-1580,1096.7,0");
    }

    private static boolean otonom2Eslesiyor(String plan, String adimlar) {
        return ("N,Sol alt;" + VARSAYILAN_BASLANGIC + ";" + adimlar).equals(plan)
                || ("N,Sol alt;P,-1600.3,-996.7,0;" + adimlar).equals(plan);
    }

    private static double oku(Properties p, String ad, double varsayilan) {
        try {
            return Double.parseDouble(p.getProperty(ad, String.valueOf(varsayilan)));
        } catch (NumberFormatException e) {
            return varsayilan;
        }
    }

    // ==================================================================
    // HTTP sunucusu
    // ==================================================================

    private static final String NESIL_ANAHTARI = "PcKontrol.nesil";
    private static final String SOKET_ANAHTARI = "PcKontrol.soket";

    private static boolean guncelNesil(Object nesil) {
        return System.getProperties().get(NESIL_ANAHTARI) == nesil;
    }

    private static void sunucuDongusu(Object nesil) {
        int i = 0;
        // Eski kopyanın portu bırakması için kısa bir süre tanı.
        try {
            Thread.sleep(500);
        } catch (InterruptedException ie) {
            return;
        }
        while (guncelNesil(nesil)) {
            int port = PORTLAR[i % PORTLAR.length];
            try {
                ServerSocket sunucu = new ServerSocket();
                sunucu.setReuseAddress(true);
                sunucu.bind(new java.net.InetSocketAddress(port));
                System.getProperties().put(SOKET_ANAHTARI, sunucu);
                aktifPort = port;
                RobotLog.ii("PcKontrol", "http://192.168.43.1:%d adresinde calisiyor", port);
                while (guncelNesil(nesil)) {
                    final Socket s = sunucu.accept();
                    Thread t = new Thread(new Runnable() {
                        @Override
                        public void run() {
                            istekIsle(s);
                        }
                    }, "PcKontrolIstek");
                    t.setDaemon(true);
                    t.start();
                }
                sunucu.close();
            } catch (IOException e) {
                if (!guncelNesil(nesil)) {
                    return; // yeni kopya devraldı
                }
                RobotLog.ww("PcKontrol", "port %d acilamadi: %s", port, e.toString());
                i++;
                try {
                    Thread.sleep(1000);
                } catch (InterruptedException ie) {
                    return;
                }
            }
        }
    }

    private static void istekIsle(Socket soket) {
        try {
            soket.setSoTimeout(2000);
            BufferedReader in = new BufferedReader(new InputStreamReader(soket.getInputStream(), "UTF-8"));
            String ilkSatir = in.readLine();
            if (ilkSatir == null) {
                soket.close();
                return;
            }
            String satir;
            while ((satir = in.readLine()) != null && satir.length() > 0) {
                // başlıkları atla
            }
            String[] parcalar = ilkSatir.split(" ");
            String hedef = parcalar.length > 1 ? parcalar[1] : "/";
            String yol = hedef;
            Map<String, String> q = new HashMap<String, String>();
            int soru = hedef.indexOf('?');
            if (soru >= 0) {
                yol = hedef.substring(0, soru);
                for (String cift : hedef.substring(soru + 1).split("&")) {
                    int esit = cift.indexOf('=');
                    if (esit > 0) {
                        q.put(URLDecoder.decode(cift.substring(0, esit), "UTF-8"),
                                URLDecoder.decode(cift.substring(esit + 1), "UTF-8"));
                    }
                }
            }

            String json = "application/json; charset=utf-8";
            if ("OPTIONS".equals(parcalar[0])) {
                // Bilgisayardaki otonom-planlayici.html başka bir adresten istek atar;
                // tarayıcının ön kontrolüne izin ver (komut çalıştırılmaz).
                String cevap = "HTTP/1.1 204 No Content\r\nAccess-Control-Allow-Origin: *\r\n"
                        + "Access-Control-Allow-Methods: GET\r\nAccess-Control-Allow-Headers: *\r\n"
                        + "Access-Control-Allow-Private-Network: true\r\nContent-Length: 0\r\n"
                        + "Connection: close\r\n\r\n";
                OutputStream out = soket.getOutputStream();
                out.write(cevap.getBytes("UTF-8"));
                out.flush();
                soket.close();
                return;
            }
            if (yol.equals("/")) {
                gonder(soket, "200 OK", "text/html; charset=utf-8", AtisNoktaSayfa.sayfa());
            } else if (yol.equals("/drive")) {
                klavyeKomutu(q);
                gonder(soket, "200 OK", json, durumJson());
            } else if (yol.equals("/odo")) {
                // /odo?komut=git&mesafe=100&yon=ileri  |  komut=don&aci=90  |  komut=dur  |  komut=sifirla
                String k = q.get("komut");
                if (q.containsKey("mesafe")) odoMesafeCm = sinirla(sayi(q.get("mesafe"), odoMesafeCm), 1, 360);
                if (q.containsKey("aci")) odoAciDerece = sinirla(sayi(q.get("aci"), odoAciDerece), -360, 360);
                String y = q.get("yon");
                if ("ileri".equals(y) || "geri".equals(y) || "sol".equals(y) || "sag".equals(y)) odoYon = y;
                if ("git".equals(k) || "don".equals(k) || "dur".equals(k) || "sifirla".equals(k)) odoKomut = k;
                gonder(soket, "200 OK", json, durumJson());
            } else if (yol.equals("/set")) {
                ayarKomutu(q);
                gonder(soket, "200 OK", json, durumJson());
            } else if (yol.equals("/opmode")) {
                String hata = opModeKomutu(q);
                gonder(soket, "200 OK", json, hata == null ? durumJson() : hataJson(hata));
            } else if (yol.equals("/config")) {
                gonder(soket, "200 OK", json, konfigKomutu(q));
            } else if (yol.equals("/restart")) {
                String hata = robotuYenidenBaslat();
                gonder(soket, "200 OK", json, hata == null ? "{\"ok\":true}" : hataJson(hata));
            } else if (yol.equals("/state")) {
                gonder(soket, "200 OK", json, durumJson());
            } else if (yol.equals("/atis")) {
                // Atış noktası testi kartı: /atis (durum) | /atis?komut=git&x=..&y=.. | ... (AtisNoktaTesti)
                gonder(soket, "200 OK", json, AtisNoktaTesti.komut(q));
            } else if (yol.equals("/saha.jpg")) {
                gonderBayt(soket, "image/jpeg", SahaResmi.jpeg());
            } else if (yol.equals("/kayitlar")) {
                // Maç kayıtları listesi + özet (mac-analiz.html okur)
                gonder(soket, "200 OK", json, kayitlarJson());
            } else if (yol.equals("/kayit")) {
                // /kayit?ad=0007_RED_Otonom1.csv  -> CSV içeriği
                String ad = q.get("ad");
                File f = MacKaydi.gecerliDosyaAdi(ad) ? new File(MacKaydi.KLASOR, ad) : null;
                if (f != null && f.isFile()) {
                    gonder(soket, "200 OK", "text/csv; charset=utf-8", dosyaOku(f));
                } else {
                    gonder(soket, "404 Not Found", "text/plain", "kayit bulunamadi");
                }
            } else if (yol.equals("/akimlar")) {
                // Akım kayıtları listesi + özet ("Robota Kod At" > "Kayitlari Indir" okur)
                gonder(soket, "200 OK", json, klasorJson(AkimKaydi.KLASOR, AkimKaydi.OZET));
            } else if (yol.equals("/akim")) {
                // /akim?ad=0003_Red_TeleOp.csv  -> CSV içeriği
                String ad = q.get("ad");
                File f = MacKaydi.gecerliDosyaAdi(ad) ? new File(AkimKaydi.KLASOR, ad) : null;
                if (f != null && f.isFile()) {
                    gonder(soket, "200 OK", "text/csv; charset=utf-8", dosyaOku(f));
                } else {
                    gonder(soket, "404 Not Found", "text/plain", "kayit bulunamadi");
                }
            } else {
                gonder(soket, "404 Not Found", "text/plain", "bulunamadi");
            }
            soket.close();
        } catch (Exception e) {
            RobotLog.ww("PcKontrol", "istek hatasi: %s", e.toString());
            try {
                soket.close();
            } catch (IOException ignored) {
            }
        }
    }

    /** /drive?h=KeyW,KeyA&p=KeyI   h: basılı tuşlar, p: son istekten beri yeni basılanlar */
    private static void klavyeKomutu(Map<String, String> q) {
        String h = q.get("h");
        basiliTuslar = "," + (h == null ? "" : h) + ",";
        String p = q.get("p");
        if (p != null && p.length() > 0) {
            for (String tus : p.split(",")) {
                if (tus.length() > 0 && basilanTuslar.size() < 50) {
                    basilanTuslar.add(tus);
                }
            }
        }
        sonKomutZamani = System.currentTimeMillis();

        // Bilgisayara takılı gamepad (tarayıcının Gamepad API'si ile okunur).
        // gp=1&lx=..&ly=..&rx=..&ry=..&lt=..&rt=..&b=<basılı tuş bit maskesi>
        if ("1".equals(q.get("gp"))) {
            gpLx = sinirla(sayi(q.get("lx"), 0), -1, 1);
            gpLy = sinirla(sayi(q.get("ly"), 0), -1, 1);
            gpRx = sinirla(sayi(q.get("rx"), 0), -1, 1);
            gpRy = sinirla(sayi(q.get("ry"), 0), -1, 1);
            gpLt = sinirla(sayi(q.get("lt"), 0), 0, 1);
            gpRt = sinirla(sayi(q.get("rt"), 0), 0, 1);
            int maske = (int) sayi(q.get("b"), 0);
            synchronized (PcKontrol.class) {
                gpYeniBasilan |= maske & ~gpMaske;
                gpMaske = maske;
            }
            gpZamani = System.currentTimeMillis();
        }
    }

    // ==================================================================
    // Bilgisayara takılı gamepad
    // ==================================================================

    /** Tarayıcının "standard" gamepad düzenindeki tuş numaraları. */
    public static final int GP_CARPI = 0, GP_DAIRE = 1, GP_KARE = 2, GP_UCGEN = 3,
            GP_L1 = 4, GP_R1 = 5, GP_L2 = 6, GP_R2 = 7, GP_SHARE = 8, GP_OPTIONS = 9,
            GP_SOL_CUBUK = 10, GP_SAG_CUBUK = 11, GP_YUKARI = 12, GP_ASAGI = 13, GP_SOL = 14, GP_SAG = 15;

    public static volatile double gpLx, gpLy, gpRx, gpRy, gpLt, gpRt;
    private static volatile int gpMaske = 0;
    private static int gpYeniBasilan = 0;
    private static volatile long gpZamani = 0;

    /** Sayfa son 300 ms içinde gamepad verisi gönderdi mi. */
    public static boolean pcGamepadTaze() {
        return System.currentTimeMillis() - gpZamani < KOMUT_ZAMAN_ASIMI_MS;
    }

    /** Sayfadan en son gamepad verisi kaç ms önce geldi. */
    public static long pcGamepadYasiMs() {
        return System.currentTimeMillis() - gpZamani;
    }

    public static boolean gpBasili(int tus) {
        return pcGamepadTaze() && (gpMaske & (1 << tus)) != 0;
    }

    /** Tuş son okumadan beri yeni basıldıysa true (bir kez). */
    public static synchronized boolean gpBasildi(int tus) {
        int bit = 1 << tus;
        boolean v = (gpYeniBasilan & bit) != 0;
        gpYeniBasilan &= ~bit;
        return v;
    }

    public static synchronized void gpBasilanlariTemizle() {
        gpYeniBasilan = 0;
    }

    /** /set?rpm=..&kp=..&ki=..&kd=..&kf=..&hazir=..&dusus=..&hs=..&bs=..&ts=..&autof=1 */
    private static void ayarKomutu(Map<String, String> q) {
        if (q.containsKey("rpm")) hedefRpm = sinirla(sayi(q.get("rpm"), hedefRpm), 0, 7000);
        if (q.containsKey("rpm2")) hedefRpm2 = sinirla(sayi(q.get("rpm2"), hedefRpm2), 0, 7000);
        if (q.containsKey("kp")) kP = Math.max(0, sayi(q.get("kp"), kP));
        if (q.containsKey("ki")) kI = Math.max(0, sayi(q.get("ki"), kI));
        if (q.containsKey("kd")) kD = Math.max(0, sayi(q.get("kd"), kD));
        if (q.containsKey("kf")) kF = Math.max(0, sayi(q.get("kf"), kF));
        if (q.containsKey("kf2")) kF2 = Math.max(0, sayi(q.get("kf2"), kF2));
        if (q.containsKey("snr")) sabitNoktaRpm = sinirla(sayi(q.get("snr"), sabitNoktaRpm), 0, 7000);
        if (q.containsKey("hazir")) hazirTolerans = Math.max(1, sayi(q.get("hazir"), hazirTolerans));
        if (q.containsKey("nt")) nisanTolerans = sinirla(sayi(q.get("nt"), nisanTolerans), 0.5, 10);
        if (q.containsKey("dusus")) dususEsigi = Math.max(1, sayi(q.get("dusus"), dususEsigi));
        if (q.containsKey("hs")) hizlanmaSuresi = sinirla(sayi(q.get("hs"), hizlanmaSuresi), 0, 10);
        if (q.containsKey("bs")) beslemeSuresi = sinirla(sayi(q.get("bs"), beslemeSuresi), 0.05, 10);
        if (q.containsKey("ts")) toparlanmaSuresi = sinirla(sayi(q.get("ts"), toparlanmaSuresi), 0, 10);
        if (q.containsKey("ig")) intakeGucu = sinirla(sayi(q.get("ig"), intakeGucu), 0, 1);
        if (q.containsKey("fg")) feederGucu = sinirla(sayi(q.get("fg"), feederGucu), 0, 1);
        if (q.containsKey("sa")) shooterAkimSiniri = sinirla(sayi(q.get("sa"), shooterAkimSiniri), 0, 15);
        if (q.containsKey("okp")) odoKp = sinirla(sayi(q.get("okp"), odoKp), 0, 0.05);
        if (q.containsKey("okd")) odoKd = sinirla(sayi(q.get("okd"), odoKd), 0, 0.01);
        if (q.containsKey("oks")) odoKs = sinirla(sayi(q.get("oks"), odoKs), 0, 0.3);
        if (q.containsKey("oiv")) odoIvme = sinirla(sayi(q.get("oiv"), odoIvme), 0.2, Sase.TEK_TEKER_ARTIS);
        if (q.containsKey("tiv")) teleIvme = sinirla(sayi(q.get("tiv"), teleIvme), 0.3, Sase.TEK_TEKER_ARTIS);
        if (q.containsKey("tdi")) teleDonusIvme = sinirla(sayi(q.get("tdi"), teleDonusIvme), 0.3, Sase.TEK_TEKER_ARTIS);
        if (q.containsKey("tdo")) teleDonusOrani = sinirla(sayi(q.get("tdo"), teleDonusOrani), 0.1, 1);
        if (q.containsKey("kkp")) kilitKp = sinirla(sayi(q.get("kkp"), kilitKp), 0, 0.1);
        if (q.containsKey("kkd")) kilitKd = sinirla(sayi(q.get("kkd"), kilitKd), 0, 0.05);
        if (q.containsKey("kmx")) kilitMaxGuc = sinirla(sayi(q.get("kmx"), kilitMaxGuc), 0, 1);
        if (q.containsKey("tde")) teleDonusEgri = sinirla(sayi(q.get("tde"), teleDonusEgri), 1, 4);
        if (q.containsKey("tob")) teleCubukOluBolgesi = cubukOluBolgesiniSinirla(sayi(q.get("tob"), teleCubukOluBolgesi));
        if (q.containsKey("oyk")) odoYanKp = sinirla(sayi(q.get("oyk"), odoYanKp), 0, 0.05);
        if (q.containsKey("omax")) odoMaxHiz = sinirla(sayi(q.get("omax"), odoMaxHiz), 0.05, 1);
        if (q.containsKey("akp")) aciKp = sinirla(sayi(q.get("akp"), aciKp), 0, 0.2);
        if (q.containsKey("akd")) aciKd = sinirla(sayi(q.get("akd"), aciKd), 0, 0.05);
        if (q.containsKey("aki")) aciKi = sinirla(sayi(q.get("aki"), aciKi), 0, 0.05);
        if (q.containsKey("ofr")) odoFren = sinirla(sayi(q.get("ofr"), odoFren), 0, 10000);
        for (int i = 0; i < OTONOM_SAYISI; i++) {
            if (q.containsKey("plan" + (i + 1))) {
                otoPlanlar[i] = planTemizle(q.get("plan" + (i + 1)));
            }
        }
        if (q.containsKey("flk")) flowerKapali = FlowerMek.sinirla(sayi(q.get("flk"), flowerKapali));
        if (q.containsKey("flo")) flowerAcilis = sinirla(sayi(q.get("flo"), flowerAcilis), -FlowerMek.TAM_ACI, FlowerMek.TAM_ACI);
        if (q.containsKey("fla") && !q.containsKey("flo")) {   // eski sayfa: açık açı yazıldıysa açılışa çevir
            flowerAcilis = sayi(q.get("fla"), flowerAcik) - flowerKapali;
        }
        flowerAcikHesapla();
        if (q.containsKey("fls")) flowerSure = sinirla(sayi(q.get("fls"), flowerSure), 0, 5);
        if ("1".equals(q.get("autof"))) otoFIstegi = true;
        ayarlariKaydet();
    }

    private static String opModeKomutu(Map<String, String> q) {
        OpModeManagerImpl mgr = opModeManager;
        if (mgr == null) {
            return "Robot hazir degil";
        }
        String islem = q.get("action");
        if ("init".equals(islem)) {
            String ad = q.get("name");
            if (ad == null || ad.length() == 0) {
                return "OpMode secilmedi";
            }
            mgr.initOpMode(ad);
        } else if ("start".equals(islem)) {
            mgr.startActiveOpMode();
        } else if ("stop".equals(islem)) {
            basiliTuslar = ",";
            OpMode aktif = mgr.getActiveOpMode();
            if (aktif != null) {
                aktif.requestOpModeStop();
            }
        } else {
            return "Bilinmeyen islem";
        }
        return null;
    }

    /**
     * Driver Station'daki "Restart Robot" ile aynı: donanımı ve aktif konfigürasyonu
     * yeniden yükler, hata durumunu temizler. Sunucu çalışmaya devam eder.
     */
    private static String robotuYenidenBaslat() {
        FtcEventLoop dongu = olayDongusu;
        if (dongu == null) {
            return "Robot hazir degil";
        }
        try {
            basiliTuslar = ",";
            dongu.processCommand(new Command(CommandList.CMD_RESTART_ROBOT));
            return null;
        } catch (Exception e) {
            return "Yeniden baslatilamadi: " + e;
        }
    }

    /**
     * /config               -> dosyaları ve aktif olanı listeler
     * /config?write=1       -> KONFIG_XML'i yazar ve aktif yapar
     * /config?activate=Ad   -> o dosyayı aktif yapar
     * Değişiklik robot kapatılıp açılınca geçerli olur.
     */
    private static String konfigKomutu(Map<String, String> q) {
        RobotConfigFileManager mgr = new RobotConfigFileManager();
        String mesaj = "";
        try {
            if ("1".equals(q.get("write"))) {
                File dosya = RobotConfigFileManager.getFullPath(KONFIG_ADI);
                FileOutputStream out = new FileOutputStream(dosya);
                out.write(KONFIG_XML.getBytes("UTF-8"));
                out.flush();
                out.getFD().sync();
                out.close();
                if (dosya.length() == 0) {
                    return hataJson("Konfigurasyon dosyasi yazilamadi (0 bayt): " + dosya);
                }
                q.put("activate", KONFIG_ADI);
                mesaj = KONFIG_ADI + " yazildi. ";
            }
            String aktifEt = q.get("activate");
            if (aktifEt != null && aktifEt.length() > 0) {
                boolean bulundu = false;
                for (RobotConfigFile f : mgr.getXMLFiles()) {
                    if (f.getName().equals(aktifEt)) {
                        mgr.setActiveConfig(f);
                        bulundu = true;
                    }
                }
                if (!bulundu) {
                    return hataJson("Dosya bulunamadi: " + aktifEt);
                }
                mesaj += aktifEt + " aktif yapildi. Gecerli olmasi icin 'Robotu yeniden baslat'a bas.";
            }
        } catch (Exception e) {
            return hataJson("Konfigurasyon hatasi: " + e);
        }
        StringBuilder sb = new StringBuilder("{\"files\":[");
        boolean ilk = true;
        for (RobotConfigFile f : mgr.getXMLFiles()) {
            if (!ilk) sb.append(',');
            ilk = false;
            sb.append(js(f.getName()));
        }
        sb.append("],\"active\":").append(js(mgr.getActiveConfig().getName()))
                .append(",\"message\":").append(js(mesaj)).append('}');
        return sb.toString();
    }

    private static String durumJson() {
        StringBuilder sb = new StringBuilder("{\"opModes\":[");
        boolean ilk = true;
        for (OpModeMeta meta : RegisteredOpModes.getInstance().getOpModes()) {
            if (OpModeMeta.isSystemName(meta.name)) continue;
            if (!ilk) sb.append(',');
            ilk = false;
            sb.append("{\"name\":").append(js(meta.name))
                    .append(",\"flavor\":").append(js(String.valueOf(meta.flavor))).append('}');
        }
        OpModeManagerImpl mgr = opModeManager;
        sb.append("],\"active\":").append(js(mgr == null ? "" : mgr.getActiveOpModeName()))
                .append(",\"robotState\":").append(js(mgr == null ? "" : String.valueOf(mgr.getRobotState())))
                .append(",\"port\":").append(aktifPort)
                .append(",\"hata\":").append(js(RobotLog.getGlobalErrorMsg()))
                .append(",\"uyari\":").append(js(uyariMetni()))
                .append(",\"ayar\":{\"rpm\":").append(sayiJs(hedefRpm))
                .append(",\"rpm2\":").append(sayiJs(hedefRpm2))
                .append(",\"kp\":").append(sayiJs(kP))
                .append(",\"ki\":").append(sayiJs(kI))
                .append(",\"kd\":").append(sayiJs(kD))
                .append(",\"kf\":").append(sayiJs(kF))
                .append(",\"kf2\":").append(sayiJs(kF2))
                .append(",\"hazir\":").append(sayiJs(hazirTolerans))
                .append(",\"snr\":").append(sayiJs(sabitNoktaRpm))
                .append(",\"nt\":").append(sayiJs(nisanTolerans))
                .append(",\"dusus\":").append(sayiJs(dususEsigi))
                .append(",\"hs\":").append(sayiJs(hizlanmaSuresi))
                .append(",\"bs\":").append(sayiJs(beslemeSuresi))
                .append(",\"ts\":").append(sayiJs(toparlanmaSuresi))
                .append(",\"ig\":").append(sayiJs(intakeGucu))
                .append(",\"fg\":").append(sayiJs(feederGucu))
                .append(",\"sa\":").append(sayiJs(shooterAkimSiniri))
                .append(",\"okp\":").append(sayiJs(odoKp))
                .append(",\"okd\":").append(sayiJs(odoKd))
                .append(",\"oks\":").append(sayiJs(odoKs))
                .append(",\"oiv\":").append(sayiJs(odoIvme))
                .append(",\"tiv\":").append(sayiJs(teleIvme))
                .append(",\"tdi\":").append(sayiJs(teleDonusIvme))
                .append(",\"tdo\":").append(sayiJs(teleDonusOrani))
                .append(",\"tde\":").append(sayiJs(teleDonusEgri))
                .append(",\"tob\":").append(sayiJs(teleCubukOluBolgesi))
                .append(",\"kkp\":").append(sayiJs(kilitKp))
                .append(",\"kkd\":").append(sayiJs(kilitKd))
                .append(",\"kmx\":").append(sayiJs(kilitMaxGuc))

                .append(",\"oyk\":").append(sayiJs(odoYanKp))
                .append(",\"omax\":").append(sayiJs(odoMaxHiz))
                .append(",\"akp\":").append(sayiJs(aciKp))
                .append(",\"akd\":").append(sayiJs(aciKd))
                .append(",\"aki\":").append(sayiJs(aciKi))
                .append(",\"ofr\":").append(sayiJs(odoFren))
                .append(",\"mesafe\":").append(sayiJs(odoMesafeCm))
                .append(",\"aci\":").append(sayiJs(odoAciDerece))
                .append(",\"plan1\":").append(js(otoPlanlar[0]))
                .append(",\"plan2\":").append(js(otoPlanlar[1]))
                .append(",\"plan3\":").append(js(otoPlanlar[2]))
                .append(",\"plan4\":").append(js(otoPlanlar[3]))
                .append(",\"plan5\":").append(js(otoPlanlar[4]))
                .append(",\"plan6\":").append(js(otoPlanlar[5]))
                .append(",\"plan7\":").append(js(otoPlanlar[6]))
                .append(",\"fla\":").append(sayiJs(flowerAcik))
                .append(",\"flo\":").append(sayiJs(flowerAcilis))
                .append(",\"flk\":").append(sayiJs(flowerKapali))
                .append(",\"fls\":").append(sayiJs(flowerSure))
                .append("},\"enkoder\":").append(Atici.SHOOTER_ENKODER_VAR || pidAyarlariniGoster)
                .append(",\"status\":").append(js(durumMetni)).append('}');
        return sb.toString();
    }

    // ==================================================================
    // Yardımcılar
    // ==================================================================

    private static String uyariMetni() {
        try {
            RobotLog.GlobalWarningMessage u = RobotLog.getGlobalWarningMessage();
            return u == null ? "" : u.message;
        } catch (Exception e) {
            return "";
        }
    }

    private static String hataJson(String m) {
        return "{\"error\":" + js(m) + "}";
    }

    /** {"dosyalar":[{"ad":"0007_RED_Otonom1.csv","boyut":12345},...],"ozet":"<ozet.csv>"} (yeniden eskiye) */
    private static String kayitlarJson() {
        return klasorJson(MacKaydi.KLASOR, MacKaydi.OZET);
    }

    /** Bir kayıt klasöründeki CSV'lerin listesi (yeniden eskiye) + özet dosyasının içeriği. */
    private static String klasorJson(File klasor, File ozet) {
        StringBuilder sb = new StringBuilder("{\"dosyalar\":[");
        String[] adlar = klasor.list();
        if (adlar != null) {
            java.util.Arrays.sort(adlar, java.util.Collections.reverseOrder());
            boolean ilk = true;
            for (String a : adlar) {
                if (!MacKaydi.gecerliDosyaAdi(a) || a.equals(ozet.getName())) continue;
                sb.append(ilk ? "" : ",").append("{\"ad\":").append(js(a))
                        .append(",\"boyut\":").append(new File(klasor, a).length()).append('}');
                ilk = false;
            }
        }
        sb.append("],\"ozet\":").append(js(ozet.isFile() ? dosyaOku(ozet) : "")).append('}');
        return sb.toString();
    }

    /** Şu an çalışan (ya da INIT'teki) OpMode'un adı; bilinmiyorsa "". */
    public static String aktifOpModeAdi() {
        OpModeManagerImpl mgr = opModeManager;
        try {
            return mgr == null ? "" : mgr.getActiveOpModeName();
        } catch (Exception e) {
            return "";
        }
    }

    private static String dosyaOku(File f) {
        try {
            FileInputStream in = new FileInputStream(f);
            java.io.ByteArrayOutputStream out = new java.io.ByteArrayOutputStream();
            byte[] tampon = new byte[8192];
            int n;
            while ((n = in.read(tampon)) > 0) {
                out.write(tampon, 0, n);
            }
            in.close();
            return out.toString("UTF-8");
        } catch (IOException e) {
            return "";
        }
    }

    private static void gonder(Socket s, String kod, String tip, String govde) throws IOException {
        byte[] b = govde.getBytes("UTF-8");
        String baslik = "HTTP/1.1 " + kod + "\r\nContent-Type: " + tip + "\r\nContent-Length: " + b.length
                + "\r\nCache-Control: no-store\r\nAccess-Control-Allow-Origin: *"
                + "\r\nAccess-Control-Allow-Private-Network: true\r\nConnection: close\r\n\r\n";
        OutputStream out = s.getOutputStream();
        out.write(baslik.getBytes("UTF-8"));
        out.write(b);
        out.flush();
    }

    /** Değişmeyen dosya (saha resmi): tarayıcı önbellekte tutabilir. */
    private static void gonderBayt(Socket s, String tip, byte[] b) throws IOException {
        String baslik = "HTTP/1.1 200 OK\r\nContent-Type: " + tip + "\r\nContent-Length: " + b.length
                + "\r\nCache-Control: max-age=86400\r\nAccess-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n";
        OutputStream out = s.getOutputStream();
        out.write(baslik.getBytes("UTF-8"));
        out.write(b);
        out.flush();
    }

    private static double sayi(String v, double varsayilan) {
        if (v == null) return varsayilan;
        try {
            double d = Double.parseDouble(v.replace(',', '.'));
            return (Double.isNaN(d) || Double.isInfinite(d)) ? varsayilan : d;
        } catch (NumberFormatException e) {
            return varsayilan;
        }
    }

    private static double sinirla(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }

    private static String sayiJs(double v) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return "0";
        return String.valueOf(v);
    }

    private static String js(String v) {
        if (v == null) return "\"\"";
        StringBuilder sb = new StringBuilder("\"");
        for (int i = 0; i < v.length(); i++) {
            char c = v.charAt(i);
            if (c == '"') sb.append("\\\"");
            else if (c == '\\') sb.append("\\\\");
            else if (c == '\n') sb.append("\\n");
            else if (c < 0x20) sb.append(' ');
            else sb.append(c);
        }
        return sb.append('"').toString();
    }
}
