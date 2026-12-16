package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.hardware.ServoControllerEx;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;

/**
 * Servo testi (bilgisayardan): bir servoyu 5'er derece oynatır, kaç derecede olduğunu gösterir.
 * Sayfa: http://192.168.43.1:8091 -> OpMode listesinden "PC Servo Testi" -> INIT -> START.
 *
 * Konfigürasyona servo eklemek GEREKMEZ: Control Hub ya da Expansion Hub'ın 0-5 servo
 * portuna doğrudan komut verir. Diğer motorlara ve servolara dokunmaz.
 *
 * Tuşlar (sayfanın boş bir yerine tıklayıp klavye aktifken):
 *   Sağ ok / Yukarı ok   +5 derece        Sol ok / Aşağı ok   -5 derece
 *   E / Q                +1 / -1 derece (ince ayar)
 *   D / A                sonraki / önceki port (0-5)
 *   H                    Control Hub <-> Expansion Hub
 *   C                    ortaya git (tam açının yarısı)
 *   F                    servoyu bırak (sinyal kesilir, servo elle döner)
 *   T                    servo tipi: 270 (REV Smart Robot Servo) / 300 (goBILDA) / 180 derece
 *   Boşluk               OpMode'u durdurur (servo son açısında kalır)
 *
 * DİKKAT: Servo kendi konumunu bildirmez; ekrandaki açı servoya en son GÖNDERİLEN açıdır.
 * Bir porta ilk komutta servo "başlangıç açısı ± 5"e gider: flowerMek için flower'ın son
 * konumu, diğer portlarda orta nokta. Servo o an başka yerdeyse oraya kadar döner.
 *
 * Açı -> sinyal: 500 µs = 0 derece, 2500 µs = tam açı (FlowerMek ile aynı aralık;
 * REV Smart Robot Servo 0-270 derece).
 */
@TeleOp(name = "PC Servo Testi", group = "PC")
public class PcServoTesti extends OpMode {

    private static final double[] TAM_ACILAR = {270, 300, 180};
    private static final String[] TIP_ADLARI = {"REV Smart Robot Servo", "goBILDA servo", "180 derece servo"};
    private static final double US_ALT = 500, US_UST = 2500;
    private static final int PORT_SAYISI = 6;
    private static final int EN_FAZLA_HUB = 4;

    /** Her hub / port için en son gönderilen açı (derece); NaN = bu açılışta komut yok. Korunur. */
    private static final double[][] sonAci = nanDizi();
    private static volatile int tipNo = 0;
    private static volatile int seciliHub = 0, seciliPort = 0;

    private final List<ServoController> kontrolculer = new ArrayList<>();
    private final List<String> hubAdlari = new ArrayList<>();
    /** Bu OpMode'da sinyali açık olan portlar. */
    private final boolean[][] sinyalVar = new boolean[EN_FAZLA_HUB][PORT_SAYISI];
    private final boolean[][] birakildi = new boolean[EN_FAZLA_HUB][PORT_SAYISI];
    private final boolean[][] aralikAyarli = new boolean[EN_FAZLA_HUB][PORT_SAYISI];
    private String mesaj = "";

    private static double[][] nanDizi() {
        double[][] d = new double[EN_FAZLA_HUB][PORT_SAYISI];
        for (double[] satir : d) {
            Arrays.fill(satir, Double.NaN);
        }
        return d;
    }

    @Override
    public void init() {
        // Control Hub önce gelsin.
        List<Map.Entry<String, ServoController>> liste = new ArrayList<>(hardwareMap.servoController.entrySet());
        for (int tur = 0; tur < 2; tur++) {
            for (Map.Entry<String, ServoController> e : liste) {
                boolean control = e.getKey().toLowerCase().contains("control");
                if ((tur == 0) != control) continue;
                if (kontrolculer.contains(e.getValue()) || kontrolculer.size() >= EN_FAZLA_HUB) continue;
                kontrolculer.add(e.getValue());
                hubAdlari.add(e.getKey());
            }
        }
        if (seciliHub >= kontrolculer.size()) seciliHub = 0;
        PcKontrol.basilanlariTemizle();
        PcKontrol.durumYaz(kontrolculer.isEmpty()
                ? "SERVO TESTI: hic servo kontrolcusu bulunamadi (konfigurasyon aktif mi?)."
                : "SERVO TESTI hazir. START'a bas, sonra oklarla 5'er derece oynat.\n"
                + "Henuz hicbir servoya komut gonderilmedi.");
    }

    @Override
    public void start() {
        PcKontrol.basilanlariTemizle();
    }

    @Override
    public void loop() {
        String tus;
        while ((tus = PcKontrol.sonrakiBasilan()) != null) {
            if (kontrolculer.isEmpty()) continue;
            switch (tus) {
                case "ArrowRight":
                case "ArrowUp":
                    oynat(5);
                    break;
                case "ArrowLeft":
                case "ArrowDown":
                    oynat(-5);
                    break;
                case "KeyE":
                    oynat(1);
                    break;
                case "KeyQ":
                    oynat(-1);
                    break;
                case "KeyD":
                    seciliPort = (seciliPort + 1) % PORT_SAYISI;
                    mesaj = "Port " + seciliPort + " secildi (komut gonderilmedi)";
                    break;
                case "KeyA":
                    seciliPort = (seciliPort + PORT_SAYISI - 1) % PORT_SAYISI;
                    mesaj = "Port " + seciliPort + " secildi (komut gonderilmedi)";
                    break;
                case "KeyH":
                    seciliHub = (seciliHub + 1) % kontrolculer.size();
                    mesaj = hubAdlari.get(seciliHub) + " secildi (komut gonderilmedi)";
                    break;
                case "KeyC":
                    git(tamAci() / 2);
                    break;
                case "KeyF":
                    birak();
                    break;
                case "KeyT":
                    tipDegistir();
                    break;
                default:
                    break;
            }
        }
        String metin = durumMetni();
        PcKontrol.durumYaz(metin);
        telemetry.addLine(metin);
    }

    private double tamAci() {
        return TAM_ACILAR[tipNo];
    }

    /** Seçili portun konfigürasyondaki adı (varsa), ör. "flowerMek". */
    private String configAdi() {
        if (kontrolculer.isEmpty()) return "";
        ServoController c = kontrolculer.get(seciliHub);
        for (Map.Entry<String, Servo> e : hardwareMap.servo.entrySet()) {
            Servo s = e.getValue();
            if (s.getController() == c && s.getPortNumber() == seciliPort) {
                return e.getKey();
            }
        }
        return "";
    }

    /** Bu porta henüz komut gönderilmediyse ilk adımın çıkış noktası. */
    private double baslangicAcisi() {
        if (FlowerMek.AD.equals(configAdi())) {
            return FlowerMek.sonKomutAcik() ? PcKontrol.flowerAcik : PcKontrol.flowerKapali;
        }
        return tamAci() / 2;
    }

    private double simdikiAci() {
        double a = sonAci[seciliHub][seciliPort];
        return Double.isNaN(a) ? baslangicAcisi() : a;
    }

    private void oynat(double fark) {
        git(simdikiAci() + fark);
    }

    private void git(double derece) {
        derece = Math.max(0, Math.min(tamAci(), derece));
        ServoController c = kontrolculer.get(seciliHub);
        int h = seciliHub, p = seciliPort;
        if (!aralikAyarli[h][p] && c instanceof ServoControllerEx) {
            ((ServoControllerEx) c).setServoPwmRange(p, new PwmControl.PwmRange(US_ALT, US_UST));
            aralikAyarli[h][p] = true;
        }
        c.setServoPosition(p, derece / tamAci());
        if (c instanceof ServoControllerEx) {
            ((ServoControllerEx) c).setServoPwmEnable(p);
        } else {
            c.pwmEnable();
        }
        sinyalVar[h][p] = true;
        birakildi[h][p] = false;
        sonAci[h][p] = derece;
        mesaj = String.format("%.0f dereceye gonderildi", derece);
    }

    private void birak() {
        ServoController c = kontrolculer.get(seciliHub);
        if (c instanceof ServoControllerEx) {
            ((ServoControllerEx) c).setServoPwmDisable(seciliPort);
            mesaj = "Sinyal kesildi: servo serbest (elle dondurulebilir)";
        } else {
            c.pwmDisable();
            mesaj = "Sinyal kesildi: bu hub'daki TUM servolar serbest";
        }
        sinyalVar[seciliHub][seciliPort] = false;
        birakildi[seciliHub][seciliPort] = true;
    }

    /** Tipi değiştirir; servo yerinde kalsın diye aynı sinyale denk gelen açı yeniden hesaplanır. */
    private void tipDegistir() {
        double eski = tamAci();
        tipNo = (tipNo + 1) % TAM_ACILAR.length;
        for (double[] satir : sonAci) {
            for (int i = 0; i < satir.length; i++) {
                if (!Double.isNaN(satir[i])) satir[i] = satir[i] / eski * tamAci();
            }
        }
        mesaj = String.format("Tip: %s, 0-%.0f derece (servo yerinden oynamadi)", TIP_ADLARI[tipNo], tamAci());
    }

    private String durumMetni() {
        StringBuilder sb = new StringBuilder();
        sb.append("SERVO TESTI\n");
        if (kontrolculer.isEmpty()) {
            sb.append("Servo kontrolcusu bulunamadi: konfigurasyon aktif mi?\n");
            return sb.toString();
        }
        String ad = configAdi();
        sb.append(String.format("Port      : %s, servo portu %d%s   (A/D port, H hub)\n",
                hubAdlari.get(seciliHub), seciliPort, ad.isEmpty() ? "" : "  [" + ad + "]"));
        double a = sonAci[seciliHub][seciliPort];
        if (Double.isNaN(a)) {
            sb.append(String.format("Aci       : BILINMIYOR (bu porta henuz komut yok). Ilk basista %.0f +- 5 dereceye gider\n",
                    baslangicAcisi()));
        } else {
            double poz = a / tamAci();
            sb.append(String.format("Aci       : %.0f derece   (sinyal %.0f us, pozisyon %.3f)\n",
                    a, US_ALT + poz * (US_UST - US_ALT), poz));
        }
        sb.append(String.format("Sinyal    : %s\n", sinyalVar[seciliHub][seciliPort]
                ? "VAR - servo bu aciyi tutuyor"
                : birakildi[seciliHub][seciliPort] ? "KESILDI - servo serbest"
                : "bu testte henuz gonderilmedi" + (Double.isNaN(a) ? "" : " (aci onceki testten)")));
        sb.append(String.format("Servo tipi: %s, 0-%.0f derece   (T degistir)\n", TIP_ADLARI[tipNo], tamAci()));
        sb.append("Tuslar    : sag/yukari ok +5, sol/asagi ok -5, E/Q +-1, C orta, F birak\n");
        if (FlowerMek.AD.equals(ad)) {
            sb.append(String.format("Flower mek: kapali %.0f, acik %.0f derece (PC sayfasi > Flower mek bolumunden degisir)\n",
                    PcKontrol.flowerKapali, PcKontrol.flowerAcik));
        }
        sb.append("Not       : servo konum bildirmez; aci, en son gonderilen komuttur.\n");
        if (mesaj.length() > 0) {
            sb.append(">> ").append(mesaj).append('\n');
        }
        return sb.toString();
    }

    @Override
    public void stop() {
        PcKontrol.durumYaz("Servo testi durduruldu.");
    }
}