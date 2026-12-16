package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Flower mekanizması: tek REV Smart Robot Servo, aç / kapat.
 * Konfigürasyondaki adı "flowerMek" (PcKontrol.KONFIG_XML: Control Hub servo port 0).
 *
 * Açılar derece cinsinden ve servonun 0 noktasından ölçülür:
 *   0 derece   = 500 µs ucu
 *   0 derece                  -> kapalı (PcKontrol.flowerKapali, varsayılan 0: kol servo 0'dayken
 *                                kapalı takılır, robot açılınca servo oynamaz)
 *   kapalı + 110 derece       -> açık   (PcKontrol.flowerAcilis = 110: açık her zaman kapalıya göre)
 *   270 derece = 2500 µs ucu
 * SDK'nın varsayılan pals aralığı 600-2400 µs (yalnızca ~243 derece) olduğu için aralık
 * 500-2500 µs'ye açılır; böylece pozisyon = derece / 270 olur. Açı arttıkça servo saat
 * yönünde döner (çıkış dişlisine bakınca, REV dokümanı). Ters gerekiyorsa YON'u değiştir.
 * Değerler PC Kontrol sayfasının "Flower mek" bölümünden de ayarlanır.
 * Servo konfigürasyonda yoksa robot yine çalışır, sadece bu mekanizma atlanır.
 */
public class FlowerMek {

    public static final String AD = "flowerMek";
    /** REV Smart Robot Servo'nun tam hareket açısı (500-2500 µs). */
    public static final double TAM_ACI = 270.0;
    public static final Servo.Direction YON = Servo.Direction.FORWARD;

    /**
     * Servoya en son verilen komut (OpMode'lar arasında korunur). Otonom flower'ı açık
     * bırakırsa TeleOp bunu bilir; yoksa TeleOp'ta ilk basış boşa gider.
     */
    private static volatile boolean sonKomutAcik = false;

    private final Servo servo;
    private final String hata;
    private boolean acik = sonKomutAcik;
    private String durum = "henuz komut yok";

    public FlowerMek(HardwareMap hw) {
        Servo s = null;
        String h = "";
        try {
            s = hw.get(Servo.class, AD);
            s.setDirection(YON);
            if (s instanceof ServoImplEx) {
                ((ServoImplEx) s).setPwmRange(new PwmControl.PwmRange(500, 2500));
            }
        } catch (Exception e) {
            h = e.getMessage();
        }
        servo = s;
        hata = h;
    }

    public boolean var() {
        return servo != null;
    }

    public boolean acik() {
        return acik;
    }

    public void ac() {
        ayarla(true);
    }

    public void kapat() {
        ayarla(false);
    }

    /** Servoya en son verilen komut açık mıydı (önceki OpMode dahil). */
    public static boolean sonKomutAcik() {
        return sonKomutAcik;
    }

    /** Servoyu hareket ettirmeden durumu "kapalı" kabul eder (TeleOp başlangıcı; init'te hareket yok). */
    public void kapaliSay() {
        acik = false;
        sonKomutAcik = false;
        durum = "KAPALI kabul edildi";
    }

    public void ayarla(boolean acik) {
        this.acik = acik;
        sonKomutAcik = acik;
        double derece = acik ? PcKontrol.flowerAcik : PcKontrol.flowerKapali;
        double poz = Math.max(0, Math.min(1, derece / TAM_ACI));
        durum = acik ? "ACIK" : "KAPALI";
        if (servo != null) {
            servo.setPosition(poz);
        }
    }

    /** TeleOp'ta D-pad sol / sağ ile bir basışta kaydırılan açı (derece). */
    public static final double KAYDIRMA_DERECE = 5;

    /**
     * SIFIRLAMA: servo bir yere takılıp mekanizmaya göre kayınca (dişli / kol atlayınca) KAPALI
     * açıyı fark kadar kaydırır; açık = kapalı + açılış olduğundan o da aynı miktar kayar. Servoyu
     * hemen yeni yerine götürür ve ayar dosyasına kaydeder (PC sayfasındaki değerler de değişir).
     * Kullanım (TeleOp): flower'ı kapat, D-pad sol / sağ ile tam kapalı yere gelene kadar kaydır.
     */
    public void kaydir(double fark) {
        PcKontrol.flowerKapali = Math.max(0, Math.min(TAM_ACI, PcKontrol.flowerKapali + fark));
        PcKontrol.flowerAcikHesapla();
        ayarla(acik);
        PcKontrol.ayarlariKaydet();
    }

    public String durumMetni() {
        if (servo == null) return "Flower mek: SERVO YOK (" + hata + ")";
        double hedef = acik ? PcKontrol.flowerAcik : PcKontrol.flowerKapali;
        // Servo gerçek açıyı geri bildirmez: gösterilen, servoya verilen son komut.
        return String.format("Flower mek: %s  servo %.0f derece (poz %.3f)%n"
                        + "  kapali %.0f / acik %.0f / acilis %.0f derece",
                durum, hedef, Math.max(0, Math.min(1, hedef / TAM_ACI)),
                PcKontrol.flowerKapali, PcKontrol.flowerAcik, PcKontrol.flowerAcilis);
    }
}