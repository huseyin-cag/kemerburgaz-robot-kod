package org.firstinspires.ftc.teamcode;

/**
 * Ortak dönüş (açı) PID'i: TeleOp nişanı, otonom nişanı, otonom Git/Dön, konum kilidi ve
 * Hedefleme Optimizasyon hepsi bunu kullanır. Katsayılar PcKontrol'de (sayfadan ayarlanır):
 *
 *   güç = aciKp * hata  +  aciKi * (hata integrali)  -  aciKd * dönüş hızı
 *   hata hedefin dışındaysa güç en az kS (sürtünmeyi yenmek için), en fazla maxGuc.
 *
 * I terimi: sadece hedefe I_BOLGE_DERECE'den yakınken birikir (uzaktan dönerken şişip hedefi
 * aştırmasın), katkısı I_SINIR ile sınırlı, hata yön değiştirince (hedef geçildi) sıfırlanır.
 * Hedefe yakın kalan ve kS'nin yetmediği küçük hataları kapatır.
 *
 * VOLTAJ: şase motorları enkoderle hız kontrolünde (RUN_USING_ENCODER). Bu modda verilen güç
 * bir HIZ hedefidir ve hub, akü voltajı ne olursa olsun bu hızı tutmak için gücü kendisi
 * ayarlar. Yani dönüş zaten voltajdan bağımsızdır; buraya ayrıca 12/volt çarpanı eklemek
 * akü düştükçe fazla hızlı dönmeye ve hedefi aşmaya yol açar. Bu yüzden eklenmedi.
 */
public class DonusPid {

    /** I terimi sadece hata bu kadar dereceden küçükken birikir. */
    public static final double I_BOLGE_DERECE = 10;
    /** I teriminin dönüş gücüne en fazla katkısı. */
    public static final double I_SINIR = 0.15;
    /** Robot bundan yavaş dönüyorsa "durmuş" sayılır; kS sadece o zaman frene rağmen uygulanır. */
    public static final double KS_DURMUS_DERECE_SN = 15;

    private double integral;      // derece * saniye
    private double oncekiHata;
    private boolean ilk = true;

    /** Yeni bir dönüşe / nişana başlarken çağır (eski integral taşınmasın). */
    public void sifirla() {
        integral = 0;
        ilk = true;
    }

    /**
     * @param hataDerece   hedef açı - şu anki açı (derece, -180..180), sola (+)
     * @param hizDereceSn  dönüş hızı (derece/sn), sola (+)
     * @param dt           döngü süresi (sn)
     * @param tolerans     bu kadar dereceden küçük hatada kS uygulanmaz
     * @param maxGuc       en yüksek dönüş gücü (0..1)
     * @return dönüş gücü, sola (+). surRobot'a verirken işaret çevrilir.
     */
    public double hesapla(double hataDerece, double hizDereceSn, double dt, double tolerans, double maxGuc) {
        if (dt <= 0 || dt > 0.2) dt = 0.02;
        if (!ilk && Math.signum(hataDerece) != Math.signum(oncekiHata)) {
            integral = 0;   // hedef geçildi
        }
        ilk = false;
        oncekiHata = hataDerece;

        if (Math.abs(hataDerece) < I_BOLGE_DERECE && Math.abs(hataDerece) > tolerans * 0.5) {
            integral += hataDerece * dt;
        } else if (Math.abs(hataDerece) >= I_BOLGE_DERECE) {
            integral = 0;
        }
        double iKatki = PcKontrol.aciKi * integral;
        if (Math.abs(iKatki) > I_SINIR) {
            iKatki = Math.signum(iKatki) * I_SINIR;
            integral = iKatki / PcKontrol.aciKi;   // anti-windup: sınırda birikmeyi durdur
        }

        double w = PcKontrol.aciKp * hataDerece + iKatki - PcKontrol.aciKd * hizDereceSn;
        // kS (sürtünmeyi yenme) sadece: PID zaten hedefe doğru itiyorsa ya da robot neredeyse
        // durmuşsa. Robot dönerken D terimi fren yapıyorsa (w ters yönde / küçük) kS onu
        // EZMEMELİ; yoksa küçük dönüşlerde hedef geçilir (robotta ölçüldü: 10 derecede 3 derece aşma).
        boolean hedefeItiyor = Math.signum(w) == Math.signum(hataDerece);
        boolean durmus = Math.abs(hizDereceSn) < KS_DURMUS_DERECE_SN;
        if (Math.abs(hataDerece) > tolerans && Math.abs(w) < PcKontrol.odoKs && (hedefeItiyor || durmus)) {
            w = Math.signum(hataDerece) * PcKontrol.odoKs;
        }
        return Math.max(-maxGuc, Math.min(maxGuc, w));
    }

    /** Ekranda göstermek için I teriminin şu anki katkısı. */
    public double iKatkisi() {
        return Math.max(-I_SINIR, Math.min(I_SINIR, PcKontrol.aciKi * integral));
    }
}