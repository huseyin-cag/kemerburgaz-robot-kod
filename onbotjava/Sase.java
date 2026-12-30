package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.List;

/**
 * Mecanum şase: 4 x REV HD Hex (nominal 12:1 redüksiyon), 104 mm goBILDA mecanum teker.
 *   Hız geri beslemesi : motor enkoderleri (RUN_USING_ENCODER)
 *   Konum ve açı       : goBILDA Pinpoint + 2 odometry pod
 *
 * Koordinatlar: X = ileri (+), Y = sola (+), açı = sola dönüş (+); mm ve derece.
 * Config isimleri: leftFront, leftBack, rightFront, rightBack (Control Hub 0-3), pinpoint (Expansion Hub I2C 0).
 */
public class Sase {

    // ---------------- ROBOTA GÖRE AYARLA ----------------
    /** Teker robotu ileri götürecek yönde dönmüyorsa FORWARD <-> REVERSE yap. */
    public static final DcMotorSimple.Direction SOL_ON_YON = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction SOL_ARKA_YON = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction SAG_ON_YON = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction SAG_ARKA_YON = DcMotorSimple.Direction.FORWARD;

    /** Pod'ların dönme merkezine göre yeri (mm): X pod solda (+), Y pod önde (+). */
    // Ölçülen: X pod merkezin 5 mm SAĞINDA (-5), Y pod merkezin 25 mm ÖNÜNDE (+25).
    public static final double X_POD_OFSET_MM = -5.0;
    public static final double Y_POD_OFSET_MM = 25.0;
    public static final GoBildaPinpointDriver.GoBildaOdometryPods POD_TIPI =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    /** Robotu elle ileri itince X, sola itince Y artmalı; azalıyorsa REVERSED yap. */
    public static final GoBildaPinpointDriver.EncoderDirection X_POD_YON =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;
    public static final GoBildaPinpointDriver.EncoderDirection Y_POD_YON =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;

    /** Yana giderken ileri gidişe göre yavaş kalıyorsa artır. */
    public static final double YAN_KAZANC = 1.1;

    /**
     * İleri ve yana doğru giderken dönüş ters ise true. Bu robotta çapraz motorlar
     * (sol ön <-> sağ arka, sol arka <-> sağ ön) yer değiştirmiş bağlı; ileri ve yana
     * hareket buna rağmen doğru çıkıyor, sadece dönüş tersine dönüyor.
     */
    public static final boolean DONUS_TERS = true;
    // ----------------------------------------------------

    public final DcMotorEx solOn, solArka, sagOn, sagArka;
    public final GoBildaPinpointDriver pinpoint;
    private final List<LynxModule> hublar;
    /** Sigorta incelemesi: bütün motorların ve hub'ların akımını kaydeder (AkimKaydi). */
    public final AkimKaydi akim;
    private static final double SIGORTA_KORUMA_A = 17.0;
    private static final double SIGORTA_SUZGEC_SN = 2.0;
    /** Ortalama sınırı her 1 A aşınca sürüş gücü bu kadar kısılır. */
    private static final double SIGORTA_KAZANC = 0.08;
    /** Koruma sürüşü bundan fazla kısmaz. */
    private static final double EN_AZ_SURUS_ORANI = 0.5;
    private double ortalamaAkim = 0;

    private boolean akimGecerli;
    public double surusOrani = 1.0;

    /** Otonomda tüm teker komutlarına uygulanan akım koruması. */
    void akimKorumasiGuncelle(double dt) {
        double toplam = akim.tazeToplamAkim();
        akimGecerli = Double.isFinite(toplam);
        if (!akimGecerli) return;
        ortalamaAkim += (toplam - ortalamaAkim) * Math.min(1.0, dt / SIGORTA_SUZGEC_SN);
        surusOrani = akimOrani(ortalamaAkim);
    }

    static double akimOrani(double ortalama) {
        return Math.max(EN_AZ_SURUS_ORANI,
                Math.min(1.0, 1.0 - (ortalama - SIGORTA_KORUMA_A) * SIGORTA_KAZANC));
    }

    String akimKorumaDurumu() {
        if (!akimGecerli) return String.format("Akim verisi yok - son surus orani %.0f%%", surusOrani * 100);
        return String.format("Akim koruma: %.0f sn ortalama %.1f A / %.0f A, surus %.0f%%",
                SIGORTA_SUZGEC_SN, ortalamaAkim, SIGORTA_KORUMA_A, surusOrani * 100);
    }


    // Bir tekerin ve dört tekerin toplam güç artışı için saniyelik sınırlar.
    static final double TEK_TEKER_ARTIS = 2.5;
    private static final double TOPLAM_TEKER_ARTIS = 6.0;
    private static final double AKICI_SURUS_ESIGI_MM_SN = 80;
    private final double[] hedefGuc = new double[4];
    private final double[] rampaGucu = new double[4];
    private long sonTekerKomutNs;

    public Sase(HardwareMap hw) {
        this(hw, false);
    }

    public Sase(HardwareMap hw, boolean otonom) {
        solOn = hw.get(DcMotorEx.class, "leftFront");
        solArka = hw.get(DcMotorEx.class, "leftBack");
        sagOn = hw.get(DcMotorEx.class, "rightFront");
        sagArka = hw.get(DcMotorEx.class, "rightBack");
        solOn.setDirection(SOL_ON_YON);
        solArka.setDirection(SOL_ARKA_YON);
        sagOn.setDirection(SAG_ON_YON);
        sagArka.setDirection(SAG_ARKA_YON);

        DcMotorEx[] motorlar = {solOn, solArka, sagOn, sagArka};
        for (DcMotorEx m : motorlar) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            // Enkoderle hız kontrolü: akü düşse de hız sabit, dört teker eşit döner.
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        // Tüm hub'ların (Control + Expansion) verisini döngü başına tek seferde oku.
        hublar = hw.getAll(LynxModule.class);
        for (LynxModule hub : hublar) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        pinpoint = hw.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(X_POD_OFSET_MM, Y_POD_OFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(POD_TIPI);
        pinpoint.setEncoderDirections(X_POD_YON, Y_POD_YON);

        akim = AkimKaydi.baslat(hw, PcKontrol.aktifOpModeAdi());
    }

    /** Her döngünün BAŞINDA bir kez çağır. */
    public void guncelle() {
        for (LynxModule hub : hublar) {
            hub.clearBulkCache();
        }
        pinpoint.update();
        akim.adim();
    }

    /** Konumu (0,0,0) yapar ve Pinpoint IMU'sunu kalibre eder. Robot HAREKETSİZKEN çağır. */
    public void sifirlaVeKalibreEt() {
        pinpoint.resetPosAndIMU();
    }

    /** Sahadaki konumu elle yazar (otonom başlangıç noktası için). */
    public void konumYaz(double xMm, double yMm, double aciDerece) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.MM, xMm, yMm, AngleUnit.DEGREES, aciDerece));
    }

    /** Robotun baktığı yönü açı = 0 yapar; X ve Y korunur. */
    public void aciSifirla() {
        pinpoint.setHeading(0, AngleUnit.DEGREES);
    }

    /** Açıyı verilen değere ayarlar (derece); X ve Y korunur. */
    public void aciYaz(double derece) {
        pinpoint.setHeading(derece, AngleUnit.DEGREES);
    }

    public double getX() {
        return pinpoint.getPosX(DistanceUnit.MM);
    }

    public double getY() {
        return pinpoint.getPosY(DistanceUnit.MM);
    }

    public double aciRad() {
        return pinpoint.getHeading(AngleUnit.RADIANS);
    }

    public double aciDerece() {
        return pinpoint.getHeading(AngleUnit.DEGREES);
    }

    public boolean pinpointHazir() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    /** Robot merkezli sürüş, değerler -1..1. yan: sağa (+), donus: saat yönünde (+). */
    public void surRobot(double ileri, double yan, double donus) {
        surRobot(ileri, yan, donus, TEK_TEKER_ARTIS);
    }

    public void surRobot(double ileri, double yan, double donus, double artisSiniri) {
        surRobot(ileri, yan, donus, artisSiniri, false);
    }

    void surRobot(double ileri, double yan, double donus, double artisSiniri, boolean elleSurus) {
        boolean hareket = Math.abs(ileri) > 1e-4 || Math.abs(yan) > 1e-4 || Math.abs(donus) > 1e-4;
        if (!hareket) {
            if (aktifFren()) {
                return;
            }
            dur();
            return;
        }
        frenBitisMs = 0;
        hizKontrolu(true);
        tekerlereVer(ileri, yan, donus, 1.0, artisSiniri, elleSurus);
    }

    /** Mecanum karışımı: robot çerçevesi komutunu dört tekere verir (hız kontrolü modu değişmez). */
    private void tekerlereVer(double ileri, double yan, double donus) {
        tekerlereVer(ileri, yan, donus, 1.0);
    }

    private void tekerlereVer(double ileri, double yan, double donus, double maxGuc) {
        tekerlereVer(ileri, yan, donus, maxGuc, TEK_TEKER_ARTIS, false);
    }

    private void tekerlereVer(double ileri, double yan, double donus, double maxGuc, double artisSiniri, boolean elleSurus) {
        yan *= YAN_KAZANC;
        if (DONUS_TERS) {
            donus = -donus;
        }
        double lf = ileri + yan + donus;
        double lb = ileri - yan + donus;
        double rf = ileri - yan - donus;
        double rb = ileri + yan - donus;
        double max = Math.max(Math.max(Math.abs(lf), Math.abs(lb)), Math.max(Math.abs(rf), Math.abs(rb)));
        double o = Math.max(0, Math.min(1, surusOrani)) / Math.max(1.0, max / maxGuc);
        hedefGuc[0] = lf * o;
        hedefGuc[1] = lb * o;
        hedefGuc[2] = rf * o;
        hedefGuc[3] = rb * o;

        long simdi = System.nanoTime();
        double dt = sonTekerKomutNs == 0 ? 0.02 : Math.min(0.05, (simdi - sonTekerKomutNs) / 1e9);
        sonTekerKomutNs = simdi;
        boolean akici = elleSurus && surusOrani >= 1 && pinpointHazir()
                && akiciSurus(rampaGucu, hedefGuc, akim.tazeToplamAkim(150),
                        Math.hypot(pinpoint.getVelX(DistanceUnit.MM), pinpoint.getVelY(DistanceUnit.MM)));
        tekerGucunuSinirla(rampaGucu, hedefGuc, dt, artisSiniri, akici);
        gucYaz(0, solOn, rampaGucu[0]);
        gucYaz(1, solArka, rampaGucu[1]);
        gucYaz(2, sagOn, rampaGucu[2]);
        gucYaz(3, sagArka, rampaGucu[3]);
    }

    // İlk %15, tersleme, durma ve yüksek/belirsiz akımda toplam rampa korunur.
    // Yalnız sürücünün hareket halindeki düşük yükte hızlanmasında tek teker ayarı yeterli.
    static boolean akiciSurus(double[] guc, double[] hedef, double amper, double hiz) {
        if (!(amper > 0 && amper < SIGORTA_KORUMA_A * 0.8
                && Double.isFinite(hiz) && hiz > AKICI_SURUS_ESIGI_MM_SN)) return false;
        for (int i = 0; i < guc.length; i++) {
            if (guc[i] * hedef[i] <= 0 || Math.abs(guc[i]) < 0.15) return false;
        }
        return true;
    }

    /** Güç azalışı anlıktır. Yön değişiminde yeni yönün gücü sıfırdan rampalanır. */
    static void tekerGucunuSinirla(double[] guc, double[] hedef, double dt, double artisSiniri, boolean akici) {
        double enBuyukArtis = 0;
        double toplamArtis = 0;
        for (int i = 0; i < guc.length; i++) {
            double ayniYonGuc = guc[i] * hedef[i] > 0 ? Math.abs(guc[i]) : 0;
            guc[i] = Math.copySign(Math.min(ayniYonGuc, Math.abs(hedef[i])), hedef[i]);
            double artis = Math.abs(hedef[i] - guc[i]);
            enBuyukArtis = Math.max(enBuyukArtis, artis);
            toplamArtis += artis;
        }
        double tekTekerSiniri = Double.isFinite(artisSiniri)
                ? Math.max(0.05, Math.min(TEK_TEKER_ARTIS, artisSiniri)) : TEK_TEKER_ARTIS;
        double gerekenSure = enBuyukArtis / tekTekerSiniri;
        if (!akici) gerekenSure = Math.max(gerekenSure, toplamArtis / TOPLAM_TEKER_ARTIS);
        if (gerekenSure <= dt) {
            System.arraycopy(hedef, 0, guc, 0, guc.length);
            return;
        }
        double oran = dt / gerekenSure;
        for (int i = 0; i < guc.length; i++) {
            guc[i] += (hedef[i] - guc[i]) * oran;
        }
    }

    /**
     * Tekerlere son gönderilen güçler (solOn, solArka, sagOn, sagArka; NaN: henüz yok).
     * 2026-12-08: her setPower hub'a ayrı bir komut (~1-2 ms). Sürüşte, nişanda ve atış
     * kilidinde güç her döngü çok az değiştiği için 4 teker her döngü yeniden yazılıyordu.
     */
    private final double[] sonGuc = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    /** Bundan küçük güç değişikliği gönderilmez (%0,5: sürüşte hissedilmez). 0'a iniş hep yazılır. */
    private static final double GUC_ESIGI = 0.005;

    private void gucYaz(int i, DcMotorEx m, double g) {
        double son = sonGuc[i];
        if (Double.isNaN(son) || (g == 0 ? son != 0 : Math.abs(g - son) >= GUC_ESIGI)) {
            m.setPower(g);
            sonGuc[i] = g;
        }
    }

    /**
     * Hareket varken motorlar enkoderle hız kontrolünde (RUN_USING_ENCODER) çalışır.
     * Komut sıfırken hız kontrolü KAPATILIR (RUN_WITHOUT_ENCODER + BRAKE): yoksa hub'ın
     * kontrolcüsü robot itildiğinde hata biriktirir ve bırakınca tekerleri kendiliğinden
     * ters yöne çevirir. Mod sadece değiştiğinde gönderilir.
     */
    private boolean hizKontroluAcik = true;

    /** Aktif fren sona erip motorlar pasif frene geçti mi? */
    public boolean pasifFrende() {
        return !hizKontroluAcik;
    }

    // ---------------- Aktif fren ----------------
    /**
     * Komut sıfırlanınca (çubuk bırakıldı) robot hâlâ hareket ediyorsa en fazla bu kadar süre
     * AKTİF FREN yapılır: Pinpoint'ten ölçülen hızın tersi yönünde, hızla orantılı bir komut
     * verilir; robot neredeyse durunca kesilir (geri gitmeye başlamaz). Pasif fren (BRAKE) ve
     * "hız = 0" komutu zayıf kaldı: robotta ölçüldü, ~0.6 m/sn'den 18-26 cm kayıyordu.
     * Süre kısa tutulur ki robot durduktan sonra elle itilince hub hata biriktirmesin.
     */
    public static final long AKTIF_FREN_MS = 600;
    /** Ters komut: 1 mm/sn hız için güç (ve en fazla FREN_EN_FAZLA_GUC). */
    public static final double FREN_KAZANC = 0.0012;
    /** Dönüş freni: 1 derece/sn dönüş için güç. */
    public static final double FREN_DONUS_KAZANC = 0.003;
    public static final double FREN_EN_FAZLA_GUC = 0.7;
    /** Robot bu hızın altındaysa durmuş sayılır, aktif fren biter (mm/sn ve derece/sn). */
    private static final double FREN_DURMUS_MM_SN = 30;
    private static final double FREN_DURMUS_DERECE_SN = 10;
    private long frenBitisMs = 0;

    /** true: aktif fren sürüyor (ters yönde komut, hız kontrolü açık). false: pasif frene geç. */
    private boolean aktifFren() {
        if (!hizKontroluAcik || !pinpointHazir()) {
            return false;   // pasif fren veya geçerli hız ölçümü yok
        }
        long simdi = System.currentTimeMillis();
        if (frenBitisMs == 0) {
            frenBitisMs = simdi + AKTIF_FREN_MS;   // komut az önce sıfırlandı
        }
        double vx = pinpoint.getVelX(DistanceUnit.MM);
        double vy = pinpoint.getVelY(DistanceUnit.MM);
        double w = pinpoint.getHeadingVelocity(
                org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit.DEGREES); // sola +
        boolean hareketli = Math.hypot(vx, vy) > FREN_DURMUS_MM_SN || Math.abs(w) > FREN_DURMUS_DERECE_SN;
        if (simdi < frenBitisMs && hareketli) {
            double h = aciRad();
            double vIleri = vx * Math.cos(h) + vy * Math.sin(h);
            double vSola = -vx * Math.sin(h) + vy * Math.cos(h);
            // surRobot çerçevesi: ileri +, yan sağa +, dönüş saat yönünde +. Hepsi harekete TERS.
            double ileri = sinirla(-FREN_KAZANC * vIleri);
            double yan = sinirla(FREN_KAZANC * vSola);       // sola gidiyorsa sağa it
            double donus = sinirla(FREN_DONUS_KAZANC * w);   // sola dönüyorsa saat yönüne it
            tekerlereVer(ileri, yan, donus);
            return true;
        }
        frenBitisMs = 0;
        return false;
    }

    private static double sinirla(double v) {
        return Math.max(-FREN_EN_FAZLA_GUC, Math.min(FREN_EN_FAZLA_GUC, v));
    }

    private void hizKontrolu(boolean ac) {
        if (ac == hizKontroluAcik) {
            return;
        }
        hizKontroluAcik = ac;
        DcMotor.RunMode mod = ac ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        solOn.setMode(mod);
        solArka.setMode(mod);
        sagOn.setMode(mod);
        sagArka.setMode(mod);
    }

    /** Saha merkezli sürüş: "ileri" hep açının 0 olduğu yöndür. */
    public void surSaha(double ileri, double yan, double donus) {
        surSaha(ileri, yan, donus, 0);
    }

    /**
     * Saha merkezli sürüş, sürücünün baktığı yöne göre: "ileri" = surucuYonuRad yönü
     * (sürücüden uzağa). Kırmızıda 0, mavide π.
     */
    public void surSaha(double ileri, double yan, double donus, double surucuYonuRad) {
        surSaha(ileri, yan, donus, surucuYonuRad, TEK_TEKER_ARTIS);
    }

    public void surSaha(double ileri, double yan, double donus, double surucuYonuRad, double artisSiniri) {
        surSaha(ileri, yan, donus, surucuYonuRad, artisSiniri, false);
    }

    void surSaha(double ileri, double yan, double donus, double surucuYonuRad, double artisSiniri, boolean elleSurus) {
        double h = aciRad() - surucuYonuRad;
        double robotIleri = ileri * Math.cos(h) - yan * Math.sin(h);
        double robotYan = ileri * Math.sin(h) + yan * Math.cos(h);
        surRobot(robotIleri, robotYan, donus, artisSiniri, elleSurus);
    }

    /**
     * Saha üzerindeki bir noktaya (mm) ve açıya (derece) gitmek / orada durmak için gereken
     * robot çerçevesi güçlerini hesaplar (PcKontrol'deki odometri PD katsayılarıyla) ve
     * şaseyi sürer. Konum kilidi ve otonom için.
     *
     * @param maxGuc en yüksek güç (konum kilidinde düşük tutulur)
     */
    private final DonusPid kilitPid = new DonusPid();
    private long kilitSonNs = 0;

    public void konumaSur(double hedefX, double hedefY, double hedefAciDerece, double maxGuc) {
        double h = aciRad();
        double ex = hedefX - getX();
        double ey = hedefY - getY();
        double vx = pinpoint.getVelX(DistanceUnit.MM);
        double vy = pinpoint.getVelY(DistanceUnit.MM);
        double ux = PcKontrol.odoKp * ex - PcKontrol.odoKd * vx;
        double uy = PcKontrol.odoKp * ey - PcKontrol.odoKd * vy;
        double u = Math.hypot(ux, uy);
        if (u > maxGuc) {
            ux *= maxGuc / u;
            uy *= maxGuc / u;
        }
        double robotIleri = ux * Math.cos(h) + uy * Math.sin(h);
        double robotSola = -ux * Math.sin(h) + uy * Math.cos(h);

        double eh = Math.toRadians(hedefAciDerece) - h;
        while (eh > Math.PI) eh -= 2 * Math.PI;
        while (eh < -Math.PI) eh += 2 * Math.PI;
        double vh = pinpoint.getHeadingVelocity(
                org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit.DEGREES);
        // Konum kilidi: ortak PID (I terimi dahil; tolerans 1 derece, dt döngü başına ölçülür).
        long simdi = System.nanoTime();
        double dt = kilitSonNs == 0 ? 0.02 : (simdi - kilitSonNs) / 1e9;
        kilitSonNs = simdi;
        double w = kilitPid.hesapla(Math.toDegrees(eh), vh, dt, 1.0, maxGuc);

        surRobot(robotIleri, -robotSola, -w);
    }

    /** Atış kilidinde bu kadar (mm) hatanın üstünde sürtünmeyi yenecek en az güç eklenir. */
    private static final double KILIT_OLU_MM = 8;

    /**
     * ATIŞ KİLİDİ: robotu sahadaki (hx, hy) noktasında SERT tutar; dönüş dışarıdan (nişan PID).
     * - Hız kontrolü (motorların kendi hız PID'i) hep açık kalır, komut ~0 olsa bile: motorlar
     *   "hız = 0"ı aktif tutar, itmeye anında direnir (BRAKE'ten çok daha sert).
     * - Hız sönümü (kilitKd): itme başlar başlamaz, robot kaymadan karşı güç verir.
     * - Konum (kilitKp + kS): itilip kaydıysa geri getirir.
     */
    public void konumuTut(double hx, double hy, double donus) {
        double mx = Math.max(0, Math.min(1, PcKontrol.kilitMaxGuc));
        konumuTut(hx, hy, donus, mx, 1.0);
    }

    /** Normal sürüşte öteleme ve dönüş dahil her tekeri aynı üst sınırda tutar. */
    public void beklemeKonumunuTut(double hx, double hy, double donus, double maxGuc) {
        konumuTut(hx, hy, donus, maxGuc, maxGuc);
    }

    private void konumuTut(double hx, double hy, double donus, double mx, double tekerMaxGuc) {
        double h = aciRad();
        double ex = hx - getX();
        double ey = hy - getY();
        double vx = pinpoint.getVelX(DistanceUnit.MM);
        double vy = pinpoint.getVelY(DistanceUnit.MM);
        double ux = PcKontrol.kilitKp * ex - PcKontrol.kilitKd * vx;
        double uy = PcKontrol.kilitKp * ey - PcKontrol.kilitKd * vy;
        double e = Math.hypot(ex, ey);
        if (e > KILIT_OLU_MM) {
            ux += PcKontrol.odoKs * ex / e;
            uy += PcKontrol.odoKs * ey / e;
        }
        double u = Math.hypot(ux, uy);
        if (u > mx) {
            ux *= mx / u;
            uy *= mx / u;
        }
        double robotIleri = ux * Math.cos(h) + uy * Math.sin(h);
        double robotSola = -ux * Math.sin(h) + uy * Math.cos(h);
        frenBitisMs = 0;
        hizKontrolu(true);
        tekerlereVer(robotIleri, -robotSola, donus, tekerMaxGuc);
    }

    /** Tüm motorlara 0 güç (fren), sonra hız kontrolünü kapat. Sıra önemli: mod değişirken
     *  SDK son gücü tekrar gönderir, o yüzden önce 0 yazılır. */
    public void dur() {
        gucYaz(0, solOn, 0);
        gucYaz(1, solArka, 0);
        gucYaz(2, sagOn, 0);
        gucYaz(3, sagArka, 0);
        java.util.Arrays.fill(rampaGucu, 0);
        sonTekerKomutNs = 0;
        hizKontrolu(false);
    }

    public String enkoderMetni() {
        return String.format("LF %d  LB %d  RF %d  RB %d",
                solOn.getCurrentPosition(), solArka.getCurrentPosition(),
                sagOn.getCurrentPosition(), sagArka.getCurrentPosition());
    }
}
