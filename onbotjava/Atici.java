package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.List;

/**
 * İki shooter + feeder + intake (hepsi Expansion Hub'da).
 *   Port 1 "shooter2" : 1. shooter, goBILDA 6000 RPM, enkoderli -> hedef: PcKontrol.hedefRpm
 *   Port 0 "shooter1" : 2. shooter, goBILDA 6000 RPM, enkoderli -> hedef: PcKontrol.hedefRpm2
 *                       (nektar shooter; NEKTAR_SHOOTER_KAPALI = true iken hiç çalışmaz)
 *   Port 2 "feeder"   : REV HD Hex 12:1
 *   Port 3 "intake"   : REV HD Hex 5:1
 *
 * Her shooter kendi hızını kendi PIDF'iyle tutar (katsayılar ortak, sayfadan ayarlanır).
 *
 *   shooter : basılıyken iki shooter birlikte hedef RPM'lerine hızlanır
 *   ateş    : basılıyken shooter'lar döner; İKİSİ DE hedefe ulaşınca feeder başlar ve
 *             tuş bırakılana kadar hiç durmaz (atışta hız düşse bile).
 *   intake  : aç/kapa (%80). Shooter dönerken (hızlanma ya da ateş) intake gücü
 *             "shooter açıkken intake gücü"ne düşer (sayfadan, varsayılan 0.8);
 *             ateşte intake kapalı olsa bile bu güçle çalışır.
 *   ters    : basılıyken shooter'lar, feeder ve intake geri döner.
 */
public class Atici {

    // ---------------- AYARLA ----------------
    public static final boolean SHOOTER_ENKODER_VAR = true;
    public static final double SHOOTER_TIK_PER_TUR = 28.0;   // goBILDA 6000 RPM (1:1)
    /** Port 0 (2. shooter): topu atan yönde dönmüyorsa çevir. */
    public static final DcMotorSimple.Direction SHOOTER1_YON = DcMotorSimple.Direction.REVERSE;
    /** Port 1 (1. shooter): topu atan yönde dönmüyorsa çevir. */
    public static final DcMotorSimple.Direction SHOOTER2_YON = DcMotorSimple.Direction.FORWARD;
    /** Shooter doğru dönerken RPM eksi okunuyorsa true (kablo ters lehimliyse). */
    public static final boolean SHOOTER1_ENKODER_TERS = false;
    public static final boolean SHOOTER2_ENKODER_TERS = false;
    /** Intake topu içeri alan yönde dönmüyorsa çevir. */
    public static final DcMotorSimple.Direction INTAKE_YON = DcMotorSimple.Direction.FORWARD;
    /** Feeder topu shooter'a doğru itmiyorsa çevir. */
    public static final DcMotorSimple.Direction FEEDER_YON = DcMotorSimple.Direction.REVERSE;

    /** L1 / I ile açılan intake'in gücü (shooter kapalıyken). */
    public static final double INTAKE_NORMAL_GUC = 0.8;
    public static final double TERS_SHOOTER_GUC = 0.4;
    public static final double NOMINAL_VOLT = 12.0;
    /** kI yalnızca hata bu kadar RPM'in altındayken biriktirir. */
    public static final double I_BOLGE_RPM = 150;
    /**
     * Nektar shooter'ı (port 0 "shooter1", 2. shooter, hedefRpm2) iptal: motoru hiç güç almaz
     * (ters tuşunda da), feeder yalnızca 1. shooter'ın hızını bekler. 2026-12-05: iki shooter
     * birlikte akü gerilimini ~9 V'a düşürüyordu. Geri açmak için false yap.
     */
    public static final boolean NEKTAR_SHOOTER_KAPALI = true;

    // Akım sınırı (yumuşak kalkış). 2026-12-05: shooter'lar hızlanırken aküdeki 20 A ana sigorta
    // 2 kez attı. Duran motora tam güç verilince neredeyse kilitli rotor akımı çeker (~9 A); hız
    // arttıkça motorun ürettiği zıt gerilim akımı kendiliğinden düşürür. Bu yüzden güç,
    //   akım ~ (güç x akü - KE x rpm) / R  <=  PcKontrol.shooterAkimSiniri
    // olacak şekilde sınırlanır: düşük hızda kısılır, hız arttıkça sınır kalkar.
    // Motor: goBILDA 5203 6000 RPM 1:1 (12 V'ta kilitli 9,2 A, boşta 6000 rpm, 0,25 A).
    /** Motor sargı direnci (ohm) = 12 V / 9,2 A. */
    public static final double MOTOR_DIRENC_OHM = 12.0 / 9.2;
    /** Zıt gerilim sabiti (V / rpm) = (12 V - 0,25 A x R) / 6000 rpm. */
    public static final double MOTOR_KE_V_RPM = (12.0 - 0.25 * MOTOR_DIRENC_OHM) / 6000.0;
    // ----------------------------------------

    /** Bir shooter motoru ve onun hız kontrolü. */
    static final class Volan {
        final String ad;
        /** Konfigürasyondaki adı (akım değerini AkimKaydi'den almak için). */
        final String cfg;
        final DcMotorEx motor;
        final boolean enkoderTers;
        double rpm, guc, hamRpm;
        double integral, oncekiRpm;
        double p, i, d, f;

        Volan(String ad, String cfg, DcMotorEx motor, boolean enkoderTers) {
            this.ad = ad;
            this.cfg = cfg;
            this.motor = motor;
            this.enkoderTers = enkoderTers;
        }

        void olc() {
            double ham = motor.getVelocity() / SHOOTER_TIK_PER_TUR * 60.0;
            if (enkoderTers) ham = -ham;
            hamRpm = ham;
            rpm += (ham - rpm) * 0.5;
        }

        /** güç = (kF*hedef + kP*hata + kI*∫hata + kD*türev) * 12V / akü */
        double pidf(double hedef, double dt, double volt, double kF) {
            double hata = hedef - rpm;
            // I bölgesi: hızlanırken / atış düşüşünde integral birikmesin (aşma yapar);
            // yalnızca hedefe yakınken kalan küçük farkı kapatır.
            if (PcKontrol.kI > 0 && Math.abs(hata) < I_BOLGE_RPM) integral += hata * dt;
            else integral = 0;
            if (PcKontrol.kI > 0) {
                double sinir = 0.1 / PcKontrol.kI;
                integral = Math.max(-sinir, Math.min(sinir, integral));
            }
            double turev = oncekiRpm == 0 ? 0 : -(rpm - oncekiRpm) / dt;
            oncekiRpm = rpm;
            f = kF * hedef;
            p = PcKontrol.kP * hata;
            i = PcKontrol.kI * integral;
            d = PcKontrol.kD * turev;
            double g = (f + p + i + d) * NOMINAL_VOLT / volt;
            // Akım sınırı: bu hızda en fazla shooterAkimSiniri amper çekecek güç.
            akimSinirli = false;
            if (PcKontrol.shooterAkimSiniri > 0) {
                double enFazla = (MOTOR_KE_V_RPM * Math.max(0, rpm)
                        + PcKontrol.shooterAkimSiniri * MOTOR_DIRENC_OHM) / volt;
                if (g > enFazla) {
                    g = enFazla;
                    akimSinirli = true;
                }
            }
            return Math.max(0, Math.min(1, g));   // volan frenlenmez
        }

        /** Son pidf'te güç akım sınırına takıldı mı (yumuşak kalkış sürüyor). */
        boolean akimSinirli;

        void sifirla() {
            integral = 0;
            oncekiRpm = 0;
            p = i = d = f = 0;
            akimSinirli = false;
        }

        /** Motora son gönderilen güç (NaN: henüz gönderilmedi). */
        double yazilan = Double.NaN;

        /**
         * Gücü motora yazar; son gönderilenden GUC_ESIGI'nden az farklıysa yazmaz (her yazma
         * hub'a ayrı bir komut, Expansion Hub'da ~1-2 ms). 0'a inişler her zaman yazılır.
         */
        void gucVer(double g) {
            guc = g;
            if (Double.isNaN(yazilan) || (g == 0 ? yazilan != 0 : Math.abs(g - yazilan) >= GUC_ESIGI)) {
                motor.setPower(g);
                yazilan = g;
            }
        }
    }

    /** Shooter gücünde bundan küçük değişiklikler motora gönderilmez (~12 RPM). */
    private static final double GUC_ESIGI = 0.002;
    /** Feeder / intake'e son gönderilen güç (değişmedikçe tekrar gönderilmez). */
    private double feederYazilan = Double.NaN, intakeYazilan = Double.NaN;

    private final Volan shooterA;   // port 1, 1. shooter
    private final Volan shooterB;   // port 0, 2. shooter
    private final DcMotorEx feeder, intake;
    private final VoltageSensor aku;
    /** Hub'ların kendi ölçtüğü akım (sigortayı izlemek için): Control Hub ve Expansion Hub. */
    private final List<LynxModule> hublar;
    private double akimCH, akimEH, tepeCH, tepeEH;
    private final ElapsedTime voltSayac = new ElapsedTime();
    private final ElapsedTime hazirSayac = new ElapsedTime();

    private boolean intakeAcik;
    /** TeleOp'ta son bildirilen flower mek durumu. */
    private boolean flowerAcik;
    private String durum = "KAPALI";
    private double volt = 12;
    private boolean besliyor;          // ateş tuşu bırakılana kadar true kalır
    private boolean hazirlaniyor;      // shooter'lar dönüyor mu
    private double hazirOlmaSuresi = -1;

    // Atış istatistikleri (feeder durmasa da hız düşüşlerinden sayılır)
    private int atisSayisi;
    private final RpmCukuru sayac = new RpmCukuru();
    private double sonDusus;

    public Atici(HardwareMap hw) {
        // Her OpMode atış noktası testi KAPALI başlar (TeleOp'ta açık kalan test RPM'i otonoma geçmesin).
        AtisNoktaTesti.oturumBasladi();
        DcMotorEx a = hw.get(DcMotorEx.class, "shooter2");
        DcMotorEx b = hw.get(DcMotorEx.class, "shooter1");
        feeder = hw.get(DcMotorEx.class, "feeder");
        intake = hw.get(DcMotorEx.class, "intake");
        a.setDirection(SHOOTER2_YON);
        b.setDirection(SHOOTER1_YON);
        feeder.setDirection(FEEDER_YON);
        intake.setDirection(INTAKE_YON);
        DcMotorEx[] hepsi = {a, b, feeder, intake};
        for (DcMotorEx m : hepsi) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            // Gücü biz hesaplıyoruz; enkoderler yine okunur.
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(0);
        }
        a.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // volanlar serbest yavaşlasın
        b.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterA = new Volan("1. shooter (port 1)", "shooter2", a, SHOOTER2_ENKODER_TERS);
        shooterB = new Volan("2. shooter (port 0)", "shooter1", b, SHOOTER1_ENKODER_TERS);
        aku = hw.voltageSensor.iterator().next();
        volt = aku.getVoltage();
        hublar = hw.getAll(LynxModule.class);
    }

    /**
     * Hub akımlarını alır. donanimdan false ise AkimKaydi'nin son ölçtüğü (taze) değerler
     * kullanılır, ek donanım okuması yapılmaz; taze değer yoksa o hub atlanır (eski değer kalır).
     */
    private void akimOku(boolean donanimdan) {
        for (LynxModule hub : hublar) {
            try {
                double a = donanimdan ? hub.getCurrent(CurrentUnit.AMPS)
                        : AkimKaydi.tazeHubAkimi(hub.isParent());
                if (Double.isNaN(a)) continue;
                if (hub.isParent()) {
                    akimCH = a;
                    tepeCH = Math.max(tepeCH, a);
                } else {
                    akimEH = a;
                    tepeEH = Math.max(tepeEH, a);
                }
            } catch (Exception e) {
                // akım okuması yalnızca bilgi için; sürüşü / atışı etkilemesin
            }
        }
    }

    /** Control Hub'ın ölçtüğü akım (A). */
    public double akimCH() {
        return akimCH;
    }

    /** Expansion Hub'ın ölçtüğü akım (A). */
    public double akimEH() {
        return akimEH;
    }

    public void intakeAcKapa() {
        intakeAcik = !intakeAcik;
    }

    public boolean intakeAcik() {
        return intakeAcik;
    }

    /**
     * Flower mek açık mı (TeleOp her döngüde bildirir).
     * Flower açılınca intake de açılır, kapanınca kapanır; arada intake tuşu (LB / L1)
     * her zaman intake'i açıp kapatabilir. (Eskiden flower açıkken intake tuşla
     * kapatılamıyordu: TeleOp önceki OpMode'dan kalan "flower açık" bilgisiyle başlayınca
     * intake hemen dönüp hiç durmuyordu.)
     */
    public void flowerAcik(boolean acik) {
        if (acik != flowerAcik) {
            intakeAcik = acik;
        }
        flowerAcik = acik;
    }

    /**
     * true iken besleme başlamış olsa da feeder bekler (TeleOp: robot itilip atış bölgesinden
     * ya da nişandan çıktı). Geri gelince kendiliğinden devam eder.
     */
    public volatile boolean beslemeBeklet = false;

    /** Ateşte feeder beslemeye başladı mı (otonom, atış süresini buradan sayar). */
    public boolean besliyor() {
        return besliyor;
    }

    public void intakeKapat() {
        intakeAcik = false;
    }

    // ---- Maç kaydı (MacKaydi) için okumalar ----
    /** Bu OpMode başından beri hız düşüşlerinden sayılan top sayısı. */
    public int atisSayisi() {
        return atisSayisi;
    }

    /** Son hızlanmada iki shooter'ın hedefe ulaşma süresi (sn); henüz ulaşmadıysa -1. */
    public double hazirOlmaSuresi() {
        return hazirOlmaSuresi;
    }

    /** 1. shooter (port 1) ölçülen RPM. */
    public double rpm1() {
        return shooterA.rpm;
    }

    /** 2. shooter (port 0) ölçülen RPM. */
    public double rpm2() {
        return shooterB.rpm;
    }

    public double volt() {
        return volt;
    }

    /** Atış mesafesi (mm); < 0 ise sayfadaki RPM'ler aynen kullanılır (TeleOp). */
    private double atisMesafesi = -1;

    /**
     * Otonom: atışın yapılacağı mesafe (robot merkezinden hücre girişine, mm). Hedef RPM'ler
     * AtisTablosu ile bu mesafeye göre ölçeklenir. -1: ölçekleme yok.
     */
    public void atisMesafesiAyarla(double mesafeMm) {
        atisMesafesi = mesafeMm;
    }

    /** TeleOp tam manuel modda (Back / Share) 1. shooter'ın sabit hedefi; mesafe / tablo kullanılmaz. */
    public static final double MANUEL_RPM = 2900;
    private boolean manuel = false;

    /** TeleOp tam manuel mod: true iken hedef sabit MANUEL_RPM. */
    public void manuelAyarla(boolean manuel) {
        this.manuel = manuel;
    }

    /** TeleOp: robotun bulunduğu yarıdaki hücre girişine şu anki uzaklığı (mm); NaN: bilinmiyor. */
    private double canliMesafe = Double.NaN;

    /** RobotCekirdek her döngüde yazar (lineer RPM tablosu TeleOp'ta bu mesafeyle çalışır). */
    public void canliMesafeAyarla(double mesafeMm) {
        canliMesafe = mesafeMm;
    }

    /**
     * 1. shooter'ın (port 1) şu anki hedefi. Sıra: atış noktası testi açıksa test RPM'i;
     * TeleOp'ta etkin ölçüm tablosu sabit nokta ayarından önce gelir. Otonomda sabit nokta
     * ayarı önceliklidir. Diğer durumda sayfadaki RPM kullanılır (otonomda mesafeye ölçeklenir).
     */
    public double hedef1() {
        if (manuel) {
            return MANUEL_RPM;
        }
        if (AtisNoktaTesti.testModu && AtisNoktaTesti.testRpm > 0) {
            return AtisNoktaTesti.testRpm;
        }
        double tablo = AtisNoktaTesti.kullanilacakRpm(atisMesafesi >= 0 ? atisMesafesi : canliMesafe);
        if (sabitNoktaKullan(tablo)) {
            return PcKontrol.sabitNoktaRpm;
        }
        if (!Double.isNaN(tablo)) {
            return tablo;
        }
        return hedefRpm(PcKontrol.hedefRpm);
    }

    /** Sabit atış RPM'i, TeleOp'ta ölçüm tablosu değer üretmediğinde kullanılır. */
    private boolean sabitNoktaKullan(double tabloRpm) {
        double d = atisMesafesi >= 0 ? atisMesafesi : canliMesafe;
        return !Double.isNaN(d) && PcKontrol.sabitNoktaRpm > 0
                && (atisMesafesi >= 0 || Double.isNaN(tabloRpm))
                && Math.abs(d - Saha.ATIS_MESAFESI_MM) <= PcKontrol.SABIT_NOKTA_PAYI_MM;
    }

    /** Ekranda: 1. shooter'ın hedefi nereden geliyor. */
    private String rpmKaynagi() {
        if (manuel) {
            return String.format("MANUEL MOD (sabit %.0f RPM)", MANUEL_RPM);
        }
        if (AtisNoktaTesti.testModu && AtisNoktaTesti.testRpm > 0) {
            return "ATIS NOKTASI TESTI (sayfadan / Y-A ile ayarlanir)";
        }
        double d = atisMesafesi >= 0 ? atisMesafesi : canliMesafe;
        double tablo = AtisNoktaTesti.kullanilacakRpm(d);
        if (sabitNoktaKullan(tablo)) {
            return String.format("SABIT NOKTA (girise %.0f mm, %.0f RPM)", d, PcKontrol.sabitNoktaRpm);
        }
        if (!Double.isNaN(tablo)) {
            return String.format("TABLO (girise %.0f mm, lineer)", d);
        }
        return atisMesafesi >= 0 ? "sayfa x balistik carpan" : "sayfadaki hedef RPM";
    }

    /** 2. shooter'ın (port 0) şu anki hedefi (mesafe ölçeklemesi dahil); iptalse 0. */
    public double hedef2() {
        return NEKTAR_SHOOTER_KAPALI ? 0 : hedefRpm(PcKontrol.hedefRpm2);
    }

    /** Shooter komutu açıkken şaseye geçici kalkış payını azaltması için bildirilir. */
    public boolean hedefHiziBekliyor() {
        double hedef = hedef1();
        return hedef > 0 && !shooterHazir(shooterA, hedef);
    }

    private static boolean shooterHazir(Volan volan, double hedef) {
        return hedef > 0 && Math.abs(volan.rpm - hedef) <= PcKontrol.hazirTolerans;
    }

    /** Mesafe uyarıları için sayfadaki en yüksek hedef (iptal edilen shooter sayılmaz). */
    private static double enYuksekSayfaRpm() {
        return NEKTAR_SHOOTER_KAPALI ? PcKontrol.hedefRpm : Math.max(PcKontrol.hedefRpm, PcKontrol.hedefRpm2);
    }

    private double hedefRpm(double sayfadaki) {
        return atisMesafesi < 0 ? sayfadaki : AtisTablosu.rpm(sayfadaki, atisMesafesi);
    }

    /**
     * @param shooterIstek shooter'ları hızlandır (R2 / G basılı)
     * @param ates         ateş (L2 / T basılı)
     * @param ters         her şey geri (daire / V basılı)
     * @param baglanti     false ise her şey durur
     */
    public void guncelle(double dt, boolean shooterIstek, boolean ates, boolean ters, boolean baglanti) {
        guncelle(dt, shooterIstek, ates, ters, baglanti, true);
    }

    private boolean sonNisanHazir = true;
    private boolean sonFeederManuel = false;
    private static final long FEEDER_TOP_ARASI_NS = 250_000_000L;
    private long feederAraBitisNs;
    private final IntakeKurtarma intakeKurtarma = new IntakeKurtarma();
    static final double INTAKE_KURTARMA_GERI_GUC = 0.55;

    static final class IntakeKurtarma {
        private static final double TOP_ARASI_SN = 0.50;
        private static final double GECIKME_TOLERANSI_SN = 0.20;
        private static final double GERI_SN = 0.12;
        private static final double ILERI_SN = 0.50;
        private static final int MAX_DENEME = 3;
        enum Asama { NORMAL, GERI, ILERI }

        private Asama asama = Asama.NORMAL;
        private double sure;
        private int deneme;

        Asama guncelle(double dt) {
            if (asama == Asama.NORMAL && deneme >= MAX_DENEME) return asama;
            sure += dt;
            if (asama == Asama.GERI) {
                if (sure >= GERI_SN) gec(Asama.ILERI);
            } else {
                double bekleme = asama == Asama.ILERI ? ILERI_SN : TOP_ARASI_SN + GECIKME_TOLERANSI_SN;
                if (sure >= bekleme) {
                    if (deneme < MAX_DENEME) {
                        deneme++;
                        gec(Asama.GERI);
                    } else {
                        beklet();
                    }
                }
            }
            return asama;
        }

        // Nişan veya hız beklerken yarım kalan darbeyi iptal et, hakkı yenileme.
        void beklet() {
            gec(Asama.NORMAL);
        }

        void sifirla() {
            deneme = 0;
            beklet();
        }

        private void gec(Asama yeniAsama) {
            asama = yeniAsama;
            sure = 0;
        }
    }

    /**
     * @param nisanHazir robot hedefe döndü mü; feeder ancak shooter'lar hızdayken VE nişan
     *                   hazırken başlar; otomatik beslemede top aralarında duraklar.
     */
    public void guncelle(double dt, boolean shooterIstek, boolean ates, boolean ters, boolean baglanti,
                         boolean nisanHazir) {
        guncelle(dt, shooterIstek, ates, ters, baglanti, nisanHazir, false, true);
    }

    /**
     * @param feederManuel basılıyken feeder elle çalışır (shooter hızına ve nişana bakmaz);
     *                     ters tuşu basılıysa ters öncelikli.
     */
    public void guncelle(double dt, boolean shooterIstek, boolean ates, boolean ters, boolean baglanti,
                         boolean nisanHazir, boolean feederManuel) {
        guncelle(dt, shooterIstek, ates, ters, baglanti, nisanHazir, feederManuel, true);
    }

    private void guncelle(double dt, boolean shooterIstek, boolean ates, boolean ters, boolean baglanti,
                          boolean nisanHazir, boolean feederManuel, boolean kurtarmaIzinli) {
        sonNisanHazir = nisanHazir;
        sonFeederManuel = feederManuel && baglanti && !ters;
        if (dt <= 0) dt = 0.02;
        // Akü ve hub akımı: AkimKaydi zaten ölçüyorsa ondan (ek okuma yok, her döngü güncel);
        // ölçmüyorsa (kapalı / başka OpMode) 0,25 sn'de bir kendimiz okuruz.
        double tazeVolt = AkimKaydi.tazeVolt();
        if (!Double.isNaN(tazeVolt)) {
            volt = Math.max(7, tazeVolt);
            akimOku(false);
        } else if (voltSayac.seconds() > 0.25) {
            volt = Math.max(7, aku.getVoltage());
            akimOku(true);
            voltSayac.reset();
        }
        shooterA.olc();
        shooterB.olc();

        double hedefA = hedef1();
        double hedefB = hedef2();
        double aGuc = 0, bGuc = 0, fGuc = 0;
        double iGuc = intakeAcik ? INTAKE_NORMAL_GUC : 0;
        IntakeKurtarma.Asama kurtarma = IntakeKurtarma.Asama.NORMAL;

        if (!baglanti) {
            iGuc = 0;
            durum = "KAPALI";
            kapat();
        } else if (ters) {
            aGuc = -TERS_SHOOTER_GUC;
            bGuc = NEKTAR_SHOOTER_KAPALI ? 0 : -TERS_SHOOTER_GUC;
            fGuc = -1.0;
            iGuc = -1.0;
            durum = "TERS";
            kapat();
        } else if (shooterIstek || ates) {
            if (!hazirlaniyor) {
                hazirlaniyor = true;
                hazirSayac.reset();
                hazirOlmaSuresi = -1;
            }
            aGuc = shooterA.pidf(hedefA, dt, volt, PcKontrol.kF);    // port 1
            // port 0 (nektar shooter): iptalse hiç güç verilmez ve hazır sayılır
            bGuc = NEKTAR_SHOOTER_KAPALI ? 0 : shooterB.pidf(hedefB, dt, volt, PcKontrol.kF2);
            boolean aHazir = shooterHazir(shooterA, hedefA);
            boolean bHazir = NEKTAR_SHOOTER_KAPALI
                    || shooterHazir(shooterB, hedefB);
            boolean hazir = aHazir && bHazir;
            if (hazir && hazirOlmaSuresi < 0) {
                hazirOlmaSuresi = hazirSayac.seconds();
            }

            // Shooter dönerken intake yavaş: açıksa yavaşlar, ateşte kapalıysa da çalışır.
            if (intakeAcik || ates) {
                iGuc = PcKontrol.intakeGucu;
            }

            if (ates) {
                if (!besliyor && hazir && nisanHazir && !beslemeBeklet) {
                    besliyor = true;   // seri başladı; her döngüde nişan ve RPM yeniden kontrol edilir
                }
                boolean besle = besliyor && nisanHazir && !beslemeBeklet;
                long simdiNs = System.nanoTime();
                boolean topArasi = feederAraBitisNs != 0 && feederAraBitisNs - simdiNs > 0;
                if (besle) {
                    fGuc = PcKontrol.feederGucu;
                    if (fGuc > 0) {
                        boolean dususte = sayac.dususte();
                        // Arada yeni çukur arama; başlayan çukuru saymak için toparlanmayı izle.
                        if (!topArasi || dususte || sonFeederManuel) {
                            atisSay(hedefA, hedefB);
                            if (!sonFeederManuel && !dususte && sayac.dususte()) {
                                feederAraBitisNs = simdiNs + FEEDER_TOP_ARASI_NS;
                                topArasi = true;
                            }
                        }
                    } else {
                        sayac.sifirla();
                    }
                    if (topArasi || !hazir) fGuc = 0;
                    if (kurtarmaIzinli && !sonFeederManuel && iGuc > 0 && fGuc > 0) {
                        kurtarma = intakeKurtarma.guncelle(dt);
                        if (kurtarma == IntakeKurtarma.Asama.GERI) {
                            iGuc = -Math.min(iGuc, INTAKE_KURTARMA_GERI_GUC);
                            fGuc = 0;
                        }
                    } else {
                        intakeKurtarma.beklet();
                    }
                } else {
                    sayac.sifirla();
                    intakeKurtarma.beklet();
                }
                if (!sonFeederManuel && (!nisanHazir || beslemeBeklet || !hazir)
                        && kurtarma != IntakeKurtarma.Asama.GERI) iGuc = 0;
                durum = kurtarma == IntakeKurtarma.Asama.GERI ? "ATES - INTAKE KURTARMA: GERI"
                        : kurtarma == IntakeKurtarma.Asama.ILERI ? "ATES - INTAKE KURTARMA: ILERI"
                        : besle && !hazir ? "ATES - RPM TOLERANS DISINDA"
                        : besle && topArasi && !sonFeederManuel ? "ATES - TOP ARASI (0.25 sn)"
                        : besle ? "ATES - BESLIYOR (tusu birakinca durur)"
                        : besliyor ? "ATES - ITILDI: robot bolgeye / nisana donene kadar feeder bekliyor"
                        : (!hazir ? (NEKTAR_SHOOTER_KAPALI ? "ATES - SHOOTER HEDEF HIZI BEKLENIYOR"
                                : "ATES - IKI SHOOTER DA HEDEF HIZI BEKLENIYOR")
                        : "ATES - ROBOT HEDEFE DONUYOR");
            } else {
                besliyor = false;
                feederAraBitisNs = 0;
                sayac.sifirla();
                intakeKurtarma.sifirla();
                durum = !hazir ? "HIZLANIYOR"
                        : NEKTAR_SHOOTER_KAPALI ? "HAZIR (shooter hedef hizda)" : "HAZIR (ikisi de hedef hizda)";
            }
        } else {
            durum = "KAPALI";
            kapat();
        }

        shooterA.gucVer(aGuc);
        shooterB.gucVer(bGuc);
        if (sonFeederManuel) {
            fGuc = PcKontrol.feederGucu;   // elle feeder (kare / X)
        }
        feederVer(fGuc);
        intakeVer(iGuc);
    }

    private void feederVer(double g) {
        if (g != feederYazilan) {
            feeder.setPower(g);
            feederYazilan = g;
        }
    }

    private void intakeVer(double g) {
        if (g != intakeYazilan) {
            intake.setPower(g);
            intakeYazilan = g;
        }
    }

    // Son dörtlü kayıtta ardışık dipler arasında en küçük yükseliş 41 RPM.
    // Tahmini top geçişi kurtarma zamanlayıcısını yeniler.
    static final class RpmCukuru {
        private static final double MIN_DUSUS = 70;
        private static final double MIN_YUKSELIS = 35;
        private double tepe = Double.NaN;
        private double dip = Double.NaN;
        double sonDusus;

        boolean dususte() {
            return !Double.isNaN(dip);
        }

        boolean guncelle(double rpm, double hedef) {
            if (hedef <= 0 || rpm <= 0) {
                sifirla();
                return false;
            }
            if (Double.isNaN(tepe)) tepe = rpm;
            if (Double.isNaN(dip)) {
                tepe = Math.max(tepe, rpm);
                if (tepe - rpm >= MIN_DUSUS && hedef - rpm >= MIN_DUSUS) dip = rpm;
                return false;
            }
            dip = Math.min(dip, rpm);
            if (rpm - dip < MIN_YUKSELIS) return false;
            sonDusus = Math.max(0, hedef - dip);
            tepe = rpm;
            dip = Double.NaN;
            return true;
        }

        void sifirla() {
            tepe = Double.NaN;
            dip = Double.NaN;
        }
    }

    private void atisSay(double hedefA, double hedefB) {
        double fark = hedefA - shooterA.rpm;
        if (!NEKTAR_SHOOTER_KAPALI) fark = Math.max(fark, hedefB - shooterB.rpm);
        if (sayac.guncelle(hedefA - fark, hedefA)) {
            intakeKurtarma.sifirla();
            atisSayisi++;
            sonDusus = sayac.sonDusus;
        }
    }

    private void kapat() {
        feederAraBitisNs = 0;
        intakeKurtarma.sifirla();
        besliyor = false;
        hazirlaniyor = false;
        sayac.sifirla();
        shooterA.sifirla();
        shooterB.sifirla();
    }

    public void dur() {
        feederAraBitisNs = 0;
        sayac.sifirla();
        intakeKurtarma.sifirla();
        shooterA.gucVer(0);
        shooterB.gucVer(0);
        feederVer(0);
        intakeVer(0);
    }

    public String durumMetni() {
        StringBuilder sb = new StringBuilder();
        sb.append(String.format("Shooter  : %s\n", durum));
        sb.append(String.format("RPM      : hedef %.0f <- %s\n", hedef1(), rpmKaynagi()));
        if (atisMesafesi >= 0) {
            sb.append(String.format("Mesafe   : girise %.0f mm -> RPM x%.3f (sayfa %s, %.0f mm'ye gore)\n",
                    atisMesafesi, AtisTablosu.carpan(atisMesafesi),
                    NEKTAR_SHOOTER_KAPALI ? String.format("%.0f", PcKontrol.hedefRpm)
                            : String.format("%.0f / %.0f", PcKontrol.hedefRpm, PcKontrol.hedefRpm2),
                    AtisTablosu.REFERANS_MM));
            if (AtisTablosu.cokYakin(enYuksekSayfaRpm(), atisMesafesi)) {
                sb.append(String.format("  UYARI: hucreye fazla yakin; gereken hiz %.0f RPM sinirini asiyor."
                        + " Top kisa kalabilir, daha uzaktan at (~1100 mm ve ustu).\n", AtisTablosu.EN_FAZLA_RPM));
            }
        }
        volanSatiri(sb, shooterA, hedef1(), PcKontrol.kF);
        if (NEKTAR_SHOOTER_KAPALI) {
            sb.append(shooterB.ad).append(" : IPTAL (nektar shooter; motor hic calismaz)\n");
        } else {
            volanSatiri(sb, shooterB, hedef2(), PcKontrol.kF2);
        }
        if (hazirlaniyor && hazirOlmaSuresi >= 0) {
            sb.append(String.format("Hazir    : %s %.2f sn'de hedefe ulasti\n",
                    NEKTAR_SHOOTER_KAPALI ? "shooter" : "ikisi", hazirOlmaSuresi));
        }
        sb.append(String.format("Intake   : %s (%.0f%%; shooter acikken %.0f%%)  %s   Feeder %.0f%%  %s\n",
                intakeAcik ? (flowerAcik ? "ACIK (flower ile acildi)" : "ACIK") : "kapali", INTAKE_NORMAL_GUC * 100,
                PcKontrol.intakeGucu * 100, akimMetni("intake", intake),
                PcKontrol.feederGucu * 100, akimMetni("feeder", feeder)));
        sb.append(String.format("Atis     : %d top (RPM tahmini)%s\n", atisSayisi,
                atisSayisi > 0 ? String.format("   son atista hiz %.0f RPM dustu", sonDusus) : ""));
        sb.append(String.format("Aku      : %.2f V\n", volt));
        sb.append(String.format("Akim     : Control Hub %.1f A, Expansion Hub %.1f A  (en yuksek %.1f / %.1f A)\n",
                akimCH, akimEH, tepeCH, tepeEH));
        return sb.toString();
    }

    /** Motor akımı (A): AkimKaydi'nin son ölçümü (döngüye ek okuma yok); yoksa doğrudan okunur. */
    private static double akim(String cfg, DcMotorEx m) {
        double a = AkimKaydi.motorAkimi(cfg);
        if (!Double.isNaN(a)) return a;
        try {
            return m.getCurrent(CurrentUnit.AMPS);
        } catch (Exception e) {
            return Double.NaN;
        }
    }

    /** "3.4 A (en yuksek 5.2)" */
    private static String akimMetni(String cfg, DcMotorEx m) {
        double a = akim(cfg, m);
        double tepe = AkimKaydi.motorTepeAkimi(cfg);
        if (Double.isNaN(a)) return "akim ?";
        return Double.isNaN(tepe) ? String.format("%.1f A", a) : String.format("%.1f A (en yuksek %.1f)", a, tepe);
    }

    private void volanSatiri(StringBuilder sb, Volan v, double hedef, double kF) {
        sb.append(String.format("%s : hedef %.0f  olculen %.0f RPM  guc %.2f  %.1f A%s\n",
                v.ad, hedef, v.rpm, v.guc, akim(v.cfg, v.motor),
                v.akimSinirli ? String.format("  (yumusak kalkis: en fazla %.0f A)", PcKontrol.shooterAkimSiniri) : ""));
        if (kF > 0 && hedef > 0) {
            // kF = 12 V'ta 1 RPM için güç -> tam güçte (1.0) bu aküyle ulaşılabilecek yaklaşık hız
            double enFazlaRpm = (volt / NOMINAL_VOLT) / kF;
            if (hedef > enFazlaRpm - PcKontrol.hazirTolerans) {
                sb.append(String.format("  UYARI: bu hedef bu akuyle ulasilamaz (kF'ye gore en fazla ~%.0f RPM);"
                        + " shooter hazir olmaz, feeder baslamaz. Hedefi dusur ya da max testini yenile.\n",
                        enFazlaRpm));
            }
        }
        if (v.guc > 0.3 && Math.abs(v.rpm) < 50) {
            sb.append("  UYARI: guc var ama hiz okunmuyor; bu shooter'in enkoder kablosunu kontrol et.\n");
        }
        if (v.guc > 0.2 && v.rpm < -50) {
            sb.append("  UYARI: hiz eksi okunuyor; motor ya da enkoder ters (Atici.java ayarlari).\n");
        }
    }
}
