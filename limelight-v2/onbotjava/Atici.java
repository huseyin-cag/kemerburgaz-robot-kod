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
    private static class Volan {
        final String ad;
        /** Konfigürasyondaki adı (akım değerini AkimKaydi'den almak için). */
        final String cfg;
        final DcMotorEx motor;
        final boolean enkoderTers;
        double rpm, guc;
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
            rpm += (ham - rpm) * 0.5;
        }

        /** güç = (kF*hedef + kP*hata + kI*∫hata + kD*türev) * 12V / akü */
        double pidf(double hedef, double dt, double volt, double kF) {
            double hata = hedef - rpm;
            // I bölgesi: hızlanırken / atış düşüşünde integral birikmesin (aşma yapar);
            // yalnızca hedefe yakınken kalan küçük farkı kapatır.
            if (Math.abs(hata) < I_BOLGE_RPM) integral += hata * dt;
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

        void gucVer(double g) {
            guc = g;
            motor.setPower(g);
        }
    }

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
    /** Flower mek açıkken intake, intake tuşundan bağımsız olarak açıkmış gibi çalışır. */
    private boolean flowerAcik;
    private String durum = "KAPALI";
    private double volt = 12;
    private boolean besliyor;          // ateş tuşu bırakılana kadar true kalır
    private boolean hazirlaniyor;      // shooter'lar dönüyor mu
    private double hazirOlmaSuresi = -1;

    // Atış istatistikleri (feeder durmasa da hız düşüşlerinden sayılır)
    private int atisSayisi;
    private boolean dususte;
    private double sonDusus, enDusukBuAtis;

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

    /** Hub akımlarını okur (her 0,25 sn'de, akü gerilimiyle birlikte). Okunamazsa eski değer kalır. */
    private void akimOku() {
        for (LynxModule hub : hublar) {
            try {
                double a = hub.getCurrent(CurrentUnit.AMPS);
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
     * Flower mek açık mı (TeleOp her döngüde, otonom her değişimde bildirir).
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
     * "maçta tabloyu kullan" açıksa ölçülen tablodan mesafeye göre lineer (AtisNoktaTesti);
     * yoksa sayfadaki RPM (otonomda AtisTablosu'nun balistik mesafe ölçeklemesiyle).
     */
    public double hedef1() {
        if (manuel) {
            return MANUEL_RPM;
        }
        if (AtisNoktaTesti.testModu && AtisNoktaTesti.testRpm > 0) {
            return AtisNoktaTesti.testRpm;
        }
        if (sabitNoktada()) {
            return PcKontrol.sabitNoktaRpm;
        }
        double tablo = AtisNoktaTesti.kullanilacakRpm(atisMesafesi >= 0 ? atisMesafesi : canliMesafe);
        if (!Double.isNaN(tablo)) {
            return tablo;
        }
        return hedefRpm(PcKontrol.hedefRpm);
    }

    /** Robot sabit atış noktasının mesafesinde mi (girişe 1195 mm ± pay). */
    private boolean sabitNoktada() {
        double d = atisMesafesi >= 0 ? atisMesafesi : canliMesafe;
        return !Double.isNaN(d) && PcKontrol.sabitNoktaRpm > 0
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
        if (sabitNoktada()) {
            return String.format("SABIT NOKTA (girise %.0f mm, %.0f RPM)", d, PcKontrol.sabitNoktaRpm);
        }
        if (!Double.isNaN(AtisNoktaTesti.kullanilacakRpm(d))) {
            return String.format("TABLO (girise %.0f mm, lineer)", d);
        }
        return atisMesafesi >= 0 ? "sayfa x balistik carpan" : "sayfadaki hedef RPM";
    }

    /** 2. shooter'ın (port 0) şu anki hedefi (mesafe ölçeklemesi dahil); iptalse 0. */
    public double hedef2() {
        return NEKTAR_SHOOTER_KAPALI ? 0 : hedefRpm(PcKontrol.hedefRpm2);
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
    private final IntakeKurtarma intakeKurtarma = new IntakeKurtarma();
    static final double INTAKE_KURTARMA_GERI_GUC = 0.55;

    static final class IntakeKurtarma {
        private static final double TOP_ARASI_SN = 0.50;
        private static final double GECIKME_TOLERANSI_SN = 0.20;
        private static final double GERI_SN = 0.12;
        private static final double ILERI_SN = 0.50;
        private static final double TOP_GECISI_DUSUS_RPM = 90;
        private static final double YENIDEN_KUR_RPM = 50;

        enum Asama { NORMAL, GERI, ILERI }

        private Asama asama = Asama.NORMAL;
        private double sure;
        private boolean dususte;

        Asama guncelle(double dt, double rpmFarki) {
            if (rpmFarki < YENIDEN_KUR_RPM) dususte = false;
            if (!dususte && rpmFarki >= TOP_GECISI_DUSUS_RPM) {
                dususte = true;
                asama = Asama.NORMAL;
                sure = 0;
                return asama;
            }

            sure += Math.min(dt, 0.05);
            switch (asama) {
                case NORMAL:
                    if (sure >= TOP_ARASI_SN + GECIKME_TOLERANSI_SN) gec(Asama.GERI);
                    break;
                case GERI:
                    if (sure >= GERI_SN) gec(Asama.ILERI);
                    break;
                case ILERI:
                    if (sure >= ILERI_SN) gec(Asama.GERI);
                    break;
            }
            return asama;
        }

        void sifirla() {
            gec(Asama.NORMAL);
            dususte = false;
        }

        private void gec(Asama yeniAsama) {
            asama = yeniAsama;
            sure = 0;
        }
    }

    /**
     * @param nisanHazir robot hedefe döndü mü; feeder ancak shooter'lar hızdayken VE nişan
     *                   hazırken başlar (başladıktan sonra tuş bırakılana kadar durmaz).
     */
    public void guncelle(double dt, boolean shooterIstek, boolean ates, boolean ters, boolean baglanti,
                         boolean nisanHazir) {
        guncelle(dt, shooterIstek, ates, ters, baglanti, nisanHazir, false, false);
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
        if (voltSayac.seconds() > 0.25) {
            volt = Math.max(7, aku.getVoltage());
            akimOku();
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
            boolean aHazir = hedefA > 0 && shooterA.rpm >= hedefA - PcKontrol.hazirTolerans;
            boolean bHazir = NEKTAR_SHOOTER_KAPALI
                    || (hedefB > 0 && shooterB.rpm >= hedefB - PcKontrol.hazirTolerans);
            boolean hazir = aHazir && bHazir;
            if (hazir && hazirOlmaSuresi < 0) {
                hazirOlmaSuresi = hazirSayac.seconds();
            }

            // Shooter dönerken intake yavaş: açıksa yavaşlar, ateşte kapalıysa da çalışır.
            if (intakeAcik || ates) {
                iGuc = PcKontrol.intakeGucu;
            }

            if (ates) {
                if (!besliyor && hazir && nisanHazir) {
                    besliyor = true;   // atış başladı (nişan bir kez tuttu); tuş bırakılana kadar sürer
                }
                // 2026-12-06: bir kez hizalanıp (nişan + hız) besleme başlayınca feeder tuş
                // bırakılana kadar DURMAZ; toplar arasında hızın toparlanması beklenmez.
                boolean besle = besliyor && !beslemeBeklet;
                if (besle) {
                    fGuc = PcKontrol.feederGucu;
                    if (kurtarmaIzinli && !sonFeederManuel && iGuc > 0 && fGuc > 0) {
                        // Mevcut atış sayacı daha büyük düşüş ister. Kurtarma, daha küçük top
                        // geçişlerini de algılar fakat maçın atış sayacını değiştirmez.
                        double rpmFarki = NEKTAR_SHOOTER_KAPALI ? hedefA - shooterA.rpm
                                : Math.max(hedefA - shooterA.rpm, hedefB - shooterB.rpm);
                        kurtarma = intakeKurtarma.guncelle(dt, rpmFarki);
                        if (kurtarma == IntakeKurtarma.Asama.GERI) {
                            iGuc = -Math.min(iGuc, INTAKE_KURTARMA_GERI_GUC);
                            fGuc = 0;
                        }
                    } else {
                        intakeKurtarma.sifirla();
                    }
                } else {
                    intakeKurtarma.sifirla();
                }
                if (besliyor) {
                    atisSay(hedefA, hedefB);
                }
                durum = kurtarma == IntakeKurtarma.Asama.GERI ? "ATES - INTAKE KURTARMA: GERI"
                        : kurtarma == IntakeKurtarma.Asama.ILERI ? "ATES - INTAKE KURTARMA: ILERI"
                        : besle ? "ATES - BESLIYOR (tusu birakinca durur)"
                        : besliyor ? "ATES - ITILDI: robot bolgeye / nisana donene kadar feeder bekliyor"
                        : (!hazir ? (NEKTAR_SHOOTER_KAPALI ? "ATES - SHOOTER HEDEF HIZI BEKLENIYOR"
                                : "ATES - IKI SHOOTER DA HEDEF HIZI BEKLENIYOR")
                        : "ATES - ROBOT HEDEFE DONUYOR");
            } else {
                besliyor = false;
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
        feeder.setPower(fGuc);
        intake.setPower(iGuc);
    }

    /** Feeder çalışırken hız düşüşlerinden atış sayar (sadece bilgi için; feeder'ı durdurmaz). */
    private void atisSay(double hedefA, double hedefB) {
        double enDusukFark = NEKTAR_SHOOTER_KAPALI ? hedefA - shooterA.rpm
                : Math.max(hedefA - shooterA.rpm, hedefB - shooterB.rpm);
        if (!dususte && enDusukFark > PcKontrol.dususEsigi) {
            dususte = true;
            atisSayisi++;
            enDusukBuAtis = enDusukFark;
        } else if (dususte) {
            enDusukBuAtis = Math.max(enDusukBuAtis, enDusukFark);
            sonDusus = enDusukBuAtis;
            if (enDusukFark < PcKontrol.hazirTolerans) {
                dususte = false;
            }
        }
    }

    private void kapat() {
        intakeKurtarma.sifirla();
        besliyor = false;
        hazirlaniyor = false;
        dususte = false;
        shooterA.sifirla();
        shooterB.sifirla();
    }

    public void dur() {
        intakeKurtarma.sifirla();
        shooterA.gucVer(0);
        shooterB.gucVer(0);
        feeder.setPower(0);
        intake.setPower(0);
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
        sb.append(String.format("Atis     : %d top%s\n", atisSayisi,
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