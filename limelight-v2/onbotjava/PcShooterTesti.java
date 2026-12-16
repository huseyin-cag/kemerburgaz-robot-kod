package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Shooter testi: sadece Expansion Hub'daki şu motorları kullanır, şaseye dokunmaz.
 *   Port 1 "shooter2" : goBILDA 6000 RPM, enkoder takılı (hız ölçülür, PIDF ile tutulur)
 *   Port 2 "feeder"   : REV HD Hex 12:1
 *   Port 3 "intake"   : REV HD Hex 5:1
 *
 * 1) PID AYARI
 *    M  max güç testi (%100, gerçek azami RPM ölçülür) -> sayfada "Otomatik F"
 *    G  shooter aç/kapa (hedef RPM'de tutulur, besleme YOK)
 *    ↑ ↓ / PgUp PgDn  hedef RPM ±100 / ±500
 *    kP kI kD kF sayfadaki kutulardan değişir.
 *
 * 2) TOP ATMA
 *    T  ateş modu aç/kapa: shooter açılır; hız hedefe ulaşınca (hedef - hazır toleransı)
 *       feeder + intake çalışır. Top çıkınca hız düşer (hedef - top çıktı eşiği altına);
 *       feeder durur, atış sayılır, hız toparlanınca tekrar besler.
 *    I  intake aç/kapa        V  shooter + feeder + intake ters (basılı)
 *    H  feeder tek başına ileri (basılı)
 *    Feeder ve intake gücü, hazır toleransı ve top çıktı eşiği sayfadan ayarlanır.
 *
 *    Boşluk  acil stop
 */
@TeleOp(name = "PC Shooter Testi", group = "PC")
public class PcShooterTesti extends OpMode {

    // ---------------- AYARLA ----------------
    private static final double TIK_PER_TUR = 28.0;   // goBILDA 6000 RPM (1:1)
    /** Shooter topu atan yönde dönmüyorsa çevir. */
    private static final DcMotorSimple.Direction SHOOTER_YON = Atici.SHOOTER2_YON;
    /** Shooter doğru dönerken RPM eksi okunuyorsa true yap (kablo ters lehimliyse). */
    private static final boolean ENKODER_TERS = false;
    private static final DcMotorSimple.Direction INTAKE_YON = Atici.INTAKE_YON;
    private static final DcMotorSimple.Direction FEEDER_YON = Atici.FEEDER_YON;
    private static final double TERS_SHOOTER_GUC = 0.4;
    private static final double NOMINAL_VOLT = 12.0;
    // ----------------------------------------

    private DcMotorEx shooter, intake, feeder;
    private VoltageSensor aku;
    private final ElapsedTime sayac = new ElapsedTime();
    private final ElapsedTime voltSayac = new ElapsedTime();
    private final ElapsedTime hazirSayac = new ElapsedTime();
    private final ElapsedTime toparlanmaSayac = new ElapsedTime();

    private boolean shooterAcik, atesModu, maxTest, intakeAcik;
    private boolean besliyor;
    private double rpm, tepeRpm, tepeVolt, volt = 12;
    private double integral, oncekiRpm, sonHedef = -1;
    private double pTerim, iTerim, dTerim, fTerim, shooterGuc;
    private double hazirOlmaSuresi = -1;

    // Atış istatistikleri
    private int atisSayisi;
    private double sonDusus, sonToparlanma = -1, enDusukBuAtis;
    private boolean toparlaniyor;
    private final Atici.IntakeKurtarma intakeKurtarma = new Atici.IntakeKurtarma();
    private String mesaj = "";

    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter2");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        shooter.setDirection(SHOOTER_YON);
        intake.setDirection(INTAKE_YON);
        feeder.setDirection(FEEDER_YON);
        DcMotorEx[] hepsi = {shooter, intake, feeder};
        for (DcMotorEx m : hepsi) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(0);
        }
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        aku = hardwareMap.voltageSensor.iterator().next();
        volt = aku.getVoltage();
        PcKontrol.pidAyarlariniGoster = true;
        PcKontrol.basilanlariTemizle();
        PcKontrol.durumYaz("Shooter testi hazir (Expansion Hub 1, 2, 3). START'a bas.");
    }

    @Override
    public void start() {
        PcKontrol.basilanlariTemizle();
        sayac.reset();
    }

    @Override
    public void loop() {
        double dt = Math.max(0.001, Math.min(sayac.seconds(), 0.1));
        sayac.reset();
        tuslariIsle();

        if (voltSayac.seconds() > 0.25) {
            volt = Math.max(7, aku.getVoltage());
            voltSayac.reset();
        }
        double hamRpm = shooter.getVelocity() / TIK_PER_TUR * 60.0;
        if (ENKODER_TERS) {
            hamRpm = -hamRpm;
        }
        rpm += (hamRpm - rpm) * 0.5;

        // Sayfa bağlantısı 1 sn'den uzun koptuysa her şeyi kapat.
        if (PcKontrol.komutYasiMs() > 1000) {
            shooterAcik = false;
            atesModu = false;
            maxTest = false;
            intakeAcik = false;
        }
        boolean ters = PcKontrol.basili("KeyV");
        double hedef = PcKontrol.hedefRpm;

        double sGuc = 0, fGuc = 0;
        double iGuc = intakeAcik ? PcKontrol.intakeGucu : 0;
        String mod;

        if (ters) {
            mod = "TERS";
            sGuc = -TERS_SHOOTER_GUC;
            fGuc = -1.0;
            iGuc = -1.0;
            besliyor = false;
            pidSifirla();
        } else if (maxTest) {
            mod = "MAX GUC (%100)";
            sGuc = 1.0;
            if (rpm > tepeRpm) {
                tepeRpm = rpm;
                tepeVolt = volt;
            }
        } else if (shooterAcik) {
            if (hedef != sonHedef) {
                sonHedef = hedef;
                hazirSayac.reset();
                hazirOlmaSuresi = -1;
                besliyor = false;
            }
            sGuc = pidf(hedef, dt);
            boolean hazir = hedef > 0 && rpm >= hedef - PcKontrol.hazirTolerans;
            if (hazir && hazirOlmaSuresi < 0) {
                hazirOlmaSuresi = hazirSayac.seconds();
            }

            if (atesModu) {
                if (!besliyor && hazir) {
                    besliyor = true;
                    if (toparlaniyor) {
                        sonToparlanma = toparlanmaSayac.seconds();
                        toparlaniyor = false;
                    }
                } else if (besliyor && rpm < hedef - PcKontrol.dususEsigi) {
                    // Top çıktı: hız düştü.
                    besliyor = false;
                    atisSayisi++;
                    enDusukBuAtis = rpm;
                    toparlaniyor = true;
                    toparlanmaSayac.reset();
                }
                if (toparlaniyor) {
                    enDusukBuAtis = Math.min(enDusukBuAtis, rpm);
                    sonDusus = hedef - enDusukBuAtis;
                }
                if (besliyor) {
                    fGuc = PcKontrol.feederGucu;
                    iGuc = PcKontrol.intakeGucu;
                }
                mod = besliyor ? "ATES - BESLIYOR" : "ATES - HIZ BEKLENIYOR";
            } else {
                besliyor = false;
                mod = "RPM SABITLEME (besleme yok)";
            }
        } else {
            mod = "DURDU";
            besliyor = false;
            pidSifirla();
        }

        boolean feederManuel = !ters && PcKontrol.basili("KeyH");
        if (!ters && !feederManuel && atesModu && besliyor && fGuc > 0 && iGuc > 0) {
            Atici.IntakeKurtarma.Asama kurtarma = intakeKurtarma.guncelle(dt, hedef - rpm);
            if (kurtarma == Atici.IntakeKurtarma.Asama.GERI) {
                iGuc = -Math.min(iGuc, Atici.INTAKE_KURTARMA_GERI_GUC);
                fGuc = 0;
                mod = "ATES - INTAKE KURTARMA: GERI";
            } else if (kurtarma == Atici.IntakeKurtarma.Asama.ILERI) {
                mod = "ATES - INTAKE KURTARMA: ILERI";
            }
        } else {
            intakeKurtarma.sifirla();
        }

        // H basılıyken feeder tek başına ileri döner (yön ve güç kontrolü için).
        if (feederManuel) {
            fGuc = PcKontrol.feederGucu;
            mod = mod + " + FEEDER (H)";
        }

        shooterGuc = sGuc;
        shooter.setPower(sGuc);
        feeder.setPower(fGuc);
        intake.setPower(iGuc);

        durumYaz(mod, hedef);
    }

    private void tuslariIsle() {
        String tus;
        while ((tus = PcKontrol.sonrakiBasilan()) != null) {
            if (tus.equals("KeyG")) {
                shooterAcik = !shooterAcik;
                if (!shooterAcik) atesModu = false;
                maxTest = false;
                pidSifirla();
            } else if (tus.equals("KeyT")) {
                atesModu = !atesModu;
                if (atesModu) {
                    shooterAcik = true;
                    maxTest = false;
                }
                besliyor = false;
            } else if (tus.equals("KeyM")) {
                maxTest = !maxTest;
                shooterAcik = false;
                atesModu = false;
                pidSifirla();
                if (maxTest) tepeRpm = 0;
            } else if (tus.equals("KeyI")) {
                intakeAcik = !intakeAcik;
            } else if (tus.equals("ArrowUp")) {
                PcKontrol.hedefRpmDegistir(100);
            } else if (tus.equals("ArrowDown")) {
                PcKontrol.hedefRpmDegistir(-100);
            } else if (tus.equals("PageUp")) {
                PcKontrol.hedefRpmDegistir(500);
            } else if (tus.equals("PageDown")) {
                PcKontrol.hedefRpmDegistir(-500);
            }
        }
        if (PcKontrol.otoFIstegiAl()) {
            if (tepeRpm > 100) {
                PcKontrol.kF = (tepeVolt / NOMINAL_VOLT) / tepeRpm;
                PcKontrol.ayarlariKaydet();
                mesaj = String.format("kF = %.6f olarak ayarlandi", PcKontrol.kF);
            } else {
                mesaj = "Once M ile max testi yap";
            }
        }
    }

    /** güç = (kF*hedef + kP*hata + kI*∫hata + kD*türev) * 12V / akü; katsayılar sayfadan. */
    private double pidf(double hedef, double dt) {
        double hata = hedef - rpm;
        integral += hata * dt;
        if (PcKontrol.kI > 0) {
            double sinir = 0.3 / PcKontrol.kI;
            integral = Math.max(-sinir, Math.min(sinir, integral));
        }
        double turev = oncekiRpm == 0 ? 0 : -(rpm - oncekiRpm) / dt;
        oncekiRpm = rpm;
        fTerim = PcKontrol.kF * hedef;
        pTerim = PcKontrol.kP * hata;
        iTerim = PcKontrol.kI * integral;
        dTerim = PcKontrol.kD * turev;
        double g = (fTerim + pTerim + iTerim + dTerim) * NOMINAL_VOLT / volt;
        return Math.max(0, Math.min(1, g));   // volan frenlenmez
    }

    private void pidSifirla() {
        integral = 0;
        oncekiRpm = 0;
        sonHedef = -1;
        pTerim = iTerim = dTerim = fTerim = 0;
    }

    private void durumYaz(String mod, double hedef) {
        StringBuilder sb = new StringBuilder();
        sb.append("SHOOTER TESTI - Expansion Hub: shooter port 1, feeder 2, intake 3\n");
        sb.append(String.format("Mod       : %s\n", mod));
        sb.append("Tuslar    : M max test | G shooter | T ates | I intake | H feeder (basili) | V ters | ok tuslari RPM\n");
        sb.append(String.format("Hedef     : %.0f RPM\n", hedef));
        sb.append(String.format("Olculen   : %.0f RPM   guc %.2f   akim %.1f A\n",
                rpm, shooterGuc, shooter.getCurrent(CurrentUnit.AMPS)));
        if (shooterAcik) {
            sb.append(String.format("Hata      : %+.0f RPM (%+.1f%%)\n", rpm - hedef,
                    hedef > 0 ? (rpm - hedef) / hedef * 100 : 0));
            sb.append(String.format("PIDF      : P %+.3f  I %+.3f  D %+.3f  F %.3f\n", pTerim, iTerim, dTerim, fTerim));
            sb.append(String.format("Hazir     : %s\n", hazirOlmaSuresi < 0
                    ? "bekleniyor" : String.format("%.2f sn'de hedefe ulasti", hazirOlmaSuresi)));
        }
        sb.append(String.format("Intake    : %s (guc %.2f)   Feeder guc %.2f\n",
                intakeAcik ? "ACIK" : "kapali", PcKontrol.intakeGucu, PcKontrol.feederGucu));
        sb.append(String.format("Atis      : %d top", atisSayisi));
        if (atisSayisi > 0) {
            sb.append(String.format("   son atista hiz %.0f RPM dustu", sonDusus));
            if (sonToparlanma >= 0) {
                sb.append(String.format(", %.2f sn'de toparlandi", sonToparlanma));
            }
        }
        sb.append('\n');
        sb.append(String.format("Max test  : %s\n", tepeRpm > 0
                ? String.format("%.0f RPM (%.1f V'ta)  ->  'Otomatik F' ile kF ayarlanabilir", tepeRpm, tepeVolt)
                : "yapilmadi"));
        sb.append(String.format("Aku       : %.2f V\n", volt));
        if (shooterGuc > 0.3 && Math.abs(rpm) < 50) {
            sb.append("UYARI     : Guc var ama hiz okunmuyor; shooter enkoder kablosunu kontrol et.\n");
        }
        if (shooterGuc > 0.2 && rpm < -50) {
            sb.append("UYARI     : Hiz eksi okunuyor; kablo ters olabilir (ENKODER_TERS ayari).\n");
        }
        if (shooterAcik && tepeRpm > 0 && hedef > tepeRpm) {
            sb.append("UYARI     : Hedef, olculen azami hizin ustunde; motor yetisemez.\n");
        }
        if (mesaj.length() > 0) {
            sb.append(">> ").append(mesaj).append('\n');
        }
        String metin = sb.toString();
        PcKontrol.durumYaz(metin);
        telemetry.addLine(metin);
    }

    @Override
    public void stop() {
        if (shooter != null) {
            shooter.setPower(0);
            feeder.setPower(0);
            intake.setPower(0);
        }
        PcKontrol.pidAyarlariniGoster = false;
        PcKontrol.durumYaz("Durduruldu.");
    }
}