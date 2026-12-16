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
 * Sadece Expansion Hub port 0'daki motoru ("shooter1") çalıştırır ve enkoderini okur.
 * Diğer hiçbir motora dokunmaz.
 *
 * Sayfa (http://192.168.43.1:8091) tuşları:
 *   G        motoru aç / kapa (hedef RPM'de tutulur, enkoder geri beslemesiyle)
 *   M        max güç testi aç / kapa (%100 güç, gerçek azami RPM ölçülür)
 *   ↑ ↓      hedef RPM ±100        PgUp / PgDn   hedef RPM ±500
 *   Boşluk   acil stop
 * Hedef RPM ve kP, kI, kD, kF sayfadaki "Shooter ayarları" kutularından değişir.
 * "Otomatik F" düğmesi max testten sonra kF'yi ölçülen hıza göre ayarlar.
 *
 * NEDEN KENDİ PIDF'İMİZ: SDK'da motor yönü (setDirection) gücü ve enkoderi BİRLİKTE
 * çevirir; sadece enkoderi çeviren bir ayar yoktur. Kablo ters lehimlenirse enkoder gücün
 * tersi yönde sayar ve hub'ın kendi hız kontrolü (RUN_USING_ENCODER) kaçar. Kendi PIDF'imiz
 * ENKODER_TERS ile buna karşı da çalışır ve katsayıları sayfadan ayarlanabilir.
 * (Kablolar düzeltildi; ENKODER_TERS = false.)
 */
@TeleOp(name = "PC Tek Motor Testi", group = "PC")
public class PcTekMotorTesti extends OpMode {

    /** goBILDA 6000 RPM (1:1) motorun çıkış milinde tur başına enkoder tık sayısı. */
    private static final double TIK_PER_TUR = 28.0;
    /** Motor ters yönde dönüyorsa REVERSE <-> FORWARD yap. */
    private static final DcMotorSimple.Direction YON = Atici.SHOOTER1_YON;
    /**
     * Motor doğru yönde dönerken RPM eksi okunuyorsa true. (Kablo ters lehimliyse.)
     * Kablolar düzeltilirse false yap.
     */
    private static final boolean ENKODER_TERS = false;
    private static final double NOMINAL_VOLT = 12.0;

    private DcMotorEx motor;
    private VoltageSensor aku;
    private final ElapsedTime sayac = new ElapsedTime();
    private final ElapsedTime voltSayac = new ElapsedTime();
    private final ElapsedTime hazirSayac = new ElapsedTime();

    private boolean acik, maxTest;
    private double rpm, tepeRpm, tepeVolt, volt = 12;
    private double integral, oncekiRpm, sonHedef = -1;
    private double pTerim, iTerim, dTerim, fTerim, guc;
    private double hazirOlmaSuresi = -1;
    private String mesaj = "";

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotorEx.class, "shooter1");
        motor.setDirection(YON);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // Gücü biz hesaplıyoruz; enkoder yine okunur.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
        aku = hardwareMap.voltageSensor.iterator().next();
        volt = aku.getVoltage();
        PcKontrol.pidAyarlariniGoster = true;
        PcKontrol.basilanlariTemizle();
        PcKontrol.durumYaz("Tek motor testi hazir (Expansion Hub port 0). START'a bas.");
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

        String tus;
        while ((tus = PcKontrol.sonrakiBasilan()) != null) {
            if (tus.equals("KeyG")) {
                acik = !acik;
                maxTest = false;
                pidSifirla();
            } else if (tus.equals("KeyM")) {
                maxTest = !maxTest;
                acik = false;
                pidSifirla();
                if (maxTest) {
                    tepeRpm = 0;
                }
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

        if (voltSayac.seconds() > 0.25) {
            volt = Math.max(7, aku.getVoltage());
            voltSayac.reset();
        }

        double hamRpm = motor.getVelocity() / TIK_PER_TUR * 60.0;
        if (ENKODER_TERS) {
            hamRpm = -hamRpm;
        }
        rpm += (hamRpm - rpm) * 0.5;

        double hedef = PcKontrol.hedefRpm;
        if (PcKontrol.komutYasiMs() > 1000) {
            acik = false;
            maxTest = false;
        }

        String mod;
        if (maxTest) {
            mod = "MAX GUC (%100)";
            guc = 1.0;
            if (rpm > tepeRpm) {
                tepeRpm = rpm;
                tepeVolt = volt;
            }
        } else if (acik) {
            mod = "RPM SABITLEME";
            if (hedef != sonHedef) {
                sonHedef = hedef;
                hazirSayac.reset();
                hazirOlmaSuresi = -1;
            }
            guc = pidf(hedef, dt);
            if (hazirOlmaSuresi < 0 && hedef > 0 && Math.abs(rpm - hedef) <= PcKontrol.hazirTolerans) {
                hazirOlmaSuresi = hazirSayac.seconds();
            }
        } else {
            mod = "DURDU";
            guc = 0;
        }
        motor.setPower(guc);

        StringBuilder sb = new StringBuilder();
        sb.append("TEK MOTOR TESTI - Expansion Hub port 0 (shooter1)\n");
        sb.append(String.format("Mod       : %s   (G ac/kapa, M max test)\n", mod));
        sb.append(String.format("Hedef     : %.0f RPM   (yukari/asagi ok +-100, PgUp/PgDn +-500)\n", hedef));
        sb.append(String.format("Olculen   : %.0f RPM%s\n", rpm, ENKODER_TERS ? "   (enkoder isareti yazilimda duzeltiliyor)" : ""));
        if (acik) {
            sb.append(String.format("Hata      : %+.0f RPM (%+.1f%%)\n", rpm - hedef,
                    hedef > 0 ? (rpm - hedef) / hedef * 100 : 0));
            sb.append(String.format("PIDF      : P %+.3f  I %+.3f  D %+.3f  F %.3f\n", pTerim, iTerim, dTerim, fTerim));
            sb.append(String.format("Hazir     : %s\n", hazirOlmaSuresi < 0
                    ? "bekleniyor" : String.format("%.2f sn'de hedefe ulasti", hazirOlmaSuresi)));
        }
        sb.append(String.format("Enkoder   : %d tik   (ham hiz %.0f tik/sn)\n",
                motor.getCurrentPosition(), motor.getVelocity()));
        sb.append(String.format("Guc       : %.2f   Akim %.2f A   Aku %.2f V\n",
                guc, motor.getCurrent(CurrentUnit.AMPS), volt));
        sb.append(String.format("Max test  : %s\n", tepeRpm > 0
                ? String.format("%.0f RPM (%.1f V'ta)  ->  'Otomatik F' ile kF ayarlanabilir", tepeRpm, tepeVolt)
                : "yapilmadi"));
        if (guc > 0.3 && Math.abs(rpm) < 50) {
            sb.append("UYARI     : Guc var ama hiz okunmuyor; enkoder kablosunu kontrol et.\n");
        }
        if (guc > 0.2 && rpm < -50) {
            sb.append("UYARI     : Hiz eksi okunuyor; ENKODER_TERS ayarini degistir.\n");
        }
        if (acik && tepeRpm > 0 && hedef > tepeRpm) {
            sb.append("UYARI     : Hedef, olculen azami hizin ustunde; motor yetisemez.\n");
        }
        if (mesaj.length() > 0) {
            sb.append(">> ").append(mesaj).append('\n');
        }
        String metin = sb.toString();
        PcKontrol.durumYaz(metin);
        telemetry.addLine(metin);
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
        // Volan frenlenmez: negatif güç yerine 0 (serbest yavaşlama).
        return Math.max(0, Math.min(1, g));
    }

    private void pidSifirla() {
        integral = 0;
        oncekiRpm = 0;
        sonHedef = -1;
        pTerim = iTerim = dTerim = fTerim = 0;
    }

    @Override
    public void stop() {
        if (motor != null) {
            motor.setPower(0);
        }
        PcKontrol.pidAyarlariniGoster = false;
        PcKontrol.durumYaz("Durduruldu.");
    }
}