package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Bilgisayar klavyesiyle tam robot kontrolü: şase + shooter/feeder/intake + otonom Git/Dön.
 * Sayfa: http://192.168.43.1:8091 (USB ile http://127.0.0.1:8091)
 *
 * SÜRÜŞ                          MEKANİZMALAR (Gamepad TeleOp ile aynı mantık)
 *   W A S D  hareket               G (basılı)   shooter hızlan            (= R2)
 *   Q E      dönüş                 T (basılı)   ateş: feeder hız hazırken (= L2)
 *   Shift    turbo (basılı)        I            intake aç/kapa, %80       (= L1)
 *   C        yavaş (basılı)        V (basılı)   hepsi ters                (= daire)
 *   F        saha/robot merkezli   ↑ ↓          hedef RPM ±50             (= üçgen / X)
 *   R        açıyı sıfırla
 *   Boşluk   ACİL STOP
 * Odometri panelindeki Git / Dön / Dur da bu OpMode'da çalışır.
 */
@TeleOp(name = "PC TeleOp", group = "PC")
public class PcTeleOp extends OpMode {

    private static final double NORMAL_HIZ = 0.8;
    private static final double TURBO_HIZ = 1.0;
    private static final double YAVAS_HIZ = 0.3;
    private static final double DONUS_ORANI = 0.7;
    private static final double RPM_ADIMI = 50;

    private RobotCekirdek robot;
    private final ElapsedTime sayac = new ElapsedTime();

    @Override
    public void init() {
        robot = new RobotCekirdek(hardwareMap);
        PcKontrol.basilanlariTemizle();
        PcKontrol.odoKomutAl();
        PcKontrol.pidAyarlariniGoster = true;
        PcKontrol.durumYaz("INIT tamam. START'a bas.");
    }

    @Override
    public void init_loop() {
        robot.sase.guncelle();
        PcKontrol.durumYaz(String.format("INIT tamam, START bekleniyor.\nPinpoint: %s\nAci: %.1f derece",
                robot.sase.pinpoint.getDeviceStatus(), robot.sase.aciDerece()));
    }

    @Override
    public void start() {
        PcKontrol.basilanlariTemizle();
        PcKontrol.odoKomutAl();
        sayac.reset();
    }

    @Override
    public void loop() {
        double dt = Math.max(0.001, Math.min(sayac.seconds(), 0.1));
        sayac.reset();

        RobotCekirdek.Girdi g = new RobotCekirdek.Girdi();
        String tus;
        while ((tus = PcKontrol.sonrakiBasilan()) != null) {
            if (tus.equals("KeyI")) g.intakeDegistir = true;
            else if (tus.equals("KeyF")) g.sahaDegistir = true;
            else if (tus.equals("KeyR")) g.aciSifirla = true;
            else if (tus.equals("ArrowUp")) g.rpmDegisim += RPM_ADIMI;
            else if (tus.equals("ArrowDown")) g.rpmDegisim -= RPM_ADIMI;
            else if (tus.equals("PageUp")) g.rpmDegisim += 500;
            else if (tus.equals("PageDown")) g.rpmDegisim -= 500;
        }

        double hiz = PcKontrol.basili("Shift") ? TURBO_HIZ : PcKontrol.basili("KeyC") ? YAVAS_HIZ : NORMAL_HIZ;
        g.ileri = (tus("KeyW") - tus("KeyS")) * hiz;
        g.yan = (tus("KeyD") - tus("KeyA")) * hiz;
        g.donus = (Math.max(tus("KeyE"), tus("ArrowRight")) - Math.max(tus("KeyQ"), tus("ArrowLeft")))
                * hiz * DONUS_ORANI;
        g.shooter = PcKontrol.basili("KeyG");
        g.ates = PcKontrol.basili("KeyT");
        g.ters = PcKontrol.basili("KeyV");
        g.baglanti = PcKontrol.komutTaze();

        // Sayfa 1 sn'den uzun koptuysa intake'i de kapat.
        if (PcKontrol.komutYasiMs() > 1000 && robot.atici != null) {
            robot.atici.intakeKapat();
        }

        robot.dongu(dt, g);

        String metin = robot.durumMetni("PC TELEOP   baglanti: " + (g.baglanti ? "VAR" : "YOK (robot durdu)")
                + String.format("   hiz %%%.0f", hiz * 100));
        PcKontrol.durumYaz(metin);
        telemetry.addLine(metin);
    }

    private double tus(String kod) {
        return PcKontrol.basili(kod) ? 1 : 0;
    }

    @Override
    public void stop() {
        if (robot != null) robot.dur();
        PcKontrol.pidAyarlariniGoster = false;
        PcKontrol.durumYaz("Durduruldu.");
    }
}