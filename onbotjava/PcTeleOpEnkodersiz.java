package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/** PC Kontrol sayfasından robot merkezli şase testi. Tekerlere doğrudan güç verir. */
@TeleOp(name = "PC Klavye Surus - Enkodersiz", group = "PC")
public class PcTeleOpEnkodersiz extends OpMode {
    private static final double NORMAL_GUC = 0.50;
    private static final double YAVAS_GUC = 0.20;
    private static final double ARTIS_SN = 1.5;
    private final ElapsedTime dongu = new ElapsedTime();
    private final DcMotorEx[] motorlar = new DcMotorEx[4];
    private final double[] gucler = new double[4];
    private final double[] hedefler = new double[4];

    @Override
    public void init() {
        motorlar[0] = hardwareMap.get(DcMotorEx.class, "leftFront");
        motorlar[1] = hardwareMap.get(DcMotorEx.class, "leftBack");
        motorlar[2] = hardwareMap.get(DcMotorEx.class, "rightFront");
        motorlar[3] = hardwareMap.get(DcMotorEx.class, "rightBack");

        for (DcMotorEx motor : motorlar) {
            motor.setPower(0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        motorlar[0].setDirection(Sase.SOL_ON_YON);
        motorlar[1].setDirection(Sase.SOL_ARKA_YON);
        motorlar[2].setDirection(Sase.SAG_ON_YON);
        motorlar[3].setDirection(Sase.SAG_ARKA_YON);
        PcKontrol.basilanlariTemizle();
        PcKontrol.durumYaz("Enkodersiz klavye surusu: INIT tamam.");
    }

    @Override
    public void start() {
        PcKontrol.basilanlariTemizle();
        dongu.reset();
    }

    @Override
    public void loop() {
        double adim = ARTIS_SN * Math.min(dongu.seconds(), 0.05);
        dongu.reset();
        boolean bagli = PcKontrol.komutTaze();
        double ileri = bagli ? tus("KeyW") - tus("KeyS") : 0;
        double yan = bagli ? (tus("KeyD") - tus("KeyA")) * Sase.YAN_KAZANC : 0;
        double donus = bagli ? 0.6 * (tus("KeyE") - tus("KeyQ")) : 0;
        if (Sase.DONUS_TERS) donus = -donus;
        double sinir = PcKontrol.basili("KeyC") ? YAVAS_GUC : NORMAL_GUC;

        hedefler[0] = ileri + yan + donus;
        hedefler[1] = ileri - yan + donus;
        hedefler[2] = ileri - yan - donus;
        hedefler[3] = ileri + yan - donus;
        double olcek = 1;
        for (double hedef : hedefler) olcek = Math.max(olcek, Math.abs(hedef));
        for (int i = 0; i < motorlar.length; i++) {
            double hedef = hedefler[i] * sinir / olcek;
            double mevcut = gucler[i];
            double ayniYon = mevcut * hedef > 0 ? Math.abs(mevcut) : 0;
            double yeni = Math.copySign(Math.min(Math.abs(hedef), ayniYon + adim), hedef);
            if (yeni != mevcut) {
                motorlar[i].setPower(yeni);
                gucler[i] = yeni;
            }
        }

        String durum = bagli ? "Baglanti var | W/A/S/D, Q/E, C yavas" : "Baglanti yok | Motorlar durdu";
        PcKontrol.durumYaz("RUN_WITHOUT_ENCODER | " + durum);
        telemetry.addLine(durum);
    }

    private static int tus(String kod) {
        return PcKontrol.basili(kod) ? 1 : 0;
    }

    @Override
    public void stop() {
        for (DcMotorEx motor : motorlar) {
            if (motor != null) motor.setPower(0);
        }
        PcKontrol.durumYaz("Enkodersiz klavye surusu durduruldu.");
    }
}
