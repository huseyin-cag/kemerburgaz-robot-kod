package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Enkoder kablo kontrolü: START'tan sonra 3 saniye boyunca SADECE Expansion Hub port 1'deki
 * motoru (shooter2) %50 güçle döndürür, sonra durdurur. Bu sırada Expansion Hub'ın üç
 * enkoder portunun hepsini okur; hangi portun saydığı, shooter enkoderinin nereye takılı
 * olduğunu gösterir.
 */
@TeleOp(name = "PC Enkoder Kontrol", group = "PC")
public class PcEnkoderKontrol extends OpMode {

    private static final String[] ADLAR = {"shooter2", "feeder", "intake"};
    private final DcMotorEx[] m = new DcMotorEx[ADLAR.length];
    private final int[] baslangic = new int[ADLAR.length];
    private final double[] tepeHiz = new double[ADLAR.length];
    private final ElapsedTime sayac = new ElapsedTime();

    @Override
    public void init() {
        for (int i = 0; i < ADLAR.length; i++) {
            m[i] = hardwareMap.get(DcMotorEx.class, ADLAR[i]);
            m[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            m[i].setPower(0);
        }
        PcKontrol.durumYaz("Enkoder kontrol hazir. START: port 1 motoru 3 sn %50 doner.");
    }

    @Override
    public void start() {
        for (int i = 0; i < ADLAR.length; i++) {
            baslangic[i] = m[i].getCurrentPosition();
        }
        sayac.reset();
    }

    @Override
    public void loop() {
        boolean donuyor = sayac.seconds() < 3.0;
        m[0].setPower(donuyor ? 0.5 : 0);

        StringBuilder sb = new StringBuilder("ENKODER KONTROL (Expansion Hub)\n");
        sb.append(donuyor ? "Port 1 motoru %50 donuyor...\n" : "Bitti, motor durdu.\n");
        for (int i = 0; i < ADLAR.length; i++) {
            double hiz = m[i].getVelocity();
            if (Math.abs(hiz) > Math.abs(tepeHiz[i])) {
                tepeHiz[i] = hiz;
            }
            sb.append(String.format("Port %d (%s): tik degisimi %d, en yuksek hiz %.0f tik/sn\n",
                    i + 1, ADLAR[i], m[i].getCurrentPosition() - baslangic[i], tepeHiz[i]));
        }
        PcKontrol.durumYaz(sb.toString());
    }

    @Override
    public void stop() {
        for (DcMotorEx motor : m) {
            if (motor != null) motor.setPower(0);
        }
    }
}
