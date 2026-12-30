package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "Sase Teker Teshis", group = "Test")
public class SaseTekerTeshis extends OpMode {
    private static final double TEST_GUCU = 0.25;
    private static final String[] ADLAR = {"leftFront", "leftBack", "rightFront", "rightBack"};
    private final DcMotorEx[] motorlar = new DcMotorEx[ADLAR.length];
    private int aktif = -1;
    private int baslangicTik;
    private boolean enkoderli;

    @Override
    public void init() {
        for (int i = 0; i < ADLAR.length; i++) {
            motorlar[i] = hardwareMap.get(DcMotorEx.class, ADLAR[i]);
            motorlar[i].setPower(0);
            motorlar[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motorlar[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        motorlar[0].setDirection(Sase.SOL_ON_YON);
        motorlar[1].setDirection(Sase.SOL_ARKA_YON);
        motorlar[2].setDirection(Sase.SAG_ON_YON);
        motorlar[3].setDirection(Sase.SAG_ARKA_YON);
        telemetry.addLine("Tekerler havada, robot sabit bir destek uzerinde olmali.");
    }

    @Override
    public void loop() {
        boolean[] basili = {gamepad1.x, gamepad1.a, gamepad1.y, gamepad1.b};
        int secilen = -1;
        int adet = 0;
        for (int i = 0; i < basili.length; i++) {
            if (basili[i]) {
                secilen = i;
                adet++;
            }
        }
        if (adet != 1 || !gamepad1.right_bumper) secilen = -1;
        boolean yeniMod = gamepad1.left_bumper;
        if (secilen != aktif || yeniMod != enkoderli) {
            if (aktif >= 0) {
                motorlar[aktif].setPower(0);
                motorlar[aktif].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            aktif = secilen;
            enkoderli = yeniMod;
            if (aktif >= 0) {
                DcMotorEx motor = motorlar[aktif];
                motor.setMode(enkoderli ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                baslangicTik = motor.getCurrentPosition();
                motor.setPower(TEST_GUCU);
            }
        }

        telemetry.addLine("R1/RB + X sol on, A sol arka, Y sag on, B sag arka (Xbox).");
        telemetry.addLine("L1/LB basiliysa enkoderli hiz kontrolu. Birakinca dogrudan guc.");
        telemetry.addData("Mod", enkoderli ? "RUN_USING_ENCODER" : "RUN_WITHOUT_ENCODER");
        if (aktif >= 0) {
            DcMotorEx motor = motorlar[aktif];
            telemetry.addData("Motor", "%s | port %d", ADLAR[aktif], motor.getPortNumber());
            telemetry.addData("Enkoder", "%+d tik", motor.getCurrentPosition() - baslangicTik);
            telemetry.addData("Hiz", "%.0f tik/sn", motor.getVelocity());
            telemetry.addData("Akim", "%.2f A", motor.getCurrent(CurrentUnit.AMPS));
        }
    }

    @Override
    public void stop() {
        for (DcMotorEx motor : motorlar) {
            if (motor != null) motor.setPower(0);
        }
    }
}
