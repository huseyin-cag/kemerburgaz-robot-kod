package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.io.*;

@TeleOp(name = "4 Top - Kesintisiz PID", group = "Test")
public class DortTopTesti extends OpMode {
    private Atici.Volan v;
    private DcMotorEx feeder, intake;
    private VoltageSensor aku;
    private double volt, fg, ig;
    private BufferedWriter out;
    private File tmp, csv;
    private long startNs, last, sonVolt, ekran, birakti;
    private int n;
    private boolean acik, hazirTetik, besledi, bitti;
    private String mesaj = "RB: volan | X basili: besle | B: bitir";

    @Override public void init() {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, "shooter2");
        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        m.setDirection(Atici.SHOOTER2_YON);
        feeder.setDirection(Atici.FEEDER_YON);
        intake.setDirection(Atici.INTAKE_YON);
        for (DcMotorEx motor : new DcMotorEx[]{m, feeder, intake}) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(motor == feeder ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        }
        v = new Atici.Volan("Test", "shooter2", m, Atici.SHOOTER2_ENKODER_TERS);
        aku = hardwareMap.voltageSensor.iterator().next();
        telemetry.addLine("START > RB/R1 > RPM sabitlenince X/Kare basili. Birakinca 3 sn kayit.");
    }

    @Override public void start() {
        fg = PcKontrol.feederGucu;
        ig = PcKontrol.intakeGucu;
        try {
            if (!(fg > 0 && fg <= 1 && ig > 0 && ig <= 1)) throw new IOException("Feeder / intake gucu gecersiz");
            File dir = MacKaydi.KLASOR;
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Klasor acilamadi");
            csv = new File(dir, "PID4_" + System.currentTimeMillis() + ".csv");
            tmp = new File(csv.getPath() + ".part");
            if (csv.exists() || !tmp.createNewFile()) throw new IOException("Dosya mevcut");
            out = new BufferedWriter(new FileWriter(tmp), 65536);
            out.write("loop,t_ms,dt_ms,raw,rpm,target,p,i,d,f,power,feeder,intake,volt,limited\n");
            out.flush();
        } catch (IOException e) { hata(e); }
    }

    @Override public void loop() {
        try {
            if (!bitti) {
                if (gamepad1.b || gamepad1.circle) bitir();
                else if (acik || gamepad1.rightBumperWasPressed()) ornek();
            }
            if (System.nanoTime() - ekran >= 100000000L) {
                ekran = System.nanoTime();
                telemetry.addLine(mesaj);
                telemetry.addData("RPM / hedef", "%.0f / %.0f", v.rpm, Atici.MANUEL_RPM);
                telemetry.addData("Dongu", n);
            }
        } catch (IOException e) { hata(e); }
        catch (RuntimeException e) { dur(); throw e; }
    }

    private void ornek() throws IOException {
        boolean x = gamepad1.x || gamepad1.square;
        if (!acik || System.nanoTime() - sonVolt >= 250000000L) {
            volt = aku.getVoltage();
            if (!(volt >= 7 && volt < 20)) throw new IOException("Aku okuma hatasi");
            sonVolt = System.nanoTime();
        }
        v.olc();
        long now = System.nanoTime();
        if (!acik) { startNs = last = now; acik = true; }
        double t = (now - startNs) / 1e6, dt = (now - last) / 1e6;
        last = now;
        if (t >= 30000 || (birakti != 0 && now - birakti >= 3000000000L)) { bitir(); return; }
        double ref = Atici.MANUEL_RPM;
        v.gucVer(v.pidf(ref, n == 0 ? .02 : Math.max(.001, Math.min(.1, dt / 1000)), volt, PcKontrol.kF));
        // X ilk kez volan açıldıktan sonra basılmalı. İlk bırakışta seri biter.
        if (!x) hazirTetik = true;
        boolean ver = x && hazirTetik && birakti == 0;
        if (ver != besledi) {
            feeder.setPower(ver ? fg : 0);
            intake.setPower(ver ? ig : 0);
            if (!ver) birakti = now;
            besledi = ver;
        }
        mesaj = ver ? "KESINTISIZ | 4. toptan sonra X birak" :
                birakti != 0 ? "Son toparlanma kaydi" : "Volan acik | Sabitlenince X basili tut";
        out.write((n++) + "," + t + "," + dt + "," + v.hamRpm + "," + v.rpm + "," + ref
                + "," + v.p + "," + v.i + "," + v.d + "," + v.f + "," + v.yazilan
                + "," + (ver ? fg : 0) + "," + (ver ? ig : 0) + "," + volt + "," + (v.akimSinirli ? 1 : 0) + "\n");
    }

    private void dur() {
        try { feeder.setPower(0); }
        finally { try { intake.setPower(0); } finally { v.gucVer(0); } }
    }

    private void bitir() throws IOException {
        bitti = true;
        dur();
        if (out == null) return;
        out.close();
        out = null;
        if (!tmp.renameTo(csv)) throw new IOException("CSV kaydedilemedi");
        mesaj = "BITTI | " + csv.getName();
    }

    private void hata(IOException e) {
        bitti = true;
        dur();
        if (out != null) try { out.close(); } catch (IOException ignored) {}
        out = null;
        mesaj = "HATA: " + e.getMessage();
    }

    @Override public void stop() {
        if (!bitti && v != null) try { bitir(); } catch (IOException e) { hata(e); }
    }
}
