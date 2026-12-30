package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.web.WebControlServer;

/**
 * Bilgisayar klavyesiyle sürüş. Tarayıcıda http://192.168.43.1:8090 sayfasını aç,
 * bu OpMode'u seçip INIT + START yap, sonra sayfaya tıklayıp W A S D / Q E ile sür.
 *
 * Tuşlar dijital (0 ya da 1) olduğu için hız yumuşak artıp azalır (ivme sınırı);
 * böylece robot sarsılmaz ve tekerler patinaj yapmaz.
 */
@TeleOp(name = "Klavye Surus", group = "Drive")
public class KeyboardDrive extends OpMode {

    private static final double NORMAL_SPEED = 0.5;
    private static final double TURBO_SPEED = 1.0;
    private static final double PRECISION_SPEED = 0.2;
    private static final double TURN_SCALE = 0.6;
    /** Saniyede en fazla bu kadar hız değişimi (1.0 = tam hıza 1 saniyede çıkar). */
    private static final double ACCEL_PER_SEC = 2.5;

    private Chassis chassis;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double forward, strafe, turn;

    @Override
    public void init() {
        chassis = new Chassis(hardwareMap, false);
        WebControlServer.setStatus("INIT tamam. START'a bas.");
    }

    @Override
    public void init_loop() {
        chassis.update();
        WebControlServer.setStatus(String.format(
                "INIT tamam, START bekleniyor.\nPinpoint: %s\nAci: %.1f derece",
                chassis.pinpoint.getDeviceStatus(), chassis.getHeadingDeg()));
    }

    @Override
    public void start() {
        loopTimer.reset();
    }

    @Override
    public void loop() {
        chassis.update();
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();

        if (WebControlServer.consumeResetHeading()) {
            chassis.resetHeading();
        }

        double speed = WebControlServer.fast() ? TURBO_SPEED
                : WebControlServer.slow() ? PRECISION_SPEED : NORMAL_SPEED;

        double targetForward = WebControlServer.forward() * speed;
        double targetStrafe = WebControlServer.strafe() * speed;
        double targetTurn = WebControlServer.turn() * speed * TURN_SCALE;

        boolean fresh = WebControlServer.isCommandFresh();
        if (fresh) {
            double step = ACCEL_PER_SEC * dt;
            forward = approach(forward, targetForward, step);
            strafe = approach(strafe, targetStrafe, step);
            turn = approach(turn, targetTurn, step);
        } else {
            // Bağlantı koptu: yumuşatma yok, hemen dur.
            forward = strafe = turn = 0;
        }

        boolean useField = WebControlServer.fieldCentric() && chassis.isPinpointReady();
        if (useField) {
            chassis.driveFieldCentric(forward, strafe, turn);
        } else {
            chassis.driveRobotCentric(forward, strafe, turn);
        }

        String text = String.format(
                "Baglanti : %s\nMod      : %s merkezli\nHiz      : %.0f%%\n"
                        + "Konum    : X %.0f mm   Y %.0f mm\nAci      : %.1f derece\n"
                        + "Pinpoint : %s\nTeker motor modu: RUN_WITHOUT_ENCODER",
                fresh ? "VAR" : "YOK (robot durdu)",
                useField ? "SAHA" : "ROBOT",
                speed * 100,
                chassis.getX(), chassis.getY(), chassis.getHeadingDeg(),
                chassis.pinpoint.getDeviceStatus());
        WebControlServer.setStatus(text);
        telemetry.addLine(text);
    }

    @Override
    public void stop() {
        chassis.stop();
        WebControlServer.setStatus("Durduruldu.");
    }

    private static double approach(double current, double target, double maxStep) {
        double delta = target - current;
        if (Math.abs(delta) <= maxStep) {
            return target;
        }
        return current + Math.signum(delta) * maxStep;
    }
}
