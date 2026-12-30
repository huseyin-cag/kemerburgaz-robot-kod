package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.List;

/**
 * Mecanum şase + goBILDA Pinpoint odometry.
 *
 * TeleOp ve otonom aynı sınıfı kullanır. Koordinat sistemi Pinpoint ile aynıdır:
 * X = ileri (+), Y = sola (+), açı = saat yönünün tersine (+).
 *
 * Robot Configuration'daki isimler:
 *   Motorlar : "leftFront", "leftBack", "rightFront", "rightBack"
 *   I2C      : "pinpoint"
 */
public class Chassis {

    // ------------------------------------------------------------------
    // ROBOTA GÖRE AYARLANACAK SABİTLER
    // ------------------------------------------------------------------

    /**
     * Odometry pod'larının robotun dönme merkezine göre yeri (mm). ROBOTTA ÖLÇ!
     * X pod (ileri-geri ölçen): merkezin ne kadar solunda (+) / sağında (-).
     * Y pod (sağ-sol ölçen)   : merkezin ne kadar önünde (+) / arkasında (-).
     */
    public static final double X_POD_OFFSET_MM = 3.0;
    public static final double Y_POD_OFFSET_MM = -24.0;

    /** Pod tipi: goBILDA_4_BAR_POD (32 mm teker) veya goBILDA_SWINGARM_POD (48 mm teker). */
    public static final GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;

    /**
     * Pod yönleri. Robotu elle İLERİ itince X artmalı, SOLA itince Y artmalı.
     * Artmıyor da azalıyorsa ilgili yönü REVERSED yap.
     */
    public static final GoBildaPinpointDriver.EncoderDirection X_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;

    /**
     * Motor yönleri. "Motor Testi" OpMode'unda her teker robotu İLERİ götürecek yönde
     * dönmeli. Ters dönen tekerin yönünü burada değiştir.
     */
    public static final DcMotorSimple.Direction LEFT_FRONT_DIR = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction LEFT_BACK_DIR = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction RIGHT_FRONT_DIR = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction RIGHT_BACK_DIR = DcMotorSimple.Direction.FORWARD;

    /**
     * true  = motor enkoderleriyle hız kontrolü (RUN_USING_ENCODER). Akü düşse de hız sabit
     *         kalır, dört teker aynı hızda döner. Azami hız biraz düşer.
     * false = ham güç (RUN_WITHOUT_ENCODER). Bir enkoder kablosu arızalanırsa bunu false yap.
     */
    public static final boolean USE_VELOCITY_CONTROL = true;

    /** Yana kayarken ön/arka kaymayı telafi katsayısı. Yana giderken yavaş kalıyorsa artır. */
    public static final double STRAFE_GAIN = 1.1;

    // REV HD Hex motor mili 28 tık/tur. Teker oranı takımın bildirdiği nominal değerdir.
    public static final double DRIVE_GEAR_REDUCTION = 12.0;
    public static final double TICKS_PER_WHEEL_REV = 28.0 * DRIVE_GEAR_REDUCTION;
    public static final double WHEEL_DIAMETER_MM = 104.0;
    public static final double MM_PER_TICK = (Math.PI * WHEEL_DIAMETER_MM) / TICKS_PER_WHEEL_REV;

    // ------------------------------------------------------------------

    public final DcMotorEx leftFront, leftBack, rightFront, rightBack;
    public final GoBildaPinpointDriver pinpoint;

    private final List<LynxModule> hubs;

    public Chassis(HardwareMap hardwareMap) {
        this(hardwareMap, USE_VELOCITY_CONTROL);
    }

    public Chassis(HardwareMap hardwareMap, boolean useVelocityControl) {
        leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");

        leftFront.setDirection(LEFT_FRONT_DIR);
        leftBack.setDirection(LEFT_BACK_DIR);
        rightFront.setDirection(RIGHT_FRONT_DIR);
        rightBack.setDirection(RIGHT_BACK_DIR);

        for (DcMotorEx motor : motors()) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            if (useVelocityControl) {
                motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            } else {
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
        }

        // Enkoderleri tek seferde toplu oku: döngü süresini kısaltır.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(POD_TYPE);
        pinpoint.setEncoderDirections(X_POD_DIRECTION, Y_POD_DIRECTION);
    }

    public DcMotorEx[] motors() {
        return new DcMotorEx[]{leftFront, leftBack, rightFront, rightBack};
    }

    /**
     * Konumu (0,0,0) yapar ve Pinpoint IMU'sunu yeniden kalibre eder (~0.25 sn).
     * ROBOT TAMAMEN HAREKETSİZKEN çağır. Otonomun init'inde kullan.
     */
    public void resetPoseAndCalibrate() {
        pinpoint.resetPosAndIMU();
    }

    /** Robotun sahadaki konumunu elle yazar (otonom başlangıç noktası için). */
    public void setPose(double xMm, double yMm, double headingDeg) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.MM, xMm, yMm, AngleUnit.DEGREES, headingDeg));
    }

    /** Sadece açıyı sıfırlar; X ve Y korunur. Saha merkezli sürüşte "ileri"yi yeniden tanımlar. */
    public void resetHeading() {
        pinpoint.setHeading(0, AngleUnit.DEGREES);
    }

    /** Her döngünün BAŞINDA bir kez çağır: sensör verilerini tazeler. */
    public void update() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        pinpoint.update();
    }

    public double getX() {
        return pinpoint.getPosX(DistanceUnit.MM);
    }

    public double getY() {
        return pinpoint.getPosY(DistanceUnit.MM);
    }

    public double getHeadingRad() {
        return pinpoint.getHeading(AngleUnit.RADIANS);
    }

    public double getHeadingDeg() {
        return pinpoint.getHeading(AngleUnit.DEGREES);
    }

    public boolean isPinpointReady() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    /**
     * Robot merkezli sürüş. Tüm değerler -1..1 arasıdır.
     *
     * @param forward ileri (+) / geri (-)
     * @param strafe  sağa (+) / sola (-)
     * @param turn    saat yönünde dönüş (+)
     */
    public void driveRobotCentric(double forward, double strafe, double turn) {
        strafe *= STRAFE_GAIN;

        double lf = forward + strafe + turn;
        double lb = forward - strafe + turn;
        double rf = forward - strafe - turn;
        double rb = forward + strafe - turn;

        // En büyük değer 1'i aşıyorsa hepsini aynı oranda küçült: yön bozulmaz.
        double max = Math.max(1.0, Math.max(
                Math.max(Math.abs(lf), Math.abs(lb)),
                Math.max(Math.abs(rf), Math.abs(rb))));

        leftFront.setPower(lf / max);
        leftBack.setPower(lb / max);
        rightFront.setPower(rf / max);
        rightBack.setPower(rb / max);
    }

    /**
     * Saha merkezli sürüş: robot nereye bakarsa baksın, "ileri" hep sahadaki aynı yöndür
     * (açının 0 olduğu yön). Parametreler driveRobotCentric ile aynıdır ama sahaya göredir.
     */
    public void driveFieldCentric(double forward, double strafe, double turn) {
        double h = getHeadingRad();
        double robotForward = forward * Math.cos(h) - strafe * Math.sin(h);
        double robotStrafe = forward * Math.sin(h) + strafe * Math.cos(h);
        driveRobotCentric(robotForward, robotStrafe, turn);
    }

    public void stop() {
        for (DcMotorEx motor : motors()) {
            motor.setPower(0);
        }
    }
}
