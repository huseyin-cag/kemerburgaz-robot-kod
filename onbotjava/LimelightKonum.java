package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/** Limelight MegaTag pozunu yalnızca sürücü istediğinde okur. */
final class LimelightKonum {
    private static final int PIPELINE = 0;
    private static final double AZAMI_KARE_YASI_MS = 140;
    private Limelight3A kamera;
    private String durum = "Kamera bulunamadi";

    LimelightKonum(HardwareMap hw) {
        try {
            kamera = hw.tryGet(Limelight3A.class, "limelight");
            if (kamera == null) {
                List<Limelight3A> kameralar = hw.getAll(Limelight3A.class);
                if (kameralar.size() != 1) return;
                kamera = kameralar.get(0);
            }
            kamera.setPollRateHz(50);
            kamera.start();
            kamera.pipelineSwitch(PIPELINE);
            durum = "Konum icin D-pad asagi";
        } catch (RuntimeException e) {
            kapat();
            durum = "Kamera baslatilamadi";
        }
    }

    String durum() {
        return durum;
    }

    double[] oku(Sase sase) {
        if (kamera == null) return null;
        if (!sase.pinpointHazir()) return reddet("Pinpoint hazir degil");
        double hiz = Math.hypot(sase.pinpoint.getVelX(DistanceUnit.MM),
                sase.pinpoint.getVelY(DistanceUnit.MM));
        double donus = Math.abs(sase.pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
        if (!(hiz < 25 && donus < 3)) return reddet("Robot durunca tekrar bas");
        try {
            if (!kamera.isConnected()) return reddet("Kamera bagli degil");
            LLResult kare = kamera.getLatestResult();
            if (kare == null || kare.getPipelineIndex() != PIPELINE || !kare.isValid()) {
                return reddet("Pipeline 0'da gecerli AprilTag gorunmuyor");
            }
            double yas = kare.getStaleness() + kare.getCaptureLatency() + kare.getTargetingLatency();
            if (!(kare.getTimestamp() > 0 && yas >= 0 && yas <= AZAMI_KARE_YASI_MS)) {
                return reddet("Kamera karesi eski");
            }
            Pose3D poz = kare.getBotpose();
            if (kare.getBotposeTagCount() < 1 || poz == null) {
                return reddet("Saha pozu yok: Full 3D, BIOBUZZ haritasi ve montaji kontrol et");
            }
            // Harita merkezi saha merkezi, +X Blue duvarı, +Y seyirciden uzağa.
            Position p = poz.getPosition().toUnit(DistanceUnit.MM);
            double aci = poz.getOrientation().getYaw(AngleUnit.DEGREES);
            if (!(Math.abs(p.x) <= Saha.YARI_MM && Math.abs(p.y) <= Saha.YARI_MM
                    && Math.abs(p.z) <= 250 && Double.isFinite(aci))) {
                return reddet("Saha pozu sinir disi");
            }
            durum = String.format("AprilTag pozu X %.0f Y %.0f aci %.1f", p.x, p.y, aci);
            return new double[]{p.x, p.y, aci};
        } catch (RuntimeException e) {
            return reddet("Kamera verisi okunamadi");
        }
    }

    private double[] reddet(String neden) {
        durum = neden;
        return null;
    }

    void kapat() {
        if (kamera == null) return;
        try {
            kamera.stop();
        } catch (RuntimeException ignored) {
            // Kamera sökülmüş olsa da OpMode durdurulabilsin.
        }
        kamera = null;
    }
}
