package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

@TeleOp(name="LL Kamera Test", group="Test")
public class LlKameraTest extends OpMode {
    private Limelight3A ll;
    private String kameraAdi = "", hata = "", son = "-";
    private double ts = Double.NaN;
    private long sonDegisim, sonGorus;

    @Override
    public void init() {
        try {
            ll = hardwareMap.tryGet(Limelight3A.class, "limelight");
            if (ll == null) {
                List<Limelight3A> kameralar = hardwareMap.getAll(Limelight3A.class);
                if (kameralar.isEmpty()) {
                    hata = "Configure Robot ekraninda Limelight 3A ekle ve kaydet.";
                    return;
                }
                if (kameralar.size() != 1) {
                    hata = "Birden fazla Limelight 3A var. Test edilecek aygita limelight adini ver.";
                    return;
                }
                ll = kameralar.get(0);
            }
            kameraAdi = hardwareMap.getNamesOf(ll).toString();
            ll.setPollRateHz(50);
            ll.start();
        } catch (RuntimeException e) {
            hata = "Limelight USB baglantisini ve robot ayarini kontrol et: " + e.getMessage();
        }
    }

    @Override
    public void init_loop() {
        loop();
    }

    @Override
    public void loop() {
        if (!hata.isEmpty()) {
            telemetry.addLine(hata);
            return;
        }
        try {
            long now = System.nanoTime() / 1000000L;
            telemetry.addData("Kamera adi", kameraAdi);
            telemetry.addData("Baglanti", ll.isConnected() ? "BAGLI" : "BAGLI DEGIL");
            LLResult r = ll.getLatestResult();
            if (r == null) {
                telemetry.addLine("KARE YOK - USB / kamera kontrol");
                return;
            }
            if (Double.compare(ts, r.getTimestamp()) != 0) {
                ts = r.getTimestamp();
                sonDegisim = now;
            }
            telemetry.addData("Pipeline", r.getPipelineIndex() + " / " + r.getPipelineType());
            telemetry.addData("Kare", "yas %d ms | ts %.1f | ayni %d ms", r.getStaleness(), ts, now - sonDegisim);
            telemetry.addData("Gecerli hedef", r.isValid() ? "EVET" : "HAYIR");
            StringBuilder ids = new StringBuilder();
            for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                ids.append(f.getFiducialId()).append(' ');
            }
            boolean eski = r.getStaleness() > 500 || now - sonDegisim > 500;
            telemetry.addData("Ham ID", ids.length() == 0 ? "YOK" : ids.toString());
            if (ids.length() > 0 && !eski) {
                son = ids.toString();
                sonGorus = now;
            }
            if (sonGorus != 0) {
                telemetry.addData("Son ID", son + " (" + (now - sonGorus) + " ms once)");
            }
            if (eski) {
                telemetry.addLine("Kare eski veya zaman damgasi sabit");
            } else if (r.getPipelineIndex() != 0) {
                telemetry.addLine("Odometri icin Pipeline 0 sec");
            } else if (ids.length() == 0) {
                telemetry.addLine("Bu karede AprilTag ID yok");
            } else {
                Pose3D sahaPozu = r.getBotpose();
                int haritadakiEtiketler = r.getBotposeTagCount();
                if (r.isValid() && haritadakiEtiketler > 0 && sahaPozu != null) {
                    Position konum = sahaPozu.getPosition().toUnit(DistanceUnit.MM);
                    double yon = sahaPozu.getOrientation().getYaw(AngleUnit.DEGREES);
                    telemetry.addData("Saha pozu", "X %.0f Y %.0f Z %.0f mm | aci %.1f derece | %d ID",
                            konum.x, konum.y, konum.z, yon, haritadakiEtiketler);
                } else {
                    telemetry.addLine("Saha pozu yok - Full 3D, saha haritasi ve kamera montajini kontrol et");
                }
                LLResultTypes.FiducialResult f = r.getFiducialResults().get(0);
                if (f.getTargetPoseRobotSpace() != null) {
                    Position p = f.getTargetPoseRobotSpace().getPosition();
                    telemetry.addData("Ilk ID 3D", "%.3f %.3f %.3f %s", p.x, p.y, p.z, p.unit);
                }
                telemetry.addData("Odometri yas ms", "%.0f", r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency());
            }
        } catch (RuntimeException e) {
            telemetry.addData("Veri hatasi", e.toString());
        }
    }

    @Override
    public void stop() {
        if (ll != null) {
            ll.stop();
        }
    }
}
