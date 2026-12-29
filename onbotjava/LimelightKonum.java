package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.List;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/** Yatay hedef takibi ve sürücü isteğiyle MegaTag konum düzeltmesi. */
final class LimelightKonum {
    private static final int PIPELINE = 0;
    private static final double AZAMI_KARE_YASI_MS = 140;
    private Limelight3A kamera;
    // RED 30-33, 8 durak / 168 kare. İleri, sol, yukarı (mm), yaw/pitch/roll (rad).
    // Y ile kaydedilen yeni bir montaj bu varsayılanın önüne geçer.
    private static final double[] RED_8_DURAK = {
        166.0558674026278, -9.100598135685512, 268.3963075792756,
        -0.04844790910480865, 0.8924109775803492, 0.038174814925005233
    };
    private double[] montaj = RED_8_DURAK;

    private void yukle(HardwareMap hw) {
        montaj = RED_8_DURAK;
        String metin=hw.appContext.getSharedPreferences("okeanos_ll",0).getString("montaj1","");
        if(!metin.startsWith("[") || !metin.endsWith("]")) return;
        String[] alan=metin.substring(1,metin.length()-1).split(",");
        if(alan.length!=6) return;
        double[] a=new double[6];
        try {
            for(int i=0;i<6;i++) {
                a[i]=Double.parseDouble(alan[i]);
                if(!Double.isFinite(a[i])) return;
            }
            montaj=a;
        } catch(NumberFormatException ignored) {}
    }
    private String durum = "ODO | LL KAPALI";

    boolean acik() {
        return kamera != null;
    }

    void acKapa(HardwareMap hw) {
        if (acik()) {
            kapat();
            return;
        }
        durum = "ODO | Kamera bulunamadi";
        try {
            yukle(hw);
            kamera = hw.tryGet(Limelight3A.class, "limelight");
            if (kamera == null) {
                List<Limelight3A> kameralar = hw.getAll(Limelight3A.class);
                if (kameralar.size() != 1) return;
                kamera = kameralar.get(0);
            }
            kamera.setPollRateHz(50);
            kamera.start();
            if (!kamera.pipelineSwitch(PIPELINE)) {
                kapat();
                durum = "ODO | LL pipeline 0 acilamadi";
                return;
            }
            durum = (montaj == RED_8_DURAK ? "Kalibre 8 durak" : "Kayitli montaj") + " | Konum icin D-pad asagi";
        } catch (RuntimeException e) {
            kapat();
            durum = "Kamera baslatilamadi";
        }
    }

    private double damga = Double.NaN;
    private double hata = Double.NaN;
    private int grup = -1, merkezKare;
    private long sonNs;

    // Kamera sağa +X, öne +Z. Dönüş PID'si sola pozitif.
    private double merkez(Position[] etiket, int ilk) {
        double[] v=KameraMontaj.ortalama(etiket,ilk);
        if(v==null) return Double.NaN;
        double[] hedef=KameraMontaj.robot(montaj,v[3],v[4],v[5]);
        return hedef[0]>0 ? Math.toDegrees(Math.atan2(hedef[1],hedef[0])) : Double.NaN;
    }

    void izle(RobotCekirdek.Girdi g, boolean mavi) {
        g.llHata = Double.NaN;
        g.llPoz = null;
        g.llHazir = false;
        if (kamera == null || !g.baglanti || !g.shooter || g.ters) {
            kaybet();
            return;
        }
        try {
            LLResult r = kamera.getLatestResult();
            if (!kamera.isConnected() || r == null || !r.isValid() || r.getPipelineIndex() != PIPELINE) {
                kaybet();
                return;
            }
            double yas = r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency();
            long simdi = System.nanoTime();
            if (!(yas >= 0 && yas <= AZAMI_KARE_YASI_MS && r.getTimestamp() > 0)) {
                kaybet();
                return;
            }
            if (damga != r.getTimestamp()) {
                damga = r.getTimestamp();
                Position[] noktalar = new Position[8];
                for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                    int i = f.getFiducialId() - (mavi ? 38 : 30);
                    if (i < 0 || i >= 8 || f.getTargetPoseCameraSpace() == null) continue;
                    Position v = f.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.MM);
                    if (v.z > 100 && v.z < 5000 && Math.abs(v.x) < 4000) noktalar[i] = v;
                }
                double a = merkez(noktalar, 0), b = merkez(noktalar, 4);
                if (Double.isFinite(a) == Double.isFinite(b)) {
                    kaybet();
                    return;
                }
                int yeni = Double.isFinite(a) ? 0 : 4;
                double ham = yeni == 0 ? a : b;
                if (grup != yeni || simdi - sonNs > 140000000L) {
                    merkezKare = 0;
                    hata = ham;
                } else {
                    hata += 0.6 * (ham - hata);
                }
                sonNs = simdi;
                grup = yeni;
                // Yalnız yeni kareler. Tek etiket otomatik poz doğrulaması için yeterli değil.
                if (r.getBotposeTagCount() >= 2) g.llPoz = sahaPozu(r.getBotpose());
                double tol = PcKontrol.nisanTolerans;
                merkezKare = Math.abs(ham) <= tol && Math.abs(hata) <= tol ? merkezKare + 1 : 0;
            }
            if (simdi - sonNs > 140000000L) kaybet();
            g.llHata = hata;
            g.llHazir = merkezKare >= 3;
        } catch (RuntimeException e) {
            kaybet();
        }
    }

    private static double[] sahaPozu(Pose3D poz) {
        if (poz == null) return null;
        Position p = poz.getPosition().toUnit(DistanceUnit.MM);
        double aci = poz.getOrientation().getYaw(AngleUnit.DEGREES);
        if (!(Math.abs(p.x) <= Saha.YARI_MM && Math.abs(p.y) <= Saha.YARI_MM
                && Math.abs(p.z) <= 250 && Double.isFinite(aci))) return null;
        return new double[]{p.x, p.y, aci};
    }

    private void kaybet() {
        grup = -1;
        merkezKare = 0;
        hata = Double.NaN;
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
            double[] p = sahaPozu(poz);
            if (p == null) return reddet("Saha pozu sinir disi");
            durum = String.format("AprilTag pozu X %.0f Y %.0f aci %.1f", p[0], p[1], p[2]);
            return p;
        } catch (RuntimeException e) {
            return reddet("Kamera verisi okunamadi");
        }
    }

    private double[] reddet(String neden) {
        durum = neden;
        return null;
    }

    void kapat() {
        kaybet();
        damga = Double.NaN;
        sonNs = 0;
        durum = "ODO | LL KAPALI";
        if (kamera == null) return;
        try {
            kamera.stop();
        } catch (RuntimeException ignored) {
            // Kamera sökülmüş olsa da OpMode durdurulabilsin.
        }
        kamera = null;
    }
}
