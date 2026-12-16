package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/**
 * HEDEFLEME OPTİMİZASYON: sadece hive'a dönmeyi (nişan) test eder ve ayarlatır.
 * Shooter, feeder ve intake HİÇ ÇALIŞMAZ (bu sınıf onları açmaz bile).
 *
 * INIT sırasında ittifak seçimi:  D-pad sol = RED,  D-pad sağ = BLUE  (varsayılan RED)
 * Robotu seçilen ittifakın başlangıç noktasına koy, START.
 *
 *   LT / L2 (basılı)     robot hive merkezine döner (bırakınca durur)
 *   Sol / sağ çubuk      robotu başka yere götürüp oradan tekrar dene (saha merkezli)
 *   D-pad yukarı         açıyı sıfırla (robot sürücüden uzağa bakarken)
 *   D-pad aşağı          konumu başlangıç noktasına sıfırla (robot oradayken)
 * Driver Station gamepad'i ya da bilgisayara takılı gamepad (sayfa açıkken) kullanılır.
 *
 * Her nişan denemesinin sonucu ekrana yazılır: hedefe kaç sn'de oturdu, hedefi ne kadar
 * aştı (overshoot), son hata. Açı kP / kD ve kS sayfadaki Odometri bölümünden değişir.
 */
@TeleOp(name = "Hedefleme Optimizasyon", group = "Test")
public class HedeflemeOptimizasyon extends OpMode {

    private static final double OLU_BOLGE = 0.35;
    private static final double SURUS_HIZI = 0.5;
    private static final double TETIK_ESIGI = 0.3;

    private Sase sase;
    private final ElapsedTime sayac = new ElapsedTime();
    private final ElapsedTime denemeSayac = new ElapsedTime();

    private boolean blue = false;
    private double basX, basY, basAci, surucuYonu, hedefX, hedefY;
    private boolean ustYari = false;
    private final HucreNisan hucreNisan = new HucreNisan();

    // Nişan durumu ve ölçümleri
    private boolean nisanAktif, hazir;
    private double hedefAci, hata;
    private double ilkHataIsareti;
    private double enBuyukAsma;
    private double hazirOlmaSuresi = -1;
    private int denemeNo = 0;
    private String sonDeneme = "Henuz deneme yok. LT / L2'yi basili tut.";
    private boolean cubuklarOrtalandi = false;
    private String kaynak = "";
    /** Maçtaki nişanla aynı PID (burada bulunan ayar TeleOp ve otonomda aynen geçerli). */
    private final DonusPid pid = new DonusPid();
    private VoltageSensor akuSensor;

    private double aku() {
        return akuSensor == null ? 0 : akuSensor.getVoltage();
    }

    @Override
    public void init() {
        sase = new Sase(hardwareMap);
        java.util.Iterator<VoltageSensor> it = hardwareMap.voltageSensor.iterator();
        akuSensor = it.hasNext() ? it.next() : null;
        sase.sifirlaVeKalibreEt();
        PcKontrol.gpBasilanlariTemizle();
        PcKontrol.odoKomutAl();
        ittifakAyarla();
    }

    @Override
    public void init_loop() {
        sase.guncelle();
        boolean sol = gamepad1.dpad_left || PcKontrol.gpBasili(PcKontrol.GP_SOL);
        boolean sag = gamepad1.dpad_right || PcKontrol.gpBasili(PcKontrol.GP_SAG);
        if (sol && blue) {
            blue = false;
            ittifakAyarla();
        } else if (sag && !blue) {
            blue = true;
            ittifakAyarla();
        }
        String metin = "HEDEFLEME OPTIMIZASYON - INIT\n"
                + "Ittifak: " + (blue ? "BLUE" : "RED") + "   (D-pad sol = RED, D-pad sag = BLUE)\n"
                + String.format("Baslangic: (%.0f, %.0f) aci %.0f   Hedef: (%.0f, %.0f)\n",
                basX, basY, basAci, hedefX, hedefY)
                + "Robotu baslangic noktasina koy, START.\n"
                + "Shooter / feeder / intake bu programda CALISMAZ.\n"
                + "Pinpoint: " + sase.pinpoint.getDeviceStatus();
        telemetry.addLine(metin);
        PcKontrol.durumYaz(metin);
    }

    private void ittifakAyarla() {
        if (blue) {
            basX = Saha.BLUE_BASLANGIC_X;
            basY = Saha.BLUE_BASLANGIC_Y;
            basAci = Saha.BLUE_BASLANGIC_ACI;
            surucuYonu = Saha.BLUE_SURUCU_YONU;
            hedefX = Saha.BLUE_HEDEF_X;
            hedefY = Saha.BLUE_HEDEF_Y;
        } else {
            basX = Saha.RED_BASLANGIC_X;
            basY = Saha.RED_BASLANGIC_Y;
            basAci = Saha.RED_BASLANGIC_ACI;
            surucuYonu = Saha.RED_SURUCU_YONU;
            hedefX = Saha.RED_HEDEF_X;
            hedefY = Saha.RED_HEDEF_Y;
        }
    }

    @Override
    public void start() {
        sase.konumYaz(basX, basY, basAci);
        PcKontrol.gpBasilanlariTemizle();
        cubuklarOrtalandi = false;
        sayac.reset();
    }

    @Override
    public void loop() {
        sase.guncelle();
        double dt = Math.max(0.001, Math.min(sayac.seconds(), 0.1));
        sayac.reset();

        // ---- Girdiler (bilgisayar gamepad'i varsa o, yoksa Driver Station) ----
        double lx, ly, rx;
        boolean ates, aciSifirla, konumSifirla, baglanti;
        if (PcKontrol.pcGamepadYasiMs() < 3000) {
            kaynak = "BILGISAYAR";
            baglanti = PcKontrol.pcGamepadTaze();
            lx = PcKontrol.gpLx;
            ly = PcKontrol.gpLy;
            rx = PcKontrol.gpRx;
            ates = (PcKontrol.gpLt > TETIK_ESIGI || PcKontrol.basili("KeyT")) && baglanti;
            aciSifirla = PcKontrol.gpBasildi(PcKontrol.GP_YUKARI);
            konumSifirla = PcKontrol.gpBasildi(PcKontrol.GP_ASAGI);
        } else {
            kaynak = "DRIVER STATION";
            baglanti = true;
            lx = gamepad1.left_stick_x;
            ly = gamepad1.left_stick_y;
            rx = gamepad1.right_stick_x;
            ates = gamepad1.left_trigger > TETIK_ESIGI;
            aciSifirla = gamepad1.dpadUpWasPressed();
            konumSifirla = gamepad1.dpadDownWasPressed();
        }
        if (aciSifirla) {
            sase.aciYaz(surucuYonu);
        }
        if (konumSifirla) {
            sase.konumYaz(basX, basY, basAci);
        }
        if (!cubuklarOrtalandi && Math.abs(lx) < OLU_BOLGE && Math.abs(ly) < OLU_BOLGE
                && Math.abs(rx) < OLU_BOLGE) {
            cubuklarOrtalandi = true;
        }
        double ileri = cubuklarOrtalandi ? sekil(-ly) * SURUS_HIZI : 0;
        double yan = cubuklarOrtalandi ? sekil(lx) * SURUS_HIZI : 0;
        double donus = cubuklarOrtalandi ? sekil(rx) * SURUS_HIZI * 0.7 : 0;

        // ---- Nişan: robotun bulunduğu yarımdaki hücre girişine ----
        ustYari = Saha.ustYarida(sase.getY(), ustYari);
        // Robotun konumuna gore agizda en guvenli nokta (TeleOp / otonomla ayni: HucreNisan)
        HucreNisan.Nokta hn = hucreNisan.nokta(sase.getX(), sase.getY(), hedefX, hedefY, ustYari);
        double[] giris = {hn.x, hn.y};
        String hucre = ustYari ? "UST hucre agzi" : "ALT hucre agzi";
        boolean oncekiAktif = nisanAktif;
        nisanAktif = ates && baglanti && sase.pinpointHazir();
        double vh = sase.pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        if (nisanAktif) {
            double h = sase.aciRad();
            hedefAci = Math.atan2(giris[1] - sase.getY(), giris[0] - sase.getX())
                    + Math.toRadians(RobotCekirdek.ATIS_YONU_DERECE);
            double e = hedefAci - h;
            while (e > Math.PI) e -= 2 * Math.PI;
            while (e < -Math.PI) e += 2 * Math.PI;
            hata = Math.toDegrees(e);

            if (!oncekiAktif) {
                // Yeni deneme başladı
                denemeNo++;
                denemeSayac.reset();
                ilkHataIsareti = Math.signum(hata);
                enBuyukAsma = 0;
                hazirOlmaSuresi = -1;
                pid.sifirla();
            }
            // Hedefi geçme (hata işareti değiştiyse ne kadar geçti)
            if (ilkHataIsareti != 0 && Math.signum(hata) == -ilkHataIsareti) {
                enBuyukAsma = Math.max(enBuyukAsma, Math.abs(hata));
            }
            hazir = Math.abs(hata) <= PcKontrol.nisanTolerans
                    && Math.abs(vh) < RobotCekirdek.NISAN_DURMUS_DERECE_SN;
            if (hazir && hazirOlmaSuresi < 0) {
                hazirOlmaSuresi = denemeSayac.seconds();
            }

            double w = pid.hesapla(hata, vh, dt, PcKontrol.nisanTolerans, PcKontrol.odoMaxHiz);
            donus = -w;   // surRobot: dönüş saat yönünde (+)
        } else if (oncekiAktif) {
            // Deneme bitti (tuş bırakıldı): sonucu kaydet
            sonDeneme = String.format("Deneme %d: %s, hedefi en fazla %.1f derece asti, birakinca hata %+.1f derece",
                    denemeNo,
                    hazirOlmaSuresi < 0 ? "hedefe OTURMADI" : String.format("%.2f sn'de hedefe oturdu", hazirOlmaSuresi),
                    enBuyukAsma, hata);
        }

        if (!baglanti) {
            sase.dur();
        } else if (sase.pinpointHazir()) {
            sase.surSaha(ileri, yan, donus, Math.toRadians(surucuYonu));
        } else {
            sase.surRobot(ileri, yan, donus);
        }

        // ---- Ekran ----
        StringBuilder sb = new StringBuilder();
        sb.append("HEDEFLEME OPTIMIZASYON (").append(blue ? "BLUE" : "RED").append(")   gamepad: ").append(kaynak)
                .append(baglanti ? "" : "   BAGLANTI YOK").append('\n');
        sb.append("Shooter / feeder / intake KAPALI\n");
        sb.append(String.format("Konum    : X %.0f mm   Y %.0f mm   Aci %.1f derece   (Pinpoint %s)\n",
                sase.getX(), sase.getY(), sase.aciDerece(), sase.pinpoint.getDeviceStatus()));
        double uzaklik = Math.hypot(giris[0] - sase.getX(), giris[1] - sase.getY());
        if (nisanAktif) {
            sb.append(String.format("Nisan    : %s (%.0f, %.0f) yonu %.1f derece, hata %+.1f, donus hizi %.0f der/sn -> %s\n",
                    hucre, giris[0], giris[1], Math.toDegrees(hedefAci), hata, vh, hazir ? "HAZIR" : "DONUYOR"));
            sb.append(String.format("Deneme %d: %.1f sn, en fazla asma %.1f derece%s\n", denemeNo,
                    denemeSayac.seconds(), enBuyukAsma,
                    hazirOlmaSuresi < 0 ? "" : String.format(", %.2f sn'de oturdu", hazirOlmaSuresi)));
        } else {
            sb.append(String.format("Nisan    : %s (%.0f, %.0f), uzaklik %.0f mm  (LT / L2 basili tut)\n",
                    hucre, giris[0], giris[1], uzaklik));
        }
        sb.append("Son      : ").append(sonDeneme).append('\n');
        sb.append(String.format("Ayarlar  : aci kP %.4f  kI %.4f  kD %.5f  kS %.2f  max %.2f  tolerans %.1f derece\n",
                PcKontrol.aciKp, PcKontrol.aciKi, PcKontrol.aciKd, PcKontrol.odoKs, PcKontrol.odoMaxHiz,
                PcKontrol.nisanTolerans));
        sb.append(String.format("PID      : I katkisi %+.3f   aku %.2f V (sase enkoder hiz kontrolunde: voltaj hub'da telafi)\n",
                pid.iKatkisi(), aku()));
        sb.append("Ipucu    : hedefi asiyorsa kD'yi artir ya da kP'yi azalt; yavas oturuyorsa kP'yi artir;\n"
                + "           hedefin 1-2 derece yakininda durup kaliyorsa kI'yi artir (0.001'den basla) ya da kS'yi artir.\n");
        if (!cubuklarOrtalandi) {
            sb.append("!!! Surus kilitli: cubuklar ortada okunmuyor, cubuklari birak !!!\n");
        }
        String metin = sb.toString();
        telemetry.addLine(metin);
        PcKontrol.durumYaz(metin);
    }

    private static double sekil(double v) {
        double a = Math.abs(v);
        if (a < OLU_BOLGE) {
            return 0;
        }
        double o = Math.min(1.0, (a - OLU_BOLGE) / (1.0 - OLU_BOLGE));
        return Math.signum(v) * o * o;
    }

    @Override
    public void stop() {
        if (sase != null) {
            sase.dur();
        }
        PcKontrol.durumYaz("Durduruldu.");
    }
}