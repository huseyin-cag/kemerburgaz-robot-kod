package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Odometri ve otonom sürüş testi (sadece şase + Pinpoint; shooter/intake/feeder'a dokunmaz).
 *
 * Sayfadaki "Odometri testi" panelinden:
 *   Git      : yazılan mesafe kadar seçilen yöne (ileri/geri/sol/sağ) gider ve durur
 *   Dön      : yazılan açı kadar döner (+ sola, - sağa)
 *   Dur      : hareketi iptal eder
 *   Sıfırla  : Pinpoint konumunu (0,0,0) yapar
 * Hareket yokken W A S D / Q E ile robotu elle (yavaş) konumlandırabilirsin.
 *
 * Ekranda (Driver Station + sayfa): anlık konum, başlangıç konumu (START anı), başlangıca göre
 * fark (dX, dY, düz mesafe, dAçı), robotun başlangıç yönüne göre ileri/yan fark ve toplam yol.
 * INIT'te motorlar çalışmaz; robotu elle itip odometriyi kontrol edebilirsin.
 * Gamepad1 A: başlangıcı bulunulan yere al.
 *
 * Hareketi HedefSurucu yapar (TeleOp'lardaki otonom Git/Dön ve otonom kodu da aynısını kullanır).
 * Ayarlar sayfadan: mesafe kP/kD, kS, en yüksek güç, hızlanma, yan düzeltme kP, açı kP/kD.
 */
@TeleOp(name = "PC Odometri Testi", group = "PC")
public class PcOdometriTesti extends OpMode {

    private static final double ELLE_HIZ = 0.35;

    private Sase sase;
    private final HedefSurucu oto = new HedefSurucu();
    private final ElapsedTime sayac = new ElapsedTime();
    private String mesaj = "";

    // Başlangıç konumu ve ondan bu yana gidilen yol (odometri kontrolü için)
    private double basX, basY, basAci;
    private double yol, sonX, sonY;
    /** Toplam yola eklemek için en az bu kadar ilerlemek gerekir (durgunken titreşim birikmesin). */
    private static final double YOL_ESIGI_MM = 5;
    private boolean oncekiA = false;

    @Override
    public void init() {
        sase = new Sase(hardwareMap);
        PcKontrol.basilanlariTemizle();
        PcKontrol.odoKomutAl();
        PcKontrol.durumYaz("Odometri testi hazir. Robot hareketsizken INIT -> START.");
    }

    @Override
    public void init_loop() {
        sase.guncelle();
        // INIT'te motor çalışmaz: robotu elle itip konumun değişimini burada izleyebilirsin.
        if (gamepad1.a && !oncekiA) {
            baslangiciAl();
        }
        oncekiA = gamepad1.a;
        yolGuncelle();
        String metin = "ODOMETRI TESTI (INIT - motorlar kapali, robotu elle itebilirsin)\n"
                + konumRaporu()
                + "\nGamepad1 A: baslangici buraya al.  START'ta baslangic yeniden alinir.";
        PcKontrol.durumYaz(metin);
        telemetry.addLine(metin);
    }

    @Override
    public void start() {
        PcKontrol.odoKomutAl();
        sayac.reset();
        baslangiciAl();
    }

    /** Şu anki konumu başlangıç say, toplam yolu sıfırla. */
    private void baslangiciAl() {
        basX = sase.getX();
        basY = sase.getY();
        basAci = sase.aciDerece();
        sonX = basX;
        sonY = basY;
        yol = 0;
        mesaj = String.format("Baslangic alindi: X %.0f  Y %.0f  Aci %.1f", basX, basY, basAci);
    }

    private void yolGuncelle() {
        double d = Math.hypot(sase.getX() - sonX, sase.getY() - sonY);
        if (d >= YOL_ESIGI_MM) {
            yol += d;
            sonX = sase.getX();
            sonY = sase.getY();
        }
    }

    /** Anlık konum, başlangıç ve başlangıca göre fark satırları. */
    private String konumRaporu() {
        double x = sase.getX(), y = sase.getY(), aci = sase.aciDerece();
        double dx = x - basX, dy = y - basY;
        double dAci = aci - basAci;
        while (dAci > 180) dAci -= 360;
        while (dAci < -180) dAci += 360;
        // Başlangıçtaki robot yönüne göre: ileri (+) / geri (-), sola (+) / sağa (-)
        double r = Math.toRadians(basAci);
        double ileri = dx * Math.cos(r) + dy * Math.sin(r);
        double sol = -dx * Math.sin(r) + dy * Math.cos(r);
        StringBuilder sb = new StringBuilder();
        sb.append(String.format("Konum    : X %.0f mm   Y %.0f mm   Aci %.1f derece\n", x, y, aci));
        sb.append(String.format("Baslangic: X %.0f mm   Y %.0f mm   Aci %.1f derece\n", basX, basY, basAci));
        sb.append(String.format("Fark     : dX %+.0f mm   dY %+.0f mm   duz mesafe %.0f mm   dAci %+.1f derece\n",
                dx, dy, Math.hypot(dx, dy), dAci));
        sb.append(String.format("Robota gore: ileri %+.0f mm   sola %+.0f mm   (baslangictaki yonune gore)\n",
                ileri, sol));
        sb.append(String.format("Toplam yol: %.0f mm\n", yol));
        sb.append(String.format("Pinpoint : %s%s\n", sase.pinpoint.getDeviceStatus(),
                sase.pinpointHazir() ? "" : "   << HAZIR DEGIL"));
        return sb.toString();
    }

    @Override
    public void loop() {
        sase.guncelle();
        double dt = Math.max(0.001, Math.min(sayac.seconds(), 0.1));
        sayac.reset();

        String k = PcKontrol.odoKomutAl();
        if (k != null) {
            if (k.equals("git")) {
                oto.git(sase, PcKontrol.odoMesafeCm, PcKontrol.odoYon);
            } else if (k.equals("don")) {
                oto.don(sase, PcKontrol.odoAciDerece);
            } else if (k.equals("dur")) {
                oto.iptal(sase, "IPTAL: Dur'a basildi");
            } else if (k.equals("sifirla")) {
                oto.iptal(sase, "IPTAL: konum sifirlandi");
                sase.konumYaz(0, 0, 0);
                sase.guncelle();
                baslangiciAl();
                mesaj = "Konum sifirlandi (0, 0, 0); baslangic da buraya alindi.";
            }
        }
        if (gamepad1.a && !oncekiA) {
            baslangiciAl();
        }
        oncekiA = gamepad1.a;
        yolGuncelle();

        boolean baglanti = PcKontrol.komutTaze();
        double ileri = (tus("KeyW") - tus("KeyS")) * ELLE_HIZ;
        double yan = (tus("KeyD") - tus("KeyA")) * ELLE_HIZ;
        double donus = (tus("KeyE") - tus("KeyQ")) * ELLE_HIZ * 0.7;

        if (!baglanti) {
            oto.iptal(sase, "IPTAL: sayfa baglantisi koptu");
            sase.dur();
        } else if (oto.aktif()) {
            if (ileri != 0 || yan != 0 || donus != 0) {
                oto.iptal(sase, "IPTAL: elle surus");
            } else {
                oto.guncelle(sase, dt);
            }
        } else {
            sase.surRobot(ileri, yan, donus);
        }

        StringBuilder sb = new StringBuilder();
        sb.append("ODOMETRI TESTI\n");
        sb.append(oto.aktif() ? oto.durumSatiri(sase)
                : "Durum    : bekliyor (W A S D / Q E ile elle konumlandirabilirsin)").append('\n');
        sb.append(konumRaporu());
        sb.append(String.format("Hiz     : %.0f mm/sn\n", Math.hypot(
                sase.pinpoint.getVelX(DistanceUnit.MM), sase.pinpoint.getVelY(DistanceUnit.MM))));
        sb.append(String.format("Ayarlar  : kP %.5f  kD %.5f  kS %.2f  max %.2f  hizlanma %.2f/sn  yan kP %.4f\n",
                PcKontrol.odoKp, PcKontrol.odoKd, PcKontrol.odoKs, PcKontrol.odoMaxHiz,
                PcKontrol.odoIvme, PcKontrol.odoYanKp));
        sb.append(String.format("           aci kP %.4f  aci kD %.5f\n", PcKontrol.aciKp, PcKontrol.aciKd));
        sb.append("Gamepad1 A: baslangici buraya al\n\n");
        sb.append(oto.sonuc());
        if (mesaj.length() > 0) {
            sb.append("\n>> ").append(mesaj);
        }
        if (!sase.pinpointHazir()) {
            sb.append("\nUYARI: Pinpoint hazir degil; otonom hareket yanlis olur.\n");
        }
        String metin = sb.toString();
        PcKontrol.durumYaz(metin);
        telemetry.addLine(metin);
    }

    private double tus(String kod) {
        return PcKontrol.basili(kod) ? 1 : 0;
    }

    @Override
    public void stop() {
        if (sase != null) {
            sase.dur();
        }
        PcKontrol.durumYaz("Durduruldu.");
    }
}