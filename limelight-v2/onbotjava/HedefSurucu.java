package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/**
 * Pinpoint ile hedefe gitme: "şu kadar cm ileri/geri/sola/sağa git" ve "şu kadar derece dön".
 * PC Odometri Testi'ndeki kontrolün aynısı; katsayılar PcKontrol'de (sayfadan ayarlanır):
 *   mesafe gücü = odoKp * kalan mesafe - odoKd * hız  (+ en az odoKs, en fazla odoMaxHiz)
 *   dönüş gücü  = DonusPid (aciKp * kalan açı + aciKi * integral - aciKd * dönüş hızı)
 * Giderken açıyı korur ve yana kaymayı düzeltir. Otonom kodunda da bu sınıf kullanılabilir.
 */
public class HedefSurucu {

    private static final double KONUM_TOLERANS_MM = 10;
    private static final double ACI_TOLERANS_DERECE = 1.0;
    private static final double DURMUS_HIZ_MM_SN = 40;
    private static final double DURMUS_DONUS_DERECE_SN = 5;
    private static final double ZAMAN_ASIMI_SN = 8;
    /**
     * Gevşek varışta (TeleOp atış noktası): robot TAKILMA_SN boyunca durmuşsa ve hedefe
     * toleransın TAKILMA_KAT katı kadar yakınsa varmış sayılır. 2026-12-05 maç kaydında robot
     * atış noktasına ~10 mm kala (tolerans 10 mm) 2 sn kıpırdamadan bekledi; kS onu itemedi.
     */
    private static final double TAKILMA_SN = 0.3;
    private static final double TAKILMA_KAT = 2.0;
    /**
     * Şase 1.0 güçte (enkoder hız kontrolü) yaklaşık kaç mm/sn gider (yavaşlama profili için).
     * Robotta tam ölçülemedi (0.5 sn'de sabit hıza oturmuyor); PcKontrol.odoFren (300) bu 2000
     * değerine göre robotta DENENEREK bulundu. Bunu değiştirirsen odoFren'i de yeniden ayarla.
     */
    public static final double GUC_BASINA_HIZ_MM_SN = 2000;
    // Hızlanma sınırı ve yan düzeltme artık sayfadan: PcKontrol.odoIvme, PcKontrol.odoYanKp

    private boolean aktif;
    /** Gidiş çizgisi (başlangıçtan hedefe birim yön) ve uzunluğu; dönüşte 0. */
    private double yolX, yolY, yolUzunluk;
    private double enBuyukSapma;
    private String ad = "";
    private double hedefX, hedefY, hedefAci;
    private double basX, basY, basAci;
    private double istenenMm;
    private boolean varisBekliyor;
    /** Bu hareketin varış toleransları; baslat() varsayılana döndürür, noktayaGitGevsek gevşetir. */
    private double konumTol = KONUM_TOLERANS_MM, aciTol = ACI_TOLERANS_DERECE;
    private boolean gevsek;
    /**
     * Geçiş noktası (otonom planında V): robot burada DURMAZ. Hızını korur (yavaşlama, noktaya
     * kalan + sonraki noktaya olan mesafeye göre), noktaya gecisYaricap kadar yaklaşınca ya da
     * noktayı geçince biter; motorlara dur denmez ve sıradaki hareket bu hızdan devam eder.
     */
    private boolean gecis;
    private double gecisYaricap, sonrakiMm;
    /** Önceki hareket geçişti: baslat() sürüş komutlarını sıfırlamasın (robot yavaşlamasın). */
    private boolean hizKoru;
    private boolean takiliBekliyor;
    private final ElapsedTime takilmaSayac = new ElapsedTime();
    private final ElapsedTime hareketSayac = new ElapsedTime();
    private final ElapsedTime varisSayac = new ElapsedTime();
    private double kIleri, kYan, kDonus;
    /** Açı kontrolü (nişan, TeleOp ve otonomla ortak PID). */
    private final DonusPid donusPid = new DonusPid();
    private String sonuc = "Henuz otonom hareket yapilmadi.";

    public boolean aktif() {
        return aktif;
    }

    public String sonuc() {
        return sonuc;
    }

    /** Robotun baktığı yöne göre cm kadar git. yon: "ileri", "geri", "sol", "sag". */
    public void git(Sase s, double cm, String yon) {
        baslat(s);
        istenenMm = cm * 10.0;
        double rIleri = 0, rSola = 0;
        if (yon.equals("ileri")) rIleri = istenenMm;
        else if (yon.equals("geri")) rIleri = -istenenMm;
        else if (yon.equals("sol")) rSola = istenenMm;
        else rSola = -istenenMm;
        hedefX = basX + rIleri * Math.cos(basAci) - rSola * Math.sin(basAci);
        hedefY = basY + rIleri * Math.sin(basAci) + rSola * Math.cos(basAci);
        yolAyarla();
        ad = String.format("%.0f cm %s", cm, yon);
    }

    /** Derece kadar dön (+ sola, - sağa). */
    public void don(Sase s, double derece) {
        baslat(s);
        istenenMm = 0;
        hedefAci = basAci + Math.toRadians(derece);
        ad = String.format("%.0f derece don", derece);
    }

    /** Sahada belirli bir noktaya (mm) ve açıya (derece) git (otonom için). */
    public void noktayaGit(Sase s, double xMm, double yMm, double aciDerece) {
        baslat(s);
        hedefX = xMm;
        hedefY = yMm;
        hedefAci = Math.toRadians(aciDerece);
        istenenMm = Math.hypot(xMm - basX, yMm - basY);
        yolAyarla();
        ad = String.format("(%.0f, %.0f, %.0f derece) noktasina git", xMm, yMm, aciDerece);
    }

    /**
     * TeleOp atış noktası gibi tam isabet gerekmeyen gidiş: konumTolMm / aciTolDerece içinde
     * durunca biter; ayrıca robot durmuş ve bunların TAKILMA_KAT katı içindeyse TAKILMA_SN sonra
     * yine biter (hedefe birkaç mm kala takılıp beklemesin). Açıyı sonra nişan düzeltir.
     */
    public void noktayaGitGevsek(Sase s, double xMm, double yMm, double aciDerece,
                                 double konumTolMm, double aciTolDerece) {
        noktayaGit(s, xMm, yMm, aciDerece);
        konumTol = konumTolMm;
        aciTol = aciTolDerece;
        gevsek = true;
    }

    /**
     * Otonom geçiş noktası: (x, y)'den durmadan geçer. Giderken aciDerece'ye döner (genelde
     * sıradaki noktanın açısı, ör. hive'a bakış). yaricapMm: noktaya bu kadar yaklaşınca biter.
     * sonrakiMm: bu noktadan sıradaki noktaya mesafe (yavaşlama profili ona göre).
     */
    public void noktadanGec(Sase s, double xMm, double yMm, double aciDerece, double yaricapMm, double sonrakiMm) {
        noktayaGit(s, xMm, yMm, aciDerece);
        gecis = true;
        gecisYaricap = yaricapMm;
        this.sonrakiMm = Math.max(0, sonrakiMm);
        ad = String.format("(%.0f, %.0f) noktasindan GEC (durmadan), aci %.0f", xMm, yMm, aciDerece);
    }

    private void yolAyarla() {
        double dx = hedefX - basX, dy = hedefY - basY;
        yolUzunluk = Math.hypot(dx, dy);
        if (yolUzunluk > 1e-6) {
            yolX = dx / yolUzunluk;
            yolY = dy / yolUzunluk;
        }
    }

    private void baslat(Sase s) {
        basX = s.getX();
        basY = s.getY();
        basAci = s.aciRad();
        hedefX = basX;
        hedefY = basY;
        hedefAci = basAci;
        yolUzunluk = 0;
        enBuyukSapma = 0;
        aktif = true;
        varisBekliyor = false;
        takiliBekliyor = false;
        konumTol = KONUM_TOLERANS_MM;
        aciTol = ACI_TOLERANS_DERECE;
        gevsek = false;
        gecis = false;
        if (!hizKoru) {
            kIleri = kYan = kDonus = 0;
        }
        hizKoru = false;
        donusPid.sifirla();
        hareketSayac.reset();
    }

    public void iptal(Sase s, String neden) {
        if (aktif) {
            bitir(s, neden);
            s.dur();
            hizKoru = false;
        }
    }

    /** Aktifken her döngüde çağır: şaseyi hedefe doğru sürer, varınca durur. */
    public void guncelle(Sase s, double dt) {
        if (!aktif) {
            return;
        }
        double x = s.getX(), y = s.getY(), h = s.aciRad();
        double vx = s.pinpoint.getVelX(DistanceUnit.MM);
        double vy = s.pinpoint.getVelY(DistanceUnit.MM);
        double vh = s.pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);

        double ex = hedefX - x;
        double ey = hedefY - y;
        double mesafe = Math.hypot(ex, ey);
        if (gecis && mesafe <= gecisYaricap) {
            gecisBitti(s);
            return;
        }
        double ux, uy;
        if (yolUzunluk > 50) {
            // Gidiş çizgisine göre ayır: boyuna (hedefe kalan) ve yanal (çizgiden sapma).
            double tx = yolX, ty = yolY;        // gidiş yönü (birim)
            double nx = -ty, ny = tx;           // çizgiye dik, sola
            double boyuna = ex * tx + ey * ty;
            double yanal = ex * nx + ey * ny;   // robotun çizgiden uzaklığı (işaretli)
            double vBoyuna = vx * tx + vy * ty;
            double vYanal = vx * nx + vy * ny;
            enBuyukSapma = Math.max(enBuyukSapma, Math.abs(yanal));
            if (gecis && boyuna <= 0) {   // noktayı geçti
                gecisBitti(s);
                return;
            }

            // Geçişte robot noktada durmayacak: kalan yol = noktaya kalan + sonraki noktaya.
            double kalan = gecis ? boyuna + sonrakiMm : boyuna;
            double ua = PcKontrol.odoKp * kalan - PcKontrol.odoKd * vBoyuna;
            if (Math.abs(boyuna) > konumTol && Math.abs(ua) < PcKontrol.odoKs) {
                ua = Math.signum(boyuna) * PcKontrol.odoKs;
            }
            ua = yavaslamaSiniri(ua, kalan, konumTol);
            double uc = PcKontrol.odoYanKp * yanal - PcKontrol.odoKd * vYanal;
            double ucSinir = PcKontrol.odoMaxHiz * 0.5;
            uc = Math.max(-ucSinir, Math.min(ucSinir, uc));
            // Toplam güç en yüksek gücü aşmasın; önce yanal düzeltmeye yer bırak.
            double uaSinir = Math.sqrt(Math.max(0, PcKontrol.odoMaxHiz * PcKontrol.odoMaxHiz - uc * uc));
            ua = Math.max(-uaSinir, Math.min(uaSinir, ua));
            ux = ua * tx + uc * nx;
            uy = ua * ty + uc * ny;
        } else {
            ux = PcKontrol.odoKp * ex - PcKontrol.odoKd * vx;
            uy = PcKontrol.odoKp * ey - PcKontrol.odoKd * vy;
            double u = Math.hypot(ux, uy);
            if (mesafe > konumTol && u > 1e-6 && u < PcKontrol.odoKs) {
                ux *= PcKontrol.odoKs / u;
                uy *= PcKontrol.odoKs / u;
                u = PcKontrol.odoKs;
            }
            if (u > PcKontrol.odoMaxHiz) {
                ux *= PcKontrol.odoMaxHiz / u;
                uy *= PcKontrol.odoMaxHiz / u;
            }
        }
        double ileri = ux * Math.cos(h) + uy * Math.sin(h);
        double sola = -ux * Math.sin(h) + uy * Math.cos(h);

        double ehDerece = Math.toDegrees(aciFarki(hedefAci, h));
        double w = donusPid.hesapla(ehDerece, Math.toDegrees(vh), dt, aciTol, PcKontrol.odoMaxHiz);

        boolean yakin = mesafe <= konumTol && Math.abs(ehDerece) <= aciTol;
        boolean durmus = Math.hypot(vx, vy) < DURMUS_HIZ_MM_SN
                && Math.abs(Math.toDegrees(vh)) < DURMUS_DONUS_DERECE_SN;
        boolean takili = gevsek && durmus && hareketSayac.seconds() > TAKILMA_SN
                && mesafe <= konumTol * TAKILMA_KAT && Math.abs(ehDerece) <= aciTol * TAKILMA_KAT;
        if (takili) {
            if (!takiliBekliyor) {
                takiliBekliyor = true;
                takilmaSayac.reset();
            } else if (takilmaSayac.seconds() > TAKILMA_SN) {
                bitir(s, "YAKIN (durdu, hata payi icinde)");
                s.dur();
                return;
            }
        } else {
            takiliBekliyor = false;
        }
        if (yakin && durmus) {
            if (!varisBekliyor) {
                varisBekliyor = true;
                varisSayac.reset();
            } else if (varisSayac.seconds() > 0.2) {
                bitir(s, "TAMAM");
                s.dur();
                return;
            }
        } else {
            varisBekliyor = false;
        }
        if (hareketSayac.seconds() > ZAMAN_ASIMI_SN) {
            bitir(s, "ZAMAN ASIMI (" + (int) ZAMAN_ASIMI_SN + " sn)");
            s.dur();
            return;
        }

        double adim = PcKontrol.odoIvme * dt;
        kIleri = sinirliYaklas(kIleri, ileri, adim);
        kYan = sinirliYaklas(kYan, -sola, adim);    // surRobot: yan sağa (+)
        kDonus = sinirliYaklas(kDonus, -w, adim);   // surRobot: dönüş saat yönünde (+)
        s.surRobot(kIleri, kYan, kDonus);
    }

    public String durumSatiri(Sase s) {
        if (!aktif) {
            return "Otonom   : bekliyor";
        }
        return String.format("Otonom   : %s (%.1f sn)  kalan %.0f mm, %.1f derece",
                ad, hareketSayac.seconds(),
                Math.hypot(hedefX - s.getX(), hedefY - s.getY()),
                Math.toDegrees(aciFarki(hedefAci, s.aciRad())));
    }

    /** Geçiş noktası tamam: motorlar durdurulmaz, sıradaki hareket bu hızdan devam eder. */
    private void gecisBitti(Sase s) {
        bitir(s, "GECILDI (durmadan)");
        hizKoru = true;
    }

    private void bitir(Sase s, String neden) {
        aktif = false;
        double x = s.getX(), y = s.getY(), h = s.aciRad();
        double dx = x - basX, dy = y - basY;
        double gIleri = dx * Math.cos(basAci) + dy * Math.sin(basAci);
        double gSola = -dx * Math.sin(basAci) + dy * Math.cos(basAci);
        StringBuilder sb = new StringBuilder();
        sb.append(String.format("SON OTONOM: %s  ->  %s, %.2f sn\n", ad, neden, hareketSayac.seconds()));
        sb.append(String.format("  Pinpoint'e gore gidilen: ileri %+.0f mm, sola %+.0f mm (toplam %.0f mm)\n",
                gIleri, gSola, Math.hypot(dx, dy)));
        sb.append(String.format("  Donulen aci: %+.1f derece   Hedefe kalan: %.0f mm, %.1f derece\n",
                Math.toDegrees(aciFarki(h, basAci)), Math.hypot(hedefX - x, hedefY - y),
                Math.toDegrees(aciFarki(hedefAci, h))));
        if (yolUzunluk > 50) {
            sb.append(String.format("  En buyuk yana sapma (gidis cizgisinden): %.0f mm\n", enBuyukSapma));
        }
        sonuc = sb.toString();
    }

    /**
     * Yavaşlama profili: robot, hedefe kalan mesafede PcKontrol.odoFren (mm/sn²) ile durabileceği
     * hızdan hızlı gitmesin:  hız <= kök(2 * fren * kalan).  Şase enkoderle hız kontrolünde olduğu
     * için güç = hız / GUC_BASINA_HIZ_MM_SN. Uzun yolda en yüksek güçle gider, yaklaşınca tam
     * zamanında yavaşlar; kazancı artırınca hedefin aşılması (robotta ölçüldü) böyle önlenir.
     * odoFren = 0 ise kapalı.
     */
    private static double yavaslamaSiniri(double u, double kalanMm, double tolMm) {
        if (PcKontrol.odoFren <= 0) {
            return u;
        }
        double kalan = Math.max(0, Math.abs(kalanMm) - tolMm * 0.5);
        double hizSiniri = Math.sqrt(2 * PcKontrol.odoFren * kalan);
        double gucSiniri = Math.max(PcKontrol.odoKs, hizSiniri / GUC_BASINA_HIZ_MM_SN);
        if (Math.abs(u) > gucSiniri && Math.signum(u) == Math.signum(kalanMm)) {
            return Math.signum(u) * gucSiniri;
        }
        return u;
    }

    private static double aciFarki(double a, double b) {
        double d = a - b;
        while (d > Math.PI) d -= 2 * Math.PI;
        while (d < -Math.PI) d += 2 * Math.PI;
        return d;
    }

    private static double sinirliYaklas(double simdi, double hedef, double adim) {
        if (simdi != 0 && Math.signum(hedef) != Math.signum(simdi)) {
            return Math.abs(hedef) <= adim ? hedef : Math.signum(hedef) * adim;
        }
        if (Math.abs(hedef) <= Math.abs(simdi)) {
            return hedef;
        }
        double fark = hedef - simdi;
        return Math.abs(fark) <= adim ? hedef : simdi + Math.signum(fark) * adim;
    }
}