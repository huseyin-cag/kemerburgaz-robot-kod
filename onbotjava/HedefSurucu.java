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
    private final boolean otonom;

    public HedefSurucu() {
        this(false);
    }

    public HedefSurucu(boolean otonom) {
        this.otonom = otonom;
    }

    private double maxGuc() {
        return otonom ? 1.0 : PcKontrol.odoMaxHiz;
    }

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
    private boolean takiliBekliyor;
    private final ElapsedTime takilmaSayac = new ElapsedTime();
    private final ElapsedTime hareketSayac = new ElapsedTime();
    private final ElapsedTime varisSayac = new ElapsedTime();

    // ---------------- Eğri yol ve "yola bak" (2026-12-08) ----------------
    /**
     * Eğri yol: başlangıçtan hedefe ikinci derece Bezier eğrisi (kontrol noktası K). Eğri
     * EGRI_PARCA kısa düz parçaya bölünür; robot en yakın parçayı izler (geri gitmez).
     * null: düz çizgi (eski davranış).
     */
    private double[] egriX, egriY, egriS, egriK;
    private int egriIndeks;
    public static final int EGRI_PARCA = 40;
    /** Gidiş yönü ve "yola bak" açısı yolda bu kadar ileriden alınır (mm): virajı önceden döner. */
    public static final double ILERI_BAKIS_MM = 120;
    /** Viraj hız sınırı için yolda bu kadar ileriye bakılır (mm). */
    public static final double VIRAJ_BAKIS_MM = 350;
    /**
     * Virajda en fazla yanal ivme (mm/sn²): hız <= kök(ivme / eğrilik). Robot keskin virajda
     * savrulmasın / yoldan çıkmasın. Planlayıcıdaki VIRAJ_IVME ile aynı olmalı.
     */
    public static final double VIRAJ_IVME_MM_SN2 = 1500;
    /** Hedefe bu kadar kala eğri yerine hedefin son teğet çizgisine göre sürülür (mm). */
    private static final double EGRI_SON_MM = 150;
    /**
     * true: robot gidiş yönüne bakar (yolun teğeti, robotun önü ileri). Hedefe YOLA_BAK_SON_MM
     * kala açı yolun son yönünde sabitlenir (varışta titremesin).
     */
    private boolean yolaBak;
    private static final double YOLA_BAK_SON_MM = 60;
    /** Açı kontrolü (nişan, TeleOp ve otonomla ortak PID). */
    private final DonusPid donusPid = new DonusPid();
    private boolean zamanAsimi;
    public boolean zamanAsimi() { return zamanAsimi; }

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

    /**
     * noktayaGit / noktayaGitGevsek / noktadanGec'ten HEMEN SONRA çağrılır: yolun şeklini ayarlar.
     * @param egri    true: başlangıçtan hedefe (kx, ky) kontrol noktalı eğri; false: düz çizgi
     * @param yolaBak true: giderken robotun önü gidiş yönüne bakar (verilen açı yok sayılır)
     */
    public void yolSekli(boolean egri, double kx, double ky, boolean yolaBak) {
        this.yolaBak = yolaBak;
        if (egri) {
            int n = EGRI_PARCA;
            egriX = new double[n + 1];
            egriY = new double[n + 1];
            egriS = new double[n + 1];
            egriK = new double[n + 1];
            for (int i = 0; i <= n; i++) {
                double t = (double) i / n, u = 1 - t;
                egriX[i] = u * u * basX + 2 * u * t * kx + t * t * hedefX;
                egriY[i] = u * u * basY + 2 * u * t * ky + t * t * hedefY;
                if (i > 0) {
                    egriS[i] = egriS[i - 1] + Math.hypot(egriX[i] - egriX[i - 1], egriY[i] - egriY[i - 1]);
                }
            }
            // Eğrilik (1/mm): komşu parçalar arasındaki yön değişimi / ortalama parça boyu.
            for (int i = 1; i < n; i++) {
                double a1 = Math.atan2(egriY[i] - egriY[i - 1], egriX[i] - egriX[i - 1]);
                double a2 = Math.atan2(egriY[i + 1] - egriY[i], egriX[i + 1] - egriX[i]);
                double ds = (egriS[i + 1] - egriS[i - 1]) / 2;
                egriK[i] = ds > 1e-6 ? Math.abs(aciFarki(a2, a1)) / ds : 0;
            }
            egriIndeks = 0;
            if (egriS[n] < 1) {
                egriX = egriY = egriS = egriK = null;   // başlangıç = hedef: eğri yok
            } else {
                yolUzunluk = egriS[n];
                ad = ad + " (EGRI)";
            }
        }
        if (yolaBak) {
            double[] t = sonTeget();
            if (t != null) {
                hedefAci = Math.atan2(t[1], t[0]);
            }
            ad = ad + " (YOLA BAK)";
        }
    }

    /** Yolun hedefteki yönü (birim); yol yoksa (çok kısa) null. */
    private double[] sonTeget() {
        if (egriX != null) {
            return parcaYonu(egriX.length - 2);
        }
        if (yolUzunluk > 1) {
            return new double[]{yolX, yolY};
        }
        return null;
    }

    /** Eğrinin i. parçasının yönü (birim). */
    private double[] parcaYonu(int i) {
        double dx = egriX[i + 1] - egriX[i], dy = egriY[i + 1] - egriY[i];
        double l = Math.hypot(dx, dy);
        return l < 1e-9 ? new double[]{1, 0} : new double[]{dx / l, dy / l};
    }

    /** Yay uzunluğu s'nin düştüğü parça (bas'tan ileri arar). */
    private int parcaBul(double s, int bas) {
        int i = Math.max(0, bas);
        while (i < egriS.length - 2 && egriS[i + 1] < s) i++;
        return i;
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
        zamanAsimi = false;
        aktif = true;
        varisBekliyor = false;
        takiliBekliyor = false;
        konumTol = KONUM_TOLERANS_MM;
        aciTol = ACI_TOLERANS_DERECE;
        gevsek = false;
        gecis = false;
        egriX = egriY = egriS = egriK = null;
        egriIndeks = 0;
        yolaBak = false;
        donusPid.sifirla();
        hareketSayac.reset();
    }

    public void iptal(Sase s, String neden) {
        if (aktif) {
            bitir(s, neden);
            s.dur();
        }
    }

    /** Aktifken her döngüde çağır: şaseyi hedefe doğru sürer, varınca durur. */
    public void guncelle(Sase s, double dt) {
        guncelle(s, dt, Double.NaN);
    }

    // Son yaklaşmada dönüşü canlı nişan yönetir. Varış sadece konum ve hıza
    // bağlıdır. Atış için açı ve kamera onayını ayrıca RobotCekirdek verir.
    void guncelle(Sase s, double dt, double canliDonus) {
        boolean atis = Double.isFinite(canliDonus);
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
        if (egriX != null) {
            double[] u = egriKomutu(x, y, vx, vy, ex, ey);
            if (u == null) {
                gecisBitti(s);
                return;
            }
            ux = u[0];
            uy = u[1];
        } else if (yolUzunluk > 50) {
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
            double ucSinir = maxGuc() * 0.5;
            uc = Math.max(-ucSinir, Math.min(ucSinir, uc));
            // Toplam güç en yüksek gücü aşmasın; önce yanal düzeltmeye yer bırak.
            double uaSinir = Math.sqrt(Math.max(0, maxGuc() * maxGuc() - uc * uc));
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
            if (u > maxGuc()) {
                ux *= maxGuc() / u;
                uy *= maxGuc() / u;
            }
        }
        double ileri = ux * Math.cos(h) + uy * Math.sin(h);
        double sola = -ux * Math.sin(h) + uy * Math.cos(h);

        if (yolaBak && egriX == null && yolUzunluk > 1) {
            hedefAci = Math.atan2(yolY, yolX);   // düz yolda gidiş yönü sabit
        }
        double ehDerece = Math.toDegrees(aciFarki(hedefAci, h));
        double w = atis ? canliDonus : donusPid.hesapla(ehDerece, Math.toDegrees(vh), dt, aciTol, maxGuc());

        boolean yakin = atis ? mesafe <= (otonom ? konumTol : RobotCekirdek.ATIS_NOKTASI_YAKIN_MM)
                : mesafe <= konumTol && Math.abs(ehDerece) <= aciTol;
        boolean durmus = Math.hypot(vx, vy) < (atis ? NisanKontrol.HIZ_MM_SN : DURMUS_HIZ_MM_SN)
                && Math.abs(Math.toDegrees(vh)) < (atis ? NisanKontrol.DONUS_DERECE_SN : DURMUS_DONUS_DERECE_SN);
        boolean takili = gevsek && durmus && hareketSayac.seconds() > TAKILMA_SN
                && mesafe <= konumTol * TAKILMA_KAT
                && (atis || Math.abs(ehDerece) <= aciTol * TAKILMA_KAT);
        if (takili) {
            if (!takiliBekliyor) {
                takiliBekliyor = true;
                takilmaSayac.reset();
            } else if (takilmaSayac.seconds() > (atis ? 0.15 : TAKILMA_SN)) {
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
            } else if (varisSayac.seconds() > (atis ? 0.08 : otonom ? 0.05 : 0.20)) {
                bitir(s, "TAMAM");
                s.dur();
                return;
            }
        } else {
            varisBekliyor = false;
        }
        if (hareketSayac.seconds() > ZAMAN_ASIMI_SN) {
            zamanAsimi = true;
            bitir(s, "ZAMAN ASIMI (" + (int) ZAMAN_ASIMI_SN + " sn)");
            s.dur();
            return;
        }

        // Şase normalizasyonu ve tek teker rampasını uygular; rota profili burada kalır.
        s.surRobot(ileri, -sola, -w, PcKontrol.odoIvme);
    }

    /**
     * Eğri yolda bu döngünün saha çerçevesi komutu {ux, uy}; geçiş noktası geçildiyse null.
     * Düz çizgideki kontrolün aynısı, yalnız "çizgi" robotun en yakın olduğu eğri parçası:
     * boyuna = yolda kalan yay uzunluğu, yanal = eğriden sapma. Gidiş yönü ILERI_BAKIS_MM
     * ileriden alınır; virajda hız VIRAJ_IVME_MM_SN2'ye göre sınırlanır.
     */
    private double[] egriKomutu(double x, double y, double vx, double vy, double ex, double ey) {
        int n = egriX.length;
        // En yakın parça: son bulunandan ileri doğru (birkaç parça) aranır; robot geri gitmez.
        int en = egriIndeks;
        double enD = Double.MAX_VALUE, enT = 0;
        for (int i = egriIndeks; i < n - 1 && i <= egriIndeks + 8; i++) {
            double ax = egriX[i], ay = egriY[i];
            double sx = egriX[i + 1] - ax, sy = egriY[i + 1] - ay;
            double l2 = sx * sx + sy * sy;
            double t = l2 < 1e-9 ? 0 : Math.max(0, Math.min(1, ((x - ax) * sx + (y - ay) * sy) / l2));
            double d = Math.hypot(x - (ax + sx * t), y - (ay + sy * t));
            if (d < enD) {
                enD = d;
                en = i;
                enT = t;
            }
        }
        egriIndeks = en;
        double sSimdi = egriS[en] + enT * (egriS[en + 1] - egriS[en]);
        double kalanYol = egriS[n - 1] - sSimdi;

        double[] tC = parcaYonu(en);                                    // en yakın yerde yol yönü
        double[] tL = parcaYonu(parcaBul(sSimdi + ILERI_BAKIS_MM, en));  // biraz ileride yol yönü
        double boyuna, yanal, nx, ny, tx, ty;
        if (kalanYol < EGRI_SON_MM) {
            // Hedefe yakın: eğrinin son yönü boyunca düz çizgi gibi (hedefi geçerse geri gelir).
            double[] tS = parcaYonu(n - 2);
            tx = tS[0];
            ty = tS[1];
            nx = -ty;
            ny = tx;
            boyuna = ex * tx + ey * ty;
            yanal = ex * nx + ey * ny;
        } else {
            tx = tL[0];
            ty = tL[1];
            nx = -tC[1];
            ny = tC[0];
            double px = egriX[en] + enT * (egriX[en + 1] - egriX[en]);
            double py = egriY[en] + enT * (egriY[en + 1] - egriY[en]);
            boyuna = kalanYol;
            yanal = (px - x) * nx + (py - y) * ny;   // robottan yola, sola (+)
        }
        enBuyukSapma = Math.max(enBuyukSapma, Math.abs(yanal));
        if (gecis && (kalanYol <= gecisYaricap || boyuna <= 0)) {
            return null;
        }
        double vBoyuna = vx * tx + vy * ty;
        double vYanal = vx * nx + vy * ny;

        double kalan = gecis ? boyuna + sonrakiMm : boyuna;
        double ua = PcKontrol.odoKp * kalan - PcKontrol.odoKd * vBoyuna;
        if (Math.abs(boyuna) > konumTol && Math.abs(ua) < PcKontrol.odoKs) {
            ua = Math.signum(boyuna) * PcKontrol.odoKs;
        }
        ua = yavaslamaSiniri(ua, kalan, konumTol);
        // Viraj: ilerideki en keskin yere göre hız sınırı.
        double egrilik = 0;
        for (int i = Math.max(1, en); i < n - 1 && egriS[i] <= sSimdi + VIRAJ_BAKIS_MM; i++) {
            egrilik = Math.max(egrilik, egriK[i]);
        }
        if (egrilik > 1e-6) {
            double gucSiniri = Math.max(PcKontrol.odoKs,
                    Math.sqrt((otonom ? 1800 : VIRAJ_IVME_MM_SN2) / egrilik) / GUC_BASINA_HIZ_MM_SN);
            if (Math.abs(ua) > gucSiniri) {
                ua = Math.signum(ua) * gucSiniri;
            }
        }
        double uc = PcKontrol.odoYanKp * yanal - PcKontrol.odoKd * vYanal;
        double ucSinir = maxGuc() * 0.5;
        uc = Math.max(-ucSinir, Math.min(ucSinir, uc));
        double uaSinir = Math.sqrt(Math.max(0, maxGuc() * maxGuc() - uc * uc));
        ua = Math.max(-uaSinir, Math.min(uaSinir, ua));

        if (yolaBak) {
            // Robotun önü gidiş yönüne; hedefe çok yakınken yolun son yönünde sabit.
            double[] yon = kalanYol > YOLA_BAK_SON_MM ? tL : parcaYonu(n - 2);
            hedefAci = Math.atan2(yon[1], yon[0]);
        }
        return new double[]{ua * tx + uc * nx, ua * ty + uc * ny};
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
    double yavaslamaSiniri(double u, double kalanMm, double tolMm) {
        double fren = PcKontrol.odoFren;   // Oto Ayar - Şase, MESAFE araması her iki sürüşte geçerli.
        if (fren <= 0) {
            return u;
        }
        double kalan = Math.max(0, Math.abs(kalanMm) - tolMm * 0.5);
        double hizSiniri = Math.sqrt(2 * fren * kalan);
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

}
