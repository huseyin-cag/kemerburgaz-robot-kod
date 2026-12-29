package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * TeleOp'ların ortak beyni: şase sürüşü, shooter/feeder/intake ve sayfadan gelen otonom
 * (Git/Dön) komutları. PC TeleOp (klavye) ve Gamepad TeleOp aynı çekirdeği kullanır;
 * sadece girdiyi farklı yerden okurlar.
 */
public class RobotCekirdek {

    /** Her döngüde OpMode'un doldurduğu girdiler. */
    public static class Girdi {
        /** -1..1, hız çarpanı uygulanmış. yan: sağa (+), donus: saat yönünde (+). */
        public double ileri, yan, donus;
        public boolean shooter, ates, ters;
        /** Feeder'ı elle çalıştır (basılı tutulduğu sürece; shooter hızına bakmaz). */
        public boolean feederManuel;
        /** Bu döngüde bir kez basıldı mı (aç/kapa tuşları). */
        public boolean intakeDegistir, sahaDegistir, aciSifirla;
        /** Onaylanan Limelight saha pozu (X mm, Y mm, açı derece). */
        public double[] kameraKonumu;
        double[] llPoz;  // Yeni çok etiketli kamera karesi.
        public boolean llHazir;
        public double llHata = Double.NaN;
        /** Flower mek aç / kapa (bir kez basıldı). */
        public boolean flowerDegistir;
        /** Shooter RPM değişimi (port 1). */
        public double rpmDegisim, rpm1Degisim;
        /** Flower servosunu kaydır: işaret yönü verir (+ / -), bir basışta FlowerMek.KAYDIRMA_DERECE. */
        public double flowerKaydir;
        /** false ise robot durur (sayfa bağlantısı koptu vb.). */
        public boolean baglanti = true;
        /** Sayfanın odometri panelindeki Git/Dön komutları işlensin mi. */
        public boolean sayfaKomutlari = true;
    }

    // ---------- Sigorta koruması (yalnız TeleOp) ----------
    /**
     * Toplam akımın (Control Hub + Expansion Hub, AkimKaydi ölçer) SIGORTA_SUZGEC_SN'lik
     * ortalaması bunu geçerse sürüş gücü kısılır. Kısa kalkışlar (0.3-0.5 sn) ortalamayı
     * buraya çıkaramaz; yalnız saniyelerce süren sert sürüşte devreye girer.
     */
    private static final double SIGORTA_KORUMA_A = 17.0;
    private static final double SIGORTA_SUZGEC_SN = 2.0;
    /** Ortalama sınırı her 1 A aşınca sürüş gücü bu kadar kısılır. */
    private static final double SIGORTA_KAZANC = 0.08;
    /** Koruma sürüşü bundan fazla kısmaz. */
    private static final double EN_AZ_SURUS_ORANI = 0.5;
    private double ortalamaAkim = 0;

    public final Sase sase;
    /** Expansion Hub bulunamazsa null kalır; şase yine de sürülür. */
    public final Atici atici;
    public final HedefSurucu oto = new HedefSurucu();
    /** Servo konfigürasyonda yoksa da oluşur; komutlar sessizce atlanır. */
    public final FlowerMek flower;
    /**
     * TeleOp her zaman "flower kapalı" bilgisiyle başlar. OpMode durunca servo serbest kalır,
     * yani önceki OpMode'un "açık" bilgisi artık doğru değil; ayrıca intake'i kendiliğinden
     * açıyordu. Flower'ı açmak için B / Daire.
     */
    private boolean flowerAcik = false;
    private final String aticiHatasi;

    private boolean sahaMerkezli = true;
    /**
     * TAM MANUEL mod (Back / Share): robot merkezli sürüş, 1. shooter sabit Atici.MANUEL_RPM,
     * ateşte otomatik nişan ve atış noktasına gitme YOK. Her TeleOp normal modda başlar.
     */
    private boolean manuelMod = false;
    private static final double BEKLEME_TUTMA_MAX_GUC = 0.35;
    private final DonusPid beklemePid = new DonusPid();
    private boolean beklemeKilidiHazir, beklemeKilidiAktif;
    private double beklemeX, beklemeY, beklemeAci;
    private String mesaj = "";
    private long mesajZamani = 0;

    public RobotCekirdek(HardwareMap hw) {
        sase = new Sase(hw);
        Atici a = null;
        String hata = "";
        try {
            a = new Atici(hw);
        } catch (Exception e) {
            hata = e.getMessage();
        }
        atici = a;
        aticiHatasi = hata;
        flower = new FlowerMek(hw);
        // INIT'ten itibaren servo KAPALI açıda (kolun takıldığı 0 noktası) sinyalle tutulur:
        // sinyalsiz servo güçsüz kalıyor, kol yerçekimiyle serbest dönüyordu.
        flower.kapat();
        AtisNoktaTesti.oturumBasladi();
    }

    /**
     * Flower servosunu KAPALI konuma komut verip tutar. TeleOp START'ında çağrılır: INIT'te servo
     * hiç komut almadığı için güçsüz kalıyor ve mek yerçekimiyle açılıyordu.
     */
    public void flowerKapaliTut() {
        flowerAcik = false;
        flower.ayarla(false);
    }

    public void sahaMerkezliYap(boolean saha) {
        sahaMerkezli = saha;
        manuelMod = false;
    }

    public boolean manuelMod() {
        return manuelMod;
    }

    private double surucuYonu = 0;

    /**
     * @param surucuYonuDerece sürücünün sahaya baktığı yön; saha merkezli sürüşte "ileri" bu
     *                         yöndür ve "açıyı sıfırla" robotun açısını bu değere ayarlar.
     */
    public void surucuYonuAyarla(double surucuYonuDerece) {
        surucuYonu = surucuYonuDerece;
    }

    // ---------------- Atışta hedefe dönme (nişan) ----------------
    /**
     * Shooter'ın robotun hangi yönüne attığı (derece): 0 = robotun önü, 180 = arkası.
     * Robot hedefe bu yönü çevirir.
     */
    public static final double ATIS_YONU_DERECE = 0;
    /** Hedefleme Optimizasyon testinin sabit eşiği. */
    public static final double NISAN_DURMUS_DERECE_SN = 30;

    private boolean hedefVar = false;
    /** İttifakın hive merkezi; nişan robotun yarımındaki hücrenin ağzına alınır. */
    private double hedefX, hedefY;
    private boolean ustYari = false;
    /** Ağızda en güvenli nişan noktası (robot kıpırdamadıkça sabit; dönerken titremez). */
    private final HucreNisan hucreNisan = new HucreNisan();

    /**
     * Robotun bulunduğu yarımdaki hücre girişi {x, y}: RPM MESAFESİ buna göre (RPM tablosu,
     * 1145 mm referansı). Robotun döndüğü yön bu değil, nisanNoktasi().
     */
    private double[] hedefGirisi() {
        ustYari = Saha.ustYarida(sase.getY(), ustYari);
        return Saha.hucreGirisi(hedefX, hedefY, ustYari);
    }

    /** Robotun yarımındaki hücrenin ağzında, bu konumdan topun en rahat gireceği nokta. */
    private HucreNisan.Nokta nisanNoktasi() {
        ustYari = Saha.ustYarida(sase.getY(), ustYari);
        return hucreNisan.nokta(sase.getX(), sase.getY(), hedefX, hedefY, ustYari);
    }
    private boolean nisanAktif, nisanHazir;
    /** Atış kilidi: ateş basılı + nişan aktif + sürücü sol çubuğa dokunmuyor. */
    private boolean kilitAktif = false;
    private double kilitX, kilitY, kilitKayma;
    private boolean atisBolgesinde = true;
    private double nisanHedefAci, nisanHatasi;
    /** Nişan dönüşü (otonom Git/Dön ve atış noktasına gidişle aynı ayarlı PID). */
    final NisanKontrol nisan = new NisanKontrol();

    // ---------------- Ateşte atış noktasına gitme ----------------
    /**
     * true: ateş tuşuna basınca robot, bulunduğu yarıdaki hücrenin ölçülen atış bölgesinde
     * kendisine en yakın noktaya gider (Saha.bolgedekiAtisNoktasi; zaten bölgedeyse gitmez),
     * sonra nişan alıp atar. (2026-12-06: kısa süre tek noktaya gidiyordu, alana geri dönüldü.)
     * Tuş bırakılırsa ya da çubuğa dokunulursa gitme iptal olur (çubukla iptal edilirse
     * robot bulunduğu yerden nişan alır).
     */
    public static final boolean ATISA_GIT = true;
    /** Konum ve pencere uygunsa bu mesafede yerinde nişan alınır. */
    static final double ATIS_NOKTASI_YAKIN_MM = 40;
    static final double CANLI_NISAN_MM = 350;
    /**
     * Atış noktasına gidişin hata payı (mm, derece). Otonomdaki 10 mm / 1 derece yerine: varınca
     * açıyı zaten nişan düzeltiyor, 25 mm konum farkı atış mesafesinde ~%2 (RPM toleransı içinde).
     * Robot durup bunun 2 katı içinde kalırsa da varmış sayılır (HedefSurucu.noktayaGitGevsek).
     */
    private static final double ATIS_NOKTASI_TOLERANS_MM = 25;
    static final double ATIS_NOKTASI_TOLERANS_DERECE = 3;
    /**
     * Atış noktası testinde (sayfadan tıklanan nokta) varış hata payı. Tabloya robotun varınca
     * ölçülen gerçek uzaklığı yazıldığı için tam isabet gerekmez; açıyı ateşte nişan düzeltir.
     */
    private static final double TEST_NOKTASI_TOLERANS_MM = 25;
    private static final double TEST_NOKTASI_TOLERANS_DERECE = 2;
    private boolean oncekiAtes = false;
    private boolean atisaGidiyor = false;
    private boolean icNoktaDenendi, nisanIptal;

    boolean atisaYaklasiyor() {
        return atisaGidiyor && oto.aktif();
    }

    /** Robotun bulunduğu yarıdaki atış noktası {x, y, aci}. */
    private double[] atisNoktasi() {
        ustYari = Saha.ustYarida(sase.getY(), ustYari);
        return Saha.bolgedekiAtisNoktasi(sase.getX(), sase.getY(), hedefX, hedefY, ustYari, flowerAcik);
    }

    /** Ateşte gidilen son nokta (ekranda gösterilir). */
    private double[] atisHedefi = {0, 0, 0};

    /** Atış tuşunda dönülecek nokta (mm). Ayarlanmazsa nişan alınmaz. */
    public void atisHedefiAyarla(double xMm, double yMm) {
        hedefX = xMm;
        hedefY = yMm;
        hedefVar = true;
    }

    public void dongu(double dt, Girdi g) {
        sase.guncelle();

        if (g.aciSifirla) {
            // Robot sürücüden uzağa bakarken basılır: açı = sürücü yönü.
            sase.aciYaz(surucuYonu);
            mesajYaz(String.format("Aci %.0f derece yapildi (robotun baktigi yon artik ileri)", surucuYonu));
        }
        if (g.sahaDegistir) {
            // Back / Share: TAM MANUEL mod <-> normal (saha merkezli, otomatik nişan / gitme)
            manuelMod = !manuelMod;
            sahaMerkezli = !manuelMod;
            if (manuelMod) {
                oto.iptal(sase, "IPTAL: manuel moda gecildi");
                atisaGidiyor = false;
            }
            mesajYaz(manuelMod
                    ? String.format("TAM MANUEL: robot merkezli, sabit %.0f RPM, otomatik nisan / gitme YOK (Back/Share: geri don)", Atici.MANUEL_RPM)
                    : "NORMAL: saha merkezli, otomatik nisan + atis noktasina gitme ACIK");
        }
        if (g.rpm1Degisim != 0) {
            if (AtisNoktaTesti.testModu) {
                AtisNoktaTesti.testRpmDegistir(g.rpm1Degisim);   // maç RPM'ine dokunma
            } else {
                PcKontrol.hedefRpm1Degistir(g.rpm1Degisim);
            }
        }
        if (g.flowerKaydir != 0) {
            // D-pad sol / sağ: flower servosunu kaydırır (FlowerMek.kaydir)
            double fark = Math.signum(g.flowerKaydir) * FlowerMek.KAYDIRMA_DERECE;
            flower.kaydir(fark);
            mesajYaz(flower.var()
                    ? String.format("Flower aci %+.0f: acik %.0f, kapali %.0f derece (kaydedildi)",
                            fark, PcKontrol.flowerAcik, PcKontrol.flowerKapali)
                    : "Flower mek servosu yok");
        }
        if (g.rpmDegisim != 0) {
            if (AtisNoktaTesti.testModu) {
                AtisNoktaTesti.testRpmDegistir(g.rpmDegisim);
            } else {
                PcKontrol.hedefRpmDegistir(g.rpmDegisim);
            }
        }
        if (g.intakeDegistir && atici != null) {
            atici.intakeAcKapa();
        }
        if (g.flowerDegistir) {
            flowerAcik = !flowerAcik;
            flower.ayarla(flowerAcik);
            mesajYaz(flower.var() ? "Flower mek " + (flowerAcik ? "ACILDI" : "KAPANDI")
                    : "Flower mek servosu yok (konfigurasyonda 'flowerMek' var mi?)");
        }

        // ---------- Sayfadan otonom komutları ----------
        if (g.sayfaKomutlari) {
            String k = PcKontrol.odoKomutAl();
            if (k != null) {
                if (k.equals("git")) {
                    oto.git(sase, PcKontrol.odoMesafeCm, PcKontrol.odoYon);
                } else if (k.equals("don")) {
                    oto.don(sase, PcKontrol.odoAciDerece);
                } else if (k.equals("dur")) {
                    oto.iptal(sase, "IPTAL: Dur'a basildi");
                    beklemeKilidiniBirak();
                } else if (k.equals("sifirla")) {
                    oto.iptal(sase, "IPTAL: konum sifirlandi");
                    beklemeKilidiniBirak();
                    sase.konumYaz(0, 0, 0);
                    mesajYaz("Konum sifirlandi (0, 0, 0)");
                }
            }
        }

        // ---------- Atış noktası testi (PC sayfasındaki saha kartı) ----------
        // Sürücü çubuğa dokununca gidiş iptal olur (aşağıda, diğer otonom hareketler gibi).
        double[] testHedefi = AtisNoktaTesti.gitIstegiAl();
        if (testHedefi != null) {
            testNoktasinaGit(testHedefi[0], testHedefi[1]);
        }
        boolean sayfaDur = AtisNoktaTesti.durIstegiAl();
        if (sayfaDur) {
            oto.iptal(sase, "IPTAL: sayfadan durduruldu");
            beklemeKilidiniBirak();
        }

        if (g.kameraKonumu != null) {
            oto.iptal(sase, "IPTAL: Limelight konumu guncellendi");
            atisaGidiyor = false;
            sase.konumYaz(g.kameraKonumu[0], g.kameraKonumu[1], g.kameraKonumu[2]);
        }

        boolean surucuGirdisi = g.ileri != 0 || g.yan != 0 || g.donus != 0;

        // ---------- Ateşe basınca atış noktasına git ----------
        boolean atesBasildi = g.ates && !oncekiAtes;
        oncekiAtes = g.ates;
        if (atesBasildi) {
            icNoktaDenendi = false;
            nisanIptal = false;
        }
        // Sürücü veya sayfa iptalinden sonra aynı tetik basışında yeniden rota başlatma.
        if (g.ates && (surucuGirdisi || sayfaDur || g.ters || !g.baglanti || manuelMod
                || g.kameraKonumu != null || !sase.pinpointHazir() || AtisNoktaTesti.testModu)) {
            icNoktaDenendi = true;
        }
        if (atisaGidiyor) {
            if (!g.ates || g.ters || !sase.pinpointHazir() || manuelMod) {
                oto.iptal(sase, "IPTAL: ates veya konum devre disi");
            }
            if (!oto.aktif()) {
                atisaGidiyor = false;
            }
        }

        // İtilince geçerli kilit noktasına geri dön. Kilit noktasında açıklık
        // bulunamazsa tetik başına bir kez daha içte bir noktaya git.
        if (ATISA_GIT && g.ates && !icNoktaDenendi && !oto.aktif() && hedefVar && atici != null) {
            double rx = sase.getX(), ry = sase.getY();
            boolean kilitte = !kilitAktif || Math.hypot(kilitX - rx, kilitY - ry) < 25;
            double[] n = null;
            if (kilitte && (!nisanNoktasi().aralikVar() || nisan.yenidenDene()
                    || (!atesBasildi && !Saha.yerindenAtis(rx, ry, hedefX, hedefY, ustYari, flowerAcik, nisanNoktasi())))) {
                n = Saha.icAtisNoktasi(rx, ry, hedefX, hedefY, ustYari, flowerAcik, nisan.yenidenDene());
                // Uzak başlangıçta önce normal bölgeye git, varışta bir kez daha kontrol et.
                icNoktaDenendi = n != null || !atesBasildi;
            }
            if (atesBasildi && n == null) {
                HucreNisan.Nokta hn = nisanNoktasi();
                if (Saha.yerindenAtis(rx, ry, hedefX, hedefY, ustYari, flowerAcik, hn)) {
                    mesajYaz("Atis bolgesinde: yerinden nisan alip atiyor");
                } else {
                    n = atisNoktasi();
                    if (Math.hypot(n[0] - rx, n[1] - ry) <= ATIS_NOKTASI_YAKIN_MM) {
                        double[] ic = Saha.icAtisNoktasi(rx, ry, hedefX, hedefY, ustYari, flowerAcik);
                        if (ic != null) n = ic;
                    }
                }
            }
            if (n != null) {
                nisan.yeniBakis();
                atisHedefi = n;
                oto.noktayaGitGevsek(sase, n[0], n[1], n[2],
                        ATIS_NOKTASI_TOLERANS_MM, ATIS_NOKTASI_TOLERANS_DERECE);
                atisaGidiyor = true;
                mesajYaz(String.format("Atis bolgesine gidiliyor (%s): X %.0f  Y %.0f",
                        ustYari ? "UST" : "ALT", n[0], n[1]));
            }
        }

        // Yeni bakıştan sonra da doğrulanamıyorsa otomatik denemeyi sonlandır.
        // Robotu kilitli bırakma, sürücü kontrolü ve yeni LT denemesi mümkün olsun.
        if (g.ates && !nisanIptal && icNoktaDenendi && !oto.aktif() && nisan.yenidenDene()) {
            nisanIptal = true;
            mesajYaz("ODO/LL uyusmadi. Otomatik atis iptal, LT birakip tekrar dene.");
        }
        // ---------- Nişan: ateşte robot hedefe döner ----------
        boolean yaklasma = atisaYaklasiyor()
                && Math.hypot(atisHedefi[0] - sase.getX(), atisHedefi[1] - sase.getY()) <= CANLI_NISAN_MM;
        nisanAktif = !nisanIptal && !manuelMod && g.ates && !g.ters && g.baglanti && hedefVar && atici != null
                && sase.pinpointHazir() && (!oto.aktif() || yaklasma);
        double nisanDonus = 0;
        boolean pencereVar = false;
        if (!nisanAktif) nisan.sifirla();
        if (nisanAktif) {
            double h = sase.aciRad();
            HucreNisan.Nokta hn = nisanNoktasi();
            pencereVar = hn.aralikVar();
            nisanHedefAci = Math.atan2(hn.y - sase.getY(), hn.x - sase.getX())
                    + Math.toRadians(ATIS_YONU_DERECE);
            double odoHata = Math.IEEEremainder(Math.toDegrees(nisanHedefAci - h), 360);
            double vh = sase.pinpoint.getHeadingVelocity(
                    org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit.DEGREES);
            double vx = sase.pinpoint.getVelX(DistanceUnit.MM), vy = sase.pinpoint.getVelY(DistanceUnit.MM);
            boolean tutuyor = kilitAktif && !oto.aktif() && !surucuGirdisi && PcKontrol.kilitMaxGuc > 0
                    && !AtisNoktaTesti.testModu;
            nisanDonus = -nisan.izle(hn, odoHata, g, sase.getX(), sase.getY(), h,
                    nisanHedefAci, vx, vy, tutuyor, vh, dt, PcKontrol.odoMaxHiz);
            if (nisan.hareketli) nisan.cikisBolgesi(sase.getX(), sase.getY(), vx, vy, hedefX, hedefY, ustYari);
            nisanHatasi = nisan.hata;
            nisanHazir = !oto.aktif() && nisan.hazir;
        } else if (g.ates && oto.aktif()) {
            // Atış noktasına (ya da sayfadan bir hedefe) giderken feeder başlamasın.
            nisanHazir = false;
        } else {
            // Tam manuel modda sürücü nişan alır. Otomatik atış geçerli poz ister.
            nisanHazir = manuelMod || !g.ates;
        }
        if (oto.aktif() || !g.baglanti) kilitAktif = false;

        // ---------- Sigorta koruması ----------
        // Bütün sürüş komutları (elle, nişan, atış noktasına gitme, aktif fren) Sase'de bu
        // oranla çarpılır. Akım ölçülemiyorsa (AkimKaydi kapalı) ortalama 0 kalır, kısma olmaz.
        double akim = sase.akim.sonToplamAkim();
        if (!Double.isNaN(akim)) {
            ortalamaAkim += (akim - ortalamaAkim) * Math.min(1.0, dt / SIGORTA_SUZGEC_SN);
        }
        sase.surusOrani = Math.max(EN_AZ_SURUS_ORANI,
                Math.min(1.0, 1.0 - (ortalamaAkim - SIGORTA_KORUMA_A) * SIGORTA_KAZANC));

        // ---------- Şase ----------
        if (!g.baglanti || oto.aktif() || nisanAktif || manuelMod || !sase.pinpointHazir()
                || g.aciSifirla || g.kameraKonumu != null || g.sahaDegistir) {
            beklemeKilidiniBirak();
        }
        if (!g.baglanti) {
            oto.iptal(sase, "IPTAL: baglanti koptu");
            sase.dur();
        } else if (oto.aktif()) {
            if (surucuGirdisi) {
                oto.iptal(sase, "IPTAL: surucu mudahale etti");
            } else {
                // Geçerli pencere yoksa gevşek varışla erken durma, planlanan noktaya yaklaş.
                boolean canli = yaklasma && pencereVar;
                oto.guncelle(sase, dt, canli ? -nisanDonus : Double.NaN);
            }
        } else {
            // ATIŞ KİLİDİ: ateş basılı ve nişan alınırken sürücü sol çubuğa dokunmuyorsa robot
            // kilitlendiği noktada sert tutulur (itmeye direnir, kaydıysa geri gelir).
            boolean kilitIste = nisanAktif && PcKontrol.kilitMaxGuc > 0 && g.ileri == 0 && g.yan == 0;
            if (kilitIste && !kilitAktif) {
                kilitX = sase.getX();
                kilitY = sase.getY();
            }
            kilitAktif = kilitIste;
            if (kilitAktif) {
                kilitKayma = Math.hypot(kilitX - sase.getX(), kilitY - sase.getY());
                sase.konumuTut(kilitX, kilitY, nisanDonus);
            } else if (!surucuGirdisi && !nisanAktif) {
                kilitKayma = 0;
                beklemeKonumunuTut(dt);
            } else {
                if (surucuGirdisi && !manuelMod && !nisanAktif && sase.pinpointHazir()) {
                    beklemeKilidiHazir = true;
                    beklemeKilidiAktif = false;
                }
                kilitKayma = 0;
                double donus = nisanAktif ? nisanDonus : g.donus;
                double artisSiniri = teleOpArtisSiniri(g.ileri, g.yan, nisanAktif ? 0 : g.donus);
                if (sahaMerkezli && sase.pinpointHazir()) {
                    sase.surSaha(g.ileri, g.yan, donus, Math.toRadians(surucuYonu), artisSiniri, !nisanAktif);
                } else {
                    sase.surRobot(g.ileri, g.yan, donus, artisSiniri, !nisanAktif);
                }
            }
        }

        // ---------- Mekanizmalar ----------
        double mesafe = Double.NaN;
        HucreNisan.Nokta canliNisan = null;
        if (hedefVar && sase.pinpointHazir()) {
            double[] giris = hedefGirisi();
            mesafe = Math.hypot(giris[0] - sase.getX(), giris[1] - sase.getY());
            canliNisan = nisanNoktasi();
        }
        AtisNoktaTesti.nisanYayinla(canliNisan);
        if (atici != null) {
            atici.canliMesafeAyarla(mesafe);
            atici.manuelAyarla(manuelMod);
            atici.flowerAcik(flowerAcik);
            // İtilirken: robot ölçülen atış bölgesinde kaldıkça ve nişan tuttukça atış sürer
            // (RPM canlı mesafeye göre); bölgeden çıktıysa ya da nişan bozulduysa feeder bekler.
            atisBolgesinde = !hedefVar || !sase.pinpointHazir()
                    || Saha.atisBolgesinde(sase.getX(), sase.getY(), hedefX, hedefY, ustYari);
            boolean macBolgesiDisinda = !AtisNoktaTesti.testModu && (!atisBolgesinde
                    || (nisanHazir && nisanAktif && !Saha.yerindenAtis(sase.getX(), sase.getY(),
                            hedefX, hedefY, ustYari, flowerAcik, canliNisan)));
            atici.hareketliAtis = nisanAktif && nisan.hareketli;
            atici.beslemeBeklet = !manuelMod && g.ates && macBolgesiDisinda;
            atici.guncelle(dt, g.shooter, g.ates, g.ters, g.baglanti, nisanHazir, g.feederManuel);
        }
        // Otonom satırı String.format'lı: her döngü değil, 100 ms'de bir yenilenir.
        long simdiMs = System.currentTimeMillis();
        if (simdiMs - otoSatiriMs >= 100 || oto.aktif() != otoSatiriAktif) {
            otoSatiriMs = simdiMs;
            otoSatiriAktif = oto.aktif();
            otoSatiri = oto.aktif() ? oto.durumSatiri(sase) : oto.sonuc();
        }
        AtisNoktaTesti.yayinla(sase.getX(), sase.getY(), sase.aciDerece(), sase.pinpointHazir(), hedefVar,
                hedefX < 0, mesafe, oto.aktif(), otoSatiri,
                atici == null ? Double.NaN : atici.rpm1(), atici == null ? Double.NaN : atici.hedef1());
    }

    private String otoSatiri = "";
    private long otoSatiriMs = 0;
    private boolean otoSatiriAktif = false;

    /** Sayfada tıklanan test noktasına git: hücre girişine dönük, yol hive'dan geçmiyorsa. */
    private void beklemeKonumunuTut(double dt) {
        if (!beklemeKilidiAktif) {
            // Çubuklar ortalanınca hemen frenle. Başlangıç hedefini fren bitince al.
            sase.surRobot(0, 0, 0);
            if (beklemeKilidiHazir && sase.pasifFrende()) {
                beklemeX = sase.getX();
                beklemeY = sase.getY();
                beklemeAci = sase.aciDerece();
                beklemePid.sifirla();
                beklemeKilidiAktif = true;
            }
            return;
        }
        double hata = Math.IEEEremainder(beklemeAci - sase.aciDerece(), 360);
        double hiz = sase.pinpoint.getHeadingVelocity(
                org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit.DEGREES);
        double donusDuzeltme = beklemePid.hesapla(hata, hiz, dt, 1.0, BEKLEME_TUTMA_MAX_GUC);
        sase.beklemeKonumunuTut(beklemeX, beklemeY, -donusDuzeltme, BEKLEME_TUTMA_MAX_GUC);
    }

    private void beklemeKilidiniBirak() {
        beklemeKilidiHazir = false;
        beklemeKilidiAktif = false;
    }

    private void testNoktasinaGit(double x, double y) {
        if (!hedefVar) {
            AtisNoktaTesti.mesajYaz("Gidilemez: hedef (hive) yok; Red ya da Blue TeleOp'u calistir");
            return;
        }
        if (!sase.pinpointHazir()) {
            AtisNoktaTesti.mesajYaz("Gidilemez: Pinpoint hazir degil");
            return;
        }
        String engel = AtisNoktaTesti.engel(sase.getX(), sase.getY(), x, y);
        if (engel != null) {
            AtisNoktaTesti.mesajYaz("Gidilemez: " + engel);
            return;
        }
        double[] giris = Saha.hucreGirisi(hedefX, hedefY, y >= 0);   // RPM mesafesi
        HucreNisan.Nokta hn = HucreNisan.hesapla(x, y, hedefX, hedefY, y >= 0);
        double aci = Math.toDegrees(Math.atan2(hn.y - y, hn.x - x)) + ATIS_YONU_DERECE;
        atisaGidiyor = false;
        oto.noktayaGitGevsek(sase, x, y, aci, TEST_NOKTASI_TOLERANS_MM, TEST_NOKTASI_TOLERANS_DERECE);
        AtisNoktaTesti.testeBasla(x, y, Math.hypot(giris[0] - x, giris[1] - y));
        mesajYaz(String.format("Test noktasina gidiliyor: X %.0f  Y %.0f", x, y));
    }

    public String durumMetni(String baslik) {
        boolean saha = sahaMerkezli && sase.pinpointHazir();
        StringBuilder sb = new StringBuilder();
        sb.append(baslik).append('\n');
        sb.append(manuelMod
                ? String.format("Surus    : *** TAM MANUEL *** ROBOT merkezli, sabit %.0f RPM, otomatik nisan / gitme YOK (Back/Share: normale don)\n",
                        Atici.MANUEL_RPM)
                : String.format("Surus    : %s merkezli%s\n", saha ? "SAHA" : "ROBOT",
                        sahaMerkezli && !saha ? " (Pinpoint hazir degil)" : ""));
        sb.append(String.format("Konum    : X %.0f mm   Y %.0f mm   Aci %.1f derece   (Pinpoint %s)\n",
                sase.getX(), sase.getY(), sase.aciDerece(), sase.pinpoint.getDeviceStatus()));
        sb.append(oto.durumSatiri(sase)).append('\n');
        if (hedefVar) {
            double[] giris = hedefGirisi();
            String hucre = ustYari ? "UST hucre" : "ALT hucre";
            if (atisaGidiyor) {
                double[] n = atisHedefi;
                sb.append(String.format("Nisan    : %s ATIS BOLGESINE GIDIYOR (%.0f, %.0f)  -> tusu birak / cubuga dokun: iptal\n",
                        ustYari ? "UST" : "ALT", n[0], n[1]));
            } else if (nisanAktif) {
                HucreNisan.Nokta hn = nisanNoktasi();
                sb.append(String.format("Nisan    : %s agzi (%.0f, %.0f) yonu %.1f derece, hata %+.1f  -> %s\n",
                        hucre, hn.x, hn.y, Math.toDegrees(nisanHedefAci), nisanHatasi,
                        nisan.durum));
                sb.append(String.format("           Aci araligi [%+.2f, %+.2f] derece\n", nisan.min, nisan.max));
                sb.append("           ").append(HucreNisan.ozet(hn)).append('\n');
                sb.append(kilitAktif
                        ? String.format("Kilit    : AKTIF (%.0f, %.0f), itilme %.0f mm, %s%s\n", kilitX, kilitY, kilitKayma,
                                AtisNoktaTesti.testModu ? "TEST MODU" : atisBolgesinde ? "BOLGEDE" : "BOLGE DISINDA",
                                atici != null && atici.beslemeBeklet ? "  -> FEEDER BEKLIYOR" : "")
                        : "Kilit    : yok (sol cubuga dokunuluyor ya da kilit kapali)\n");
            } else {
                double uzaklik = Math.hypot(giris[0] - sase.getX(), giris[1] - sase.getY());
                if (sase.pinpointHazir()) {
                    HucreNisan.Nokta hn = nisanNoktasi();
                    sb.append(String.format("Nisan    : %s agzi (%.0f, %.0f), RPM mesafesi %.0f mm\n",
                            hucre, hn.x, hn.y, uzaklik));
                    sb.append("           ").append(HucreNisan.ozet(hn)).append('\n');
                } else {
                    sb.append(String.format("Nisan    : %s, uzaklik %.0f mm  (Pinpoint hazir degil: otomatik besleme bekler)\n",
                            hucre, uzaklik));
                }
            }
        }
        sb.append('\n');
        if (atici != null) {
            sb.append(atici.durumMetni());
        } else {
            sb.append("SHOOTER / INTAKE / FEEDER YOK: ").append(aticiHatasi)
                    .append("\nExpansion Hub bagli ve acik mi, konfigurasyon kurulu mu kontrol et.\n");
        }
        sb.append(flower.durumMetni()).append('\n');
        sb.append(String.format("Sigorta  : %.0f sn ortalama akim %.1f A (koruma %.0f A ustunde)  ->  surus %s\n",
                SIGORTA_SUZGEC_SN, ortalamaAkim, SIGORTA_KORUMA_A,
                sase.surusOrani < 0.999 ? String.format("%%%.0f'a KISILDI", sase.surusOrani * 100) : "tam guc"));
        if (beklemeKilidiAktif) {
            sb.append("Konum tutma: ACIK\n");
        }
        sb.append(sase.akim.durumSatiri()).append('\n');
        sb.append(AtisNoktaTesti.durumSatiri()).append('\n');
        sb.append('\n').append(oto.sonuc());
        if (mesaj.length() > 0 && System.currentTimeMillis() - mesajZamani < 4000) {
            sb.append("\n>> ").append(mesaj);
        }
        return sb.toString();
    }

    public void dur() {
        sase.dur();
        if (atici != null) {
            atici.dur();
        }
    }

    private void mesajYaz(String m) {
        mesaj = m;
        mesajZamani = System.currentTimeMillis();
    }

    /** Tek rampanın hızını öteleme ve sürücü dönüş komutunun ağırlığına göre seçer. */
    static double teleOpArtisSiniri(double ileri, double yan, double donus) {
        double otelenme = Math.hypot(ileri, yan);
        double donusBuyuklugu = Math.abs(donus);
        double donusPayi = donusBuyuklugu == 0 ? 0 : donusBuyuklugu / (otelenme + donusBuyuklugu);
        return PcKontrol.teleIvme + donusPayi * (PcKontrol.teleDonusIvme - PcKontrol.teleIvme);
    }
}
