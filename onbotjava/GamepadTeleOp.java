package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Red / Blue TeleOp'larin ortak temeli (tek gamepad). SAHA MERKEZLI baslar ("ileri" = surucuden
 * uzaga); START aninda konum ittifakin baslangic noktasina (son 3 dk icinde otonom calistiysa
 * otonomun bittigi yere) yazilir ve tuttugu dogrulanir. Kullanilan siniflar:
 * RedTeleOp ve BlueTeleOp. Atis tusunda robot ittifakin hive merkezine doner.
 * Gamepad iki yerden okunabilir:
 *   1) Driver Station'a takılı gamepad (gamepad1)  -> maçta bu
 *   2) Bilgisayara takılı gamepad: sayfa (http://192.168.43.1:8091) açıkken tarayıcı okur
 *      ve robota yollar. Sayfa açık ve kol bağlıysa bu kullanılır.
 *
 *   Xbox kolu         PS kolu          İşlev
 *   Sol çubuk         Sol çubuk        hareket (ileri/geri/yana)
 *   Sağ çubuk (X)     Sağ çubuk (X)    dönüş
 *   RB                R1               shooter AÇ / KAPA (açıkken iki shooter hedef RPM'de döner)
 *   LT (basılı)       L2               ATEŞ (shooter açıksa): robot bulunduğu yarıdaki atış noktasına
 *                                      gider (hive karşısındaki duvar, arkası duvardan 5 cm), hive'a
 *                                      döner, ikisi de hızdayken feeder başlar, bırakınca durur.
 *                                      Feeder her algılanan RPM düşüşünde 0,25 saniye ara verir.
 *                                      Yolda çubuğa dokunursan gitme iptal olur, yerinden nişan alır.
 *   LB                L1               intake aç / kapa
 *   Y / A             Üçgen / Çarpı    SADECE atış noktası test modunda: test RPM'i +50 / -50.
 *                                      Maçta shooter hedef RPM'i gamepad'den DEĞİŞMEZ (2026-12-05).
 *   D-pad sağ / sol   D-pad sağ / sol  flower servosunu +5 / -5 derece kaydır (takılıp kayınca
 *                                      sıfırlama; kaydedilir)
 *   RT (basılı)       R2               shooter + feeder + intake ters (sıkışan topu çıkarır)
 *   X (basılı)        Kare             feeder elle çalışır (shooter hızına bakmaz)
 *   B                 Daire            flower mek aç / kapa (servo "flowerMek")
 *   Back              Share            TAM MANUEL mod aç / kapa: robot merkezli sürüş, 1. shooter
 *                                      sabit 2900 RPM (Atici.MANUEL_RPM), ateşte otomatik nişan ve
 *                                      atış noktasına gitme YOK. Tekrar basınca normale (saha merkezli) döner.
 *   D-pad aşağı       D-pad aşağı      dururken AprilTag ile konum ve açıyı güncelle
 *
 * Start/Options basılıyken A (çarpı) ve B (daire) yok sayılır: Driver Station kolu
 * Start+A / Start+B ile eşlerken robot tepki vermesin.
 */
public abstract class GamepadTeleOp extends OpMode {

    private final String ittifak;
    private final double baslangicX, baslangicY, baslangicAci, surucuYonu, hedefX, hedefY;

    /**
     * @param ittifak        "RED" / "BLUE" (ekranda görünür)
     * @param baslangicX/Y   başlangıç noktası (mm, Saha koordinatları)
     * @param baslangicAci   başlangıçta robotun açısı (derece)
     * @param surucuYonu     sürücünün sahaya baktığı yön (derece): saha merkezli "ileri"
     * @param hedefX/Y       atışta dönülecek hive merkezi (mm)
     */
    protected GamepadTeleOp(String ittifak, double baslangicX, double baslangicY, double baslangicAci,
                            double surucuYonu, double hedefX, double hedefY) {
        this.ittifak = ittifak;
        this.baslangicX = baslangicX;
        this.baslangicY = baslangicY;
        this.baslangicAci = baslangicAci;
        this.surucuYonu = surucuYonu;
        this.hedefX = hedefX;
        this.hedefY = hedefY;
    }

    private static final double NORMAL_HIZ = 1.0;
    private static final double TETIK_ESIGI = 0.3;
    private static final double RPM_ADIMI = 50;
    /** Bilgisayar gamepad'i bu kadar süredir veri yollamıyorsa Driver Station gamepad'ine geç. */
    private static final long PC_BIRAKMA_MS = 3000;

    private static final String YARDIM = ""
            + "TUSLAR (Xbox / PS)\n"
            + "  Sol cubuk: hareket   Sag cubuk: donus\n"
            + "  RB/R1: shooter ac/kapa   LT/L2: ates (shooter aciksa)   LB/L1: intake\n"
            + "  D-pad sag / sol: flower servosunu +5 / -5 derece kaydir (sifirlama)\n"
            + "  (shooter RPM'i gamepad'den degismez; Y/A sadece atis noktasi test modunda)\n"
            + "  RT/R2: ters (basili)   X/Kare: feeder (basili)   B/Daire: flower mek ac/kapa\n"
            + "  D-pad yukari: LL ac/kapat | asagi: LL acikken durarak konum guncelle\n"
            + "  LT/L2: robot yarisindaki atis noktasina gider (duvardan 5 cm), hive'a doner, sonra atar\n"
            + "         (yolda cubuga dokunursan gitmez, yerinden atar; tusu birakinca durur)\n"
            + "  Back/Share: TAM MANUEL ac/kapa (robot merkezli, sabit 2900 RPM, otomatik nisan/gitme yok)\n"
            + "  (Start/Options basiliyken A ve B calismaz: kol esleme icin)\n";

    private RobotCekirdek robot;
    private final ElapsedTime sayac = new ElapsedTime();
    private final ElapsedTime kolVeriSayac = new ElapsedTime();

    // ---------- Maç sonu uyarısı ----------
    /** TeleOp (sürücü kontrolü) süresi (sn). */
    private static final double TELEOP_SURESI_SN = 120;
    /** Sona bu kadar kala kol titrer (sn). */
    private static final double SON_UYARI_SN = 10;
    private final ElapsedTime macSayac = new ElapsedTime();
    private boolean sonUyariVerildi = false;
    private long sonKolZamani = -1;

    private String kaynak = "";
    /**
     * Ekran metni (telemetri + PC sayfası) en fazla bu aralıkla yeniden kurulur. 2026-12-08:
     * metin her döngüde ~40 String.format ile baştan yazılıyordu (birkaç ms + çöp toplama
     * duraklamaları); Driver Station zaten 250 ms'de bir, sayfa ~100 ms'de bir günceller.
     */
    private static final double EKRAN_ARALIGI_MS = 100;
    private final ElapsedTime ekranSayac = new ElapsedTime();
    private String ekranMetni = "";
    /**
     * Güvenlik: START'tan sonra çubuklar bir kez ortada (0) görülene kadar şase sürülmez.
     * Kol verisi donuk/yanlış gelse bile robot başlar başlamaz kendi kendine gidemez.
     */
    private boolean cubuklarOrtalandi = false;
    /** R1 / RB ile açılıp kapanan shooter. */
    private boolean shooterAcik = false;
    /** Maç kaydı; START'ta başlar, STOP'ta özet yazılır (MacKaydi). */
    private MacKaydi kayit;
    private LimelightKonum limelight;

    /** START'ta Pinpoint'e yazılan konum; tuttuğu doğrulanınca null olur. */
    private double[] hedefKonum;
    private String konumKaynagi = "", konumDurumu = "", initMesaji = "";
    private final ElapsedTime konumSayac = new ElapsedTime(), konumYazmaSayac = new ElapsedTime();
    /** Bu süre içinde konum tutmazsa uyarı verilir (sn). */
    private static final double KONUM_DOGRULAMA_SN = 2.0;

    /**
     * Pinpoint yazılan konumu her zaman hemen almıyor (meşgulken / kalibrasyon sürerken yazma
     * kaybolabiliyor). START'tan sonra konum tutana kadar 0.15 sn'de bir yeniden yazar.
     */
    private void konumuDogrula() {
        if (hedefKonum == null) {
            return;
        }
        if (robot.sase.pinpointHazir()) {
            double fark = Math.hypot(robot.sase.getX() - hedefKonum[0], robot.sase.getY() - hedefKonum[1]);
            double aciFark = Math.abs(Math.IEEEremainder(robot.sase.aciDerece() - hedefKonum[2], 360));
            if (fark < 30 && aciFark < 3) {
                konumDurumu = String.format("Konum TAMAM (%s: X %.0f, Y %.0f, aci %.0f)",
                        konumKaynagi, hedefKonum[0], hedefKonum[1], hedefKonum[2]);
                hedefKonum = null;
                return;
            }
        }
        if (konumSayac.seconds() > KONUM_DOGRULAMA_SN) {
            konumDurumu = "!!! KONUM YAZILAMADI (" + konumKaynagi + ", Pinpoint: "
                    + robot.sase.pinpoint.getDeviceStatus() + "). Saha merkezli yon yanlis olabilir:"
                    + " LL acikken durup D-pad asagiya bas !!!";
            hedefKonum = null;
            return;
        }
        if (!"Limelight".equals(konumKaynagi) && konumYazmaSayac.seconds() > 0.15) {
            robot.sase.konumYaz(hedefKonum[0], hedefKonum[1], hedefKonum[2]);
            konumYazmaSayac.reset();
        }
    }

    @Override
    public void init() {
        robot = new RobotCekirdek(hardwareMap);
        limelight = new LimelightKonum();
        // Saha merkezli, normal modda başla (Back/Share ile tam manuel moda geçilir).
        robot.sahaMerkezliYap(true);
        robot.surucuYonuAyarla(surucuYonu);
        robot.atisHedefiAyarla(hedefX, hedefY);
        double[] son = OtonomTemel.yakinZamandakiSonKonum();
        if (son != null) {
            // Az önce otonom çalıştı: Pinpoint zaten kalibre ve robotun yerini biliyor. SIFIRLAMA YOK
            // (sıfırlama + kalibrasyon sürerken yazılan konum kaybolabiliyor ve robot (0,0,0)'dan
            // başlıyordu: saha merkezli "ileri" otonomun bittiği açı kadar kayıyordu).
            robot.sase.konumYaz(son[0], son[1], son[2]);
        } else {
            // Pinpoint'i sıfırla ve IMU'sunu kalibre et (robot INIT'te hareketsiz olmalı).
            robot.sase.sifirlaVeKalibreEt();
        }
        PcKontrol.gpBasilanlariTemizle();
        PcKontrol.pidAyarlariniGoster = true;
        initMesaji = (son != null
                ? String.format("%s TeleOp hazir. Az once otonom calisti: robotu KIPIRDATMA, START'ta otonomun"
                        + " bittigi yerden (X %.0f, Y %.0f, aci %.0f) devam edilir.", ittifak, son[0], son[1], son[2])
                : ittifak + " TeleOp hazir. Robotu baslangic noktasina koy, START'a bas.");
    }

    @Override
    public void init_loop() {
        robot.sase.guncelle();
        if (gamepad1.dpadUpWasPressed()) limelight.acKapa(hardwareMap);
        String gp = PcKontrol.pcGamepadTaze() ? "bilgisayar gamepad'i BAGLI"
                : "Driver Station gamepad'i kullanilacak";
        telemetry.addLine(initMesaji);
        telemetry.addData("Gamepad", gp);
        telemetry.addData("Pinpoint", robot.sase.pinpoint.getDeviceStatus());
        telemetry.addData("D-pad yukari", limelight.acik() ? "ODO + LL" : limelight.durum());
        telemetry.addLine(YARDIM);
        PcKontrol.durumYaz(ittifak + " TELEOP - INIT tamam, START bekleniyor.\n" + initMesaji + "\nGamepad: " + gp
                + "\nPinpoint: " + robot.sase.pinpoint.getDeviceStatus() + "\n\n" + YARDIM);
    }

    @Override
    public void start() {
        PcKontrol.gpBasilanlariTemizle();
        PcKontrol.odoKomutAl();   // sayfada kalmış eski Git/Dön komutunu sil
        cubuklarOrtalandi = false;
        shooterAcik = false;
        // Flower servosu INIT'te güçsüz (mek yerçekimiyle açılıyor): başlar başlamaz kapalıda tut.
        robot.flowerKapaliTut();
        // Az önce otonom çalıştıysa robot otonomun bittiği yerde: oradan devam et.
        // Yoksa robot başlangıç noktasında: Pinpoint konumunu oraya yaz.
        double[] son = OtonomTemel.yakinZamandakiSonKonum();
        if (son != null) {
            hedefKonum = son;
            konumKaynagi = "otonomun bittigi yer";
            OtonomTemel.sonZaman = 0;   // bir sonraki TeleOp yine başlangıçtan başlasın
        } else {
            hedefKonum = new double[]{baslangicX, baslangicY, baslangicAci};
            konumKaynagi = "baslangic noktasi";
        }
        robot.sase.konumYaz(hedefKonum[0], hedefKonum[1], hedefKonum[2]);
        konumSayac.reset();
        konumYazmaSayac.reset();
        konumDurumu = "konum yaziliyor (" + konumKaynagi + ")";
        sayac.reset();
        macSayac.reset();
        sonUyariVerildi = false;
        kayit = MacKaydi.baslat(ittifak + "_TeleOp");
    }

    @Override
    public void loop() {
        double dt = Math.max(0.001, Math.min(sayac.seconds(), 0.1));
        sayac.reset();

        RobotCekirdek.Girdi g = new RobotCekirdek.Girdi();
        long pcYas = PcKontrol.pcGamepadYasiMs();
        boolean ekran = ekranSayac.milliseconds() >= EKRAN_ARALIGI_MS || ekranMetni.isEmpty();
        String hamKol = "";
        boolean konumGuncelle;

        if (pcYas < PC_BIRAKMA_MS) {
            // ---- Bilgisayara takılı gamepad (sayfa üzerinden) ----
            kaynak = "BILGISAYAR";
            g.baglanti = PcKontrol.pcGamepadTaze();   // sayfa koptuysa dur
            double hiz = NORMAL_HIZ;
            if (PcKontrol.gpBasildi(PcKontrol.GP_R1)) shooterAcik = !shooterAcik;
            if (!g.baglanti) {
                shooterAcik = false;
                if (robot.atici != null) robot.atici.intakeKapat();
            }
            g.ileri = sekil(-PcKontrol.gpLy) * hiz;
            g.yan = sekil(PcKontrol.gpLx) * hiz;
            g.donus = sekilDonus(PcKontrol.gpRx) * hiz * PcKontrol.teleDonusOrani;
            g.shooter = shooterAcik && g.baglanti;
            g.ates = PcKontrol.gpLt > TETIK_ESIGI && shooterAcik && g.baglanti;
            boolean pcEsleme = PcKontrol.gpBasili(PcKontrol.GP_OPTIONS);
            g.ters = PcKontrol.gpRt > TETIK_ESIGI;
            g.feederManuel = PcKontrol.gpBasili(PcKontrol.GP_KARE);
            g.intakeDegistir = PcKontrol.gpBasildi(PcKontrol.GP_L1);
            g.flowerDegistir = PcKontrol.gpBasildi(PcKontrol.GP_DAIRE) && !pcEsleme;
            boolean pcUcgen = PcKontrol.gpBasildi(PcKontrol.GP_UCGEN);
            boolean pcCarpi = PcKontrol.gpBasildi(PcKontrol.GP_CARPI);
            if (AtisNoktaTesti.testModu) {   // maçta shooter RPM'i gamepad'den değişmez
                if (pcUcgen) g.rpm1Degisim += RPM_ADIMI;
                if (pcCarpi && !pcEsleme) g.rpm1Degisim -= RPM_ADIMI;
            }
            if (PcKontrol.gpBasildi(PcKontrol.GP_SAG)) g.flowerKaydir += 1;
            if (PcKontrol.gpBasildi(PcKontrol.GP_SOL)) g.flowerKaydir -= 1;
            g.sahaDegistir = PcKontrol.gpBasildi(PcKontrol.GP_SHARE);
            konumGuncelle = PcKontrol.gpBasildi(PcKontrol.GP_ASAGI);
            if (PcKontrol.gpBasildi(PcKontrol.GP_YUKARI) && g.baglanti) limelight.acKapa(hardwareMap);
            g.sayfaKomutlari = true;
            if (ekran) {
                hamKol = String.format("LX %+.2f  LY %+.2f  RX %+.2f  LT %.2f  RT %.2f  (son veri %d ms once)",
                        PcKontrol.gpLx, PcKontrol.gpLy, PcKontrol.gpRx, PcKontrol.gpLt, PcKontrol.gpRt, pcYas);
            }
        } else {
            // ---- Driver Station'a takılı gamepad (gamepad1) ----
            kaynak = "DRIVER STATION";
            double hiz = NORMAL_HIZ;
            if (gamepad1.rightBumperWasPressed()) shooterAcik = !shooterAcik;
            g.ileri = sekil(-gamepad1.left_stick_y) * hiz;
            g.yan = sekil(gamepad1.left_stick_x) * hiz;
            g.donus = sekilDonus(gamepad1.right_stick_x) * hiz * PcKontrol.teleDonusOrani;
            g.shooter = shooterAcik;
            g.ates = gamepad1.left_trigger > TETIK_ESIGI && shooterAcik;
            // Driver Station kolu Start+A / Start+B ile eşler: Start basılıyken A/B yok sayılır.
            boolean esleme = gamepad1.start || gamepad1.options;
            g.ters = gamepad1.right_trigger > TETIK_ESIGI;
            g.feederManuel = gamepad1.x || gamepad1.square;
            // Xbox ve PS adları SDK'da ayrı izleniyor; ikisini birlikte okuyoruz.
            g.intakeDegistir = gamepad1.leftBumperWasPressed();
            boolean daire = gamepad1.bWasPressed() | gamepad1.circleWasPressed();
            g.flowerDegistir = daire && !esleme;
            boolean ucgen = gamepad1.yWasPressed() | gamepad1.triangleWasPressed();
            boolean carpi = gamepad1.aWasPressed() | gamepad1.crossWasPressed();
            if (AtisNoktaTesti.testModu) {   // maçta shooter RPM'i gamepad'den değişmez
                if (ucgen) g.rpm1Degisim += RPM_ADIMI;
                if (carpi && !esleme) g.rpm1Degisim -= RPM_ADIMI;
            }
            if (gamepad1.dpadRightWasPressed()) g.flowerKaydir += 1;
            if (gamepad1.dpadLeftWasPressed()) g.flowerKaydir -= 1;
            g.sahaDegistir = gamepad1.backWasPressed() | gamepad1.shareWasPressed();
            konumGuncelle = gamepad1.dpadDownWasPressed();
            if (gamepad1.dpadUpWasPressed()) limelight.acKapa(hardwareMap);
            g.baglanti = true;
            g.sayfaKomutlari = false;

            if (gamepad1.timestamp != sonKolZamani) {
                sonKolZamani = gamepad1.timestamp;
                kolVeriSayac.reset();
            }
            if (ekran) {
                hamKol = String.format("LX %+.2f  LY %+.2f  RX %+.2f  LT %.2f  RT %.2f  (son veri %.0f ms once)",
                        gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x,
                        gamepad1.left_trigger, gamepad1.right_trigger, kolVeriSayac.milliseconds());
            }
        }

        // ---- Çubuk kilidi ----
        double lx, ly, rx;
        if (kaynak.equals("BILGISAYAR")) {
            lx = PcKontrol.gpLx;
            ly = PcKontrol.gpLy;
            rx = PcKontrol.gpRx;
        } else {
            lx = gamepad1.left_stick_x;
            ly = gamepad1.left_stick_y;
            rx = gamepad1.right_stick_x;
        }
        if (!cubuklarOrtalandi && cubuklarOrtada(lx, ly, rx)) {
            cubuklarOrtalandi = true;
        }
        if (!cubuklarOrtalandi) {
            g.ileri = 0;
            g.yan = 0;
            g.donus = 0;
        }

        if (konumGuncelle && g.baglanti && limelight.acik()) {
            if (!cubuklarOrtada(lx, ly, rx) || g.ates || g.ters || g.feederManuel) {
                konumDurumu = "Limelight: cubuklari ve atis tuslarini birak";
            } else {
                g.kameraKonumu = limelight.oku(robot.sase);
                konumDurumu = "Limelight: " + limelight.durum();
                if (g.kameraKonumu != null) {
                    hedefKonum = g.kameraKonumu;
                    konumKaynagi = "Limelight";
                    konumSayac.reset();
                }
            }
        }
        if (limelight.acik()) limelight.izle(g, "BLUE".equals(ittifak));
        robot.dongu(dt, g);
        konumuDogrula();
        if (kayit != null) {
            kayit.ornek(robot.sase, robot.atici, shooterAcik ? "shooter acik" : "");
        }

        // Son 10 saniye: kol(lar) 1.5 sn titrer (bir kez).
        double kalan = TELEOP_SURESI_SN - macSayac.seconds();
        if (!sonUyariVerildi && kalan <= SON_UYARI_SN) {
            sonUyariVerildi = true;
            gamepad1.rumble(1500);
            gamepad2.rumble(1500);
        }

        if (ekran) {
            ekranSayac.reset();
            ekranMetni = ekranMetniKur(g, kalan, hamKol);
            PcKontrol.durumYaz(ekranMetni);
        }
        // Telemetri her döngü eklenir (SDK gönderilmeyen satırları temizler), metin önbellekten.
        telemetry.addLine(ekranMetni);
    }

    private String ekranMetniKur(RobotCekirdek.Girdi g, double kalan, String hamKol) {
        return robot.durumMetni(ittifak + " TELEOP   gamepad: " + kaynak
                + String.format("   kalan %.0f sn%s", Math.max(0, kalan), kalan <= SON_UYARI_SN ? "  !!! SON 10 SN !!!" : "")
                + "\nD-pad yukari: " + (limelight.acik()
                        ? "ODO + LL" + (Double.isFinite(g.llHata)
                                ? String.format("  LL %+.1f derece", g.llHata) : "  ODO kullaniliyor")
                        : limelight.durum())
                + (konumDurumu.isEmpty() ? "" : "\n" + konumDurumu)
                + (kayit != null ? "\n" + kayit.durumSatiri() : "")
                + (g.baglanti ? "" : "   BAGLANTI YOK (robot durdu)")
                + "\nShooter  : " + (shooterAcik ? "ACIK (R1 ile kapat)" : "KAPALI (R1 ile ac; ates icin once ac)")
                + (cubuklarOrtalandi ? "" : "\n!!! SURUS KILITLI: cubuklar ortada okunmuyor. Cubuklari birak;"
                        + " kilit acilmiyorsa asagidaki 'Kol (ham)' degerlerine bak !!!"))
                + "\n\nKol (ham): " + hamKol
                + String.format("\nKomut    : ileri %+.2f  yan %+.2f  donus %+.2f", g.ileri, g.yan, g.donus)
                + "\n\n" + YARDIM;
    }

    /** Dönüş çubuğu: ölü bölge + PcKontrol.teleDonusEgri üssü (başı hassas, uçta tam). */
    private static double sekilDonus(double v) {
        return cubukKomutu(v, PcKontrol.teleDonusEgri);
    }

    /** Ölü bölge + kare alma: çubuğun ortasında hassas, ucunda tam komut. */
    static double sekil(double v) {
        return cubukKomutu(v, 2);
    }

    static boolean cubuklarOrtada(double lx, double ly, double rx) {
        double esik = PcKontrol.teleCubukOluBolgesi;
        return Math.abs(lx) <= esik && Math.abs(ly) <= esik && Math.abs(rx) <= esik;
    }

    static double cubukKomutu(double v, double us) {
        double esik = PcKontrol.teleCubukOluBolgesi;
        double a = Math.abs(v);
        if (!Double.isFinite(a) || a <= esik) {
            return 0;
        }
        double o = Math.min(1.0, (a - esik) / (1.0 - esik));
        return Math.copySign(Math.pow(o, us), v);
    }

    @Override
    public void stop() {
        if (robot != null) robot.dur();
        if (limelight != null) limelight.kapat();
        if (kayit != null) kayit.bitir();
        PcKontrol.pidAyarlariniGoster = false;
    }
}
