package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.ArrayList;
import java.util.List;

/**
 * Red Otonom ve Blue Otonom'un ortak kodu: PcKontrol.otoPlan'daki adımları sırayla yapar.
 *
 * Plan bilgisayardaki otonom-planlayici.html ile çizilir (2D simülasyon), robota gönderilir
 * ya da PC Kontrol sayfasının "Otonom" kutusuna yapıştırılır. Robotta kalır; kodu yeniden
 * atmaya gerek yoktur. Adımlar (konumlar RED tarafına göre, mm):
 *   G,x,y,aci  noktaya git. aci: derece, H = hive'a bak, - = açıyı koru, Y = yola bak
 *              (robotun önü gidiş yönüne döner, eğride virajla birlikte döner)
 *   V,x,y      geçiş noktası: DURMADAN geçer (GECIS_YARICAP_MM kala sıradakine yönelir),
 *              giderken sıradaki Git'in açısına döner (H ise oradan hive'a)
 *   V,x,y,-    geçiş noktası, açıyı korur: oraya dümdüz gider, dönüş sonraki Git'te başlar
 *   V,x,y,Y    geçiş noktası, yola bakarak
 *   ...,E,kx,ky  (G ya da V'nin sonuna) yol düz değil EĞRİ: önceki noktadan bu noktaya
 *              (kx, ky) kontrol noktalı Bezier eğrisi. Ör. G,-1137,1493,Y,E,-1500,600
 *              ya da V,-1250,-300,,E,-900,-700 (V'de açı boşsa sıradakinin açısı)
 *   A,sn       ateş: yerinde hive'a dön, feeder başladıktan sonra sn kadar besle
 *   S,1 / S,0  shooter'ları hızlandır / kapat
 *   I,1 / I,0  intake aç / kapat
 *   F,1 / F,0  flower mek servosunu aç / kapat (PcKontrol.flowerSure kadar beklenir)
 *   B,sn       bekle
 * Plan sahanın hangi yarısına çizildiyse (başlangıç x < 0: RED, x > 0: BLUE) o ittifakın
 * otonomunda olduğu gibi çalışır; öteki ittifakta saha merkezine göre 180 derece döndürülür:
 * (x, y) -> (-x, -y), açı + 180. Robot her zaman seçilen ittifakın tarafına konur.
 */
public abstract class OtonomTemel extends LinearOpMode {

    /** Atışta konum tutarken kullanılan en yüksek güç. */
    private static final double TUTMA_GUC = 0.35;
    /** Shooter hiç hazır olmazsa (ör. enkoder sorunu) atış en fazla bu kadar beklenip atlanır. */
    private static final double HAZIR_BEKLEME_SINIRI_SN = 4.0;
    /**
     * Pinpoint bu kadar süre üst üste hazır değilse konuma gitme ve nişan durdurulur.
     * Tek bir bozuk okuma (FAULT_BAD_READ) yüzünden adım iptal olmasın diye kısa bir pay var.
     */
    private static final double PINPOINT_HATA_SURESI_SN = 0.25;

    /** Plandaki bir adım. */
    private static class Adim {
        char tur;
        double a, b;
        /** G için açı: NaN = koru, sonsuz = hive'a bak. */
        double aci = Double.NaN;
        /** Y: giderken robotun önü gidiş yönüne baksın (aci yok sayılır). */
        boolean yolaBak;
        /** E,kx,ky: yol düz değil, (kx, ky) kontrol noktalı eğri. */
        boolean egri;
        boolean paralelServo; // F,1,P veya F,0,P: sonraki Git ile birlikte
        double kx, ky;
        String metin;
    }

    private final String ittifak;
    private final boolean mavi;
    /** 1..PcKontrol.OTONOM_SAYISI: hangi plan çalışacak. */
    private final int no;
    private String ad = "";
    /** Başlangıç konumu (RED tarafına göre); plandaki P adımı yoksa Saha'daki RED başlangıcı. */
    private double basX = Saha.RED_BASLANGIC_X, basY = Saha.RED_BASLANGIC_Y, basAci = Saha.RED_BASLANGIC_ACI;
    /** Plan BLUE yarısına (x > 0) çizilmiş mi; planiOku belirler. */
    private boolean planMavide = false;
    /** Plan koordinatları saha merkezine göre 180 derece çevrilsin mi (ittifak != planın yarısı). */
    private boolean cevir = false;

    /** Otonomun son bildiği konum; TeleOp otonomdan sonra buradan devam eder. */
    public static volatile double sonX, sonY, sonAci;
    public static volatile long sonZaman = 0;

    private Sase sase;
    private Atici atici;
    private FlowerMek flower;
    private boolean baslangicKonumuDogrulandi;
    private String flowerUyarisi = "";
    private String aticiHatasi = "";
    private final HedefSurucu surucu = new HedefSurucu(true);
    private final ElapsedTime dongu = new ElapsedTime();
    private final ElapsedTime mac = new ElapsedTime();
    private String asama = "Hazirlaniyor";
    private boolean shooterAcik;
    private boolean nisanHazir;
    private double nisanHatasi;
    private List<Adim> plan = new ArrayList<Adim>();
    private String planHatalari = "";
    /** Maç kaydı; START'ta başlar (MacKaydi). */
    private MacKaydi kayit;
    /** Pinpoint en son ne zaman hazır görüldü (sensorGuncelle her döngüde sıfırlar). */
    private final ElapsedTime pinpointSayac = new ElapsedTime();
    private String pinpointHatasi = "";
    /** Nişan alınan hücre üst yarıda mı; orta bantta önceki karar korunur (Saha.ustYarida). */
    private boolean ustYari;
    /** Ağızda en güvenli nişan noktası (robot kıpırdamadıkça sabit; dönerken titremez). */
    private final HucreNisan hucreNisan = new HucreNisan();

    /**
     * true: sadece konuma gider. Shooter, feeder, intake ve flower mek hiç kurulmaz ve
     * çalışmaz; plandaki A / S / I / F adımları atlanır (G ve B yapılır). Yolu denemek için.
     */
    private final boolean sadeceSurus;

    // ---------------- Varış toleransları (2026-12-05) ----------------
    // Eskiden her noktada 10 mm / 1 derece bekleniyordu: robot hedefe 5 cm kala 0.7-2.5 sn
    // oturmaya uğraşıyordu (otonom başına 6-9 sn) ve otonomlar 30 sn'ye sığmıyordu.
    /** Ara nokta (ardından yine Git geliyor): tam oturmak gerekmez. */
    public static final double ARA_NOKTA_TOL_MM = 50, ARA_NOKTA_TOL_DERECE = 5;
    /** Atış / flower / bekleme / son nokta: TeleOp atış noktasıyla aynı (atışta nişan ayrıca düzeltir). */
    public static final double DURAK_TOL_MM = 25;
    public static final double DURAK_TOL_DERECE = RobotCekirdek.ATIS_NOKTASI_TOLERANS_DERECE;
    private static final double ATIS_TOL_MM = 30;
    private long sonAkimNs;
    /**
     * Geçiş noktası (V,x,y): robot durmadan geçer; noktaya bu kadar yaklaşınca sıradaki noktaya
     * yönelir. Giderken sıradaki Git'in açısına döner (H ise oradan hive'a bakış).
     */
    public static final double GECIS_YARICAP_MM = 150;

    protected OtonomTemel(String ittifak, boolean mavi, int no) {
        this(ittifak, mavi, no, false);
    }

    protected OtonomTemel(String ittifak, boolean mavi, int no, boolean sadeceSurus) {
        this.ittifak = ittifak;
        this.mavi = mavi;
        this.no = no;
        this.sadeceSurus = sadeceSurus;
    }

    /**
     * Otonom son 3 dakika içinde çalıştıysa TeleOp'un Pinpoint'e yazacağı konum (x, y, aci);
     * yoksa null. Farklı başlangıç noktalarından sonra TeleOp'un konumu doğru bilmesi için.
     */
    public static double[] yakinZamandakiSonKonum() {
        if (sonZaman == 0 || System.currentTimeMillis() - sonZaman > 180000) {
            return null;
        }
        return new double[]{sonX, sonY, sonAci};
    }

    @Override
    public void runOpMode() {
        limelight = new LimelightKonum();
        try {
            rotaCalistir();
        } finally {
            limelight.kapat();
        }
    }

    private LimelightKonum limelight;
    private final RobotCekirdek.Girdi kameraGirdi = new RobotCekirdek.Girdi();

    private void rotaCalistir() {
        sase = new Sase(hardwareMap, true);
        if (sadeceSurus) {
            atici = null;
            aticiHatasi = "sadece surus modu";
            flower = null;
        } else {
            try {
                atici = new Atici(hardwareMap);
            } catch (Exception e) {
                atici = null;
                aticiHatasi = e.getMessage();
            }
            flower = new FlowerMek(hardwareMap);
        }
        sase.sifirlaVeKalibreEt();
        PcKontrol.odoKomutAl();   // sayfadan kalmış eski komut varsa at

        // ---------- INIT: planı göster (sayfadan değişirse yeniden okunur) ----------
        String okunan = null;
        boolean oncekiYukari = false;
        while (opModeInInit()) {
            boolean yukari = gamepad1.dpad_up;
            if (!sadeceSurus && yukari && !oncekiYukari) limelight.acKapa(hardwareMap);
            oncekiYukari = yukari;
            if (!plan().equals(okunan)) {
                okunan = plan();
                planiOku(okunan);
            }
            sensorGuncelle();
            double[] b = baslangic();
            asama = String.format("INIT: robotu %s tarafinda %s koy: X %.0f  Y %.0f  aci %.0f; sonra START%s",
                    ittifak, mavi ? "SAG yarida (mavi duvar tarafi)" : "SOL yarida (kirmizi duvar tarafi)",
                    b[0], b[1], b[2],
                    cevir ? "\n(plan " + (planMavide ? "BLUE" : "RED") + " tarafina cizilmis; " + ittifak
                            + " icin 180 derece cevrildi)" : "");
            rapor();
            sleep(50);
        }
        if (isStopRequested()) {
            return;
        }
        mac.reset();
        kayit = MacKaydi.baslat(ittifak + "_Otonom" + no + (sadeceSurus ? "_Surus" : "")
                + (ad.length() > 0 ? "_" + ad : ""));

        // ---------- Başlangıç konumu ----------
        double[] b = baslangic();
        double bx = b[0], by = b[1];
        ustYari = by >= 0;
        sase.konumYaz(bx, by, b[2]);
        // Pinpoint yeni konumu okusun (yazılan değer bir sonraki güncellemede gelir).
        ElapsedTime t = new ElapsedTime();
        do {
            sleep(10);
            sensorGuncelle();
            baslangicKonumuDogrulandi = sase.pinpointHazir()
                    && Math.hypot(sase.getX() - bx, sase.getY() - by) <= 20
                    && Math.abs(Math.IEEEremainder(sase.aciDerece() - b[2], 360)) <= DURAK_TOL_DERECE;
        } while (opModeIsActive() && t.seconds() < 0.3 && !baslangicKonumuDogrulandi);
        if (flower != null && opModeIsActive()) {
            boolean acikti = flower.acik();
            if (flowerAyarla("START ", false) && acikti && flower.var()) {
                bekle("Flower mek KAPANIYOR", PcKontrol.flowerSure);
            }
        }

        // ---------- Plan ----------
        adimlar:
        for (int i = 0; i < plan.size() && opModeIsActive(); i++) {
            Adim a = plan.get(i);
            String no = (i + 1) + "/" + plan.size() + " ";
            if (sadeceSurus && a.tur != 'G' && a.tur != 'V' && a.tur != 'B') {
                continue;   // mekanizma adımı: sadece sürüş modunda atlanır
            }
            if (atici != null) {
                // Shooter'lar yolda hızlanırken bile sıradaki atışın mesafesine uygun RPM'e çıksın.
                atici.atisMesafesiAyarla(siradakiAtisMesafesi(i));
            }
            switch (a.tur) {
                case 'G': {
                    double x = cevir ? -a.a : a.a;
                    double y = cevir ? -a.b : a.b;
                    double aci;
                    if (Double.isInfinite(a.aci)) aci = hedefeAci(x, y);
                    else if (Double.isNaN(a.aci)) aci = sase.aciDerece();
                    else aci = a.aci + (cevir ? 180 : 0);
                    int onceki = i - 1;
                    while (onceki >= 0 && plan.get(onceki).tur == 'B') onceki--;
                    Adim giris = onceki >= 0 ? plan.get(onceki) : null;
                    if (giris != null && giris.tur == 'G' && !a.egri && !a.yolaBak
                            && Double.isFinite(a.aci) && a.aci == giris.aci
                            && Saha.flowerGirisHatti(a.a, a.b, giris.a, giris.b, a.aci)) {
                        if (!flowerDikSur(x, y, aci, true)) {
                            flowerUyarisi = no + "FLOWER CIKISI DURDU: konum / aci / zaman";
                            kayit.olay(sase, atici, "FLOWER_CIKIS_HATASI");
                            break adimlar;
                        }
                        kayit.olay(sase, atici, "FLOWER_CIKIS_TAMAM");
                        break;
                    }
                    Adim sonraki = sonrakiNokta(i, false);
                    boolean hizala = i + 1 < plan.size() && plan.get(i + 1) == sonraki
                            && sonraki.tur == 'G' && !sonraki.egri
                            && !a.yolaBak && Double.isFinite(a.aci) && a.aci == sonraki.aci
                            && Saha.flowerGirisHatti(a.a, a.b, sonraki.a, sonraki.b, a.aci);
                    if (hizala) {
                        git(no + "Flower hizalama", x, y, aci, 15, 2, a, false, false);
                        sensorGuncelle();
                        if (!sase.pinpointHazir() || !Saha.flowerHizali(sase.getX(), sase.getY(),
                                sase.aciDerece(), x, y, aci)) {
                            flowerUyarisi = no + "FLOWER HIZALAMA BASARISIZ - ROTA DURDU";
                            kayit.olay(sase, atici, "FLOWER_HIZALAMA_HATASI");
                            break adimlar;
                        }
                        double nx = cevir ? -sonraki.a : sonraki.a;
                        double ny = cevir ? -sonraki.b : sonraki.b;
                        if (!flowerDikSur(nx, ny, aci, false)) {
                            flowerUyarisi = no + "FLOWER GIRISI DURDU: konum / aci / zaman";
                            kayit.olay(sase, atici, "FLOWER_GIRIS_HATASI");
                            break adimlar;
                        }
                        i++; // İkinci Git adımı düz girişle tamamlandı.
                    } else {
                        char sonrakiTur = sonrakiDurakTuru(i);
                        boolean ara = sonrakiTur == 'G' || sonrakiTur == 'V';
                        double tolerans = sonrakiTur == 'A' ? ATIS_TOL_MM : DURAK_TOL_MM;
                        git(no + "Git (" + Math.round(x) + ", " + Math.round(y) + ")" + (ara ? " ara" : ""), x, y, aci,
                                ara ? ARA_NOKTA_TOL_MM : tolerans, ara ? ARA_NOKTA_TOL_DERECE : DURAK_TOL_DERECE,
                                a, a.yolaBak, sonrakiTur == 'A');
                    }
                    break;
                }
                case 'V': {
                    double x = cevir ? -a.a : a.a;
                    double y = cevir ? -a.b : a.b;
                    String adi = no + "Gec (" + Math.round(x) + ", " + Math.round(y) + ")";
                    Adim sonraki = sonrakiNokta(i, false);
                    if (sonraki == null) {
                        // Ardından Git yok (ateş, flower, bekleme...): normal durak gibi dur.
                        git(adi + " -> ardindan Git yok, DURUYOR", x, y, sase.aciDerece(), DURAK_TOL_MM, DURAK_TOL_DERECE,
                                a, a.yolaBak, sonrakiDurakTuru(i) == 'A');
                        break;
                    }
                    double nx = cevir ? -sonraki.a : sonraki.a;
                    double ny = cevir ? -sonraki.b : sonraki.b;
                    // Giderken dönülecek açı: V,x,y -> sıradaki (geçiş olmayan) Git'in açısı;
                    // V,x,y,- -> açıyı koru (dümdüz git, dönüş sonraki noktada başlar); H / derece.
                    double aci = sase.aciDerece();
                    Adim yonVeren = a.aci == Double.NEGATIVE_INFINITY ? sonrakiNokta(i, true) : null;
                    if (a.aci == Double.POSITIVE_INFINITY) aci = hedefeAci(x, y);
                    else if (!Double.isNaN(a.aci) && !Double.isInfinite(a.aci)) aci = a.aci + (cevir ? 180 : 0);
                    if (yonVeren != null) {
                        double gx = cevir ? -yonVeren.a : yonVeren.a;
                        double gy = cevir ? -yonVeren.b : yonVeren.b;
                        if (Double.isInfinite(yonVeren.aci)) aci = hedefeAci(gx, gy);
                        else if (!Double.isNaN(yonVeren.aci)) aci = yonVeren.aci + (cevir ? 180 : 0);
                    }
                    // Yola bak: V,x,y,Y ya da açı boş ve sıradaki Git "yola bak".
                    boolean yolaBak = a.yolaBak || (yonVeren != null && yonVeren.yolaBak);
                    gec(adi, x, y, aci, Math.hypot(nx - x, ny - y), a, yolaBak);
                    break;
                }
                case 'A':
                    ates(no, a.a);
                    break;
                case 'S':
                    shooterAcik = a.a >= 0.5;
                    break;
                case 'I':
                    if (atici != null && atici.intakeAcik() != (a.a >= 0.5)) {
                        atici.intakeAcKapa();
                    }
                    break;
                case 'F': {
                    boolean ac = a.a >= 0.5;
                    boolean paralel = a.paralelServo && i + 1 < plan.size() && plan.get(i + 1).tur == 'G';
                    if (flowerAyarla(no, ac) && !paralel) {
                        bekle(no + "Flower mek " + (ac ? "ACILIYOR" : "KAPANIYOR"),
                                flower.var() ? PcKontrol.flowerSure : 0);
                    }
                    break;
                }
                case 'B':
                    bekle(no + String.format("Bekle %.1f sn", a.a), a.a);
                    break;
                default:
                    break;
            }
        }

        sase.dur();
        if (atici != null) {
            atici.intakeKapat();
            atici.dur();
        }
        asama = String.format("BITTI (%.1f sn)", mac.seconds());
        rapor();
        kayit.bitir();   // durdurulsa da buraya gelinir; kalan bekleme kaydedilmez
        while (opModeIsActive()) {
            sensorGuncelle();
            rapor();
            sleep(50);
        }
    }

    private boolean flowerAyarla(String adim, boolean ac) {
        if (!ac) {
            sensorGuncelle();
            boolean konumHazir = baslangicKonumuDogrulandi && sase.pinpointHazir();
            if (!konumHazir || Saha.flowerKapatmaEngeli(sase.getX(), sase.getY(), sase.aciDerece())) {
                flowerUyarisi = adim + "FLOWER KAPATMA ATLANDI ("
                        + (konumHazir ? "Flower / Garden bolgesi" : "konum dogrulanamadi") + ")";
                kayit.olay(sase, atici, "FLOWER_KAPATMA_ENGELLENDI");
                return false;
            }
        }
        flower.ayarla(ac);
        kayit.olay(sase, atici, ac ? "FLOWER_ACIK" : "FLOWER_KAPALI");
        return true;
    }

    /** sase.guncelle() + Pinpoint'in en son ne zaman hazır olduğunu takip eder. */
    private void sensorGuncelle() {
        sase.guncelle();
        long simdi = System.nanoTime();
        double sure = sonAkimNs == 0 ? 0 : Math.min(0.1, (simdi - sonAkimNs) / 1e9);
        sonAkimNs = simdi;
        sase.akimKorumasiGuncelle(sure);
        if (sase.pinpointHazir()) {
            pinpointSayac.reset();
        }
    }

    /** Pinpoint kısa bir süreden uzun hazır değilse false (konum bilinmiyor). */
    private boolean pinpointSaglam() {
        if (pinpointSayac.seconds() < PINPOINT_HATA_SURESI_SN) {
            return true;
        }
        pinpointHatasi = "PINPOINT HAZIR DEGIL (" + sase.pinpoint.getDeviceStatus()
                + "): konuma gitme adimlari atlaniyor, atislar nisansiz";
        return false;
    }

    private String plan() {
        String p = PcKontrol.otoPlanlar[no - 1];
        return p == null ? "" : p;
    }

    /** Bu ittifak için başlangıç konumu (x, y, aci). */
    private double[] baslangic() {
        return cevir ? new double[]{-basX, -basY, basAci + 180} : new double[]{basX, basY, basAci};
    }

    /** Plan metnini adımlara ayırır; anlaşılmayan adımlar atlanır ve ekrana yazılır. */
    private void planiOku(String metin) {
        List<Adim> yeni = new ArrayList<Adim>();
        StringBuilder hatalar = new StringBuilder();
        ad = "";
        basX = Saha.RED_BASLANGIC_X;
        basY = Saha.RED_BASLANGIC_Y;
        basAci = Saha.RED_BASLANGIC_ACI;
        for (String parca : metin.split(";")) {
            String s = parca.trim();
            if (s.length() == 0) continue;
            String[] v = s.split(",");
            if (v.length == 0 || v[0].trim().length() == 0) {
                hatalar.append(" [").append(s).append(']');
                continue;
            }
            v[0] = v[0].trim();
            Adim a = new Adim();
            a.tur = Character.toUpperCase(v[0].charAt(0));
            a.metin = s;
            if (a.tur == 'N') {
                ad = v.length >= 2 ? v[1].trim() : "";
                continue;
            }
            try {
                if (a.tur == 'P' && v.length >= 3) {
                    basX = Math.max(-Saha.YARI_MM, Math.min(Saha.YARI_MM, Double.parseDouble(v[1])));
                    basY = Math.max(-Saha.YARI_MM, Math.min(Saha.YARI_MM, Double.parseDouble(v[2])));
                    basAci = v.length >= 4 ? Double.parseDouble(v[3]) : 0;
                    double[] yaslanmis = Saha.baslangicYasla(basX, basY, basAci);   // duvara ve çizgiye otur
                    basX = yaslanmis[0];
                    basY = yaslanmis[1];
                    continue;
                }
                if ((a.tur == 'G' || a.tur == 'V') && v.length >= 3) {
                    a.a = Double.parseDouble(v[1]);
                    a.b = Double.parseDouble(v[2]);
                    String aci = v.length >= 4 ? v[3].trim() : (a.tur == 'V' ? "" : "-");
                    if (a.tur == 'V' && aci.length() == 0) a.aci = Double.NEGATIVE_INFINITY;   // sıradakinin açısı
                    else if (aci.equalsIgnoreCase("Y")) {
                        a.yolaBak = true;
                        a.aci = Double.NaN;
                    } else if (aci.equalsIgnoreCase("H")) a.aci = Double.POSITIVE_INFINITY;
                    else if (aci.equals("-") || aci.length() == 0) a.aci = Double.NaN;
                    else a.aci = Double.parseDouble(aci);
                    a.a = Math.max(-Saha.YARI_MM, Math.min(Saha.YARI_MM, a.a));
                    a.b = Math.max(-Saha.YARI_MM, Math.min(Saha.YARI_MM, a.b));
                    if (v.length >= 7 && v[4].trim().equalsIgnoreCase("E")) {
                        a.egri = true;
                        a.kx = Math.max(-Saha.YARI_MM, Math.min(Saha.YARI_MM, Double.parseDouble(v[5])));
                        a.ky = Math.max(-Saha.YARI_MM, Math.min(Saha.YARI_MM, Double.parseDouble(v[6])));
                    }
                } else if ((a.tur == 'A' || a.tur == 'B' || a.tur == 'S' || a.tur == 'I' || a.tur == 'F') && v.length >= 2) {
                    a.a = Double.parseDouble(v[1]);
                    a.paralelServo = a.tur == 'F' && v.length >= 3 && v[2].trim().equalsIgnoreCase("P");
                    if (a.tur == 'A' || a.tur == 'B') a.a = Math.max(0, Math.min(30, a.a));
                } else {
                    hatalar.append(" [").append(s).append(']');
                    continue;
                }
            } catch (NumberFormatException e) {
                hatalar.append(" [").append(s).append(']');
                continue;
            }
            yeni.add(a);
        }
        plan = yeni;
        planHatalari = hatalar.length() == 0 ? "" : "ANLASILMAYAN ADIMLAR (atlanacak):" + hatalar;
        // Plan hangi ittifakın yarısına çizilmiş? Başlangıç sahanın sağ yarısındaysa (x > 0)
        // plan BLUE tarafına çizilmiştir. Bu otonomun ittifakı farklıysa plan saha merkezine göre
        // 180 derece çevrilir: plan nereye çizilirse çizilsin Red otonom Red tarafında, Blue otonom
        // Blue tarafında çalışır ve TeleOp gerçek konumu devralır. (Eskiden plan hep Red tarafına
        // çizilmiş sayılıyordu: Blue tarafına çizilen plan Red otonomda Blue noktasından çalışıyor,
        // ardından TeleOp sahanın diğer tarafındaymış gibi sürüyordu.)
        planMavide = basX > 0;
        cevir = mavi != planMavide;
    }

    /** Shooter ve intake komutları bekleme gerektirmez. */
    private char sonrakiDurakTuru(int i) {
        for (int k = i + 1; k < plan.size(); k++) {
            char tur = plan.get(k).tur;
            if (tur != 'S' && tur != 'I') return tur;
        }
        return '-';
    }

    /**
     * i. adımdan sonraki ilk nokta adımı (shooter / intake aç-kapa atlanır). Arada başka bir adım
     * (ateş, flower, bekleme) varsa null. sadeceGit: geçiş noktalarını da atla (açı için).
     */
    private Adim sonrakiNokta(int i, boolean sadeceGit) {
        for (int k = i + 1; k < plan.size(); k++) {
            Adim a = plan.get(k);
            if (a.tur == 'S' || a.tur == 'I') continue;
            if (a.tur == 'V' && sadeceGit) continue;
            return (a.tur == 'G' || a.tur == 'V') ? a : null;
        }
        return null;
    }

    /** Geçiş noktası: durmadan geçer (HedefSurucu.noktadanGec). */
    private void gec(String ad, double x, double y, double aciDerece, double sonrakiMm, Adim sekil, boolean yolaBak) {
        asama = ad;
        sensorGuncelle();
        if (!pinpointSaglam()) {
            asama = ad + " ATLANDI: Pinpoint hazir degil";
            sase.dur();
            rapor();
            return;
        }
        surucu.noktadanGec(sase, x, y, aciDerece, GECIS_YARICAP_MM, sonrakiMm);
        yolSekliVer(sekil, yolaBak);
        surucuyuCalistir(ad, false, x, y);
    }

    /** HedefSurucu ile bir noktaya gider; konumTolMm / aciTolDerece içinde (ya da orada takılınca) biter. */
    private void git(String ad, double x, double y, double aciDerece, double konumTolMm, double aciTolDerece,
                     Adim sekil, boolean yolaBak, boolean atisSirada) {
        asama = ad;
        sensorGuncelle();
        if (!pinpointSaglam()) {
            // Konum bilinmeden gidilirse robot rastgele bir yere sürülür: adımı atla.
            asama = ad + " ATLANDI: Pinpoint hazir degil";
            sase.dur();
            rapor();
            return;
        }
        surucu.noktayaGitGevsek(sase, x, y, aciDerece, konumTolMm, aciTolDerece);
        yolSekliVer(sekil, yolaBak);
        surucuyuCalistir(ad, atisSirada, x, y);
    }

    /** Adımdaki eğri (E,kx,ky) ve yola bakma bilgisini sürücüye verir (Blue'da kontrol noktası da çevrilir). */
    private void yolSekliVer(Adim sekil, boolean yolaBak) {
        boolean egri = sekil != null && sekil.egri;
        if (!egri && !yolaBak) {
            return;
        }
        double kx = egri ? (cevir ? -sekil.kx : sekil.kx) : 0;
        double ky = egri ? (cevir ? -sekil.ky : sekil.ky) : 0;
        surucu.yolSekli(egri, kx, ky, yolaBak);
    }

    /** Sürücü hareketi bitene kadar döngü; geçişte bitince motorlar durdurulmaz. */
    private void surucuyuCalistir(String ad, boolean atisSirada, double x, double y) {
        if (atisSirada) nisan.sifirla();
        dongu.reset();
        while (opModeIsActive() && surucu.aktif()) {
            double dt = dt();
            sensorGuncelle();
            if (!pinpointSaglam()) {
                surucu.iptal(sase, "IPTAL: Pinpoint hazir degil");
                asama = ad + " YARIDA KALDI: Pinpoint hazir degil";
                break;
            }
            double donus = Double.NaN;
            if (atisSirada && atici != null
                    && Math.hypot(x - sase.getX(), y - sase.getY()) <= RobotCekirdek.CANLI_NISAN_MM
                    && nisanNoktasi(sase.getX(), sase.getY()).aralikVar()) {
                donus = nisanDonusu(Math.toRadians(hedefeAci(sase.getX(), sase.getY())), dt, false, 1.0);
            }
            surucu.guncelle(sase, dt, donus);
            aticiGuncelle(dt);
            rapor();
        }
        surucu.iptal(sase, "IPTAL: otonom durdu");
    }

    /** Girişte geri, çıkışta ileri. Mekanizma kurtulana kadar yan hareket ve dönüş yok. */
    private boolean flowerDikSur(double x, double y, double aci, boolean cikis) {
        double yon = cikis ? 1 : -1;
        double cos = Math.cos(Math.toRadians(aci)), sin = Math.sin(Math.toRadians(aci));
        ElapsedTime sure = new ElapsedTime();
        asama = cikis ? "Flower dik cikis" : "Flower dik giris";
        dongu.reset();
        try {
            while (opModeIsActive() && sure.seconds() < 1.8) {
                sensorGuncelle();
                double dx = sase.getX() - x, dy = sase.getY() - y;
                double kalan = -yon * (dx * cos + dy * sin);
                double yan = dy * cos - dx * sin;
                double hata = Math.IEEEremainder(sase.aciDerece() - aci, 360);
                if (!sase.pinpointHazir() || !(Math.abs(yan) <= 25 && Math.abs(hata) <= 3
                        && kalan >= (cikis ? -65 : -15) && kalan <= 225)) return false;
                if (kalan <= (cikis ? 0 : 10)) {
                    return !cikis || !Saha.flowerKapatmaEngeli(sase.getX(), sase.getY(), sase.aciDerece());
                }
                double hiz = cikis ? 550 : Math.min(240, Math.sqrt(2 * 500 * kalan));
                sase.surRobot(yon * hiz / HedefSurucu.GUC_BASINA_HIZ_MM_SN, 0, 0, PcKontrol.odoIvme);
                aticiGuncelle(dt());
                rapor();
            }
            return false;
        } finally {
            sase.dur();
        }
    }

    private void bekle(String ad, double sn) {
        asama = ad;
        sase.dur();
        ElapsedTime t = new ElapsedTime();
        dongu.reset();
        while (opModeIsActive() && t.seconds() < sn) {
            double dt = dt();
            sensorGuncelle();
            aticiGuncelle(dt);
            rapor();
        }
    }

    /** Bulunduğu yerde konumu ve hive'a nişanı tutarak ateş eder. */
    private void ates(String no, double sure) {
        if (atici == null) {
            asama = no + "ATES ATLANDI: shooter yok (" + aticiHatasi + ")";
            return;
        }
        sensorGuncelle();
        double x = sase.getX(), y = sase.getY();
        boolean konumVar = sase.pinpointHazir();
        boolean icNoktaDenendi = false;
        double hx = mavi ? Saha.BLUE_HEDEF_X : Saha.RED_HEDEF_X;
        double hy = mavi ? Saha.BLUE_HEDEF_Y : Saha.RED_HEDEF_Y;
        ElapsedTime toplam = new ElapsedTime();
        ElapsedTime besleme = new ElapsedTime();
        boolean basladi = false;
        dongu.reset();
        nisan.sifirla();
        while (opModeIsActive()) {
            double dt = dt();
            sensorGuncelle();
            if (sase.pinpointHazir()) {
                if (!konumVar) {
                    // Pinpoint atış sırasında düzeldi: tutulacak konum şimdiki konum olsun.
                    x = sase.getX();
                    y = sase.getY();
                    konumVar = true;
                    nisan.sifirla();
                }
                double rx = sase.getX(), ry = sase.getY();
                HucreNisan.Nokta nokta = nisanNoktasi(rx, ry);
                if (!icNoktaDenendi && baslangicKonumuDogrulandi && (!nokta.aralikVar() || nisan.yenidenDene())
                        && Math.hypot(x - rx, y - ry) < 25) {
                    icNoktaDenendi = true;
                    double[] ic = Saha.icAtisNoktasi(rx, ry, hx, hy, ustYari, flower.acik(), nisan.yenidenDene());
                    if (ic != null) {
                        x = ic[0];
                        y = ic[1];
                        nisan.yeniBakis();
                        kayit.olay(sase, atici, "IC_ATIS_NOKTASI");
                    }
                }
                atici.atisMesafesiAyarla(girisMesafesi(rx, ry));
                konumuTut(x, y, Math.toRadians(hedefeAci(rx, ry)), dt);
                atici.hareketliAtis = nisan.hareketli;
            } else {
                // Eski konumla nişan alma veya besleme yapma.
                sase.dur();
                konumVar = false;
                nisan.sifirla();
                nisanHazir = false;
            }
            atici.guncelle(dt, true, true, false, true, nisanHazir);
            if (atici.besliyor() && !basladi) {
                basladi = true;
                besleme.reset();
            }
            if (basladi) {
                asama = String.format("%sATES: %.1f / %.1f sn", no, besleme.seconds(), sure);
                if (besleme.seconds() >= sure) {
                    break;
                }
            } else {
                asama = no + (nisanHazir ? "ATES: shooter hizi bekleniyor" : "ATES: hive'a donuluyor");
                if (toplam.seconds() > HAZIR_BEKLEME_SINIRI_SN) {
                    asama = no + "ATES ATLANDI: shooter hazir olmadi / nisan tutmadi";
                    break;
                }
            }
            rapor();
        }
        sase.dur();
        aticiGuncelle(dt());   // ateş biter; shooter plandaki S durumuna döner
    }

    private final NisanKontrol nisan = new NisanKontrol();

    private void konumuTut(double x, double y, double aciRad, double dt) {
        double h = sase.aciRad();
        double vx = sase.pinpoint.getVelX(DistanceUnit.MM);
        double vy = sase.pinpoint.getVelY(DistanceUnit.MM);
        double ux = PcKontrol.odoKp * (x - sase.getX()) - PcKontrol.odoKd * vx;
        double uy = PcKontrol.odoKp * (y - sase.getY()) - PcKontrol.odoKd * vy;
        double u = Math.hypot(ux, uy);
        if (u > TUTMA_GUC) {
            ux *= TUTMA_GUC / u;
            uy *= TUTMA_GUC / u;
        }
        double ileri = ux * Math.cos(h) + uy * Math.sin(h);
        double sola = -ux * Math.sin(h) + uy * Math.cos(h);

        double w = nisanDonusu(aciRad, dt, true, TUTMA_GUC);
        if (nisan.hareketli || Math.hypot(x - sase.getX(), y - sase.getY()) > 25) nisan.cikisBolgesi(sase.getX(), sase.getY(), vx, vy,
                mavi ? Saha.BLUE_HEDEF_X : Saha.RED_HEDEF_X, mavi ? Saha.BLUE_HEDEF_Y : Saha.RED_HEDEF_Y, ustYari);
        nisanHatasi = nisan.hata;
        nisanHazir = nisan.hazir;
        sase.surRobot(ileri, -sola, -w);   // surRobot: yan sağa (+), dönüş saat yönünde (+)
    }

    private double nisanDonusu(double aciRad, double dt, boolean kilit, double maxGuc) {
        double h = sase.aciRad();
        double hata = aciRad - h;
        while (hata > Math.PI) hata -= 2 * Math.PI;
        while (hata < -Math.PI) hata += 2 * Math.PI;
        boolean llAcik = limelight.acik();
        kameraGirdi.llHata = Double.NaN;
        kameraGirdi.llPoz = null;
        if (llAcik) {
            kameraGirdi.baglanti = true;
            kameraGirdi.shooter = true;
            limelight.izle(kameraGirdi, mavi);
        }
        double vh = sase.pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        return nisan.izle(nisanNoktasi(sase.getX(), sase.getY()), Math.toDegrees(hata),
                kameraGirdi, sase.getX(), sase.getY(), h, aciRad,
                sase.pinpoint.getVelX(DistanceUnit.MM), sase.pinpoint.getVelY(DistanceUnit.MM),
                kilit, vh, dt, maxGuc);
    }

    private void aticiGuncelle(double dt) {
        if (atici != null) {
            atici.guncelle(dt, shooterAcik, false, false, true, true);
        }
    }

    /**
     * (x, y)'deki robotun hive'a nişan alması için gereken açı (derece). Robot sahanın hangi
     * yarısındaysa (üst / alt) bu ittifakın hive'ındaki o yarımdaki hücrenin ağzında, bu
     * konumdan topun en rahat gireceği noktaya bakar (HucreNisan).
     */
    private double hedefeAci(double x, double y) {
        HucreNisan.Nokta n = nisanNoktasi(x, y);
        return Math.toDegrees(Math.atan2(n.y - y, n.x - x)) + RobotCekirdek.ATIS_YONU_DERECE;
    }

    /** (x, y)'deki robotun yarımındaki hücrenin ağzında en güvenli nişan noktası. */
    private HucreNisan.Nokta nisanNoktasi(double x, double y) {
        double hx = mavi ? Saha.BLUE_HEDEF_X : Saha.RED_HEDEF_X;
        double hy = mavi ? Saha.BLUE_HEDEF_Y : Saha.RED_HEDEF_Y;
        ustYari = Saha.ustYarida(y, ustYari);
        return hucreNisan.nokta(x, y, hx, hy, ustYari);
    }

    /**
     * (x, y)'deki robotun merkezinden o yarıdaki hücre girişine uzaklık (mm): RPM MESAFESİ
     * (nişan yönü değil, o HucreNisan'dan); nişan durumunu değiştirmez.
     */
    private double girisMesafesi(double x, double y) {
        double hx = mavi ? Saha.BLUE_HEDEF_X : Saha.RED_HEDEF_X;
        double hy = mavi ? Saha.BLUE_HEDEF_Y : Saha.RED_HEDEF_Y;
        double[] g = Saha.hucreGirisi(hx, hy, Saha.ustYarida(y, ustYari));
        return Math.hypot(g[0] - x, g[1] - y);
    }

    /** "Atislar : 3) 1145 mm -> 2900 RPM ..." (planlanan konumlara göre; ekranda görünür). */
    private String atisOzeti() {
        double enYuksek = PcKontrol.hedefRpm;
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < plan.size(); i++) {
            if (plan.get(i).tur != 'A') continue;
            double m = siradakiAtisMesafesi(i);
            String rpmler = String.format("%.0f", AtisTablosu.rpm(PcKontrol.hedefRpm, m));
            sb.append(sb.length() == 0 ? "Atislar  : " : "   ")
                    .append(String.format("%d) %.0f mm -> %s RPM%s", i + 1, m, rpmler,
                            AtisTablosu.cokYakin(enYuksek, m) ? " (COK YAKIN!)" : ""));
        }
        return sb.length() == 0 ? "" : sb.append('\n').toString();
    }

    /**
     * i. adımdan itibaren ilk ateş (A) adımının planlanan konumundan hücre girişine uzaklık (mm);
     * planlanan konum = o A'dan önceki son Git noktası (yoksa başlangıç). Sonra ateş yoksa -1.
     */
    private double siradakiAtisMesafesi(int i) {
        double[] b = baslangic();
        double x = b[0], y = b[1];
        for (int k = 0; k < plan.size(); k++) {
            Adim a = plan.get(k);
            if (a.tur == 'G' || a.tur == 'V') {
                x = cevir ? -a.a : a.a;
                y = cevir ? -a.b : a.b;
            } else if (a.tur == 'A' && k >= i) {
                return girisMesafesi(x, y);
            }
        }
        return -1;
    }

    private double dt() {
        double dt = Math.max(0.001, Math.min(dongu.seconds(), 0.1));
        dongu.reset();
        return dt;
    }

    /**
     * Ekran metni en fazla bu aralıkla yeniden kurulur (aşama değişince hemen). 2026-12-08:
     * hareket döngülerinde metin her döngü baştan yazılıyor, kontrol döngüsünü yavaşlatıyordu.
     */
    private static final long EKRAN_ARALIGI_MS = 100;
    private long sonEkranMs = 0;
    private String sonEkranAsama = null;

    private void rapor() {
        if (isStarted()) {
            sonX = sase.getX();
            sonY = sase.getY();
            sonAci = sase.aciDerece();
            sonZaman = System.currentTimeMillis();
            if (kayit != null) {
                kayit.ornek(sase, atici, asama);
            }
        }
        long simdiMs = System.currentTimeMillis();
        if (simdiMs - sonEkranMs < EKRAN_ARALIGI_MS && asama.equals(sonEkranAsama)) {
            return;
        }
        sonEkranMs = simdiMs;
        sonEkranAsama = asama;
        StringBuilder sb = new StringBuilder();
        sb.append(ittifak).append(" OTONOM ").append(no).append(ad.length() > 0 ? " (" + ad + ")" : "")
                .append(sadeceSurus ? "  [SADECE SURUS: shooter/intake/feeder/flower KAPALI]" : "")
                .append("   ").append(asama).append('\n');
        if (!sadeceSurus) sb.append("INIT D-pad yukari | ").append(limelight.acik() ? "ODO + LL" : limelight.durum()).append('\n');
        sb.append(String.format("Sure     : %.1f sn\n", isStarted() ? mac.seconds() : 0.0));
        sb.append(String.format("Konum    : X %.0f mm   Y %.0f mm   Aci %.1f derece   (Pinpoint %s)\n",
                sase.getX(), sase.getY(), sase.aciDerece(), sase.pinpoint.getDeviceStatus()));
        sb.append("Plan     : ");
        for (int i = 0; i < plan.size(); i++) {
            sb.append(i == 0 ? "" : "  ").append(i + 1).append(") ").append(plan.get(i).metin);
        }
        sb.append('\n');
        if (!sadeceSurus) {
            sb.append(atisOzeti());
        }
        if (planHatalari.length() > 0) {
            sb.append(planHatalari).append('\n');
        }
        if (pinpointHatasi.length() > 0) {
            sb.append("!!! ").append(pinpointHatasi).append(" !!!\n");
        }
        sb.append(surucu.durumSatiri(sase)).append('\n');
        if (asama.contains("ATES")) {
            HucreNisan.Nokta g = nisanNoktasi(sase.getX(), sase.getY());
            sb.append(String.format("Nisan    : %s hucre agzi (%.0f, %.0f), hata %+.1f derece -> %s\n",
                    g.y >= 0 ? "UST" : "ALT", g.x, g.y, nisanHatasi, nisan.durum));
            sb.append("           ").append(HucreNisan.ozet(g)).append('\n');
        }
        sb.append('\n');
        if (atici != null) {
            sb.append(atici.durumMetni());
        } else {
            sb.append("SHOOTER YOK: ").append(aticiHatasi).append('\n');
        }
        if (flower != null) {
            sb.append(flower.durumMetni()).append('\n');
            if (!flowerUyarisi.isEmpty()) sb.append(flowerUyarisi).append('\n');
        }
        if (kayit != null) {
            sb.append(kayit.durumSatiri()).append('\n');
        }
        sb.append(sase.akimKorumaDurumu()).append('\n');
        sb.append(sase.akim.durumSatiri()).append('\n');
        sb.append('\n').append(surucu.sonuc());
        String metin = sb.toString();
        telemetry.addLine(metin);
        telemetry.update();
        PcKontrol.durumYaz(metin);
    }
}
