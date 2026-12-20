package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.*;
import com.qualcomm.robotcore.eventloop.opmode.*;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import java.io.*;
import java.util.Arrays;
import java.util.Locale;

/** Antrenman OpMode'u. Süre sınırı olan maç otonomundan bağımsız çalışır. */
@TeleOp(name="LL Rota - RED 34-37", group="Test")
public class LlRota extends OpMode {
    // +1 temel rota (34-37), -1 Y eksenindeki işareti ters çevrilen rota (30-33).
    private final int yon, ilkId;
    private final String etiket;
    // Başlangıç ve ölçüm öncesi geçişler mm, derece. Ara noktalarda tag aranmaz.
    protected double[] baslangic;
    protected double[][] yaklasma=new double[0][];
    private int gecis;
    protected String kurulum() {
        return "RED "+etiket+" x=-304.8 y="+(-1400*yon)+" aci="+(90*yon)+" | arka duvar 200 mm";
    }

    public LlRota() { this(false); }

    protected LlRota(boolean ust) {
        yon=ust ? -1 : 1;
        ilkId=ust ? 30 : 34;
        baslangic=new double[]{Saha.RED_HEDEF_X,-1400*yon,90*yon};
        etiket=ilkId+"-"+(ilkId+3);
    }

    // Başlangıca göre yatay ofset, saha Y, hedefe göre açı (derece). Son dört durak doğrulama.
    static final double[][] YOL={
        {0,-1400,0},{-350,-1350,10},{-800,-1390,-8},{-640,-1140,6},
        {-380,-1000,-10},{0,-900,0},{300,-1000,10},{610,-1150,-6},
        {800,-1390,8},{400,-1350,-10},{60,-1220,9},{-220,-1100,-9},
        {-490,-1230,3},{0,-1040,-4},{490,-1230,2},{0,-1400,0}
    };
    static final int EGITIM=12, N=21;
    private final KameraMontaj m=new KameraMontaj();
    private final double[][] durak=new double[YOL.length][];
    private final double[][] seri=new double[N][LlSahaPoz.BOY];
    private Sase sase;
    private Limelight3A ll;
    private BufferedWriter log;
    private int adim,kare;
    private final DonusPid donusPid=new DonusPid();
    private boolean yakinDurus;
    private long bas,son,sabit,ilerleme,sonKare,sonYazma;
    private double enIyi=Double.POSITIVE_INFINITY,damga=-1,px,py,ph;
    private boolean bitti, kabul, yazildi;
    private String mesaj="INIT", sonuc="", dosya="";
    private long simdi(){ return System.nanoTime()/1000000L; }

    static double[] hedef(int i, int yon) {
        double x=Saha.RED_HEDEF_X+YOL[i][0], y=YOL[i][1];
        double h=i==0 || i==YOL.length-1 ? Math.PI/2 :
                Math.atan2(LlSahaPoz.Y-y,LlSahaPoz.X-x)+Math.toRadians(YOL[i][2]);
        return new double[]{x,yon*y,yon*h};
    }

    @Override public void init(){
        ll=hardwareMap.get(Limelight3A.class,"limelight");
        sase=new Sase(hardwareMap,true);
        sase.sifirlaVeKalibreEt();
        ll.start();
        ll.pipelineSwitch(0);
    }

    @Override public void init_loop(){
        sase.guncelle();
        telemetry.addLine(kurulum());
        telemetry.addLine("START + A: otomatik hareket | B veya cubuk: iptal");
        telemetry.addData("Pinpoint / LL", "%b / %b",sase.pinpointHazir(),ll.isConnected());
    }

    @Override public void start(){
        sase.guncelle();
        if(!sase.pinpointHazir() || !ll.isConnected()){ bitir("Sensor hazir degil"); return; }
        sase.konumYaz(baslangic[0],baslangic[1],baslangic[2]);
        sonYazma=simdi();
        mesaj="Robot sabit ve alan bosken A ile baslat";
    }

    private void baslat(long t) throws IOException {
        File dir=MacKaydi.KLASOR;
        if(!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Klasor");
        dosya="LLRota_"+etiket+"_"+System.currentTimeMillis()+".csv";
        File f=new File(dir,dosya);
        if(!f.createNewFile()) throw new IOException("Dosya mevcut");
        log=new BufferedWriter(new FileWriter(f));
        log.write("step,validation,ms,odo_x_mm,odo_y_mm,h_rad,cx,cy,cz");
        for(int i=ilkId;i<ilkId+4;i++) log.write(",x"+i+",y"+i+",z"+i);
        log.write("\n");
        son=bas=ilerleme=t;
    }

    private void bitir(String neden){
        bitti=true;
        mesaj=neden;
        if(sase!=null) sase.dur();
        if(log!=null) try { log.close(); } catch(IOException e){ mesaj+=" | CSV hatasi"; }
        log=null;
    }

    private boolean iptal(){
        return gamepad1.b || gamepad1.circle || Math.hypot(gamepad1.left_stick_x,gamepad1.left_stick_y)>.12
                || Math.abs(gamepad1.right_stick_x)>.12;
    }

    @Override public void loop(){
        try {
            if(!bitti) {
                sase.guncelle();
                if(iptal()) bitir("Surucu iptal etti");
                else if(!sase.pinpointHazir() || !ll.isConnected()) bitir("Sensor kaybi");
                else if(log!=null) ilerle(simdi());
                else if(Math.hypot(sase.getX()-baslangic[0],sase.getY()-baslangic[1])>10 ||
                        Math.abs(LlSahaPoz.fark(sase.aciRad(),Math.toRadians(baslangic[2])))>.02) {
                    if(simdi()-sonYazma>200) {
                        sase.konumYaz(baslangic[0],baslangic[1],baslangic[2]);
                        sonYazma=simdi();
                    }
                    mesaj="Pinpoint baslangici bekleniyor";
                } else {
                    mesaj="Alan bosken A ile baslat";
                    if(gamepad1.aWasPressed() | gamepad1.crossWasPressed()) baslat(simdi());
                }
            } else if(kabul && !yazildi && gamepad1.yWasPressed()){
                yazildi=hardwareMap.appContext.getSharedPreferences("okeanos_ll",0).edit()
                        .putString("montaj1",Arrays.toString(m.ayar)).commit();
                mesaj=yazildi?"Kaydedildi":"Kayit hatasi";
            }
        } catch(Exception e){ kabul=false; bitir("Hata "+e.toString()); }
        telemetry.addLine(mesaj);
        telemetry.addLine(sonuc);
        telemetry.addLine(dosya);
        PcKontrol.durumYaz("LL Rota "+(adim<YOL.length?adim+1:adim)+"/16 | "+mesaj+"\n"+sonuc+"\n"+dosya);
    }

    private void ilerle(long t) throws IOException {
        double x=sase.getX(), y=sase.getY(), h=sase.aciRad();
        boolean giris=gecis<yaklasma.length;
        boolean olcumAlani=Math.abs(x-Saha.RED_HEDEF_X)<875 && yon*y>=-1450 && yon*y<=-830;
        boolean koridor=gecis==0 ? x>=baslangic[0]-30 && x<-1040 && y>=1080 && y<=baslangic[1]+30
                : x>=-1430 && x<=-200 && y>=1060 && y<=1450;
        if(!(giris ? koridor : olcumAlani) || !Double.isFinite(h)
                || t-son>300 || t-bas>12000){
            bitir("Alan / zaman siniri");
            return;
        }
        double dt=Math.max(.001,(t-son)/1000.0);
        sase.akimKorumasiGuncelle(dt);
        son=t;
        double[] hedef=giris ? yaklasma[gecis] : hedef(adim,yon);
        double hedefAci=giris ? Math.toRadians(hedef[2]) : hedef[2];
        double dx=hedef[0]-x,dy=hedef[1]-y,dh=LlSahaPoz.fark(hedefAci,h);
        double d=Math.hypot(dx,dy);
        if(d>730 || Math.abs(dh)>1.4){ bitir("Poz sicramasi"); return; }
        double derece=Math.toDegrees(dh);
        double vh=sase.pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        double hiz=Math.hypot(sase.pinpoint.getVelX(DistanceUnit.MM),sase.pinpoint.getVelY(DistanceUnit.MM));
        if(!Double.isFinite(vh) || !Double.isFinite(hiz)){bitir("Hiz olcumu gecersiz");return;}
        boolean yakin=d<=55 && Math.abs(derece)<=4;
        if(!yakin) yakinDurus=false;
        if(!yakinDurus && (d>22 || Math.abs(derece)>2)){
            if(adim==0 && yaklasma.length==0){bitir("Baslangici tekrar kur");return;}
            if(sabit!=0) { ilerleme=t; enIyi=Double.POSITIVE_INFINITY; }
            sabit=0; kare=0;
            double kalan=d+180*Math.abs(dh);
            if(kalan<enIyi-5){ enIyi=kalan; ilerleme=t; }
            // Yakında milimetrik hedefi kovma. Ölçüm gerçek, durmuş Pinpoint pozuyla yapılır.
            if(yakin && t-ilerleme>450) {
                yakinDurus=true;
            } else {
                String hata=Math.round(d)+" mm / "+Math.round(derece)+" derece";
                if(t-ilerleme>1800){bitir("Ilerleme yok: "+hata+" | hiz "+Math.round(hiz)+" mm/sn");return;}
                double w=donusPid.hesapla(derece,vh,dt,2,.12);
                sase.beklemeKonumunuTut(hedef[0],hedef[1],-w,giris?.16:.21);
                mesaj=(giris ? "Kose cikisi "+(gecis+1)+"/"+yaklasma.length : "Gidis "+(adim+1)+"/16")+" | "+hata+" | B iptal";
                return;
            }
        }
        if(adim>0 || yaklasma.length>0) yakinDurus=true;
        sase.dur();
        if(hiz>20 || Math.abs(vh)>3){sabit=0; kare=0; mesaj="Yavasliyor"; return;}
        if(sabit==0 || Math.hypot(x-px,y-py)>4 || Math.abs(LlSahaPoz.fark(h,ph))>.006){
            sabit=t; px=x; py=y; ph=h; kare=0;
        }
        if(t-sabit<450){mesaj="Sabitleniyor";return;}
        if(giris) {
            gecis++;
            yeniHedef(t);
            return;
        }
        mesaj="Durak "+(adim+1)+"/16 | ID "+etiket+" | "+kare+"/"+N;
        LLResult r=ll.getLatestResult();
        if(r==null || !r.isValid() || r.getPipelineIndex()!=0 || !(r.getTimestamp()>damga)
                || !(r.getStaleness()+r.getCaptureLatency()+r.getTargetingLatency()<=140)) return;
        damga=r.getTimestamp();
        double[] v=seri[kare];
        Arrays.fill(v,0);
        v[0]=x; v[1]=y; v[2]=h;
        int mask=0;
        for(LLResultTypes.FiducialResult f:r.getFiducialResults()){
            int i=f.getFiducialId()-ilkId;
            if(i<0 || i>3 || f.getTargetPoseCameraSpace()==null) continue;
            Position p=f.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.MM);
            if(!(p.z>250 && p.z<3000 && Math.abs(p.x)<1800 && Math.abs(p.y)<1800)) continue;
            mask|=1<<i;
            v[6+i*3]=p.x; v[7+i*3]=p.y; v[8+i*3]=p.z;
        }
        if(mask!=15) {
            mesaj="ID "+etiket+": "+Integer.bitCount(mask)+"/4 gorunuyor | durak "+(adim+1);
            return;
        }
        for(int i=0;i<12;i++) v[3+i%3]+=v[6+i]/4;
        if(t-sonKare>350 && kare>0) {
            kare=0;
            System.arraycopy(v,0,seri[0],0,v.length);
        }
        sonKare=t;
        log.write((adim+1)+","+(adim>=EGITIM?1:0)+","+t);
        for(double a:v) log.write(","+a);
        log.newLine();
        if(++kare<N) return;
        log.flush();
        double[] dizi=LlSahaPoz.medyan(seri,N);
        int temiz=0;
        for(double[] a:seri) {
            double sapma=0;
            for(int j=6;j<a.length;j++) sapma=Math.max(sapma,Math.abs(a[j]-dizi[j]));
            if(sapma<35) temiz++;
        }
        kare=0;
        if(temiz<16) return;
        durak[adim]=dizi;
        if(adim<EGITIM) m.durak.add(dizi);
        if(++adim==YOL.length){ degerlendir(); return; }
        yeniHedef(t);
    }

    private void yeniHedef(long t) {
        donusPid.sifirla();
        yakinDurus=false;
        bas=ilerleme=t;
        sabit=0;
        enIyi=Double.POSITIVE_INFINITY;
    }

    private void degerlendir() throws IOException {
        m.hesapla(LlSahaPoz.Z);
        sonuc=m.durum.replace("Y: kaydet","Montaj");
        if(!m.uygun){bitir("Montaj reddedildi");return;}
        double konum=0,aci=0;
        File rapor=new File(MacKaydi.KLASOR,dosya.replace(".csv","_poz.csv"));
        boolean tam=true;
        try(BufferedWriter out=new BufferedWriter(new FileWriter(rapor))) {
            out.write("step,validation,odo_x,odo_y,odo_deg,ll_x,ll_y,ll_deg,error_mm,error_deg,forward_mm,left_mm,height_mm,yaw_deg,pitch_deg,roll_deg\n");
            for(int i=0;i<durak.length;i++){
                double[] d=durak[i], p=LlSahaPoz.poz(m.ayar,d,yon);
                boolean test=i>=EGITIM;
                out.write((i+1)+","+(test?1:0)+","+d[0]+","+d[1]+","+Math.toDegrees(d[2]));
                if(p==null) {
                    out.write(",,,,,");
                    if(test) tam=false;
                } else {
                    double mm=Math.hypot(p[0]-d[0],p[1]-d[1]);
                    double derece=Math.abs(Math.toDegrees(LlSahaPoz.fark(p[2],d[2])));
                    out.write(","+p[0]+","+p[1]+","+Math.toDegrees(p[2])+","+mm+","+derece);
                    if(test) {
                        konum=Math.max(konum,mm);
                        aci=Math.max(aci,derece);
                    }
                }
                for(int k=0;k<6;k++) out.write(","+(k<3 ? m.ayar[k] : Math.toDegrees(m.ayar[k])));
                out.newLine();
            }
        }
        if(!tam){bitir("Etiket geometrisi uyusmuyor");return;}
        sonuc+=String.format(Locale.US,"\n4 test maks %.1f mm / %.2f derece",konum,aci);
        kabul=konum<=60 && aci<=3;
        bitir(kabul?"Y ile montaji kaydet":"Poz hatasi yuksek");
    }

    @Override public void stop(){
        bitir("STOP");
        if(ll!=null) ll.stop();
        if(sase!=null) sase.akim.kapat();
    }
}
