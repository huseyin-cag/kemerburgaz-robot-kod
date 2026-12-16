package org.firstinspires.ftc.teamcode;

import android.content.SharedPreferences;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

public final class LlKonum {
    private final LlOlcum filtre = new LlOlcum();
    private final double[][] harita = new double[16][];
    private final double[][] toplam = new double[4][3];
    private final SharedPreferences prefs;
    private Limelight3A ll;
    private long durdu, kontrol, kilit, sonYaz;
    private double x0,y0,h0,yazX,yazY;
    private int kayit, onceki=-1;
    private boolean tut, hata, uygulandi;
    public String durum="Bekle", ids="", sonuc="";
    public int adet;

    public LlKonum(HardwareMap hw) {
        prefs=hw.appContext.getSharedPreferences("okeanos_ll_xyz_v1",0);
        for (int i=0;i<16;i++) {
            String k="id"+(i+30);
            if (prefs.contains(k+"z")) {
                harita[i]=new double[]{prefs.getFloat(k+"x",0),prefs.getFloat(k+"y",0),prefs.getFloat(k+"z",0)};
                adet++;
            }
        }
        try {
            ll=hw.get(Limelight3A.class,"limelight");
            ll.setPollRateHz(50);
            ll.start();
        } catch (RuntimeException e) { durum="limelight baglantisini kontrol et"; kapat(); }
    }
    public void kapat() {
        if(ll!=null) try {ll.stop();} catch(RuntimeException ignored) {}
        ll=null;
    }
    public void sifirla() { hata=false; uygulandi=false; kontrol=0; kes("Yeniden olc"); }
    private void kes(String s) { durum=s; filtre.kes(s); kayit=0; durdu=0; }

    // Yalniz test OpMode'unda. Robot bilinen saha isaretinde sabit durmali.
    private void ogret(double[][] an, int g, double rx, double ry, double h) {
        if(tut) {durum="Kayit tamam. A birak"; return;}
        for(int i=0;i<4;i++) {
            if(!LlOlcum.uygun(an[g+i])) {kayit=0; durum="A: 4 ID gerekli "+(30+g)+"-"+(33+g); return;}
            double[] v=LlOlcum.saha(an[g+i],h);
            v[0]+=rx; v[1]+=ry;
            if (!(Math.abs(v[0]-(g<8?-304.8:304.8))<500 && Math.abs(v[1])<950
                    && v[1]*ry>0)) {kayit=0; durum="Poz/eksen/olcek hatasi"; return;}
            for (int j=0;j<3;j++) {
                if(kayit>0 && Math.abs(toplam[i][j]/kayit-v[j])>30) {
                    kayit=0; durum="Olcum oynuyor"; return;
                }
                toplam[i][j]=(kayit==0?0:toplam[i][j])+v[j];
            }
        }
        durum="Ogreniyor "+(++kayit)+"/20";
        if(kayit<20) return;
        SharedPreferences.Editor e=prefs.edit();
        for(int i=0;i<4;i++) {
            String k="id"+(30+g+i);
            if(harita[g+i]==null) adet++;
            double[] v=harita[g+i]=new double[3];
            for(int j=0;j<3;j++) v[j]=toplam[i][j]/kayit;
            e.putFloat(k+"x",(float)v[0]).putFloat(k+"y",(float)v[1]).putFloat(k+"z",(float)v[2]);
        }
        e.apply(); tut=true; kayit=0; sonuc="Kaydedildi "+(30+g)+"-"+(33+g);
    }

    public void adim(GoBildaPinpointDriver p, boolean izin, boolean oto, int ogren,
                     double rx, double ry, double rh) {
        if(ll==null) return;
        try { oku(p,izin,oto,ogren,rx,ry,rh); }
        catch(RuntimeException e) {kes("LL hata "+e.getClass().getSimpleName()); kapat();}
    }
    private void oku(GoBildaPinpointDriver p, boolean izin, boolean oto, int ogren,
                     double rx, double ry, double rh) {
        long ms=System.nanoTime()/1000000L;
        if(ogren!=onceki) {kes("Mod degisti"); tut=false; onceki=ogren;}
        if(hata) {durum="Yazma durdu. Pozu kontrol et"; return;}
        if(p.getDeviceStatus()!=GoBildaPinpointDriver.DeviceStatus.READY) {kes("Pinpoint bekle"); return;}
        double x=p.getPosX(DistanceUnit.MM), y=p.getPosY(DistanceUnit.MM);
        double h=p.getHeading(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES);
        if(kontrol!=0) {
            if(Math.hypot(x-yazX,y-yazY)<20) {kontrol=0; sonuc="XY dogrulandi";}
            else if(ms-kontrol>400) {hata=true; sonuc="XY dogrulanamadi";}
            return;
        }
        double hiz=Math.hypot(p.getVelX(DistanceUnit.MM),p.getVelY(DistanceUnit.MM));
        if(hiz>70) uygulandi=false;
        if(!izin || ms<kilit) {kes("Bekle"); return;}
        if(!(hiz<25 && Math.abs(p.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES))<3
                && Math.abs(x)<2200 && Math.abs(y)<2200 && Math.abs(h)<10000)) {
            kes("Robot durmali"); return;
        }
        if(durdu==0 || Math.hypot(x-x0,y-y0)>8 || Math.abs(Math.IEEEremainder(h-h0,360))>0.8) {
            kes("Sabitleniyor"); durdu=ms; x0=x; y0=y; h0=h;
        }
        if(ms-durdu<350) return;
        LLResult r=ll.getLatestResult();
        if(r==null || !r.isValid() || r.getPipelineIndex()!=0) {ids=""; kes("P0 / hedef yok"); return;}
        double yas=r.getStaleness()+r.getCaptureLatency()+r.getTargetingLatency();
        if(!filtre.yeni(r.getTimestamp(),ms,yas)) {
            if(!(yas>=0 && yas<140) || !(r.getTimestamp()>0)) kes("Eski/gecersiz kare");
            return;
        }
        double[][] an=new double[16][];
        StringBuilder liste=new StringBuilder();
        for(LLResultTypes.FiducialResult f:r.getFiducialResults()) {
            int i=f.getFiducialId()-30;
            if(i<0 || i>=16) continue;
            liste.append(i+30).append(' ');
            if(f.getTargetPoseRobotSpace()==null) continue;
            Position v=f.getTargetPoseRobotSpace().getPosition().toUnit(DistanceUnit.MM);
            an[i]=new double[]{v.x,v.y,v.z};
        }
        ids=liste.toString();
        if(ogren>=0) {ogret(an,ogren,rx,ry,rh); return;}
        boolean hazir=filtre.hesapla(harita,an,h,ms);
        durum=filtre.neden;
        if(!hazir) return;
        double fark=Math.hypot(filtre.x-x,filtre.y-y);
        durum=String.format("Kamera %.0f %.0f | fark %.0f mm",filtre.x,filtre.y,fark);
        if(fark>250) durum+=" RED";
        if(!oto || uygulandi || !LlOlcum.yazilabilir(fark)) return;
        if(sonYaz!=0 && ms-sonYaz<3000) return;
        yazX=filtre.x; yazY=filtre.y;
        p.setPosition(new org.firstinspires.ftc.robotcore.external.navigation.Pose2D(
            DistanceUnit.MM,yazX,yazY,org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES,h));
        uygulandi=true; kontrol=sonYaz=ms; kilit=ms+1000; sonuc=String.format("XY %.0f mm yazildi",fark);
        kes("Dogrulaniyor");
    }
}
