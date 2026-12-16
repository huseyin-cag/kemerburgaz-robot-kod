package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.*;

public final class BioKamera {
    private Limelight3A ll;
    private final BioPoz poz=new BioPoz();
    private long sabit, kontrol, sonYaz, sonDeneme;
    private double x0,y0,h0,tx,ty,th;
    private boolean yazildi,kilit;
    public String durum="Baslatiliyor", son="";
    private final double[][] veri=new double[16][];
    public BioKamera(HardwareMap hw){
        try {
            ll=hw.tryGet(Limelight3A.class,"limelight");
            if(ll==null){durum="Kamera yok";return;}
            ll.setPollRateHz(50);ll.start();
        }catch(RuntimeException e){durum="Kamera baslatilamadi";kapat();}
    }
    public void kapat(){
        if(ll!=null)try{ll.stop();}catch(RuntimeException ignored){}
        ll=null;
    }
    public void sifirla(){poz.unut();sabit=kontrol=0;yazildi=kilit=false;son="";}
    public void adim(Sase s,boolean izin,boolean oto){
        if(ll==null)return;
        try{oku(s,izin,oto);}catch(RuntimeException e){
            durum="LL durdu "+e.getClass().getSimpleName();kapat();
        }
    }
    private void bekle(String neden){sabit=0;poz.kes(neden);durum=neden;}
    private void oku(Sase s,boolean izin,boolean oto){
        long ms=System.nanoTime()/1000000L;
        if(kilit){durum="Yazma kilitli";return;}
        if(!s.pinpointHazir()){bekle("Pinpoint bekle");return;}
        double x=s.getX(),y=s.getY(),h=s.aciDerece();
        if(kontrol!=0){
            if(Math.hypot(x-tx,y-ty)<20 && Math.abs(BioPoz.fark(h-th))<0.8){
                kontrol=0;son="Pinpoint geri okundu";
            }else if(ms-kontrol>400){kilit=true;son="Yazma dogrulanamadi";}
            return;
        }
        double hiz=Math.hypot(s.pinpoint.getVelX(DistanceUnit.MM),s.pinpoint.getVelY(DistanceUnit.MM));
        double don=Math.abs(s.pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
        if(hiz>75||don>12)yazildi=false;
        if(!izin || !(hiz<22 && don<2.5)){bekle("Durgun an bekle");return;}
        if(sabit==0 || Math.hypot(x-x0,y-y0)>7||Math.abs(BioPoz.fark(h-h0))>0.6){
            bekle("Sabitleniyor");sabit=ms;x0=x;y0=y;h0=h;
        }
        if(ms-sabit<300 || ms-sonDeneme<18)return;
        sonDeneme=ms;
        LLResult r=ll.getLatestResult();
        if(r==null||r.getPipelineIndex()!=0||!r.isValid()){poz.kes("P0 / hedef yok");durum=poz.durum;return;}
        java.util.Arrays.fill(veri,null);
        for(LLResultTypes.FiducialResult f:r.getFiducialResults()){
            int i=f.getFiducialId()-30;
            if(i<0 || i>=16 || f.getTargetPoseCameraSpace()==null)continue;
            Position v=f.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.MM);
            veri[i]=new double[]{v.x,v.y,v.z};
        }
        poz.ekle(ms,r.getTimestamp(),r.getStaleness()+r.getCaptureLatency()+r.getTargetingLatency(),veri,x,y,h);
        durum=poz.durum;
        if(!poz.yaz)return;
        son=durum;
        if(!oto||yazildi||(sonYaz!=0&&ms-sonYaz<3000))return;
        tx=poz.x;ty=poz.y;th=poz.h;
        s.konumYaz(tx,ty,th);
        yazildi=true;kontrol=sonYaz=ms;
        bekle("Geri okuma");son=String.format("X%.0f Y%.0f H%.1f",tx,ty,th);
    }
}
