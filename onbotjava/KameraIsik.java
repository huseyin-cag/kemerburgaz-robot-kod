package org.firstinspires.ftc.teamcode;

import java.net.HttpURLConnection;
import java.net.URL;
import java.io.*;
import org.json.JSONObject;
import com.qualcomm.hardware.limelightvision.*;

/** Pipeline 0. Geçici denemeler sonunda eski ayar geri gelir. Y ile en iyi değer yazılır. */
final class KameraIsik {
    private final Limelight3A kamera;
    private static final String API="http://172.29.0.1:5807/";
    volatile String durum="X: sabit dururken pozlama tara";
    volatile boolean mesgul, iptal;
    private volatile double secim;
    private String anahtar;
    private double eski;
    KameraIsik(Limelight3A kamera) { this.kamera=kamera; }

    private String istek(String yol, String veri) throws Exception {
        HttpURLConnection c=(HttpURLConnection)new URL(API+yol).openConnection();
        c.setConnectTimeout(800);
        c.setReadTimeout(1000);
        try {
            if (veri!=null) {
                c.setDoOutput(true);
                c.setRequestProperty("Content-Type","application/json");
                try(OutputStream o=c.getOutputStream()){o.write(veri.getBytes("UTF-8"));}
            }
            if(c.getResponseCode()/100!=2) throw new IOException("HTTP "+c.getResponseCode());
            StringBuilder s=new StringBuilder();
            try(BufferedReader r=new BufferedReader(new InputStreamReader(c.getInputStream(),"UTF-8"))){
                String satir;
                while((satir=r.readLine())!=null) s.append(satir);
            }
            return s.toString();
        } finally { c.disconnect(); }
    }

    private JSONObject oku() throws Exception {
        return new JSONObject(istek("pipeline-atindex?index=0",null));
    }

    private void uygula(double deger,boolean kalici) throws Exception {
        LLResult r=kamera.getLatestResult();
        if(!iptal && (r==null || r.getPipelineIndex()!=0)) throw new IOException("Pipeline 0 gerekli");
        istek("update-pipeline?flush="+(kalici?1:0),new JSONObject().put(anahtar,deger).toString());
    }

    private double puan(int grup) throws Exception {
        Thread.sleep(300);
        double damga=-1, toplam=0, once=Double.NaN;
        int n=0;
        long son=System.nanoTime()+900000000L;
        while(!iptal && System.nanoTime()<son && n<18){
            Thread.sleep(15);
            LLResult r=kamera.getLatestResult();
            if(r==null || r.getPipelineIndex()!=0 || r.getTimestamp()<=damga || r.getStaleness()>140) continue;
            damga=r.getTimestamp();
            n++;
            if(!r.isValid()) continue;
            if(grup<0) {
                for(int id=30;id<=42;id+=4) {
                    if(LlOtoKalibrasyon.merkez(r,id)!=null) {
                        grup=id;
                        break;
                    }
                }
            }
            if(grup<0) continue;
            double[] v=LlOtoKalibrasyon.merkez(r,grup);
            if(v==null) continue;
            double fark=Double.isNaN(once)?0:Math.abs(v[5]-once);
            toplam+=1/(1+fark/30);
            once=v[5];
        }
        return n<6 ? 0 : toplam/n;
    }

    private void tara(int grup) throws Exception {
        secim=0;
        JSONObject p=oku();
        anahtar=null;
        java.util.Iterator<String> keys=p.keys();
        while(keys.hasNext()){
            String k=keys.next();
            if(k.equalsIgnoreCase("exposure") || k.equalsIgnoreCase("exposure_time")) anahtar=k;
        }
        if(anahtar==null || !(p.optDouble(anahtar)>0)) throw new IOException("P0 sayisal exposure alani yok");
        eski=p.getDouble(anahtar);
        double enIyi=0, aday=0;
        try {
            for(double oran:new double[]{1,.5,.75,1.25,1.5}){
                if(iptal) return;
                double deger=eski*oran;
                if(eski>=4 && eski==Math.rint(eski)) deger=Math.round(deger);
                durum="Sabit dur | pozlama "+deger;
                uygula(deger,false);
                double skor=puan(grup);
                if(skor>enIyi+.015){enIyi=skor;aday=deger;}
            }
        } finally { uygula(eski,false); }
        if(iptal || enIyi<.6) throw new IOException("Tarama gecersiz, X ile tekrarla");
        secim=aday;
        durum="Pozlama "+eski+" -> "+aday+" | skor "+Math.round(enIyi*100)+" | Y: kaydet";
    }

    void baslat(final int grup,final boolean kaydet) {
        if(mesgul || (kaydet && secim<=0)) return;
        iptal=false;
        mesgul=true;
        new Thread(new Runnable(){
            public void run(){
                try {
                    if(!kaydet) tara(grup);
                    else {
                        if(oku().getDouble(anahtar)!=eski) throw new IOException("P0 degisti, tekrar tara");
                        if(iptal) return;
                        uygula(secim,true);
                        if(Math.abs(oku().getDouble(anahtar)-secim)>.001) throw new IOException("Pozlama yazimi dogrulanamadi");
                        durum="P0 pozlama kaydedildi: "+secim;
                        secim=0;
                    }
                } catch(Exception e){ durum="Isik: "+e.getMessage(); }
                finally { if(iptal) durum="Tarama iptal"; mesgul=false; }
            }
        },"LL-pozlama").start();
    }
}
