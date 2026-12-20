package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.*;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import java.util.Arrays;

@TeleOp(name="LL Oto Kalibrasyon", group="Test")
public class LlOtoKalibrasyon extends OpMode {
    private Sase sase;
    private Limelight3A kamera;
    private KameraIsik isik;
    private final KameraMontaj montaj = new KameraMontaj();
    private final double[] ort = new double[6];
    private int grup = -1, kare;
    private double seviye = 905.3, damga = -1, x, y, h;
    private long sabit, son;
    private String mesaj = "Ayni hucreyi gorerek dur";
    private boolean tarandi, silindi;

    @Override public void init() {
        kamera = hardwareMap.tryGet(Limelight3A.class,"limelight");
        if(kamera==null) {
            java.util.List<Limelight3A> liste=hardwareMap.getAll(Limelight3A.class);
            if(liste.size()!=1) throw new IllegalStateException("Limelight donanim adini kontrol et");
            kamera=liste.get(0);
        }
        sase = new Sase(hardwareMap);
        sase.sifirlaVeKalibreEt();
        kamera.setPollRateHz(50);
        kamera.start();
        kamera.pipelineSwitch(0);
        isik = new KameraIsik(kamera);
    }

    @Override public void init_loop() {
        sase.guncelle();
        telemetry.addLine(sase.pinpointHazir() ? "Pinpoint hazir | START" : "Hareketsiz bekle");
    }

    // Sabit bir dört etiketli sıranın simetrik çiftlerini kullan.
    static double[] merkez(LLResult r, int ilk) {
        Position[] v = new Position[4];
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int i = f.getFiducialId() - ilk;
            if (i<0 || i>=4 || f.getTargetPoseCameraSpace()==null) continue;
            Position p=f.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.MM);
            if (p.z>100 && p.z<5000 && Math.abs(p.x)<4000 && Math.abs(p.y)<4000) v[i]=p;
        }
        return KameraMontaj.ortalama(v,0);
    }

    private void durak(long simdi) {
        sabit=simdi;
        x=sase.getX();
        y=sase.getY();
        h=sase.aciRad();
        kare=0;
    }

    private boolean kaydiVar() {
        for(double[] d:montaj.durak) {
            if(Math.hypot(x-d[0],y-d[1])<120 && Math.abs(Math.IEEEremainder(h-d[2],2*Math.PI))<.14) return true;
        }
        return false;
    }

    private void olc(long simdi) {
        if(kaydiVar() || montaj.durak.size()>=32) {
            mesaj="Yeni noktaya sur";
            return;
        }
        LLResult r=kamera.getLatestResult();
        if(r==null || !kamera.isConnected() || !r.isValid() || r.getPipelineIndex()!=0 ||
                !(r.getTimestamp()>0 && r.getStaleness()+r.getCaptureLatency()+r.getTargetingLatency()<=140)) {
            mesaj="P0 | taze AprilTag bekleniyor";
            kare=0;
            return;
        }
        if(damga==r.getTimestamp()) return;
        damga=r.getTimestamp();
        double[] v=null;
        int id=grup;
        for(int i=30;i<=42;i+=4) {
            if(grup>=0 && grup!=i) continue;
            double[] aday=merkez(r,i);
            if(aday!=null && (v==null || Math.abs(aday[3]/aday[5])<Math.abs(v[3]/v[5]))) {
                v=aday;
                id=i;
            }
        }
        if(v==null) {
            mesaj="Ayni siradan simetrik etiket cifti gerekli";
            kare=0;
            return;
        }
        grup=id;
        if(simdi-son>160000000L) kare=0;
        son=simdi;
        for(int i=3;i<6;i++) if(Math.abs(v[i]-ort[i])>50) kare=0;
        for(int i=3;i<6;i++) ort[i]+=(v[i]-ort[i])/(kare+1);
        kare++;
        mesaj="Sabit bekle "+kare+"/12";
        if(kare<12) return;
        ort[0]=x; ort[1]=y; ort[2]=h;
        montaj.durak.add(ort.clone());
        montaj.hesapla(seviye);
        kare=0;
        gamepad1.rumble(120);
        if(!tarandi) {
            tarandi=true;
            isik.baslat(grup,false);
        }
    }

    private double kol(double v) { return Math.abs(v)<.08 ? 0 : .35*v; }

    @Override public void loop() {
        sase.guncelle();
        long simdi=System.nanoTime();
        double ileri=kol(-gamepad1.left_stick_y), sag=kol(gamepad1.left_stick_x), don=kol(gamepad1.right_stick_x);
        boolean hareket=ileri!=0 || sag!=0 || don!=0;
        if(!sase.pinpointHazir() || isik.mesgul) {
            sase.dur();
            durak(simdi);
            if(hareket) isik.iptal=true;
            mesaj=isik.mesgul?"Isik ayari | cubuklari birak":"Pinpoint bekleniyor";
        } else if(hareket) {
            sase.surRobot(ileri,sag,don);
            durak(simdi);
            silindi=false;
            mesaj="Olcum icin dur";
        } else {
            sase.dur();
            if(sabit==0 || Math.hypot(sase.getX()-x,sase.getY()-y)>5 ||
                    Math.abs(Math.IEEEremainder(sase.aciRad()-h,2*Math.PI))>.008) durak(simdi);
            double oncekiSeviye=seviye;
            if(gamepad1.dpadUpWasPressed()) seviye=1267.7;
            if(gamepad1.dpadDownWasPressed()) seviye=905.3;
            if(gamepad1.dpadRightWasPressed()) seviye+=5;
            if(gamepad1.dpadLeftWasPressed()) seviye-=5;
            if(seviye!=oncekiSeviye) montaj.hesapla(seviye);
            if(gamepad1.bWasPressed() && !montaj.durak.isEmpty()) {
                montaj.durak.remove(montaj.durak.size()-1);
                if(montaj.durak.isEmpty()) grup=-1;
                silindi=true;
                mesaj="Silindi, yeni noktaya sur";
                durak(simdi);
                montaj.hesapla(seviye);
            }
            if(!silindi && simdi-sabit>400000000L) olc(simdi);
            if(gamepad1.xWasPressed()) isik.baslat(grup,false);
            if(gamepad1.yWasPressed() && !isik.mesgul) {
                montaj.hesapla(seviye);
                if(montaj.uygun) {
                    boolean ok=hardwareMap.appContext.getSharedPreferences("okeanos_ll",0).edit()
                            .putString("montaj1",Arrays.toString(montaj.ayar)).commit();
                    montaj.durum+=ok?"\nMONTAJ KAYDEDILDI":"\nKAYIT HATASI";
                }
                isik.baslat(grup,true);
            }
        }
        telemetry.addData("Durak / ilk ID", "%d / %d",montaj.durak.size(),grup);
        telemetry.addData("Etiket merkezi","%.1f mm | yukari/ asagi sec, sag/sol 5 mm",seviye);
        telemetry.addLine(mesaj);
        telemetry.addLine(montaj.durum);
        telemetry.addLine(isik.durum);
        telemetry.addLine("B son noktayi sil | X pozlama | Y kaydet");
    }

    @Override public void stop() {
        if(isik!=null) isik.iptal=true;
        if(sase!=null) { sase.dur(); sase.akim.kapat(); }
        if(kamera!=null) kamera.stop();
    }
}
