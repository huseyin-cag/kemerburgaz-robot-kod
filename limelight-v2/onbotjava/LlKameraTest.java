package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

@TeleOp(name="LL Kamera Test", group="Test")
public class LlKameraTest extends OpMode {
    private Limelight3A ll;
    private String hata="", son="-";
    private double ts=Double.NaN;
    private long sonDegisim, sonGorus;

    public void init() {
        try {
            ll=hardwareMap.get(Limelight3A.class,"limelight");
            ll.setPollRateHz(50);
            ll.start();
        } catch (RuntimeException e) {
            hata="limelight aygit adini ve USB'yi kontrol et: "+e.getMessage();
        }
    }
    public void init_loop() { loop(); }
    public void loop() {
        if (!hata.isEmpty()) {telemetry.addLine(hata); return;}
        try {
            long now=System.nanoTime()/1000000L;
            telemetry.addData("Baglanti",ll.isConnected()?"BAGLI":"BAGLI DEGIL");
            LLResult r=ll.getLatestResult();
            if(r==null) {telemetry.addLine("KARE YOK - USB / kamera kontrol"); return;}
            if(Double.compare(ts,r.getTimestamp())!=0) {ts=r.getTimestamp(); sonDegisim=now;}
            telemetry.addData("Pipeline",r.getPipelineIndex()+" / "+r.getPipelineType());
            telemetry.addData("Kare","yas %d ms | ts %.1f | ayni %d ms",r.getStaleness(),ts,now-sonDegisim);
            telemetry.addData("Gecerli hedef",r.isValid()?"EVET":"HAYIR");
            StringBuilder ids=new StringBuilder();
            for(LLResultTypes.FiducialResult f:r.getFiducialResults()) {
                ids.append(f.getFiducialId()).append(' ');
            }
            boolean eski=r.getStaleness()>500 || now-sonDegisim>500;
            telemetry.addData("Ham ID",ids.length()==0?"YOK":ids.toString());
            if(ids.length()>0 && !eski) {son=ids.toString(); sonGorus=now;}
            if(sonGorus!=0) telemetry.addData("Son ID",son+" ("+(now-sonGorus)+" ms once)");
            if(eski) telemetry.addLine("Kare eski veya zaman damgasi sabit");
            else if(r.getPipelineIndex()!=0) telemetry.addLine("Odometri icin Pipeline 0 sec");
            else if(ids.length()==0) telemetry.addLine("Bu karede AprilTag ID yok");
            else {
                LLResultTypes.FiducialResult f=r.getFiducialResults().get(0);
                if(f.getTargetPoseRobotSpace()!=null) {
                    Position p=f.getTargetPoseRobotSpace().getPosition();
                    telemetry.addData("Ilk ID 3D","%.3f %.3f %.3f %s",p.x,p.y,p.z,p.unit);
                }
                telemetry.addData("Odometri yas ms","%.0f",r.getStaleness()+r.getCaptureLatency()+r.getTargetingLatency());
            }
        } catch(RuntimeException e) {telemetry.addData("Veri hatasi",e.toString());}
    }
    public void stop() {if(ll!=null) ll.stop();}
}
