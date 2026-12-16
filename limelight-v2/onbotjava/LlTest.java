package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.*;

@TeleOp(name="LL Odometri Test",group="Test")
public class LlTest extends OpMode {
    private GoBildaPinpointDriver p;
    private LlKonum ll;
    private boolean mavi, ust, oto, ilk=true;
    private double x,y,h;
    private int g;

    public void init() {
        p=hardwareMap.get(GoBildaPinpointDriver.class,"pinpoint");
        p.setOffsets(Sase.X_POD_OFSET_MM,Sase.Y_POD_OFSET_MM,DistanceUnit.MM);
        p.setEncoderResolution(Sase.POD_TIPI);
        p.setEncoderDirections(Sase.X_POD_YON,Sase.Y_POD_YON);
        p.resetPosAndIMU();
        ll=new LlKonum(hardwareMap);
    }
    public void init_loop() {
        p.update();
        telemetry.addData("Pinpoint",p.getDeviceStatus());
        telemetry.addLine("Hareketsiz bekle. START sonrasi yon tuslari ile sec.");
    }
    public void loop() {
        p.update();
        if(p.getDeviceStatus()!=GoBildaPinpointDriver.DeviceStatus.READY) {
            telemetry.addData("Pinpoint",p.getDeviceStatus()); oto=false; ll.sifirla(); return;
        }
        boolean renk=mavi, taraf=ust;
        if(gamepad1.dpad_left) mavi=false;
        if(gamepad1.dpad_right) mavi=true;
        if(gamepad1.dpad_up) ust=true;
        if(gamepad1.dpad_down) ust=false;
        x=mavi?304.8:-304.8; y=ust?1500:-1500; h=ust?-90:90;
        g=mavi?(ust?12:8):(ust?0:4);
        if(ilk || renk!=mavi || taraf!=ust || gamepad1.bWasPressed()) {
            p.setPosition(new Pose2D(DistanceUnit.MM,x,y,AngleUnit.DEGREES,h));
            ilk=false; oto=false; ll.sifirla(); return;
        }
        if(gamepad1.xWasPressed()) {
            oto=false; ll.sifirla();
            p.setPosition(new Pose2D(DistanceUnit.MM,x+100,y,AngleUnit.DEGREES,h));
            return;
        }
        if(gamepad1.yWasPressed()) {oto=!oto; ll.sifirla();}
        if(gamepad1.a) oto=false;
        ll.adim(p,true,oto,gamepad1.a?g:-1,x,y,h);
        telemetry.addLine((mavi?"MAVI":"KIRMIZI")+(ust?" UST":" ALT")+"  ID "+(30+g)+"-"+(33+g));
        telemetry.addLine(String.format("Isaret X %.1f Y %.1f yon %.0f",x,y,h));
        telemetry.addLine(String.format("Pinpoint X %.0f Y %.0f yon %.1f",p.getPosX(DistanceUnit.MM),
            p.getPosY(DistanceUnit.MM),p.getHeading(AngleUnit.DEGREES)));
        telemetry.addLine("ID "+ll.ids+"   kayitli "+ll.adet);
        telemetry.addLine((oto?"OTO ":"IZLE ")+ll.durum);
        telemetry.addLine(ll.sonuc);
        telemetry.addLine("A tut: ogren | X: +100 mm | Y: oto | B: isarete don");
    }
    public void stop() {if(ll!=null) ll.kapat();}
}
