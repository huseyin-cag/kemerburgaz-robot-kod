package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** RED Loading Zone'un üstündeki köşe. Şasenin arkası +Y, sağ yanı -X duvarında. */
@TeleOp(name="LL RED Kose - Loading Zone", group="Test")
public class LlRedKose extends LlRota {
    public LlRedKose() {
        super(true);
        baslangic=new double[]{
                -Saha.YARI_MM+Saha.ROBOT_EN_MM/2,
                Saha.YARI_MM-Saha.ROBOT_BOY_MM/2,
                -90
        };
        // Önce dönmeden iki duvardan ayrıl. Sonraki hedef ilk kamera durağı.
        yaklasma=new double[][]{
                {-1250,1240,-90},
                {-780,1240,-90}
        };
    }

    @Override protected String kurulum() {
        return "RED sol ust kose | iki duvara yasli | intake Loading Zone'a (-Y) | ID 30-33";
    }
}
