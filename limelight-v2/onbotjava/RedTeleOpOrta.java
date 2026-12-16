package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * KIRMIZI ittifak TeleOp, ORTA başlangıç (Otonom 5 / Park ile aynı yer). Tuşlar GamepadTeleOp'ta.
 *
 * Başlangıç: arkası sol duvara yaslı, robot sahaya bakıyor, sağ kenarı 3 numaralı
 * çizgiye değiyor. Otonomdan hemen sonra açılırsa otonomun bitiş konumu kullanılır.
 */
@TeleOp(name = "Red TeleOp Orta", group = "Mac")
public class RedTeleOpOrta extends GamepadTeleOp {
    public RedTeleOpOrta() {
        super("RED", Saha.RED_ORTA_BASLANGIC_X, Saha.RED_ORTA_BASLANGIC_Y, Saha.RED_BASLANGIC_ACI,
                Saha.RED_SURUCU_YONU, Saha.RED_HEDEF_X, Saha.RED_HEDEF_Y);
    }
}