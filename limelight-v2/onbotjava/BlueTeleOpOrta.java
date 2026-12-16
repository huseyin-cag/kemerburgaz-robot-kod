package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * MAVİ ittifak TeleOp, ORTA başlangıç (Otonom 5 / Park ile aynı yer). Tuşlar GamepadTeleOp'ta.
 *
 * Başlangıç: arkası sağ duvara yaslı, robot sahaya bakıyor, sağ kenarı 3 numaralı
 * çizgiye değiyor. Otonomdan hemen sonra açılırsa otonomun bitiş konumu kullanılır.
 */
@TeleOp(name = "Blue TeleOp Orta", group = "Mac")
public class BlueTeleOpOrta extends GamepadTeleOp {
    public BlueTeleOpOrta() {
        super("BLUE", Saha.BLUE_ORTA_BASLANGIC_X, Saha.BLUE_ORTA_BASLANGIC_Y, Saha.BLUE_BASLANGIC_ACI,
                Saha.BLUE_SURUCU_YONU, Saha.BLUE_HEDEF_X, Saha.BLUE_HEDEF_Y);
    }
}