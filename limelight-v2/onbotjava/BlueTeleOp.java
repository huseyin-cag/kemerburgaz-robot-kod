package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * MAVİ ittifak TeleOp (tek gamepad). Tuşlar ve davranış GamepadTeleOp'ta.
 *
 * Başlangıç: sağ üst; arkası sağ duvara yaslı, robot sahaya (sola) bakıyor,
 * sağ kenarı 5 numaralı çizgiye değiyor. Saha merkezli: "ileri" = sürücüden uzağa (-X).
 * Atış hedefi: 3. çizgi ile X-Y ortasının kesişimi (mavi hive merkezi).
 */
@TeleOp(name = "Blue TeleOp", group = "Mac")
public class BlueTeleOp extends GamepadTeleOp {
    public BlueTeleOp() {
        super("BLUE", Saha.BLUE_BASLANGIC_X, Saha.BLUE_BASLANGIC_Y, Saha.BLUE_BASLANGIC_ACI,
                Saha.BLUE_SURUCU_YONU, Saha.BLUE_HEDEF_X, Saha.BLUE_HEDEF_Y);
    }
}