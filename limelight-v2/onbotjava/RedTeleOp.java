package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * KIRMIZI ittifak TeleOp (tek gamepad). Tuşlar ve davranış GamepadTeleOp'ta.
 *
 * Başlangıç: sol alt; arkası sol duvara yaslı, robot sahaya (sağa) bakıyor,
 * sağ kenarı 1 numaralı çizgiye değiyor. Saha merkezli: "ileri" = sürücüden uzağa (+X).
 * Atış hedefi: 3. çizgi ile W-X ortasının kesişimi (kırmızı hive merkezi).
 */
@TeleOp(name = "Red TeleOp", group = "Mac")
public class RedTeleOp extends GamepadTeleOp {
    public RedTeleOp() {
        super("RED", Saha.RED_BASLANGIC_X, Saha.RED_BASLANGIC_Y, Saha.RED_BASLANGIC_ACI,
                Saha.RED_SURUCU_YONU, Saha.RED_HEDEF_X, Saha.RED_HEDEF_Y);
    }
}