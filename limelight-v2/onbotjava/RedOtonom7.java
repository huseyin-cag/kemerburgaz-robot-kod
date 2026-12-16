package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * KIRMIZI otonom 7 (X atis): PC Kontrol'deki "Otonom 7" planını çalıştırır.
 * Başlangıç: alt duvarda, sahaya bakıyor, sağ kenarı X çizgisinde (Otonom 1 ile aynı).
 * Sabit noktadan alt hücreye atış -> loading zone'a park.
 */
@Autonomous(name = "Red Otonom 7", group = "Mac", preselectTeleOp = "Red TeleOp")
public class RedOtonom7 extends OtonomTemel {
    public RedOtonom7() {
        super("RED", false, 7);
    }
}