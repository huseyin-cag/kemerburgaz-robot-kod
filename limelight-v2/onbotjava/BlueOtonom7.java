package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * MAVİ otonom 7 (X atis): PC Kontrol'deki "Otonom 7" planını çalıştırır.
 * Başlangıç: alt duvarda, sahaya bakıyor, sağ kenarı X çizgisinde (Otonom 1 ile aynı).
 * Sabit noktadan alt hücreye atış -> loading zone'a park.
 */
@Autonomous(name = "Blue Otonom 7", group = "Mac", preselectTeleOp = "Blue TeleOp")
public class BlueOtonom7 extends OtonomTemel {
    public BlueOtonom7() {
        super("BLUE", true, 7);
    }
}