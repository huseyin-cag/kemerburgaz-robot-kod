package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * MAVİ otonom 5 (Orta: üst hücreye atış + park): PC Kontrol'deki "Otonom 5" planını çalıştırır (başlangıç konumu planın içinde).
 * Başlangıç: sağ kenarı 3 numaralı çizgide, arkası duvarda.
 */
@Autonomous(name = "Blue Otonom 5", group = "Mac", preselectTeleOp = "Blue TeleOp Orta")
public class BlueOtonom5 extends OtonomTemel {
    public BlueOtonom5() {
        super("BLUE", true, 5);
    }
}