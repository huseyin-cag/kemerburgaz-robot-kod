package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * KIRMIZI otonom 5 (Orta: üst hücreye atış + park): PC Kontrol'deki "Otonom 5" planını çalıştırır (başlangıç konumu planın içinde).
 * Başlangıç: sağ kenarı 3 numaralı çizgide, arkası duvarda.
 */
@Autonomous(name = "Red Otonom 5", group = "Mac", preselectTeleOp = "Red TeleOp Orta")
public class RedOtonom5 extends OtonomTemel {
    public RedOtonom5() {
        super("RED", false, 5);
    }
}