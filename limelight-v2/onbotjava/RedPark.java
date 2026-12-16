package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * KIRMIZI Park (loading zone'a girer): PC Kontrol'deki "Otonom 6" planını çalıştırır (başlangıç konumu planın içinde).
 * Başlangıç: sağ kenarı 3 numaralı çizgide, arkası duvarda.
 */
@Autonomous(name = "Red Park", group = "Mac", preselectTeleOp = "Red TeleOp Orta")
public class RedPark extends OtonomTemel {
    public RedPark() {
        super("RED", false, 6);
    }
}