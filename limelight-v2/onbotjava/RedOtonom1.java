package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * KIRMIZI otonom 1: PC Kontrol'deki "Otonom 1" planını çalıştırır (başlangıç konumu planın içinde).
 * Plan bilgisayardaki otonom-planlayici.html ile çizilir.
 */
@Autonomous(name = "Red Otonom 1", group = "Mac", preselectTeleOp = "Red TeleOp")
public class RedOtonom1 extends OtonomTemel {
    public RedOtonom1() {
        super("RED", false, 1);
    }
}