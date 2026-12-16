package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * KIRMIZI otonom 2: PC Kontrol'deki "Otonom 2" planını çalıştırır (başlangıç konumu planın içinde).
 * Plan bilgisayardaki otonom-planlayici.html ile çizilir.
 */
@Autonomous(name = "Red Otonom 2", group = "Mac", preselectTeleOp = "Red TeleOp")
public class RedOtonom2 extends OtonomTemel {
    public RedOtonom2() {
        super("RED", false, 2);
    }
}