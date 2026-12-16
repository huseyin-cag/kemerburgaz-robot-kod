package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * KIRMIZI otonom 3: PC Kontrol'deki "Otonom 3" planını çalıştırır (başlangıç konumu planın içinde).
 * Plan bilgisayardaki otonom-planlayici.html ile çizilir.
 */
@Autonomous(name = "Red Otonom 3", group = "Mac", preselectTeleOp = "Red TeleOp")
public class RedOtonom3 extends OtonomTemel {
    public RedOtonom3() {
        super("RED", false, 3);
    }
}