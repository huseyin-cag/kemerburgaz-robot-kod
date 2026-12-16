package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * KIRMIZI otonom 4: PC Kontrol'deki "Otonom 4" planını çalıştırır (başlangıç konumu planın içinde).
 * Plan bilgisayardaki otonom-planlayici.html ile çizilir.
 */
@Autonomous(name = "Red Otonom 4", group = "Mac", preselectTeleOp = "Red TeleOp")
public class RedOtonom4 extends OtonomTemel {
    public RedOtonom4() {
        super("RED", false, 4);
    }
}